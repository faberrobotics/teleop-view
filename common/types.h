// What travels between the parts. All times are microseconds.
#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include "geom.h"

using Bytes = std::vector<uint8_t>;
constexpr size_t kMtu = 1200;  // the link drops anything larger

struct RawFrame {              // both eyes side by side, 2560 x 1280, I420
  uint32_t seq = 0;
  int64_t triggerUs = 0;       // robot clock, hardware trigger = start of exposure
  int w = 0, h = 0;
  std::vector<uint8_t> yuv;
};
using FramePtr = std::shared_ptr<const RawFrame>;

struct Wrist { V3 p; double q[4] = {1, 0, 0, 0}; double open = 0; };  // base frame; q = w x y z
struct RobotState {            // 100 Hz
  int64_t hostUs = 0;          // robot clock, see FORMAT.md for what this stamp means
  double yaw = 0, pitch = 0;   // neck
  Wrist hand[2];               // left, right
};
constexpr int kGridW = 49, kGridH = 33;  // azimuth -60..60, elevation -35..45 deg, 2.5 deg a step
struct StereoGrid {            // 7.5 Hz, some 100 ms after the frame it belongs to
  uint32_t seq = 0;
  int64_t triggerUs = 0;
  float uv[kGridW * kGridH][2];  // where the left image's cell was found in the right image, px; NaN = no match
};

struct EyeView {               // one eye of the display at one moment
  Pose eye;                    // operator's eye in the robot's base frame (z = looking direction)
  double tanL = -1, tanR = 1, tanT = -1, tanB = 1;
  int w = 0, h = 0;
};
struct Src { float u = -1, v = -1; int32_t seq = -1; int8_t cam = -1; };  // cam 0 left, 1 right, -1 = nothing known here
struct EyeImage {
  std::vector<uint8_t> y;      // luma, w * h
  std::vector<Src> src;        // for every pixel: the camera pixel it (mostly) shows
};
enum class Health : uint8_t { Ok = 0, Slow = 1, Stop = 2 };
struct Status { Health health = Health::Ok; double latencyMs = 0; int32_t shownSeq = -1; };
