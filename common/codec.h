// H.264 through FFmpeg/libx264, behaving like the robot's and the headset's hardware units: one frame at a time,
// no reordering, and a fixed time to do the work. You may change how it is driven; the times are part of the hardware.
#pragma once
#include <deque>
#include <string>
#include "types.h"

struct EncodedFrame { uint32_t seq = 0; bool key = false; Bytes data; int64_t readyUs = 0; };
struct Roi { int x, y, w, h; float qoffset; };  // qoffset -1..1, negative = better (AVRegionOfInterest)
struct EncoderOptions {
  int width = 2560, height = 1280, fps = 30;
  int gop = 60;                 // frames between keyframes; 0 = only on request
  bool intraRefresh = false;    // a moving column of intra blocks instead of keyframes (period = gop)
  int slices = 4;                // at least 4: the chip works on four at once
  double vbvFrames = 6;         // rate control buffer, in frames
  std::string x264;             // extra x264 parameters, "a=1:b=2"
};
class Encoder {
 public:
  static constexpr int64_t kEncodeUs = 11000;
  Encoder(const EncoderOptions& o, int64_t bitsPerSecond);
  ~Encoder();
  void setBitrate(int64_t bitsPerSecond);
  EncodedFrame encode(const RawFrame& f, int64_t nowUs, bool forceKey = false, const std::vector<Roi>& roi = {});
 private:
  struct Impl; Impl* p;
};
class Decoder {
 public:
  static constexpr int64_t kDecodeUs = 9000;
  Decoder();
  ~Decoder();
  // Frames must go in in order. A frame whose reference is missing decodes to garbage, as on the real chip.
  void submit(uint32_t seq, int64_t triggerUs, const Bytes& h264, int64_t nowUs);
  FramePtr poll(int64_t nowUs);  // the next finished picture, or null
  void reset();
 private:
  struct Impl; Impl* p;
};
class VideoReader {
 public:
  explicit VideoReader(const std::string& path);
  ~VideoReader();
  bool next(RawFrame& f);
 private:
  struct Impl; Impl* p;
};
