// Draws what the operator's eye should see from the last camera picture.
//
// The robot's head is late and cannot go everywhere the operator's head goes, so the picture was never taken from
// where the eye is now. We put it on a surface in the room and look at that surface from the eye.
// On the headset this is a fragment shader; here it is a function of one pixel, so it moves over unchanged.
#pragma once
#include "../common/types.h"

class Reprojector {
 public:
  explicit Reprojector(const Calib& c) : c_(c), range_(kGridW * kGridH, 0.0) {}
  void setFrame(FramePtr f, double yaw, double pitch);
  void setStereo(const StereoGrid& g);
  void addState(const RobotState& s) { state_ = s; }
  void render(int eye, const EyeView& v, EyeImage& out);
 private:
  Pose camera(int cam) const;
  double focusRange(int eye, const EyeView& v) const;
  float sample(double u, double v, int cam) const;
  Calib c_;
  FramePtr frame_;
  int tw_ = 0, th_ = 0;
  std::vector<uint8_t> tex_;
  double yaw_ = 0, pitch_ = 0;
  std::vector<double> range_;  // per cell of the grid, metres from the left lens, 0 = unknown
  RobotState state_;
};
