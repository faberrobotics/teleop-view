// Runs on the robot's computer: camera pictures, neck and arm states and stereo matches in, packets out.
// `now` is the robot's clock. Everything here is yours to change, the public functions stay.
#pragma once
#include "../common/codec.h"
#include "../common/wire.h"
#include "../harness/net.h"

class Sender {
 public:
  Sender(const Calib& calib, Link& down);
  void onFrame(const RawFrame& f, int64_t now);       // 24 ms after the trigger (exposure, readout, transfer)
  void onState(const RobotState& s, int64_t now);     // 100 Hz
  void onStereo(const StereoGrid& g, int64_t now);    // 7.5 Hz
  void onPacket(const uint8_t* d, size_t n, int64_t now);  // from the headset
  void onTick(int64_t now);                           // every millisecond
 private:
  Calib calib_;
  Link& down_;
  Encoder enc_;
  RobotState last_;
  bool wantKey_ = true;
  struct Out { EncodedFrame f; PktHeader h; };
  std::deque<Out> out_;
};
