// Runs on the headset: packets in, one picture for each eye out at every display tick.
// `now` is the headset's clock. Everything here is yours to change, the public functions stay.
#pragma once
#include <map>
#include "../common/codec.h"
#include "../common/wire.h"
#include "../harness/net.h"
#include "reproject.h"

class Client {
 public:
  Client(const Calib& calib, Link& up);
  void onPacket(const uint8_t* d, size_t n, int64_t now);
  void onTick(int64_t now);  // every millisecond
  // 90 Hz, 8 ms before the picture lights up. view: where the operator's eyes will be then (already predicted).
  Status onDisplay(const EyeView view[2], EyeImage out[2], int64_t now);
 private:
  void requestKey(int64_t now);
  struct Partial { PktHeader h; std::vector<Bytes> parts; size_t have = 0; };
  Link& up_;
  Decoder dec_;
  Reprojector draw_;
  std::map<uint32_t, Partial> video_, stereo_;
  std::map<uint32_t, PktHeader> meta_;
  int64_t next_ = 0;           // the frame the decoder needs next
  bool waitKey_ = true;
  int64_t lastPacketUs_ = -1;
  FramePtr shown_;
};
