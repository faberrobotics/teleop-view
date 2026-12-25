// The link between the robot and the headset: a bottleneck with a finite queue, then delay, jitter, loss and outages.
#pragma once
#include <deque>
#include <random>
#include <string>
#include <vector>
#include "../common/types.h"

struct NetProfile {
  double owdMs = 1, jitterMs = 0, queueMs = 200;                // one way; queue length at the current rate
  double pGoodBad = 0, pBadGood = 1, lossGood = 0, lossBad = 1;  // Gilbert-Elliott, a step per packet
  double reorder = 0;                                           // share of packets that take 8 ms longer
  std::vector<std::pair<double, double>> mbps{{0, 100}};        // from second -> rate, down link (robot -> headset)
  std::vector<std::pair<double, double>> outages;               // from second, how long
  bool load(const std::string& path);
};
class Link {
 public:
  Link(const NetProfile& p, bool uplink, uint64_t seed) : p_(p), up_(uplink), g_(seed), seed_(seed) {}
  void send(const uint8_t* d, size_t n);
  void setTime(int64_t us) { now_ = us; }  // the simulator only
  bool recv(Bytes& out);
  uint64_t sentPackets = 0, sentBytes = 0, lostPackets = 0, queueDrops = 0;
 private:
  double rate(double s) const;
  const NetProfile& p_;
  bool up_, bad_ = false;
  std::mt19937_64 g_;
  uint64_t seed_;
  int64_t now_ = 0, free_ = 0, last_ = 0;
  struct Item { int64_t t; uint64_t n; Bytes b; };
  std::vector<Item> q_;
};
