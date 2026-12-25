#include "net.h"
#include <algorithm>
#include <fstream>
#include <sstream>

bool NetProfile::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) return false;
  std::string line, k;
  while (std::getline(in, line)) {
    std::istringstream s(line);
    if (!(s >> k) || k[0] == '#') continue;
    auto pairs = [&](auto& v) { v.clear(); std::string x; while (s >> x) { auto c = x.find(':'); v.push_back({std::stod(x), std::stod(x.substr(c + 1))}); } };
    if (k == "one_way_ms") s >> owdMs; else if (k == "jitter_ms") s >> jitterMs; else if (k == "queue_ms") s >> queueMs;
    else if (k == "loss") s >> pGoodBad >> pBadGood >> lossGood >> lossBad;
    else if (k == "reorder") s >> reorder; else if (k == "mbps") pairs(mbps); else if (k == "outage") pairs(outages);
  }
  return true;
}
double Link::rate(double s) const {
  if (up_) return 4e6;
  double r = p_.mbps[0].second;
  for (auto& [t, m] : p_.mbps) if (s >= t) r = m;
  return r * 1e6;
}
void Link::send(const uint8_t* d, size_t n) {
  const int64_t now = now_;
  sentPackets++, sentBytes += n;
  std::uniform_real_distribution<double> U(0, 1);
  double a = U(g_), b = U(g_), e = U(g_);  // always the same number of draws per packet
  std::mt19937_64 j(seed_ * 1000003 + uint64_t(now / 12000));  // the delay changes every 12 ms, for all packets alike
  double c = U(j);
  bad_ = bad_ ? a > p_.pBadGood : a < p_.pGoodBad;
  double s = now / 1e6, r = rate(s);
  bool out = n > kMtu;
  for (auto& [t, len] : p_.outages) out |= s >= t && s < t + len;
  if (std::max<int64_t>(free_ - now, 0) > p_.queueMs * 1000) { queueDrops++; return; }
  free_ = std::max(free_, now) + int64_t((n + 28) * 8e6 / r);
  if (out || b < (bad_ ? p_.lossBad : p_.lossGood)) { lostPackets++; return; }
  int64_t t = free_ + int64_t(1000 * (p_.owdMs - p_.jitterMs * std::log(std::max(c, 1e-4)) * .5));
  if (e < p_.reorder) t += 8000; else t = last_ = std::max(last_, t);
  q_.push_back({t, sentPackets, Bytes(d, d + n)});
}
bool Link::recv(Bytes& o) {
  auto it = std::min_element(q_.begin(), q_.end(), [](const Item& a, const Item& b) { return a.t < b.t || (a.t == b.t && a.n < b.n); });
  if (it == q_.end() || it->t > now_) return false;
  o = std::move(it->b);
  q_.erase(it);
  return true;
}
