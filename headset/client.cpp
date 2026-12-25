#include "client.h"

Client::Client(const Calib& c, Link& up) : up_(up), draw_(c) {}

void Client::requestKey(int64_t now) {
  PktHeader h;
  h.type = kKeyRequest;
  Bytes b = packet(h, nullptr, 0);
  up_.send(b.data(), b.size());
}

void Client::onPacket(const uint8_t* d, size_t n, int64_t now) {
  if (n < sizeof(PktHeader)) return;
  PktHeader h;
  std::memcpy(&h, d, sizeof h);
  d += sizeof h, n -= sizeof h;
  lastPacketUs_ = now;
  if (h.type == kState) {
    RobotState s;
    if (n == sizeof s) std::memcpy(&s, d, n), draw_.addState(s);
    return;
  }
  auto& store = h.type == kVideo ? video_ : stereo_;
  Partial& p = store[h.seq];
  if (p.parts.empty()) p.h = h, p.parts.resize(h.parts);
  if (h.part >= p.parts.size() || !p.parts[h.part].empty()) return;
  p.parts[h.part].assign(d, d + n);
  if (++p.have < p.parts.size()) return;

  Bytes all;
  for (auto& b : p.parts) all.insert(all.end(), b.begin(), b.end());
  PktHeader head = p.h;
  store.erase(store.begin(), store.upper_bound(h.seq));
  if (h.type == kStereo) {
    StereoGrid g;
    g.seq = head.seq, g.triggerUs = head.us;
    if (all.size() == sizeof g.uv) std::memcpy(g.uv, all.data(), sizeof g.uv), draw_.setStereo(g);
    return;
  }
  if (!waitKey_ && head.seq != next_) waitKey_ = true;    // a frame is missing: everything until a keyframe is broken
  if (head.key) waitKey_ = false;
  if (waitKey_) { requestKey(now); return; }              // keep the last good picture
  next_ = int64_t(head.seq) + 1;
  meta_[head.seq] = head;
  dec_.submit(head.seq, head.us, all, now);
}

void Client::onTick(int64_t now) {
  while (FramePtr f = dec_.poll(now)) {
    shown_ = f;
    const PktHeader& m = meta_[f->seq];
    draw_.setFrame(f, m.yaw, m.pitch);
    meta_.erase(meta_.begin(), meta_.upper_bound(f->seq));
  }
}

Status Client::onDisplay(const EyeView view[2], EyeImage out[2], int64_t now) {
  for (int e = 0; e < 2; e++) draw_.render(e, view[e], out[e]);
  Status s;
  s.health = lastPacketUs_ >= 0 && now - lastPacketUs_ < 500'000 ? Health::Ok : Health::Stop;
  if (shown_) s.shownSeq = int32_t(shown_->seq), s.latencyMs = (now + 8000 - shown_->triggerUs) / 1000.0;
  return s;
}
