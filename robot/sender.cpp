#include "sender.h"

static EncoderOptions options() {
  EncoderOptions o;
  o.gop = 60;
  return o;
}
Sender::Sender(const Calib& c, Link& down) : calib_(c), down_(down), enc_(options(), 8'000'000) {}

void Sender::onFrame(const RawFrame& f, int64_t now) {
  Out o;
  o.f = enc_.encode(f, now, wantKey_);
  wantKey_ = false;
  o.h.type = kVideo, o.h.key = o.f.key, o.h.seq = f.seq, o.h.us = f.triggerUs;
  o.h.yaw = float(last_.yaw), o.h.pitch = float(last_.pitch);
  out_.push_back(std::move(o));
}

void Sender::onTick(int64_t now) {
  while (!out_.empty() && out_.front().f.readyUs <= now) {
    Out& o = out_.front();
    const Bytes& d = o.f.data;
    o.h.parts = uint16_t((d.size() + kPayload - 1) / kPayload);
    for (o.h.part = 0; o.h.part < o.h.parts; o.h.part++) {
      size_t at = o.h.part * kPayload;
      Bytes b = packet(o.h, d.data() + at, std::min(kPayload, d.size() - at));
      down_.send(b.data(), b.size());
    }
    out_.pop_front();
  }
}

void Sender::onState(const RobotState& s, int64_t now) {
  last_ = s;
  PktHeader h;
  h.type = kState, h.us = s.hostUs;
  Bytes b = packet(h, reinterpret_cast<const uint8_t*>(&s), sizeof s);
  down_.send(b.data(), b.size());
}

void Sender::onStereo(const StereoGrid& g, int64_t now) {
  PktHeader h;
  h.type = kStereo, h.seq = g.seq, h.us = g.triggerUs;
  const auto* d = reinterpret_cast<const uint8_t*>(g.uv);
  h.parts = uint16_t((sizeof g.uv + kPayload - 1) / kPayload);
  for (h.part = 0; h.part < h.parts; h.part++) {
    size_t at = h.part * kPayload;
    Bytes b = packet(h, d + at, std::min(kPayload, sizeof g.uv - at));
    down_.send(b.data(), b.size());
  }
}

void Sender::onPacket(const uint8_t* d, size_t n, int64_t) {
  if (n < sizeof(PktHeader)) return;
  PktHeader h;
  std::memcpy(&h, d, sizeof h);
  if (h.type == kKeyRequest) wantKey_ = true;
}
