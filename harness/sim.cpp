// The simulated headset, robot and link, in virtual time: same input, same result, whatever computer it runs on.
//   teleop_sim <session dir> <calib.txt> <net profile> <out dir> [seed] [picture every n ticks]
// Do not change this file: we score with our own copy.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <sstream>
#include "../headset/client.h"
#include "../robot/sender.h"

static std::vector<std::vector<double>> csv(const std::string& p) {
  std::ifstream in(p);
  if (!in) { std::fprintf(stderr, "cannot read %s\n", p.c_str()); std::exit(2); }
  std::vector<std::vector<double>> r;
  std::string l, x;
  std::getline(in, l);
  while (std::getline(in, l)) { std::istringstream s(l); r.emplace_back(); while (std::getline(s, x, ',')) r.back().push_back(std::stod(x)); }
  return r;
}
constexpr double kIpd = .063;
constexpr int kProbe = 40, kPicture = 640;

int main(int argc, char** argv) {
  if (argc < 5) { std::fprintf(stderr, "teleop_sim <session> <calib.txt> <net> <out> [seed] [picture every n ticks]\n"); return 2; }
  const std::string ses = argv[1], out = argv[4];
  const uint64_t seed = argc > 5 ? std::strtoull(argv[5], nullptr, 10) : 1;
  const int every = argc > 6 ? std::atoi(argv[6]) : 45;
  Calib calib; NetProfile net;
  if (!calib.load(argv[2]) || !net.load(argv[3])) { std::fprintf(stderr, "bad calib or net profile\n"); return 2; }
  std::filesystem::create_directories(out);
  auto frames = csv(ses + "/frames.csv"), states = csv(ses + "/robot_state.csv"), head = csv(ses + "/head.csv");
  std::ifstream sg(ses + "/stereo.bin", std::ios::binary);
  std::vector<std::pair<int64_t, StereoGrid>> grids;
  for (;;) {
    int32_t a[2]; int64_t t[2]; StereoGrid g;
    if (!sg.read((char*)a, 8) || !sg.read((char*)t, 16) || !sg.read((char*)g.uv, sizeof g.uv)) break;
    g.seq = a[0], g.triggerUs = t[0];
    grids.push_back({t[1], g});
  }
  Link down(net, false, seed * 2 + 11), up(net, true, seed * 2 + 12);
  Sender sender(calib, down);
  Client client(calib, up);
  // the headset's clock is a little off the robot's, and runs a little fast
  std::mt19937_64 rng(seed * 77 + 5);
  const double off = std::uniform_real_distribution<double>(38e3, 62e3)(rng) * (seed % 2 ? -1 : 1);
  auto hs = [&](int64_t t) { return t + int64_t(off + t * 35e-6); };
  VideoReader video(ses + "/camera.mp4");
  auto read = [&] { auto f = std::make_shared<RawFrame>(); return video.next(*f) ? f : std::shared_ptr<RawFrame>(); };
  std::future<std::shared_ptr<RawFrame>> ahead = std::async(std::launch::async, read);
  FILE* probe = std::fopen((out + "/probe.bin").c_str(), "wb");
  FILE* pics = std::fopen((out + "/pictures.bin").c_str(), "wb");
  FILE* log = std::fopen((out + "/ticks.csv").c_str(), "w");
  std::fprintf(log, "tick,t_us,health,latency_ms,shown_seq,down_bytes,render_us\n");
  size_t fi = 0, si = 0, gi = 0, hi = 0;
  const int64_t end = int64_t(head.back()[0]);
  for (int64_t t = 0; t <= end; t += 1000) {
    down.setTime(t), up.setTime(t);
    while (si < states.size() && states[si][0] <= t) {
      auto& r = states[si++];
      RobotState s; s.hostUs = int64_t(r[0]), s.yaw = r[1], s.pitch = r[2];
      for (int h = 0; h < 2; h++) { double* c = &r[3 + h * 8]; s.hand[h].p = {c[0], c[1], c[2]}; for (int k = 0; k < 4; k++) s.hand[h].q[k] = c[3 + k]; s.hand[h].open = c[7]; }
      sender.onState(s, t);
    }
    if (fi < frames.size() && frames[fi][1] + 24000 <= t) {
      auto f = ahead.get();
      if (f) { f->seq = uint32_t(frames[fi][0]), f->triggerUs = int64_t(frames[fi][1]); sender.onFrame(*f, t); }
      fi++;
      ahead = std::async(std::launch::async, read);
    }
    while (gi < grids.size() && grids[gi].first <= t) sender.onStereo(grids[gi++].second, t);
    Bytes b;
    while (up.recv(b)) sender.onPacket(b.data(), b.size(), t);
    sender.onTick(t);
    while (down.recv(b)) client.onPacket(b.data(), b.size(), hs(t));
    client.onTick(hs(t));
    if (hi < head.size() && head[hi][0] - 8000 <= t) {
      auto& h = head[hi];
      EyeView v[2]; EyeImage im[2];
      const M3 R = fromQuat(h[4], h[5], h[6], h[7]);
      for (int e = 0; e < 2; e++) v[e].eye = {R, V3{h[1], h[2], h[3]} + R * V3{e ? kIpd / 2 : -kIpd / 2, 0, 0}}, v[e].w = v[e].h = kProbe;
      auto t0 = std::chrono::steady_clock::now();
      Status s = client.onDisplay(v, im, hs(t));
      double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
      for (int e = 0; e < 2; e++) im[e].src.resize(kProbe * kProbe), std::fwrite(im[e].src.data(), sizeof(Src), kProbe * kProbe, probe);
      if (every > 0 && hi % every == size_t(every / 2)) {
        for (int e = 0; e < 2; e++) v[e].w = v[e].h = kPicture;
        t0 = std::chrono::steady_clock::now();
        client.onDisplay(v, im, hs(t));
        us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        int32_t id = int32_t(hi);
        std::fwrite(&id, 4, 1, pics);
        im[0].y.resize(kPicture * kPicture), im[0].src.resize(kPicture * kPicture);
        std::fwrite(im[0].y.data(), 1, kPicture * kPicture, pics), std::fwrite(im[0].src.data(), sizeof(Src), kPicture * kPicture, pics);
      }
      std::fprintf(log, "%zu,%lld,%d,%.2f,%d,%llu,%.0f\n", hi, (long long)h[0], int(s.health), s.latencyMs, s.shownSeq, (unsigned long long)down.sentBytes, us);
      hi++;
    }
  }
  std::fclose(probe), std::fclose(pics), std::fclose(log);
  std::printf("down: %llu packets, %.2f Mbps, lost %llu, dropped by a full queue %llu; up: %llu packets\n", (unsigned long long)down.sentPackets,
              down.sentBytes * 8.0 / end, (unsigned long long)down.lostPackets, (unsigned long long)down.queueDrops, (unsigned long long)up.sentPackets);
}
