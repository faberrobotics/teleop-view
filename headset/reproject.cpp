#include "reproject.h"
#include <algorithm>
#include "../common/parallel.h"

static constexpr double kStep = 2.5 * M_PI / 180, kAz0 = -60 * M_PI / 180, kEl0 = -35 * M_PI / 180;
static constexpr double kNear = 1.1;  // the near layer holds everything closer than this, metres

static V3 cellDir(int i, int j) {
  double a = kAz0 + i * kStep, e = kEl0 + j * kStep;
  return {std::cos(e) * std::sin(a), std::sin(e), std::cos(e) * std::cos(a)};
}

void Reprojector::setFrame(FramePtr f, double yaw, double pitch) {
  frame_ = f, yaw_ = yaw, pitch_ = pitch;
  // half size keeps the texture upload below 2 ms
  tw_ = f->w / 2, th_ = f->h / 2;
  tex_.resize(size_t(tw_) * th_);
  const uint8_t* y = f->yuv.data();
  for (int j = 0; j < th_; j++)
    for (int i = 0; i < tw_; i++) {
      const uint8_t* p = y + 2 * j * f->w + 2 * i;
      tex_[j * tw_ + i] = uint8_t((p[0] + p[1] + p[f->w] + p[f->w + 1] + 2) / 4);
    }
}

Pose Reprojector::camera(int cam) const { return {rotY(yaw_) * rotX(-pitch_), c_.lens[cam]}; }

void Reprojector::setStereo(const StereoGrid& g) {
  const double base = c_.lens[1].x - c_.lens[0].x;
  for (int j = 0; j < kGridH; j++)
    for (int i = 0; i < kGridW; i++) {
      const float* m = g.uv[j * kGridW + i];
      double& r = range_[j * kGridW + i];
      r = 0;
      if (std::isnan(m[0])) continue;
      // both rays make an angle with the baseline; the difference is the disparity
      double a = std::acos(cellDir(i, j).x), b = std::acos(c_.unproject(m[0], m[1]).x), d = b - a;
      if (d > 1e-3) r = std::min(base * std::sin(b) / std::sin(d), 8.0);
    }
}

// how far away the thing in the middle of the view is
double Reprojector::focusRange(int, const EyeView& v) const {
  V3 d = camera(0).R.T() * (v.eye.R * V3{0, 0, 1});
  int ci = int(std::lround((std::atan2(d.x, d.z) - kAz0) / kStep)), cj = int(std::lround((std::asin(d.y) - kEl0) / kStep));
  std::vector<double> r;
  for (int j = cj - 1; j <= cj + 1; j++)
    for (int i = ci - 1; i <= ci + 1; i++)
      if (i >= 0 && j >= 0 && i < kGridW && j < kGridH && range_[j * kGridW + i] > 0) r.push_back(range_[j * kGridW + i]);
  if (r.empty()) return 1.0;
  std::nth_element(r.begin(), r.begin() + r.size() / 2, r.end());
  return std::clamp(r[r.size() / 2], 0.4, 6.0);
}

float Reprojector::sample(double u, double v, int cam) const {
  double x = (u + cam * c_.eyePx) / 2 - .5, y = v / 2 - .5;
  int i = std::clamp(int(std::floor(x)), 0, tw_ - 2), j = std::clamp(int(std::floor(y)), 0, th_ - 2);
  float a = float(std::clamp(x - i, 0., 1.)), b = float(std::clamp(y - j, 0., 1.));
  const uint8_t* p = &tex_[j * tw_ + i];
  return (p[0] * (1 - a) + p[1] * a) * (1 - b) + (p[tw_] * (1 - a) + p[tw_ + 1] * a) * b;
}

void Reprojector::render(int eye, const EyeView& v, EyeImage& out) {
  out.y.assign(size_t(v.w) * v.h, 0);
  out.src.assign(size_t(v.w) * v.h, Src{});
  if (!frame_) return;
  const Pose cam = camera(eye), left = camera(0);
  const M3 Rt = cam.R.T(), Lt = left.R.T();
  const double radius = focusRange(eye, v);
  const V3 e = v.eye.p, o = e - cam.p;
  parallelRows(v.h, [&](int y) {
    for (int x = 0; x < v.w; x++) {
      V3 d = unit(v.eye.R * V3{v.tanL + (x + .5) / v.w * (v.tanR - v.tanL), v.tanT + (y + .5) / v.h * (v.tanB - v.tanT), 1});
      // the room: a sphere around the camera
      double b = dot(o, d), t = -b + std::sqrt(std::max(0., b * b - dot(o, o) + radius * radius));
      V3 hit = e + d * t;
      // the near layer: the first cell of the stereo grid the ray runs into
      for (double s = .22; s < kNear + .15; s *= 1.06) {
        V3 q = Lt * (e + d * s - left.p);
        int i = int(std::lround((std::atan2(q.x, q.z) - kAz0) / kStep)), j = int(std::lround((std::asin(q.y / norm(q)) - kEl0) / kStep));
        if (i < 0 || j < 0 || i >= kGridW || j >= kGridH) continue;
        double r = range_[j * kGridW + i];
        if (r > 0 && r < kNear && norm(q) >= r && norm(q) < r * 1.12) { hit = e + d * s; break; }
      }
      double u, w;
      if (!c_.project(Rt * (hit - cam.p), u, w)) continue;
      size_t k = size_t(y) * v.w + x;
      out.y[k] = uint8_t(sample(u, w, eye) + .5f);
      out.src[k] = {float(u), float(w), int32_t(frame_->seq), int8_t(eye)};
    }
  });
}
