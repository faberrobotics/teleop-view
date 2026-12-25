// Small vector maths and the camera model. Frames: x right, y down, z forward, metres.
#pragma once
#include <array>
#include <cmath>
#include <string>

struct V3 { double x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double norm(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 unit(V3 a) { return a * (1 / norm(a)); }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

struct M3 {
  std::array<double, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};  // row major
  V3 operator*(V3 v) const {
    return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z};
  }
  M3 operator*(const M3& b) const {
    M3 r;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) r.m[i * 3 + j] = m[i * 3] * b.m[j] + m[i * 3 + 1] * b.m[3 + j] + m[i * 3 + 2] * b.m[6 + j];
    return r;
  }
  M3 T() const { return {{m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]}}; }
};
inline M3 rotX(double a) { double c = std::cos(a), s = std::sin(a); return {{1, 0, 0, 0, c, -s, 0, s, c}}; }
inline M3 rotY(double a) { double c = std::cos(a), s = std::sin(a); return {{c, 0, s, 0, 1, 0, -s, 0, c}}; }
inline M3 fromQuat(double w, double x, double y, double z) {
  return {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z),
           2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
}
struct Pose { M3 R; V3 p; };  // world = R * local + p

// data/calib.txt
struct Calib {
  int eyePx = 1280;
  double f = 0, cx = 640, cy = 640;  // equidistant fisheye: r = f * theta
  double thetaMax = 1.45;            // usable half angle, rad
  V3 lens[2];                        // lens centre in the rig frame (origin: where the neck's axes meet)
  M3 R[2];                           // rig <- camera
  int64_t exposureUs = 8000;
  bool load(const std::string& path);
  bool project(V3 d, double& u, double& v) const {  // d: camera frame
    double s = std::hypot(d.x, d.y), th = std::atan2(s, d.z), q = s > 1e-9 ? f * th / s : f;
    u = cx + d.x * q, v = cy + d.y * q;
    return th < thetaMax;
  }
  V3 unproject(double u, double v) const {
    double a = (u - cx) / f, b = (v - cy) / f, th = std::hypot(a, b), q = th > 1e-9 ? std::sin(th) / th : 1;
    return {a * q, b * q, std::cos(th)};
  }
};
