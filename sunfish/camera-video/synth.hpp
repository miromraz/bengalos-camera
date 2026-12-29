// SPDX-License-Identifier: GPL-2.0-or-later
// Synthetic hand-shaken rolling-shutter clip with known ground truth, and
// image-only motion metrics (they use block matching, not the warp maths).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "eis.hpp"

namespace synth {

using eis::Quat;
using eis::Vec3;

constexpr int W = 640, H = 360, N = 90, L = 15, DELAY = 13;
constexpr double F = 500, READOUT_MS = 20, OFFSET_MS = -10;
constexpr int64_t T0 = 100000000000ll, FRAME = 33333333;

inline double hashNoise(int x, int y) {
  uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u;
  h = (h ^ h >> 13) * 1274126177u;
  return (h ^ (h >> 16)) % 1000 / 999.0;
}
inline double noise(double x, double y) {
  const int i = int(std::floor(x)), j = int(std::floor(y));
  double a = x - i, b = y - j;
  a = a * a * (3 - 2 * a);
  b = b * b * (3 - 2 * b);
  return (hashNoise(i, j) * (1 - a) + hashNoise(i + 1, j) * a) * (1 - b) +
         (hashNoise(i, j + 1) * (1 - a) + hashNoise(i + 1, j + 1) * a) * b;
}
// Brightness of a world direction: a textured wall ahead.
inline double scene(const Vec3& d) {
  const double u = d.x / d.z * F, v = d.y / d.z * F;
  return 30 + 90 * noise(u / 9, v / 9) + 70 * noise(u / 27 + 31, v / 27) + 45 * noise(u / 4, v / 4 + 7);
}

struct Options {
  double shake = 1, ois_px = 0, pan = 0.04;
  std::string axes = "+x,-y,-z";  // true camera-from-IMU map
  bool exposures = false;  // 1 to 31 ms, another one each frame
};

inline Quat truth(const Options& o, double t_ns) {
  const double t = (t_ns - T0) * 1e-9, w = 2 * M_PI;
  const Vec3 shake{o.shake * (0.010 * std::sin(w * 3.1 * t) + 0.004 * std::sin(w * 6.3 * t + 1)),
                   o.shake * (0.012 * std::sin(w * 2.3 * t + 2) + 0.004 * std::sin(w * 7.7 * t)),
                   o.shake * (0.010 * std::sin(w * 4.1 * t + 0.5))};
  return eis::fromRotvec({0, o.pan * t, 0}) * eis::fromRotvec(shake);
}
inline void oisShift(const Options& o, double t_ns, double* x, double* y) {
  const double t = (t_ns - T0) * 1e-9;
  *x = o.ois_px * std::sin(2 * M_PI * 6 * t);
  *y = o.ois_px * std::cos(2 * M_PI * 4.6 * t);
}

// Round numbers of our own, only good enough to test the mechanics; the real
// ones are private (eis-tuning.py).
inline eis::Tuning testTuning() {
  eis::Tuning t{};
  t.crop_margin = 0.1, t.inner_margin = 0.04;
  t.history_angle = 1500, t.history_limit = 25;
  t.pan_window_s = 0.6, t.pan_offset = -6, t.pan_slope = 8, t.pan_speed = 0.012;
  t.pan_entry_level = 0.002, t.pan_entry_smooth = 0.9;
  t.lookahead = 10, t.wide_sigma = 5;
  t.protrusion_ref = 0.25, t.protrusion_exponent = 1.5, t.protect_smooth = 0.9, t.protect_step = 0.1;
  t.blur_slope = 1000, t.blur_centre = 0.008, t.blur_linear = 20, t.blur_linear_offset = -0.06;
  t.blur_switch = 0.004, t.blur_decay = 0.7, t.blur_follow = 0.4;
  return t;
}
inline std::string testTuningText() {
  return "# test numbers\ncrop_margin 0.1\ninner_margin 0.04\nhistory_angle 1500\nhistory_limit 25\npan_window_s 0.6\n"
         "pan_offset -6\npan_slope 8\npan_speed 0.012\npan_entry_level 0.002\npan_entry_smooth 0.9\nlookahead 10\n"
         "wide_sigma 5\nprotrusion_ref 0.25\nprotrusion_exponent 1.5\nprotect_smooth 0.9\nprotect_step 0.1\n"
         "blur_slope 1000\nblur_centre 0.008\nblur_linear 20\nblur_linear_offset -0.06\nblur_switch 0.004\n"
         "blur_decay 0.7\nblur_follow 0.4\n";
}

struct Clip {
  std::vector<std::vector<uint8_t>> frames;  // NV12
  std::vector<int64_t> stamps, exposures;
  eis::Motion motion;  // IMU frame
  eis::Ois ois;
  eis::Calibration cal;  // the true calibration
  std::string gyro_log;
};

inline Clip render(const Options& o) {
  Clip c;
  c.cal.axes.parse(o.axes);
  c.cal.offset_ms = OFFSET_MS;
  c.cal.readout_ms = READOUT_MS;
  c.cal.focal_px = F;
  c.cal.focal_width = W;
  std::mt19937 rng(7);
  std::normal_distribution<double> noise_rate(0, 0.002);
  const int64_t step = 2403846;  // 416 Hz
  for (int64_t t = T0 - 200000000; t < T0 + N * FRAME + 200000000; t += step) {
    const Vec3 cam = eis::toRotvec(eis::conj(truth(o, t - step / 2)) * truth(o, t + step / 2));
    const double v[3] = {cam.x * 1e9 / step, cam.y * 1e9 / step, cam.z * 1e9 / step};
    double imu[3];
    for (int i = 0; i < 3; i++) imu[c.cal.axes.src[i]] = c.cal.axes.sign[i] * v[i];
    for (double& value : imu) value += 0.002 + noise_rate(rng);
    c.motion.add(t, imu[0], imu[1], imu[2]);
    char line[160];
    snprintf(line, sizeof(line), "g %lld %.9f %.9f %.9f\n", (long long)t, imu[0], imu[1], imu[2]);
    c.gyro_log += line;
    double sx, sy;
    oisShift(o, t, &sx, &sy);
    c.ois.samples.push_back({t, sx, sy});
  }
  for (int k = 0; k < N; k++) {
    const double mid = T0 + double(k) * FRAME;
    // The stamp follows the readout, which ends the exposure.
    c.exposures.push_back(o.exposures ? 1000000 + 30000000ll * (k * 7 % 16) / 15 : 0);
    c.stamps.push_back(int64_t(mid + c.exposures.back() / 2 - OFFSET_MS * 1e6));
    std::vector<uint8_t> f(W * H * 3 / 2);
    for (int y = 0; y < H; y++) {
      const double t = mid + ((y + 0.5) / H - 0.5) * READOUT_MS * 1e6;
      const Quat q = truth(o, t);
      double sx, sy;
      oisShift(o, t, &sx, &sy);
      for (int x = 0; x < W; x++) {
        const Vec3 d = eis::rotate(q, {(x + 0.5 - sx - W / 2.0) / F, (y + 0.5 - sy - H / 2.0) / F, 1});
        f[size_t(y) * W + x] = uint8_t(scene(d));
        if (!(x & 1) && !(y & 1)) {
          const double u = d.x / d.z * F, v = d.y / d.z * F;
          f[size_t(W) * H + size_t(y / 2) * W + x] = uint8_t(64 + 128 * noise(u / 40, v / 40 + 3));
          f[size_t(W) * H + size_t(y / 2) * W + x + 1] = uint8_t(64 + 128 * noise(u / 40 + 9, v / 40));
        }
      }
    }
    c.frames.push_back(std::move(f));
  }
  return c;
}

struct Motion2d {
  double jitter = 0;  // rms of the high-pass of the frame-to-frame motion, px
  double wobble = 0;  // rms non-rigid part of the motion field, px
};

inline Motion2d measure(const std::vector<std::vector<uint8_t>>& frames) {
  std::vector<eis::Gray> g;
  for (const auto& f : frames) g.push_back(eis::downscale(f.data(), W, H, W, 1));
  std::vector<double> t[3];
  double wobble = 0;
  size_t wobble_n = 0;
  for (size_t k = L; k + L + 1 < g.size(); k++) {
    const auto flow = eis::matchBlocks(g[k], g[k + 1], 1);
    if (flow.size() < 20) return {1e9, 1e9};
    // least squares translation + rotation (block grid is centred)
    double mx = 0, my = 0, mdx = 0, mdy = 0, num = 0, den = 0;
    for (const auto& v : flow) mx += v.x, my += v.y, mdx += v.dx, mdy += v.dy;
    const double n = flow.size();
    mx /= n, my /= n, mdx /= n, mdy /= n;
    for (const auto& v : flow) {
      num += (v.x - mx) * (v.dy - mdy) - (v.y - my) * (v.dx - mdx);
      den += (v.x - mx) * (v.x - mx) + (v.y - my) * (v.y - my);
    }
    const double a = num / den;
    t[0].push_back(mdx + a * my);
    t[1].push_back(mdy - a * mx);
    t[2].push_back(a * 200);
    for (const auto& v : flow) {
      const double ex = v.dx - (mdx - a * (v.y - my)), ey = v.dy - (mdy + a * (v.x - mx));
      wobble += std::min(ex * ex + ey * ey, 25.0);
      wobble_n++;
    }
  }
  Motion2d m;
  m.wobble = std::sqrt(wobble / wobble_n);
  size_t count = 0;
  for (const auto& s : t)
    for (size_t i = 7; i + 7 < s.size(); i++) {
      double mean = 0;
      for (int k = -7; k <= 7; k++) mean += s[i + k] / 15;
      m.jitter += (s[i] - mean) * (s[i] - mean);
      count++;
    }
  m.jitter = std::sqrt(m.jitter / count);
  return m;
}

inline eis::Nv12 view(std::vector<uint8_t>& f) { return {f.data(), f.data() + W * H, W, H, W, W}; }

inline std::vector<std::vector<uint8_t>> stabilise(Clip& c, const eis::Calibration& cal, const eis::Ois* ois,
                                                   uint64_t* missing = nullptr) {
  eis::Config cfg;
  cfg.in_w = cfg.out_w = W;
  cfg.in_h = cfg.out_h = H;
  cfg.delay = DELAY;
  cfg.tuning = testTuning();
  cfg.cal = cal;
  eis::Stabilizer s(cfg, &c.motion, ois);
  std::vector<std::vector<uint8_t>> out;
  eis::Mesh mesh;
  auto emit = [&](bool flush) {
    if (!s.pop(&mesh, flush)) return false;
    out.emplace_back(W * H * 3 / 2);
    eis::warpNv12(view(c.frames[out.size() - 1]), view(out.back()), mesh);
    return true;
  };
  for (size_t k = 0; k < c.stamps.size(); k++) {
    s.push({c.stamps[k], c.exposures[k]});
    emit(false);
  }
  while (emit(true)) {}
  if (missing) *missing = s.framesWithoutGyro();
  return out;
}

}  // namespace synth
