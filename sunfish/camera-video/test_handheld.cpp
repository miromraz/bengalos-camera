// SPDX-License-Identifier: GPL-2.0-or-later
// How well does calibrate() pin the gyro to frame offset from an ordinary clip:
// somebody holding the phone still and filming, no special movement?
//
// Frames are rendered at 504x284, the size at which mode=calibrate matches blocks
// of the 2016x1136 picture.  In the clips: hand tremor and drift, a slow pan in
// half of them, sideways sway of the hand with a scene 1.5 m away (which no gyro
// sees), motion blur over a changing exposure, sensor noise, and a gyro with the
// phone's rate and bias (LANES.md: 425 Hz, 0.020/0.009/0.003 rad/s) plus noise.
#include <cstring>
#include <thread>

#include "synth.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

using eis::Quat;
using eis::Vec3;

namespace {
constexpr int kW = 504, kH = 284;
constexpr double kF = 391, kOffset = -4.6;

struct Mode { const char* name; double readout, fps; };
struct Hand {
  double a[3][4], f[3][4], p[3][4], pan, sway[2], sway_f[2];
  Hand(int seed, double strength) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    // rad/s in four bands, drift to tremor; roll is the weakest axis
    const double band[4] = {0.4, 1.3, 4, 9}, rate[4] = {0.03, 0.05, 0.05, 0.03};
    for (int i = 0; i < 3; i++)
      for (int k = 0; k < 4; k++) {
        f[i][k] = 2 * M_PI * band[k] * (0.8 + 0.4 * u(rng));
        a[i][k] = strength * (i == 2 ? 0.5 : 1) * rate[k] * (0.6 + 0.8 * u(rng)) / f[i][k];
        p[i][k] = 6.28 * u(rng);
      }
    pan = seed % 2 ? 0.08 : 0;
    for (int i = 0; i < 2; i++) sway[i] = 0.002 * strength * (0.5 + u(rng)), sway_f[i] = 2 * M_PI * (0.4 + 0.8 * u(rng));
  }
  Quat at(double t) const {
    double r[3] = {};
    for (int i = 0; i < 3; i++)
      for (int k = 0; k < 4; k++) r[i] += a[i][k] * std::sin(f[i][k] * t + p[i][k]);
    return eis::fromRotvec({0, pan * t, 0}) * eis::fromRotvec({r[0], r[1], r[2]});
  }
};


eis::CalibrationReport clip(int seed, double strength, double seconds, const Mode& mode) {
  const Hand hand(seed, strength);
  const eis::AxisMap axes = eis::AxisMap::rear(seed % 3 ? 180 : 0);
  std::mt19937 rng(seed + 100);
  std::normal_distribution<double> noise(0, 1);
  eis::Motion motion;
  const double step = 1 / 424.7;
  for (double t = -0.3; t < seconds + 0.3; t += step) {
    const Vec3 w = eis::toRotvec(eis::conj(hand.at(t - step / 2)) * hand.at(t + step / 2));
    const double v[3] = {w.x / step, w.y / step, w.z / step};
    double imu[3];
    for (int i = 0; i < 3; i++) imu[axes.src[i]] = axes.sign[i] * v[i];
    motion.add(int64_t(1e11 + t * 1e9), imu[0] + 0.020 + 0.003 * noise(rng), imu[1] - 0.009 + 0.003 * noise(rng),
               imu[2] + 0.003 + 0.003 * noise(rng));
  }
  std::vector<eis::Pair> pairs;
  eis::Gray before;
  int64_t tb = 0, eb = 0;
  const int frames = int(seconds * mode.fps);
  for (int k = 0; k < frames; k++) {
    const double end = k / mode.fps;  // middle row read out
    const double exposure = 0.010 + 0.006 * std::sin(0.02 * k);
    eis::Gray g;
    g.w = kW, g.h = kH;
    g.p.resize(kW * kH);
    std::vector<double> row(kW);
    for (int y = 0; y < kH; y++) {
      std::fill(row.begin(), row.end(), 0);
      for (int s = 0; s < 3; s++) {
        const double t = end + ((y + 0.5) / kH - 0.5) * mode.readout * 1e-3 - exposure * (s + 0.5) / 3;
        const Quat q = hand.at(t);
        const double sx = hand.sway[0] / 1.5 * std::sin(hand.sway_f[0] * t), sy = hand.sway[1] / 1.5 * std::sin(hand.sway_f[1] * t);
        const Vec3 a = eis::rotate(q, {(0.5 - kW / 2.0) / kF, (y + 0.5 - kH / 2.0) / kF, 1}), dx = eis::rotate(q, {1 / kF, 0, 0});
        for (int x = 0; x < kW; x++) {
          const double z = a.z + dx.z * x, u = ((a.x + dx.x * x) / z + sx) * kF, v = ((a.y + dx.y * x) / z + sy) * kF;
          row[x] += (30 + 90 * synth::noise(u / 9, v / 9) + 70 * synth::noise(u / 27 + 31 + seed, v / 27)) / 3;
        }
      }
      for (int x = 0; x < kW; x++) g.p[size_t(y) * kW + x] = uint8_t(std::clamp(row[x] + 2 * noise(rng), 0.0, 255.0));
    }
    const int64_t t = int64_t(1e11 + end * 1e9 - kOffset * 1e6), e = int64_t(exposure * 1e9);
    if (k) pairs.push_back({tb, t, eis::matchBlocks(before, g, 1), eb, e});
    before = std::move(g), tb = t, eb = e;
  }
  eis::Calibration start;
  start.readout_ms = mode.readout;
  start.offset_ms = -mode.readout / 2;
  start.focal_px = kF, start.focal_width = kW;
  return eis::calibrate(pairs, motion, start, kW, kH);
}
}  // namespace

int main(int argc, char** argv) {
  const Mode video{"2016x1136 at 30", 7.70, 30}, fast{"2016x1136 at 60", 7.70, 60}, uhd{"4032x2272 at 30", 23.89, 30};
  struct Job { Mode mode; int seed; double strength, seconds; eis::CalibrationReport r; };
  std::vector<Job> jobs;
  for (int seed = 0; seed < 6; seed++) jobs.push_back({video, seed, 1, 6, {}});
  for (int seed = 6; seed < 9; seed++) jobs.push_back({fast, seed, 1, 4, {}}), jobs.push_back({uhd, seed, 1, 6, {}});
  jobs.push_back({video, 20, 0.02, 6, {}});  // a tripod: nothing to learn
  if (argc > 1) jobs.resize(std::min(jobs.size(), size_t(atoi(argv[1]))));  // qemu is slow
  std::vector<std::thread> workers;
  for (int w = 0; w < 3; w++)
    workers.emplace_back([&, w] { for (size_t i = w; i < jobs.size(); i += 3) jobs[i].r = clip(jobs[i].seed, jobs[i].strength, jobs[i].seconds, jobs[i].mode); });
  for (auto& t : workers) t.join();
  double square = 0, worst = 0;
  int n = 0, good = 0;
  for (const Job& j : jobs) {
    const double e = j.r.cal.offset_ms - kOffset;
    printf("%s, %.0f s, hand %d x%.2f: %s axes %s offset error %+.2f ms (claims %.2f) residual %.2f of %.2f px, next %.2f\n",
           j.mode.name, j.seconds, j.seed, j.strength, j.r.ok ? "ok" : j.r.why.c_str(), j.r.cal.axes.str().c_str(), e,
           j.r.offset_error_ms, j.r.residual_px, j.r.static_px, j.r.second_axes_px);
    if (j.strength < 0.5) {
      CHECK(!j.r.ok);
      continue;
    }
    n++;
    if (!j.r.ok) continue;
    good++;
    CHECK(j.r.cal.axes.str() == eis::AxisMap::rear(j.seed % 3 ? 180 : 0).str());
    square += e * e, worst = std::max(worst, std::fabs(e));
  }
  printf("%d of %d ordinary clips calibrate; offset error %.2f ms rms, %.2f ms at worst\n", good, n, std::sqrt(square / good), worst);
  CHECK(good >= n - 1 && worst < 2);
  puts("test_handheld ok");
  return 0;
}
