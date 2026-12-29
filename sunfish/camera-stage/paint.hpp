// SPDX-License-Identifier: GPL-2.0-or-later
// What this phone's sensor would deliver of a scene: exposure, gain, colours, shading and noise as the frame's metadata say,
// rolling shutter, blur and a moving part as the pose and the settings say. Settings, KEY VALUE: scene, log; tet (ms x gain at
// which 1.0 is full scale, 0: that of the first frame), noise (1), steps (of blur, at most), mover (X Y R VX VY REACH TX TY,
// degrees: a round part of the picture that moves), stars (NUMBER SEED FLUX POLEX POLEY DEGREES_PER_HOUR).
#pragma once
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "hdrplus/hdrplus.h"
#include "scene.hpp"
#include "stage.hpp"

using namespace hdrplus;
using eis::Quat;
using eis::Vec3;

struct Star { double x, y, z; float rgb[3]; };
struct Stage {
  std::map<std::string, std::string> set;
  Scene scene;
  std::vector<Star> stars;
  std::vector<float> dust;
  FILE* log = nullptr;
  double tet = 0;
  int count = 0;
  bool ready = false, broken = false;

  double number(const char* key, double otherwise) { return set.count(key) ? atof(set[key].c_str()) : otherwise; }
  std::vector<double> numbers(const char* key) {
    std::istringstream in(set.count(key) ? set[key] : "");
    std::vector<double> v;
    for (double x; in >> x;) v.push_back(x);
    return v;
  }
  bool open() {
    if (ready || broken) return ready;
    broken = true;
    if (!scene.load(set["scene"].c_str())) return fprintf(stderr, "stage-raw: no scene %s\n", set["scene"].c_str()), false;
    if (set.count("log")) log = fopen(set["log"].c_str(), "a");
    tet = number("tet", 0);
    std::mt19937 rng(77);
    std::normal_distribution<float> gauss(0, 1);
    dust.resize(1 << 18);
    for (float& v : dust) v = gauss(rng);
    if (const auto s = numbers("stars"); s.size() == 6) {
      std::mt19937 sky{unsigned(s[1])};
      std::uniform_real_distribution<double> u(0, 1);
      for (int i = 0; i < int(s[0]); i++) {
        const double z = 1 - u(sky) * .35, a = 2 * M_PI * u(sky), r = std::sqrt(1 - z * z), flux = s[2] * std::pow(1 - .97 * u(sky), -1.);
        const float warm = float(u(sky)) * .5f - .25f;
        stars.push_back({r * std::cos(a), r * std::sin(a), z, {float(flux) * (1 + warm), float(flux), float(flux) * (1 - warm)}});
      }
      if (std::ofstream list(set["log"] + ".stars"); log)    // for judge_photo.py
        for (const Star& v : stars) list << v.x << ' ' << v.y << ' ' << v.z << ' ' << v.rgb[1] << '\n';
    }
    broken = false;
    return ready = true;
  }
};


inline Vec3 turn(const Quat& q, const Vec3& v) { return eis::rotate(q, v); }

// RAW10, packed, of m.width x m.height. pose: where the upright picture points at a time in ns; end: of the readout.
template <class Pose>
void paint(Stage& g, uint8_t* to, size_t stride, const FrameMeta& m, double end, const Pose& pose) {
  const int w = m.width, h = m.height;
  const bool rear = w == 4032;
  const double line = rear ? 10514 : 12750, focal = rear ? 3129 : 2266, exposure = m.exposure_ns;
  const double tet = exposure * 1e-6 * m.analog_gain;
  if (g.tet <= 0) g.tet = tet * g.number("under", 1);
  const float level = float(tet / g.tet);
  // Linear sRGB to what the sensor sees of it
  const float* c = m.ccm;
  const double det = double(c[0]) * (c[4] * c[8] - c[5] * c[7]) - double(c[1]) * (c[3] * c[8] - c[5] * c[6]) + double(c[2]) * (c[3] * c[7] - c[4] * c[6]);
  float back[9] = {c[4] * c[8] - c[5] * c[7], c[2] * c[7] - c[1] * c[8], c[1] * c[5] - c[2] * c[4], c[5] * c[6] - c[3] * c[8], c[0] * c[8] - c[2] * c[6],
                   c[2] * c[3] - c[0] * c[5], c[3] * c[7] - c[4] * c[6], c[1] * c[6] - c[0] * c[7], c[0] * c[4] - c[1] * c[3]};
  for (float& v : back) v = float(v / det);
  const auto mover = g.numbers("mover");
  auto centre = [&](double t, double* x, double* y) {
    const double way = mover[5], phase = way > 0 ? std::fabs(std::remainder(t * 1e-9 * std::hypot(mover[3], mover[4]), 4 * way)) - way : 0;
    const double speed = std::max(1e-9, std::hypot(mover[3], mover[4]));
    *x = (mover[0] + phase * mover[3] / speed) * kDeg, *y = (mover[1] + phase * mover[4] / speed) * kDeg;
  };
  const double middle = end - (h / 2) * line - exposure / 2;
  const Quat mid = pose(middle);
  const Quat from = pose(middle - exposure / 2), until = pose(middle + exposure / 2);
  const Vec3 way = eis::toRotvec(eis::conj(from) * until);
  double blur = std::sqrt(way.x * way.x + way.y * way.y + way.z * way.z) * focal;
  if (mover.size() == 8) blur = std::max(blur, std::hypot(mover[3], mover[4]) * kDeg * exposure * 1e-9 * focal);
  const int steps = std::clamp(int(std::ceil(blur / 1.5)), 1, int(g.number("steps", 8)));
  std::vector<float> extra;    // stars: too small for the picture's own grid
  if (!g.stars.empty()) {
    extra.assign(size_t(w) * h * 3 / 1, 0);
    const auto sky = g.numbers("stars");
    const Vec3 pole = [&] {
      const double x = std::tan(sky[3] * kDeg), y = std::tan(sky[4] * kDeg), n = std::sqrt(x * x + y * y + 1);
      return Vec3{x / n, y / n, 1 / n};
    }();
    const int parts = std::max(1, int(exposure * 1e-9 * 2));
    for (int k = 0; k < parts; k++) {
      const double t = middle + exposure * ((k + .5) / parts - .5), a = sky[5] * kDeg * t * 1e-9 / 3600;
      const Quat q = eis::conj(pose(t)), r = eis::fromRotvec({pole.x * a, pole.y * a, pole.z * a});
      for (const Star& star : g.stars) {
        const Vec3 d = turn(q, turn(r, {star.x, star.y, star.z}));
        if (d.z < .3) continue;
        const double x = d.y / d.z * focal + w / 2. - .5, y = -d.x / d.z * focal + h / 2. - .5;    // upright to the sensor's picture
        if (x < 4 || y < 4 || x > w - 5 || y > h - 5) continue;
        for (int j = int(y) - 3; j <= int(y) + 4; j++)
          for (int i = int(x) - 3; i <= int(x) + 4; i++) {
            const double far = (i - x) * (i - x) + (j - y) * (j - y);
            const float v = float(std::exp(-far / (2 * .9 * .9)) / (2 * M_PI * .81) / parts);
            for (int e = 0; e < 3; e++) extra[(size_t(j) * w + i) * 3 + e] += v * star.rgb[e];
          }
      }
    }
  }
  const double noisy = g.number("noise", 1);
  const unsigned seed = unsigned(uint64_t(end) / 1000);
  const int crew = std::max(2u, std::thread::hardware_concurrency());
  std::vector<std::thread> threads;
  const LscMap& lsc = m.lsc;
  for (int part = 0; part < crew; part++)
    threads.emplace_back([&, part] {
      for (int y = part; y < h; y += crew) {
        uint8_t* row = to + size_t(y) * stride;
        uint32_t dice = seed * 2654435761u + unsigned(y) * 40503u;
        struct View { Vec3 at, step; double cx, cy; };
        std::vector<View> views;
        for (int k = 0; k < steps; k++) {
          const double t = end - (h - y) * line - exposure * (k + .5) / steps;
          const Quat q = pose(t);
          const double ny = (y + .5 - h / 2.) / focal;
          View v{turn(q, {-ny, -w / 2. / focal, 1}), turn(q, {0, 1 / focal, 0}), 0, 0};
          if (mover.size() == 8) centre(t, &v.cx, &v.cy);
          views.push_back(v);
        }
        const float ly = lsc.valid() ? (y + .5f) / float(h) * float(lsc.h - 1) : 0;
        const int jy = lsc.valid() ? std::min(int(ly), lsc.h - 2) : 0;
        int value[4];
        for (int x = 0; x < w; x++) {
          float rgb[3] = {};
          for (const View& v : views) {
            const Vec3 d{v.at.x + (x + .5) * v.step.x, v.at.y + (x + .5) * v.step.y, v.at.z + (x + .5) * v.step.z};
            const float weight = 1.f / float(steps);
            if (mover.size() == 8 && d.z > 0) {
              const double X = d.x / d.z - v.cx, Y = d.y / d.z - v.cy;
              if (X * X + Y * Y < mover[2] * mover[2] * kDeg * kDeg) {
                g.scene.see({X + mover[6] * kDeg, Y + mover[7] * kDeg, 1}, rgb, weight);
                continue;
              }
            }
            g.scene.see(d, rgb, weight);
          }
          if (!extra.empty())
            for (int e = 0; e < 3; e++) rgb[e] += extra[(size_t(y) * w + x) * 3 + e];
          const int cell = (y & 1) * 2 + (x & 1), colour = cell == 0 ? 0 : cell == 3 ? 2 : 1;
          float v = back[colour * 3] * rgb[0] + back[colour * 3 + 1] * rgb[1] + back[colour * 3 + 2] * rgb[2];
          v = std::max(0.f, v) * level / m.wb[cell];
          if (lsc.valid()) {
            const float lx = (x + .5f) / float(w) * float(lsc.w - 1);
            const int ix = std::min(int(lx), lsc.w - 2);
            const float* p = &lsc.gain[(size_t(jy) * lsc.w + ix) * 4 + cell];
            const float fx = lx - ix, fy = ly - jy;
            v /= (p[0] * (1 - fx) + p[4] * fx) * (1 - fy) + (p[size_t(lsc.w) * 4] * (1 - fx) + p[size_t(lsc.w) * 4 + 4] * fx) * fy;
          }
          v = std::min(v, 1.2f);
          dice = dice * 1664525u + 1013904223u;
          v += float(noisy) * g.dust[dice >> 14] * std::sqrt(std::max(0.f, m.noise.S[cell] * v + m.noise.O[cell]));
          value[x & 3] = std::clamp(int(std::lround(m.black[cell] + v * (m.white - m.black[cell]))), 0, 1023);
          if ((x & 3) == 3) {
            uint8_t five[5];
            for (int i = 0; i < 4; i++) five[i] = uint8_t(value[i] >> 2);
            five[4] = uint8_t((value[0] & 3) | (value[1] & 3) << 2 | (value[2] & 3) << 4 | (value[3] & 3) << 6);
            memcpy(row + x / 4 * 5, five, 5);
          }
        }
      }
    });
  for (auto& t : threads) t.join();
  Quat sky;
  if (const auto v = g.numbers("stars"); v.size() == 6) {
    const double x = std::tan(v[3] * kDeg), y = std::tan(v[4] * kDeg), n = std::sqrt(x * x + y * y + 1), a = v[5] * kDeg * middle * 1e-9 / 3600;
    sky = eis::fromRotvec({x / n * a, y / n * a, a / n});
  }
  double cx = 0, cy = 0;
  if (mover.size() == 8) centre(middle, &cx, &cy);
  if (g.log) {
    fprintf(g.log, "{\"frame\":%d,\"end\":%.0f,\"exposure_ms\":%.3f,\"gain\":%.3f,\"q\":[%.7f,%.7f,%.7f,%.7f],\"blur_px\":%.1f,\"mover\":[%.4f,%.4f],\"sky\":[%.9f,%.9f,%.9f,%.9f],\"wb\":[%.3f,%.3f],\"S\":%.3g,\"O\":%.3g,\"path\":[",
            g.count, end, exposure * 1e-6, m.analog_gain, mid.w, mid.x, mid.y, mid.z, blur, cx / kDeg, cy / kDeg, sky.w, sky.x, sky.y, sky.z, m.wb[0], m.wb[3], m.noise.S[1], m.noise.O[1]);
    for (int k = 0; k < 5; k++) {    // the first line, a quarter down ... the last
      const Quat q = pose(middle + (k - 2) * .25 * h * line);
      fprintf(g.log, "%s[%.7f,%.7f,%.7f,%.7f]", k ? "," : "", q.w, q.x, q.y, q.z);
    }
    fprintf(g.log, "]}\n");
    fflush(g.log);
  }
  g.count++;
}
