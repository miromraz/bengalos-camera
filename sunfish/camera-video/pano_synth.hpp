// SPDX-License-Identifier: GPL-2.0-or-later
// A textured world that is a function of direction only, and its pictures.
#pragma once
#include <cmath>
#include <random>

#include "pano.hpp"

constexpr double kDeg = 3.14159265358979323846 / 180;

static double hash(int x, int y, int z) {
  uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2246822519u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return (h ^ (h >> 16)) % 1000 / 999.0;
}
static double noise(double x, double y, double z) {
  const int i = int(std::floor(x)), j = int(std::floor(y)), k = int(std::floor(z));
  const double a = x - i, b = y - j, c = z - k;
  auto mix = [](double p, double q, double t) { return p + (q - p) * t * t * (3 - 2 * t); };
  auto plane = [&](int kk) {
    return mix(mix(hash(i, j, kk), hash(i + 1, j, kk), a), mix(hash(i, j + 1, kk), hash(i + 1, j + 1, kk), a), b);
  };
  return mix(plane(k), plane(k + 1), c);
}
// Equirectangular picture to look at instead of the noise.
static pano::Image g_picture;
static void world(const eis::Vec3& d, double rgb[3]) {
  if (g_picture.w) {
    const double u = (std::atan2(d.x, d.z) / (360 * kDeg) + 0.5) * g_picture.w - 0.5;
    const double v = (std::atan2(d.y, std::hypot(d.x, d.z)) / (180 * kDeg) + 0.5) * g_picture.h - 0.5;
    const double fu = u - std::floor(u), fv = v - std::floor(v);
    for (int c = 0; c < 3; c++) rgb[c] = 0;
    for (int k = 0; k < 4; k++) {
      const int x = (int(std::floor(u)) + (k & 1) + g_picture.w) % g_picture.w;
      const int y = std::min(g_picture.h - 1, std::max(0, int(std::floor(v)) + (k >> 1)));
      const double weight = (k & 1 ? fu : 1 - fu) * (k >> 1 ? fv : 1 - fv);
      for (int c = 0; c < 3; c++) rgb[c] += weight * g_picture.rgb[(size_t(y) * g_picture.w + x) * 3 + c];
    }
    return;
  }
  const double l = 25 + 70 * noise(d.x * 22, d.y * 22, d.z * 22) + 55 * noise(d.x * 61 + 9, d.y * 61, d.z * 61) +
                   40 * noise(d.x * 7, d.y * 7 + 3, d.z * 7);
  rgb[0] = l * (0.8 + 0.3 * noise(d.x * 4, d.y * 4, d.z * 4 + 11));
  rgb[1] = l;
  rgb[2] = l * (0.8 + 0.3 * noise(d.x * 4 + 5, d.y * 4, d.z * 4));
}

static pano::Image render(int w, int h, double f, const eis::Quat& q, double gain, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0, 1.0);
  pano::Image im{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const double px = (x + 0.5 - w / 2.0) / f, py = (y + 0.5 - h / 2.0) / f, len = std::sqrt(px * px + py * py + 1);
      double rgb[3];
      world(eis::rotate(q, {px / len, py / len, 1 / len}), rgb);
      for (int c = 0; c < 3; c++)
        im.rgb[(size_t(y) * w + x) * 3 + c] = uint8_t(std::min(255.0, std::max(0.0, rgb[c] * gain + n(rng))));
    }
  return im;
}
