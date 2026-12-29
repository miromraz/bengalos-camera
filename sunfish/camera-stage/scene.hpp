// SPDX-License-Identifier: GPL-2.0-or-later
// The scenes scene.py makes, on the processor: a cube map (SCN1) or a flat picture of any size straight ahead (SCF1).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "../camera-video/eis.hpp"

struct Scene {
  int side = 0;            // of a cube's face
  int w = 0, h = 0;        // or the flat picture
  double half = 0;         // tangent of half its width
  float power[32];
  std::vector<uint32_t> texels;    // RGB9E5, linear, 1 = white
  Scene() { for (int i = 0; i < 32; i++) power[i] = std::ldexp(1.f, i - 24); }

  bool load(const char* path) {
    FILE* f = fopen(path, "rb");
    uint32_t head[2] = {};
    bool ok = f && fread(head, 4, 2, f) == 2;
    if (ok && head[0] == 0x314e4353) {
      side = int(head[1]);
      texels.resize(size_t(side) * side * 6);
    } else if (uint32_t more[2]; ok && head[0] == 0x31464353 && fread(more, 4, 2, f) == 2) {    // width, height, half x 1e6
      w = int(head[1]), h = int(more[0]), half = more[1] * 1e-6;
      texels.resize(size_t(w) * h);
    } else {
      ok = false;
    }
    ok = ok && fread(texels.data(), 4, texels.size(), f) == texels.size();
    if (f) fclose(f);
    return ok;
  }
  void add(size_t at, float weight, float rgb[3]) const {
    const uint32_t p = texels[at];
    const float v = weight * power[p >> 27];
    rgb[0] += v * float(p & 511), rgb[1] += v * float(p >> 9 & 511), rgb[2] += v * float(p >> 18 & 511);
  }
  void patch(size_t start, int across, int down, double x, double y, float weight, float rgb[3]) const {    // bilinear
    const double u = std::floor(x), v = std::floor(y);
    const float fx = float(x - u), fy = float(y - v);
    const int i = int(u), j = int(v);
    const int i0 = std::min(across - 1, std::max(0, i)), i1 = std::min(across - 1, std::max(0, i + 1));
    const size_t j0 = start + size_t(std::min(down - 1, std::max(0, j))) * size_t(across), j1 = start + size_t(std::min(down - 1, std::max(0, j + 1))) * size_t(across);
    add(j0 + size_t(i0), weight * (1 - fx) * (1 - fy), rgb), add(j0 + size_t(i1), weight * fx * (1 - fy), rgb);
    add(j1 + size_t(i0), weight * (1 - fx) * fy, rgb), add(j1 + size_t(i1), weight * fx * fy, rgb);
  }
  // Tangents right and down of straight ahead; nothing beyond the picture's edge.
  void flat(double x, double y, float rgb[3], float weight) const {
    const double u = (x / half + 1) / 2 * w - .5, v = y / half / 2 * w + h / 2. - .5;
    if (u > -1 && v > -1 && u < w && v < h) patch(0, w, h, u, v, weight, rgb);
  }
  void see(const eis::Vec3& d, float rgb[3], float weight) const {
    if (w) {
      if (d.z > 0) flat(d.x / d.z, d.y / d.z, rgb, weight);
      return;
    }
    const double ax = std::fabs(d.x), ay = std::fabs(d.y), az = std::fabs(d.z);
    int face;
    double s, t, m;    // OpenGL's order and axes
    if (ax >= ay && ax >= az) face = d.x > 0 ? 0 : 1, m = ax, s = d.x > 0 ? -d.z : d.z, t = -d.y;
    else if (ay >= az) face = d.y > 0 ? 2 : 3, m = ay, s = d.x, t = d.y > 0 ? d.z : -d.z;
    else face = d.z > 0 ? 4 : 5, m = az, s = d.z > 0 ? d.x : -d.x, t = -d.y;
    patch(size_t(face) * size_t(side) * size_t(side), side, side, (s / m + 1) / 2 * side - .5, (t / m + 1) / 2 * side - .5, weight, rgb);
  }
};
