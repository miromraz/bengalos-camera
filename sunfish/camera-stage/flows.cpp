// SPDX-License-Identifier: GPL-2.0-or-later
// How well the merge registers the frames of a stage-burst, whose true movement is in its log.
// stage-flows BURST_DIR BASE [ZOOM [FOCAL]]    per frame: error in raw pixels, middle and 95 %, over the tiles of the zoom window,
// which is cut out before as run_superres() does
#include <algorithm>
#include <fstream>

#include "hdrplus/hdrplus.h"
#include "json.h"
#include "stage.hpp"

using namespace hdrplus;
using eis::Quat;
using eis::Vec3;

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  Burst b;
  std::string error;
  if (!load_burst(argv[1], &b, &error)) return fprintf(stderr, "%s\n", error.c_str()), 1;
  const int base = atoi(argv[2]);
  const double zoom = argc > 3 ? atof(argv[3]) : 1, focal = argc > 4 ? atof(argv[4]) : 3129;
  std::vector<std::vector<Quat>> path;    // per frame: at its first line, a quarter down ... at its last
  std::ifstream log(std::string(argv[1]) + "/log");
  for (std::string line; std::getline(log, line);) {
    std::vector<Quat> q;
    double w, x, y, z;
    for (size_t at = line.find("\"path\":[") + 8; at < line.size() && sscanf(line.c_str() + at, "[%lf,%lf,%lf,%lf]", &w, &x, &y, &z) == 4; at = line.find(']', at) + 2)
      q.push_back({w, x, y, z});
    if (q.size() == 5) path.push_back(q);
  }
  auto pose = [&](size_t frame, double row) {
    const double at = std::clamp(row * 4, 0., 3.999);
    const Quat &a = path[frame][int(at)], &c = path[frame][int(at) + 1];
    const double f = at - int(at);
    const Quat q{a.w + f * (c.w - a.w), a.x + f * (c.x - a.x), a.y + f * (c.y - a.y), a.z + f * (c.z - a.z)};
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return Quat{q.w / n, q.x / n, q.y / n, q.z / n};
  };
  const Tuning t = Tuning::photo();
  const Frame& f = b.frames[base];
  const int W = f.m.width, H = f.m.height, margin = int(t.align_range_px) + 16;
  const int left = zoom > 1 ? std::max(0, int(W * (1 - 1 / zoom) / 2) - margin) & ~1 : 0, top = zoom > 1 ? std::max(0, int(H * (1 - 1 / zoom) / 2) - margin) & ~1 : 0;
  const int w = W - 2 * left, h = H - 2 * top;
  if (zoom > 1)
    for (Frame& one : b.frames) {
      std::vector<uint16_t> cut(size_t(w) * h);
      for (int y = 0; y < h; y++) std::copy_n(&one.raw[size_t(y + top) * W + left], w, &cut[size_t(y) * w]);
      one.raw = std::move(cut);
      one.m.width = w, one.m.height = h;
    }
  const float snr = estimate_snr(f);
  for (size_t j = 0; j < b.frames.size() && j < path.size(); j++) {
    if (int(j) == base) continue;
    const Flow flow = align_frames(f, b.frames[j], t, snr);
    std::vector<double> miss;
    double sx = 0, sy = 0;
    for (int v = 0; v < flow.ty; v++)
      for (int u = 0; u < flow.tx; u++) {
        const double x = left + flow.cx0 + u * flow.step, y = top + flow.cy0 + v * flow.step;
        if (std::fabs(x - W / 2.) > W / 2. / zoom || std::fabs(y - H / 2.) > H / 2. / zoom) continue;
        const double nx = (x - W / 2.) / focal, ny = (y - H / 2.) / focal;
        const Vec3 to = eis::rotate(pose(base, y / H), {-ny, nx, 1});    // upright
        double ex = 0, ey = 0;
        for (int again = 0; again < 3; again++) {
          const Vec3 d = eis::rotate(eis::conj(pose(j, (y + ey) / H)), to);
          ex = d.y / d.z * focal + W / 2. - x, ey = -d.x / d.z * focal + H / 2. - y;
        }
        const size_t k = size_t(v) * flow.tx + u;
        sx += ex, sy += ey;
        miss.push_back(std::hypot(flow.dx[k] - ex, flow.dy[k] - ey));
      }
    std::sort(miss.begin(), miss.end());
    const size_t n = miss.size();
    printf("frame %zu moved %.2f %.2f px: error %.3f middle, %.3f of 95 %%, over 0.3 px %.1f %%\n", j, sx / n, sy / n, miss[n / 2], miss[n * 95 / 100],
           100. * double(miss.end() - std::upper_bound(miss.begin(), miss.end(), .3)) / n);
  }
}
