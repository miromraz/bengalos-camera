// SPDX-License-Identifier: GPL-2.0-or-later
// sunfish-eis-fit: the calibration of mode=calibrate again, from its log.
#include <cstdio>
#include <cstring>

#include "eis.hpp"

int main(int argc, char** argv) {
  if (argc < 3 || argc > 4) {
    fprintf(stderr, "usage: sunfish-eis-fit CLIP.log OUT.cal [START.cal]\n");
    return 2;
  }
  std::vector<eis::Pair> pairs;
  eis::Motion motion;
  eis::Calibration start;
  std::string err;
  int w, h;
  if (eis::loadClip(argv[1], &pairs, &motion, &start, &w, &h, &err) && argc == 4 && start.load(argv[3], &err) && start.outdated)
    err = std::string(argv[3]) + ": from an older version";
  if (!err.empty()) {
    fprintf(stderr, "sunfish-eis-fit: %s\n", err.c_str());
    return 1;
  }
  const eis::CalibrationReport r = eis::calibrate(pairs, motion, start, w, h);
  printf("%s; axes %s offset %.2f +- %.2f ms focal %.1f px; residual %.2f px, no-gyro %.2f px, next axes %.2f px, %zu vectors\n",
         r.ok ? "OK" : r.why.c_str(), r.cal.axes.str().c_str(), r.cal.offset_ms, r.offset_error_ms, r.cal.focal_px,
         r.residual_px, r.static_px, r.second_axes_px, r.vectors);
  return r.ok && r.cal.save(argv[2]) ? 0 : 1;
}
