// SPDX-License-Identifier: GPL-2.0-or-later
// What the photo's own metering makes of a painted frame (stage-burst): short and long target (ms x gain), share and level as night_develop() uses them.
// stage-meter FRAME_DIR TABLE_DIR 0|1    1: the front camera's tables
#include <hdrplus/hdrplus.h>
#include "night_finish.h"
using namespace hdrplus;
int main(int argc, char** argv) {
  Burst b;
  NightModels models;
  std::string err;
  if (argc != 4 || !load_burst(argv[1], &b, &err) || !models.load(argv[2], argv[3][0] == '1', err)) return fprintf(stderr, "%s\n", err.c_str()), 1;
  Frame& f = b.frames[0];
  remove_hot_pixels(f);
  NightAe ae;
  if (!night_ae(f, models.ae, ae, err, 0, models.tuning.photo_most(f.m))) return fprintf(stderr, "%s\n", err.c_str()), 1;
  printf("frame %.5f, brightest photo %.3f, ideal %.5f %.5f\n\"meter\": [%.5f, %.5f, %.4f, %.1f]\n", f.m.exposure_x_gain() * 1e-6, models.tuning.photo_most(f.m), ae.ideal_short, ae.ideal_long,
         ae.short_tet, ae.long_tet, ae.pure, ae.long_level);
}
