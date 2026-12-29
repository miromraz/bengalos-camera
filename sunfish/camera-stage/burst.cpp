// SPDX-License-Identifier: GPL-2.0-or-later
// Raw frames of a scene, as sunfish-shot --save-burst writes them, without a phone.
// stage-burst META_DIR OUT_DIR "MOVE" "MSxGAIN MSxGAIN ..." [KEY=VALUE]...    META_DIR: one real frame, for its colours, shading
// and noise. MOVE as for stage-person. KEY: those of paint.hpp, and gap (ms from one readout's end to the next, at least), seed, late (s).
#include <sys/stat.h>

#include "paint.hpp"
#include "person.hpp"

int main(int argc, char** argv) {
  if (argc < 5) return fprintf(stderr, "usage: stage-burst META_DIR OUT_DIR MOVE \"MSxGAIN ...\" scene=FILE [KEY=VALUE]...\n"), 2;
  Stage g;
  for (int i = 5; i < argc; i++)
    if (const char* at = strchr(argv[i], '=')) g.set[std::string(argv[i], at - argv[i])] = at + 1;
  const std::string out = argv[2];
  mkdir(out.c_str(), 0700);
  g.set["log"] = out + "/log";
  remove(g.set["log"].c_str());
  Burst real;
  std::string error;
  if (!load_burst(argv[1], &real, &error)) return fprintf(stderr, "stage-burst: %s\n", error.c_str()), 1;
  if (!g.open()) return 1;
  Frame f = std::move(real.frames[0]);
  const FrameMeta like = f.m;
  Person person(unsigned(g.number("seed", 1)));
  const int64_t start = 1000000000000;
  if (!person.obey(argv[3], start)) return fprintf(stderr, "stage-burst: no such movement\n"), 2;
  const double readout = like.width == 4032 ? 3024 * 10514. : 2464 * 12750., gap = g.number("gap", 33.333) * 1e6;
  double end = double(start) + g.number("late", 3) * 1e9;
  std::vector<uint8_t> packed(size_t(like.width) * like.height * 5 / 4);
  std::istringstream list(argv[4]);
  int n = 0;
  for (std::string one; list >> one; n++) {
    double ms, gain;
    if (sscanf(one.c_str(), "%lfx%lf", &ms, &gain) != 2) return fprintf(stderr, "stage-burst: %s?\n", one.c_str()), 2;
    if (n) end += std::max(gap, std::max(readout, ms * 1e6));
    f.m.exposure_ns = ms * 1e6;
    f.m.analog_gain = float(gain);
    f.m.t_ns = end;
    const float k = float(gain / like.analog_gain);    // shot noise grows with the gain, read noise with its square
    for (int c = 0; c < 4; c++) f.m.noise.S[c] = like.noise.S[c] * k, f.m.noise.O[c] = like.noise.O[c] * k * k;
    paint(g, packed.data(), size_t(like.width) * 5 / 4, f.m, end, [&](double t) { return person.at(int64_t(t)); });
    f.raw.resize(size_t(like.width) * like.height);
    for (size_t i = 0, o = 0; o < f.raw.size(); i += 5, o += 4)
      for (int c = 0; c < 4; c++) f.raw[o + c] = uint16_t(packed[i + c] << 2 | (packed[i + 4] >> (2 * c) & 3));
    char name[16];
    snprintf(name, sizeof name, "/%03d.json", n);
    if (!save_frame(out + name, f, true, &error)) return fprintf(stderr, "stage-burst: %s\n", error.c_str()), 1;
  }
  printf("%d frames\n", n);
}
