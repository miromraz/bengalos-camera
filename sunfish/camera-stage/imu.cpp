// SPDX-License-Identifier: GPL-2.0-or-later
// stage-imu: in the place of sunfish-imu, with the same options and output, what the simulated person's phone feels.
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "stage.hpp"

int main(int argc, char** argv) {
  double rate = 0, seconds = 0;
  bool accel = true;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--rate") && i + 1 < argc) rate = atof(argv[++i]);
    else if (!strcmp(argv[i], "--seconds") && i + 1 < argc) seconds = atof(argv[++i]);
    else if (!strcmp(argv[i], "--no-accel")) accel = false;
    else return 2;
  }
  const char* name = getenv("STAGE");
  const stage::Shared* s = stage::attach(name ? name : "/camera-stage", false);
  if (!s) {
    fprintf(stderr, "stage-imu: no stage\n");
    return 1;
  }
  const uint64_t step = rate > 0 ? std::max<uint64_t>(1, uint64_t(424 / rate)) : 1;    // 106 Hz for 100, as the sensor hub
  const int64_t end = seconds > 0 ? stage::now() + int64_t(seconds * 1e9) : INT64_MAX;
  printf("# sunfish-imu 1 clock=boottime map=qtimer offset_ns=0\n%s", getenv("STAGE_NEVER_AT_REST") ? "" : "# rest\n");
  for (uint64_t next = s->samples.load(); stage::now() < end; usleep(4000)) {
    const uint64_t have = s->samples.load(std::memory_order_acquire);
    for (; next < have; next += step) {
      const stage::Sample& v = s->sample[next % stage::kSamples];
      if (v.t > stage::now() - 8000000) break;    // the hub needs a moment too
      if (accel) printf("a %lld %.9g %.9g %.9g\n", (long long)v.t, v.a[0], v.a[1], v.a[2]);
      printf("g %lld %.9g %.9g %.9g\n", (long long)v.t, v.g[0], v.g[1], v.g[2]);
    }
    if (fflush(stdout)) return 0;
  }
}
