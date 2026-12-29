// SPDX-License-Identifier: GPL-3.0-or-later
// sunfish-imu: print gyro and accelerometer samples with CLOCK_BOOTTIME stamps.
#include <atomic>
#include <cinttypes>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

#include "ssc.hpp"

static std::atomic<bool> g_stop{false};
static void onSignal(int) { g_stop = true; }

int main(int argc, char** argv) {
  ssc::Options options;
  bool raw = false;
  for (int i = 1; i < argc; i++) {
    const bool value = i + 1 < argc;
    if (!strcmp(argv[i], "--rate") && value) options.rate_hz = atof(argv[++i]);
    else if (!strcmp(argv[i], "--seconds") && value) options.seconds = atof(argv[++i]);
    else if (!strcmp(argv[i], "--no-accel")) options.accel = false;
    else if (!strcmp(argv[i], "--raw")) raw = true;  // as the sensor core says it
    else {
      fprintf(stderr, "usage: sunfish-imu [--rate HZ] [--seconds S] [--no-accel] [--raw]\n"
                      "lines: g|a BOOTTIME_ns x y z  (rad/s, m/s^2, Sensing Hub axes)\n");
      return 2;
    }
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  std::signal(SIGPIPE, SIG_IGN);
  std::string err;
  int fd = ssc::connectQrtr(&err);
  if (fd < 0) {
    fprintf(stderr, "sunfish-imu: %s\n", err.c_str());
    return 1;
  }
  const char *state = getenv("XDG_STATE_HOME"), *home = getenv("HOME");
  const std::string dir = state && *state ? state : home && *home ? std::string(home) + "/.local/state" : "";
  ssc::Rest rest(raw || dir.empty() ? "" : dir + "/bengalos-camera/gyro-rest");
  bool header = false, told = false;
  uint64_t gyro = 0, accel = 0;
  int64_t first = 0, last = 0, age_min = INT64_MAX, age_max = INT64_MIN;
  bool ok = ssc::stream(fd, options, &g_stop, [&](ssc::Sample s, const ssc::Info& info) {
    if (!header) {
      header = true;
      printf("# sunfish-imu 1 clock=boottime map=%s offset_ns=%" PRId64 "\n",
             info.clock.qtimer ? "qtimer" : "arrival", info.clock.offset_ns);
    }
    if (!raw) rest.apply(&s);
    if (!told && rest.known()) told = true, puts("# rest");  // the gyro's rate at rest is taken off
    int64_t age = ssc::bootNowNs() - s.t_ns;
    if (age < age_min) age_min = age;
    if (age > age_max) age_max = age;
    if (s.kind == 'g') {
      if (!gyro++) first = s.t_ns;
      last = s.t_ns;
    } else {
      accel++;
    }
    printf("%c %" PRId64 " %.9g %.9g %.9g\n", s.kind, s.t_ns, s.x, s.y, s.z);
    if (fflush(stdout)) g_stop = true;  // reader went away
  }, &err);
  close(fd);
  if (gyro > 1)
    fprintf(stderr, "sunfish-imu: gyro %" PRIu64 " samples, %.1f Hz; accel %" PRIu64
                    "; delivery age %.1f..%.1f ms\n",
            gyro, (gyro - 1) * 1e9 / double(last - first), accel, age_min / 1e6, age_max / 1e6);
  if (!ok) fprintf(stderr, "sunfish-imu: %s\n", err.c_str());
  return ok ? 0 : 1;
}
