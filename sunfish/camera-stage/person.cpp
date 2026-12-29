// SPDX-License-Identifier: GPL-2.0-or-later
// stage-person: a person who holds the phone. Writes where the camera points and what the motion sensor feels into
// shared memory, in real time. Commands on stdin, one a line:
//   still [YAW PITCH ROLL]                            where it is, or there at once
//   turn YAW PITCH EXTENT [ROLL [TILT LEAN [BACK]]]   a sweep: degrees per second, how far, how the phone is held, mistakes
//                                                     reached at the end, degrees the wrong way at first. Starts at yaw 0, after 1 s.
//   hand SCALE WALK [PAN]                             filming by hand: 1 = an ordinary hand; WALK 0 or 1; pan in deg/s
//   follow ROLL                                       turns to the dot last named, as a person does for a photo sphere
//   dot DX DY | nodot                                 degrees right and up of the picture's centre
//   ahead SECONDS FILE                                still, turn, hand: the gyro log of the time to come, as sunfish-imu prints it
// usage: stage-person SHM [--arm METRES] [--bias RADS] [--seed N]
#include <poll.h>
#include <sys/prctl.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "person.hpp"

int main(int argc, char** argv) {
  prctl(PR_SET_PDEATHSIG, SIGTERM);
  double bias = .0005, arm = 0;    // what sunfish-imu leaves of the rate at rest; .02 if it never saw one
  unsigned seed = 1;
  for (int i = 2; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--arm")) arm = atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--bias")) bias = atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--seed")) seed = unsigned(atoi(argv[i + 1]));
  }
  stage::Shared* shared = argc > 1 ? stage::attach(argv[1], true) : nullptr;
  if (!shared) {
    fprintf(stderr, "usage: stage-person /SHM [--arm M] [--bias RADS] [--seed N]\n");
    return 2;
  }
  shared->poses = shared->samples = 0;
  shared->magic = stage::kMagic;
  Person me(seed);
  Feel feel(bias, seed + 9);
  int64_t t = stage::now(), next_imu = t;
  Quat last_imu = me.at(t);
  double last_imu_t = double(t) - stage::kImuStep;
  me.from = t;
  std::string rest;
  for (;;) {
    pollfd p{0, POLLIN, 0};
    while (poll(&p, 1, 0) > 0) {
      char b[512];
      const ssize_t n = read(0, b, sizeof b);
      if (n <= 0) {
        shm_unlink(argv[1]);
        return 0;
      }
      rest.append(b, size_t(n));
      for (size_t end; (end = rest.find('\n')) != std::string::npos; rest.erase(0, end + 1)) {
        const std::string line = rest.substr(0, end);
        double seconds;
        char file[300];
        if (sscanf(line.c_str(), "ahead %lf %299s", &seconds, file) == 2) {    // the same movement, computed now
          FILE* f = fopen((std::string(file) + ".part").c_str(), "w");
          if (!f) return 1;
          for (double at = double(t); at < double(t) + seconds * 1e9; at += stage::kImuStep) {
            const stage::Sample s = feel(int64_t(at), me.pose(int64_t(at - stage::kImuStep)), me.pose(int64_t(at)), stage::kImuStep * 1e-9);
            fprintf(f, "g %lld %.7g %.7g %.7g\n", (long long)s.t, s.g[0], s.g[1], s.g[2]);
          }
          fclose(f);
          rename((std::string(file) + ".part").c_str(), file);
        } else if (!me.obey(line, t)) {
          fprintf(stderr, "stage-person: %s?\n", line.c_str());
        }
      }
    }
    // Time, always a little ahead of the clock.
    for (const int64_t until = stage::now() + 4000000; t < until; t += int64_t(stage::kPoseStep)) {
      if (me.kind == "follow") me.step(stage::kPoseStep * 1e-9);
      const Quat q = me.at(t);
      const Vec3 at = eis::rotate(q, {0, 0, arm});
      const uint64_t n = shared->poses.load(std::memory_order_relaxed);
      shared->pose[n % stage::kPoses] = {t, {q.w, q.x, q.y, q.z}, {at.x, at.y, at.z}};
      shared->poses.store(n + 1, std::memory_order_release);
      if (t >= next_imu) {
        const uint64_t k = shared->samples.load(std::memory_order_relaxed);
        shared->sample[k % stage::kSamples] = feel(t, last_imu, q, (double(t) - last_imu_t) * 1e-9);
        shared->samples.store(k + 1, std::memory_order_release);
        last_imu = q, last_imu_t = double(t);
        next_imu += int64_t(stage::kImuStep);
      }
    }
    usleep(1500);
  }
}
