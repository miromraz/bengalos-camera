// SPDX-License-Identifier: GPL-2.0-or-later
// What the simulated person (stage-person) shares with the picture (stagecam) and the motion sensor (stage-imu).
// World and upright picture: x right, y down, z ahead. Times are CLOCK_BOOTTIME ns.
#pragma once
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <string>

#include "../camera-video/eis.hpp"

constexpr double kDeg = M_PI / 180;

namespace stage {

constexpr uint32_t kMagic = 0x53544731;    // "STG1"
constexpr int kPoses = 65536, kSamples = 4096;    // a minute: painting a burst on the phone takes more than ten seconds
constexpr double kPoseStep = 1e6;          // ns
constexpr double kImuStep = 1e9 / 424;     // what the sensor delivers at its full rate

struct Pose { int64_t t; double q[4]; double p[3]; };              // upright camera to world, metres
struct Sample { int64_t t; float g[3], a[3]; };                    // as sunfish-imu prints them
struct Shared {
  uint32_t magic;
  std::atomic<uint64_t> poses, samples;                            // written so far
  Pose pose[kPoses];
  Sample sample[kSamples];
};

inline int64_t now() {
  timespec t;
  clock_gettime(CLOCK_BOOTTIME, &t);
  return t.tv_sec * 1000000000ll + t.tv_nsec;
}
inline Shared* attach(const char* name, bool create) {
  const int fd = shm_open(name, create ? O_RDWR | O_CREAT : O_RDONLY, 0644);
  if (fd < 0) return nullptr;
  if (create && ftruncate(fd, sizeof(Shared))) return nullptr;
  struct stat s;
  void* m = fstat(fd, &s) || size_t(s.st_size) < sizeof(Shared) ? MAP_FAILED
            : mmap(nullptr, sizeof(Shared), create ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, 0);
  close(fd);
  if (m == MAP_FAILED) return nullptr;
  Shared* shared = static_cast<Shared*>(m);
  return create || shared->magic == kMagic ? shared : nullptr;
}
// Between two poses. False outside what is kept.
inline bool poseAt(const Shared& s, double t, eis::Quat* q, double p[3]) {
  const uint64_t n = s.poses.load(std::memory_order_acquire);
  if (n < 2) return false;
  const Pose& last = s.pose[(n - 1) % kPoses];
  const double back = std::ceil((last.t - t) / kPoseStep);
  if (back < 0 || back + 1 >= std::min<uint64_t>(n, kPoses - 64)) return false;
  const Pose& a = s.pose[(n - 1 - uint64_t(back)) % kPoses];
  const Pose& b = s.pose[(n - 1 - uint64_t(std::max(0., back - 1))) % kPoses];
  const double k = b.t > a.t ? (t - a.t) / double(b.t - a.t) : 0;
  *q = eis::slerp({a.q[0], a.q[1], a.q[2], a.q[3]}, {b.q[0], b.q[1], b.q[2], b.q[3]}, k);
  for (int i = 0; i < 3; i++) p[i] = a.p[i] + (b.p[i] - a.p[i]) * k;
  return true;
}
// Upright picture frame to the raw stream of this phone's sensor hub: the Android device frame (x right, y up, z to the
// user) with x and y negated by the registry's .orient.
inline eis::Vec3 raw(const eis::Vec3& c) { return {-c.x, c.y, -c.z}; }

}  // namespace stage
