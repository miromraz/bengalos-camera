// SPDX-License-Identifier: GPL-2.0-or-later
// How a person moves the phone, and what its motion sensor feels of it.
#pragma once
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "../camera-video/pano.hpp"
#include "stage.hpp"

using eis::Quat;
using eis::Vec3;

struct Wave { double hz, phase, size; };
struct Waves {    // a band of random waves with a given rms, in degrees
  std::vector<Wave> w;
  void add(std::mt19937& r, double lo, double hi, double rms, int n = 7) {
    std::uniform_real_distribution<double> u(0, 1);
    for (int i = 0; i < n; i++) w.push_back({lo * std::pow(hi / lo, u(r)), 2 * M_PI * u(r), rms * std::sqrt(2. / n)});
  }
  double at(double t) const {
    double s = 0;
    for (const Wave& v : w) s += v.size * std::sin(2 * M_PI * v.hz * t + v.phase);
    return s;
  }
};

struct Person {
  std::string kind = "still";
  double yaw = 0, pitch = 0, extent = 0, roll = 0, tilt = 0, lean = 0, back = 0, scale = 1, pan = 0;
  bool walking = false, dot = false;
  double dx = 0, dy = 0;
  int64_t from = 0;    // of this command
  Quat start, free;    // where it began; follow: now
  Vec3 speed;
  Waves hand[3], walk[3], sway[3];

  Person(unsigned seed) {
    std::mt19937 r(seed);
    for (int i = 0; i < 3; i++) {
      hand[i].add(r, 7, 11, i == 2 ? .03 : .05);     // tremor
      hand[i].add(r, .4, 3, i == 2 ? .25 : .35);     // sway
      walk[i].add(r, 1.6, 2.2, i == 1 ? .5 : .7, 3);    // steps
      walk[i].add(r, 3.4, 4.4, .25, 3);
      sway[i].add(r, .3, .7, i == 0 ? .5 : 1.0, 3);    // of a slow sweep
      sway[i].add(r, 5, 9, .12, 4);
    }
  }
  // Angles of an open loop movement; continuous where it begins.
  Quat pose(int64_t when) const {
    const double t = (when - from) * 1e-9, ease = std::min(1., std::max(0., t / .5));
    if (kind == "hand") {
      Vec3 v{hand[0].at(t) + (walking ? walk[0].at(t) : 0), hand[1].at(t) + (walking ? walk[1].at(t) : 0),
             hand[2].at(t) + (walking ? walk[2].at(t) : 0)};
      const double k = scale * ease * ease * (3 - 2 * ease) * kDeg, s = std::max(0., t - 2);
      return start * eis::fromRotvec({0, pan * kDeg * (s < 1 ? s * s / 2 : s - .5), 0}) * eis::fromRotvec({v.x * k, v.y * k, v.z * k});
    }
    if (kind == "turn") {
      const double rate = std::max(1e-6, std::hypot(yaw, pitch));
      double s = std::max(0., t - 1), gone;
      s = s < .5 ? s * s : s - .25;
      gone = back > 0 ? s * rate < back ? -s * rate : std::min(extent, s * rate - 2 * back) : std::min(extent, s * rate);
      const double part = std::max(0., gone / extent), k = ease * ease * (3 - 2 * ease);
      pano::Ypr a;
      a.yaw = gone * yaw / rate + k * sway[0].at(t);
      a.pitch = gone * pitch / rate + k * sway[1].at(t) + tilt * part;
      a.roll = roll + k * sway[2].at(t) + lean * part;
      return pano::fromYpr(a);
    }
    return start;
  }
  void step(double dt) {    // follow: towards the dot, at up to 45 degrees a second, with a hand that needs a moment
    const double size = std::hypot(dx, dy), k = dot ? std::min(1., 45 / std::max(2.5 * size, 1e-6)) * 2.5 * kDeg : 0;
    const pano::Ypr now = pano::toYpr(free);
    const double level = std::fabs(now.pitch) < 75 ? -std::remainder(now.roll - roll, 180) * 2 * kDeg : 0;
    const Vec3 wanted{dy * k, dx * k, level};
    const double f = std::min(1., dt / .12);
    speed = {speed.x + (wanted.x - speed.x) * f, speed.y + (wanted.y - speed.y) * f, speed.z + (wanted.z - speed.z) * f};
    free = free * eis::fromRotvec({speed.x * dt, speed.y * dt, speed.z * dt});
  }
  // One command of the kind still, turn, hand or follow, at this moment. False: not one of them.
  bool obey(const std::string& line, int64_t t) {
    std::istringstream in(line);
    std::string what;
    in >> what;
    if (what == "dot") return dot = bool(in >> dx >> dy), true;
    if (what == "nodot") return dot = false, true;
    if (what != "still" && what != "turn" && what != "hand" && what != "follow") return false;
    start = kind == "follow" ? free : pose(t);
    from = t;
    if (what == "turn") {
      roll = tilt = lean = back = 0;
      in >> yaw >> pitch >> extent >> roll >> tilt >> lean >> back;
    } else if (what == "hand") {
      int on = 0;
      scale = 1, pan = 0;
      in >> scale >> on >> pan;
      walking = on;
    } else if (what == "follow") {
      in >> roll;
      free = pano::fromYpr({0, -3, roll});
      speed = {};
      dot = false;
    } else if (pano::Ypr a; in >> a.yaw >> a.pitch >> a.roll) {
      start = pano::fromYpr(a);
    }
    kind = what;
    return true;
  }
  Quat at(int64_t t) const { return kind == "follow" ? free : pose(t); }
};

struct Feel {    // near the part's data sheet, and what the still phone shows
  double bias;
  std::mt19937 rng;
  std::normal_distribution<double> noise{0, 1};
  Feel(double b, unsigned seed) : bias(b), rng(seed) {}
  stage::Sample operator()(int64_t t, const Quat& before, const Quat& after, double dt) {
    const Vec3 w = eis::toRotvec(eis::conj(before) * after), up = eis::rotate(eis::conj(after), {0, -1, 0});
    const Vec3 g = stage::raw({w.x / dt, w.y / dt, w.z / dt}), a = stage::raw({up.x * 9.81, up.y * 9.81, up.z * 9.81});
    const double gn = .0015, an = .05;
    stage::Sample s;
    s.t = t;
    s.g[0] = float(g.x + bias + gn * noise(rng)), s.g[1] = float(g.y + bias + gn * noise(rng)), s.g[2] = float(g.z - bias / 2 + gn * noise(rng));
    s.a[0] = float(a.x + an * noise(rng)), s.a[1] = float(a.y + an * noise(rng)), s.a[2] = float(a.z + an * noise(rng));
    return s;
  }
};
