// SPDX-License-Identifier: GPL-2.0-or-later
// Frames are rendered from a world that is a function of direction only, so
// every pixel of the result has a known correct value.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>

#include "pano_synth.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

using eis::Quat;
using eis::Vec3;
using pano::Ypr;

static double angle(const Quat& a, const Quat& b) {
  const Vec3 v = eis::toRotvec(eis::conj(a) * b);
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z) / kDeg;
}

struct Score {
  double psnr, seam, elsewhere;  // seam: mean gradient error on seams / elsewhere
};

// Compare with the world seen through the result's own geometry.  turn takes
// result directions to world directions (the absolute orientation is free).
static Score score(const pano::Result& r, bool sphere, const Quat& turn) {
  const int w = r.image.w, h = r.image.h;
  std::vector<double> diff(size_t(w) * h, 0);
  std::vector<char> valid(size_t(w) * h, 0);
  double sum[3] = {}, ref[3] = {}, n = 0;
  std::vector<float> truth(size_t(w) * h * 3);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const uint8_t* p = &r.image.rgb[(size_t(y) * w + x) * 3];
      const double yaw = (x + r.left + 0.5 - r.center_x) / r.scale, v = (y + r.top + 0.5 - r.center_y) / r.scale;
      Vec3 d = sphere ? Vec3{std::cos(v) * std::sin(yaw), std::sin(v), std::cos(v) * std::cos(yaw)}
                      : Vec3{std::sin(yaw), v, std::cos(yaw)};
      const double len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
      double rgb[3];
      world(eis::rotate(turn, {d.x / len, d.y / len, d.z / len}), rgb);
      const size_t at = size_t(y) * w + x;
      for (int c = 0; c < 3; c++) truth[at * 3 + c] = float(rgb[c]);
      if (p[0] || p[1] || p[2]) {
        valid[at] = 1;
        for (int c = 0; c < 3; c++) sum[c] += p[c], ref[c] += rgb[c];
        n++;
      }
    }
  double error = 0;
  for (size_t at = 0; at < valid.size(); at++) {
    if (!valid[at]) continue;
    for (int c = 0; c < 3; c++) {
      // one global exposure per channel is unobservable
      const double e = r.image.rgb[at * 3 + c] * ref[c] / sum[c] - truth[at * 3 + c];
      error += e * e;
      diff[at] += e / 3;
    }
  }
  Score s{10 * std::log10(255.0 * 255.0 * 3 * n / std::max(error, 1e-9)), 0, 0};
  // A visible seam is a step in the error image.
  double ns = 0, ne = 0;
  for (int y = 0; y + 1 < h; y++)
    for (int x = 0; x + 1 < w; x++) {
      const size_t at = size_t(y) * w + x;
      if (!valid[at] || !valid[at + 1] || !valid[at + w]) continue;
      // step across three pixels, so a resampled edge counts in full
      if (x + 3 >= w || y + 3 >= h || !valid[at + 3] || !valid[at + 3 * size_t(w)]) continue;
      const double g = std::fabs(diff[at + 3] - diff[at]) + std::fabs(diff[at + 3 * size_t(w)] - diff[at]);
      if (r.seam[at]) s.seam += g, ns++;
      else s.elsewhere += g, ne++;
    }
  s.seam = ns ? s.seam / ns : 0;
  s.elsewhere /= std::max(ne, 1.0);
  return s;
}

// Rotation from the result frame to the world, fitted on the frame rotations.
static Quat gauge(const pano::Result& r, const std::vector<Quat>& truth) {
  Quat turn = truth[0] * eis::conj(r.rotations[0]);
  for (int it = 0; it < 5; it++) {
    Vec3 sum;
    for (size_t i = 0; i < truth.size(); i++) {
      const Vec3 v = eis::toRotvec(truth[i] * eis::conj(turn * r.rotations[i]));
      sum.x += v.x / truth.size(), sum.y += v.y / truth.size(), sum.z += v.z / truth.size();
    }
    turn = eis::fromRotvec(sum) * turn;
  }
  return turn;
}

// A sweep over a real scene as a hand would do it: turning at 20 degrees per
// second round a point 0.4 m behind the phone, with wobble, changing exposure,
// motion blur and somebody walking through.  The scene is the equirectangular
// picture: ground 1.5 m below, everything else 8 m away.
static pano::Image snapshot(const Ypr& a, const Ypr& speed, double gain, double walker, int w, int h, double f) {
  pano::Image im{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
  std::mt19937 rng(unsigned(walker * 100));
  std::normal_distribution<double> noise(0, 1.5);
  std::vector<float> sum(im.rgb.size());
  const int kBlur = 5;
  for (int k = 0; k < kBlur; k++) {
    const double t = (k - 2) * 0.02 / kBlur;  // 20 ms exposure
    const Quat q = pano::fromYpr({a.yaw + speed.yaw * t, a.pitch + speed.pitch * t, a.roll + speed.roll * t});
    const Vec3 ahead = eis::rotate(q, {0, 0, 1}), at{0.4 * ahead.x, 0.4 * ahead.y, 0.4 * ahead.z};
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++) {
        const double px = (x + 0.5 - w / 2.0) / f, py = (y + 0.5 - h / 2.0) / f, len = std::sqrt(px * px + py * py + 1);
        const Vec3 d = eis::rotate(q, {px / len, py / len, 1 / len});
        double far = 8;
        if (d.y > 0) far = std::min(far, (1.5 - at.y) / d.y);
        const Vec3 p{at.x + far * d.x, at.y + far * d.y, at.z + far * d.z};
        double rgb[3];
        world(p, rgb);
        // The walker: 0.5 m wide, 1.7 m tall, 5 m away.
        const double side = std::atan2(p.x, p.z) / kDeg - walker, up = std::atan2(p.y, std::hypot(p.x, p.z)) / kDeg;
        if (std::fabs(side) < 3 && up > -3 && up < 16) rgb[0] = 170, rgb[1] = up < 5 ? 40 : 60, rgb[2] = 60;
        for (int c = 0; c < 3; c++) sum[(size_t(y) * w + x) * 3 + c] += float(rgb[c] / kBlur);
      }
  }
  for (size_t i = 0; i < sum.size(); i++)
    im.rgb[i] = uint8_t(std::min(255.0, std::max(0.0, sum[i] * gain + noise(rng))));
  return im;
}

static int scene(const char* picture, const std::string& out, int w) {
  const int h = w / 3 * 4;
  const double f = w / 2.0 / std::tan(25.8 * kDeg);
  std::string err;
  if (!pano::readJpeg(picture, 0, &g_picture, nullptr, &err)) return puts(err.c_str()), 1;
  struct { const char* name; double yaw, pitch, roll, extent; } sweeps[] = {
      {"right-180", 1, 0, 0, 180}, {"left-full", -1, 0, 0, 376}, {"up-on-its-side", 0, 1, 90, 60}};
  for (const auto& s : sweeps) {
    const std::string dir = out + "/" + s.name;
    if (system(("mkdir -p " + dir).c_str())) return 1;
    std::ofstream list(dir + "/frames.jsonl");
    std::vector<std::string> files;
    std::vector<Ypr> hints;
    std::mt19937 rng(3);
    std::normal_distribution<double> off(0, 0.1);
    for (double gone = 0; gone < s.extent; gone += 0.67) {  // 20 degrees per second at 30 frames
      const double t = gone / 20, sway = 1.6 * std::sin(t * 2.2);
      const Ypr a{(s.yaw ? s.yaw * gone : sway) + off(rng), (s.pitch ? gone - 10 : sway - 2) + off(rng),
                  s.roll + 1.8 * std::sin(t * 3 + 1) + off(rng)};
      char name[16];
      snprintf(name, sizeof(name), "f%05zu.jpg", files.size());
      const Ypr hint{a.yaw + 0.3 * t + 0.2 * off(rng), a.pitch + 0.5, a.roll - 0.5};
      if (!pano::writeJpeg(dir + "/" + name, snapshot(a, {s.yaw * 20, s.pitch * 20, 0}, 1 + 0.12 * std::sin(t), s.yaw * gone * 0.6 + 6, w / 2, h, f), 90, "", &err))
        return puts(err.c_str()), 1;
      list << "{\"file\":\"" << name << "\",\"yaw\":" << hint.yaw << ",\"pitch\":" << hint.pitch << ",\"roll\":" << hint.roll << "}\n";
      files.push_back(dir + "/" + name), hints.push_back(hint);
    }
    pano::Result r;
    if (!pano::film(files, hints, f, {}, &r, &err)) return printf("%s: %s\n", s.name, err.c_str()), 1;
    if (!pano::writeJpeg(dir + ".jpg", r.image, 92, "", &err)) return puts(err.c_str()), 1;
    printf("%-15s %zu frames, %dx%d, rms %.2f px, coverage %.4f\n", s.name, files.size(), r.image.w, r.image.h, r.rms_px, r.coverage);
    CHECK(r.coverage > 0.95);
  }

  // A whole sphere held 0.4 m out: near things cannot fit, and it must come out all the same.
  std::vector<pano::Frame> ball;
  std::mt19937 rng(3);
  std::normal_distribution<double> off(0, 1);
  for (Ypr a : pano::plan(51.6, 65.6)) {
    a.yaw += off(rng), a.pitch += off(rng), a.roll += 1.2 * off(rng);
    pano::Frame fr;
    fr.image = snapshot(a, {4, 0, 0}, 1 + 0.12 * std::sin(ball.size() * 0.9), -1000, w, h, f);
    fr.has_hint = true;
    fr.hint = {a.yaw + off(rng), a.pitch + 0.7 * off(rng), a.roll + 0.7 * off(rng)};
    ball.push_back(std::move(fr));
  }
  pano::Options o;
  o.sphere = o.force = true;
  o.focal_px = f;
  pano::Result r;
  CHECK(pano::stitch(ball, o, &r, &err) && pano::writeJpeg(out + "/sphere.jpg", r.image, 92, r.xmp, &err));
  printf("%-13s %dx%d rms %.2f px, coverage %.4f\n", "sphere", r.image.w, r.image.h, r.rms_px, r.coverage);
  return 0;
}

// Without arguments: the synthetic world.  With PICTURE OUTDIR [WIDTH]: sweeps
// over an equirectangular photo, frames and results left in OUTDIR to look at.
int main(int argc, char** argv) {
  if (argc > 2) return scene(argv[1], argv[2], argc > 3 ? atoi(argv[3]) : 756);
  const int w = 360, h = 480;
  const double f = w / 2.0 / std::tan(25.8 * kDeg);
  std::string err;

  // --- sweep: no hints, hand-held jitter, exposure drifting ---
  std::vector<pano::Frame> sweep;
  std::vector<Quat> truth;
  const double gains[] = {1.0, 0.82, 1.15, 0.9, 1.2, 0.85};
  for (int i = 0; i < 6; i++) {
    const Ypr a{-75.0 + 30 * i, (i % 2 ? 2.5 : -1.5), (i % 3 - 1) * 2.0};
    truth.push_back(pano::fromYpr(a));
    pano::Frame fr;
    fr.image = render(w, h, f, truth.back(), gains[i], 100 + i);
    sweep.push_back(std::move(fr));
  }
  pano::Options o;
  o.focal_px = f * 1.03;  // wrong on purpose
  pano::Result r;
  CHECK(pano::stitch(sweep, o, &r, &err));
  Quat turn = gauge(r, truth);
  double worst = 0;
  for (size_t i = 0; i < truth.size(); i++) worst = std::max(worst, angle(truth[i], turn * r.rotations[i]));
  // The panorama's own frame must be level: its up is the world's up.
  const Vec3 up = eis::rotate(turn, {0, -1, 0});
  Score s = score(r, false, turn);
  printf("sweep: %dx%d, rms %.2f px, %d matches, focal %.1f (true %.1f), rotation error %.3f deg, "
         "tilt %.2f deg\n       PSNR %.1f dB, seam step %.2f vs %.2f elsewhere\n",
         r.image.w, r.image.h, r.rms_px, r.matches, r.focal_px, f, worst, std::acos(-up.y) / kDeg, s.psnr, s.seam,
         s.elsewhere);
  CHECK(r.rms_px < 1.0 && std::fabs(r.focal_px / f - 1) < 0.01 && worst < 0.3);
  CHECK(-up.y > std::cos(2 * kDeg));
  CHECK(r.image.w > r.scale * 190 * kDeg && r.image.h > r.scale * 50 * kDeg);
  CHECK(s.psnr > 24 && s.seam < 1.6 * s.elsewhere);
  CHECK(r.xmp.empty());

  // negative control: without exposure matching the seams show
  pano::Options flat = o;
  flat.exposure = false;
  pano::Result raw;
  CHECK(pano::stitch(sweep, flat, &raw, &err));
  const Score bad = score(raw, false, gauge(raw, truth));
  printf("       without exposure matching: PSNR %.1f dB, seam step %.2f vs %.2f\n", bad.psnr, bad.seam,
         bad.elsewhere);
  CHECK(bad.psnr < s.psnr - 3 && bad.seam > 1.3 * s.seam);

  // negative control: unrelated frames must be refused
  std::vector<pano::Frame> apart{sweep[0], sweep[5]};
  apart[1].image = render(w, h, f, pano::fromYpr({180, 0, 0}), 1, 5);
  pano::Result none;
  err.clear();
  CHECK(!pano::stitch(apart, o, &none, &err));
  printf("unrelated frames refused: %s\n", err.c_str());

  // --- film: a full turn and a sweep up, frames of the middle strip, a shaking
  // hand, wrong orientations of a drifting gyro, and exposure that creeps ---
  if (system("rm -rf film.tmp; mkdir film.tmp")) return 1;
  struct { const char* name; double step, extent, pitch, roll; } films[] = {
      {"full turn", 0.8, 375, -3, 0}, {"half turn left", -0.8, 180, -3, 0}, {"up, on its side", 0.8, 60, -20, 90},
      {"down, other side", -0.8, 60, 30, -90}};
  for (const auto& c : films) {
    std::vector<std::string> files;
    std::vector<Ypr> hints;
    truth.clear();
    std::mt19937 shake(5);
    std::normal_distribution<double> off(0, 0.12);
    const bool up = c.roll;
    for (double gone = 0; gone < c.extent; gone += std::fabs(c.step)) {
      const double t = gone / 20, along = gone * (c.step < 0 ? -1 : 1), sway = 1.5 * std::sin(t * 2.2), turn = 1.2 * std::sin(t * 3 + 1);
      const Ypr a{(up ? sway : along) + off(shake), c.pitch + (up ? along : sway) + off(shake), c.roll + turn + off(shake)};
      truth.push_back(pano::fromYpr(a));
      hints.push_back({a.yaw + (up ? 0.4 : 3) * t / 9 + off(shake), a.pitch + 0.5, a.roll - 0.5});
      char name[32];
      snprintf(name, sizeof(name), "film.tmp/f%05zu.jpg", files.size());
      files.push_back(name);
      CHECK(pano::writeJpeg(name, render(w / 2, h, f, truth.back(), 1 + 0.12 * std::sin(t * 1.3), unsigned(500 + files.size())), 95, "", &err));
    }
    pano::Options fo;
    pano::Result fr;
    CHECK(pano::film(files, hints, f, fo, &fr, &err));
    worst = 0;
    const Quat to = gauge(fr, truth);
    for (size_t i = 0; i < truth.size(); i++) worst = std::max(worst, angle(truth[i], to * fr.rotations[i]));
    const Vec3 level = eis::rotate(to, {0, -1, 0});
    printf("film, %s: %zu frames, %dx%d, coverage %.4f, rms %.2f px, rotation error %.3f deg", c.name, files.size(), fr.image.w,
           fr.image.h, fr.coverage, fr.rms_px, worst);
    // An open sweep may come out a little too wide: nothing says where it ends.
    CHECK(worst < (c.extent > 360 ? 0.5 : 2) && fr.coverage > 0.97 && fr.lying == up);
    if (up) {
      puts("");
      CHECK(fr.image.h > fr.image.w);
      continue;
    }
    const Score e = score(fr, true, to);
    printf(", tilt %.2f, PSNR %.1f dB\n", std::acos(std::min(1.0, -level.y)) / kDeg, e.psnr);
    CHECK(-level.y > std::cos(1.0 * kDeg) && (c.extent < 360 || e.psnr > 34));
    if (c.extent > 360) CHECK(std::fabs(fr.image.w - 2 * M_PI * fr.scale) < 1.5);
  }
  {
    // 352 degrees along a blank wall: nothing says that the end meets the start.
    std::vector<std::string> files;
    std::vector<Ypr> hints;
    for (int i = 0; i <= 88; i++) {
      files.push_back("film.tmp/wall" + std::to_string(i) + ".jpg"), hints.push_back({4.0 * i, 0, 0});
      CHECK(pano::writeJpeg(files.back(), {w / 2, h, std::vector<uint8_t>(size_t(w / 2) * h * 3, 128)}, 90, "", &err));
    }
    pano::Result wall;
    CHECK(pano::film(files, hints, f, {}, &wall, &err));
    const double degrees = wall.image.w / wall.scale / kDeg;
    printf("film, 352 degrees of blank wall: %.1f degrees wide\n", degrees);
    CHECK(degrees > 355 && degrees < 360.5);
  }
  // Almost and just over a full turn with a gyro whose zero is off by 0.46 deg/s: the angles
  // are 27 degrees wrong at the end, and only the pictures say where the start comes again.
  // Told 318 degrees: the stock camera looks for the start from 300 on.
  for (const auto& [extent, drift] : {std::pair{356.0, -27.0}, {349.0, 27.0}, {368.0, -27.0}, {356.0, -38.0}}) {
    std::vector<std::string> files;
    std::vector<Ypr> hints;
    truth.clear();
    for (double gone = 0; gone <= extent; gone += 0.8) {
      const Ypr a{-gone, -3 + 1.5 * std::sin(gone / 9), 1.2 * std::sin(gone / 7 + 1)};
      truth.push_back(pano::fromYpr(a));
      hints.push_back({a.yaw - drift * gone / extent, a.pitch, a.roll});
      files.push_back("film.tmp/turn" + std::to_string(files.size()) + ".jpg");
      CHECK(pano::writeJpeg(files.back(), render(w / 2, h, f, truth.back(), 1, unsigned(files.size())), 95, "", &err));
    }
    pano::Result fr;
    CHECK(pano::film(files, hints, f, {}, &fr, &err));
    const Quat to = gauge(fr, truth);
    worst = 0;
    for (size_t i = 0; i < truth.size(); i++) worst = std::max(worst, angle(truth[i], to * fr.rotations[i]));
    const double degrees = fr.image.w / fr.scale / kDeg;
    printf("film, %.0f degrees that the gyro calls %.0f: %.1f wide, rotation error %.2f\n", extent, extent + drift, degrees, worst);
    CHECK(worst < 1.5 && degrees < 360.5 && degrees > 355);
  }
  {
    // 356 degrees that the gyro calls 329, on an arm of 0.4 m, all below the horizon 1 m away:
    // few matches are the only good one, and still the start may not be there twice.  Frames as
    // small as the phone's.
    const double focal = 96 / std::tan(25.8 * kDeg);
    pano::Image scene{1536, 768, std::vector<uint8_t>(1536 * 768 * 3)};
    for (int y = 0; y < scene.h; y++)
      for (int x = 0; x < scene.w; x++) {
        const double yaw = ((x + 0.5) / scene.w - 0.5) * 2 * M_PI, v = ((y + 0.5) / scene.h - 0.5) * M_PI;
        double rgb[3];
        world({std::cos(v) * std::sin(yaw), std::sin(v), std::cos(v) * std::cos(yaw)}, rgb);
        for (int c = 0; c < 3; c++) scene.rgb[(size_t(y) * scene.w + x) * 3 + c] = uint8_t(rgb[c]);
      }
    g_picture = std::move(scene);
    std::vector<std::string> files;
    std::vector<Ypr> hints;
    for (double gone = 0; gone <= 356; gone += 0.8) {
      const Ypr a{-gone, -3 + 1.5 * std::sin(gone / 9), 1.2 * std::sin(gone / 7 + 1)};
      const Quat q = pano::fromYpr(a);
      const Vec3 arm = eis::rotate(q, {0, 0, 0.4});
      pano::Image im = render(96, 256, focal, q, 1, unsigned(files.size() + 1));
      for (int y = 0; y < im.h; y++)
        for (int x = 0; x < im.w; x++) {
          const double px = (x + 0.5 - 48) / focal, py = (y + 0.5 - 128) / focal, len = std::sqrt(px * px + py * py + 1);
          const Vec3 d = eis::rotate(q, {px / len, py / len, 1 / len});
          const double along = arm.x * d.x + arm.y * d.y + arm.z * d.z, far = std::sqrt(along * along - 0.16 + 1) - along;
          const Vec3 at{arm.x + far * d.x, arm.y + far * d.y, arm.z + far * d.z};
          if (at.y < 0.02) continue;
          double rgb[3];
          world(at, rgb);
          for (int c = 0; c < 3; c++) im.rgb[(size_t(y) * im.w + x) * 3 + c] = uint8_t(rgb[c]);
        }
      hints.push_back({a.yaw + 27 * gone / 356, a.pitch, a.roll});
      files.push_back("film.tmp/near" + std::to_string(files.size()) + ".jpg");
      CHECK(pano::writeJpeg(files.back(), im, 95, "", &err));
    }
    g_picture = {};
    pano::Result fr;
    CHECK(pano::film(files, hints, focal, {}, &fr, &err));
    const double degrees = fr.image.w / fr.scale / kDeg;
    printf("film, 356 degrees with things near by, gyro 329: %.1f wide\n", degrees);
    CHECK(degrees > 359 && degrees < 360.5);
  }
  {
    // 330 degrees in a room that looks the same every 30, with a gyro that is right: the end
    // matches the first frame, and is not the start.
    pano::Image room{3072, 1536, std::vector<uint8_t>(3072 * 1536 * 3)};
    for (int y = 0; y < room.h; y++)
      for (int x = 0; x < room.w; x++) {
        const double yaw = (x % 256 + 0.5) / room.w * 2 * M_PI, v = ((y + 0.5) / room.h - 0.5) * M_PI;
        double rgb[3];
        world({std::cos(v) * std::sin(yaw), std::sin(v), std::cos(v) * std::cos(yaw)}, rgb);
        for (int c = 0; c < 3; c++) room.rgb[(size_t(y) * room.w + x) * 3 + c] = uint8_t(std::clamp(rgb[c], 0.0, 255.0));
      }
    g_picture = std::move(room);
    std::vector<std::string> files;
    std::vector<Ypr> hints;
    for (double gone = 0; gone <= 330; gone += 0.8) {
      hints.push_back({gone, -3 + 1.5 * std::sin(gone / 9), 1.2 * std::sin(gone / 7 + 1)});
      files.push_back("film.tmp/room" + std::to_string(files.size()) + ".jpg");
      CHECK(pano::writeJpeg(files.back(), render(w / 2, h, f, pano::fromYpr(hints.back()), 1, unsigned(files.size())), 95, "", &err));
    }
    g_picture = {};
    pano::Result fr;
    CHECK(pano::film(files, hints, f, {}, &fr, &err));
    const double degrees = fr.image.w / fr.scale / kDeg;
    printf("film, 330 degrees of a room that repeats: %.1f wide\n", degrees);
    CHECK(degrees > 345 && degrees < 357);
  }
  if (system("rm -rf film.tmp")) return 1;

  // --- sphere: the guided set, hints as the gyro would give them ---
  const auto targets = pano::plan(51.6, 65.6);
  // The stock layout for three lenses (rows of 13 10 4, 12 9 3, 11 8 1), and on its side.
  CHECK(pano::plan(46.8, 60).size() == 41 && targets.size() == 36 && pano::plan(55.9, 70.5).size() == 29 &&
        pano::plan(65.6, 51.6).size() == 38);
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> aim(-2.5, 2.5), drift(-3, 3), exposure(0.85, 1.18);
  std::vector<pano::Frame> ball;
  truth.clear();
  for (const Ypr& t : targets) {
    const Ypr actual{t.yaw + aim(rng), std::max(-90.0, std::min(90.0, t.pitch + aim(rng))), aim(rng)};
    truth.push_back(pano::fromYpr(actual));
    pano::Frame fr;
    fr.image = render(w, h, f, truth.back(), exposure(rng), unsigned(200 + ball.size()));
    fr.has_hint = true;
    fr.hint = {actual.yaw + drift(rng), actual.pitch + drift(rng) / 3, actual.roll + drift(rng) / 3};
    ball.push_back(std::move(fr));
  }
  pano::Options so;
  so.sphere = true;
  so.focal_px = f;
  so.max_width = 2048;
  pano::Result sp;
  CHECK(pano::stitch(ball, so, &sp, &err));
  turn = gauge(sp, truth);
  worst = 0;
  for (size_t i = 0; i < truth.size(); i++) worst = std::max(worst, angle(truth[i], turn * sp.rotations[i]));
  s = score(sp, true, turn);
  printf("sphere: %zu shots, %dx%d, coverage %.4f, rms %.2f px, rotation error %.3f deg\n"
         "        PSNR %.1f dB, seam step %.2f vs %.2f elsewhere\n",
         targets.size(), sp.image.w, sp.image.h, sp.coverage, sp.rms_px, worst, s.psnr, s.seam, s.elsewhere);
  CHECK(sp.image.w == 2048 && sp.image.h == 1024 && sp.coverage > 0.999);
  CHECK(sp.rms_px < 1.0 && worst < 0.5);
  CHECK(s.psnr > 23 && s.seam < 1.6 * s.elsewhere);

  // Ended early (first dot and three neighbours): a rectangle without holes, and its place on the sphere.
  {
    std::vector<pano::Frame> few;
    for (int i : {0, 1, 12, 13}) few.push_back(ball[i]);
    pano::Result part;
    CHECK(pano::stitch(few, so, &part, &err));
    size_t black = 0;
    for (size_t i = 0; i < part.image.rgb.size(); i += 3)
      black += !part.image.rgb[i] && !part.image.rgb[i + 1] && !part.image.rgb[i + 2];
    printf("partial sphere: %dx%d at %d,%d, %zu black\n", part.image.w, part.image.h, part.left, part.top, black);
    CHECK(black == 0 && part.image.w > 300 && part.image.h > 300 && part.left > 0 && part.top > 0);
    CHECK(part.xmp.find("CroppedAreaLeftPixels=\"" + std::to_string(part.left) + "\"") != std::string::npos &&
          part.xmp.find("CroppedAreaImageHeightPixels=\"" + std::to_string(part.image.h) + "\"") != std::string::npos &&
          part.xmp.find("FullPanoWidthPixels=\"2048\"") != std::string::npos);
  }

  // XMP survives a JPEG round trip and states the real size.
  CHECK(pano::writeJpeg("sphere.tmp.jpg", sp.image, 92, sp.xmp, &err));
  FILE* file = fopen("sphere.tmp.jpg", "rb");
  std::vector<char> head(4096);
  head.resize(fread(head.data(), 1, head.size(), file));
  fclose(file);
  const std::string text(head.begin(), head.end());
  CHECK(text.find(std::string("http://ns.adobe.com/xap/1.0/") + '\0') != std::string::npos);
  const size_t a = text.find("<x:xmpmeta"), b = text.find("</x:xmpmeta>");
  CHECK(a != std::string::npos && b != std::string::npos);
  for (const char* key : {"GPano:ProjectionType=\"equirectangular\"", "GPano:FullPanoWidthPixels=\"2048\"",
                          "GPano:FullPanoHeightPixels=\"1024\"", "GPano:CroppedAreaImageWidthPixels=\"2048\"",
                          "GPano:CroppedAreaLeftPixels=\"0\"", "GPano:UsePanoramaViewer=\"True\""})
    CHECK(text.find(key) != std::string::npos);
  pano::Image back;
  double reduction = 0;
  CHECK(pano::readJpeg("sphere.tmp.jpg", 512, &back, &reduction, &err));
  CHECK(back.w == 512 && back.h == 256 && reduction == 4);
  // EXIF orientation 6 (as sunfish-shot writes) must turn the picture.
  {
    CHECK(pano::writeJpeg("sphere.tmp.jpg", sweep[0].image, 95, "", &err));
    std::vector<uint8_t> bytes(1 << 20);
    file = fopen("sphere.tmp.jpg", "rb");
    bytes.resize(fread(bytes.data(), 1, bytes.size(), file));
    fclose(file);
    const uint8_t exif[] = {0xff, 0xe1, 0, 34, 'E', 'x', 'i', 'f', 0, 0, 'M', 'M', 0, 42, 0, 0, 0, 8,
                            0,    1,    1, 0x12, 0, 3, 0, 0, 0, 1, 0, 6, 0, 0, 0, 0, 0, 0};
    bytes.insert(bytes.begin() + 2, exif, exif + sizeof(exif));
    file = fopen("sphere.tmp.jpg", "wb");
    fwrite(bytes.data(), 1, bytes.size(), file);
    fclose(file);
    CHECK(pano::readJpeg("sphere.tmp.jpg", 0, &back, &reduction, &err));
    CHECK(back.w == h && back.h == w);
    CHECK(std::abs(back.rgb[(size_t(10) * h + (h - 21)) * 3 + 1] - sweep[0].image.rgb[(size_t(20) * w + 10) * 3 + 1]) < 25);
  }
  remove("sphere.tmp.jpg");

  puts("test_pano ok");
  return 0;
}
