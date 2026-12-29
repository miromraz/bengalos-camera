// SPDX-License-Identifier: GPL-2.0-or-later
// A simulated person sweeps the phone in front of sunfish-pano --guide, over
// the same pipe protocol as the app.  Usage: test_sweep path/to/sunfish-pano
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <deque>
#include <map>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "../../../hdrplus/src/json.h"
#include "pano_synth.hpp"

using eis::Quat;
using eis::Vec3;
using hdrplus::Json;
using pano::Ypr;

static const char* g_tool;
constexpr double kHfov = 51.6;
// A frame of the film: the middle half of a small 192x256 picture.
constexpr int kFilmW = 96, kFilmH = 256;
static double filmFocal() { return 96 / std::tan(kHfov / 2 * kDeg); }

struct Child {
  int in = -1, out = -1;
  pid_t pid = -1;
  std::string rest;
  explicit Child(const std::vector<std::string>& args) {
    int a[2], b[2];
    if (pipe(a) || pipe(b)) abort();
    pid = fork();
    if (!pid) {
      dup2(a[0], 0), dup2(b[1], 1);
      for (int fd : {a[0], a[1], b[0], b[1]}) close(fd);
      std::vector<char*> argv{const_cast<char*>(g_tool)};
      for (const auto& s : args) argv.push_back(const_cast<char*>(s.c_str()));
      argv.push_back(nullptr);
      execv(g_tool, argv.data());
      _exit(127);
    }
    close(a[0]), close(b[1]);
    in = a[1], out = b[0];
    fcntl(out, F_SETFL, O_NONBLOCK);
  }
  // Write a line, wait until the tool has taken it, collect what it says.
  std::vector<Json> say(const std::string& line) {
    const std::string s = line + "\n";
    if (write(in, s.data(), s.size()) != ssize_t(s.size())) return {};
    int left = 1;
    for (int i = 0; i < 20000 && !ioctl(in, FIONREAD, &left) && left; i++) usleep(20);
    usleep(20);
    char buffer[65536];
    ssize_t n;
    while ((n = read(out, buffer, sizeof(buffer))) > 0) rest.append(buffer, size_t(n));
    std::vector<Json> all;
    for (size_t end; (end = rest.find('\n')) != std::string::npos; rest.erase(0, end + 1)) {
      Json j;
      std::string err;
      if (Json::parse(rest.substr(0, end), &j, &err)) all.push_back(j);
    }
    return all;
  }
  int threads() const {
    int n = 0;
    if (DIR* d = opendir(("/proc/" + std::to_string(pid) + "/task").c_str())) {
      while (dirent* e = readdir(d)) n += e->d_name[0] != '.';
      closedir(d);
    }
    return n;
  }
  int finish() {
    say("{\"done\":true}");
    close(in), close(out);
    int status = 0;
    waitpid(pid, &status, 0);
    return status;
  }
};

// How the raw stream relates to the upright picture (x right, y down, z ahead).
enum Frame { kPhone, kAndroid, kGyroOnlyAndroid };
static Vec3 raw(const Vec3& c, bool android) {
  const double s = android ? 1 : -1;  // Android: x right, y up, z towards the user
  return {s * c.x, s * -c.y, -c.z};
}

struct Walk {
  const char* name;
  double roll;        // 0 upright, +-90 landscape
  double yaw, pitch;  // direction of travel, degrees per second
  double extent;      // how far the person turns
  Frame frame = kPhone;
  double bias = 0.02;   // synthetic angular velocity offset in rad/s
  double back = 0;      // starts the wrong way for this many degrees
  double tilt = 0, lean = 0, returns = 0;  // mistakes, reached at the end of the sweep
  double exposure = 0;  // ms, told to the guide
  double late = 0;      // seconds: how wrong the assumed age of the pictures is
  double lag = 0;       // seconds that the sensor lines arrive late, with the right time in them
};

struct Outcome {
  int captured = 0, strips = 0, aims = 0, wrong = 0, strong = 0, latest_wrong = 0;
  double span = 0, gap = 0, hint = 0, tilt = 0;
  std::string reason, warned;  // why it ended; the red warnings
  bool done = false, stitched = false;
  int width = 0, height = 0;
  std::string hints;
};

static double angle(const Quat& a, const Quat& b) {
  const Vec3 v = eis::toRotvec(eis::conj(a) * b);
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z) / kDeg;
}

static Quat pose(const Walk& w, double t) {
  const double start = 1.0, rate = std::hypot(w.yaw, w.pitch);
  double s = std::max(0.0, t - start);
  s = s < 0.5 ? s * s : s - 0.25;  // gets going within half a second
  double gone = std::min(w.extent, s * rate);
  if (w.back > 0) gone = s * rate < w.back ? -s * rate : std::min(w.extent, s * rate - 2 * w.back);
  auto wave = [t](double hz, double phase) { return std::sin(2 * M_PI * hz * t + phase) - std::sin(phase); };
  Ypr a;
  a.yaw = 0.8 * wave(0.6, 1) + 0.15 * wave(7, 2);
  const double part = gone / w.extent;
  if (w.returns && s * rate > w.extent) gone = std::max(w.extent - w.returns, 2 * w.extent - s * rate);
  a.yaw += gone * w.yaw / rate;
  a.pitch = (w.pitch ? 0 : -3) + w.tilt * part + gone * w.pitch / rate + 1.6 * wave(0.35, 0.5) + 0.2 * wave(6, 1);
  a.roll = w.roll + w.lean * part + 1.8 * wave(0.5, 2) + 0.2 * wave(8, 0);
  // Built up so that a pitch beyond 90 degrees goes over the top.
  return pano::fromYpr(a);
}

static void line(char* b, size_t n, char kind, double t, const Vec3& v) {
  snprintf(b, n, "%c %lld %.6f %.6f %.6f", kind, (long long)(t * 1e9) + 5000000000LL, v.x, v.y, v.z);
}

static Outcome sweep(const Walk& w, const std::string& dir, bool sphere = false) {
  Outcome o;
  if (system(("rm -rf " + dir + "; mkdir -p " + dir).c_str())) abort();
  std::vector<std::string> args{"--guide", dir};
  if (sphere) args.push_back("--sphere");
  Child guide(args);
  if (w.bias < 0.002) guide.say("# rest");  // as sunfish-imu, once it knows the rate at rest
  if (w.exposure > 0) guide.say("{\"exposure\":" + std::to_string(w.exposure) + "}");
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0, 1);
  std::vector<Quat> taken;  // the orientation of every picture made
  std::map<std::string, Quat> truth;
  std::deque<std::pair<double, std::string>> writing, sensors;  // when the app has written which frame; when a line arrives
  double film = 0;
  double grab = 0, saved = 0;
  int target = -1;
  std::string file, first;
  Quat free = pano::fromYpr({0, -3, w.roll});  // sphere: follows the dot
  Vec3 turn;
  const double dt = 0.0094;  // the phone delivers 106 Hz when asked for 100
  const double end = sphere ? 400 : 1.5 + (w.extent + 2 * w.back + w.returns) / std::max(1.0, std::hypot(w.yaw, w.pitch));
  std::vector<Quat> past;
  for (double t = 0; t < end && !o.done; t += dt) {
    Quat q0 = sphere ? free : pose(w, t - dt), q = pose(w, t);
    if (sphere) q = free = free * eis::fromRotvec({turn.x * dt, turn.y * dt, turn.z * dt});
    past.push_back(q);
    const Vec3 r = eis::toRotvec(eis::conj(q0) * q), up = eis::rotate(eis::conj(q), {0, -1, 0});
    char b[160];
    Vec3 a = raw({up.x * 9.81 + 0.15 * noise(rng), up.y * 9.81 + 0.15 * noise(rng), up.z * 9.81 + 0.15 * noise(rng)},
                 w.frame == kAndroid);
    Vec3 g = raw({r.x / dt, r.y / dt, r.z / dt}, w.frame != kPhone);
    g = {g.x + w.bias, g.y + w.bias, g.z + w.bias};
    line(b, sizeof(b), 'a', t, a);
    sensors.push_back({t + w.lag, b});
    line(b, sizeof(b), 'g', t, g);
    sensors.push_back({t + w.lag, b});
    std::vector<Json> said;
    for (; !sensors.empty() && sensors[0].first <= t; sensors.pop_front())
      for (auto& j : guide.say(sensors[0].second)) said.push_back(j);
    if (!sphere && t >= film) {
      film = t + 1 / 15.0;  // the slower of the app's two pictures sources
      char name[16];
      snprintf(name, sizeof(name), "f%05zu.jpg", taken.size());
      std::string err;
      pano::writeJpeg(dir + "/" + name, render(kFilmW, kFilmH, filmFocal(), q, 1, unsigned(taken.size())), 90, "", &err);
      truth[name] = q;
      taken.push_back(q);
      snprintf(b, sizeof(b), "{\"frame\":\"%s\",\"t\":\"%lld\"}", name, (long long)((t + w.late) * 1e9) + 5000000000LL);
      writing.push_back({t + 0.12, b});
    }
    if (!writing.empty() && t >= writing[0].first) {
      for (auto& j : guide.say(writing[0].second)) said.push_back(j);
      writing.pop_front();
      for (int i = 0; i < 5000 && guide.threads() > 1; i++) usleep(200);
    }
    if (grab && t >= grab) {
      grab = 0;
      guide.say("{\"grabbed\":" + std::to_string(target) + "}");
      // What the app gets was exposed 80 ms ago.
      const Quat seen = past[past.size() - 1 - std::min(past.size() - 1, size_t((0.08 + w.late) / dt))];
      const pano::Image im = render(252, 336, 126 / std::tan(kHfov / 2 * kDeg), seen, 1, unsigned(taken.size()));
      file = "f" + std::string(taken.size() < 10 ? "0" : "") + std::to_string(taken.size()) + ".jpg";
      std::string err;
      pano::writeJpeg(dir + "/" + file, im, 92, "", &err);
      taken.push_back(seen);
      truth[file] = seen;
      saved = t + 0.15;
    }
    if (saved && t >= saved) {
      saved = 0;
      const int threads = guide.threads();
      guide.say("{\"captured\":" + std::to_string(target) + ",\"file\":\"" + file + "\"}");
      o.captured++;
      // The simulation runs faster than life: give the tool's image check its time.
      usleep(50000);  // a slow machine is long in starting the thread
      for (int i = 0; i < 5000 && guide.threads() > threads; i++) usleep(1000);
    }
    for (const Json& j : said) {
      if (!j.has("type")) continue;
      const std::string type = j.at("type").s;
      if (type == "capture") {
        target = int(j.at("target").num());
        grab = t + 0.1;
      } else if (type == "strip") {
        o.strips++;
        if (first.empty()) first = j.at("file").s;
      } else if (type == "done") {
        o.done = true;
        o.reason = j.has("reason") ? j.at("reason").s : "?";
      } else if (type == "sweep") {
        const std::string hint = j.at("hint").s;
        o.aims++;
        auto note = [&](std::string* all) {
          if (all->find(hint) == std::string::npos) *all += (all->empty() ? "" : ", ") + hint;
        };
        note(&o.hints);
        if (j.at("strong").b) o.strong++, note(&o.warned);
        if (const std::string warn = j.has("warn") ? j.at("warn").s : ""; o.warned.find(warn) == std::string::npos)
          o.warned += (o.warned.empty() ? "" : ", ") + warn;
        // The angle must be the one the person has turned since the first picture.
        if (first.empty()) continue;
        const Vec3 now = eis::rotate(q, {0, 0, 1}), then = eis::rotate(truth[first], {0, 0, 1});
        const double real = (w.pitch ? std::asin(-now.y) - std::asin(-then.y)
                                     : std::remainder(std::atan2(now.x, now.z) - std::atan2(then.x, then.z), 2 * M_PI)) / kDeg;
        if (std::fabs(std::remainder(j.at("angle").num() - real, 360)) > 5) o.wrong++, o.latest_wrong = o.strips;
      } else if (type == "aim") {
        const Json& dot = j.has("dots") ? j.at("dots").a[0] : j;
        const double dx = dot.at("dx").num(), dy = dot.at("dy").num();
        const std::string hint = j.at("hint").s;
        if (o.hints.find(hint) == std::string::npos) o.hints += (o.hints.empty() ? "" : ", ") + hint;
        // Turns towards the dot as drawn, at up to 45 degrees per second.
        const double size = std::hypot(dx, dy), k = std::min(1.0, 45 / std::max(2.5 * size, 1e-6)) * 2.5 * kDeg;
        const double level = std::fabs(pano::toYpr(q).pitch) < 75 ? -std::remainder(pano::toYpr(q).roll - w.roll, 180) * 2 * kDeg : 0;
        turn = {dy * k, dx * k, level};
      }
    }
  }
  if (guide.finish()) o.captured = -1;
  // Compare the logged orientations with the real ones.
  std::ifstream list(dir + "/frames.jsonl");
  std::vector<Quat> hints, seen;
  std::string text, err;
  while (std::getline(list, text)) {
    Json j;
    if (Json::parse(text, &j, &err) && j.has("yaw")) {
      seen.push_back(truth[j.at("file").s]);
      hints.push_back(pano::fromYpr({j.at("yaw").num(), j.at("pitch").num(), j.at("roll").num()}));
    }
  }
  if (!sphere && o.captured == 0) o.captured = int(hints.size());
  if (hints.size() == size_t(o.captured))
    for (size_t i = 0; i < hints.size(); i++) {
      o.hint = std::max(o.hint, angle(eis::conj(hints[0]) * hints[i], eis::conj(seen[0]) * seen[i]));
      if (getenv("SWEEP_DEBUG"))
        printf("  %zu: off %.1f\n", i, angle(eis::conj(hints[0]) * hints[i], eis::conj(seen[0]) * seen[i]));
      const Vec3 a = eis::rotate(eis::conj(hints[i]), {0, -1, 0}), b = eis::rotate(eis::conj(seen[i]), {0, -1, 0});
      o.tilt = std::max(o.tilt, std::acos(std::min(1.0, a.x * b.x + a.y * b.y + a.z * b.z)) / kDeg);
      if (i) {
        const double step = angle(seen[i - 1], seen[i]);
        o.span += step;
        o.gap = std::max(o.gap, step);
      }
    }
  if (o.captured >= 2) {
    const std::string log = dir + "/stitch.json";
    if (!system((std::string(g_tool) + " " + dir + " -o " + dir + "/out.jpg" + (sphere ? " --sphere --max-width 2048" : " --film --focal-px " + std::to_string(filmFocal())) +
                 " > " + log).c_str())) {
      std::ifstream in(log);
      std::getline(in, text);
      Json j;
      if (Json::parse(text, &j, &err)) o.stitched = true, o.width = int(j.at("width").num()), o.height = int(j.at("height").num());
    }
  }
  return o;
}

// The guide itself, fed with a phone that turns to the right without shaking.
struct Turner {
  pano::Guide guide;
  explicit Turner(bool sphere = false) : guide{51.6, 65.6, sphere, eis::AxisMap{}} {}
  double t = 5, yaw = 0, speed = 0;
  Quat held;  // how the phone is held against upright
  bool gyro = true, accel = true;
  std::string said;  // the last message
  std::string step(double target) {
    const double dt = 0.01;
    speed += std::clamp(target - speed, -200 * dt, 200 * dt);
    yaw += speed * dt, t += dt;
    const int64_t ns = int64_t(std::llround(t * 1e9));
    std::string out;
    if (accel) out = guide.accel(ns, raw(eis::rotate(eis::conj(held), {0, -9.81, 0}), false));
    if (gyro) out += guide.gyro(ns, raw(eis::rotate(eis::conj(held), {0, speed * kDeg, 0}), false));
    if (!out.empty()) said = out;
    return out;
  }
  void turn(double target, double seconds, bool film = true) {
    for (int i = 0; i < std::lround(seconds * 100); i++) {
      step(target);
      if (film && i % 3 == 0 && guide.frame(count, int64_t(t * 1e9))) count++;
    }
  }
  int count = 0;
};

static int rules() {
  int failures = 0;
  auto check = [&](bool ok, const char* what) { printf("%-58s %s\n", what, ok ? "ok" : "FAIL"), failures += !ok; };
  auto at = [](double t) { return int64_t(std::llround(t * 1e9)); };
  auto about = [](double yaw) { return pano::fromYpr({yaw, 0, 0}); };
  {
    // A picture pair in which something else moved says that the phone turned the other way.
    Turner p;
    p.turn(0, 1), p.turn(20, 1);
    const double t0 = p.t, y0 = p.yaw;
    p.turn(20, 0.5);
    p.guide.image(at(t0), at(p.t), about(y0 - p.yaw));
    for (int i = 0; i < 3; i++) {
      const double t1 = p.t, y1 = p.yaw;
      p.turn(20, 0.5);
      p.guide.image(at(t1), at(p.t), about(p.yaw - y1));
    }
    p.turn(20, 0.5);
    const double off = p.guide.swept() - (p.yaw - 0);
    printf("  one wrong pair: %.1f degrees off, %s\n", off, p.guide.axes().c_str());
    check(std::fabs(off) < 3 && p.guide.axes().find("\"gyro_turn\":0") != std::string::npos, "one wrong pair does not turn the gyro round");
  }
  {
    Turner p;
    p.turn(0, 1), p.turn(30, 1);
    p.gyro = false, p.turn(30, 0.3);
    p.gyro = true, p.turn(30, 0.5);
    printf("  0.3 s without gyro: %.1f degrees off\n", p.guide.swept() - p.yaw);
    check(std::fabs(p.guide.swept() - p.yaw) < 1.5, "a short hole in the gyro is bridged");
    p.gyro = false, p.turn(30, 0.6);
    check(p.said.find("\"sensor\"") != std::string::npos, "a long one ends the panorama while it lasts");
  }
  for (bool sphere : {false, true}) {
    Turner p(sphere);
    p.turn(0, 1), p.turn(10, 1);
    p.accel = false, p.turn(10, 2.1);
    check(p.said.find("\"sensor\"") != std::string::npos, "without the accelerometer the capture ends");
  }
  {
    Turner p(true);
    while (p.step(0).find("\"capture\"") == std::string::npos) {}
    p.gyro = false, p.turn(30, 0.3);
    p.guide.grabbed(0, at(p.t));  // where was that?
    p.turn(30, 0.4);
    check(p.said.find("\"sensor\"") != std::string::npos, "sphere: a lost gyro ends it");
    p.gyro = true, p.turn(30, 0.1);
    p.guide.captured(0, true);
    check(p.guide.shots().empty() || !p.guide.known(p.guide.shots()[0]), "sphere: a photo from the hole has no place");
  }
  {
    // The picture's time is ahead of the gyro, which comes later with the right stamps.
    Turner p(true);
    while (p.step(0).find("\"capture\"") == std::string::npos) {}
    p.turn(40, 0.3);
    const double early = p.yaw + 40 * 0.1;
    p.guide.grabbed(0, at(p.t + 0.1)), p.turn(40, 0.2), p.guide.captured(0, true);
    const double off = p.guide.orientation(p.guide.shots()[0]).yaw - early;
    printf("  a photo 0.1 s ahead of the gyro: %.2f degrees off\n", off);
    check(std::fabs(off) < 0.5, "a picture waits for the gyro of its time");
  }
  {
    // Panorama closed by its pictures, as in the stock camera: the reference comes again.
    const auto seen = [](double yaw) { return render(kFilmW, kFilmH, filmFocal(), pano::fromYpr({yaw, 0, 0}), 1, unsigned(yaw + 1000)); };
    const pano::Image first = seen(0);
    pano::Closing here, shaken, once;
    double closed = 0, early = 0;
    for (double yaw = 300; yaw < 375 && !closed; yaw += 0.5)
      if (here.next(yaw, first, seen(yaw))) closed = yaw;
    for (double yaw = 300; yaw < 375 && !early; yaw += 0.5)  // the gyro is ahead
      if (once.next(yaw, first, seen(yaw - 25))) early = yaw;
    bool other = false;
    for (double yaw = 300; yaw < 375; yaw += 0.5) other |= shaken.next(yaw, first, seen(yaw + 100));
    printf("  closed at %.1f degrees; gyro 25 degrees ahead: %.1f\n", closed, early);
    check(closed >= 360 && closed < 364 && !early && !other, "a full turn ends when the start comes again");
  }
  {
    // On its side the phone pans up or down.  Turned sideways it says so at once, not after 2.5 degrees.
    Turner p;
    p.held = pano::fromYpr({0, 0, 90});
    p.turn(0, 1);
    std::string warned;
    for (int i = 0; i < 90 && warned.empty(); i++) {
      p.turn(20, 0.01);
      if (p.said.find("\"warn\":\"tilt\"") != std::string::npos) warned = p.said;
    }
    check(warned.find("\"turn\"") != std::string::npos && warned.find("\"vertical\":true") != std::string::npos,
          "swept the wrong way: warned while the arrows show");
    p.turn(20, 1.5);
    check(p.said.find("\"tilt\"") != std::string::npos && p.said.find("done") != std::string::npos, "swept the wrong way: it ends");
  }
  {
    // Every dot that waits is told, so that the app knows when only one is left.
    Turner p(true);
    while (p.step(0).find("\"capture\"") == std::string::npos) {}
    p.guide.grabbed(0, at(p.t)), p.guide.captured(0, true);
    p.turn(90, 2);
    Json j;
    std::string err;
    const bool ok = Json::parse(p.said, &j, &err) && j.has("dots");
    int behind = 0;
    if (ok) for (const Json& dot : j.at("dots").a) behind += dot.at("off").num() > 90;
    check(ok && j.at("dots").a.size() > 3 && behind, "sphere: the dots behind the phone are told as such");
  }
  {
    // 5 degrees one way, then nothing arrives until the phone is 20 degrees the other way.
    Turner p;
    p.turn(0, 1), p.turn(10, 0.5);
    p.turn(-40, 0.75, false);
    p.turn(-10, 0.3);
    printf("  after the hole: %.1f, %s\n", p.yaw, p.said.c_str());
    check(p.said.find("\"slow down\"") != std::string::npos && p.guide.shots().size() == 1, "turning back does not hide a hole in the film");
  }
  {
    // The dot is where the newest sample says, at every sample; the speed limit
    // is that of the last photo's exposure, and 0.4 rad/s before there is one.
    for (double exposure : {8, 30}) {
      Turner p(true);
      auto asked = [&](double speed, double seconds) {
        for (int i = 0; i < std::lround(seconds * 100); i++)
          if (p.step(speed).find("\"capture\"") != std::string::npos) return true;
        return false;
      };
      p.guide.exposure(exposure);
      p.turn(5, 0.1);
      check(asked(5, 1.5), exposure > 25 ? "sphere: first photo in a dim room" : "sphere: first photo in a bright room");
      p.guide.grabbed(0, at(p.t)), p.guide.captured(0, true);
      const double there = p.yaw;
      int silent = 0;
      double lag = 0;
      for (int i = 0; i < 100; i++) {
        Json j;
        std::string err;
        if (!Json::parse(p.step(10), &j, &err) || !j.has("dots")) silent += i > 0;
        else for (const Json& dot : j.at("dots").a)
          if (dot.at("id").num() == 1) lag = std::max(lag, std::fabs(dot.at("dx").num() - (pano::plan(51.6, 65.6)[1].yaw + there - p.yaw)));
      }
      printf("  the dot: %.2f degrees from its place, %d of 100 samples without one\n", lag, silent);
      check(lag < 0.25 && !silent, "sphere: the dot is drawn from the newest sample");
      while (p.yaw < there + pano::plan(51.6, 65.6)[1].yaw - 4) p.step(20);
      check(asked(10, 0.6) == (exposure < 10), "sphere: the last photo's exposure sets the speed limit");
    }
  }
  return failures;
}

// Goes to and fro in front of the tool: what is given up may not fill the disk.
static int files() {
  const std::string dir = "sweep.tmp";
  if (system(("rm -rf " + dir + "; mkdir -p " + dir).c_str())) abort();
  Child guide({"--guide", dir});
  const pano::Image grey{kFilmW, kFilmH, std::vector<uint8_t>(kFilmW * kFilmH * 3, 128)};
  Turner p;
  char b[160];
  int sent = 0;
  for (int i = 0; i < 2000; i++) {
    p.step(i < 100 ? 0 : (i / 250) % 2 ? 20 : -20);
    const Vec3 a = raw({0, -9.81, 0}, false), g = raw({0, p.speed * kDeg, 0}, false);
    line(b, sizeof(b), 'a', p.t, a), guide.say(b);
    line(b, sizeof(b), 'g', p.t, g), guide.say(b);
    if (i % 5) continue;
    std::string err;
    snprintf(b, sizeof(b), "%s/f%05d.jpg", dir.c_str(), sent);
    pano::writeJpeg(b, grey, 80, "", &err);
    snprintf(b, sizeof(b), "{\"frame\":\"f%05d.jpg\",\"t\":\"%lld\"}", sent++, (long long)(p.t * 1e9) + 5000000000LL);
    guide.say(b);
  }
  // Nothing can be written any more: that may not look like success.
  if (symlink("/dev/full", (dir + "/frames.jsonl.new").c_str())) abort();
  const int status = guide.finish();
  int left = 0;
  if (DIR* d = opendir(dir.c_str())) {
    while (dirent* e = readdir(d)) left += strstr(e->d_name, ".jpg") != nullptr;
    closedir(d);
  }
  const bool ok = left < 120 && status;
  printf("to and fro: %d frames, %d left; list not written: status %d  %s\n", sent, left, status, ok ? "ok" : "FAIL");
  return !ok;
}

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  g_tool = argv[1];
  signal(SIGPIPE, SIG_IGN);
  pano::Image map{3072, 1536, std::vector<uint8_t>(3072 * 1536 * 3)};  // the world once, to be quick
  for (int y = 0; y < map.h; y++)
    for (int x = 0; x < map.w; x++) {
      const double yaw = ((x + 0.5) / map.w - 0.5) * 2 * M_PI, v = ((y + 0.5) / map.h - 0.5) * M_PI;
      double rgb[3];
      world({std::cos(v) * std::sin(yaw), std::sin(v), std::cos(v) * std::cos(yaw)}, rgb);
      for (int c = 0; c < 3; c++) map.rgb[(size_t(y) * map.w + x) * 3 + c] = uint8_t(std::clamp(rgb[c], 0.0, 255.0));
    }
  g_picture = std::move(map);
  const Walk walks[] = {
      {"upright, right", 0, 20, 0, 120},
      {"upright, left", 0, -20, 0, 120},
      {"landscape +90, up", 90, 0, 15, 50},
      {"landscape +90, down", 90, 0, -15, 50},
      {"landscape -90, up", -90, 0, 15, 50},
      {"landscape -90, down", -90, 0, -15, 50},
      {"full turn right", 0, 22, 0, 400},
      {"full turn left", 0, -22, 0, 400},
      {"slow, 6 deg/s", 0, 6, 0, 60},
      {"upright, rested", 0, 20, 0, 120, kPhone, 0.0005},
      {"starts the wrong way", 0, 15, 0, 100, kPhone, 0.02, 9},
      {"Android frame, upright", 0, 20, 0, 120, kAndroid},
      {"Android frame, landscape", 90, 0, 15, 50, kAndroid},
      {"gyro not remapped, upright", 0, 20, 0, 120, kGyroOnlyAndroid},
      {"gyro not remapped, landscape", 90, 0, -15, 70, kGyroOnlyAndroid},
  };
  int failures = 0;
  if (argc < 3 || !strcmp(argv[2], "rules")) failures += rules() + files();
  printf("%-30s %6s %6s %6s %6s %6s %6s %6s  %s\n", "sweep", "frames", "span", "gap", "wrong%", "hint", "tilt", "red%",
         "result");
  for (const Walk& w : walks) {
    if (argc > 2 && !strstr(w.name, argv[2])) continue;
    const Outcome o = sweep(w, "sweep.tmp");
    const bool full = w.extent >= 360, other = w.frame != kPhone;
    const double wrong = 100.0 * o.wrong / std::max(1, o.aims);
    // A guess nobody has seen.  It is found out while filming, so the hints on the
    // screen are wrong at first, but not the angles that go to the stitcher.
    const bool odd = w.frame == kGyroOnlyAndroid;
    bool ok = o.captured >= 30 && o.span > (full ? 370 : w.extent - 6) && o.gap < (odd ? 20 : 6) && o.stitched &&
              o.strong < 0.02 * o.aims && o.tilt < 4 && o.hint < 6 &&
              o.reason == (full ? "complete" : "");
    // In the other frames the pictures may take some 20 degrees to correct the map.
    ok = ok && (odd || (other ? o.latest_wrong <= 10 : wrong < 5));
    ok = ok && (w.pitch ? o.width < o.height * 1.2 && o.width > 150 : o.width > o.height * 1.1);
    if (full) ok = ok && o.width > 5 * o.height / 2;
    printf("%-30s %6d %6.0f %6.1f %6.0f %6.1f %6.1f %6.0f  %s%dx%d (%s)\n", w.name, o.captured, o.span, o.gap, wrong,
           o.hint, o.tilt, 100.0 * o.strong / std::max(1, o.aims), ok ? "ok " : "FAIL ", o.width, o.height, o.hints.c_str());
    fflush(stdout);
    failures += !ok;
  }
  // The stock rules: what is warned about in red, what ends the sweep.
  // Two measurements that are not known for the phone: how old a picture is, and
  // with that how much of a starting turn is taken for gyro bias.
  if (argc < 3 || !strcmp(argv[2], "late"))
    for (double late : {-0.05, 0.05})
      for (double speed : {20, 40}) {
        const Outcome o = sweep({"late", 0, speed, 0, 120, kPhone, 0.02, 0, 0, 0, 0, 0, late}, "sweep.tmp");
        const Outcome full = sweep({"late", 0, speed, 0, 400, kPhone, 0.02, 0, 0, 0, 0, 0, late}, "sweep.tmp");
        const bool ok = o.hint < 5 && full.hint < 5 && o.stitched && full.stitched;
        printf("pictures %+.0f ms off, %.0f deg/s: hint error %.1f, full turn %.1f  %s\n", late * 1000, speed, o.hint, full.hint, ok ? "ok" : "FAIL");
        failures += !ok;
      }
  if (argc < 3 || !strcmp(argv[2], "lag")) {
    const Outcome o = sweep({"lag", 0, 20, 0, 120, kPhone, 0.0005, 0, 0, 0, 0, 0, 0, 0.16}, "sweep.tmp");
    const bool ok = o.hint < 0.5 && o.stitched && o.captured > 80;
    printf("sensors 160 ms late: %d frames, hint error %.2f  %s\n", o.captured, o.hint, ok ? "ok" : "FAIL");
    failures += !ok;
  }
  struct { Walk walk; const char *warned, *reason; int frames; bool picture = true; } mistakes[] = {
      {{"brisk, bright", 0, 30, 0, 90}, "", "", 30},
      {{"brisk, 1/50 s", 0, 30, 0, 90, kPhone, 0.02, 0, 0, 0, 0, 20}, "slow down", "", 30},
      {{"fast", 0, 42, 0, 90}, "slow down", "", 20},
      {{"hasty", 0, 90, 0, 170}, "slow down", "", 20},
      {{"far too fast", 0, 170, 0, 170}, "", "slow down", 1},
      {{"tips forward", 0, 15, 0, 110, kPhone, 0.02, 0, -40}, "tilt", "tilt", 30},
      {{"rolls", 0, 15, 0, 110, kPhone, 0.02, 0, 0, 30}, "roll", "roll", 30},
      {{"on its side, turned sideways", 90, 20, 0, 110}, "tilt", "tilt", 2, false},
      {{"turns back", 0, 20, 0, 60, kPhone, 0.02, 0, 0, 0, 45}, "back", "back", 30},
  };
  for (const auto& m : mistakes) {
    if (argc > 2 && !strstr(m.walk.name, argv[2])) continue;
    const Outcome o = sweep(m.walk, "sweep.tmp");
    const bool ok = o.warned.find(m.warned) != std::string::npos && (*m.warned || o.warned.empty() || *m.reason) &&
                    o.reason == m.reason && o.captured >= m.frames && o.stitched == (m.picture && o.captured > 1);
    printf("%-30s %6d frames, warned of '%s', ended by '%s'  %s\n", m.walk.name, o.captured, o.warned.c_str(),
           o.reason.c_str(), ok ? "ok" : "FAIL");
    failures += !ok;
  }
  if (argc < 3 || !strcmp(argv[2], "sphere")) {
    struct { double roll, late; Frame frame; } balls[] = {{0, 0, kPhone}, {90, 0, kPhone}, {0, -0.05, kPhone}, {0, 0.05, kPhone}, {0, 0, kGyroOnlyAndroid}};
    for (const auto& [roll, late, frame] : balls) {
    const Outcome ball = sweep({"sphere", roll, 1, 0, 0, frame, 0.02, 0, 0, 0, 0, 0, late}, "sweep.tmp", true);
    const size_t targets = roll ? pano::plan(65.6, 51.6).size() : pano::plan(51.6, 65.6).size();
    printf("sphere: %d frames, done %d, hint error %.1f, tilt %.1f, %dx%d (%s)\n", ball.captured, ball.done, ball.hint,
           ball.tilt, ball.width, ball.height, ball.hints.c_str());
    if (!ball.done || size_t(ball.captured) != targets || !ball.stitched || ball.tilt > 4) failures++, puts("FAIL");
    }
  }
  if (system("rm -rf sweep.tmp")) return 1;
  printf("test_sweep: %d failures\n", failures);
  return failures != 0;
}
