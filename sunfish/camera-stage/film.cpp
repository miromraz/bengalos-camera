// SPDX-License-Identifier: GPL-2.0-or-later
// stage-film: the same without phone and clock. A simulated person sweeps in front of `sunfish-pano --guide`, in the app's
// protocol; the pictures are drawn as this camera makes them (rolling shutter, blur, noise, distortion, arm's length).
// Leaves what the app would hand to the stitcher in DIR, and in DIR/truth.txt where every picture was taken.
// usage: stage-film PANO SCENE DIR "turn ..."|"follow ROLL" [KEY=VALUE]...
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/wait.h>

#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <thread>

#include "../../../hdrplus/src/json.h"
#include "person.hpp"
#include "scene.hpp"

using hdrplus::Json;

int main(int argc, char** argv) {
  std::map<std::string, double> o = {{"arm", .4}, {"radius", 0}, {"exposure", 10}, {"readout", 31.8}, {"k1", 0}, {"k2", 0}, {"level", 1},
      {"noise", 4e-4}, {"late", 0}, {"bias", .0005}, {"seed", 1}, {"fps", 30}, {"focal", 3129. / 4032}, {"width", 1512}, {"height", 2016}, {"seconds", 200}, {"tell", 1}};
  Scene scene;
  if (argc < 5 || !scene.load(argv[2])) return fprintf(stderr, "usage: stage-film PANO SCENE DIR MOVE [KEY=VALUE]...\n"), 2;
  for (int i = 5; i < argc; i++) {
    const char* e = strchr(argv[i], '=');
    const std::string key(argv[i], e ? size_t(e - argv[i]) : 0);
    if (!o.count(key)) return fprintf(stderr, "stage-film: %s?\n", argv[i]), 2;
    o[key] = atof(e + 1);
  }
  const std::string dir = argv[3], move = argv[4];
  const bool sphere = move.rfind("follow", 0) == 0;
  mkdir(dir.c_str(), 0700);
  // The guide, as the app starts it
  int a[2], b[2];
  if (pipe(a) || pipe(b)) return 1;
  const pid_t pid = fork();
  if (!pid) {
    dup2(a[0], 0), dup2(b[1], 1);
    for (int fd : {a[0], a[1], b[0], b[1]}) close(fd);
    execl(argv[1], argv[1], "--guide", dir.c_str(), sphere ? "--sphere" : nullptr, nullptr);
    _exit(127);
  }
  close(a[0]), close(b[1]);
  fcntl(b[0], F_SETFL, O_NONBLOCK);
  signal(SIGPIPE, SIG_IGN);
  std::string rest;
  std::vector<Json> said;
  auto listen = [&] {
    char buffer[65536];
    ssize_t n;
    while ((n = read(b[0], buffer, sizeof buffer)) > 0) rest.append(buffer, size_t(n));
    for (size_t end; (end = rest.find('\n')) != std::string::npos; rest.erase(0, end + 1)) {
      Json j;
      std::string err;
      if (Json::parse(rest.substr(0, end), &j, &err)) said.push_back(j);
    }
  };
  auto say = [&](const std::string& line) {
    const std::string s = line + "\n";
    if (write(a[1], s.data(), s.size()) != ssize_t(s.size())) return;
    int left = 1;
    for (int i = 0; i < 100000 && !ioctl(a[1], FIONREAD, &left) && left; i++) usleep(20);
    usleep(30);
    listen();
  };
  const unsigned who = unsigned(o["seed"]);
  Person me(who);
  Feel feel(o["bias"], who + 9);
  FILE* truth = fopen((dir + "/truth.txt").c_str(), "w");
  const int64_t zero = 5000000000ll;
  const std::string roll = [&] {
    std::istringstream in(move);
    std::string w, r = "0";
    in >> w;
    if (sphere) in >> r;
    else in >> w >> w >> w >> r;
    return r;
  }();
  me.obey(std::string("still 0 ") + (sphere ? "-3 " : "0 ") + roll, zero);
  // Frames are drawn when everything else has happened: their paths are known then.
  struct Job { std::string name; int64_t end; bool film; };
  const int W = int(o["width"]), H = int(o["height"]);
  std::map<int64_t, Quat> path;    // each ms
  std::mt19937 rng(5);
  std::vector<float> dust(65536);    // noise and tone from tables: a sweep has 500 million values
  std::normal_distribution<float> gauss(0, 1);
  for (float& v : dust) v = gauss(rng);
  std::vector<uint8_t> tone(8193);
  std::vector<float> grain(8193);
  for (int i = 0; i <= 8192; i++) {
    const double v = i / 8192.;
    tone[size_t(i)] = uint8_t(255 * (v <= .0031308 ? 12.92 * v : 1.055 * std::pow(v, 1 / 2.4) - .055) + .5);
    grain[size_t(i)] = float(std::sqrt(o["noise"] * v + 2e-6));
  }
  auto quatAt = [&](double t) {
    auto i = path.lower_bound(int64_t(t));
    if (i == path.end()) return path.rbegin()->second;
    if (i == path.begin()) return i->second;
    const auto j = std::prev(i);
    return eis::slerp(j->second, i->second, (t - double(j->first)) / double(i->first - j->first));
  };
  const double exposure = o["exposure"] * 1e6, readout = o["readout"] * 1e6, arm = o["arm"], radius = o["radius"], k1 = o["k1"], k2 = o["k2"];
  auto draw = [&](const std::string& name, int64_t end, bool film) {
    const int w = film ? H * 3 / 8 : W, h = H;    // the middle half of the picture, upright
    const double f = o["focal"] * H;
    pano::Image im{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
    fprintf(truth, "%s %lld", name.c_str(), (long long)end);
    const Quat mid = quatAt(double(end) - readout / 2 - exposure / 2);
    fprintf(truth, " %.7f %.7f %.7f %.7f\n", mid.w, mid.x, mid.y, mid.z);
    const Vec3 v = eis::toRotvec(eis::conj(quatAt(double(end) - readout / 2 - exposure)) * quatAt(double(end) - readout / 2));
    const int steps = std::min(12, std::max(1, int(std::ceil(std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z) * f / 1.5))));
    std::vector<std::thread> crew;
    const unsigned seed = rng();
    const float level = float(o["level"]);
    for (int part = 0; part < 4; part++)
      crew.emplace_back([&, part] {
        uint32_t dice = seed + unsigned(part) * 7919u;
        for (int x = part; x < w; x += 4) {
          // The sensor's lines are the upright picture's columns: its first line is the right one (upright x = -native y).
          const double line = 1 - (x + .5 - w / 2. + W / 2.) / W;
          std::vector<Quat> q;
          std::vector<Vec3> p;
          for (int k = 0; k < steps; k++) {
            q.push_back(quatAt(double(end) - readout + line * readout - exposure * (k + .5) / steps));
            p.push_back(eis::rotate(q.back(), {0, 0, arm}));
          }
          for (int y = 0; y < h; y++) {
            double nx = (x + .5 - w / 2.) / f, ny = (y + .5 - h / 2.) / f;
            const double r = nx * nx + ny * ny, s = 1 + r * (k1 + r * k2);
            const double len = std::sqrt(r * s * s + 1);
            const Vec3 d{nx * s / len, ny * s / len, 1 / len};
            float c[3] = {};
            for (int k = 0; k < steps; k++) {
              Vec3 g = eis::rotate(q[size_t(k)], d);
              if (radius > 0) {    // the wall
                const Vec3& at = p[size_t(k)];
                const double e = at.x * g.x + at.y * g.y + at.z * g.z, far = std::sqrt(e * e - arm * arm + radius * radius) - e;
                g = {at.x + far * g.x, at.y + far * g.y, at.z + far * g.z};
              }
              scene.see(g, c, level / float(steps));
            }
            for (int i = 0; i < 3; i++) {
              dice = dice * 1664525u + 1013904223u;
              const float v = std::min(1.f, c[i]) + dust[dice >> 16] * grain[size_t(std::min(1.f, c[i]) * 8192)];
              im.rgb[(size_t(y) * w + x) * 3 + i] = tone[size_t(std::min(1.f, std::max(0.f, v)) * 8192 + .5f)];
            }
          }
        }
      });
    for (auto& t : crew) t.join();
    std::string err;
    pano::writeJpeg(dir + "/" + name, im, 90, "", &err);
  };
  std::deque<std::pair<int64_t, std::string>> writing;
  std::map<std::string, int> hints;
  int64_t t = zero, frame = zero, grab = 0, began = zero + 1300000000ll;
  int target = -1, count = 0, films = 0;
  bool done = false, moving = false;
  std::string reason = "finished", hint;
  if (o["bias"] < .002) say("# rest");
  say("{\"exposure\":" + std::to_string(o["exposure"]) + (o["tell"] ? ",\"readout\":" + std::to_string(o["readout"]) : "") + "}");
  double length = o["seconds"];
  if (!sphere) {
    std::istringstream in(move);
    std::string w;
    double y, p, e;
    in >> w >> y >> p >> e;
    length = 1.3 + 1 + e / std::hypot(y, p) + 1.5;
  }
  Quat last = me.at(t);
  const int64_t imu = 9433962;    // 106 Hz, what the sensor hub delivers for 100
  for (int64_t next = t; !done && double(t - zero) < length * 1e9; t += 1000000) {
    if (!moving && t >= began - 1000000000ll) moving = me.obey(move, t);
    if (me.kind == "follow") me.step(1e-3);
    path[t] = me.at(t);
    if (t >= next) {
      const stage::Sample s = feel(t, last, path[t], double(imu) * 1e-9);
      last = path[t];
      next += imu;
      char line[200];
      snprintf(line, sizeof line, "a %lld %.6g %.6g %.6g", (long long)t, s.a[0], s.a[1], s.a[2]);
      say(line);
      snprintf(line, sizeof line, "g %lld %.6g %.6g %.6g", (long long)t, s.g[0], s.g[1], s.g[2]);
      say(line);
    }
    if (t >= frame && t > zero + 100000000ll) {    // the frame whose readout ends now
      frame = t + int64_t(1e9 / o["fps"]);
      if (!sphere) {
        char name[32], line[128];
        snprintf(name, sizeof name, "f%05d.jpg", films++);
        draw(name, t, true);
        snprintf(line, sizeof line, "{\"frame\":\"%s\",\"t\":\"%lld\"}", name, (long long)(t + int64_t(o["late"] * 1e6)));
        writing.push_back({t + 120000000ll, line});
      }
    }
    if (grab && t >= grab) {    // the picture on the screen is this old; its JPEG takes a while
      char name[32], line[128];
      snprintf(name, sizeof name, "frame-%03d.jpg", count++);
      draw(name, t - 60000000ll, false);
      say("{\"grabbed\":" + std::to_string(target) + (o["tell"] ? ",\"t\":\"" + std::to_string(t - 60000000ll) + "\"" : "") + "}");
      snprintf(line, sizeof line, "{\"captured\":%d,\"file\":\"%s\"}", target, name);
      writing.push_back({t + 250000000ll, line});
      grab = 0;
    }
    while (!writing.empty() && t >= writing[0].first) say(writing[0].second), writing.pop_front();
    listen();
    for (const Json& j : said) {
      const std::string type = j.has("type") ? j.at("type").s : "";
      if (j.has("hint")) {
        hint = j.at("hint").s + (j.has("strong") && j.at("strong").b ? "!" : "");
        hints[hint]++;
      }
      if (type == "aim") {
        const auto& dots = j.at("dots").a;
        me.dot = !dots.empty();
        if (me.dot) me.dx = dots[0].at("dx").num(), me.dy = dots[0].at("dy").num();
      } else if (type == "capture") {
        target = int(j.at("target").num()), grab = t + 15000000ll;
      } else if (type == "strip") {
        count++;
      } else if (type == "done") {
        done = true, reason = j.at("reason").s;
      }
    }
    said.clear();
  }
  for (auto& w : writing) say(w.second);
  say("{\"done\":true}");
  close(a[1]);
  int status = 0;
  waitpid(pid, &status, 0);
  fclose(truth);
  printf("{\"reason\":\"%s\",\"seconds\":%.1f,\"pictures\":%d,\"status\":%d,\"hints\":{", reason.c_str(), double(t - zero) * 1e-9, count, status);
  const char* comma = "";
  for (auto& h : hints) printf("%s\"%s\":%d", comma, h.first.c_str(), h.second), comma = ",";
  puts("}}");
  return status != 0;
}
