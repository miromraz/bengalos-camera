// SPDX-License-Identifier: GPL-2.0-or-later
// sunfish-pano: stitch a set of frames, print the capture plan, guide a capture
// live or replay a recorded one.  Protocol: PANO.md.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <future>
#include <iostream>
#include <unistd.h>

#include "../../../hdrplus/src/json.h"
#include "pano.hpp"

using hdrplus::Json;

static const char* kUsage =
    "usage: sunfish-pano DIR|- -o OUT.jpg [--sphere|--film] [--focal-px F] [--max-input PX]\n"
    "                    [--max-width PX] [--no-exposure] [--no-crop]\n"
    "       sunfish-pano --plan [--sphere] [--hfov DEG] [--vfov DEG] [--sweep DEG]\n"
    "       sunfish-pano --guide DIR [--sphere] [--calibration FILE] [--hfov ..] [--sweep ..]\n"
    "       sunfish-pano --replay FILE   (a sweep-*.jsonl from BENGALOS_CAMERA_LOG_DIR)\n";

static int fail(const std::string& why) {
  std::string clean;
  for (char c : why) clean += c == '"' || c == '\\' || uint8_t(c) < 32 ? '\'' : c;
  printf("{\"ok\":false,\"error\":\"%s\"}\n", clean.c_str());
  return 1;
}

static bool addFrame(const std::string& line, const std::string& dir, std::vector<std::string>* files,
                     std::vector<pano::Frame>* frames, std::string* err) {
  Json j;
  if (!Json::parse(line, &j, err)) return false;
  if (!j.has("file") || j.at("file").t != Json::Str) {
    *err = "frame line without \"file\": " + line;
    return false;
  }
  const std::string& name = j.at("file").s;
  files->push_back(name.empty() || name[0] == '/' || dir.empty() ? name : dir + "/" + name);
  pano::Frame f;
  if (j.has("yaw") && j.has("pitch")) {
    f.has_hint = true;
    f.hint = {j.at("yaw").num(), j.at("pitch").num(), j.has("roll") ? j.at("roll").num() : 0};
  }
  if (j.has("twist") && j.at("twist").a.size() == 3) {
    const auto& t = j.at("twist").a;
    f.twist = {t[0].num(), t[1].num(), t[2].num()};
  }
  frames->push_back(std::move(f));
  return true;
}

struct View {
  bool sphere = false;
  // Portrait frame of the rear camera: 3024 x 4032 at 3129 px focal length.
  double hfov = 51.6, vfov = 65.6, sweep = 360;
};

// One live or replayed capture: takes the lines of stdin, returns what to say.
class Session {
 public:
  Session(const View& view, const eis::AxisMap& axes, const std::string& dir)
      : view_(view), guide_(view.hfov, view.vfov, view.sphere, axes, view.sweep), dir_(dir) {}
  pano::Guide& guide() { return guide_; }

  std::string feed(const std::string& line) {
    long long t;
    double x, y, z;
    char kind;
    if (sscanf(line.c_str(), "%c %lld %lf %lf %lf", &kind, &t, &x, &y, &z) == 5 && (kind == 'g' || kind == 'a'))
    {
      const std::string out = kind == 'g' ? guide_.gyro(t, {x, y, z}) : guide_.accel(t, {x, y, z});
      return out.empty() && !waiting_.empty() && !guide_.early(waiting_[0].second) ? next() : out;
    }
    if (line == "# rest") guide_.rested();  // sunfish-imu
    Json j;
    std::string err;
    if (line.empty() || line[0] != '{' || !Json::parse(line, &j, &err)) return "";
    if (j.has("exposure")) guide_.exposure(j.at("exposure").num());
    if (j.has("readout")) guide_.readout(j.at("readout").num());
    if (j.has("grabbed")) guide_.grabbed(int(j.at("grabbed").num(-1)), j.has("t") ? atoll(j.at("t").s.c_str()) : 0);
    if (j.has("failed")) guide_.captured(int(j.at("failed").num(-1)), false);
    if (j.has("captured") && guide_.captured(int(j.at("captured").num(-1)), true)) {
      std::string name = j.has("file") ? j.at("file").s : "";
      if (name.find_first_of("\"\\") != std::string::npos) name.clear();
      files_.push_back(name);
      write();
    }
    if (j.has("frame") && j.at("frame").t == Json::Str && j.has("t")) return film(j.at("frame").s, atoll(j.at("t").s.c_str()));
    if (j.has("pair") && j.has("q") && j.at("pair").a.size() == 2 && j.at("q").a.size() == 4) {
      const auto& p = j.at("pair").a;
      const auto& q = j.at("q").a;
      guide_.image(atoll(p[0].s.c_str()), atoll(p[1].s.c_str()), {q[0].num(), q[1].num(), q[2].num(), q[3].num()});
      write();  // the correction also moves pictures already taken
    }
    if (j.has("done")) {
      done_ = true;
      while (!waiting_.empty()) next();
    }
    return "";
  }
  bool done() const { return done_; }

  // Compare the newest pictures while the sensor lines keep flowing.  Returns
  // the result as a line for feed(), or nothing yet.
  std::string compare(bool wait) {
    std::string line;
    if (work_.valid() && (wait || work_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)) line = work_.get();
    const auto& shots = guide_.shots();
    if (!view_.sphere) {  // a film: frames that are 8 degrees apart
      if (wait || work_.valid() || shots.empty()) return line;
      if (compared_ >= shots.size()) compared_ = 0;
      const auto &a = shots[compared_], &b = shots.back();
      const eis::Vec3 v = eis::toRotvec(eis::conj(a.q) * b.q);
      if (std::hypot(v.x, v.y) < 8 * 3.14159265358979323846 / 180) return line;
      compared_ = shots.size() - 1;
      work_ = std::async(std::launch::async, compareFiles, dir_ + "/" + files_[a.target], dir_ + "/" + files_[b.target],
                         a, b, guide_.twist(a), guide_.twist(b), view_);
      return line;
    }
    if (!wait && !work_.valid() && compared_ + 1 < files_.size() && files_.size() <= shots.size()) {
      const size_t a = files_.size() - 2, b = a + 1;
      compared_ = b;
      if (!files_[a].empty() && !files_[b].empty())
        work_ = std::async(std::launch::async, compareFiles, dir_ + "/" + files_[a], dir_ + "/" + files_[b],
                           shots[a], shots[b], guide_.twist(shots[a]), guide_.twist(shots[b]), view_);
    }
    return line;
  }

  // False if the list on the disk is not that of now.
  bool write() {
    if (dir_.empty()) return true;
    const std::string path = dir_ + "/frames.jsonl";
    std::ofstream out(path + ".new");
    for (size_t i = 0; i < guide_.shots().size() && (i < files_.size() || !view_.sphere); i++) {
      if (!guide_.known(guide_.shots()[i])) continue;
      const pano::Ypr at = guide_.orientation(guide_.shots()[i]);
      const eis::Vec3 twist = guide_.twist(guide_.shots()[i]);
      const std::string& file = files_[view_.sphere ? i : guide_.shots()[i].target];
      if (!file.empty())
        out << "{\"file\":\"" << file << "\",\"yaw\":" << at.yaw << ",\"pitch\":" << at.pitch
            << ",\"roll\":" << at.roll << ",\"twist\":[" << twist.x << "," << twist.y << "," << twist.z << "]}\n";
    }
    out.close();
    return out && !rename((path + ".new").c_str(), path.c_str());
  }

 private:
  // A frame of the film.  Those that are not needed are deleted; every two
  // degrees the app hears of one for the strip on the screen.
  std::string film(const std::string& name, int64_t t) {
    if (name.empty() || name[0] == '.' || name.find_first_of("/\"\\") != std::string::npos) return "";
    waiting_.push_back({name, t});
    return waiting_.size() > 1 || guide_.early(t) ? "" : next();
  }
  std::string next() {
    const auto [name, t] = waiting_.front();
    waiting_.pop_front();
    if (!guide_.frame(int(files_.size()), t)) {
      if (!dir_.empty()) unlink((dir_ + "/" + name).c_str());
      return "";
    }
    files_.push_back(name);
    if (guide_.shots().size() <= kept_)  // turned back: the frames of the first way are given up
      for (size_t i = 0, s = 0; i < files_.size(); i++) {
        while (s < guide_.shots().size() && size_t(guide_.shots()[s].target) < i) s++;
        if (s < guide_.shots().size() && size_t(guide_.shots()[s].target) == i) continue;
        if (!files_[i].empty() && !dir_.empty()) unlink((dir_ + "/" + files_[i]).c_str());
        files_[i].clear();
      }
    kept_ = guide_.shots().size();
    const double angle = guide_.swept();
    pano::Image now;
    std::string err;
    if (guide_.shots().size() == 1) closing_ = {}, first_ = {}, pano::readJpeg(dir_ + "/" + name, 128, &first_, nullptr, &err);
    else if (view_.sweep >= 360 && std::fabs(angle) >= 320 && pano::readJpeg(dir_ + "/" + name, 128, &now, nullptr, &err) &&
             closing_.next(std::fabs(angle), first_, now))
      return guide_.finish("complete");
    if (guide_.shots().size() > 1 && std::fabs(angle - shown_) < 2) return "";
    shown_ = angle;
    const pano::Ypr at = guide_.orientation(guide_.shots().back());
    char b[200];
    snprintf(b, sizeof(b), "{\"type\":\"strip\",\"angle\":%.2f,\"pitch\":%.2f,\"file\":\"", angle, at.pitch);
    return b + name + "\"}";
  }
  static std::string compareFiles(const std::string& a, const std::string& b, pano::Guide::Shot sa, pano::Guide::Shot sb,
                                  eis::Vec3 twist_a, eis::Vec3 twist_b, const View& view) {
    pano::Image ia, ib;
    std::string err;
    eis::Quat q;
    if (!pano::readJpeg(a, 600, &ia, nullptr, &err) || !pano::readJpeg(b, 600, &ib, nullptr, &err) ||
        !pano::relate(ia, ib, ia.h / 2.0 / std::tan(view.vfov / 2 * 3.14159265358979323846 / 180), &q, twist_a, twist_b))
      return "";
    char s[256];
    snprintf(s, sizeof(s), "{\"pair\":[\"%lld\",\"%lld\"],\"q\":[%.6f,%.6f,%.6f,%.6f]}", (long long)sa.t, (long long)sb.t,
             q.w, q.x, q.y, q.z);
    return s;
  }
  View view_;
  pano::Guide guide_;
  std::string dir_;
  std::vector<std::string> files_;  // sphere: of the guide's shots, in order; film: shots index them
  std::deque<std::pair<std::string, int64_t>> waiting_;  // frames whose gyro has not come yet
  pano::Image first_;  // small, of the film
  pano::Closing closing_;
  double shown_ = 0;
  size_t compared_ = 0, kept_ = 0;
  std::future<std::string> work_;
  bool done_ = false;
};

// Sensor lines, replies and messages of one capture, for --replay.  No pictures.
class Log {
 public:
  void open(const View& view, const eis::AxisMap& axes) {
    const char* dir = getenv("BENGALOS_CAMERA_LOG_DIR");
    if (!dir || !*dir) return;
    const std::string path = std::string(dir) + "/sweep-" + std::to_string(ssize_t(std::chrono::system_clock::now().time_since_epoch() / std::chrono::milliseconds(1))) + ".jsonl";
    const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0 || !(file_ = fdopen(fd, "w"))) return perror(path.c_str());
    char b[200];
    snprintf(b, sizeof(b), "{\"sphere\":%s,\"hfov\":%g,\"vfov\":%g,\"sweep\":%g,\"axes\":\"%s\"}",
             view.sphere ? "true" : "false", view.hfov, view.vfov, view.sweep, axes.str().c_str());
    add("guide", b);
  }
  void add(const char* key, std::string text) {
    if (!file_ || text.empty()) return;
    for (size_t at; (at = text.find("\"/")) != std::string::npos;) {  // names only, no places
      const size_t end = text.find('"', at + 1);
      if (end == std::string::npos) return;
      text.erase(at + 1, text.rfind('/', end) - at);
    }
    const bool json = text[0] == '{';
    if (!json && text.find_first_of("\"\\") != std::string::npos) return;
    const size_t size = text.size() + strlen(key) + 10;
    if ((written_ += size) > 5000000) {
      fclose(file_);
      file_ = nullptr;
      return;
    }
    fprintf(file_, json ? "{\"%s\":%s}\n" : "{\"%s\":\"%s\"}\n", key, text.c_str());
  }
  ~Log() {
    if (file_) fclose(file_);
  }

 private:
  FILE* file_ = nullptr;
  size_t written_ = 0;
};

static void say(const std::string& line) {
  puts(line.c_str());
  fflush(stdout);
}

static int guide(const std::string& dir, const View& view, const std::string& calibration) {
  eis::Calibration cal;
  std::string err;
  if (!calibration.empty() && !cal.load(calibration, &err)) return fail(err);
  if (!std::ofstream(dir + "/frames.jsonl", std::ios::app)) return fail("cannot write " + dir + "/frames.jsonl");
  Session session(view, cal.axes, dir);
  Log log;
  log.open(view, cal.axes);
  say(session.guide().planJson());
  std::string line;
  int aims = 0;
  while (!session.done() && std::getline(std::cin, line)) {
    log.add("in", line);
    const std::string out = session.feed(line);
    if (out.find("\"aim\"") == std::string::npos || aims++ % 3 == 0) log.add("out", out);  // they fill the log
    if (!out.empty()) say(out);
    const std::string seen = session.compare(false);
    if (!seen.empty()) {
      session.feed(seen);
      log.add("in", seen);
      log.add("axes", session.guide().axes());
    }
  }
  const std::string seen = session.compare(true);
  if (!seen.empty()) session.feed(seen), log.add("in", seen);
  log.add("axes", session.guide().axes());
  return session.write() ? 0 : fail("cannot write " + dir + "/frames.jsonl");
}

// Run a recorded sweep through this build's guide.  The sensor lines and the
// measured picture rotations are the recorded ones; the app is simulated, so
// that a guide which asks at other moments still gets its answers.
static int replay(const std::string& path) {
  std::ifstream in(path);
  std::string line, err;
  Json j;
  if (!std::getline(in, line) || !Json::parse(line, &j, &err) || !j.has("guide")) return fail("not a sweep log: " + path);
  const Json& g = j.at("guide");
  View view;
  view.sphere = g.at("sphere").b;
  view.hfov = g.at("hfov").num();
  view.vfov = g.at("vfov").num();
  view.sweep = g.at("sweep").num();
  eis::AxisMap axes;
  if (!axes.parse(g.at("axes").s)) return fail("bad axes in " + path);
  Session session(view, axes, "");
  int recorded = 0, asked = -1;
  long long grab = 0, saved = 0;
  while (std::getline(in, line)) {
    if (!Json::parse(line, &j, &err)) continue;
    if (j.has("out")) recorded += j.at("out").has("type") && j.at("out").at("type").s == "capture";
    if (!j.has("in")) continue;
    const Json& input = j.at("in");
    if (input.t != Json::Str) {
      if (input.has("pair") || input.has("frame")) session.feed(line.substr(line.find(':') + 1, line.rfind('}') - line.find(':') - 1));
      continue;
    }
    const std::string out = session.feed(input.s);
    const long long t = input.s.size() > 2 ? atoll(input.s.c_str() + 2) : 0;
    if (grab && t > grab) session.guide().grabbed(asked), grab = 0;
    if (saved && t > saved) session.guide().captured(asked, true), saved = 0;
    if (out.empty()) continue;
    say(out);
    if (out.find("\"capture\"") != std::string::npos && Json::parse(out, &j, &err)) {
      asked = int(j.at("target").num());
      grab = t + 100000000;
      saved = t + 250000000;
    }
  }
  printf("{\"type\":\"replay\",\"recorded_captures\":%d,\"captures\":%zu,\"found\":%s}\n", recorded,
         session.guide().shots().size(), session.guide().axes().c_str());
  return 0;
}

int main(int argc, char** argv) {
  std::string input, output, calibration, recording;
  pano::Options options;
  bool plan = false, guiding = false, film = false;
  View view;
  double focal = 0;
  int max_input = 1600;
  for (int i = 1; i < argc; i++) {
    const std::string a = argv[i];
    const bool value = i + 1 < argc;
    if (a == "-o" && value) output = argv[++i];
    else if (a == "--sphere") options.sphere = view.sphere = true;
    else if (a == "--film") film = true;
    else if (a == "--plan") plan = true;
    else if (a == "--guide") guiding = true;
    else if (a == "--no-exposure") options.exposure = false;
    else if (a == "--no-crop") options.crop = false;
    else if (a == "--focal-px" && value) focal = atof(argv[++i]);
    else if (a == "--max-input" && value) max_input = atoi(argv[++i]);
    else if (a == "--max-width" && value) options.max_width = atoi(argv[++i]);
    else if (a == "--hfov" && value) view.hfov = atof(argv[++i]);
    else if (a == "--vfov" && value) view.vfov = atof(argv[++i]);
    else if (a == "--sweep" && value) view.sweep = atof(argv[++i]);
    else if (a == "--calibration" && value) calibration = argv[++i];
    else if (a == "--replay" && value) recording = argv[++i];
    else if (input.empty() && (a == "-" || a[0] != '-')) input = a;
    else {
      fputs(kUsage, stderr);
      return 2;
    }
  }
  if (!(view.hfov > 10 && view.hfov < 150 && view.vfov > 10 && view.vfov < 150 && view.sweep >= 30 && view.sweep <= 360)) {
    fputs(kUsage, stderr);
    return 2;
  }
  if (!recording.empty()) return replay(recording);
  if (plan) {
    say(pano::Guide(view.hfov, view.vfov, view.sphere, eis::AxisMap()).planJson());
    return 0;
  }
  if (guiding && !input.empty()) return guide(input, view, calibration);
  if (input.empty() || output.empty()) {
    fputs(kUsage, stderr);
    return 2;
  }

  const auto start = std::chrono::steady_clock::now();
  std::vector<std::string> files;
  std::vector<pano::Frame> frames;
  std::string err, line;
  if (input == "-") {
    while (std::getline(std::cin, line)) {
      if (line.empty()) continue;
      if (line.find("\"done\"") != std::string::npos) break;
      if (!addFrame(line, "", &files, &frames, &err)) return fail(err);
    }
  } else if (std::ifstream list{input + "/frames.jsonl"}) {
    while (std::getline(list, line))
      if (!line.empty() && !addFrame(line, input, &files, &frames, &err)) return fail(err);
  } else {
    std::unique_ptr<DIR, int (*)(DIR*)> dir(opendir(input.c_str()), closedir);
    if (!dir) return fail("cannot open " + input);
    while (dirent* entry = readdir(dir.get())) {
      std::string name = entry->d_name, lower = name;
      for (char& c : lower) c = char(tolower(uint8_t(c)));
      const size_t n = lower.size();
      if ((n > 4 && lower.substr(n - 4) == ".jpg") || (n > 5 && lower.substr(n - 5) == ".jpeg"))
        files.push_back(input + "/" + name);
    }
    std::sort(files.begin(), files.end());
    frames.resize(files.size());
  }
  double reduction = 1;
  pano::Result r;
  bool ok = false;
  if (film) {
    std::vector<pano::Ypr> hints;
    std::vector<eis::Vec3> twists;
    for (const auto& f : frames) {
      if (!f.has_hint) return fail("a film needs the orientation of every frame");
      hints.push_back(f.hint), twists.push_back(f.twist);
    }
    if (!pano::film(files, hints, focal > 0 ? focal : 3129 / 2.0, options, &r, &err, twists)) return fail(err);
  } else {
    if (frames.size() < 2 || frames.size() > 100) return fail("need 2 to 100 frames");
    for (size_t i = 0; i < frames.size(); i++)
      if (!pano::readJpeg(files[i], max_input, &frames[i].image, &reduction, &err)) return fail(err);
    if (focal > 0) options.focal_px = focal / reduction;  // given at the file's size
    const bool hinted = std::all_of(frames.begin(), frames.end(), [](const auto& f) { return f.has_hint; });
    options.force = hinted && options.sphere;
    ok = pano::stitch(frames, options, &r, &err);
    if (!ok && !options.sphere) {
      // Wrong hints must not cost the sweep: neighbours overlap, the pictures do.
      for (auto& f : frames) f.has_hint = false;
      ok = pano::stitch(frames, options, &r, &err);
      // Pictures that fit badly (near things, movement) must not cost it either.
      for (auto& f : frames) f.has_hint = hinted;
      options.force = hinted;
      ok = ok || (hinted && pano::stitch(frames, options, &r, &err));
    }
    if (!ok) return fail(err);
  }
  frames.clear();
  if (!pano::writeJpeg(output, r.image, 90, r.xmp, &err)) return fail(err);
  printf("{\"ok\":true,\"width\":%d,\"height\":%d,\"frames\":%zu,\"matches\":%d,\"reprojection_rms_px\":%.3f,"
         "\"coverage\":%.4f,\"focal_px\":%.1f,\"seconds\":%.1f}\n",
         r.image.w, r.image.h, files.size(), r.matches, r.rms_px, r.coverage, r.focal_px * reduction,
         std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
  return 0;
}
