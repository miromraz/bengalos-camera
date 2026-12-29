// SPDX-License-Identifier: GPL-2.0-or-later
#include "eis.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>

namespace eis {

Quat operator*(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
Quat conj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
static Quat unit(const Quat& q) {
  double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}
Quat fromRotvec(const Vec3& v) {
  double a = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  double s = a < 1e-9 ? 0.5 : std::sin(a / 2) / a;
  return {std::cos(a / 2), v.x * s, v.y * s, v.z * s};
}
Vec3 toRotvec(const Quat& q) {
  double sign = q.w < 0 ? -1 : 1;
  double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  double k = n < 1e-9 ? 2 : 2 * std::atan2(n, q.w * sign) / n;
  return {q.x * k * sign, q.y * k * sign, q.z * k * sign};
}
Vec3 rotate(const Quat& q, const Vec3& v) {
  double tx = 2 * (q.y * v.z - q.z * v.y), ty = 2 * (q.z * v.x - q.x * v.z), tz = 2 * (q.x * v.y - q.y * v.x);
  return {v.x + q.w * tx + q.y * tz - q.z * ty, v.y + q.w * ty + q.z * tx - q.x * tz,
          v.z + q.w * tz + q.x * ty - q.y * tx};
}
Quat slerp(const Quat& a, const Quat& b, double t) {
  Vec3 d = toRotvec(conj(a) * b);
  return a * fromRotvec({d.x * t, d.y * t, d.z * t});
}

Vec3 AxisMap::apply(const Vec3& v) const {
  const double in[3] = {v.x, v.y, v.z};
  return {sign[0] * in[src[0]], sign[1] * in[src[1]], sign[2] * in[src[2]]};
}
Quat AxisMap::apply(const Quat& q) const {
  Vec3 v = apply(Vec3{q.x, q.y, q.z});
  return {q.w, v.x, v.y, v.z};
}
std::string AxisMap::str() const {
  std::string s;
  for (int i = 0; i < 3; i++) {
    if (i) s += ',';
    s += sign[i] < 0 ? '-' : '+';
    s += char('x' + src[i]);
  }
  return s;
}
static int determinant(const AxisMap& m) {
  int parity = (m.src[0] > m.src[1]) + (m.src[0] > m.src[2]) + (m.src[1] > m.src[2]);
  return (parity & 1 ? -1 : 1) * m.sign[0] * m.sign[1] * m.sign[2];
}
bool AxisMap::parse(const std::string& s) {
  AxisMap m;
  int used = 0;
  size_t p = 0;
  for (int i = 0; i < 3; i++) {
    if (p + 2 > s.size() || (s[p] != '+' && s[p] != '-') || s[p + 1] < 'x' || s[p + 1] > 'z') return false;
    m.sign[i] = s[p] == '-' ? -1 : 1;
    m.src[i] = s[p + 1] - 'x';
    used |= 1 << m.src[i];
    p += 2;
    if (i < 2 && (p >= s.size() || s[p++] != ',')) return false;
  }
  if (p != s.size() || used != 7 || determinant(m) != 1) return false;
  *this = m;
  return true;
}
AxisMap AxisMap::rear(int turn) {
  // stream -> device is a turn about z; device -> camera is -y,-x,-z
  static const char* const maps[] = {"-y,-x,-z", "-x,+y,-z", "+y,+x,-z", "+x,-y,-z"};
  AxisMap m;
  m.parse(maps[(turn / 90) & 3]);
  return m;
}
std::vector<AxisMap> AxisMap::candidates() {
  std::vector<AxisMap> all;
  for (int turn = 0; turn < 360; turn += 90) {
    all.push_back(rear(turn));
    all.push_back(all.back());  // front: image x and the lens axis point the other way
    all.back().sign[0] *= -1;
    all.back().sign[2] *= -1;
  }
  return all;
}

int uprightTurn(const Vec3& a) {
  const double g = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
  if (std::fabs(a.y) <= 2 * std::fabs(a.x) || std::fabs(a.y) <= 0.5 * g) return -1;
  return a.y > 0 ? 0 : 180;
}

int StreamTurn::accel(int64_t t, const Vec3& a) {
  if (decided_ >= 0) return decided_;
  const double g = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
  const int now = g > 8.8 && g < 10.8 ? uprightTurn(a) : -1;
  // Two readings with nothing in between do not show a phone held still.
  if (now != candidate_ || t - last_ > 100000000) candidate_ = now, since_ = t;
  last_ = t;
  if (now >= 0 && t - since_ >= 300000000) decided_ = now;
  return decided_;
}

bool Calibration::load(const std::string& path, std::string* err) {
  std::ifstream in(path);
  if (!in) {
    *err = "cannot read " + path;
    return false;
  }
  outdated = true;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream s(line);
    std::string key, value;
    if (!(s >> key) || key[0] == '#') continue;
    s >> value;
    char* end = nullptr;
    double number = strtod(value.c_str(), &end);
    bool numeric = !value.empty() && !*end && std::isfinite(number);
    if (key == "axes" && axes.parse(value)) {
      axes_known = true;
      continue;
    }
    if (key == "stream" && (value == "0" || value == "90" || value == "180" || value == "270")) {
      axes = AxisMap::rear(int(number));
      axes_known = true;
      continue;
    }
    if (key == "version" && value == "2") outdated = false;
    else if (key == "offset_ms" && numeric && std::fabs(number) < 1000) offset_ms = number;
    else if (key == "readout_ms" && numeric && number >= 0 && number < 100) readout_ms = number;
    else if (key == "focal_px" && numeric && number > 0) focal_px = number;
    else if (key == "focal_width" && numeric && number > 0) focal_width = number;
    else {
      *err = path + ": bad line: " + line;
      return false;
    }
  }
  return true;
}
bool Calibration::save(const std::string& path) const {
  std::ofstream out(path);
  out << "version 2\naxes " << axes.str() << "\noffset_ms " << offset_ms << "\nreadout_ms " << readout_ms
      << "\nfocal_px " << focal_px << "\nfocal_width " << focal_width << "\n";
  out.flush();
  return bool(out);
}

void Motion::add(int64_t t_ns, double x, double y, double z) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return;
  if (t_ns > end_) return;
  if (keep_) dropBefore(t_ns - keep_);
  Sample s{t_ns, {x, y, z}, {}};
  if (!samples_.empty()) {
    const Sample& p = samples_.back();
    if (t_ns <= p.t) return;
    double h = (t_ns - p.t) * 0.5e-9;
    s.q = unit(p.q * fromRotvec({(p.w.x + x) * h, (p.w.y + y) * h, (p.w.z + z) * h}));
  }
  samples_.push_back(s);
}
bool Motion::at(double t_ns, Quat* q) const {
  if (samples_.empty()) {
    *q = Quat{};
    return false;
  }
  if (t_ns <= samples_.front().t) {
    *q = samples_.front().q;
    return t_ns == samples_.front().t;
  }
  if (t_ns >= samples_.back().t) {
    *q = samples_.back().q;
    return t_ns == samples_.back().t;
  }
  auto b = std::upper_bound(samples_.begin(), samples_.end(), t_ns,
                            [](double t, const Sample& s) { return t < s.t; });
  auto a = b - 1;
  // A hole longer than 50 ms means samples were lost.
  *q = slerp(a->q, b->q, (t_ns - a->t) / double(b->t - a->t));
  return b->t - a->t <= 50000000;
}
bool Motion::covers(double t0, double t1, double ahead) const {
  auto i = std::lower_bound(samples_.begin(), samples_.end(), t1, [](const Sample& s, double t) { return s.t < t; });
  return i != samples_.end() && samples_.front().t <= t0 && samples_.back().t >= i->t + ahead;
}
void Motion::dropBefore(int64_t t_ns) {
  while (samples_.size() > 2 && samples_[1].t < t_ns) samples_.pop_front();
}
std::vector<Vec3> Motion::steps(double t0, double t1, double step_ns) const {
  std::vector<Vec3> out;
  auto i = std::lower_bound(samples_.begin(), samples_.end(), t0, [](const Sample& s, double t) { return s.t < t; });
  if (i == samples_.end()) return out;
  for (auto last = i; i != samples_.end() && i->t <= t1; ++i)
    if (i->t - last->t >= step_ns) {
      out.push_back(toRotvec(conj(last->q) * i->q));
      last = i;
    }
  return out;
}
void Motion::write(std::ostream& out) const {
  char line[128];
  for (const Sample& s : samples_) {
    snprintf(line, sizeof(line), "g %lld %.7g %.7g %.7g\n", (long long)s.t, s.w.x, s.w.y, s.w.z);
    out << line;
  }
}
bool Motion::load(const std::string& path, std::string* err) {
  std::ifstream in(path);
  if (!in) {
    *err = "cannot read " + path;
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    long long t;
    double x, y, z;
    if (sscanf(line.c_str(), "g %lld %lf %lf %lf", &t, &x, &y, &z) == 4) add(t, x, y, z);
  }
  if (size() < 2) {
    *err = path + ": no gyro samples";
    return false;
  }
  return true;
}

bool Ois::at(double t_ns, double exposure_ns, double* x, double* y) const {
  if (samples.empty() || t_ns > samples.back().t + 30e6) return false;
  const int n = exposure_ns >= 2e6 ? int(exposure_ns / 2e6) : 0;  // 2 ms steps
  *x = *y = 0;
  for (int i = 0; i <= n; i++) {
    const double t = n ? t_ns + (double(i) / n - 0.5) * exposure_ns : t_ns;
    auto b = std::upper_bound(samples.begin(), samples.end(), t,
                              [](double v, const Sample& s) { return v < s.t; });
    const Sample& q = b == samples.end() ? samples.back() : *b;
    const Sample& p = b == samples.begin() ? q : *(b - 1);
    const double k = q.t > p.t ? (t - p.t) / double(q.t - p.t) : 0;
    *x += (p.x + (q.x - p.x) * k) / (n + 1);
    *y += (p.y + (q.y - p.y) * k) / (n + 1);
  }
  return true;
}
bool Ois::load(const std::string& path, std::string* err) {
  std::ifstream in(path);
  if (!in) {
    *err = "cannot read " + path;
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    long long t;
    double x, y;
    if (sscanf(line.c_str(), "o %lld %lf %lf", &t, &x, &y) == 3 && std::isfinite(x) && std::isfinite(y) &&
        (samples.empty() || t > samples.back().t))
      samples.push_back({t, x, y});
  }
  return true;
}

static double length(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
constexpr double kStillAngle = 0.69e-3;  // rad in 1/30 s, about 0.02 rad/s

bool Tuning::load(const std::string& path, std::string* err) {
  const struct { const char* name; double* value; } fields[] = {
      {"crop_margin", &crop_margin}, {"inner_margin", &inner_margin},
      {"history_angle", &history_angle}, {"history_limit", &history_limit},
      {"pan_window_s", &pan_window_s}, {"pan_offset", &pan_offset}, {"pan_slope", &pan_slope},
      {"pan_speed", &pan_speed}, {"pan_entry_level", &pan_entry_level}, {"pan_entry_smooth", &pan_entry_smooth},
      {"lookahead", &lookahead}, {"wide_sigma", &wide_sigma},
      {"protrusion_ref", &protrusion_ref}, {"protrusion_exponent", &protrusion_exponent},
      {"protect_smooth", &protect_smooth}, {"protect_step", &protect_step},
      {"blur_slope", &blur_slope}, {"blur_centre", &blur_centre}, {"blur_linear", &blur_linear},
      {"blur_linear_offset", &blur_linear_offset}, {"blur_switch", &blur_switch}, {"blur_decay", &blur_decay},
      {"blur_follow", &blur_follow}};
  std::ifstream in(path);
  if (!in) {
    *err = "cannot read " + path;
    return false;
  }
  size_t seen = 0;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream s(line);
    std::string name;
    double value;
    if (!(s >> name) || name[0] == '#') continue;
    bool known = false;
    if (s >> value && std::isfinite(value))
      for (const auto& f : fields)
        if (const size_t bit = size_t(1) << (&f - fields); name == f.name && !(seen & bit))
          *f.value = value, known = true, seen |= bit;
    if (!known) {
      *err = path + ": bad line: " + line;
      return false;
    }
  }
  if (seen != (size_t(1) << std::size(fields)) - 1 || crop_margin < 0 || crop_margin > 0.25 || inner_margin < 0 ||
      inner_margin >= crop_margin + 0.01 || lookahead < 3 || lookahead > 30 || wide_sigma <= 0 ||
      protrusion_ref <= 0 || pan_window_s <= 0 || pan_window_s > 5) {
    *err = path + ": a value is missing or out of range";
    return false;
  }
  return true;
}

// The camera down one frame: interpolating 1 ms steps is as good as asking the
// gyro for every mesh point, and far cheaper.
struct Stabilizer::Rows {
  static constexpr int N = 24;
  Quat q[N + 1];
  double x[N + 1], y[N + 1];
};

Stabilizer::Stabilizer(const Config& config, const Motion* motion, const Ois* ois)
    : c_(config), motion_(motion), ois_(ois), protect_smooth_(config.tuning.protect_smooth) {}

Quat Stabilizer::camera(double t_ns) const {
  Quat q;
  motion_->at(t_ns, &q);
  return c_.cal.axes.apply(q);
}

Stabilizer::Rows Stabilizer::rows(double mid_ns, double exposure_ns) const {
  Rows r;
  for (int i = 0; i <= Rows::N; i++) {
    const double t = mid_ns + (double(i) / Rows::N - 0.5) * c_.cal.readout_ms * 1e6;
    r.q[i] = conj(camera(t));
    if (!ois_ || !ois_->at(t, exposure_ns, &r.x[i], &r.y[i])) r.x[i] = r.y[i] = 0;
  }
  return r;
}

// Output pixel to input pixel.
void Stabilizer::point(const Rows& rows, const Quat& virt, double f_in, double u, double v, double* x,
                       double* y) const {
  const double k = (1 - 2 * c_.tuning.crop_margin) * c_.in_w / c_.out_w, f = focal();
  const Vec3 world = rotate(virt, {(u - c_.out_w / 2.0) * k / f, (v - c_.out_h / 2.0) * k / f, 1});
  *y = c_.in_h / 2.0 + (v - c_.out_h / 2.0) * k;
  // The row that sees the ray depends on the orientation at that row's time.
  for (int i = 0; i < 3; i++) {
    const double row = std::min(1.0, std::max(0.0, *y / c_.in_h)) * Rows::N;
    const int j = std::min(int(row), Rows::N - 1);
    const double a = row - j;
    const Quat &p = rows.q[j], &q = rows.q[j + 1];
    const double s = p.w * q.w + p.x * q.x + p.y * q.y + p.z * q.z < 0 ? -a : a;
    const Quat m = unit({p.w * (1 - a) + q.w * s, p.x * (1 - a) + q.x * s, p.y * (1 - a) + q.y * s,
                         p.z * (1 - a) + q.z * s});
    const Vec3 d = rotate(m, world);
    const double z = std::max(d.z, 1e-3);
    *x = f_in * d.x / z + c_.in_w / 2.0 + rows.x[j] * (1 - a) + rows.x[j + 1] * a;
    *y = f_in * d.y / z + c_.in_h / 2.0 + rows.y[j] * (1 - a) + rows.y[j + 1] * a;
  }
}

bool Stabilizer::covers(const Rows& rows, const Quat& virt, double f_in) const {
  for (int i = 0; i <= 8; i++) {
    const double u = c_.out_w * i / 8.0, v = c_.out_h * i / 8.0;
    const double pts[4][2] = {{u, 0}, {u, double(c_.out_h)}, {0, v}, {double(c_.out_w), v}};
    for (const auto& p : pts) {
      double x, y;
      point(rows, virt, f_in, p[0], p[1], &x, &y);
      if (x < 0 || y < 0 || x > c_.in_w || y > c_.in_h) return false;
    }
  }
  return true;
}

// Stock's look-ahead filter, spec section 6: hold still, move at constant speed
// in a pan, give way to the camera only as far as margin or motion blur demand.
// Orientations are camera to world, so stock's "B * inverse(A)" is
// "inverse(A) * B" here.  All times in ns, all steps 1/30 s at any frame rate.
Quat Stabilizer::filter(double t, const FrameTime& frame) {
  constexpr double T = 1e9 / 30;
  constexpr int kStrips = 12;
  const Tuning& p = c_.tuning;
  const int N = int(p.lookahead);
  const double fv = focal(), fr = fv / frame.breathing, w_px = c_.in_w, h_px = c_.in_h;
  const double half_x = 0.5 - p.crop_margin, half_y = half_x * (w_px * c_.out_h) / (h_px * c_.out_w);
  const double readout = c_.cal.readout_ms * 1e6;

  std::vector<Quat> path(2 * N + 1);  // camera at t + (i - N) * T
  for (int i = 0; i <= 2 * N; i++) path[i] = camera(t + (i - N) * T);
  const Quat R = path[N];
  if (!count_) {
    protect_smooth_ = p.protect_smooth;
    previous_mid_ = t;
    s_ = State();
    return R;
  }
  const Quat V1 = s_.virt;

  // Distance by which the output crop leaves the frame shrunk by `margin`.
  using Strips = std::array<Quat, kStrips + 1>;
  auto strips = [&](double at) {
    Strips s;
    for (int k = 0; k <= kStrips; k++) s[k] = conj(camera(at + (double(k) / kStrips - 0.5) * readout));
    return s;
  };
  auto protrusion = [&](const Quat& v, const Strips& s, double margin) {
    double worst = -1;
    for (int k = 0; k <= kStrips; k++) {
      const Quat m = s[k] * v;
      const double y = (2.0 * k / kStrips - 1) * half_y * h_px;
      for (double side : {-half_x, half_x}) {
        const Vec3 d = rotate(m, {side * w_px, y, fv});
        const double X = std::fabs(d.x / d.z * fr / w_px) - 0.5 + margin;
        const double Y = std::fabs(d.y / d.z * fr / h_px) - 0.5 + margin;
        worst = std::max(worst, d.z <= 0 ? 10.0 : X > 0 && Y > 0 ? std::hypot(X, Y) : std::max(X, Y));
      }
    }
    return worst;
  };
  auto need = [&](const Quat& a, const Quat& b, const Strips& s) {
    if (protrusion(a, s, 0) <= 0) return 0.0;
    if (protrusion(b, s, 0) > 0) return 1.1;
    double lo = 0, hi = 1;
    while (hi - lo > 0.01) {
      const double k = (lo + hi) / 2;
      (protrusion(slerp(a, b, k), s, 0) <= 0 ? hi : lo) = k;
    }
    return hi;
  };
  auto average = [&](double sigma) {
    double sum = 0;
    for (int i = -N; i <= N; i++) sum += std::exp(-i * i / (2 * sigma * sigma));
    Quat a;
    for (int i = -N; i <= N; i++) {
      const Vec3 d = toRotvec(conj(R) * path[i + N]);
      const double k = std::exp(-i * i / (2 * sigma * sigma)) / sum;
      a = a * fromRotvec({d.x * k, d.y * k, d.z * k});
    }
    return R * a;
  };
  const Quat wide = average(p.wide_sigma), light = average(1);

  // Step 1: how much of a steady pan this is.
  struct Mean { Vec3 v; double length, same; };
  auto meanOf = [](const std::vector<Vec3>& d) {
    Mean m{{}, 0, 0};
    for (const Vec3& v : d) m.v = {m.v.x + v.x / d.size(), m.v.y + v.y / d.size(), m.v.z + v.z / d.size()};
    m.length = length(m.v);
    if (m.length <= 1e-6) return m;
    for (const Vec3& v : d)
      m.same += std::max(0.0, (v.x * m.v.x + v.y * m.v.y + v.z * m.v.z) / (m.length * std::max(length(v), 1e-6))) / d.size();
    m.same = std::min(1.0, m.same);
    return m;
  };
  auto stepsUntil = [&](double from, double to) {
    std::vector<Vec3> d = motion_->steps(from, to, T - 1.5);
    // Stock takes these angles with a single-precision arc cosine, which returns
    // zero below about half a milliradian: slow drift never counts as a pan.
    for (Vec3& v : d)
      if (length(v) < kStillAngle) v = {};
    return d;
  };
  const double first_row = t - readout / 2, end = first_row + N * T;
  double pan = 0;
  // Nothing while the window reaches back before the first sample.
  const double from = end - p.pan_window_s * 1e9;
  if (const auto d = stepsUntil(from, end); !d.empty() && from >= motion_->firstTime()) {
    const Mean m = meanOf(d);
    Vec3 var;
    for (const Vec3& v : d) {
      var.x += (v.x - m.v.x) * (v.x - m.v.x) / d.size();
      var.y += (v.y - m.v.y) * (v.y - m.v.y) / d.size();
      var.z += (v.z - m.v.z) * (v.z - m.v.z) / d.size();
    }
    const double spread = std::sqrt(var.x) + std::sqrt(var.y) + std::sqrt(var.z);
    const double speed = std::fabs(m.v.x) + std::fabs(m.v.y) + std::fabs(m.v.z);
    pan = spread < 1e-6 ? speed > 1e-6 : 1 / (1 + std::exp(-(p.pan_offset + p.pan_slope * speed / spread)));
    if (m.length >= p.pan_speed) pan *= m.same;
  }

  // Step 2: the speed of the pan, from the steps that belong to it.
  Quat predicted = V1;
  if (pan > 0) {
    // Difference of two steps in stock's unit: length of the quaternion's vector part.
    auto change = [](const Quat& a, const Quat& b) {
      const Quat d = conj(a) * b;
      return std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    };
    std::vector<Quat> all;  // now, past 1..N, future 1..N
    all.push_back(conj(path[N - 1]) * R);
    Quat kept = all[0];
    int count = 1;
    double bend = 0;
    for (int i = 0; i < N; i++) {
      const double from = t - (i + 2) * T;
      if (from < motion_->firstTime()) break;
      const Quat e = conj(camera(from)) * path[N - 1 - i];
      bend += p.history_angle * change(all.back(), e);
      if (bend + i < p.history_limit) kept = kept * e, count++;
      all.push_back(e);
    }
    const size_t past = all.size();
    for (int i = 0; i < N; i++) all.push_back(conj(path[N + i]) * path[N + i + 1]);
    Quat total;
    for (const Quat& e : all) total = total * e;
    Vec3 mean = toRotvec(total);
    Quat before;
    bend = 0;
    for (int i = 0; i < N; i++) {
      const double l = length(mean);
      const Vec3 e = toRotvec(all[past + i]);
      const double along = l > 1e-9 ? (e.x * mean.x + e.y * mean.y + e.z * mean.z) / (l * l) : 0;
      const Quat now = fromRotvec({mean.x * along, mean.y * along, mean.z * along});
      if (i) {
        bend += p.history_angle * change(before, now);
        if (bend + i < p.history_limit) kept = kept * before, count++;
        total = conj(all[i]) * total;
        mean = toRotvec(total);  // only its direction is used
      }
      before = now;
    }
    const Vec3 k = toRotvec(kept);
    const double scale = (t - previous_mid_) / (T * count);
    predicted = V1 * fromRotvec({k.x * scale, k.y * scale, k.z * scale});
  }
  previous_mid_ = t;

  // Step 3: a frame blurred by motion looks worse held still; follow a little.
  auto corner = [&](const Quat& d) {  // how far the first corner moves, in widths
    const Vec3 v = rotate(d, {-0.5 * w_px, -0.5 * h_px, fr});
    return std::hypot(v.x / v.z * fr + 0.5 * w_px, v.y / v.z * fr + 0.5 * h_px) / w_px;
  };
  auto smear = [&](double at) {
    return corner(conj(camera(at + frame.exposure_ns * 0.5)) * camera(at - frame.exposure_ns * 0.5));
  };
  auto weight = [&](double m) {
    const double x = (1 - pan) * m;
    return x <= p.blur_switch ? 0.2 * std::max(0.0, x * p.blur_linear + p.blur_linear_offset)
                              : 0.2 / (1 + std::exp(-p.blur_slope * (x - p.blur_centre)));
  };
  double blur = 0;
  if (frame.exposure_ns > 0) {
    const double m0 = smear(t), limit = m0 * p.blur_follow;
    blur = weight(m0);
    auto moved = [&](double b) { return corner(conj(slerp(V1, R, b)) * V1); };
    if (moved(blur) > limit) {
      double lo = 0, hi = blur;
      while (hi - lo > 1e-6) {
        const double k = (lo + hi) / 2;
        (moved(k) <= limit ? lo : hi) = k;
      }
      blur = lo;
    }
    double most = blur;
    int at = 0;
    for (int i = 1; i <= N; i++)
      if (const double b = weight(smear(t + i * T)); b > most) most = b, at = i;
    blur += (most - blur) / (at + 1);
    blur *= 1 - std::pow(0.5, double(std::min<uint64_t>(count_, 60)));  // fades in at the start
  }
  if (blur < s_.blur) blur = p.blur_decay * s_.blur + (1 - p.blur_decay) * blur;

  // Step 4: how badly the old direction will run out of margin.
  std::vector<Strips> ahead(N + 1);
  std::vector<double> out(N + 1);
  auto cost = [&](double x) { return std::min(1.0, std::pow(std::max(0.0, x) / p.protrusion_ref, p.protrusion_exponent)); };
  double follow = 0;
  for (int i = 0; i <= N; i++) {
    ahead[i] = strips(t + i * T);
    out[i] = protrusion(V1, ahead[i], p.inner_margin);
    follow += cost(out[i]) / (N + 1);
  }

  // Step 5: combine.
  if (follow < p.pan_entry_level && s_.pan < pan)
    pan = p.pan_entry_smooth * s_.pan + (1 - p.pan_entry_smooth) * pan;
  Quat c = slerp(slerp(slerp(V1, wide, follow), light, blur), predicted, pan);

  // Step 6: pull towards the lightly smoothed path before the margin is gone.
  const auto coming = stepsUntil(first_row, end);
  const int n = std::min(N, int(std::floor((coming.empty() ? 0 : meanOf(coming).same) * (3 - N) + N + 0.5)));
  double future = 0;
  for (int i = 0; i <= n; i++) future += cost(out[i]) / (n + 1);
  for (int i = 0; i < n; i++)
    if (out[i + 1] >= 0.06 && out[i + 1] - out[i] >= 0.04) {
      future += (need(c, path[N + i + 1], ahead[i + 1]) - future) / (i + 2);
      break;
    }
  double protect = std::min(1.0, std::max(need(c, light, ahead[0]), std::cos(pan * M_PI / 2) * future));
  if (s_.protect <= protect) {
    protect_smooth_ = p.protect_smooth;
  } else {
    protect_smooth_ = std::max(0.0, protect_smooth_ - p.protect_step);
    protect = protect_smooth_ * s_.protect + (1 - protect_smooth_) * protect;
  }
  c = slerp(c, light, protect);
  s_.pan = pan, s_.blur = blur, s_.protect = protect;

  // Step 7: never past the edge.
  c = slerp(c, R, std::min(1.0, need(c, R, ahead[0])));
  // After lost frames stock comes back at 80 % and is at full strength a second
  // later (not in the specification; seen in our runs with holes in the gyro).
  if (lost_) back_ = t, lost_ = false;
  return slerp(R, c, std::min(1.0, 0.8 + 0.2 * (t - back_) * 1e-9));
}

double Stabilizer::wants() const {
  if (frames_.empty()) return -1e300;
  const FrameTime& f = frames_.front();
  return f.t + (c_.cal.offset_ms + c_.cal.readout_ms * 0.5) * 1e6 - f.exposure_ns * 0.5 + c_.tuning.lookahead * (1e9 / 30);
}

bool Stabilizer::pop(Mesh* mesh, bool flush) {
  if (frames_.empty() || (!flush && pending() <= c_.delay)) return false;
  const FrameTime f = frames_.front();
  frames_.pop_front();
  const double mid = f.t + c_.cal.offset_ms * 1e6 - f.exposure_ns * 0.5, half = c_.cal.readout_ms * 0.5e6;
  // As stock (own runs of the library with holes in the gyro): a hole is bridged
  // however long it is, and a frame counts as lost only while the gyro after it
  // does not reach over the look-ahead.  After the last frame no more is coming.
  const bool valid = motion_->covers(mid - half, mid + half, flush ? 0 : c_.tuning.lookahead * (1e9 / 30));
  const size_t points = (kGrid + 1) * (kGrid + 1);
  if (!valid) missing_++, lost_ = count_ > 0;
  if (!valid && !last_.xy.empty()) {  // stock too repeats its last grid
    *mesh = last_;
    return true;
  }
  mesh->xy.resize(points * 2);
  float* out = mesh->xy.data();
  Rows down;
  Quat virt;
  const double f_in = focal() / f.breathing;
  if (valid) {
    s_.virt = virt = filter(mid, f);
    s_.real = camera(mid);
    count_++;
    down = rows(mid, f.exposure_ns);
    // The filter judges the edge by twelve strips; the mesh is exact.
    if (!covers(down, virt, f_in)) {
      double lo = 0, hi = 1;
      for (int i = 0; i < 10; i++) {
        const double a = (lo + hi) / 2;
        (covers(down, slerp(virt, s_.real, a), f_in) ? hi : lo) = a;
      }
      virt = slerp(virt, s_.real, hi);
      limited_++;
    }
  }
  const double k = (1 - 2 * c_.tuning.crop_margin) * c_.in_w / c_.out_w;
  for (int j = 0; j <= kGrid; j++)
    for (int i = 0; i <= kGrid; i++) {
      const double u = double(c_.out_w) * i / kGrid, v = double(c_.out_h) * j / kGrid;
      // No gyro yet: plain centre crop, never a guessed rotation.
      double x = c_.in_w / 2.0 + (u - c_.out_w / 2.0) * k, y = c_.in_h / 2.0 + (v - c_.out_h / 2.0) * k;
      if (valid) point(down, virt, f_in, u, v, &x, &y);
      *out++ = float(x);
      *out++ = float(y);
    }
  if (valid) last_ = *mesh;
  return true;
}

static inline int bilinear(const uint8_t* p, int w, int h, int stride, int step, double x, double y) {
  x = std::min(std::max(x, 0.0), w - 1.0);
  y = std::min(std::max(y, 0.0), h - 1.0);
  const int x0 = int(x), y0 = int(y), x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
  const double ax = x - x0, ay = y - y0;
  const double top = p[y0 * stride + x0 * step] * (1 - ax) + p[y0 * stride + x1 * step] * ax;
  const double bottom = p[y1 * stride + x0 * step] * (1 - ax) + p[y1 * stride + x1 * step] * ax;
  return int(top * (1 - ay) + bottom * ay + 0.5);
}

void warpNv12(const Nv12& in, const Nv12& out, const Mesh& mesh) {
  auto at = [&](double u, double v, double* x, double* y) {
    const double gx = u * kGrid / out.w, gy = v * kGrid / out.h;
    const int i = std::min(kGrid - 1, int(gx)), j = std::min(kGrid - 1, int(gy));
    const double ax = gx - i, ay = gy - j;
    const float* a = &mesh.xy[(j * (kGrid + 1) + i) * 2];
    const float* b = a + (kGrid + 1) * 2;
    *x = (a[0] * (1 - ax) + a[2] * ax) * (1 - ay) + (b[0] * (1 - ax) + b[2] * ax) * ay;
    *y = (a[1] * (1 - ax) + a[3] * ax) * (1 - ay) + (b[1] * (1 - ax) + b[3] * ax) * ay;
  };
  for (int v = 0; v < out.h; v++)
    for (int u = 0; u < out.w; u++) {
      double x, y;
      at(u + 0.5, v + 0.5, &x, &y);
      out.y[v * out.ystride + u] = uint8_t(bilinear(in.y, in.w, in.h, in.ystride, 1, x - 0.5, y - 0.5));
    }
  for (int v = 0; v < out.h / 2; v++)
    for (int u = 0; u < out.w / 2; u++) {
      double x, y;
      at(u * 2 + 1, v * 2 + 1, &x, &y);
      for (int c = 0; c < 2; c++)
        out.uv[v * out.uvstride + u * 2 + c] = uint8_t(
            bilinear(in.uv + c, in.w / 2, in.h / 2, in.uvstride, 2, x / 2 - 0.5, y / 2 - 0.5));
    }
}

Gray downscale(const uint8_t* y, int w, int h, int stride, int factor) {
  Gray g;
  g.w = w / factor;
  g.h = h / factor;
  g.p.resize(size_t(g.w) * g.h);
  for (int j = 0; j < g.h; j++)
    for (int i = 0; i < g.w; i++) {
      int sum = 0;
      for (int b = 0; b < factor; b++)
        for (int a = 0; a < factor; a++) sum += y[(j * factor + b) * stride + i * factor + a];
      g.p[size_t(j) * g.w + i] = uint8_t((sum + factor * factor / 2) / (factor * factor));
    }
  return g;
}

std::vector<Flow> matchBlocks(const Gray& a, const Gray& b, int factor) {
  constexpr int B = 24, R = 16, NX = 8, NY = 5;
  std::vector<Flow> out;
  if (a.w != b.w || a.h != b.h || a.w < B + 2 * R + 2 || a.h < B + 2 * R + 2) return out;
  for (int j = 0; j < NY; j++)
    for (int i = 0; i < NX; i++) {
      const int x = R + 1 + (a.w - B - 2 * R - 2) * i / (NX - 1);
      const int y = R + 1 + (a.h - B - 2 * R - 2) * j / (NY - 1);
      int min = 255, max = 0;
      for (int v = 0; v < B; v++)
        for (int u = 0; u < B; u++) {
          int p = a.p[size_t(y + v) * a.w + x + u];
          min = std::min(min, p);
          max = std::max(max, p);
        }
      if (max - min < 24) continue;  // nothing to track
      auto sad = [&](int dx, int dy, int limit) {
        int s = 0;
        for (int v = 0; v < B && s < limit; v++) {
          const uint8_t* p = &a.p[size_t(y + v) * a.w + x];
          const uint8_t* q = &b.p[size_t(y + dy + v) * b.w + x + dx];
          for (int u = 0; u < B; u++) s += std::abs(p[u] - q[u]);
        }
        return s;
      };
      int best = 1 << 30, bx = 0, by = 0;
      for (int dy = -R; dy <= R; dy++)
        for (int dx = -R; dx <= R; dx++) {
          int s = sad(dx, dy, best);
          if (s < best) best = s, bx = dx, by = dy;
        }
      if (std::abs(bx) == R || std::abs(by) == R || best > B * B * 24) continue;
      // Equiangular line fit suits the V shape of a SAD minimum.
      auto sub = [](int l, int c, int r) {
        int d = std::max(l, r) - c;
        return d > 0 ? 0.5 * (l - r) / d : 0.0;
      };
      const double sx = sub(sad(bx - 1, by, 1 << 30), best, sad(bx + 1, by, 1 << 30));
      const double sy = sub(sad(bx, by - 1, 1 << 30), best, sad(bx, by + 1, 1 << 30));
      out.push_back({(x + B / 2.0) * factor - a.w * factor / 2.0, (y + B / 2.0) * factor - a.h * factor / 2.0,
                     (bx + sx) * factor, (by + sy) * factor});
    }
  return out;
}

double flowResidual(const std::vector<Pair>& pairs, const Motion& motion, const Calibration& cal, int w,
                    int h) {
  const double f = cal.focal_px * w / cal.focal_width;
  const double cap = w / 160.0;  // bounds the pull of moving objects and bad matches
  double sum = 0;
  size_t n = 0;
  for (const auto& p : pairs)
    for (const auto& v : p.flow) {
      const double ta = p.ta - p.ea * 0.5 + cal.offset_ms * 1e6 + (v.y / h) * cal.readout_ms * 1e6;
      const double tb = p.tb - p.eb * 0.5 + cal.offset_ms * 1e6 + ((v.y + v.dy) / h) * cal.readout_ms * 1e6;
      Quat a, b;
      n++;
      if (!motion.at(ta, &a) || !motion.at(tb, &b)) {
        sum += cap;
        continue;
      }
      Vec3 delta = cal.axes.apply(toRotvec(conj(a) * b));
      Vec3 d = rotate(fromRotvec({-delta.x, -delta.y, -delta.z}), {v.x / f, v.y / f, 1});
      const double ex = f * d.x / d.z - v.x - v.dx, ey = f * d.y / d.z - v.y - v.dy;
      sum += std::min(cap, std::sqrt(ex * ex + ey * ey));
    }
  return n ? sum / n : cap;
}

CalibrationReport calibrate(const std::vector<Pair>& pairs, const Motion& motion, const Calibration& start,
                            int w, int h) {
  CalibrationReport r;
  r.cal = start;
  std::vector<double> sizes;
  for (const auto& p : pairs)
    for (const auto& v : p.flow) sizes.push_back(std::hypot(v.dx, v.dy));
  r.vectors = sizes.size();
  if (r.vectors < 200) {
    r.why = "fewer than 200 motion vectors; need a longer clip of a textured, lit scene";
    return r;
  }
  for (double s : sizes) r.static_px += std::min(s, w / 160.0) / r.vectors;

  auto searchOffset = [&](Calibration c, double centre, double span, double step, double* best,
                          const std::vector<Pair>* part = nullptr) {
    double found = centre;
    *best = 1e30;
    for (double o = centre - span; o <= centre + span + 1e-9; o += step) {
      c.offset_ms = o;
      double e = flowResidual(part ? *part : pairs, motion, c, w, h);
      if (e < *best) *best = e, found = o;
    }
    return found;
  };
  double best = 1e30, second = 1e30;
  for (const AxisMap& axes : AxisMap::candidates()) {
    Calibration c = start;
    c.axes = axes;
    double e;
    c.offset_ms = searchOffset(c, start.offset_ms, 100, 4, &e);
    c.offset_ms = searchOffset(c, c.offset_ms, 4, 0.5, &e);
    if (e < best) {
      second = best;
      best = e;
      r.cal = c;
    } else {
      second = std::min(second, e);
    }
  }
  // The focal length is stock's, not fitted: in a handheld clip the sway of the
  // hand passes for up to 15 % of it.
  r.cal.offset_ms = searchOffset(r.cal, r.cal.offset_ms, 2, 0.1, &best);
  // How well this clip pins the offset: the spread between its fifths.
  constexpr int kParts = 5;
  double mean = 0, square = 0;
  for (int i = 0; i < kParts; i++) {
    const std::vector<Pair> part(pairs.begin() + pairs.size() * i / kParts, pairs.begin() + pairs.size() * (i + 1) / kParts);
    double unused, o = searchOffset(r.cal, r.cal.offset_ms, 12, 0.5, &unused, &part) - r.cal.offset_ms;
    mean += o / kParts, square += o * o / kParts;
  }
  r.offset_error_ms = std::sqrt(std::max(0.0, square - mean * mean) / (kParts - 1));
  r.cal.axes_known = true;
  r.residual_px = best;
  r.second_axes_px = second;
  if (r.static_px < w / 1000.0)
    r.why = "almost no motion in the clip";
  else if (best > 0.5 * r.static_px)
    r.why = "gyro does not explain the image motion";
  else if (second < 1.25 * best)
    r.why = "axis map is ambiguous; the phone moved about one axis only";
  else if (r.offset_error_ms > 1.5)
    r.why = "the clip does not pin the time offset; too little motion or detail";
  else
    r.ok = true;
  return r;
}

bool saveClip(const std::string& path, const std::vector<Pair>& pairs, const Motion& motion, const Calibration& start,
              int w, int h) {
  std::ofstream out(path);
  out << "# sunfisheis clip 2: gyro (g), frame pairs (p ta tb ea eb), motion vectors (v x y dx dy)\nsize " << w << ' '
      << h << "\nstart " << start.readout_ms << ' ' << start.offset_ms << ' ' << start.focal_px << ' '
      << start.focal_width << '\n';
  motion.write(out);
  char line[160];
  for (const Pair& p : pairs) {
    out << "p " << p.ta << ' ' << p.tb << ' ' << p.ea << ' ' << p.eb << '\n';
    for (const Flow& v : p.flow) {
      snprintf(line, sizeof(line), "v %.1f %.1f %.2f %.2f\n", v.x, v.y, v.dx, v.dy);
      out << line;
    }
  }
  out.flush();
  return bool(out);
}
bool loadClip(const std::string& path, std::vector<Pair>* pairs, Motion* motion, Calibration* start, int* w, int* h,
              std::string* err) {
  if (!motion->load(path, err)) return false;
  std::ifstream in(path);
  std::string line;
  *w = *h = 0;
  bool started = false;
  while (std::getline(in, line)) {
    long long ta, tb, ea, eb;
    Flow v;
    if (sscanf(line.c_str(), "p %lld %lld %lld %lld", &ta, &tb, &ea, &eb) == 4) pairs->push_back({ta, tb, {}, ea, eb});
    else if (!pairs->empty() && sscanf(line.c_str(), "v %lf %lf %lf %lf", &v.x, &v.y, &v.dx, &v.dy) == 4) pairs->back().flow.push_back(v);
    else if (sscanf(line.c_str(), "start %lf %lf %lf %lf", &start->readout_ms, &start->offset_ms, &start->focal_px,
                    &start->focal_width) == 4) started = true;
    else sscanf(line.c_str(), "size %d %d", w, h);
  }
  if (pairs->empty() || *w <= 0 || *h <= 0 || !started) {
    *err = path + ": not a calibration clip";
    return false;
  }
  return true;
}

}  // namespace eis
