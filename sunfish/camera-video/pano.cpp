// SPDX-License-Identifier: GPL-2.0-or-later
// Corners + patch descriptors -> RANSAC rotations -> bundle adjustment ->
// cylindrical or equirectangular warp -> per-channel gains -> graph-cut seams
// -> multiband blend.  Frames are warped one at a time, so memory is the
// output pyramid plus one frame.
#include "pano.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csetjmp>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <thread>
#include <jpeglib.h>

namespace pano {

using eis::Quat;
using eis::Vec3;
constexpr double kPi = 3.14159265358979323846, kDeg = kPi / 180;

Quat fromYpr(const Ypr& a) {
  return eis::fromRotvec({0, a.yaw * kDeg, 0}) * eis::fromRotvec({a.pitch * kDeg, 0, 0}) *
         eis::fromRotvec({0, 0, a.roll * kDeg});
}
static double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static Vec3 unit(const Vec3& a) {
  const double n = std::sqrt(dot(a, a));
  return {a.x / n, a.y / n, a.z / n};
}
Ypr toYpr(const Quat& q) {
  const Vec3 f = eis::rotate(q, {0, 0, 1}), r = eis::rotate(q, {1, 0, 0});
  Ypr a;
  a.yaw = std::atan2(f.x, f.z);
  a.pitch = std::asin(std::max(-1.0, std::min(1.0, -f.y)));
  const Vec3 right{std::cos(a.yaw), 0, -std::sin(a.yaw)}, down = cross(f, right);
  a.roll = std::atan2(dot(r, down), dot(r, right)) / kDeg;
  a.yaw /= kDeg;
  a.pitch /= kDeg;
  return a;
}

// The rows of the stock camera's photo sphere (sources: evidence pano2.md).
std::vector<Ypr> plan(double hfov, double vfov) {
  std::vector<Ypr> out;
  const double v = vfov * kDeg;
  auto row = [&](double pitch, double overlap) {
    const double c = std::cos(pitch * kDeg);
    if (c < -0.25 * v) return false;
    if (c < 0.05 * v) {
      out.push_back({0, pitch > 0 ? 90.0 : -90.0, 0});
      return true;
    }
    const int n = int(std::ceil(std::ceil(360 / hfov / (1 - overlap)) * c));
    for (int i = 0; i < n; i++) out.push_back({n == 1 ? 180 : i * 360.0 / n, pitch, 0});
    return true;
  };
  row(0, 0.4);
  for (int side : {-1, 1})
    for (int i = 1; i <= 5 && row(side * i * 0.6 * vfov, 0.325); i++) {}
  return out;
}

// ------------------------------------------------------------------ JPEG

namespace {
struct JpegError {
  jpeg_error_mgr mgr;
  jmp_buf jump;
};
void jpegExit(j_common_ptr c) { longjmp(reinterpret_cast<JpegError*>(c->err)->jump, 1); }

int exifOrientation(const uint8_t* d, size_t n) {
  if (n < 14 || memcmp(d, "Exif\0\0", 6)) return 1;
  d += 6, n -= 6;
  const bool big = d[0] == 'M';
  auto u16 = [&](size_t at) { return at + 2 <= n ? uint32_t(big ? d[at] << 8 | d[at + 1] : d[at + 1] << 8 | d[at]) : 0; };
  auto u32 = [&](size_t at) { return big ? u16(at) << 16 | u16(at + 2) : u16(at + 2) << 16 | u16(at); };
  const uint32_t ifd = u32(4);
  if (ifd >= n) return 1;
  const uint32_t count = u16(ifd);
  for (uint32_t i = 0; i < count; i++)
    if (u16(ifd + 2 + i * 12) == 0x0112) return int(u16(ifd + 2 + i * 12 + 8));
  return 1;
}
}  // namespace

bool readJpeg(const std::string& path, int max_side, Image* out, double* reduction, std::string* err) {
  std::unique_ptr<FILE, int (*)(FILE*)> file(fopen(path.c_str(), "rb"), fclose);
  if (!file) {
    *err = "cannot open " + path;
    return false;
  }
  jpeg_decompress_struct c;
  JpegError error;
  c.err = jpeg_std_error(&error.mgr);
  error.mgr.error_exit = jpegExit;
  Image raw;  // declared before setjmp so longjmp skips no constructor
  if (setjmp(error.jump)) {
    jpeg_destroy_decompress(&c);
    *err = "bad JPEG " + path;
    return false;
  }
  jpeg_create_decompress(&c);
  jpeg_stdio_src(&c, file.get());
  jpeg_save_markers(&c, JPEG_APP0 + 1, 0xffff);
  jpeg_read_header(&c, TRUE);
  if (c.image_width > 12000 || c.image_height > 12000) longjmp(error.jump, 1);
  int orientation = 1;
  for (auto m = c.marker_list; m; m = m->next)
    if (m->marker == JPEG_APP0 + 1) orientation = exifOrientation(m->data, m->data_length);
  const int side = int(std::max(c.image_width, c.image_height));
  c.scale_num = 8;
  c.scale_denom = 8;
  while (max_side > 0 && c.scale_num > 1 && int64_t(side) * c.scale_num / 8 > max_side) c.scale_num--;
  c.out_color_space = JCS_RGB;
  jpeg_start_decompress(&c);
  raw.w = int(c.output_width);
  raw.h = int(c.output_height);
  raw.rgb.resize(size_t(raw.w) * raw.h * 3);
  while (c.output_scanline < c.output_height) {
    JSAMPROW row = &raw.rgb[size_t(c.output_scanline) * raw.w * 3];
    jpeg_read_scanlines(&c, &row, 1);
  }
  jpeg_finish_decompress(&c);
  jpeg_destroy_decompress(&c);
  if (reduction) *reduction = double(side) / std::max(raw.w, raw.h);
  const bool turned = orientation == 6 || orientation == 8;
  out->w = turned ? raw.h : raw.w;
  out->h = turned ? raw.w : raw.h;
  out->rgb.resize(raw.rgb.size());
  for (int y = 0; y < out->h; y++)
    for (int x = 0; x < out->w; x++) {
      int sx = x, sy = y;
      if (orientation == 6) sx = y, sy = raw.h - 1 - x;
      if (orientation == 8) sx = raw.w - 1 - y, sy = x;
      if (orientation == 3) sx = raw.w - 1 - x, sy = raw.h - 1 - y;
      memcpy(&out->rgb[(size_t(y) * out->w + x) * 3], &raw.rgb[(size_t(sy) * raw.w + sx) * 3], 3);
    }
  return true;
}

bool writeJpeg(const std::string& path, const Image& image, int quality, const std::string& xmp,
               std::string* err) {
  std::unique_ptr<FILE, int (*)(FILE*)> file(fopen(path.c_str(), "wb"), fclose);
  if (!file) {
    *err = "cannot write " + path;
    return false;
  }
  jpeg_compress_struct c;
  JpegError error;
  c.err = jpeg_std_error(&error.mgr);
  error.mgr.error_exit = jpegExit;
  std::vector<uint8_t> app1;
  if (!xmp.empty()) {
    const char* id = "http://ns.adobe.com/xap/1.0/";
    app1.insert(app1.end(), id, id + strlen(id) + 1);
    app1.insert(app1.end(), xmp.begin(), xmp.end());
  }
  if (setjmp(error.jump)) {
    jpeg_destroy_compress(&c);
    *err = "cannot encode " + path;
    return false;
  }
  jpeg_create_compress(&c);
  jpeg_stdio_dest(&c, file.get());
  c.image_width = image.w;
  c.image_height = image.h;
  c.input_components = 3;
  c.in_color_space = JCS_RGB;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, quality, TRUE);
  jpeg_start_compress(&c, TRUE);
  if (!app1.empty()) jpeg_write_marker(&c, JPEG_APP0 + 1, app1.data(), unsigned(app1.size()));
  while (c.next_scanline < c.image_height) {
    JSAMPROW row = const_cast<uint8_t*>(&image.rgb[size_t(c.next_scanline) * image.w * 3]);
    jpeg_write_scanlines(&c, &row, 1);
  }
  jpeg_finish_compress(&c);
  jpeg_destroy_compress(&c);
  if (fflush(file.get())) {
    *err = "cannot write " + path;
    return false;
  }
  return true;
}

// -------------------------------------------------------------- features

namespace {

struct Plane {
  int w = 0, h = 0;
  std::vector<float> v;
  Plane() = default;
  Plane(int w_, int h_) : w(w_), h(h_), v(size_t(w_) * h_) {}
  float& at(int x, int y) { return v[size_t(y) * w + x]; }
  float at(int x, int y) const { return v[size_t(y) * w + x]; }
  float sample(double x, double y) const {
    x = std::min(std::max(x, 0.0), w - 1.001);
    y = std::min(std::max(y, 0.0), h - 1.001);
    const int i = int(x), j = int(y);
    const float a = float(x - i), b = float(y - j);
    return (at(i, j) * (1 - a) + at(i + 1, j) * a) * (1 - b) + (at(i, j + 1) * (1 - a) + at(i + 1, j + 1) * a) * b;
  }
};

Plane blur(const Plane& in) {  // 5-tap binomial
  Plane t(in.w, in.h), out(in.w, in.h);
  const float k[5] = {1 / 16.f, 4 / 16.f, 6 / 16.f, 4 / 16.f, 1 / 16.f};
  for (int y = 0; y < in.h; y++)
    for (int x = 0; x < in.w; x++) {
      float s = 0;
      for (int i = -2; i <= 2; i++) s += k[i + 2] * in.at(std::min(std::max(x + i, 0), in.w - 1), y);
      t.at(x, y) = s;
    }
  for (int y = 0; y < in.h; y++)
    for (int x = 0; x < in.w; x++) {
      float s = 0;
      for (int i = -2; i <= 2; i++) s += k[i + 2] * t.at(x, std::min(std::max(y + i, 0), in.h - 1));
      out.at(x, y) = s;
    }
  return out;
}

constexpr int kDesc = 64;
struct Feature {
  float x, y;  // input image pixels
  std::array<float, kDesc> d;
};

// Harris corners, spread over the frame, described by a rotated 8x8 patch.
std::vector<Feature> features(const Image& im) {
  const double reduce = std::max(1.0, std::max(im.w, im.h) / 800.0);
  Plane gray(int(im.w / reduce), int(im.h / reduce));
  for (int y = 0; y < gray.h; y++)
    for (int x = 0; x < gray.w; x++) {
      const int x0 = int(x * reduce), x1 = std::max(x0 + 1, int((x + 1) * reduce));
      const int y0 = int(y * reduce), y1 = std::max(y0 + 1, int((y + 1) * reduce));
      float s = 0;
      for (int v = y0; v < y1; v++)
        for (int u = x0; u < x1; u++) {
          const uint8_t* p = &im.rgb[(size_t(v) * im.w + u) * 3];
          s += 0.299f * p[0] + 0.587f * p[1] + 0.114f * p[2];
        }
      gray.at(x, y) = s / ((x1 - x0) * (y1 - y0));
    }
  const Plane smooth = blur(gray), wide = blur(blur(gray));
  Plane xx(gray.w, gray.h), yy(gray.w, gray.h), xy(gray.w, gray.h);
  for (int y = 1; y < gray.h - 1; y++)
    for (int x = 1; x < gray.w - 1; x++) {
      const float gx = smooth.at(x + 1, y) - smooth.at(x - 1, y), gy = smooth.at(x, y + 1) - smooth.at(x, y - 1);
      xx.at(x, y) = gx * gx;
      yy.at(x, y) = gy * gy;
      xy.at(x, y) = gx * gy;
    }
  xx = blur(xx), yy = blur(yy), xy = blur(xy);
  Plane score(gray.w, gray.h);
  for (size_t i = 0; i < score.v.size(); i++) {
    const float tr = xx.v[i] + yy.v[i];
    score.v[i] = xx.v[i] * yy.v[i] - xy.v[i] * xy.v[i] - 0.05f * tr * tr;
  }
  constexpr int kBorder = 14, kCells = 8, kPerCell = 12;
  std::vector<std::pair<float, int>> cells[kCells * kCells];
  for (int y = kBorder; y < gray.h - kBorder; y++)
    for (int x = kBorder; x < gray.w - kBorder; x++) {
      const float s = score.at(x, y);
      if (s < 50) continue;
      bool peak = true;
      for (int v = -2; v <= 2 && peak; v++)
        for (int u = -2; u <= 2; u++)
          if ((u || v) && score.at(x + u, y + v) >= s) {
            peak = false;
            break;
          }
      if (peak) cells[y * kCells / gray.h * kCells + x * kCells / gray.w].push_back({s, y * gray.w + x});
    }
  std::vector<Feature> out;
  for (auto& cell : cells) {
    std::sort(cell.rbegin(), cell.rend());
    for (size_t i = 0; i < cell.size() && i < kPerCell; i++) {
      const int x = cell[i].second % gray.w, y = cell[i].second / gray.w;
      auto peak = [](float l, float c, float r) {
        const float d = l - 2 * c + r;
        return d < 0 ? 0.5f * (l - r) / d : 0.f;
      };
      const float sx = x + peak(score.at(x - 1, y), score.at(x, y), score.at(x + 1, y));
      const float sy = y + peak(score.at(x, y - 1), score.at(x, y), score.at(x, y + 1));
      // Orientation from the intensity centroid.
      double mx = 0, my = 0;
      for (int v = -7; v <= 7; v++)
        for (int u = -7; u <= 7; u++)
          if (u * u + v * v <= 49) {
            mx += u * wide.sample(sx + u, sy + v);
            my += v * wide.sample(sx + u, sy + v);
          }
      const double a = std::atan2(my, mx), c = std::cos(a), s = std::sin(a);
      Feature f;
      float mean = 0;
      for (int k = 0; k < kDesc; k++) {
        const double u = (k % 8 - 3.5) * 2.5, v = (k / 8 - 3.5) * 2.5;
        f.d[k] = wide.sample(sx + c * u - s * v, sy + s * u + c * v);
        mean += f.d[k] / kDesc;
      }
      float norm = 0;
      for (float& d : f.d) d -= mean, norm += d * d;
      if (norm < 1) continue;
      for (float& d : f.d) d /= std::sqrt(norm);
      f.x = float((sx + 0.5) * reduce);
      f.y = float((sy + 0.5) * reduce);
      out.push_back(f);
    }
  }
  return out;
}

struct Match { float ax, ay, bx, by; };

std::vector<Match> mutualMatches(const std::vector<Feature>& a, const std::vector<Feature>& b, float ratio = 0.8f) {
  std::vector<int> best_a(a.size(), -1), best_b(b.size(), -1);
  std::vector<float> score_b(b.size(), -2);
  for (size_t i = 0; i < a.size(); i++) {
    float best = -2, second = -2;
    int at = -1;
    for (size_t j = 0; j < b.size(); j++) {
      float s = 0;
      for (int k = 0; k < kDesc; k++) s += a[i].d[k] * b[j].d[k];
      if (s > score_b[j]) score_b[j] = s, best_b[j] = int(i);
      if (s > best) second = best, best = s, at = int(j);
      else if (s > second) second = s;
    }
    // ratio test on the distances sqrt(2 - 2s)
    if (at >= 0 && (1 - best) < ratio * ratio * (1 - second)) best_a[i] = at;
  }
  std::vector<Match> out;
  for (size_t i = 0; i < a.size(); i++)
    if (best_a[i] >= 0 && best_b[best_a[i]] == int(i))
      out.push_back({a[i].x, a[i].y, b[best_a[i]].x, b[best_a[i]].y});
  return out;
}

struct Camera { int w, h; double f; };
Vec3 ray(const Camera& c, double x, double y) { return unit({(x - c.w / 2.0) / c.f, (y - c.h / 2.0) / c.f, 1}); }

// The shutter rolls: the sensor's lines are the columns of the upright picture, the right one
// first, and the phone turns meanwhile.  Part of the readout from the middle to a column; a film
// has only the middle columns.
double lateness(const Camera& c, double x) { return (c.w / 2.0 - x) / (0.75 * std::max(c.w, c.h)); }
// Where the picture would show its features had it been taken at once.
void steady(std::vector<Feature>& all, const Camera& c, const Vec3& twist) {
  for (Feature& p : all) {
    const double s = lateness(c, p.x);
    const Vec3 d = eis::rotate(eis::fromRotvec({twist.x * s, twist.y * s, twist.z * s}), ray(c, p.x, p.y));
    p.x = float(c.f * d.x / d.z + c.w / 2.0), p.y = float(c.f * d.y / d.z + c.h / 2.0);
  }
}
// The other way: a direction at the middle of the readout to where the picture has it.
Vec3 rolled(const Vec3& d, const Camera& c, const Vec3& twist) {
  if (d.z < 0.1 || !(twist.x || twist.y || twist.z)) return d;
  const Vec3 across = cross(twist, d);
  Vec3 e = d;
  for (int i = 0; i < 2; i++) {
    const double s = lateness(c, c.f * e.x / e.z + c.w / 2.0);
    e = {d.x - s * across.x, d.y - s * across.y, d.z - s * across.z};
  }
  return e;
}

// Rotation taking the b rays onto the a rays (Davenport q-method).
Quat align(const std::vector<std::pair<Vec3, Vec3>>& pairs, const std::vector<int>& use) {
  double s[3][3] = {};
  for (int i : use) {
    const double a[3] = {pairs[i].first.x, pairs[i].first.y, pairs[i].first.z};
    const double b[3] = {pairs[i].second.x, pairs[i].second.y, pairs[i].second.z};
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++) s[r][c] += b[r] * a[c];
  }
  const double t = s[0][0] + s[1][1] + s[2][2];
  double k[4][4] = {{t, s[1][2] - s[2][1], s[2][0] - s[0][2], s[0][1] - s[1][0]},
                    {s[1][2] - s[2][1], s[0][0] - s[1][1] - s[2][2], s[0][1] + s[1][0], s[2][0] + s[0][2]},
                    {s[2][0] - s[0][2], s[0][1] + s[1][0], s[1][1] - s[0][0] - s[2][2], s[1][2] + s[2][1]},
                    {s[0][1] - s[1][0], s[2][0] + s[0][2], s[1][2] + s[2][1], s[2][2] - s[0][0] - s[1][1]}};
  // Largest eigenvector by power iteration on the shifted matrix.
  double shift = 0;
  for (auto& row : k)
    for (double v : row) shift += std::fabs(v);
  for (int i = 0; i < 4; i++) k[i][i] += shift;
  for (int n = 0; n < 24; n++) {  // squaring: 2^24 iterations; rays close together converge slowly
    double m[4][4] = {}, big = 1e-300;
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) {
        for (int l = 0; l < 4; l++) m[i][j] += k[i][l] * k[l][j];
        big = std::max(big, std::fabs(m[i][j]));
      }
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) k[i][j] = m[i][j] / big;
  }
  int column = 0;
  for (int i = 1; i < 4; i++)
    if (k[i][i] > k[column][column]) column = i;
  double q[4], n = 0;
  for (int i = 0; i < 4; i++) q[i] = k[i][column], n += q[i] * q[i];
  n = std::sqrt(n);
  return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

struct Link {
  int a, b;
  Quat ab;  // b camera frame to a camera frame
  std::vector<Match> inliers;
  double weight = 1;
};

bool relate(const Camera& ca, const Camera& cb, const std::vector<Match>& m, const Quat* expected, Link* link,
            double reach = 25, double share = 0.25) {
  if (m.size() < 8) return false;
  std::vector<std::pair<Vec3, Vec3>> rays;
  for (const auto& v : m) rays.push_back({ray(ca, v.ax, v.ay), ray(cb, v.bx, v.by)});
  const double limit = 4.0 / ca.f * std::max(1.0, std::max(ca.w, ca.h) / 800.0);
  std::mt19937 rng(1234);
  std::vector<int> best;
  Quat rotation;
  for (int it = 0; it < 500; it++) {
    const int i = int(rng() % rays.size()), j = int(rng() % rays.size());
    if (i == j) continue;
    const Quat q = align(rays, {i, j});
    // With gyro hints a match far from the expected rotation is a repeat
    // pattern, not an overlap.
    if (expected) {
      const Vec3 d = eis::toRotvec(eis::conj(*expected) * q);
      if (dot(d, d) > (reach * kDeg) * (reach * kDeg)) continue;
    }
    std::vector<int> in;
    for (size_t k = 0; k < rays.size(); k++) {
      const Vec3 e = cross(rays[k].first, eis::rotate(q, rays[k].second));
      if (dot(e, e) < limit * limit) in.push_back(int(k));
    }
    if (in.size() > best.size()) best = in, rotation = q;
  }
  if (best.size() < 8 || best.size() < share * m.size()) return false;
  rotation = align(rays, best);
  link->ab = rotation;
  link->inliers.clear();
  for (int i : best) link->inliers.push_back(m[i]);
  return true;
}

// Reprojection error of one match in pixels of image a.  arm: how far in front
// of the turning point the phone is held, as a part of the distance to the scene.
bool residual(const Camera& ca, const Camera& cb, const Quat& qa, const Quat& qb, const Match& m, double arm, double r[2]) {
  Vec3 d = eis::rotate(qb, ray(cb, m.bx, m.by));
  if (arm) {
    const Vec3 a = eis::rotate(qa, {0, 0, arm}), b = eis::rotate(qb, {0, 0, arm});
    const double c = dot(b, d), t = std::sqrt(c * c + 1 - arm * arm) - c;
    d = {b.x + t * d.x - a.x, b.y + t * d.y - a.y, b.z + t * d.z - a.z};
  }
  d = eis::rotate(eis::conj(qa), d);
  if (d.z < 0.1) return false;
  r[0] = ca.f * d.x / d.z + ca.w / 2.0 - m.ax;
  r[1] = ca.f * d.y / d.z + ca.h / 2.0 - m.ay;
  return true;
}

bool solve(std::vector<double>& a, std::vector<double>& b, int n) {  // Cholesky
  for (int i = 0; i < n; i++)
    for (int j = 0; j <= i; j++) {
      double s = a[i * n + j];
      for (int k = 0; k < j; k++) s -= a[i * n + k] * a[j * n + k];
      if (i == j) {
        if (s <= 0) return false;
        a[i * n + i] = std::sqrt(s);
      } else {
        a[i * n + j] = s / a[j * n + j];
      }
    }
  for (int i = 0; i < n; i++) {
    for (int k = 0; k < i; k++) b[i] -= a[i * n + k] * b[k];
    b[i] /= a[i * n + i];
  }
  for (int i = n - 1; i >= 0; i--) {
    for (int k = i + 1; k < n; k++) b[i] -= a[k * n + i] * b[k];
    b[i] /= a[i * n + i];
  }
  return true;
}

// Levenberg-Marquardt over all rotations and one focal length (frames share a
// size).  Priors keep the gyro's attitude where the images say nothing.  A film
// has two more: the arm it was held at, and the gyro's step from frame to frame.
double bundle(std::vector<Camera>& cams, std::vector<Quat>& q, const std::vector<Link>& links,
              const std::vector<const Quat*>& prior, double focal_prior, int* count, double* arm = nullptr) {
  const int n = int(q.size()), dim = 3 * n + (arm ? 2 : 1);
  const double f0 = cams[0].f;
  double lambda = 1e-3, rms = 0;
  double held = 0;
  auto cost = [&](const std::vector<Quat>& r, double f, double held, std::vector<double>* h, std::vector<double>* g) {
    double total = 0, squares = 0;
    int matched = 0;
    for (const auto& link : links) {
      Camera ca = cams[link.a], cb = cams[link.b];
      ca.f = cb.f = f;
      for (const auto& m : link.inliers) {
        double e[2];
        if (!residual(ca, cb, r[link.a], r[link.b], m, held, e)) {
          total += link.weight * 100;
          continue;
        }
        const double len = std::sqrt(e[0] * e[0] + e[1] * e[1]);
        const double w = link.weight * (len < 2 ? 1 : 2 / len);  // Huber
        total += link.weight * (len < 2 ? len * len : 4 * len - 4);
        squares += len * len;
        matched++;
        if (!h) continue;
        double jac[2][8];
        const int index[8] = {3 * link.a, 3 * link.a + 1, 3 * link.a + 2, 3 * link.b, 3 * link.b + 1,
                              3 * link.b + 2, 3 * n, 3 * n + 1}, params = arm ? 8 : 7;
        for (int p = 0; p < params; p++) {
          Quat qa = r[link.a], qb = r[link.b];
          Camera na = ca, nb = cb;
          double step = 1e-6, reach = held;
          Vec3 v{p % 3 == 0 ? step : 0, p % 3 == 1 ? step : 0, p % 3 == 2 ? step : 0};
          if (p < 3) qa = eis::fromRotvec(v) * qa;
          else if (p < 6) qb = eis::fromRotvec(v) * qb;
          else if (p == 6) step = f * 1e-6, na.f = nb.f = f + step;
          else reach += step;
          double o[2] = {e[0], e[1]};
          residual(na, nb, qa, qb, m, reach, o);
          jac[0][p] = (o[0] - e[0]) / step;
          jac[1][p] = (o[1] - e[1]) / step;
        }
        for (int i = 0; i < params; i++) {
          (*g)[index[i]] -= w * (jac[0][i] * e[0] + jac[1][i] * e[1]);
          for (int j = 0; j < params; j++)
            (*h)[index[i] * dim + index[j]] += w * (jac[0][i] * jac[0][j] + jac[1][i] * jac[1][j]);
        }
      }
    }
    for (int i = 0; i < n; i++) {
      // 3 degrees of trust for a gyro hint; a token prior fixes the gauge.
      const Quat* target = prior[i];
      if (!target) continue;
      const double weight = 1 / std::pow(3 * kDeg, 2);
      const Vec3 v = eis::toRotvec(r[i] * eis::conj(*target));
      const double e[3] = {v.x, v.y, v.z};
      for (int k = 0; k < 3; k++) {
        total += weight * e[k] * e[k];
        if (h) {
          (*h)[(3 * i + k) * dim + 3 * i + k] += weight;
          (*g)[3 * i + k] -= weight * e[k];
        }
      }
    }
    // Arm and focal length are hard to tell apart: with an arm the lens is trusted.
    const double wf = (arm ? 100 * (1.0 + links.size()) : 1) / std::pow(0.02 * focal_prior, 2);
    total += wf * (f - focal_prior) * (f - focal_prior);
    if (h) {
      (*h)[size_t(3 * n) * dim + 3 * n] += wf;
      (*g)[3 * n] -= wf * (f - focal_prior);
    }
    if (arm) {
      const double wa = 1 / (0.1 * 0.1), ws = 1 / std::pow(0.15 * kDeg, 2);
      total += wa * held * held;
      if (h) (*h)[size_t(dim) * dim - 1] += wa, (*g)[dim - 1] -= wa * held;
      for (int i = 1; i < n; i++) {
        const Vec3 v = eis::toRotvec(r[i] * eis::conj(r[i - 1] * eis::conj(*prior[i - 1]) * *prior[i]));
        const double e[3] = {v.x, v.y, v.z};
        for (int k = 0; k < 3; k++) {
          const int b = 3 * i + k, a = b - 3;
          total += ws * e[k] * e[k];
          if (!h) continue;
          (*h)[size_t(a) * dim + a] += ws, (*h)[size_t(b) * dim + b] += ws;
          (*h)[size_t(a) * dim + b] -= ws, (*h)[size_t(b) * dim + a] -= ws;
          (*g)[a] += ws * e[k], (*g)[b] -= ws * e[k];
        }
      }
    }
    if (count) *count = matched;
    rms = matched ? std::sqrt(squares / matched) : 0;
    return total;
  };
  double f = f0;
  for (int it = 0; it < 60 && lambda < 1e8; it++) {
    std::vector<double> h(size_t(dim) * dim, 0), g(dim, 0);
    const double before = cost(q, f, held, &h, &g);
    for (int i = 0; i < dim; i++) h[i * dim + i] += lambda * h[i * dim + i] + 1e-9;
    if (!solve(h, g, dim)) {
      lambda *= 10;
      continue;
    }
    std::vector<Quat> next = q;
    for (int i = 0; i < n; i++) next[i] = eis::fromRotvec({g[3 * i], g[3 * i + 1], g[3 * i + 2]}) * q[i];
    const double longer = arm ? std::clamp(held + g[dim - 1], 0.0, 0.3) : 0;
    const double after = cost(next, f + g[3 * n], longer, nullptr, nullptr);
    if (after < before) {
      q = next;
      f += g[3 * n];
      held = longer;
      lambda /= 4;
      if (before - after < 1e-7 * before) break;
    } else {
      lambda *= 10;
    }
  }
  for (auto& c : cams) c.f = f;
  cost(q, f, held, nullptr, nullptr);
  if (arm) *arm = held;
  return rms;
}

// Without any hint: turn the panorama so that the cameras' x axes are level.
void straighten(std::vector<Quat>& q) {
  Vec3 up{0, -1, 0}, mean{0, 0, 0};
  double m[3][3] = {};
  for (const auto& r : q) {
    const Vec3 x = eis::rotate(r, {1, 0, 0}), y = eis::rotate(r, {0, -1, 0});
    const double v[3] = {x.x, x.y, x.z};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) m[i][j] += v[i] * v[j];
    mean.x += y.x, mean.y += y.y, mean.z += y.z;
  }
  up = unit(mean);
  // Minimise up' M up near the mean camera up (keeps single frames stable).
  for (int it = 0; it < 200; it++) {
    const double v[3] = {up.x, up.y, up.z};
    double g[3] = {};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) g[i] += m[i][j] * v[j];
    const double k = 0.5 / (m[0][0] + m[1][1] + m[2][2]);
    up = unit({up.x - k * g[0], up.y - k * g[1], up.z - k * g[2]});
  }
  const Vec3 axis = cross(up, {0, -1, 0});
  const double s = std::sqrt(dot(axis, axis)), c = -up.y;
  if (s > 1e-9) {
    const double a = std::atan2(s, c) / s;
    const Quat level = eis::fromRotvec({axis.x * a, axis.y * a, axis.z * a});
    for (auto& r : q) r = level * r;
  }
}

// Turn the world for a cylinder: its axis is upright for a turn to the side and
// lies across a sweep up or down (true: the result has to be turned back).  The
// middle of the sweep goes to yaw 0, so the canvas edge cuts nothing.
bool face(std::vector<Quat>& q) {
  auto ahead = [&](size_t i) { return eis::rotate(q[i], {0, 0, 1}); };
  double turned = 0, tipped = 0;
  Vec3 axis{0, 0, 0};
  for (size_t i = 1; i < q.size(); i++) {
    Vec3 c = cross(ahead(i - 1), ahead(i));
    turned += std::fabs(c.y);
    tipped += std::hypot(c.x, c.z);
    if (dot(c, axis) < 0) c = {-c.x, -c.y, -c.z};
    axis = {axis.x + c.x, axis.y + c.y, axis.z + c.z};
  }
  const bool lying = tipped > turned;
  if (lying) {
    double a = std::atan2(axis.z, axis.x);  // brings the axis to +-x
    if (eis::rotate(eis::fromRotvec({0, a, 0}), ahead(0)).z < 0) a += kPi;
    const Quat over = eis::fromRotvec({0, 0, kPi / 2}) * eis::fromRotvec({0, a, 0});
    for (auto& r : q) r = over * r;
  }
  std::vector<double> yaw;
  for (size_t i = 0; i < q.size(); i++) yaw.push_back(toYpr(q[i]).yaw);
  const double first = yaw[0];
  std::sort(yaw.begin(), yaw.end());
  double gap = yaw[0] + 360 - yaw.back(), middle = (yaw[0] + yaw.back()) / 2;
  for (size_t i = 1; i < yaw.size(); i++)
    if (yaw[i] - yaw[i - 1] > gap) gap = yaw[i] - yaw[i - 1], middle = (yaw[i] + yaw[i - 1]) / 2 + 180;
  if (gap < 40) middle = first;  // all the way round
  const Quat turn = eis::fromRotvec({0, -middle * kDeg, 0});
  for (auto& r : q) r = turn * r;
  return lying;
}

// ------------------------------------------------------------- projection

struct Projection {
  bool sphere;
  double scale, cx, cy;  // pixels per radian, pixel of yaw 0 / horizon
  Vec3 ray(double x, double y) const {
    const double yaw = (x - cx) / scale, v = (y - cy) / scale;
    if (sphere) return {std::cos(v) * std::sin(yaw), std::sin(v), std::cos(v) * std::cos(yaw)};
    return unit({std::sin(yaw), v, std::cos(yaw)});
  }
  void project(const Vec3& d, double* x, double* y) const {
    const double h = std::sqrt(d.x * d.x + d.z * d.z);
    *x = cx + scale * std::atan2(d.x, d.z);
    *y = cy + scale * (sphere ? std::atan2(d.y, h) : d.y / std::max(h, 1e-6));
  }
};

void standUp(Image* im) {  // a quarter turn to the left
  Image up{im->h, im->w, std::vector<uint8_t>(im->rgb.size())};
  for (int y = 0; y < up.h; y++)
    for (int x = 0; x < up.w; x++)
      memcpy(&up.rgb[(size_t(y) * up.w + x) * 3], &im->rgb[(size_t(x) * im->w + (im->w - 1 - y)) * 3], 3);
  *im = std::move(up);
}

struct Box { int x0, y0, w, h; };  // x may lie outside [0, W): it wraps

Box footprint(const Projection& p, const Camera& c, const Quat& q, int W, int H, int align_to) {
  double ux, uy;
  p.project(eis::rotate(q, {0, 0, 1}), &ux, &uy);
  double x0 = 1e30, x1 = -1e30, y0 = 1e30, y1 = -1e30;
  const double period = 2 * kPi * p.scale;
  for (int i = 0; i <= 32; i++)
    for (int j = 0; j < 4; j++) {
      const double t = i / 32.0;
      const double px = j < 2 ? t * c.w : (j - 2) * c.w, py = j < 2 ? j * c.h : t * c.h;
      double x, y;
      p.project(eis::rotate(q, ray(c, px, py)), &x, &y);
      x -= period * std::round((x - ux) / period);
      x0 = std::min(x0, x), x1 = std::max(x1, x);
      y0 = std::min(y0, y), y1 = std::max(y1, y);
    }
  // A frame containing a pole covers every yaw.
  for (int pole = -1; pole <= 1; pole += 2) {
    const Vec3 d = eis::rotate(eis::conj(q), {0, double(pole), 0});
    if (d.z > 0 && std::fabs(c.f * d.x / d.z) < c.w / 2.0 && std::fabs(c.f * d.y / d.z) < c.h / 2.0) {
      x0 = 0, x1 = W;
      (pole < 0 ? y0 : y1) = pole < 0 ? 0 : H;
    }
  }
  Box b;
  b.x0 = int(std::floor((x0 - 2) / align_to)) * align_to;
  b.w = (int(std::ceil((x1 + 2 - b.x0) / align_to))) * align_to;
  if (b.w >= W) b.x0 = 0, b.w = W;
  b.y0 = std::max(0, int(std::floor((y0 - 2) / align_to)) * align_to);
  b.h = std::min(H - b.y0, int(std::ceil((y1 + 2 - b.y0) / align_to)) * align_to);
  b.h = std::max(b.h, 0);
  return b;
}

// Warp one frame into a box.  weight = distance to the frame border, 0 outside.
void warpFrame(const Image& im, const Camera& c, const Quat& q, const Vec3& twist, const Projection& p, const Box& box,
               int step, Plane rgb[3], Plane* weight) {
  const int w = box.w / step, h = box.h / step;
  for (int k = 0; k < 3; k++) rgb[k] = Plane(w, h);
  *weight = Plane(w, h);
  const Quat inv = eis::conj(q);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const Vec3 d = rolled(eis::rotate(inv, p.ray(box.x0 + (x + 0.5) * step, box.y0 + (y + 0.5) * step)), c, twist);
      if (d.z <= 0.1) continue;
      double sx = c.f * d.x / d.z + c.w / 2.0, sy = c.f * d.y / d.z + c.h / 2.0;
      const double edge = std::min({sx, c.w - sx, sy, c.h - sy});
      // Colour is smeared past the border over the whole box, so that the
      // pyramid's coarse levels never mix in black.
      sx = std::min(std::max(sx - 0.5, 0.0), c.w - 1.001);
      sy = std::min(std::max(sy - 0.5, 0.0), c.h - 1.001);
      const int i = int(sx), j = int(sy);
      const float a = float(sx - i), b = float(sy - j);
      const uint8_t* at = &im.rgb[(size_t(j) * c.w + i) * 3];
      const uint8_t* below = at + size_t(c.w) * 3;
      for (int k = 0; k < 3; k++)
        rgb[k].at(x, y) = (at[k] * (1 - a) + at[k + 3] * a) * (1 - b) + (below[k] * (1 - a) + below[k + 3] * a) * b;
      if (edge > 0) weight->at(x, y) = float(edge / (std::min(c.w, c.h) / 2.0));
    }
}

// ---------------------------------------------------------------- seams

// Max flow on a 4-connected grid with terminal links (Dinic).  Returns for
// each node whether it stays on the source side.
struct Cut {
  struct Edge { int to; float cap; };
  std::vector<Edge> e;
  std::vector<std::vector<int>> out;
  explicit Cut(int n) : out(n + 2) {}
  void link(int a, int b, float ab, float ba) {
    out[a].push_back(int(e.size())), e.push_back({b, ab});
    out[b].push_back(int(e.size())), e.push_back({a, ba});
  }
  std::vector<uint8_t> run(int s, int t) {
    const int n = int(out.size());
    std::vector<int> level(n), next(n), queue, path;
    for (;;) {
      std::fill(level.begin(), level.end(), -1);
      level[s] = 0;
      queue.assign(1, s);
      for (size_t i = 0; i < queue.size(); i++)
        for (int id : out[queue[i]])
          if (e[id].cap > 1e-4f && level[e[id].to] < 0) level[e[id].to] = level[queue[i]] + 1, queue.push_back(e[id].to);
      if (level[t] < 0) break;
      std::fill(next.begin(), next.end(), 0);
      path.clear();
      int node = s;
      for (;;) {  // iterative blocking flow
        if (node == t) {
          float flow = 1e30f;
          for (int id : path) flow = std::min(flow, e[id].cap);
          for (int id : path) e[id].cap -= flow, e[id ^ 1].cap += flow;
          // Go on from the first edge that is now full, not from the start.
          size_t full = 0;
          while (e[path[full]].cap > 1e-4f) full++;
          node = e[path[full] ^ 1].to;
          path.resize(full);
        }
        bool advanced = false;
        for (int& i = next[node]; i < int(out[node].size()); i++) {
          const int id = out[node][i];
          if (e[id].cap > 1e-4f && level[e[id].to] == level[node] + 1) {
            path.push_back(id);
            node = e[id].to;
            advanced = true;
            break;
          }
        }
        if (advanced) continue;
        level[node] = -1;
        if (path.empty()) break;
        node = e[path.back() ^ 1].to;
        path.pop_back();
      }
    }
    std::vector<uint8_t> source(n, 0);
    for (int i = 0; i < n; i++) source[i] = level[i] >= 0;
    return source;
  }
};

// Low-resolution composite used to choose which frame owns each output pixel.
struct Seams {
  int w, h, step;
  bool wrap;
  std::vector<int16_t> label;
  std::vector<float> rgb;
  Seams(int W, int H, int step_, bool wrap_)
      : w(W / step_), h(H / step_), step(step_), wrap(wrap_), label(size_t(w) * h, -1), rgb(size_t(w) * h * 3) {}

  void add(int index, const Box& box, const Plane c[3], const Plane& weight) {
    const int bw = box.w / step, bh = box.h / step, x0 = box.x0 / step, y0 = box.y0 / step;
    auto global = [&](int x, int y) {
      int gx = x0 + x;
      if (wrap) gx = ((gx % w) + w) % w;
      return (gx < 0 || gx >= w || y0 + y >= h) ? -1 : (y0 + y) * w + gx;
    };
    std::vector<int> node(size_t(bw) * bh, -1), at;
    for (int y = 0; y < bh; y++)
      for (int x = 0; x < bw; x++) {
        const int g = global(x, y);
        if (g < 0 || weight.at(x, y) <= 0) continue;
        if (label[g] < 0) {
          label[g] = int16_t(index);
          for (int k = 0; k < 3; k++) rgb[size_t(g) * 3 + k] = c[k].at(x, y);
        } else if (label[g] != index) {
          node[size_t(y) * bw + x] = int(at.size());
          at.push_back(y * bw + x);
        }
      }
    if (at.empty()) return;
    Cut cut(int(at.size()));
    const int s = int(at.size()), t = s + 1;
    std::vector<float> difference(at.size());
    for (size_t i = 0; i < at.size(); i++) {
      const int x = at[i] % bw, y = at[i] / bw, g = global(x, y);
      float d = 1;
      for (int k = 0; k < 3; k++) d += std::fabs(rgb[size_t(g) * 3 + k] - c[k].at(x, y));
      difference[i] = d;
    }
    for (size_t i = 0; i < at.size(); i++) {
      const int x = at[i] % bw, y = at[i] / bw;
      bool old_side = false, new_side = false;
      for (int dir = 0; dir < 4; dir++) {
        const int u = x + (dir == 0) - (dir == 1), v = y + (dir == 2) - (dir == 3);
        int uu = u;
        if (bw == w && wrap) uu = (u + bw) % bw;  // full ring: close it
        if (uu < 0 || v < 0 || uu >= bw || v >= bh) continue;
        const int j = node[size_t(v) * bw + uu], g = global(uu, v);
        if (j >= 0) {
          if (dir == 0 || dir == 2) cut.link(int(i), j, difference[i] + difference[j], difference[i] + difference[j]);
        } else if (g >= 0) {
          if (weight.at(uu, v) > 0) new_side = true;  // empty before this frame
          else if (label[g] >= 0) old_side = true;
        }
      }
      // Pixels at the edge of the new frame stay old; pixels next to area only
      // the new frame covers go to the new one.
      if (old_side) cut.link(s, int(i), 1e9f, 0);
      else if (new_side) cut.link(int(i), t, 1e9f, 0);
    }
    const auto keep = cut.run(s, t);
    for (size_t i = 0; i < at.size(); i++) {
      if (keep[i]) continue;
      const int x = at[i] % bw, y = at[i] / bw, g = global(x, y);
      label[g] = int16_t(index);
      for (int k = 0; k < 3; k++) rgb[size_t(g) * 3 + k] = c[k].at(x, y);
    }
  }
};

// ------------------------------------------------------------- multiband

constexpr int kBands = 5;

Plane half(const Plane& in) {
  const Plane b = blur(in);
  Plane out((in.w + 1) / 2, (in.h + 1) / 2);
  for (int y = 0; y < out.h; y++)
    for (int x = 0; x < out.w; x++) out.at(x, y) = b.at(std::min(2 * x, in.w - 1), std::min(2 * y, in.h - 1));
  return out;
}
Plane twice(const Plane& in, int w, int h) {
  Plane out(w, h);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const int i = x / 2, j = y / 2;
      const int i1 = std::min(i + (x & 1), in.w - 1), j1 = std::min(j + (y & 1), in.h - 1);
      out.at(x, y) = 0.25f * (in.at(std::min(i, in.w - 1), std::min(j, in.h - 1)) + in.at(i1, std::min(j, in.h - 1)) +
                              in.at(std::min(i, in.w - 1), j1) + in.at(i1, j1));
    }
  return out;
}

struct Blend {
  Plane sum[kBands + 1][3], weight[kBands + 1];
  bool wrap;
  Blend(int W, int H, bool wrap_) : wrap(wrap_) {
    for (int l = 0; l <= kBands; l++) {
      for (auto& p : sum[l]) p = Plane(W >> l, H >> l);
      weight[l] = Plane(W >> l, H >> l);
    }
  }
  void add(const Box& box, Plane c[3], Plane mask) {
    Plane current[3] = {std::move(c[0]), std::move(c[1]), std::move(c[2])};
    for (int l = 0; l <= kBands; l++) {
      Plane next[3], band[3];
      for (int k = 0; k < 3; k++) {
        if (l < kBands) {
          next[k] = half(current[k]);
          band[k] = twice(next[k], current[k].w, current[k].h);
          for (size_t i = 0; i < band[k].v.size(); i++) band[k].v[i] = current[k].v[i] - band[k].v[i];
        } else {
          band[k] = current[k];
        }
      }
      const int W = weight[l].w, H = weight[l].h, x0 = box.x0 >> l, y0 = box.y0 >> l;
      for (int y = 0; y < mask.h; y++) {
        if (y0 + y >= H) break;
        for (int x = 0; x < mask.w; x++) {
          const float m = mask.at(x, y);
          if (m <= 0) continue;
          int gx = x0 + x;
          if (wrap) gx = ((gx % W) + W) % W;
          if (gx < 0 || gx >= W) continue;
          weight[l].at(gx, y0 + y) += m;
          for (int k = 0; k < 3; k++) sum[l][k].at(gx, y0 + y) += m * band[k].at(x, y);
        }
      }
      if (l < kBands) {
        mask = half(mask);
        for (int k = 0; k < 3; k++) current[k] = std::move(next[k]);
      }
    }
  }
  void collapse(Plane out[3]) {
    for (int l = kBands; l >= 0; l--)
      for (int k = 0; k < 3; k++) {
        Plane band(sum[l][k].w, sum[l][k].h);
        for (size_t i = 0; i < band.v.size(); i++)
          band.v[i] = weight[l].v[i] > 1e-5f ? sum[l][k].v[i] / weight[l].v[i] : 0;
        sum[l][k] = Plane();
        if (l < kBands) {
          const Plane up = twice(out[k], band.w, band.h);
          for (size_t i = 0; i < band.v.size(); i++) band.v[i] += up.v[i];
        }
        out[k] = std::move(band);
      }
  }
};

}  // namespace

bool stitch(const std::vector<Frame>& frames, const Options& options, Result* out, std::string* err) {
  const int n = int(frames.size());
  if (n < 2 || n > 100) {
    *err = "need 2 to 100 frames";
    return false;
  }
  const int w = frames[0].image.w, h = frames[0].image.h;
  for (const auto& f : frames)
    if (f.image.w != w || f.image.h != h || w < 64 || h < 64 || f.image.rgb.size() != size_t(w) * h * 3) {
      *err = "all frames must have the same size, at least 64x64";
      return false;
    }
  // 4.38 mm lens, 1.4 um pixels, 4032 pixel sensor width.
  const double focal0 = options.focal_px > 0 ? options.focal_px : std::max(w, h) * 3129.0 / 4032;
  std::vector<Camera> cams(n, Camera{w, h, focal0});
  std::vector<std::vector<Feature>> found;
  for (const auto& f : frames) found.push_back(features(f.image)), steady(found.back(), cams[0], f.twist);

  const double reach = 2 * std::atan(std::hypot(w, h) / 2 / focal0);
  std::vector<Quat> hint(n);
  for (int i = 0; i < n; i++) hint[i] = fromYpr(frames[i].hint);
  std::vector<Link> links;
  for (int a = 0; a < n; a++)
    for (int b = a + 1; b < n; b++) {
      Quat expected;
      const bool hinted = frames[a].has_hint && frames[b].has_hint;
      if (hinted) {
        expected = eis::conj(hint[a]) * hint[b];
        const double between = dot(eis::rotate(hint[a], {0, 0, 1}), eis::rotate(hint[b], {0, 0, 1}));
        if (std::acos(std::max(-1.0, std::min(1.0, between))) > reach) continue;
      } else if (b - a > 3 && !(a < 2 && b >= n - 2)) {
        continue;  // a sweep: neighbours, plus the loop closure
      }
      Link link{a, b, {}, {}};
      if (relate(cams[a], cams[b], mutualMatches(found[a], found[b]), hinted ? &expected : nullptr, &link))
        links.push_back(std::move(link));
    }

  // Chain rotations outwards from hinted frames (or frame 0), best links first.
  std::vector<Quat> q(n);
  std::vector<uint8_t> placed(n, 0);
  std::vector<const Quat*> prior(n, nullptr);
  bool any_hint = false;
  int root = 0;
  for (int i = 0; i < n; i++)
    if (frames[i].has_hint) {
      if (!any_hint) root = i;
      any_hint = true;
      prior[i] = &hint[i];
    }
  q[root] = frames[root].has_hint ? hint[root] : Quat{};
  placed[root] = 1;
  for (;;) {
    const Link* best = nullptr;
    for (const auto& l : links)
      if (placed[l.a] != placed[l.b] && (!best || l.inliers.size() > best->inliers.size())) best = &l;
    if (!best) {
      int next = -1;
      for (int i = 0; i < n && next < 0; i++)
        if (!placed[i]) next = i;
      if (next < 0) break;
      if (!frames[next].has_hint) {
        *err = "frame " + std::to_string(next + 1) + " does not overlap the others";
        return false;
      }
      q[next] = hint[next];  // textureless: the gyro places it
      placed[next] = 1;
      continue;
    }
    if (placed[best->a]) q[best->b] = q[best->a] * best->ab, placed[best->b] = 1;
    else q[best->a] = q[best->b] * eis::conj(best->ab), placed[best->a] = 1;
  }
  // The ground is near and the feet move: pictures looking down count less (stock).
  for (auto& l : links)
    for (int i : {l.a, l.b})
      if (frames[i].has_hint && frames[i].hint.pitch < -45) l.weight = 0.1;
  const Quat origin = q[root];
  if (!any_hint) prior[root] = &origin;
  out->rms_px = bundle(cams, q, links, prior, focal0, &out->matches);
  if (!any_hint) {
    if (links.empty()) {
      *err = "no overlap found between the frames";
      return false;
    }
    straighten(q);
  }
  if (!options.force && out->rms_px > 6 * std::max(1.0, std::max(w, h) / 1600.0)) {
    *err = "alignment failed (parallax or moving scene), reprojection " + std::to_string(out->rms_px) + " px";
    return false;
  }
  out->lying = !options.sphere && face(q);
  out->rotations = q;
  out->focal_px = cams[0].f;

  // Canvas.
  Projection p{options.sphere, cams[0].f, 0, 0};
  const int align_to = 1 << kBands;
  const int max_width = options.max_width > 0 ? options.max_width : options.sphere ? 4096 : 8192;
  int W, H;
  if (options.sphere) {
    W = std::min(max_width, int(p.scale * 2 * kPi)) / (align_to * 2) * (align_to * 2);
    H = W / 2;
    p.scale = W / (2 * kPi);
    p.cx = W / 2.0;
    p.cy = H / 2.0;
  } else {
    double ylo = 1e30, yhi = -1e30;
    p.scale = std::min(p.scale, max_width / (2 * kPi));
    W = int(p.scale * 2 * kPi) / align_to * align_to;
    p.scale = W / (2 * kPi);
    p.cx = W / 2.0;
    for (int i = 0; i < n; i++)
      for (double sx : {0.0, w / 2.0, double(w)})
        for (double sy : {0.0, double(h)}) {
          double x, y;
          p.project(eis::rotate(q[i], ray(cams[i], sx, sy)), &x, &y);
          ylo = std::min(ylo, y), yhi = std::max(yhi, y);
        }
    ylo = std::max(ylo, -2.5 * p.scale), yhi = std::min(yhi, 2.5 * p.scale);
    p.cy = -std::floor(ylo) + 4;
    H = (int(yhi - ylo) + 8 + align_to - 1) / align_to * align_to;
  }
  std::vector<Box> boxes;
  for (int i = 0; i < n; i++) boxes.push_back(footprint(p, cams[i], q[i], W, H, align_to));
  // A partial sweep needs only its own part of the circle.
  bool wrap = true;
  if (!options.sphere) {
    int x0 = W, x1 = 0;
    for (const Box& b : boxes) x0 = std::min(x0, b.x0), x1 = std::max(x1, b.x0 + b.w);
    if (x1 - x0 < W) {
      wrap = false;
      W = x1 - x0;
      p.cx -= x0;
      for (Box& b : boxes) b.x0 -= x0;
    }
  }
  auto column = [wrap](int x, int width) { return wrap ? (x % width + width) % width : x < 0 || x >= width ? -1 : x; };
  if (W < 2 * align_to || H < 2 * align_to || int64_t(W) * H > 40000000) {
    *err = "unsupported output size";
    return false;
  }

  // Exposure and white balance: per-channel gains from the overlaps (Brown and
  // Lowe), measured on a small warp.
  const int small = 16;
  std::vector<std::array<double, 3>> gain(n, {1, 1, 1});
  if (options.exposure) {
    const int sw = W / small, sh = H / small;
    std::vector<std::vector<std::array<float, 4>>> low(n);
    for (int i = 0; i < n; i++) {
      Plane c[3], weight;
      warpFrame(frames[i].image, cams[i], q[i], frames[i].twist, p, boxes[i], small, c, &weight);
      low[i].assign(size_t(sw) * sh, {0, 0, 0, 0});
      for (int y = 0; y < weight.h; y++)
        for (int x = 0; x < weight.w; x++) {
          const int gx = column(boxes[i].x0 / small + x, sw), gy = boxes[i].y0 / small + y;
          if (weight.at(x, y) <= 0 || gy >= sh || gx < 0) continue;
          low[i][size_t(gy) * sw + gx] = {c[0].at(x, y), c[1].at(x, y), c[2].at(x, y), 1};
        }
    }
    for (int k = 0; k < 3; k++) {
      std::vector<double> a(size_t(n) * n, 0), b(n, 0);
      for (int i = 0; i < n; i++) a[i * n + i] += 1, b[i] += 1;
      for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
          std::vector<std::array<float, 3>> both;  // ratio and the two values
          for (size_t t = 0; t < low[i].size(); t++) {
            const float vi = low[i][t][k], vj = low[j][t][k];
            if (low[i][t][3] > 0 && low[j][t][3] > 0 && std::max(vi, vj) <= 250) both.push_back({(vi + 1) / (vj + 1), vi, vj});
          }
          if (both.size() < 8) continue;
          // Cells far from the usual ratio show something that moved.
          std::nth_element(both.begin(), both.begin() + both.size() / 2, both.end());
          const float usual = both[both.size() / 2][0];
          double si = 0, sj = 0, count = 0;
          for (const auto& c : both)
            if (c[0] > 0.8f * usual && c[0] < 1.25f * usual) si += c[1], sj += c[2], count++;
          const double mi = si / count / 255, mj = sj / count / 255, k2 = count * 100;
          // The pull towards gain 1 has to grow with the evidence, or frames that
          // do not match exactly settle on the cheapest answer: all black.
          for (int m : {i, j}) a[m * n + m] += count, b[m] += count;
          a[i * n + i] += k2 * mi * mi;
          a[j * n + j] += k2 * mj * mj;
          a[i * n + j] -= k2 * mi * mj;
          a[j * n + i] -= k2 * mi * mj;
        }
      if (solve(a, b, n))
      {
        double mean = 0;  // the picture keeps the brightness and colour of its frames
        for (int i = 0; i < n; i++) mean += b[i] / n;
        for (int i = 0; i < n; i++) gain[i][k] = std::min(2.0, std::max(0.5, b[i] / mean));
      }
    }
  }
  auto warpGained = [&](int i, int step, Plane c[3], Plane* weight) {
    warpFrame(frames[i].image, cams[i], q[i], frames[i].twist, p, boxes[i], step, c, weight);
    for (int k = 0; k < 3; k++)
      for (float& v : c[k].v) v *= float(gain[i][k]);
  };

  const int seam_step = 8;  // the cut costs about the cube of 1 / step
  Seams seams(W, H, seam_step, wrap);
  for (int i = 0; i < n; i++) {
    Plane c[3], weight;
    warpGained(i, seam_step, c, &weight);
    seams.add(i, boxes[i], c, weight);
  }

  Blend blend(W, H, wrap);
  std::vector<uint8_t> covered(size_t(W) * H, 0);
  for (int i = 0; i < n; i++) {
    Plane c[3], weight;
    warpGained(i, 1, c, &weight);
    Plane mask(weight.w, weight.h);
    for (int y = 0; y < weight.h; y++)
      for (int x = 0; x < weight.w; x++) {
        const int gx = column(boxes[i].x0 + x, W), gy = boxes[i].y0 + y;
        if (gx < 0 || gy >= H || weight.at(x, y) <= 0) continue;
        covered[size_t(gy) * W + gx] = 1;
        const int lx = std::min(seams.w - 1, gx / seam_step), ly = std::min(seams.h - 1, gy / seam_step);
        // The owner of the cell; a tiny floor keeps pixels that rounding at a
        // frame border would otherwise leave to nobody.
        mask.at(x, y) = seams.label[size_t(ly) * seams.w + lx] == i ? 1.f : 1e-4f * weight.at(x, y);
      }
    blend.add(boxes[i], c, std::move(mask));
  }
  Plane result[3];
  blend.collapse(result);

  size_t filled = 0;
  for (uint8_t c : covered) filled += c;
  out->coverage = double(filled) / covered.size();

  // Crop to the largest fully covered rectangle.  A sphere that goes all the way
  // round near the horizon keeps its width and loses at most 10 degrees of ragged
  // edge at the top and at the bottom (the stock rule).
  int left = 0, top = 0, cw = W, ch = H;
  bool round = false;
  if (options.sphere) {
    auto whole = [&](int y) {
      const auto row = covered.begin() + size_t(y) * W;
      return std::find(row, row + W, 0) == row + W;
    };
    const int ten = H / 18;
    for (int y = H / 2 - ten; y <= H / 2 + ten; y++) round |= whole(y);
    if (round) {
      int cut = 0;
      while (top < ten && !whole(top)) top++;
      while (cut < ten && !whole(H - 1 - cut)) cut++;
      ch = H - top - cut;
    }
  }
  if (!round && options.crop) {
    std::vector<int> height(W, 0), stack;
    int64_t best = 0;
    for (int y = 0; y < H; y++) {
      for (int x = 0; x < W; x++) height[x] = covered[size_t(y) * W + x] ? height[x] + 1 : 0;
      stack.clear();
      for (int x = 0; x <= W; x++) {
        const int v = x < W ? height[x] : 0;
        while (!stack.empty() && height[stack.back()] >= v) {
          const int tall = height[stack.back()];
          stack.pop_back();
          const int from = stack.empty() ? 0 : stack.back() + 1;
          if (int64_t(tall) * (x - from) > best) {
            best = int64_t(tall) * (x - from);
            left = from, cw = x - from, top = y - tall + 1, ch = tall;
          }
        }
        stack.push_back(x);
      }
    }
    if (!best) {
      *err = "nothing covered";
      return false;
    }
  }
  out->image.w = cw;
  out->image.h = ch;
  out->image.rgb.assign(size_t(cw) * ch * 3, 0);
  out->seam.assign(size_t(cw) * ch, 0);
  auto label = [&](int x, int y) {
    return seams.label[size_t(std::min(seams.h - 1, y / seam_step)) * seams.w + std::min(seams.w - 1, x / seam_step)];
  };
  for (int y = 0; y < ch; y++)
    for (int x = 0; x < cw; x++) {
      const int gx = left + x, gy = top + y;
      if (!covered[size_t(gy) * W + gx]) continue;
      for (int k = 0; k < 3; k++)
        out->image.rgb[(size_t(y) * cw + x) * 3 + k] =
            uint8_t(std::min(255.f, std::max(0.f, result[k].at(gx, gy) + 0.5f)));
      const int here = label(gx, gy);
      const int right = gx + 1 < W ? label(gx + 1, gy) : here, down = gy + 1 < H ? label(gx, gy + 1) : here;
      out->seam[size_t(y) * cw + x] = (right >= 0 && right != here) || (down >= 0 && down != here);
    }
  out->scale = p.scale;
  out->center_x = p.cx;
  out->center_y = p.cy;
  out->left = left;
  out->top = top;
  if (out->lying) standUp(&out->image);  // the sweep runs along the rows
  if (options.sphere) {
    char xml[1024];
    snprintf(xml, sizeof(xml),
             "<x:xmpmeta xmlns:x=\"adobe:ns:meta/\"><rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\">"
             "<rdf:Description rdf:about=\"\" xmlns:GPano=\"http://ns.google.com/photos/1.0/panorama/\" "
             "GPano:ProjectionType=\"equirectangular\" GPano:UsePanoramaViewer=\"%s\" "
             "GPano:FullPanoWidthPixels=\"%d\" GPano:FullPanoHeightPixels=\"%d\" "
             "GPano:CroppedAreaImageWidthPixels=\"%d\" GPano:CroppedAreaImageHeightPixels=\"%d\" "
             "GPano:CroppedAreaLeftPixels=\"%d\" GPano:CroppedAreaTopPixels=\"%d\" "
             "GPano:PoseHeadingDegrees=\"0\" GPano:SourcePhotosCount=\"%d\"/></rdf:RDF></x:xmpmeta>",
             cw * 360.0 / W >= 70 ? "True" : "False", W, H, cw, ch, left, top, n);
    out->xmp = xml;
  }
  return true;
}

bool relate(const Image& a, const Image& b, double focal_px, Quat* ab, const Vec3& twist_a, const Vec3& twist_b) {
  Link link{0, 1, {}, {}};
  const Camera ca{a.w, a.h, focal_px}, cb{b.w, b.h, focal_px};
  std::vector<Feature> fa = features(a), fb = features(b);
  steady(fa, ca, twist_a), steady(fb, cb, twist_b);
  if (!relate(ca, cb, mutualMatches(fa, fb), nullptr, &link) || link.inliers.size() < 12) return false;
  *ab = link.ab;
  return true;
}

// ------------------------------------------------------------------ film

namespace {
// Runs f(0) .. f(n - 1) on a few threads.
template <class F> void each(int n, F f) {
  std::atomic<int> next{0};
  std::vector<std::thread> threads;
  for (unsigned k = 0; k < std::min(4u, std::max(1u, std::thread::hardware_concurrency())); k++)
    threads.emplace_back([&] {
      for (int i; (i = next++) < n;) f(i);
    });
  for (auto& t : threads) t.join();
}

// How much detail the middle of a picture holds (stock's measure of sharpness).
double sharpness(const Image& im) {
  double sum = 0;
  auto grey = [&](int x, int y) {
    const uint8_t* p = &im.rgb[(size_t(y) * im.w + x) * 3];
    return p[0] + 2 * p[1] + p[2];
  };
  for (int y = im.h / 4; y < im.h * 3 / 4; y++)
    for (int x = im.w / 4; x < im.w * 3 / 4; x++) {
      const int c = grey(x, y), dx = grey(x + 1, y) - c, dy = grey(x, y + 1) - c;
      sum += dx * dx + dy * dy;
    }
  return sum;
}

// How alike two pictures are at the same place, -1 to 1: small, smoothed and without their mean.
double alike(const Image& a, const Image& b) {
  if (a.w != b.w || a.h != b.h) return 0;
  auto grey = [](const Image& im) {
    Plane p(im.w, im.h);
    float mean = 0;
    for (size_t i = 0; i < p.v.size(); i++) p.v[i] = im.rgb[i * 3] + 2.f * im.rgb[i * 3 + 1] + im.rgb[i * 3 + 2];
    p = blur(p);
    for (float v : p.v) mean += v / p.v.size();
    for (float& v : p.v) v -= mean;
    return p;
  };
  const Plane p = grey(a), q = grey(b);
  double pq = 0, pp = 1e-9, qq = 1e-9;
  for (size_t i = 0; i < p.v.size(); i++) pq += p.v[i] * q.v[i], pp += p.v[i] * p.v[i], qq += q.v[i] * q.v[i];
  return pq / std::sqrt(pp * qq);
}

bool sampleRgb(const Image& im, const Camera& c, const Vec3& d, double rgb[3]) {  // d: in the camera
  if (d.z < 0.1) return false;
  const double x = c.f * d.x / d.z + im.w / 2.0 - 0.5, y = c.f * d.y / d.z + im.h / 2.0 - 0.5;
  if (x < 0 || y < 0 || x >= im.w - 1 || y >= im.h - 1) return false;
  const int i = int(x), j = int(y);
  const double a = x - i, b = y - j;
  const uint8_t *p = &im.rgb[(size_t(j) * im.w + i) * 3], *q = p + size_t(im.w) * 3;
  for (int k = 0; k < 3; k++) rgb[k] = (p[k] * (1 - a) + p[k + 3] * a) * (1 - b) + (q[k] * (1 - a) + q[k + 3] * a) * b;
  return true;
}

// Fill what no frame covered with its blurred surroundings, from a small copy.
void fillHoles(Image* im, const std::vector<uint8_t>& covered) {
  struct Level { int w, h; std::vector<std::array<float, 4>> v; };  // rgb times weight, weight
  std::vector<Level> levels;
  levels.push_back({(im->w + 7) / 8, (im->h + 7) / 8, {}});
  levels[0].v.resize(size_t(levels[0].w) * levels[0].h);
  for (int y = 0; y < im->h; y++)
    for (int x = 0; x < im->w; x++) {
      const size_t at = size_t(y) * im->w + x;
      if (!covered[at]) continue;
      auto& s = levels[0].v[size_t(y / 8) * levels[0].w + x / 8];
      for (int k = 0; k < 3; k++) s[k] += im->rgb[at * 3 + k];
      s[3] += 1;
    }
  while (levels.back().w > 1 || levels.back().h > 1) {
    const Level& from = levels.back();
    Level to{(from.w + 1) / 2, (from.h + 1) / 2, {}};
    to.v.resize(size_t(to.w) * to.h);
    for (int y = 0; y < from.h; y++)
      for (int x = 0; x < from.w; x++)
        for (int k = 0; k < 4; k++) to.v[size_t(y / 2) * to.w + x / 2][k] += from.v[size_t(y) * from.w + x][k];
    levels.push_back(std::move(to));
  }
  auto look = [](const Level& l, double x, double y, float out[3]) {  // bilinear; x, y in cells
    x = std::clamp(x - 0.5, 0.0, l.w - 1.0), y = std::clamp(y - 0.5, 0.0, l.h - 1.0);
    const int i = int(x), j = int(y);
    const float a = float(x - i), b = float(y - j);
    for (int k = 0; k < 3; k++) out[k] = 0;
    for (int n = 0; n < 4; n++) {
      const auto& p = l.v[size_t(std::min(l.h - 1, j + n / 2)) * l.w + std::min(l.w - 1, i + n % 2)];
      const float w = (n % 2 ? a : 1 - a) * (n / 2 ? b : 1 - b);
      for (int k = 0; k < 3; k++) out[k] += w * p[k];
    }
  };
  for (size_t n = levels.size(); n-- > 0;)
    for (int y = 0; y < levels[n].h; y++)
      for (int x = 0; x < levels[n].w; x++) {
        auto& p = levels[n].v[size_t(y) * levels[n].w + x];
        if (p[3] > 0) for (int k = 0; k < 3; k++) p[k] /= p[3];
        else if (n + 1 < levels.size()) look(levels[n + 1], (x + 0.5) / 2, (y + 0.5) / 2, p.data());
      }
  for (int y = 0; y < im->h; y++)
    for (int x = 0; x < im->w; x++) {
      const size_t at = size_t(y) * im->w + x;
      float c[3];
      if (covered[at]) continue;
      look(levels[0], (x + 0.5) / 8, (y + 0.5) / 8, c);
      for (int k = 0; k < 3; k++) im->rgb[at * 3 + k] = uint8_t(std::clamp(c[k] + 0.5f, 0.f, 255.f));
    }
}
}  // namespace

// The stock camera's loop closer (libcyclops loop_closer.cc, cy:1c4aac and 1c5cc4): from 320
// degrees on the best likeness to the first frame, and the least one after that; closed once
// 360 are swept, the best was 0.8 or more and it has gone down by a fifth since.
bool Closing::next(double swept, const Image& first, const Image& now) {
  if (swept < 320) return false;
  const double like = alike(first, now);
  if (like > best_) best_ = after_ = like;
  after_ = std::min(after_, like);
  return swept >= 360 && best_ >= 0.8 && after_ <= 0.8 * best_;
}

// The stock way of making a panorama (evidence pano2.md): the frames of a film,
// about half a degree apart, each giving the narrow strip around its middle.
bool film(const std::vector<std::string>& files, const std::vector<Ypr>& hints, double focal_px,
          const Options& options, Result* out, std::string* err, const std::vector<Vec3>& twists) {
  int n = int(files.size());
  if (n < 2 || hints.size() != files.size() || (!twists.empty() && twists.size() != files.size())) {
    *err = "a film needs two frames or more, each with its orientation";
    return false;
  }
  std::vector<Quat> hint(n);
  for (int i = 0; i < n; i++) hint[i] = fromYpr(hints[i]);
  const std::vector<Vec3> twist = twists.empty() ? std::vector<Vec3>(n) : twists;
  auto apart = [](const Quat& a, const Quat& b) {
    return std::acos(std::clamp(dot(eis::rotate(a, {0, 0, 1}), eis::rotate(b, {0, 0, 1})), -1.0, 1.0)) / kDeg;
  };

  // The sharpest frame of every 2.6 to 3.8 degrees carries the alignment, at half size.
  std::vector<double> sharp(n, -1);
  Image first;
  double reduction = 1;
  if (!readJpeg(files[0], 0, &first, &reduction, err)) return false;
  const int w = first.w, h = first.h, half = std::max(w, h) / 2;
  each(n, [&](int i) {
    Image im;
    std::string ignored;
    if (readJpeg(files[i], half, &im, nullptr, &ignored)) sharp[i] = sharpness(im);
  });
  std::vector<int> keys{0};
  for (int i = 1, best = -1; i < n; i++) {
    const double gone = apart(hint[keys.back()], hint[i]);
    if (gone > 3.8 && best < 0) best = i - 1 > keys.back() ? i - 1 : i;
    if (gone > 3.8) keys.push_back(best), i = best, best = -1;
    else if (gone > 2.6 && (best < 0 || sharp[i] > sharp[best])) best = i;
  }
  if (keys.back() != n - 1) keys.push_back(n - 1);
  const int m = int(keys.size());
  std::vector<std::vector<Feature>> found(m);
  std::vector<Image> thumb(m);
  std::vector<Camera> cams(m);
  each(m, [&](int k) {
    std::string ignored;
    double r = 1;
    Image im;
    if (!readJpeg(files[keys[k]], half, &im, &r, &ignored)) im = {w / 2, h / 2, std::vector<uint8_t>(size_t(w / 2) * (h / 2) * 3)};
    else found[k] = features(im);
    cams[k] = {im.w, im.h, focal_px * im.w / w};
    steady(found[k], cams[k], twist[keys[k]]);
    thumb[k] = {im.w / 4, im.h / 4, std::vector<uint8_t>(size_t(im.w / 4) * (im.h / 4) * 3)};
    for (int y = 0; y < thumb[k].h; y++)
      for (int x = 0; x < thumb[k].w; x++)
        for (int c = 0; c < 3; c++) {
          int s = 0;
          for (int v = 0; v < 4; v++)
            for (int u = 0; u < 4; u++) s += im.rgb[(size_t(y * 4 + v) * im.w + x * 4 + u) * 3 + c];
          thumb[k].rgb[(size_t(y) * thumb[k].w + x) * 3 + c] = uint8_t(s / 16);
        }
  });
  // As in the stock camera (cy:1c52ac, 1c5d18) the end is matched to the first frame and the
  // circle closes on that: 15 matches that agree on one rotation within 2 degrees, and hardly
  // any test (0.9999) whether a match is the only good one, as near things leave few of those.
  // The gyro's zero may be stale, and then the error goes to all frames alike.  A room may look
  // the same all round, though: the steps from picture to picture have to say so too.
  double swept = 0;
  int last = 0;
  size_t most_seen = 14;
  Vec3 off;
  for (int k = 1; k < m; k++) {
    swept += apart(hint[keys[k - 1]], hint[keys[k]]);
    if (swept < 300) continue;
    Link l{0, k, {}, {}};
    const Quat expected = eis::conj(hint[keys[0]]) * hint[keys[k]];
    if (!relate(cams[0], cams[k], mutualMatches(found[0], found[k], 0.9999f), &expected, &l, 40, 0) || l.inliers.size() <= most_seen) continue;
    most_seen = l.inliers.size(), last = keys[k];
    off = eis::toRotvec(hint[keys[0]] * l.ab * eis::conj(hint[keys[k]]));
  }
  if (dot(off, off) < std::pow(3 * kDeg, 2)) last = 0;  // nothing to put right
  if (last) {
    std::vector<Vec3> step(m);
    each(m - 1, [&](int k) {
      const Quat &a = hint[keys[k]], &b = hint[keys[k + 1]], expected = eis::conj(a) * b;
      Link l{k, k + 1, {}, {}};
      if (keys[k + 1] <= last && relate(cams[k], cams[k + 1], mutualMatches(found[k], found[k + 1]), &expected, &l))
        step[k] = eis::toRotvec(a * l.ab * eis::conj(b));
    });
    Vec3 seen;
    for (const Vec3& s : step) seen = {seen.x + s.x, seen.y + s.y, seen.z + s.z};
    const Vec3 rest{seen.x - off.x, seen.y - off.y, seen.z - off.z};
    if (dot(rest, rest) >= dot(seen, seen)) last = 0;  // nearer to the gyro than to a closed circle
  }
  if (last)
    for (int i = 0; i < n; i++) {
      const double part = double(i) / last;
      hint[i] = eis::fromRotvec({off.x * part, off.y * part, off.z * part}) * hint[i];
    }
  std::vector<Quat> base(m);
  std::vector<const Quat*> prior(m);
  swept = 0;
  for (int k = 0; k < m; k++) {
    base[k] = hint[keys[k]], prior[k] = &hint[keys[k]];
    if (k) swept += apart(base[k - 1], base[k]);
  }
  std::vector<std::pair<int, int>> pairs;
  for (int a = 0; a < m; a++)
    for (int b = a + 1; b < m; b++)
      if (b - a == 1 || b - a == 3 || (swept > 320 && b - a > m / 2 && apart(base[a], base[b]) < 12)) pairs.push_back({a, b});
  std::vector<Link> tried(pairs.size()), links;
  std::vector<uint8_t> good(pairs.size());
  each(int(pairs.size()), [&](int i) {
    const auto [a, b] = pairs[i];
    const Quat expected = eis::conj(base[a]) * base[b];
    tried[i].a = a, tried[i].b = b;
    good[i] = relate(cams[a], cams[b], mutualMatches(found[a], found[b]), &expected, &tried[i]);
    auto& in = tried[i].inliers;  // enough of them, spread over the frame
    std::sort(in.begin(), in.end(), [](const Match& p, const Match& q) { return p.ay < q.ay; });
    for (size_t k = 0, step = in.size() / 40 + 1; step > 1 && k * step < in.size(); k++) in[k] = in[k * step];
    in.resize(std::min(in.size(), (in.size() + in.size() / 40) / (in.size() / 40 + 1)));
  });
  bool closed = false;
  for (size_t i = 0; i < pairs.size(); i++)
    if (good[i]) links.push_back(tried[i]), closed |= tried[i].b - tried[i].a > 3;
  std::vector<Quat> q(base);
  for (int k = 1; k < m; k++) {
    q[k] = q[k - 1] * (eis::conj(base[k - 1]) * base[k]);
    for (const auto& l : links)
      if (l.a == k - 1 && l.b == k) q[k] = q[k - 1] * l.ab;
  }
  double arm = 0;
  if (m > 1) out->rms_px = 2 * bundle(cams, q, links, prior, cams[0].f, &out->matches, &arm);
  const Camera full{w, h, cams[0].f * w / cams[0].w};

  // The key frames' corrections, spread over the frames between them.
  out->lying = face(q);
  std::vector<Quat> all(n);
  std::vector<double> between(n);  // position among the keys
  for (int k = 0; k + 1 < m; k++)
    for (int i = keys[k]; i <= keys[k + 1]; i++) {
      const double t = double(i - keys[k]) / (keys[k + 1] - keys[k]);
      all[i] = eis::slerp(q[k] * eis::conj(base[k]), q[k + 1] * eis::conj(base[k + 1]), t) * hint[i];
      between[i] = k + t;
    }
  out->rotations = all;
  out->focal_px = full.f;

  // One brightness per key frame from what neighbours both see.
  std::vector<std::array<double, 3>> gain(m, {1, 1, 1});
  if (options.exposure) {
    std::vector<double> matrix(size_t(m) * m), right[3];
    for (auto& r : right) r.assign(m, 0);
    for (int k = 0; k < m; k++) matrix[size_t(k) * m + k] = 0.002;
    for (size_t p = 0; p < pairs.size(); p++) {
      if (!good[p] && pairs[p].second - pairs[p].first > 1) continue;
      const Link& l = tried[p];
      const Image &ta = thumb[l.a], &tb = thumb[l.b];
      const Camera ca{ta.w, ta.h, full.f * ta.w / w}, cb{tb.w, tb.h, full.f * tb.w / w};
      const Quat ab = eis::conj(q[l.b]) * q[l.a];
      double sa[3] = {}, sb[3] = {}, count = 0;
      for (int y = 1; y < ta.h; y += 3)
        for (int x = 1; x < ta.w; x += 3) {
          double pa[3], pb[3];
          const Vec3 d{(x + 0.5 - ta.w / 2.0) / ca.f, (y + 0.5 - ta.h / 2.0) / ca.f, 1};
          if (!sampleRgb(ta, ca, d, pa) || !sampleRgb(tb, cb, eis::rotate(ab, d), pb)) continue;
          if (std::max({pa[0], pa[1], pa[2], pb[0], pb[1], pb[2]}) > 250) continue;  // clipped
          for (int c = 0; c < 3; c++) sa[c] += pa[c], sb[c] += pb[c];
          count++;
        }
      if (count < 30) continue;
      matrix[size_t(l.a) * m + l.a]++, matrix[size_t(l.b) * m + l.b]++;
      matrix[size_t(l.a) * m + l.b]--, matrix[size_t(l.b) * m + l.a]--;
      for (int c = 0; c < 3; c++) {
        const double r = std::log((sb[c] + count) / (sa[c] + count));  // gain a - gain b
        right[c][l.a] += r, right[c][l.b] -= r;
      }
    }
    for (int c = 0; c < 3; c++) {
      std::vector<double> a(matrix);
      if (solve(a, right[c], m))
        for (int k = 0; k < m; k++) gain[k][c] = std::clamp(std::exp(right[c][k]), 0.25, 2.0);
    }
  }

  // The turn as a rising angle; a frame that adds nothing is left out.
  std::vector<double> turn{toYpr(all[0]).yaw};
  for (int i = 1; i < n; i++) {
    const double d = toYpr(all[i]).yaw - turn.back();
    turn.push_back(turn.back() + d - 360 * std::round(d / 360));
  }
  const double sense = turn.back() < turn[0] ? -1 : 1;
  std::vector<int> order;
  std::vector<double> angle;
  for (int j = 0; j < n; j++) {
    const int i = sense > 0 ? j : n - 1 - j;
    if (sharp[i] < 0 || (!order.empty() && turn[i] < angle.back() + 0.15)) continue;
    order.push_back(i), angle.push_back(turn[i]);
  }
  n = int(order.size());
  if (n < 2) {
    *err = "the phone was not turned";
    return false;
  }
  const bool round = angle.back() - angle[0] >= (closed ? 350 : 360);
  const double most = options.max_width > 0 ? options.max_width : 8192;
  const double scale = std::min(most / (2 * kPi), full.f), edge = std::atan(w / 2.0 / full.f) / kDeg * 0.9;
  if (round) {
    while (n > 2 && angle[n - 1] >= angle[0] + 359.9) n--, order.pop_back(), angle.pop_back();
    order.push_back(order[0]), angle.push_back(angle[0] + 360), n++;
  }
  // Almost round, but no picture has closed it: the margins may not show the start twice.
  const double margin = std::min(edge, (360 - (angle.back() - angle[0])) / 2);
  const double from = round ? angle[0] : angle[0] - margin, to = round ? angle[0] + 360 : angle.back() + margin;
  const int W = std::max(1, int((to - from) * kDeg * scale + 0.5));

  // Height: what the frames cover, less up to 8 degrees that only the shaking of
  // the hand has added.
  std::vector<double> tops, bottoms;
  for (int i : order) {
    const Vec3 a = eis::rotate(all[i], ray(full, w / 2.0, 0)), b = eis::rotate(all[i], ray(full, w / 2.0, h));
    const double u = std::asin(a.y) - arm * a.y, v = std::asin(b.y) - arm * b.y;  // as seen from the turning point
    tops.push_back(std::min(u, v)), bottoms.push_back(std::max(u, v));  // a lying frame may stand on its head
  }
  std::sort(tops.begin(), tops.end()), std::sort(bottoms.begin(), bottoms.end());
  double top = tops[0], bottom = bottoms.back();
  const double high = tops[tops.size() / 2] - top, low = bottom - bottoms[bottoms.size() / 2];
  if (options.crop && high + low > 0) {
    const double cut = std::min(1.0, 8 * kDeg / (high + low));
    top += high * cut, bottom -= low * cut;
  }
  // The frames' long side has to lie across the sweep.
  if (bottom - top < std::atan(h / 2.0 / full.f)) {
    *err = "the phone was turned along the long side of its picture";
    return false;
  }
  const int H = std::max(1, int((bottom - top) * scale));
  out->image = {W, H, std::vector<uint8_t>(size_t(W) * H * 3)};
  std::vector<uint8_t> covered(size_t(W) * H);

  // Every column mixes the frames that looked just left and just right of it.
  const auto column = [&](double degrees) { return std::clamp(int(std::ceil((degrees - from) * kDeg * scale - 0.5)), 0, W); };
  const int kChunk = 12, chunks = (n - 1 + kChunk - 1) / kChunk;
  each(chunks, [&](int chunk) {
    Image a, b;
    std::string ignored;
    const int begin = chunk * kChunk, end = std::min(n - 1, begin + kChunk);
    readJpeg(files[order[begin]], 0, &a, nullptr, &ignored);
    for (int s = begin; s < end; s++) {
      readJpeg(files[order[s + 1]], 0, &b, nullptr, &ignored);
      const Image* image[2] = {&a, &b};
      Quat into[2];
      double level[2][3];
      for (int i = 0; i < 2; i++) {
        const int at = order[s + i], k = std::min(m - 2, int(between[at]));
        const double t = between[at] - k;
        into[i] = eis::conj(all[at]);
        for (int c = 0; c < 3; c++) level[i][c] = std::exp((1 - t) * std::log(gain[k][c]) + t * std::log(gain[k + 1][c]));
      }
      const int x0 = s ? column(angle[s]) : 0, x1 = s + 2 < n ? column(angle[s + 1]) : W;
      for (int x = x0; x < x1; x++) {
        const double yaw = from + (x + 0.5) / (kDeg * scale);
        const double part = std::clamp((yaw - angle[s]) / (angle[s + 1] - angle[s]), 0.0, 1.0);
        for (int y = 0; y < H; y++) {
          const double v = top + (y + 0.5) / scale;
          const Vec3 d{std::cos(v) * std::sin(yaw * kDeg), std::sin(v), std::cos(v) * std::cos(yaw * kDeg)};
          double sum[3] = {}, weight = 0;
          for (int i = 0; i < 2; i++) {
            const double share = (i ? part : 1 - part) + 1e-6;
            double c[3];
            Vec3 seen = eis::rotate(into[i], d);
            seen.z -= arm;
            if (image[i]->w != w || !sampleRgb(*image[i], full, rolled(seen, full, twist[order[s + i]]), c)) continue;
            for (int k = 0; k < 3; k++) sum[k] += share * level[i][k] * c[k];
            weight += share;
          }
          if (!weight) continue;
          const size_t at = size_t(y) * W + x;
          covered[at] = 1;
          for (int k = 0; k < 3; k++) out->image.rgb[at * 3 + k] = uint8_t(std::clamp(sum[k] / weight + 0.5, 0.0, 255.0));
        }
      }
      std::swap(a, b);
    }
  });
  size_t filled = 0;
  for (uint8_t c : covered) filled += c;
  out->coverage = double(filled) / covered.size();
  fillHoles(&out->image, covered);
  out->seam.assign(covered.size(), 0);
  out->scale = scale;
  out->center_x = -from * kDeg * scale;
  out->center_y = -top * scale;
  out->left = out->top = 0;
  if (out->lying) standUp(&out->image);
  return true;
}

// ------------------------------------------------------------------ guide

// A picture that the app cannot date left the sensor about this long ago.  Assumed:
// exposure, readout and two frames of queue at 30 fps.  Not measured.
constexpr int64_t kPictureAge = 80000000;

// The rules of the stock camera's panorama (evidence: pano2.md); degrees and
// deg/s.  The first value of a pair is shown quietly, the second in red.
constexpr double kStartDelay = 0.25;  // seconds from the shutter to the reference
constexpr double kStarted = 2.5;      // both arrows until then
constexpr double kRoll[] = {3.5, 10}, kTilt[] = {2.5, 10}, kBack[] = {2, 10}, kSteep[] = {50, 50};
constexpr double kStopRoll = 18, kStopTilt = 25, kStopTiltAbsolute = 60, kStopBack = 30, kStopRate = 140;
constexpr double kFrameStep = 0.5, kFullTurn = 375;
constexpr double kFrameGap = 12;  // ours: the strips of two frames must overlap
// Ours: a hole in the gyro is bridged with the speeds at its ends.  A long one ends
// the capture, and so does an accelerometer that is gone for kBridge: nobody knows
// where the next picture belongs.  Sensors that are only late are waited for; a
// sphere's dots are of no use then, so it waits no longer than kPause.
constexpr double kHole = 0.1, kPause = 0.5, kBridge = 2;
constexpr double kRateSmoothing = 1 / 3.0;  // seconds: ten frames at 30 fps
// Its photo sphere: a dot counts within 2.75 degrees at up to 10 deg/s, growing
// to 3.5 at 40 deg/s, unless the phone turns too fast for the exposure of the last
// photo (est.a: 0.16, 0.0025 and 1 are its squares; esn sets it from the stored
// photo, esq.java:33 forgets it at the start).
static double hitAngle(double speed) { return 2.75 + 0.75 * (std::clamp(speed, 10.0, 40.0) - 10) / 30; }
static double sphereSpeed(double exposure_ms) {  // rad/s; 0 ms: no photo yet
  return exposure_ms > 25 ? 0.05 : exposure_ms > 0 && exposure_ms < 10 ? 1 : 0.4;
}

static double wrapped(double degrees) { return degrees - 360 * std::round(degrees / 360); }
static Quat quarter(int turns) { return eis::fromRotvec({0, 0, turns * kPi / 2}); }
static Quat turned(const Quat& z, const Quat& q) { return z * q * eis::conj(z); }

Guide::Guide(double hfov, double vfov, bool sphere, const eis::AxisMap& sensor, double sweep)
    : hfov_(hfov), vfov_(vfov), sweep_(sweep), sphere_(sphere) {
  if (sphere) arrange(false);
  // The sensor picture is turned a quarter clockwise to stand upright.
  axes_.src[0] = sensor.src[1], axes_.sign[0] = -sensor.sign[1];
  axes_.src[1] = sensor.src[0], axes_.sign[1] = sensor.sign[0];
  axes_.src[2] = sensor.src[2], axes_.sign[2] = sensor.sign[2];
}

void Guide::arrange(bool lying) {
  targets_ = lying ? plan(vfov_, hfov_) : plan(hfov_, vfov_);
  done_.assign(targets_.size(), 0);
  visible_ = done_;
  visible_[0] = 1;  // only the first until it is taken
}

// After a picture its neighbours appear: the two beside it, and every dot it is
// linked with above or below.  A link goes from a dot to the nearest one of the
// next row away from the horizon, and counts both ways.
void Guide::reveal(int taken) {
  const int n = int(targets_.size());
  auto outward = [&](int from, int side) {  // side: 1 up, -1 down
    int best = -1;
    double least = 1e9;
    for (int i = 0; i < n; i++) {
      const double up = side * (targets_[i].pitch - targets_[from].pitch);
      const double cost = up * 1000 + std::fabs(wrapped(targets_[i].yaw - targets_[from].yaw));
      if (up > 1 && side * targets_[from].pitch > -1 && cost < least - 1e-6) best = i, least = cost;
    }
    return best;
  };
  int first = taken, last = taken;  // of the row, numbered to the right
  for (int i = 0; i < n; i++) {
    if (std::fabs(targets_[i].pitch - targets_[taken].pitch) < 1) first = std::min(first, i), last = std::max(last, i);
    for (int side : {1, -1})
      if (outward(taken, side) == i || outward(i, side) == taken) visible_[i] = 1;
  }
  visible_[taken == last ? first : taken + 1] = visible_[taken == first ? last : taken - 1] = 1;
}

std::string Guide::planJson() const {
  std::string s = "{\"type\":\"plan\",\"hfov\":" + std::to_string(hfov_) + ",\"vfov\":" + std::to_string(vfov_) +
                  ",\"targets\":[";
  for (size_t i = 0; i < targets_.size(); i++) {
    char b[96];
    snprintf(b, sizeof(b), "%s{\"id\":%zu,\"yaw\":%.2f,\"pitch\":%.2f}", i ? "," : "", i, targets_[i].yaw,
             targets_[i].pitch);
    s += b;
  }
  return s + "]}";
}

std::string Guide::axes() const {
  char b[200];
  snprintf(b, sizeof(b), "{\"axes\":\"%s\",\"stream\":\"%s\",\"turn\":%d,\"gyro_turn\":%d,\"tilt_turn\":%d,\"bias\":[%.4f,%.4f,%.4f]}",
           axes_.str().c_str(), up_turn_ == 0 ? "as mapped" : up_turn_ == 2 ? "half a turn off the map" : "a quarter off the map", up_turn_, gyro_turn_, tilt_turn_, bias_.x, bias_.y, bias_.z);
  return b;
}

// q_ turns the nominal picture frame into the world; up_turn_ corrects that frame.
Quat Guide::picture(const Quat& q) const { return q * eis::conj(quarter(up_turn_)); }

const Guide::Past* Guide::at(int64_t t) const {
  if (past_.empty()) return nullptr;
  auto i = std::lower_bound(past_.begin(), past_.end(), t, [](const Past& p, int64_t v) { return p.t < v; });
  return i == past_.end() ? &past_.back() : &*i;
}

// Between two samples: a hand trembles a pixel or two in that time.
Quat Guide::between(int64_t t, const Quat& otherwise) const {
  auto i = std::lower_bound(past_.begin(), past_.end(), t, [](const Past& p, int64_t v) { return p.t < v; });
  if (i == past_.end() || i == past_.begin()) return otherwise;
  const Past &a = *std::prev(i), &b = *i;
  return eis::slerp(a.q, b.q, double(t - a.t) / double(b.t - a.t));
}

int64_t Guide::middle(int64_t end) const {
  return readout_ms_ > 0 ? end - int64_t((readout_ms_ + exposure_ms_) / 2 * 1e6) : end;
}

Vec3 Guide::twist(const Shot& shot) const {
  const int64_t part = int64_t(readout_ms_ / 2 * 1e6);
  return eis::toRotvec(eis::conj(picture(between(shot.t - part, shot.q))) * picture(between(shot.t + part, shot.q)));
}

// Put together what gravity, the pictures and the habit of holding a phone
// upright say about the axes.
void Guide::settle() {
  furthest_ = 0;  // angles so far may have been the wrong way round
  const int before = relative_;
  // The picture's y points down, the phone's up.
  const int gravity = eis::uprightTurn({lean_.x, -lean_.y, lean_.z}), upright = gravity / 90;
  const bool along = gravity >= 0;
  if (gyro_turn_ >= 0) {
    if (tilt_turn_ >= 0) up_turn_ = (gyro_turn_ - tilt_turn_ + 4) % 4;
    else if (along) up_turn_ = upright;
    else up_turn_ = gyro_turn_;
    relative_ = (gyro_turn_ - up_turn_ + 4) % 4;
  } else {
    if (tilt_turn_ >= 0) relative_ = tilt_turn_;
    if (along && shots_.empty()) up_turn_ = upright;
  }
  if (relative_ != before) redo();
}

void Guide::level(const Vec3& up, double dt) {
  // Complementary filter, 1 s time constant after a plain mean of the first
  // second; yaw stays with the gyro.
  const Vec3 e = cross(up, eis::rotate(eis::conj(q_), {0, -1, 0}));
  const double k = std::min(0.5, std::max(dt, 1.0 / ++accels_));
  q_ = q_ * eis::fromRotvec({e.x * k, e.y * k, e.z * k});
  // What gravity has to correct all the time is the gyro's bias (critically damped).
  trim_ = {trim_.x + e.x * dt / 4, trim_.y + e.y * dt / 4, trim_.z + e.z * dt / 4};
}

static Quat normal(const Quat& q) {
  const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}

void Guide::spin(const Vec3& raw, double dt) {
  const Vec3 w = eis::rotate(quarter(relative_), {raw.x - bias_.x, raw.y - bias_.y, raw.z - bias_.z});
  q_ = normal(q_ * eis::fromRotvec({(w.x + trim_.x) * dt, (w.y + trim_.y) * dt, (w.z + trim_.z) * dt}));
}

// The gyro turned out to lie differently: every orientation so far is wrong, not
// only the present one.  Go through the samples again.
void Guide::redo() {
  const double yaw = shots_.empty() ? 0 : toYpr(shots_[0].q).yaw;
  q_ = start_;
  accels_ = 0;
  trim_ = {};
  size_t p = 0, s = 0;
  for (const Sample& i : samples_) {
    if (!i.gyro) {
      level(i.v, i.dt);
      continue;
    }
    spin(i.v, i.dt);
    while (p < past_.size() && past_[p].t < i.t) p++;
    if (p < past_.size() && past_[p].t == i.t) past_[p].q = q_;
    for (; s < shots_.size() && shots_[s].t <= i.t; s++) shots_[s].q = q_;
  }
  if (shots_.empty()) return;
  const Quat back = eis::fromRotvec({0, (yaw - toYpr(shots_[0].q).yaw) * kDeg, 0});  // the heading stays
  q_ = back * q_;
  for (Past& i : past_) i.q = back * i.q;
  for (Shot& i : shots_) i.q = back * i.q;
  if (!sphere_) return;
  // The pictures lie elsewhere now: which dots are they?
  std::fill(done_.begin(), done_.end(), 0), std::fill(visible_.begin(), visible_.end(), 0);
  for (const Shot& i : shots_) {
    const Vec3 f = eis::rotate(picture(i.q), {0, 0, 1});
    size_t nearest = 0;
    for (size_t k = 1; k < targets_.size(); k++)
      if (dot(f, eis::rotate(fromYpr(targets_[k]), {0, 0, 1})) > dot(f, eis::rotate(fromYpr(targets_[nearest]), {0, 0, 1}))) nearest = k;
    done_[nearest] = 1;
    reveal(int(nearest));
  }
}

std::string Guide::accel(int64_t t_ns, const Vec3& imu) {
  accel_seen_ = t_ns;
  if (gyro_t_ && t_ns - gyro_t_ > int64_t(kPause * 1e9)) return paused_ = true, finish("sensor");
  const Vec3 a = axes_.apply(imu);  // specific force: points up when still
  const double g = std::sqrt(dot(a, a));
  if (g < 9 || g > 10.6) return "";
  const Vec3 up = unit(a), world{0, -1, 0};
  if (!ready_) {
    // Shortest rotation taking "up" to the world's up, then face yaw 0.
    const Vec3 axis = cross(up, world);
    const double s = std::sqrt(dot(axis, axis)), angle = std::atan2(s, dot(up, world));
    q_ = s > 1e-9 ? eis::fromRotvec({axis.x * angle / s, axis.y * angle / s, axis.z * angle / s})
                  : dot(up, world) > 0 ? Quat{} : Quat{0, 0, 0, 1};
    Vec3 f = eis::rotate(q_, {0, 0, 1});
    if (f.x * f.x + f.z * f.z < 0.01) f = eis::rotate(q_, {0, 1, 0});
    q_ = eis::fromRotvec({0, -std::atan2(f.x, f.z), 0}) * q_;
    lean_ = up;
    start_ = q_;
    ready_ = true;
    settle();
  } else if (accel_t_ && t_ns > accel_t_) {
    samples_.push_back({t_ns, false, up, (t_ns - accel_t_) * 1e-9});
    level(up, samples_.back().dt);
    lean_ = {lean_.x + 0.2 * (up.x - lean_.x), lean_.y + 0.2 * (up.y - lean_.y), lean_.z + 0.2 * (up.z - lean_.z)};
    // Does the gyro see the same tilting as the accelerometer?  They share one
    // registry entry, but nobody has proven that it turns both.
    if (gyro_t_ && (!window_.t || t_ns - window_.t > 500000000)) {
      if (window_.t && tilt_turn_ < 0) {
        const Quat moved = eis::conj(window_.g) * g_;
        int best = 0;
        for (int j = 0; j < 4; j++) {
          const Vec3 p = eis::rotate(eis::conj(turned(quarter(j), moved)), window_up_);
          tilt_error_[j] += std::pow(p.x - lean_.x, 2) + std::pow(p.y - lean_.y, 2) + std::pow(p.z - lean_.z, 2);
          if (tilt_error_[j] < tilt_error_[best]) best = j;
        }
        bool clear = true;
        for (int j = 0; j < 4; j++)
          clear = clear && (j == best || tilt_error_[j] > 4 * tilt_error_[best] + std::pow(3 * kDeg, 2));
        if (clear) tilt_turn_ = best, settle();
      }
      window_ = {t_ns, q_, g_};
      window_up_ = lean_;
    }
  }
  accel_t_ = t_ns;
  return "";
}

bool Guide::early(int64_t t_ns) {
  const double ahead = gyro_t_ ? (middle(t_ns) - gyro_t_) * 1e-9 : 0;
  paused_ = paused_ || ahead > (sphere_ ? kPause : kBridge);
  return ahead > 0;
}

bool Guide::known(const Shot& shot) const {
  auto i = std::lower_bound(past_.begin(), past_.end(), shot.t, [](const Past& p, int64_t v) { return p.t < v; });
  return i != past_.end() && (i == past_.begin() || i->t - std::prev(i)->t <= int64_t(kPause * 1e9));
}

static bool lying(const Quat& q) { return std::lround(toYpr(q).roll / 90) % 2; }

void Guide::grabbed(int target, int64_t t_ns) {
  const int64_t t = t_ns ? middle(t_ns) : gyro_t_ - kPictureAge;
  const Past* p = at(t);
  if (target != asked_ || held_ || !p) return;
  if (t_ns) early(t_ns);
  if (paused_) return;
  shots_.push_back({target, t, p->q});  // gyro() goes on with one that is early
  if (sphere_) {
    if (shots_.size() == 1 && lying(picture(p->q))) arrange(true), announce_ = true;
    done_[target] = 1;
    reveal(target);
  }
  held_ = true;  // the dot moves on while the picture is being saved
}

bool Guide::captured(int target, bool ok) {
  if (asked_ < 0 || target != asked_) return false;
  grabbed(target);  // for an app that does not say so
  if (!held_) return asked_ = -1, false;
  if (ok) {
    photo_ms_ = exposure_ms_;
  } else {
    shots_.pop_back();
    if (sphere_) done_[target] = 0;
  }
  held_ = false;
  asked_ = -1;
  return ok;
}

void Guide::image(int64_t ta, int64_t tb, const Quat& ab) {
  if (past_.empty() || ta < past_.front().t || tb <= ta || tb > past_.back().t) return;
  const Past *a = at(ta), *b = at(tb);
  const Quat moved = eis::conj(a->g) * b->g;
  auto miss = [&](int k) {
    const Vec3 v = eis::toRotvec(eis::conj(turned(quarter(k), moved)) * ab);
    return std::sqrt(dot(v, v)) / kDeg;
  };
  if (hole_ <= ta || hole_ > tb + 1) {
    int best = 0;
    double second = 1e9;
    for (int k = 1; k < 4; k++)
      if (miss(k) < miss(best)) best = k;
    for (int k = 0; k < 4; k++)
      if (k != best) second = std::min(second, miss(k));
    // One pair may be a repeating pattern or a passer-by.  It is enough to
    // confirm the axes in use, also a slow one beside a gyro that is a degree a
    // second off; to change them takes two more than speak for any other.
    const int now = gyro_turn_ >= 0 ? gyro_turn_ : (up_turn_ + relative_) % 4;
    if (miss(best) < 8 && second > miss(best) + (best == now ? 4 : 8)) {
      votes_[best] = std::min(votes_[best] + 1, 4);
      bool won = true;
      for (int k = 0; k < 4; k++) won = won && (k == best || votes_[best] >= votes_[k] + 2);
      if (gyro_turn_ != best && (best == now || won)) {
        gyro_turn_ = best;
        drift_ = bias_ = {};
        measured_ = 0;
        settle();
      }
    }
    if (gyro_turn_ < 0 || miss(gyro_turn_) > 8) return;  // a bad match, or a scene that moved
    // A panorama is taken at arm's length: near things turn faster than the phone,
    // which looks like a bias of several degrees a second.  film() can tell the two
    // apart, given what the gyro alone says.  Of a gyro never seen at rest that is worse.
    if (!sphere_ && rested_) return;
    // Gyro bias: total disagreement over total time, pulled to zero for 3 s.
    // Only about the vertical: gravity sees the rest, see level().
    const Vec3 d = eis::toRotvec(eis::conj(turned(eis::conj(quarter(gyro_turn_)), ab)) * moved);
    drift_ = {drift_.x + d.x, drift_.y + d.y, drift_.z + d.z};
    measured_ += (b->t - a->t) * 1e-9;
    const Vec3 up = eis::rotate(eis::conj(quarter(relative_)), lean_);
    const double b = dot(up, drift_) / dot(up, up) / (measured_ + 3);
    bias_ = {up.x * b, up.y * b, up.z * b};
  }
  // Yaw the pictures do not confirm; gravity already holds the tilt.
  const Quat expected = a->q * turned(eis::conj(quarter(up_turn_)), ab);
  const Vec3 e = eis::toRotvec(b->q * eis::conj(expected));
  // It built up between the two, not in one step.
  auto back = [&](int64_t t) { return eis::fromRotvec({0, -e.y * std::clamp(double(t - ta) / double(tb - ta), 0.0, 1.0), 0}); };
  for (Past& p : past_)
    if (p.t > ta) p.q = back(p.t) * p.q;
  for (Shot& s : shots_)
    if (s.t > ta) s.q = back(s.t) * s.q;
  q_ = back(tb) * q_;
}

std::string Guide::finish(const char* reason) {
  if (said_done_) return "";
  said_done_ = true;
  return "{\"type\":\"done\",\"captured\":" + std::to_string(shots_.size()) + ",\"reason\":\"" + reason + "\"}";
}

// Along the sweep: yaw, or the angle in the upright plane through the first frame.
double Guide::along(const Quat& q) const {
  const Vec3 f = eis::rotate(picture(q), {0, 0, 1});
  if (!vertical_) return std::atan2(f.x, f.z) / kDeg;
  const double yaw = toYpr(picture(shots_[0].q)).yaw * kDeg;
  return std::atan2(-f.y, f.x * std::sin(yaw) + f.z * std::cos(yaw)) / kDeg;
}

// How far the frames have come since the first one, over any number of turns.
double Guide::swept() const {
  double sum = 0, last = along(shots_[0].q);
  for (size_t i = 1; i < shots_.size(); i++) {
    const double next = along(shots_[i].q);
    sum += wrapped(next - last), last = next;
  }
  return sum;
}

bool Guide::frame(int target, int64_t t_ns) {
  if (early(t_ns)) return false;
  t_ns = middle(t_ns);
  const Past* p = at(t_ns);
  if (sphere_ || said_done_ || !p || !began_ || t_ns < began_ + int64_t(kStartDelay * 1e9)) return false;
  if (std::llabs(p->t - t_ns) > int64_t(kHole * 1e9)) return false;  // nobody knows where it looked
  if (shots_.empty()) {
    // Upright sweeps sideways, lying on its side sweeps up or down.
    vertical_ = std::fabs(lean_.x) > std::fabs(lean_.y);
  } else {
    if (t_ns <= shots_.back().t) return false;
    const double far = swept(), more = wrapped(along(p->q) - along(shots_.back().q)), sum = far + more;
    if (shots_.size() > 1 && far * sum <= 0 && std::fabs(sum) >= kFrameStep) {
      shots_.resize(1);  // went the other way after all
      if (std::fabs(wrapped(along(p->q) - along(shots_[0].q))) > kFrameGap) {
        torn_ = true;
        return false;
      }
    } else if (std::fabs(sum) < std::fabs(far) + kFrameStep) {
      return false;
    } else if (std::fabs(more) > kFrameGap) {
      torn_ = true;
      return false;
    }
  }
  shots_.push_back({target, t_ns, p->q});
  return true;
}

std::string Guide::ask(int target, const Quat& now) {
  asked_ = target;
  const Ypr y = toYpr(now);
  char b[160];
  snprintf(b, sizeof(b), "{\"type\":\"capture\",\"target\":%d,\"yaw\":%.2f,\"pitch\":%.2f,\"roll\":%.2f}", target,
           y.yaw, y.pitch, y.roll);
  return b;
}

// One sample of a panorama: w is the angular velocity in the nominal picture.
std::string Guide::panorama(int64_t t_ns, const Vec3& w) {
  if (!began_) began_ = t_ns;
  const double dt = std::min(0.1, last_ ? (t_ns - last_) * 1e-9 : 0);
  last_ = t_ns;
  if (t_ns - began_ < int64_t(kStartDelay * 1e9)) return "";
  const Quat now = picture(q_);
  if (shots_.empty()) return "";
  // `tilt` is across the sweep, `lean` how the picture's sides lie to it.
  const Ypr start = toYpr(picture(shots_[0].q));
  const Vec3 right{std::cos(start.yaw * kDeg), 0, -std::sin(start.yaw * kDeg)};
  const double far_shot = swept(), angle = far_shot + wrapped(along(q_) - along(shots_.back().q));
  const int sense = (shots_.size() > 1 ? far_shot : angle) < 0 ? -1 : 1;
  const Vec3 forward = eis::rotate(now, {0, 0, 1}), turning = eis::rotate(q_, w);
  const double absolute = vertical_ ? std::asin(std::clamp(dot(forward, right), -1.0, 1.0)) / kDeg : toYpr(now).pitch;
  const double tilt = absolute - (vertical_ ? 0 : start.pitch);
  rate_ += std::min(1.0, dt / kRateSmoothing) * ((vertical_ ? dot(turning, right) : turning.y) / kDeg - rate_);
  const Vec3 across = vertical_ ? right : Vec3{0, 1, 0};
  double lean = std::atan2(dot(eis::rotate(now, {1, 0, 0}), across), dot(eis::rotate(now, {0, 1, 0}), across)) / kDeg;
  const int side = int(std::lround(lean / 90));
  lean -= 90 * side;
  if (angle * furthest_ < 0 || std::fabs(angle) > std::fabs(furthest_)) furthest_ = angle;
  const double far = std::fabs(furthest_), back = std::fabs(angle - furthest_);

  if (std::fabs(far_shot) >= (sweep_ >= 360 ? kFullTurn : sweep_)) return finish("complete");
  if (std::fabs(tilt) > kStopTilt || std::fabs(absolute) > kStopTiltAbsolute) return finish("tilt");
  if (far > kStopBack && back > kStopBack) return finish("back");
  if (std::fabs(rate_) >= kStopRate || torn_) return finish("slow down");
  if (std::fabs(lean) > kStopRoll) return finish("roll");
  if (t_ns - said_ < 30000000) return "";  // 30 updates a second
  said_ = t_ns;
  // Blur is speed times exposure: stock takes the milliseconds off the limits.
  const double quick[] = {std::max(8.0, 25 - exposure_ms_), std::max(20.0, 35 - exposure_ms_)};
  const char *hint = "", *warn = "";
  auto check = [&](const char* name, double value, const double* limits, int i) {
    if (!*hint && value >= limits[i]) hint = name;
  };
  for (int i : {1, 0}) {
    check("slow down", rate_ * sense, quick, i);
    check("roll", std::fabs(lean), kRoll, i);
    check("tilt", std::fabs(tilt), kTilt, i);
    check("tilt", std::fabs(absolute), kSteep, i);
    if (!i || far >= kStopBack) check("back", back, kBack, i);
    if (i) warn = hint;
  }
  // Both arrows show at the start; what is red is said all the same (ebk.a, eco).
  const bool turn = far < kStarted, strong = *warn && !turn;
  if (turn || !*hint) hint = turn ? "turn" : "move";
  char b[360];
  snprintf(b, sizeof(b),
           "{\"type\":\"sweep\",\"hint\":\"%s\",\"warn\":\"%s\",\"strong\":%s,\"angle\":%.1f,\"vertical\":%s,\"roll\":%.1f,\"lean\":%.1f,"
           "\"tilt\":%.1f,\"back\":%.1f,\"rate\":%.1f,\"limit\":%.1f}",
           hint, warn, strong ? "true" : "false", angle, vertical_ ? "true" : "false", toYpr(now).roll, lean, tilt, back, rate_,
           quick[0]);
  return b;
}

std::string Guide::gyro(int64_t t_ns, const Vec3& imu) {
  if (!ready_) return "";
  Vec3 w = axes_.apply(imu);
  if (t_ns <= gyro_t_) return "";
  const Vec3 last = spun_;
  spun_ = w;
  if (const double dt = (t_ns - gyro_t_) * 1e-9; gyro_t_) {
    if (dt > kHole) hole_ = t_ns, w = {(w.x + last.x) / 2, (w.y + last.y) / 2, (w.z + last.z) / 2};
    paused_ = paused_ || dt > kPause;
    if (dt < kBridge) {
      g_ = normal(g_ * eis::fromRotvec({w.x * dt, w.y * dt, w.z * dt}));
      samples_.push_back({t_ns, true, w, dt});
      spin(w, dt);
    }
    w = eis::rotate(quarter(relative_), {w.x - bias_.x, w.y - bias_.y, w.z - bias_.z});
  }
  if (!shots_.empty() && shots_.back().t > gyro_t_) shots_.back().q = q_;  // a picture that came before its gyro
  gyro_t_ = t_ns;
  past_.push_back({t_ns, q_, g_});
  if (past_.front().t < t_ns - 300000000000) past_.pop_front();
  // Without gravity the tilt drifts off.
  if (paused_ || t_ns - accel_seen_ > int64_t(kBridge * 1e9)) return paused_ = true, finish("sensor");
  if (said_done_) return "";
  return sphere_ ? sphere(t_ns, w) : panorama(t_ns, w);
}

// One sample of a photo sphere.
std::string Guide::sphere(int64_t t_ns, const Vec3& w) {
  if (announce_) {  // the layout changed with the first picture
    announce_ = false;
    return planJson();
  }
  if (shots_.empty() && asked_ < 0) {  // the first dot is always straight ahead or above
    const Vec3 f = eis::rotate(q_, {0, 0, 1});
    if (f.x * f.x + f.z * f.z > 0.01) q_ = past_.back().q = eis::fromRotvec({0, -std::atan2(f.x, f.z), 0}) * q_;
  }
  const Quat now = picture(q_);
  const Vec3 forward = eis::rotate(now, {0, 0, 1});
  auto off = [&](size_t i) {
    return std::acos(std::clamp(dot(forward, eis::rotate(fromYpr(targets_[i]), {0, 0, 1})), -1.0, 1.0)) / kDeg;
  };
  int nearest = 0, target = -1;  // of all, and of those to be taken
  for (int i = 0; i < int(targets_.size()); i++) {
    if (off(i) < off(nearest)) nearest = i;
    if (visible_[i] && !done_[i] && (target < 0 || off(i) < off(target))) target = i;
  }
  if (target < 0) return asked_ < 0 ? finish("complete") : "";
  const Ypr facing = toYpr(now);
  const double speed = std::sqrt(dot(w, w));  // rad/s
  const bool level = std::fabs(facing.pitch) > 40 ||
      (std::fabs(facing.roll - 90 * std::round(facing.roll / 90)) < 20 &&
       (shots_.empty() || lying(now) == lying(picture(shots_[0].q))));
  const bool on = nearest == target && off(target) < hitAngle(speed / kDeg);
  const bool fast = speed > sphereSpeed(photo_ms_);
  const bool good = on && level && !fast;
  if (!good) ring_ = 0;
  else if (!ring_) ring_ = t_ns;
  const int64_t held = good ? t_ns - ring_ : 0;
  // The first picture waits for a steady 1.2 s, the others for nothing.
  if (asked_ < 0 && good && (!shots_.empty() || held >= 1200000000)) return ask(target, now);
  const char* hint = !level ? "level" : on && fast ? "slow down" : "move";
  char b[320];
  snprintf(b, sizeof(b),
           "{\"type\":\"aim\",\"yaw\":%.2f,\"pitch\":%.2f,\"roll\":%.2f,\"speed\":%.1f,\"ring\":%.2f,\"hint\":\"%s\",\"dots\":[",
           facing.yaw, facing.pitch, facing.roll, speed / kDeg, shots_.empty() ? std::min(1.0, held / 1.2e9) : 0, hint);
  // Where all the dots that wait lie, the nearest first.  For the newest sample, not for the older
  // picture on the screen: stock asks for the present pose whenever it draws (esr.onDrawFrame).
  std::vector<int> dots{target};
  for (int i = 0; i < int(targets_.size()); i++)
    if (i != target && visible_[i] && !done_[i]) dots.push_back(i);
  std::string s = b;
  for (int i : dots) {
    const Vec3 in = eis::rotate(eis::conj(now), eis::rotate(fromYpr(targets_[i]), {0, 0, 1}));
    const double ahead = std::max(in.z, 0.05);  // behind the phone: the way to turn
    snprintf(b, sizeof(b), "%s{\"id\":%d,\"dx\":%.2f,\"dy\":%.2f,\"off\":%.1f}", i == target ? "" : ",", i,
             std::atan2(in.x, ahead) / kDeg, std::atan2(-in.y, ahead) / kDeg, std::acos(std::clamp(in.z, -1.0, 1.0)) / kDeg);
    s += b;
  }
  return s + "]}";
}

}  // namespace pano
