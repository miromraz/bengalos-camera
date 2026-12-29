// SPDX-License-Identifier: GPL-2.0-or-later
// Gyro video stabilisation: integration, the stock camera's virtual-camera filter
// (stock-eis-spec-20261222.md, sections 5 to 7), rolling-shutter warp mesh, CPU
// reference warp and image-based calibration.
//
// Camera frame: x right, y down, z forward in the frame as it leaves the sensor
// (before the display rotation).  Times are CLOCK_BOOTTIME ns.
#pragma once
#include <cstdint>
#include <deque>
#include <iosfwd>
#include <string>
#include <vector>

namespace eis {

struct Vec3 { double x = 0, y = 0, z = 0; };
struct Quat { double w = 1, x = 0, y = 0, z = 0; };
Quat operator*(const Quat& a, const Quat& b);
Quat conj(const Quat& q);
Quat fromRotvec(const Vec3& v);
Vec3 toRotvec(const Quat& q);
Vec3 rotate(const Quat& q, const Vec3& v);
Quat slerp(const Quat& a, const Quat& b, double t);

// camera component i = sign[i] * imu component src[i]
struct AxisMap {
  int src[3] = {1, 0, 2};
  int sign[3] = {1, 1, -1};
  Vec3 apply(const Vec3& v) const;
  Quat apply(const Quat& q) const;  // only valid for proper rotations
  std::string str() const;
  bool parse(const std::string& s);  // "-y,-x,-z"; rejects mirrored maps
  // Rear sensor (picture stands upright after a quarter turn clockwise) for a
  // sensor stream that lies `turn` degrees off the Android device frame:
  //   0    device frame: -y,-x,-z (certain, spec 4.1)
  //   180  x and y negated, what our registry .orient gives: +y,+x,-z
  //   90   raw LSM6DSR chip axes (device x = -chip y, y = +chip x)
  static AxisMap rear(int turn);
  // The 8 rotations that keep z along the lens: four rear, four front.
  static std::vector<AxisMap> candidates();
};

// How far the frame of this accelerometer reading is turned against a phone held
// upright: 0 or 180 degrees, -1 if it does not say.  Android: an upright phone
// reads +9.8 on y.  Nobody films or takes panoramas with the phone upside down,
// so the long side decides.  Lying flat or on its side says nothing, and gravity
// can never tell a quarter turn from a phone on its side.  The one rule for both
// the stabiliser and the panorama guide.
int uprightTurn(const Vec3& up);

// The same for a stream of readings, any of which may be shaken.
class StreamTurn {
 public:
  // Returns 0 or 180 once 0.3 s of readings without a hole agree, before that -1.
  int accel(int64_t t_ns, const Vec3& a);
 private:
  int64_t since_ = 0, last_ = 0;
  int candidate_ = -1, decided_ = -1;
};

struct Calibration {
  // IMU stream to camera; the same default for the stabiliser and the panorama
  // guide.  It is the 180 degree stream: the registry's .orient is x=+y, y=-x
  // where stock has x=-y, y=+x, because iio-sensor-proxy wants y < 0 for an
  // upright phone.  The accelerometer part is proven by working auto-rotate; that
  // the gyro follows is assumed (one registry entry serves both).
  AxisMap axes;
  // Set by a line `axes` or `stream 0|90|180|270` in the file (mode=calibrate
  // writes one).  Unset, gravity may correct the map at run time.
  bool axes_known = false;
  // Frame time -> READOUT of the middle row (the end of its exposure).  CAMSS
  // stamps buffers at completion, so about -readout/2 whatever the exposure;
  // half the exposure is taken off separately.
  double offset_ms = -3.85;
  // Whole frame: rows * line length / pixel rate of imx363.c.
  // 2016x1136 (30, 60, 120 fps): 1136 * 3144 / 464 MHz.  4032x2272: 2272 * 8832 / 840 MHz = 23.89.
  double readout_ms = 7.70;
  // 4.38 mm / (2 * 1.4 um) for the 2x2 binned 2016-wide mode; stock's value, never fitted.
  double focal_px = 1564;
  double focal_width = 2016;
  // load() of a file without the line `version 2`: its offset includes half the
  // exposure and its focal length was fitted.  Only the axes are still good.
  bool outdated = false;
  // Another sensor mode: the buffers are stamped the same time after the last row,
  // so only half of the difference moves the middle one.
  void setReadout(double ms) { offset_ms -= (ms - readout_ms) / 2, readout_ms = ms; }
  bool load(const std::string& path, std::string* err);
  bool save(const std::string& path) const;
};

// Integrated gyro orientation, kept in the IMU frame so a different axis map
// needs no re-integration.
class Motion {
 public:
  void add(int64_t t_ns, double x, double y, double z);  // rad/s; ignores non-increasing t
  // False outside the sampled range; *q then holds the nearest end.
  bool at(double t_ns, Quat* q) const;
  void dropBefore(int64_t t_ns);
  // For a live stream: keep only this much, whether or not anyone reads it.
  void limit(int64_t keep_ns) { keep_ = keep_ns; }
  void stopAt(int64_t t_ns) { end_ = t_ns; }  // later samples are not wanted
  // Whether orientations from t0 to t1 are known, and `ahead` ns more after the
  // first sample past t1.
  bool covers(double t0, double t1, double ahead) const;
  size_t size() const { return samples_.size(); }
  int64_t lastTime() const { return samples_.empty() ? INT64_MIN : samples_.back().t; }
  int64_t firstTime() const { return samples_.empty() ? INT64_MAX : samples_.front().t; }
  // Rotation vectors between samples at least `step` apart, from t0 to t1.
  std::vector<Vec3> steps(double t0, double t1, double step_ns) const;
  bool load(const std::string& path, std::string* err);  // sunfish-imu output
  void write(std::ostream& out) const;
 private:
  struct Sample { int64_t t; Vec3 w; Quat q; };
  std::deque<Sample> samples_;
  int64_t keep_ = 0, end_ = INT64_MAX;
};

// OIS image shift in input pixels: the scene appears at projection + shift.
struct Ois {
  struct Sample { int64_t t; double x, y; };
  std::deque<Sample> samples;
  // Mean over the exposure around t.  Held before the first and for 30 ms after
  // the last sample, as stock does; false beyond that.
  bool at(double t_ns, double exposure_ns, double* x, double* y) const;
  bool load(const std::string& path, std::string* err);  // lines "o t_ns x_px y_px"
};

constexpr int kGrid = 32;
// Input pixel coordinates (image spans 0..w) at (kGrid+1)^2 output grid points.
struct Mesh { std::vector<float> xy; };

// Numbers of the filter.  They are the vendor's tuning, so there are no defaults
// and none are in git: the device integrator must supply a separate tuning file.
struct Tuning {
  double crop_margin, inner_margin;             // of the frame size, per side
  double history_angle, history_limit;          // constant-speed prediction
  double pan_window_s, pan_offset, pan_slope, pan_speed, pan_entry_level, pan_entry_smooth;
  double lookahead, wide_sigma;                 // steps of 1/30 s
  double protrusion_ref, protrusion_exponent;
  double protect_smooth, protect_step;
  double blur_slope, blur_centre, blur_linear, blur_linear_offset, blur_switch, blur_decay, blur_follow;
  bool load(const std::string& path, std::string* err);  // "name value" lines, all required
};

struct Config {
  int in_w = 0, in_h = 0, out_w = 0, out_h = 0;
  int delay = 26;  // frames held back; the filter looks 1/3 s ahead
  Calibration cal;
  Tuning tuning{};
};

struct FrameTime {
  int64_t t = 0;            // stamp, see Calibration::offset_ms
  int64_t exposure_ns = 0;  // 0: unknown
  double breathing = 1;     // field of view at this focus position / nominal
};

class Stabilizer {
 public:
  Stabilizer(const Config& config, const Motion* motion, const Ois* ois = nullptr);
  void push(const FrameTime& frame) { frames_.push_back(frame); }
  // Mesh for the oldest frame not yet emitted, once `delay` frames follow it (or
  // flush).  Call right after push.
  bool pop(Mesh* mesh, bool flush = false);
  // Gyro time up to which waiting still improves the oldest frame.
  double wants() const;
  void setAxes(const AxisMap& axes) { c_.cal.axes = axes; }
  void setReadout(double ms) { c_.cal.setReadout(ms); }
  int pending() const { return int(frames_.size()); }
  bool started() const { return count_ > 0; }
  uint64_t framesWithoutGyro() const { return missing_; }
  uint64_t framesAtCropLimit() const { return limited_; }

  // The last emitted frame, for tests: camera and output orientation, weights.
  struct State {
    Quat real, virt;
    double pan = 0, blur = 0, protect = 0;
  };
  const State& state() const { return s_; }

 private:
  struct Rows;  // camera orientation and lens shift down one frame
  Rows rows(double mid_ns, double exposure_ns) const;
  void point(const Rows& rows, const Quat& virt, double f_in, double u, double v, double* x, double* y) const;
  bool covers(const Rows& rows, const Quat& virt, double f_in) const;
  Quat camera(double t_ns) const;
  Quat filter(double mid_ns, const FrameTime& frame);
  double focal() const { return c_.cal.focal_px * c_.in_w / c_.cal.focal_width; }
  Config c_;
  const Motion* motion_;
  const Ois* ois_;
  std::deque<FrameTime> frames_;
  State s_;
  double previous_mid_ = 0, protect_smooth_ = 0;
  double back_ = -1e300;  // first frame after the last loss, ns
  bool lost_ = false;
  uint64_t count_ = 0, missing_ = 0, limited_ = 0;
  Mesh last_;
};

struct Nv12 {
  uint8_t *y = nullptr, *uv = nullptr;
  int w = 0, h = 0, ystride = 0, uvstride = 0;
};
void warpNv12(const Nv12& in, const Nv12& out, const Mesh& mesh);  // reference for the shader

// --- image-based estimate ---
struct Gray {
  int w = 0, h = 0;
  std::vector<uint8_t> p;
};
Gray downscale(const uint8_t* y, int w, int h, int stride, int factor);
// Block motion from a to b, in full-resolution pixels, origin at image centre.
struct Flow { double x, y, dx, dy; };
std::vector<Flow> matchBlocks(const Gray& a, const Gray& b, int factor);

struct Pair { int64_t ta, tb; std::vector<Flow> flow; int64_t ea = 0, eb = 0; };  // e: exposure, ns
// Mean capped residual (px) between measured flow and the gyro prediction.
double flowResidual(const std::vector<Pair>& pairs, const Motion& motion, const Calibration& cal,
                    int w, int h);
struct CalibrationReport {
  Calibration cal;
  double residual_px = 0;   // with the result
  double static_px = 0;     // assuming no rotation at all
  double second_axes_px = 0;  // best other axis map
  double offset_error_ms = 0;  // standard error, from separate parts of the clip
  size_t vectors = 0;
  bool ok = false;
  std::string why;
};
CalibrationReport calibrate(const std::vector<Pair>& pairs, const Motion& motion, const Calibration& start,
                            int w, int h);
// What calibrate() needs, without any picture: gyro samples and motion vectors.
// Readout, focal length and first offset of `start` go with it.
bool saveClip(const std::string& path, const std::vector<Pair>& pairs, const Motion& motion, const Calibration& start,
              int w, int h);
bool loadClip(const std::string& path, std::vector<Pair>* pairs, Motion* motion, Calibration* start, int* w, int* h,
              std::string* err);

}  // namespace eis
