// SPDX-License-Identifier: GPL-2.0-or-later
// Panorama and photo sphere stitcher plus the capture guide.
//
// World: x right, y down, z = yaw 0 at the horizon.  Orientation of a shot is
// yaw (right positive), pitch (up positive), roll (clockwise positive), degrees.
#pragma once
#include <deque>
#include <string>
#include <vector>

#include "eis.hpp"

namespace pano {

struct Image {
  int w = 0, h = 0;
  std::vector<uint8_t> rgb;
};
struct Ypr { double yaw = 0, pitch = 0, roll = 0; };
eis::Quat fromYpr(const Ypr& a);  // camera to world
Ypr toYpr(const eis::Quat& q);

struct Frame {
  Image image;
  bool has_hint = false;
  Ypr hint;  // from the gyro/accelerometer guide, at the middle of the readout
  eis::Vec3 twist;  // radians the phone turned during the readout, about the picture's axes
};

struct Options {
  bool sphere = false;
  double focal_px = 0;  // at the given image size; 0: Pixel 4a rear camera
  int max_width = 0;    // output width; 0: 4096 for spheres, 8192 otherwise
  bool exposure = true;
  bool force = false;   // go on when the pictures do not fit well together
  bool crop = true;     // to the largest fully covered rectangle; not a sphere all the way round
};

struct Result {
  Image image;
  std::vector<eis::Quat> rotations;  // camera to world, per input frame
  double focal_px = 0, rms_px = 0;   // at input size; reprojection of inliers
  double coverage = 0;               // covered fraction before cropping
  int matches = 0;
  // Output geometry: pixel (x, y) of the image is projection pixel
  // (x + left, y + top) with `scale` pixels per radian.
  double scale = 0, center_x = 0, center_y = 0;
  int left = 0, top = 0;
  // A sweep up or down: the image was stitched with up to the right and then
  // turned upright; the geometry above and seam are from before that turn.
  bool lying = false;
  std::vector<uint8_t> seam;  // 1 where the seam labels change
  std::string xmp;            // GPano packet for spheres
};

bool stitch(const std::vector<Frame>& frames, const Options& options, Result* out, std::string* err);

// A panorama from the frames of a continuous turn, in order, each with the
// orientation the guide gives; focal length in pixels of the files.  twists as in Frame, or none.
bool film(const std::vector<std::string>& files, const std::vector<Ypr>& hints, double focal_px,
          const Options& options, Result* out, std::string* err, const std::vector<eis::Vec3>& twists = {});

// Whether a panorama has come round to its first frame, by the pictures.
class Closing {
 public:
  bool next(double swept, const Image& first, const Image& now);  // for each frame of a film, 48 pixels wide or so

 private:
  double best_ = 0, after_ = 0;
};

// Directions of a photo sphere, the first one first.  fovs in degrees.
std::vector<Ypr> plan(double hfov, double vfov);

// Rotation taking picture b into picture a, from the images alone.
bool relate(const Image& a, const Image& b, double focal_px, eis::Quat* ab, const eis::Vec3& twist_a = {},
            const eis::Vec3& twist_b = {});

// JPEG in (EXIF orientation applied, long side reduced to max_side or less,
// *reduction = input pixels per output pixel) and out (with optional XMP).
bool readJpeg(const std::string& path, int max_side, Image* out, double* reduction, std::string* err);
bool writeJpeg(const std::string& path, const Image& image, int quality, const std::string& xmp,
               std::string* err);

// Live capture guidance from the IMU.  Feed every sample; a non-empty return
// is one JSON line for the app.
//
// A panorama has no targets: held upright it goes to either side, lying on its
// side up or down, and keeps a frame of the film every half degree.  Warnings and
// the end follow the stock camera's rules.  A sphere has
// the targets of plan().
//
// The axis map is a starting point, not a truth: the sensor hub's registry can
// turn the stream by a half turn (it did on this phone).  A phone held upright
// tells which way is up, and image() measures the rest.
class Guide {
 public:
  // sensor_axes: IMU to camera SENSOR frame, as in eis.cal.
  Guide(double hfov, double vfov, bool sphere, const eis::AxisMap& sensor_axes, double sweep = 360);
  std::string planJson() const;
  std::string accel(int64_t t_ns, const eis::Vec3& imu);
  std::string gyro(int64_t t_ns, const eis::Vec3& imu);
  // The gyro has not come to the end of this picture yet.  Too far behind, it ends the capture.
  bool early(int64_t t_ns);
  // A panorama's frame whose readout ended at this moment: true if it goes into the film.
  bool frame(int target, int64_t t_ns);
  void grabbed(int target, int64_t t_ns = 0);  // the app holds the picture, not yet saved; 0: of about now
  bool captured(int target, bool ok);  // saved or failed; false: not asked for
  void exposure(double ms) { exposure_ms_ = ms; }  // of the preview, or of the picture grabbed next; 0: not known
  void readout(double ms) { readout_ms_ = ms; }    // from the first line to the last; 0: not known
  // From now on the gyro's rate at rest is taken off already, and what was found out about it is in that.
  void rested() { rested_ = true, drift_ = bias_ = trim_ = {}, measured_ = 0; }
  // Rotation measured between the pictures of two moments (relate()): corrects
  // the axis map, the drift of the yaw and the gyro bias.
  void image(int64_t ta, int64_t tb, const eis::Quat& ab);

  struct Shot { int target; int64_t t; eis::Quat q; };
  const std::vector<Shot>& shots() const { return shots_; }
  bool known(const Shot& shot) const;  // false: no gyro for that moment, and so no orientation
  Ypr orientation(const Shot& shot) const { return toYpr(picture(between(shot.t, shot.q))); }
  eis::Vec3 twist(const Shot& shot) const;  // as in Frame
  std::string finish(const char* reason);
  double swept() const;      // degrees between a panorama's first and last frame
  std::string axes() const;  // what the stream turned out to be, for the log

 private:
  struct Past { int64_t t; eis::Quat q, g; };
  struct Sample { int64_t t; bool gyro; eis::Vec3 v; double dt; };
  const Past* at(int64_t t_ns) const;
  eis::Quat between(int64_t t_ns, const eis::Quat& otherwise) const;
  int64_t middle(int64_t end_ns) const;  // of what a picture saw, from the end of its readout
  eis::Quat picture(const eis::Quat& q) const;
  void settle();
  void redo();
  void level(const eis::Vec3& up, double dt);
  void spin(const eis::Vec3& w, double dt);
  void arrange(bool lying);
  void reveal(int taken);
  std::string sphere(int64_t t_ns, const eis::Vec3& w);
  std::string panorama(int64_t t_ns, const eis::Vec3& w);
  std::string ask(int target, const eis::Quat& now);
  double along(const eis::Quat& q) const;
  std::vector<Ypr> targets_;
  std::vector<char> done_, visible_;
  double hfov_, vfov_, sweep_;
  bool sphere_;
  eis::AxisMap axes_;  // IMU to the upright picture: x right, y down, z ahead
  // Quarter turns about the lens axis still to add: measured ones are -1 until
  // known.  gyro_: gyro to picture; tilt_: gyro to accelerometer.
  int gyro_turn_ = -1, tilt_turn_ = -1, up_turn_ = 0, relative_ = 0;
  bool ready_ = false, held_ = false, said_done_ = false, vertical_ = false, announce_ = false, torn_ = false, paused_ = false;
  eis::Quat q_, g_;  // (nominal) picture frame to world; gyro alone
  eis::Vec3 bias_, drift_, lean_, trim_;  // trim_: of the gyro in the picture frame, from gravity
  double measured_ = 0, tilt_error_[4] = {};
  Past window_{};
  eis::Vec3 window_up_;
  std::deque<Past> past_;
  std::deque<Sample> samples_;  // all of them, 10 kB a second: see redo()
  eis::Quat start_;
  eis::Vec3 spun_;              // the last angular velocity
  int votes_[4] = {};           // of picture pairs, for each gyro_turn_
  std::vector<Shot> shots_;
  int asked_ = -1, accels_ = 0;
  int64_t gyro_t_ = 0, accel_t_ = 0, said_ = 0, began_ = 0, last_ = 0, ring_ = 0;
  int64_t accel_seen_ = 0, hole_ = 0;  // the end of the last hole in the gyro
  bool rested_ = false;
  double exposure_ms_ = 0, readout_ms_ = 0, photo_ms_ = 0;  // photo_ms_: exposure of a sphere's last photo
  double rate_ = 0, furthest_ = 0;  // along a panorama: deg/s, smoothed, and deg
};

}  // namespace pano
