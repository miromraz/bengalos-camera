// SPDX-License-Identifier: GPL-3.0-or-later
// Minimal Snapdragon Sensor Core client: QMI service 400 over QRTR.
// Wire format taken from libssc 0.4.4 (data/*.proto, src/libssc-client.c) and
// libqmi 1.36 data/qmi-service-ssc.json.  libssc itself is not linked: it drops
// the per-event DSP timestamp (handle_report) and cannot select the sample rate
// (it takes the first one the sensor lists).
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace ssc {

using Bytes = std::vector<uint8_t>;

struct Uid {
  uint64_t low = 0, high = 0;
  bool operator==(const Uid& o) const { return low == o.low && high == o.high; }
};
constexpr Uid kSuid{0xABABABABABABABABull, 0xABABABABABABABABull};

struct Event { uint32_t msg_id = 0; uint64_t ticks = 0; Bytes msg; };
struct Response { Uid uid; std::vector<Event> events; };
struct Attributes { std::vector<float> rates; bool available = false; };

Bytes suidRequest(const std::string& data_type);
Bytes enableRequest(float rate_hz);
Bytes clientRequest(Uid uid, uint32_t msg_id, const Bytes& payload);
bool parseResponse(const Bytes& pb, Response* out);
bool parseSuids(const Bytes& pb, std::string* data_type, std::vector<Uid>* uids);
bool parseAttributes(const Bytes& pb, Attributes* out);
bool parseVector(const Bytes& pb, float xyz[3]);

Bytes qmiControl(uint16_t transaction, const Bytes& pb);
// True for a Report Small/Large indication; fills the protobuf payload.
bool qmiIndication(const uint8_t* data, size_t size, Bytes* pb);

// DSP events are stamped with the 19.2 MHz system QTimer (libssc
// ssc-common.proto).  Preferred map: the same counter read from CNTVCT_EL0.
// Fallback when that does not give a plausible age: smallest observed
// (arrival - event) difference.
struct ClockMap {
  bool qtimer = false;
  int64_t offset_ns = 0;
  bool have = false;
  static int64_t ticksToNs(uint64_t ticks) { return (int64_t)(ticks / 12 * 625 + ticks % 12 * 625 / 12); }
  int64_t map(uint64_t ticks, int64_t arrival_boot_ns);
  // offset = BOOTTIME - counter, or false when there is no 19.2 MHz counter.
  static bool counterOffset(int64_t* offset_ns);
};

struct Sample { char kind; int64_t t_ns; float x, y, z; };  // kind 'g' or 'a', t = CLOCK_BOOTTIME

struct Options {
  double rate_hz = 0;  // 0: highest listed by the sensor
  bool accel = true;
  double seconds = 0;  // 0: until stop
  int timeout_ms = 10000;
};

struct Info { ClockMap clock; float gyro_hz = 0, accel_hz = 0; };

// The gyro's rate at rest, which the sensor core leaves in (a degree a second or
// two; its own "gyro_cal" says zero).  Found when the phone lies still for two
// seconds, stiller than any hand, and kept in a file for the next runs.
class Rest {
 public:
  explicit Rest(std::string path);  // "": not kept
  // Takes the offset off a gyro sample.  True if it was just measured anew.
  bool apply(Sample* s);
  const float* offset() const { return offset_; }
  bool known() const { return known_; }  // measured, now or by an earlier run

 private:
  std::string path_;
  float offset_[3] = {};
  struct Window { int64_t from = 0; int n = 0; double sum[3] = {}, square[3] = {}; } gyro_, accel_;
  bool still_ = false;  // the accelerometer's last window
  bool known_ = false;
};

int64_t bootNowNs();
// Connected AF_QIPCRTR socket to the sensor core, or -1 with err set.
int connectQrtr(std::string* err);
// Runs discovery, enables the streams and calls on_sample until stop/seconds.
// fd is any message socket (QRTR, or a SEQPACKET pair in tests).
bool stream(int fd, const Options& options, const std::atomic<bool>* stop,
            const std::function<void(const Sample&, const Info&)>& on_sample, std::string* err);

}  // namespace ssc
