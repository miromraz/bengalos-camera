// SPDX-License-Identifier: GPL-3.0-or-later
#include "ssc.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <ctime>
#include <fstream>
#include <linux/qrtr.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#ifndef AF_QIPCRTR
#define AF_QIPCRTR 42
#endif

namespace ssc {
namespace {

enum : uint32_t {
  kReqAttributes = 1, kReqDisable = 10, kReqSuid = 512, kReqEnable = 513,
  kRespAttributes = 128, kRespSuid = 768, kRespMeasurement = 1025,
};
constexpr int kAttrAvailable = 3, kAttrSampleRate = 6;
constexpr uint32_t kQrtrServiceSsc = 400;

// --- protobuf, only the wire types these messages use ---
void varint(Bytes& b, uint64_t v) {
  while (v >= 0x80) { b.push_back(uint8_t(v) | 0x80); v >>= 7; }
  b.push_back(uint8_t(v));
}
void tag(Bytes& b, int field, int type) { varint(b, uint64_t(field) << 3 | type); }
void fixed(Bytes& b, uint64_t v, int n) {
  for (int i = 0; i < n; i++) b.push_back(uint8_t(v >> (8 * i)));
}
void blob(Bytes& b, int field, const uint8_t* p, size_t n) {
  tag(b, field, 2);
  varint(b, n);
  b.insert(b.end(), p, p + n);
}
void blob(Bytes& b, int field, const Bytes& v) { blob(b, field, v.data(), v.size()); }

struct Field {
  int number = 0, type = 0;
  uint64_t value = 0;
  const uint8_t* data = nullptr;
  size_t size = 0;
  float f32() const { uint32_t u = uint32_t(value); float f; memcpy(&f, &u, 4); return f; }
  Bytes bytes() const { return Bytes(data, data + size); }
};

struct Reader {
  const uint8_t *p, *end;
  bool ok = true;
  Reader(const uint8_t* d, size_t n) : p(d), end(d + n) {}
  explicit Reader(const Bytes& b) : Reader(b.data(), b.size()) {}
  uint64_t var() {
    uint64_t v = 0;
    for (int s = 0; s < 64 && p < end; s += 7) {
      uint8_t c = *p++;
      v |= uint64_t(c & 0x7f) << s;
      if (!(c & 0x80)) return v;
    }
    ok = false;
    return 0;
  }
  bool next(Field* f) {
    if (!ok || p >= end) return false;
    uint64_t key = var();
    f->number = int(key >> 3);
    f->type = int(key & 7);
    int n = f->type == 1 ? 8 : f->type == 5 ? 4 : 0;
    if (f->type == 0) {
      f->value = var();
    } else if (n) {
      if (end - p < n) return ok = false;
      f->value = 0;
      for (int i = 0; i < n; i++) f->value |= uint64_t(p[i]) << (8 * i);
      p += n;
    } else if (f->type == 2) {
      uint64_t len = var();
      if (!ok || len > uint64_t(end - p)) return ok = false;
      f->data = p;
      f->size = size_t(len);
      p += len;
    } else {
      return ok = false;
    }
    return ok;
  }
};

bool parseUid(const Field& src, Uid* uid) {
  Reader r(src.data, src.size);
  for (Field f; r.next(&f);) {
    if (f.number == 1 && f.type == 1) uid->low = f.value;
    if (f.number == 2 && f.type == 1) uid->high = f.value;
  }
  return r.ok;
}

uint16_t le16(const uint8_t* p) { return uint16_t(p[0] | p[1] << 8); }

}  // namespace

Bytes suidRequest(const std::string& data_type) {
  Bytes b;
  blob(b, 1, reinterpret_cast<const uint8_t*>(data_type.data()), data_type.size());
  tag(b, 2, 0); varint(b, 0);
  tag(b, 3, 0); varint(b, 1);
  return b;
}

Bytes enableRequest(float rate_hz) {
  Bytes b;
  uint32_t u;
  memcpy(&u, &rate_hz, 4);
  tag(b, 1, 5); fixed(b, u, 4);
  return b;
}

Bytes clientRequest(Uid uid, uint32_t msg_id, const Bytes& payload) {
  Bytes u, config, body, out;
  tag(u, 1, 1); fixed(u, uid.low, 8);
  tag(u, 2, 1); fixed(u, uid.high, 8);
  tag(config, 1, 0); varint(config, 1);  // processor APSS
  tag(config, 2, 0); varint(config, 0);  // suspend mode wakeup
  if (!payload.empty()) blob(body, 2, payload);
  blob(out, 1, u);
  tag(out, 2, 5); fixed(out, msg_id, 4);
  blob(out, 3, config);
  blob(out, 4, body);
  return out;
}

bool parseResponse(const Bytes& pb, Response* out) {
  *out = Response{};
  Reader r(pb);
  for (Field f; r.next(&f);) {
    if (f.type != 2) continue;
    if (f.number == 1 && !parseUid(f, &out->uid)) return false;
    if (f.number == 2) {
      Event event;
      Reader e(f.data, f.size);
      for (Field g; e.next(&g);) {
        if (g.number == 1 && g.type == 5) event.msg_id = uint32_t(g.value);
        if (g.number == 2 && g.type == 1) event.ticks = g.value;
        if (g.number == 3 && g.type == 2) event.msg = g.bytes();
      }
      if (!e.ok) return false;
      out->events.push_back(std::move(event));
    }
  }
  return r.ok;
}

bool parseSuids(const Bytes& pb, std::string* data_type, std::vector<Uid>* uids) {
  Reader r(pb);
  data_type->clear();
  uids->clear();
  for (Field f; r.next(&f);) {
    if (f.type != 2) continue;
    if (f.number == 1) data_type->assign(reinterpret_cast<const char*>(f.data), f.size);
    if (f.number == 2) {
      Uid uid;
      if (!parseUid(f, &uid)) return false;
      uids->push_back(uid);
    }
  }
  return r.ok;
}

bool parseAttributes(const Bytes& pb, Attributes* out) {
  *out = Attributes{};
  Reader r(pb);
  for (Field attr; r.next(&attr);) {
    if (attr.number != 1 || attr.type != 2) continue;
    Reader a(attr.data, attr.size);
    int id = -1;
    Field array;
    for (Field f; a.next(&f);) {
      if (f.number == 1 && f.type == 0) id = int(f.value);
      if (f.number == 2 && f.type == 2) array = f;
    }
    Reader values(array.data, array.size);
    for (Field v; values.next(&v);) {
      if (v.number != 1 || v.type != 2) continue;
      Reader value(v.data, v.size);
      for (Field f; value.next(&f);) {
        if (id == kAttrSampleRate && f.number == 3 && f.type == 5 && f.f32() > 0)
          out->rates.push_back(f.f32());
        if (id == kAttrAvailable && f.number == 5 && f.type == 0) out->available = f.value != 0;
      }
    }
  }
  return r.ok;
}

bool parseVector(const Bytes& pb, float xyz[3]) {
  Reader r(pb);
  int n = 0;
  for (Field f; r.next(&f);) {
    if (f.number != 1) continue;
    if (f.type == 5 && n < 3) xyz[n++] = f.f32();
    if (f.type == 2)  // packed
      for (size_t i = 0; i + 4 <= f.size && n < 3; i += 4) memcpy(&xyz[n++], f.data + i, 4);
  }
  return r.ok && n == 3 && std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2]);
}

Bytes qmiControl(uint16_t transaction, const Bytes& pb) {
  // flags, transaction, message id 0x20, length, TLV 0x01 data, TLV 0x10 report type
  Bytes b{0};
  fixed(b, transaction, 2);
  fixed(b, 0x0020, 2);
  fixed(b, 3 + 2 + pb.size() + 4, 2);
  b.push_back(0x01);
  fixed(b, pb.size() + 2, 2);
  fixed(b, pb.size(), 2);
  b.insert(b.end(), pb.begin(), pb.end());
  b.push_back(0x10);
  fixed(b, 1, 2);
  b.push_back(1);  // large reports
  return b;
}

bool qmiIndication(const uint8_t* d, size_t n, Bytes* pb) {
  if (n < 7 || d[0] != 4) return false;
  uint16_t id = le16(d + 3);
  if ((id != 0x21 && id != 0x22) || size_t(le16(d + 5)) + 7 > n) return false;
  const uint8_t *p = d + 7, *end = p + le16(d + 5);
  while (end - p >= 3) {
    size_t len = le16(p + 1);
    if (len > size_t(end - p - 3)) return false;
    if (p[0] == 0x02 && len >= 2 && size_t(le16(p + 3)) + 2 <= len) {
      pb->assign(p + 5, p + 5 + le16(p + 3));
      return true;
    }
    p += 3 + len;
  }
  return false;
}

static int64_t nowNs(clockid_t id) {
  timespec t{};
  clock_gettime(id, &t);
  return int64_t(t.tv_sec) * 1000000000 + t.tv_nsec;
}
int64_t bootNowNs() { return nowNs(CLOCK_BOOTTIME); }

bool ClockMap::counterOffset(int64_t* offset_ns) {
#if defined(__aarch64__)
  uint64_t freq, count;
  asm volatile("mrs %0, cntfrq_el0" : "=r"(freq));
  if (freq != 19200000) return false;
  int64_t before = bootNowNs();
  asm volatile("isb; mrs %0, cntvct_el0" : "=r"(count));
  *offset_ns = (before + bootNowNs()) / 2 - ticksToNs(count);
  return true;
#else
  (void)offset_ns;
  return false;
#endif
}

int64_t ClockMap::map(uint64_t ticks, int64_t arrival_boot_ns) {
  int64_t dsp = ticksToNs(ticks);
  if (!have) {
    int64_t counter;
    if (counterOffset(&counter)) {
      int64_t age = arrival_boot_ns - (dsp + counter);
      qtimer = age > -2000000 && age < 500000000;
      if (qtimer) offset_ns = counter;
    }
    if (!qtimer) offset_ns = arrival_boot_ns - dsp;
    have = true;
  } else if (!qtimer) {
    offset_ns = std::min(offset_ns, arrival_boot_ns - dsp);
  }
  return dsp + offset_ns;
}

Rest::Rest(std::string path) : path_(std::move(path)) {
  float v[3];
  std::ifstream in(path_);
  if (in >> v[0] >> v[1] >> v[2] && std::hypot(v[0], v[1], v[2]) < 0.05f) std::copy(v, v + 3, offset_), known_ = true;
}

bool Rest::apply(Sample* s) {
  const bool gyro = s->kind == 'g';
  Window& w = gyro ? gyro_ : accel_;
  const float v[3] = {s->x, s->y, s->z};
  if (gyro) s->x -= offset_[0], s->y -= offset_[1], s->z -= offset_[2];
  if (!w.n) w.from = s->t_ns;
  w.n++;
  for (int i = 0; i < 3; i++) w.sum[i] += v[i], w.square[i] += double(v[i]) * v[i];
  if (s->t_ns - w.from < 2000000000) return false;
  // Lying: 0.001 rad/s and 0.01 m/s2 of noise.  In a hand at least ten times that.
  const double most = gyro ? 0.003 : 0.05;
  bool still = w.n > 50;
  double mean[3];
  for (int i = 0; i < 3; i++) {
    mean[i] = w.sum[i] / w.n;
    still = still && w.square[i] / w.n - mean[i] * mean[i] < most * most;
  }
  w = {};
  if (!gyro) still_ = still;
  // A tripod head that is turned smoothly is faster than a gyro is off (3 degrees a second).
  if (!gyro || !still || !still_ || std::hypot(mean[0], mean[1], mean[2]) > 0.05) return false;
  known_ = true;
  double off = 0;
  for (int i = 0; i < 3; i++) off = std::max(off, std::fabs(mean[i] - offset_[i]));
  if (off < 0.0005) return false;
  std::copy(mean, mean + 3, offset_);
  if (path_.empty()) return true;
  const std::string part = path_ + "." + std::to_string(getpid());  // two may run at once
  std::ofstream out(part);
  out << offset_[0] << ' ' << offset_[1] << ' ' << offset_[2] << '\n';
  out.close();
  if (!out || rename(part.c_str(), path_.c_str())) unlink(part.c_str());
  return true;
}

int connectQrtr(std::string* err) {
  int fd = socket(AF_QIPCRTR, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  auto fail = [&](const char* what) {
    *err = std::string(what) + ": " + strerror(errno);
    if (fd >= 0) close(fd);
    return -1;
  };
  if (fd < 0) return fail("AF_QIPCRTR socket");
  sockaddr_qrtr self{};
  socklen_t len = sizeof(self);
  if (getsockname(fd, reinterpret_cast<sockaddr*>(&self), &len)) return fail("getsockname");
  qrtr_ctrl_pkt query{};
  query.cmd = QRTR_TYPE_NEW_LOOKUP;
  query.server.service = kQrtrServiceSsc;
  sockaddr_qrtr ctrl{};
  ctrl.sq_family = AF_QIPCRTR;
  ctrl.sq_node = self.sq_node;
  ctrl.sq_port = QRTR_PORT_CTRL;
  if (sendto(fd, &query, sizeof(query), 0, reinterpret_cast<sockaddr*>(&ctrl), sizeof(ctrl)) < 0)
    return fail("QRTR lookup");
  for (;;) {
    pollfd p{fd, POLLIN, 0};
    errno = ETIMEDOUT;
    if (poll(&p, 1, 2000) <= 0) return fail("sensor core lookup");
    qrtr_ctrl_pkt reply{};
    if (recv(fd, &reply, sizeof(reply), 0) < 0) return fail("QRTR receive");
    if (reply.cmd != QRTR_TYPE_NEW_SERVER) continue;
    if (!reply.server.service && !reply.server.node) {  // end of list
      errno = ENODEV;
      return fail("QMI service 400 not registered (is hexagonrpcd running?)");
    }
    sockaddr_qrtr peer{};
    peer.sq_family = AF_QIPCRTR;
    peer.sq_node = reply.server.node;
    peer.sq_port = reply.server.port;
    // The lookup stays registered on this socket, so use a fresh one.
    close(fd);
    fd = socket(AF_QIPCRTR, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0 || connect(fd, reinterpret_cast<sockaddr*>(&peer), sizeof(peer))) return fail("QRTR connect");
    return fd;
  }
}

bool stream(int fd, const Options& options, const std::atomic<bool>* stop,
            const std::function<void(const Sample&, const Info&)>& on_sample, std::string* err) {
  struct Sensor {
    const char* type;
    char kind;
    Uid uid;
    bool found = false, enabled = false, streaming = false;
    float rate = 0;
  };
  std::vector<Sensor> sensors{{"gyro", 'g', {}}};
  if (options.accel) sensors.push_back({"accel", 'a', {}});

  Info info;
  uint16_t txn = 1;
  auto send_request = [&](Uid uid, uint32_t id, const Bytes& payload) {
    Bytes m = qmiControl(txn++, clientRequest(uid, id, payload));
    return send(fd, m.data(), m.size(), 0) == ssize_t(m.size());  // QRTR rejects MSG_NOSIGNAL
  };
  const int64_t start = bootNowNs();
  int64_t last_discovery = 0, last_data = 0;
  bool ok = true;
  std::vector<uint8_t> packet(65536);
  while (!(stop && stop->load())) {
    const int64_t now = bootNowNs();
    if (options.seconds > 0 && last_data && now - start > options.seconds * 1e9) break;
    bool streaming = true;
    for (const auto& s : sensors) streaming &= s.streaming;
    if (!streaming && now - start > options.timeout_ms * 1000000ll) {
      *err = sensors[0].streaming ? "accelerometer did not start" : "gyroscope did not start";
      ok = false;
      break;
    }
    if (streaming && now - last_data > 2000000000ll) {
      *err = "sensor stream stalled for 2 s";
      ok = false;
      break;
    }
    if (now - last_discovery > 500000000) {
      last_discovery = now;
      for (const auto& s : sensors)
        if (!s.found && !send_request(kSuid, kReqSuid, suidRequest(s.type))) {
          *err = std::string("send: ") + strerror(errno);
          return false;
        }
    }
    pollfd p{fd, POLLIN, 0};
    int ready = poll(&p, 1, 100);
    if (ready < 0 && errno != EINTR) {
      *err = std::string("poll: ") + strerror(errno);
      ok = false;
      break;
    }
    if (ready <= 0) continue;
    ssize_t n = recv(fd, packet.data(), packet.size(), 0);
    if (n <= 0) {
      *err = "sensor core closed the connection";
      ok = false;
      break;
    }
    const int64_t arrival = bootNowNs();
    Bytes pb;
    Response response;
    if (!qmiIndication(packet.data(), size_t(n), &pb) || !parseResponse(pb, &response)) continue;
    for (const auto& event : response.events) {
      if (response.uid == kSuid) {
        std::string type;
        std::vector<Uid> uids;
        if (event.msg_id != kRespSuid || !parseSuids(event.msg, &type, &uids) || uids.empty()) continue;
        for (auto& s : sensors)
          if (!s.found && type == s.type) {
            s.uid = uids[0];
            s.found = true;
            Bytes attr{0x10, 0x00};  // SscAttrRequest { enable_updates: false }
            send_request(s.uid, kReqAttributes, attr);
          }
        continue;
      }
      for (auto& s : sensors) {
        if (!s.found || !(response.uid == s.uid)) continue;
        if (event.msg_id == kRespAttributes && !s.enabled) {
          Attributes a;
          if (!parseAttributes(event.msg, &a) || !a.available || a.rates.empty()) continue;
          // Highest listed rate, or the lowest one that satisfies --rate.
          s.rate = *std::max_element(a.rates.begin(), a.rates.end());
          if (options.rate_hz > 0)
            for (float r : a.rates)
              if (r >= options.rate_hz && r < s.rate) s.rate = r;
          (s.kind == 'g' ? info.gyro_hz : info.accel_hz) = s.rate;
          s.enabled = send_request(s.uid, kReqEnable, enableRequest(s.rate));
        } else if (event.msg_id == kRespMeasurement) {
          float v[3];
          if (!parseVector(event.msg, v)) continue;
          s.streaming = true;
          last_data = arrival;
          int64_t t = info.clock.map(event.ticks, arrival);
          on_sample({s.kind, t, v[0], v[1], v[2]}, info);
        }
      }
    }
  }
  for (const auto& s : sensors)
    if (s.enabled) send_request(s.uid, kReqDisable, {});
  return ok;
}

}  // namespace ssc
