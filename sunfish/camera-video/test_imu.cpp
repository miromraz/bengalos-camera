// SPDX-License-Identifier: GPL-3.0-or-later
// Wire vectors below were produced by `protoc --encode` from libssc 0.4.4
// data/*.proto, so the hand-written codec is checked against the real schema.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <random>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

#include "ssc.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

using ssc::Bytes;

static Bytes hex(const char* s) {
  Bytes b;
  for (; s[0] && s[1]; s += 2) b.push_back(uint8_t(std::stoi(std::string(s, 2), nullptr, 16)));
  return b;
}

static const char* kSuidReq = "0a046779726f10001801";
static const char* kClientReq =
    "0a1209abababababababab11abababababababab15000200001a0408011000220c120a0a046779726f10001801";
static const char* kEnable = "0d0000d043";
static const char* kSuidResp = "0a046779726f12120988776655443322111100ffeeddccbbaa99";
static const char* kAttrResp =
    "0a19080612150a051d0000c8410a051d0000d0430a051d000050430a08080312040a022801";
static const char* kClientResp =
    "0a120988776655443322111100ffeeddccbbaa9912210d010400001100f82401000000001a110d0000003f0d0000"
    "80be0d00000040100312200d010400001180b32501000000001a100a0c0000003f000080be000000401003";

static void le(Bytes& b, uint64_t v, int n) {
  for (int i = 0; i < n; i++) b.push_back(uint8_t(v >> (8 * i)));
}

// SscClientResponse with one event, wrapped in a Report Large indication.
static Bytes indication(ssc::Uid uid, uint32_t msg_id, uint64_t ticks, const Bytes& msg) {
  Bytes u{0x09}, body{0x0d}, pb{0x0a}, q{4};
  le(u, uid.low, 8); u.push_back(0x11); le(u, uid.high, 8);
  le(body, msg_id, 4); body.push_back(0x11); le(body, ticks, 8);
  body.push_back(0x1a); body.push_back(uint8_t(msg.size()));
  body.insert(body.end(), msg.begin(), msg.end());
  pb.push_back(uint8_t(u.size())); pb.insert(pb.end(), u.begin(), u.end());
  pb.push_back(0x12); pb.push_back(uint8_t(body.size())); pb.insert(pb.end(), body.begin(), body.end());
  le(q, 1, 2); le(q, 0x22, 2); le(q, 11 + 5 + pb.size(), 2);
  q.push_back(1); le(q, 8, 2); le(q, 7, 8);
  q.push_back(2); le(q, pb.size() + 2, 2); le(q, pb.size(), 2);
  q.insert(q.end(), pb.begin(), pb.end());
  return q;
}

int main() {
  CHECK(ssc::suidRequest("gyro") == hex(kSuidReq));
  CHECK(ssc::clientRequest(ssc::kSuid, 512, hex(kSuidReq)) == hex(kClientReq));
  CHECK(ssc::enableRequest(416) == hex(kEnable));

  std::string type;
  std::vector<ssc::Uid> uids;
  CHECK(ssc::parseSuids(hex(kSuidResp), &type, &uids));
  const ssc::Uid gyro{0x1122334455667788ull, 0x99AABBCCDDEEFF00ull};
  CHECK(type == "gyro" && uids.size() == 1 && uids[0] == gyro);

  ssc::Attributes attr;
  CHECK(ssc::parseAttributes(hex(kAttrResp), &attr));
  CHECK(attr.available && attr.rates.size() == 3 && attr.rates[1] == 416);

  ssc::Response r;
  CHECK(ssc::parseResponse(hex(kClientResp), &r));
  CHECK(r.uid == gyro && r.events.size() == 2 && r.events[0].msg_id == 1025);
  CHECK(r.events[0].ticks == 19200000 && ssc::ClockMap::ticksToNs(r.events[0].ticks) == 1000000000);
  CHECK(ssc::ClockMap::ticksToNs(r.events[1].ticks) == 1002500000);
  for (const auto& e : r.events) {  // unpacked and packed float arrays
    float v[3];
    CHECK(ssc::parseVector(e.msg, v) && v[0] == 0.5f && v[1] == -0.25f && v[2] == 2);
  }
  // Truncated input must be rejected, never read past the end.
  for (size_t n = 0; n < hex(kClientResp).size(); n++) {
    Bytes cut = hex(kClientResp);
    cut.resize(n);
    ssc::parseResponse(cut, &r);
    Bytes q = indication(gyro, 1025, 1, hex(kSuidResp));
    q.resize(n < q.size() ? n : 0);
    Bytes pb;
    CHECK(!ssc::qmiIndication(q.data(), q.size(), &pb));
  }

  // Clock map without a system counter: smallest transport delay wins.
  {
    ssc::ClockMap m;
    int64_t counter;
    if (!ssc::ClockMap::counterOffset(&counter)) {
      CHECK(m.map(19200000, 5000000000) == 5000000000 && !m.qtimer);
      CHECK(m.map(38400000, 5900000000) == 5900000000);  // less delayed: offset drops
      CHECK(m.map(57600000, 7000000000) == 6900000000);  // delayed: offset held
    }
  }

  // Full session against a fake sensor core.
  int fd[2];
  CHECK(socketpair(AF_UNIX, SOCK_SEQPACKET, 0, fd) == 0);
  std::vector<std::string> log;
  std::thread server([&] {
    uint8_t in[4096];
    bool sent_stream = false;
    for (;;) {
      ssize_t n = recv(fd[1], in, sizeof(in), 0);
      if (n <= 0) return;
      // QMI header 7, TLV header 3, array length 2
      Bytes pb(in + 12, in + 12 + (in[10] | in[11] << 8));
      ssc::Uid uid;
      memcpy(&uid.low, pb.data() + 3, 8);
      memcpy(&uid.high, pb.data() + 12, 8);
      uint32_t id;
      memcpy(&id, pb.data() + 21, 4);
      log.push_back(std::to_string(id));
      auto reply = [&](const Bytes& m) { send(fd[1], m.data(), m.size(), MSG_NOSIGNAL); };
      if (id == 512) reply(indication(ssc::kSuid, 768, 0, hex(kSuidResp)));
      if (id == 1) reply(indication(gyro, 128, 0, hex(kAttrResp)));
      if (id == 513 && !sent_stream) {
        sent_stream = true;
        // The requested rate must be the highest listed one.
        Bytes rate = ssc::clientRequest(gyro, 513, ssc::enableRequest(416));
        if (pb != rate) log.push_back("wrong-rate");
        Bytes sample = hex("0d0000003f0d000080be0d000000401003");
        int64_t counter = 0;
        uint64_t base = 19200000ull * 100;
        if (ssc::ClockMap::counterOffset(&counter))
          base = uint64_t((ssc::bootNowNs() - counter) * 12 / 625);
        for (int i = 0; i < 100; i++) reply(indication(gyro, 1025, base + i * 46154, sample));
      }
      if (id == 10) return;
    }
  });
  ssc::Options options;
  options.accel = false;
  std::atomic<bool> stop{false};
  std::vector<ssc::Sample> samples;
  std::string err;
  bool ok = ssc::stream(fd[0], options, &stop, [&](const ssc::Sample& s, const ssc::Info& info) {
    samples.push_back(s);
    if (info.gyro_hz != 416) stop = true;
    if (samples.size() == 100) stop = true;
  }, &err);
  server.join();
  CHECK(ok);
  CHECK(samples.size() == 100 && samples[0].kind == 'g' && samples[0].z == 2);
  for (size_t i = 1; i < samples.size(); i++) {
    int64_t d = samples[i].t_ns - samples[i - 1].t_ns;
    // qtimer: exact spacing; arrival map may tighten during a burst
    CHECK(d > 0 && d <= 2404000);
  }
  CHECK((log == std::vector<std::string>{"512", "1", "513", "10"}));
  close(fd[0]);
  close(fd[1]);

  // The offset at rest: found lying, not in a hand, not while turning, and kept.
  {
    const std::string kept = "gyro-rest.tmp";
    unlink(kept.c_str());
    std::mt19937 rng(1);
    std::normal_distribution<double> noise(0, 1);
    auto run = [&](ssc::Rest& rest, double tremor, double turn, double seconds) {
      ssc::Sample g{};
      for (int64_t i = 0; i < seconds * 100; i++) {
        const double w = tremor * std::sin(i * 0.31);
        ssc::Sample a{'a', i * 10000000, float(0.01 * noise(rng)), float(0.01 * noise(rng)), float(9.8 + 3 * w)};
        rest.apply(&a);
        g = {'g', i * 10000000 + 1, float(0.03 + turn + w + 0.001 * noise(rng)), float(-0.012 + 0.001 * noise(rng)), float(0.006 + 0.001 * noise(rng))};
        rest.apply(&g);
      }
      return std::hypot(g.x - turn, g.y, g.z);
    };
    ssc::Rest hand(kept), turning(kept), lying(kept);
    CHECK(run(hand, 0.02, 0, 10) > 0.015 && run(turning, 0, 0.2, 10) > 0.015);
    CHECK(access(kept.c_str(), F_OK) && !hand.known() && !turning.known());
    CHECK(run(lying, 0, 0, 5) < 0.006 && std::fabs(lying.offset()[0] - 0.03) < 0.0005);
    ssc::Rest next(kept);
    CHECK(lying.known() && next.known());
    CHECK(std::fabs(next.offset()[0] - 0.03) < 0.0005 && std::fabs(next.offset()[1] + 0.012) < 0.0005);
    run(next, 0.02, 0, 10);  // moving again does not spoil it
    CHECK(std::fabs(next.offset()[0] - 0.03) < 0.0005);
    unlink(kept.c_str());
  }
  puts("test_imu ok");
  return 0;
}
