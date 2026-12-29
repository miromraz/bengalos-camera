// SPDX-License-Identifier: GPL-2.0-or-later
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <gbm.h>
#include <unistd.h>

#define GST_WARNING(...) (void)0
#include "cached_memory.hpp"
#include "gles.hpp"
#include "synth.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

using namespace synth;

static double psnr(const uint8_t* a, const uint8_t* b, size_t n) {
  double e = 0;
  for (size_t i = 0; i < n; i++) e += double(a[i] - b[i]) * (a[i] - b[i]);
  return 10 * std::log10(255.0 * 255.0 * n / std::max(e, 1e-9));
}

// GLES must match the CPU reference; dmabuf input is tried on each render node.
static int testGles(Clip& c) {
  eis::Config cfg;
  cfg.in_w = cfg.out_w = W, cfg.in_h = cfg.out_h = H, cfg.cal = c.cal, cfg.delay = 0, cfg.tuning = testTuning();
  eis::Stabilizer s(cfg, &c.motion);
  eis::Mesh mesh;
  s.push({c.stamps[20]});
  CHECK(s.pop(&mesh));
  // A mesh that rotates the picture, so the comparison is not trivial.
  for (size_t i = 0; i < mesh.xy.size(); i += 2) {
    const float x = mesh.xy[i] - W / 2, y = mesh.xy[i + 1] - H / 2;
    mesh.xy[i] = W / 2 + 0.995f * x - 0.05f * y;
    mesh.xy[i + 1] = H / 2 + 0.05f * x + 0.995f * y;
  }
  std::vector<uint8_t> cpu(W * H * 3 / 2), gpu(cpu.size());
  eis::warpNv12(view(c.frames[20]), view(cpu), mesh);
  int tested = 0, dmabuf = 0, cached = 0;
  const char* nodes[] = {nullptr, "/dev/dri/renderD128", "/dev/dri/renderD129"};
  for (const char* node : nodes) {
    eis::Gles gl;
    std::string err;
    if (!gl.init(W, H, W, H, 2, node, &err)) continue;
    CHECK(gl.upload(1, view(c.frames[20]), &err));
    CHECK(gl.warp(1, mesh, -1, gpu.data(), &err));
    const double y = psnr(cpu.data(), gpu.data(), W * H), uv = psnr(cpu.data() + W * H, gpu.data() + W * H, W * H / 2);
    printf("GLES %s on %s: luma %.1f dB, chroma %.1f dB vs CPU\n", node ? node : "surfaceless",
           gl.renderer().c_str(), y, uv);
    CHECK(y > 40 && uv > 40);
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 30; i++) CHECK(gl.upload(0, view(c.frames[20]), &err) && gl.warp(0, mesh, -1, gpu.data(), &err));
    printf("  640x360 upload+warp+readback %.2f ms (host GPU, not the phone)\n",
           std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 30);
    tested++;
    // The same picture drawn into cached memory, twice: a target is used again.
    const int memory = cached_memory(gl.targetSize()), target = memory < 0 ? -1 : gl.addTarget(memory, &err);
    if (target >= 0) {
      const auto* at = static_cast<const uint8_t*>(mmap(nullptr, gl.targetSize(), PROT_READ, MAP_SHARED, memory, 0));
      CHECK(at != MAP_FAILED);
      for (int slot : {1, 0}) {
        CHECK(gl.upload(slot, view(c.frames[slot ? 20 : 40]), &err) && gl.warp(slot, mesh, -1, gpu.data(), &err));
        CHECK(gl.warp(slot, mesh, target, nullptr, &err));
        cached_read(memory, true);
        CHECK(psnr(gpu.data(), at, gpu.size()) > 60);
        cached_read(memory, false);
      }
      munmap(const_cast<uint8_t*>(at), gl.targetSize());
      cached++;
    }
    printf("  into cached memory: %s\n", target >= 0 ? "the same picture" : err.empty() ? "no /dev/udmabuf" : err.c_str());
    if (memory >= 0) close(memory);
    if (!node) continue;
    int fd = open(node, O_RDWR | O_CLOEXEC);
    gbm_device* gbm = fd >= 0 ? gbm_create_device(fd) : nullptr;
    gbm_bo* bo = gbm ? gbm_bo_create(gbm, W, H * 3 / 2, GBM_FORMAT_R8, GBM_BO_USE_LINEAR) : nullptr;
    void* handle = nullptr;
    uint32_t stride = 0;
    uint8_t* map = bo ? static_cast<uint8_t*>(gbm_bo_map(bo, 0, 0, W, H * 3 / 2, GBM_BO_TRANSFER_WRITE, &stride, &handle))
                      : nullptr;
    if (map) {
      for (int r = 0; r < H * 3 / 2; r++) memcpy(map + size_t(r) * stride, &c.frames[20][size_t(r) * W], W);
      gbm_bo_unmap(bo, handle);
      const int bs = int(gbm_bo_get_stride(bo)), dma = gbm_bo_get_fd(bo);
      std::vector<uint8_t> out(cpu.size());
      if (gl.uploadDmabuf(0, dma, 0, bs, bs * H, bs, &err)) {
        CHECK(gl.warp(0, mesh, -1, out.data(), &err));
        const double d = psnr(cpu.data(), out.data(), out.size());
        printf("  dmabuf import: %.1f dB vs CPU\n", d);
        CHECK(d > 40);
        dmabuf++;
      } else {
        printf("  dmabuf import unavailable: %s\n", err.c_str());
      }
      close(dma);
    }
    if (bo) gbm_bo_destroy(bo);
    if (gbm) gbm_device_destroy(gbm);
    if (fd >= 0) close(fd);
  }
  printf("GLES displays tested: %d, dmabuf paths: %d in, %d out\n", tested, dmabuf, cached);
  if (getenv("REQUIRE_GLES")) CHECK(tested > 0);
  if (getenv("REQUIRE_DMABUF")) CHECK(dmabuf > 0 && cached > 0);
  return 0;
}

int main() {
  Options o;
  Clip c = render(o);
  const Motion2d input = measure(c.frames);
  const double in_jitter = input.jitter / 0.8, in_wobble = input.wobble / 0.8;  // output scale
  printf("input: jitter %.2f px, wobble %.2f px (output scale)\n", in_jitter, in_wobble);
  CHECK(in_jitter > 2);

  auto run = [&](const char* name, const eis::Calibration& cal) {
    uint64_t missing = 0;
    auto out = stabilise(c, cal, nullptr, &missing);
    Motion2d m = measure(out);
    printf("%-22s jitter %.2f px (%.0f%% less), wobble %.2f px, %llu frames without gyro\n", name, m.jitter,
           100 * (1 - m.jitter / in_jitter), m.wobble, (unsigned long long)missing);
    return m;
  };
  const Motion2d good = run("stabilised", c.cal);
  CHECK(good.jitter < 0.2 * in_jitter);
  CHECK(good.wobble < 0.5 * in_wobble);

  eis::Calibration cal = c.cal;
  cal.readout_ms = 0;
  const Motion2d global = run("no rolling shutter", cal);
  CHECK(global.wobble > 1.5 * good.wobble);

  cal = c.cal;
  CHECK(cal.axes.parse("-x,+y,-z"));  // x and y signs flipped
  CHECK(run("wrong gyro sign", cal).jitter > 0.2 * in_jitter);
  cal = c.cal;
  cal.offset_ms += 40;
  CHECK(run("offset wrong by 40 ms", cal).jitter > 0.2 * in_jitter);
  cal = c.cal;
  cal.offset_ms -= 40;
  CHECK(run("offset wrong by -40 ms", cal).jitter > 0.2 * in_jitter);

  // Image-based calibration from deliberately wrong starting values.
  std::vector<eis::Pair> pairs;
  for (int k = 0; k + 1 < N; k++)
    pairs.push_back({c.stamps[k], c.stamps[k + 1],
                     eis::matchBlocks(eis::downscale(c.frames[k].data(), W, H, W, 1),
                                      eis::downscale(c.frames[k + 1].data(), W, H, W, 1), 1)});
  eis::Calibration start = c.cal;
  start.axes = eis::AxisMap();
  start.offset_ms = 25;
  start.focal_px = F * 1.02;  // not fitted
  auto r = eis::calibrate(pairs, c.motion, start, W, H);
  printf("calibration: %s axes %s offset %.2f ms focal %.1f residual %.3f px static %.2f next %.2f %s\n",
         r.ok ? "ok" : "REJECTED", r.cal.axes.str().c_str(), r.cal.offset_ms, r.cal.focal_px, r.residual_px,
         r.static_px, r.second_axes_px, r.why.c_str());
  CHECK(r.ok && r.cal.axes.str() == o.axes);
  CHECK(std::fabs(r.cal.offset_ms - OFFSET_MS) < 1.5);
  CHECK(run("auto-calibrated", r.cal).jitter < 0.2 * in_jitter);
  // Gyro from another moment must be rejected, not fitted.
  eis::Motion unrelated;
  std::mt19937 rng(3);
  std::normal_distribution<double> d(0, 0.2);
  for (int64_t t = T0 - 200000000; t < T0 + N * FRAME + 200000000; t += 20000000)
    unrelated.add(t, d(rng), d(rng), d(rng));
  auto bad = eis::calibrate(pairs, unrelated, c.cal, W, H);
  printf("unrelated gyro: %s (%s)\n", bad.ok ? "ACCEPTED" : "rejected", bad.why.c_str());
  CHECK(!bad.ok);

  // Calibration file round trip and strict parsing.
  std::string err;
  eis::Calibration loaded;
  CHECK(r.cal.save("cal.tmp") && loaded.load("cal.tmp", &err));
  CHECK(loaded.axes.str() == r.cal.axes.str() && std::fabs(loaded.offset_ms - r.cal.offset_ms) < 1e-3);
  FILE* file = fopen("cal.tmp", "w");
  fputs("axes +x,+y,-z\n", file);  // mirrored: not a rotation
  fclose(file);
  CHECK(!loaded.load("cal.tmp", &err));
  remove("cal.tmp");
  CHECK(eis::AxisMap::candidates().size() == 8);
  file = fopen("cal.tmp", "w");
  fputs("stream 0\n", file);
  fclose(file);
  CHECK(!eis::Calibration().axes_known && loaded.load("cal.tmp", &err) && loaded.axes_known);
  CHECK(loaded.axes.str() == "-y,-x,-z" && eis::Calibration().axes.str() == eis::AxisMap::rear(180).str());
  // rear(turn) is the device map after a turn of the stream about z.
  for (int turn = 0; turn < 360; turn += 90) {
    const eis::Vec3 v{0.3, -0.7, 0.2}, r = eis::rotate(eis::fromRotvec({0, 0, turn * M_PI / 180}), v);
    const eis::Vec3 a = eis::AxisMap::rear(turn).apply(v), b = eis::AxisMap::rear(0).apply(r);
    CHECK(std::hypot(a.x - b.x, a.y - b.y) < 1e-9 && std::fabs(a.z - b.z) < 1e-9);
  }
  // Without the version line it is a file whose offset meant something else.
  CHECK(loaded.outdated && loaded.save("cal.tmp") && loaded.load("cal.tmp", &err) && !loaded.outdated);
  remove("cal.tmp");

  // Gravity: long side decides, flat and sideways do not, short glitches neither.
  auto gravity = [](double x, double y, double z, double seconds) {
    eis::StreamTurn t;
    int got = -1;
    for (int64_t i = 0; i < int64_t(seconds * 100); i++) got = t.accel(i * 10000000, {x, y, z});
    return got;
  };
  CHECK(gravity(0.5, 9.6, 1, 1) == 0 && gravity(0.5, -8, -5, 1) == 180);
  CHECK(gravity(9.7, 1, 1, 5) == -1 && gravity(0.2, 0.3, 9.8, 5) == -1 && gravity(0, 9.8, 0, 0.2) == -1);
  CHECK(gravity(0, 15, 0, 5) == -1);
  // Two readings with a hole between them prove nothing.
  eis::StreamTurn sparse;
  CHECK(sparse.accel(0, {0, 9.8, 0}) == -1 && sparse.accel(310000000, {0, 9.8, 0}) == -1);

  // A live stream nobody reads stays bounded; a finished one takes nothing more.
  {
    eis::Motion m;
    m.limit(1000000000);
    for (int64_t t = 0; t < 60000000000; t += 2500000) m.add(t, 0, 0, 0.1);
    CHECK(m.size() < 410 && m.lastTime() == 59997500000);
    m.stopAt(m.lastTime());
    m.add(60000000000, 0, 0, 0.1);
    CHECK(m.lastTime() == 59997500000);
  }

  // Tuning file: every value once, nothing unknown.
  eis::Tuning tuning;
  auto tune = [&](const std::string& text) {
    FILE* f = fopen("tuning.tmp", "w");
    fputs(text.c_str(), f);
    fclose(f);
    return tuning.load("tuning.tmp", &err);
  };
  CHECK(tune(testTuningText()) && tuning.blur_follow == testTuning().blur_follow && tuning.lookahead == 10);
  CHECK(!tune(testTuningText().substr(30)) && !tune(testTuningText() + "colour 3\n") && !tune(""));
  CHECK(!tune(testTuningText() + "crop_margin 0.1\n"));
  remove("tuning.tmp");

  // Exposure: half of it moves the frame's time.  Known, most of what is left is
  // the blur rule following the hand in the long ones (0.22 px without it).
  {
    Options with = o;
    with.exposures = true;
    Clip k = render(with);
    const double known = measure(stabilise(k, k.cal, nullptr)).jitter;
    std::fill(k.exposures.begin(), k.exposures.end(), 0);
    const double unknown = measure(stabilise(k, k.cal, nullptr)).jitter;
    printf("exposure 1 to 31 ms: %.2f px known, %.2f px unknown\n", known, unknown);
    CHECK(known < 0.2 * in_jitter && unknown > 2 * known);
  }

  // Handheld inside the margin: the view stands still.  A fast pan: it follows,
  // starts early and never shows the edge (no point outside the input).
  {
    auto virtuals = [&](double shake, double speed, std::vector<double>* yaw, std::vector<double>* real) {
      eis::Motion m;
      for (int64_t t = 0; t < 6000000000ll; t += 2500000) {
        const double s = t * 1e-9, w = 2 * M_PI;
        m.add(t, shake * std::sin(w * 3 * s), shake * std::sin(w * 2.1 * s) + (s > 2 && s < 3.5 ? speed : 0), 0);
      }
      eis::Config cfg;
      cfg.in_w = 2016, cfg.in_h = 1136, cfg.out_w = 1920, cfg.out_h = 1080, cfg.tuning = testTuning();
      cfg.cal.axes.parse("+x,+y,+z");
      eis::Stabilizer s(cfg, &m);
      eis::Mesh mesh;
      double outside = 0;
      for (int i = 0; i < 150; i++) s.push({500000000 + i * 33333333ll, 10000000});
      while (s.pop(&mesh, true)) {
        yaw->push_back(eis::toRotvec(s.state().virt).y), real->push_back(eis::toRotvec(s.state().real).y);
        for (size_t i = 0; i < mesh.xy.size(); i += 2)
          outside = std::max(outside, std::max(std::fabs(mesh.xy[i] - 1008.0) - 1008, std::fabs(mesh.xy[i + 1] - 568.0) - 568));
      }
      return outside;
    };
    std::vector<double> yaw, real;
    CHECK(virtuals(0.15, 0, &yaw, &real) <= 0.01);
    const auto [lo, hi] = std::minmax_element(yaw.begin(), yaw.end());
    const auto [rlo, rhi] = std::minmax_element(real.begin(), real.end());
    printf("shake of %.2f deg: view moves %.4f deg\n", (*rhi - *rlo) * 57.3, (*hi - *lo) * 57.3);
    CHECK(*rhi - *rlo > 0.01 && *hi - *lo < 1e-3);
    yaw.clear(), real.clear();
    CHECK(virtuals(0, 1.2, &yaw, &real) <= 0.01);
    int first = 0, first_real = 0;
    while (yaw[first] < 0.005) first++;
    while (real[first_real] < 0.005) first_real++;
    printf("pan of 103 deg: view starts %d frames early, ends %.1f deg off\n", first_real - first, (real.back() - yaw.back()) * 57.3);
    CHECK(first < first_real && std::fabs(real.back() - yaw.back()) < 0.12);
  }

  // A pan from before the first frame on.  Its weight stays zero while the window of
  // 0.6 s, 1/3 s of it ahead, reaches back before the first gyro sample: a time, not
  // a number of frames.  In stock 9 frames at 30 fps are 17 at 60.
  for (const auto& [fps, lead, first] : {std::tuple{30, 0.08, 6}, {60, 0.08, 12}, {60, 1.0, 1}}) {
    eis::Motion m;
    for (int64_t t = -int64_t(lead * 1e9); t < 3000000000; t += 2500000) m.add(t, 0, 0.3, 0);
    eis::Config cfg;
    cfg.in_w = 2016, cfg.in_h = 1136, cfg.out_w = 1920, cfg.out_h = 1080, cfg.tuning = testTuning();
    cfg.cal.offset_ms = 0;
    eis::Stabilizer s(cfg, &m);
    eis::Mesh mesh;
    for (int k = 0; k < 90; k++) s.push({7000000 + k * 1000000000ll / fps, 0});
    for (int k = 0; k < 30 && s.pop(&mesh, true); k++) CHECK((s.state().pan > 0) == (k >= first));
  }

  // No gyro at all: plain centre crop, counted.
  {
    Clip blind = c;
    blind.motion = eis::Motion();
    uint64_t missing = 0;
    auto out = stabilise(blind, c.cal, nullptr, &missing);
    CHECK(missing == N && out.size() == size_t(N));
    CHECK(std::abs(out[0][H / 2 * W + W / 2] - c.frames[0][H / 2 * W + W / 2]) < 12);
    // A gyro that stops: the last correction stays, as in stock.
    for (int64_t t = T0 - 200000000; t < T0 + 40 * FRAME; t += 2400000) blind.motion.add(t, 0.05, 0.05, 0);
    out = stabilise(blind, c.cal, nullptr, &missing);
    CHECK(missing > 55 && missing < 65 && out.size() == size_t(N));
  }

  // Holes in the gyro, with the times of our runs of the stock library (30 fps,
  // 26 frames held, readout 16 ms, hole from 2.0 s on): which frames repeat the
  // last result.  In between it goes on, however long the hole was.
  for (const auto& [hole, lost] : std::vector<std::pair<double, std::vector<std::pair<int, int>>>>{
           {0.04, {}}, {0.54, {}}, {0.6, {{50, 51}, {60, 61}}}, {1.0, {{50, 73}}}}) {
    eis::Motion m;
    eis::Config cfg;
    cfg.in_w = 2016, cfg.in_h = 1136, cfg.out_w = 1920, cfg.out_h = 1080, cfg.tuning = testTuning();
    cfg.cal.offset_ms = 0, cfg.cal.readout_ms = 15.98;
    eis::Stabilizer s(cfg, &m);
    eis::Mesh mesh, before;
    int64_t t = -80000000;
    for (int k = 0; k < 140; k++) {
      const int64_t start = k * 100000000ll / 3;  // of the first row's exposure
      for (; t <= start + 10000000; t += 5000000)
        if (t < 2000000000 || t >= int64_t(2e9 + hole * 1e9)) m.add(t, 0, 0.6 + 0.1 * std::sin(t * 2e-9), 0);
      s.push({start + 7990000 + 10000000, 10000000});
      const uint64_t missing = s.framesWithoutGyro();
      if (!s.pop(&mesh)) continue;
      const int out = k - 26;
      bool expect = false;
      for (const auto& [a, b] : lost) expect = expect || (out >= a && out <= b);
      if ((s.framesWithoutGyro() != missing) != expect) printf("hole %.2f s, frame %d\n", hole, out);
      CHECK((s.framesWithoutGyro() != missing) == expect);
      CHECK(out == 0 || (mesh.xy == before.xy) == expect);
      before = mesh;
    }
  }

  // OIS moves the image; with its samples the warp takes that out.
  {
    Options with = o;
    with.ois_px = 3;
    Clip k = render(with);
    const double a = measure(stabilise(k, k.cal, &k.ois)).jitter, b = measure(stabilise(k, k.cal, nullptr)).jitter;
    printf("with OIS shift: %.2f px compensated, %.2f px ignored\n", a, b);
    CHECK(a < 0.5 * b && a < 0.2 * in_jitter);
  }
  CHECK(testGles(c) == 0);
  puts("test_eis ok");
  return 0;
}
