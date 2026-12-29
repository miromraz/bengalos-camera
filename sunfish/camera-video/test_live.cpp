// SPDX-License-Identifier: GPL-3.0-or-later
// The element against a pretended sensor core, in real time: what only happens
// live.  Frames carry no metadata, their time comes from the PTS.
#include "gsteis.cpp"

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <fcntl.h>
#include <sstream>

#include "synth.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

static std::vector<ssc::Sample> g_samples;       // CLOCK_BOOTTIME
static std::atomic<int64_t> g_delay{80000000};   // how late the sensor core delivers
static std::atomic<bool> g_open{true};

namespace ssc {
int64_t bootNowNs() {
  timespec t;
  clock_gettime(CLOCK_BOOTTIME, &t);
  return t.tv_sec * 1000000000ll + t.tv_nsec;
}
int connectQrtr(std::string*) { return open("/dev/null", O_RDONLY); }
bool stream(int, const Options&, const std::atomic<bool>* stop,
            const std::function<void(const Sample&, const Info&)>& on_sample, std::string*) {
  size_t i = 0;
  while (!*stop) {
    for (; g_open && i < g_samples.size() && g_samples[i].t_ns <= bootNowNs() - g_delay; i++) on_sample(g_samples[i], {});
    g_usleep(2000);
  }
  return true;
}
}  // namespace ssc

static SunfishEis* element(GstElement* pipeline) {
  GstElement* e = gst_bin_get_by_name(GST_BIN(pipeline), "eis");
  gst_object_unref(e);  // the pipeline keeps it
  return reinterpret_cast<SunfishEis*>(e);
}

// A recording: the time stamps start at 5 s of the segment, the gyro is late.
static int record() {
  using namespace synth;
  Clip c = render(Options{});
  CHECK(c.cal.save("cal.tmp"));
  FILE* f = fopen("tuning.tmp", "w");
  fputs(testTuningText().c_str(), f);
  fclose(f);
  GstElement* pipeline = gst_parse_launch(
      "appsrc name=in format=time is-live=true handle-segment-change=true ! sunfisheis name=eis calibration=cal.tmp tuning=tuning.tmp ! "
      "appsink name=out sync=false", nullptr);
  CHECK(pipeline);
  GstElement* in = gst_bin_get_by_name(GST_BIN(pipeline), "in");
  GstElement* out = gst_bin_get_by_name(GST_BIN(pipeline), "out");
  SunfishEis* eis = element(pipeline);

  const int64_t origin = ssc::bootNowNs() + 500000000 - T0;
  // Two minutes of old samples first: nobody has read them.
  for (int64_t t = T0 - 120000000000; t < T0 - 200000000; t += 2500000) g_samples.push_back({'g', t + origin, 0, 0, 0});
  long long t;
  float x, y, z;
  std::istringstream log(c.gyro_log);
  for (std::string line; std::getline(log, line);)
    if (sscanf(line.c_str(), "g %lld %f %f %f", &t, &x, &y, &z) == 4) g_samples.push_back({'g', t + origin, x, y, z});
  for (t += 2500000; t < T0 + N * FRAME + 3000000000; t += 2500000) g_samples.push_back({'g', t + origin, x, y, z});

  gst_element_set_state(pipeline, GST_STATE_PLAYING);
  // Before the caps the longest delay is announced, not none.
  GstQuery* query = gst_query_new_latency();
  gboolean live;
  GstClockTime min = 0, max;
  CHECK(gst_pad_query(eis->src, query));
  gst_query_parse_latency(query, &live, &min, &max);
  gst_query_unref(query);
  CHECK(min >= 26 * (GST_SECOND / 30));

  GstClock* clock = gst_element_get_clock(pipeline);
  const int64_t running = int64_t(gst_clock_get_time(clock) - gst_element_get_base_time(pipeline)) - ssc::bootNowNs();
  gst_object_unref(clock);
  GstCaps* caps = gst_caps_from_string("video/x-raw,format=NV12,width=640,height=360,framerate=30/1");
  GstSegment segment;
  gst_segment_init(&segment, GST_FORMAT_TIME);
  segment.start = segment.position = segment.time = 5 * GST_SECOND;
  for (int k = 0; k < N; k++) {
    const int64_t at = c.stamps[k] + origin;
    if (const int64_t early = at - ssc::bootNowNs(); early > 0) g_usleep(early / 1000);
    GstBuffer* b = gst_buffer_new_allocate(nullptr, c.frames[k].size(), nullptr);
    gst_buffer_fill(b, 0, c.frames[k].data(), c.frames[k].size());
    GST_BUFFER_PTS(b) = 5 * GST_SECOND + at + running;
    GstSample* sample = gst_sample_new(b, caps, &segment, nullptr);
    gst_buffer_unref(b);
    CHECK(gst_app_src_push_sample(GST_APP_SRC(in), sample) == GST_FLOW_OK);
    gst_sample_unref(sample);
  }
  gst_caps_unref(caps);
  gst_app_src_end_of_stream(GST_APP_SRC(in));
  std::vector<std::vector<uint8_t>> frames;
  while (GstSample* sample = gst_app_sink_try_pull_sample(GST_APP_SINK(out), 20 * GST_SECOND)) {
    GstBuffer* b = gst_sample_get_buffer(sample);
    frames.emplace_back(gst_buffer_get_size(b));
    gst_buffer_extract(b, 0, frames.back().data(), frames.back().size());
    gst_sample_unref(sample);
  }
  CHECK(frames.size() == size_t(N));
  const double before = measure(c.frames).jitter / 0.8, after = measure(frames).jitter;
  const uint64_t missing = eis->s->stabilizer->framesWithoutGyro();
  size_t kept;
  {
    std::lock_guard<std::mutex> lock(eis->s->mutex);
    kept = eis->s->motion.size();
  }
  printf("live: jitter %.2f -> %.2f px, %d frames without gyro, %zu samples kept\n", before, after, int(missing), kept);
  CHECK(after < 0.2 * before && missing == 0 && kept < 13000);
  gst_element_set_state(pipeline, GST_STATE_NULL);

  // Another delay than announced: the pipeline is told.
  g_object_set(eis, "delay", 14, nullptr);
  gst_element_set_state(pipeline, GST_STATE_PLAYING);
  eis->s->latency = 0;
  GstBuffer* b = gst_buffer_new_allocate(nullptr, 640 * 360 * 3 / 2, nullptr);
  GST_BUFFER_PTS(b) = 0;
  caps = gst_caps_from_string("video/x-raw,format=NV12,width=640,height=360,framerate=30/1");
  gst_app_src_set_caps(GST_APP_SRC(in), caps);
  gst_caps_unref(caps);
  gst_app_src_push_buffer(GST_APP_SRC(in), b);
  GstBus* bus = gst_element_get_bus(pipeline);
  bool told = false;
  while (GstMessage* m = told ? nullptr : gst_bus_timed_pop_filtered(bus, 5 * GST_SECOND, GST_MESSAGE_LATENCY)) {
    told = GST_MESSAGE_SRC(m) == GST_OBJECT(eis);
    gst_message_unref(m);
  }
  CHECK(told && eis->s->latency == int64_t(14 * (GST_SECOND / 30)));
  gst_object_unref(bus);
  gst_element_set_state(pipeline, GST_STATE_NULL);
  gst_object_unref(in);
  gst_object_unref(out);
  gst_object_unref(pipeline);
  remove("cal.tmp");
  remove("tuning.tmp");
  return 0;
}

// A calibration somebody forgot to stop: after its minute no more gyro is kept.
static int forgotten() {
  constexpr int kFrames = 1900;
  constexpr int64_t kFrame = 33333333;
  const int64_t start = ssc::bootNowNs() - 400000000000;
  g_samples.clear();
  for (int64_t t = 0; t < 300000000000; t += 10000000) g_samples.push_back({'g', start + t, 0, 0, 0});
  g_open = false;
  GstElement* pipeline = gst_parse_launch(
      "appsrc name=in format=time caps=video/x-raw,format=NV12,width=64,height=48,framerate=30/1 ! "
      "sunfisheis name=eis mode=calibrate pts-is-boottime=true calibration=cal.tmp ! appsink name=out sync=false", nullptr);
  CHECK(pipeline);
  GstElement* in = gst_bin_get_by_name(GST_BIN(pipeline), "in");
  GstElement* out = gst_bin_get_by_name(GST_BIN(pipeline), "out");
  SunfishEis* eis = element(pipeline);
  gst_element_set_state(pipeline, GST_STATE_PLAYING);
  for (int k = 0; k < kFrames; k++) {
    GstBuffer* b = gst_buffer_new_allocate(nullptr, 64 * 48 * 3 / 2, nullptr);
    gst_buffer_memset(b, 0, 128, 64 * 48 * 3 / 2);
    GST_BUFFER_PTS(b) = start + k * kFrame;
    gst_app_src_push_buffer(GST_APP_SRC(in), b);
    GstSample* sample = gst_app_sink_try_pull_sample(GST_APP_SINK(out), 20 * GST_SECOND);
    CHECK(sample);
    gst_sample_unref(sample);
  }
  g_open = true;
  g_usleep(500000);
  {
    std::lock_guard<std::mutex> lock(eis->s->mutex);
    const double kept = (eis->s->motion.lastTime() - start) * 1e-9;
    printf("calibration of %.0f s: gyro kept to %.1f s\n", kFrames / 30.0, kept);
    CHECK(kept > 60 && kept < 62 && eis->s->motion.firstTime() == start);
  }
  gst_element_set_state(pipeline, GST_STATE_NULL);
  gst_object_unref(in);
  gst_object_unref(out);
  gst_object_unref(pipeline);
  return 0;
}

int main(int argc, char** argv) {
  gst_init(&argc, &argv);
  gst_element_register(nullptr, "sunfisheis", GST_RANK_NONE, sunfish_eis_get_type());
  if (record() || forgotten()) return 1;
  puts("test_live ok");
  return 0;
}
