// SPDX-License-Identifier: GPL-3.0-or-later
// Runs the built plugin in real pipelines: appsrc ! sunfisheis ! appsink.
#include <cstring>
#include <gst/app/gstappsink.h>
#include <gst/allocators/gstdmabuf.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/video/video.h>

#include "synth.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

using namespace synth;

struct Result {
  std::vector<std::vector<uint8_t>> frames;
  std::vector<GstClockTime> pts;
  int same_buffer = 0, cached = 0;
  bool eos = false;
};

static Result play(const Clip& c, const std::string& properties, bool meta = false, gint64 rows = 0) {
  Result r;
  GError* error = nullptr;
  const std::string text =
      "appsrc name=in format=time caps=video/x-raw,format=NV12,width=640,height=360,framerate=30/1 ! "
      "sunfisheis name=eis " + properties + " ! appsink name=out sync=false";
  GstElement* pipeline = gst_parse_launch(text.c_str(), &error);
  if (!pipeline || error) {
    printf("parse: %s\n", error ? error->message : "?");
    return r;
  }
  GstElement* in = gst_bin_get_by_name(GST_BIN(pipeline), "in");
  GstElement* out = gst_bin_get_by_name(GST_BIN(pipeline), "out");
  // A pipeline that refuses to start never sends EOS; do not wait for one.
  const bool started = gst_element_set_state(pipeline, GST_STATE_PLAYING) != GST_STATE_CHANGE_FAILURE;
  std::vector<GstBuffer*> sent;
  for (size_t k = 0; started && k < c.frames.size(); k++) {
    GstBuffer* b = gst_buffer_new_allocate(nullptr, c.frames[k].size(), nullptr);
    gst_buffer_fill(b, 0, c.frames[k].data(), c.frames[k].size());
    GST_BUFFER_PTS(b) = c.stamps[k];
    if (meta) {  // as our libcamerasrc does: the PTS is no longer what counts
      GstCaps* caps = gst_caps_new_empty_simple("timestamp/x-camera-readout");
      if (rows) gst_caps_set_simple(caps, "rows", G_TYPE_INT64, rows, nullptr);
      gst_buffer_add_reference_timestamp_meta(b, caps, c.stamps[k], c.exposures[k]);
      gst_caps_unref(caps);
      GST_BUFFER_PTS(b) = k * FRAME;
    }
    sent.push_back(b);
    gst_app_src_push_buffer(GST_APP_SRC(in), b);
  }
  gst_app_src_end_of_stream(GST_APP_SRC(in));
  // Long timeout: calibration takes minutes under qemu.
  while (GstSample* sample = started ? gst_app_sink_try_pull_sample(GST_APP_SINK(out), 900 * GST_SECOND) : nullptr) {
    GstBuffer* b = gst_sample_get_buffer(sample);
    if (r.frames.size() < sent.size() && b == sent[r.frames.size()]) r.same_buffer++;
    r.pts.push_back(GST_BUFFER_PTS(b));
    r.cached += gst_is_dmabuf_memory(gst_buffer_peek_memory(b, 0));
    r.frames.emplace_back(gst_buffer_get_size(b));
    gst_buffer_extract(b, 0, r.frames.back().data(), r.frames.back().size());
    gst_sample_unref(sample);
  }
  r.eos = gst_app_sink_is_eos(GST_APP_SINK(out));
  gst_element_set_state(pipeline, GST_STATE_NULL);
  gst_object_unref(in);
  gst_object_unref(out);
  gst_object_unref(pipeline);
  return r;
}

int main(int argc, char** argv) {
  gst_init(&argc, &argv);
  Clip c = render(Options{});
  const double in_jitter = measure(c.frames).jitter;
  FILE* f = fopen("gyro.tmp", "w");
  fputs(c.gyro_log.c_str(), f);
  fclose(f);
  CHECK(c.cal.save("cal.tmp"));
  f = fopen("tuning.tmp", "w");
  fputs(testTuningText().c_str(), f);
  fclose(f);
  const std::string replay = "gyro=gyro.tmp pts-is-boottime=true tuning=tuning.tmp ";

  Result pass = play(c, "mode=pass gyro=ssc");
  CHECK(pass.eos && pass.frames.size() == N && pass.same_buffer == N);

  for (const char* backend : {"", "cpu=true "}) {
    Result r = play(c, replay + "calibration=cal.tmp " + backend);
    CHECK(r.eos && r.frames.size() == N);
    for (int k = 0; k < N; k++) CHECK(r.pts[k] == GstClockTime(c.stamps[k]) && r.frames[k].size() == W * H * 3 / 2);
    const double out = measure(r.frames).jitter;
    printf("element %s: jitter %.2f -> %.2f px, %d frames in cached memory\n", *backend ? "CPU" : "GLES", in_jitter / 0.8, out, r.cached);
    CHECK(*backend ? !r.cached : r.cached == N || !getenv("REQUIRE_DMABUF"));
    CHECK(out < 0.2 * in_jitter / 0.8);
  }
  // Scaled output, like 2016x1136 to 1920x1080 on the phone.
  Result scaled = play(c, replay + "calibration=cal.tmp output-width=480 output-height=270");
  CHECK(scaled.eos && scaled.frames.size() == N && scaled.frames[0].size() == 480 * 270 * 3 / 2);

  // The calibration of another sensor mode, 7.7 ms from the first to the last row where these
  // frames took 20: told so, as good as with their own.
  {
    eis::Calibration other = c.cal;
    other.readout_ms = 7.7, other.offset_ms = c.cal.offset_ms + (c.cal.readout_ms - 7.7) / 2;
    CHECK(other.save("other.tmp"));
    const auto good = measure(play(c, replay + "calibration=cal.tmp").frames), wrong = measure(play(c, replay + "calibration=other.tmp").frames);
    Result r = play(c, replay + "calibration=other.tmp readout=20");
    CHECK(r.eos && r.frames.size() == N);
    const auto told = measure(r.frames);
    printf("element with the calibration of another mode: %.2f px, wobble %.2f; told the readout %.2f px, wobble %.2f\n", wrong.jitter,
           wrong.wobble, told.jitter, told.wobble);
    CHECK(told.jitter < 1.05 * good.jitter && told.wobble < 1.05 * good.wobble && wrong.wobble > 2 * told.wobble);
    // The frames say it, whatever the property says.
    r = play(c, replay + "calibration=other.tmp readout=12", true, 20000000);
    CHECK(r.eos && r.frames.size() == N);
    const auto said = measure(r.frames);
    printf("element with the readout in the frames: %.2f px, wobble %.2f\n", said.jitter, said.wobble);
    CHECK(said.jitter < 1.05 * good.jitter && said.wobble < 1.05 * good.wobble);
    remove("other.tmp");
  }

  // Time and exposure from the source's metadata.
  {
    Options o;
    o.exposures = true;
    Clip k = render(o);
    Result r = play(k, replay + "calibration=cal.tmp", true);
    CHECK(r.eos && r.frames.size() == N);
    const double out = measure(r.frames).jitter;
    printf("element with readout time and exposure metadata: %.2f px\n", out);
    CHECK(out < 0.2 * in_jitter / 0.8);
  }
  // No tuning file: the clip is kept, cropped and unstabilised.
  Result plain = play(c, "gyro=gyro.tmp pts-is-boottime=true calibration=cal.tmp tuning=/nonexistent");
  CHECK(plain.eos && plain.frames.size() == N && measure(plain.frames).jitter > 0.8 * in_jitter / 0.8);

  // A calibration from before the exposure was known: neither used nor built upon.
  f = fopen("cal.tmp", "w");
  fputs("axes +x,-y,-z\noffset_ms -25\nreadout_ms 20\nfocal_px 600\nfocal_width 640\n", f);
  fclose(f);
  Result old = play(c, replay + "calibration=cal.tmp");
  CHECK(old.eos && old.frames.size() == N && measure(old.frames).jitter > 0.8 * in_jitter / 0.8);
  CHECK(play(c, replay + "mode=calibrate calibration=cal.tmp").eos);
  eis::Calibration got;
  std::string err;
  CHECK(got.load("cal.tmp", &err) && !got.outdated && got.readout_ms == eis::Calibration().readout_ms);
  CHECK(got.focal_px == eis::Calibration().focal_px);

  // The readout and focal length of the mode come from the file and stay.
  CHECK(c.cal.save("cal.tmp"));
  Result learn = play(c, replay + "mode=calibrate calibration=cal.tmp log=clip.tmp");
  CHECK(learn.eos && learn.same_buffer == N && got.load("cal.tmp", &err));
  CHECK(got.axes.str() == c.cal.axes.str() && got.readout_ms == c.cal.readout_ms);
  // The log alone gives the same answer.
  const char* wrapper = getenv("RUN");  // qemu
  CHECK(system((std::string(wrapper ? wrapper : "") + " ./sunfish-eis-fit clip.tmp fit.tmp").c_str()) == 0);
  eis::Calibration again;
  CHECK(again.load("fit.tmp", &err) && again.readout_ms == got.readout_ms && again.focal_px == got.focal_px);
  CHECK(std::fabs(again.offset_ms - got.offset_ms) < 0.3);
  remove("clip.tmp");
  remove("fit.tmp");

  // A missing calibration or gyro file must stop the pipeline, not record junk.
  CHECK(!play(c, replay + "calibration=/nonexistent").eos);
  CHECK(!play(c, "gyro=/nonexistent").eos);
  remove("cal.tmp");
  remove("gyro.tmp");
  remove("tuning.tmp");
  puts("test_gst ok");
  return 0;
}
