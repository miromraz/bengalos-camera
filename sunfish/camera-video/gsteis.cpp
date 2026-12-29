// SPDX-License-Identifier: GPL-3.0-or-later
// GStreamer element "sunfisheis": NV12 in, stabilised NV12 out.
//   mode=pass       buffers forwarded untouched (no added latency)
//   mode=eis        gyro stabilisation, holds back `delay` frames
//   mode=calibrate  forwards untouched and, at EOS, writes `calibration`
// Frame time and exposure come from a GstReferenceTimestampMeta with caps
// timestamp/x-camera-readout (CLOCK_BOOTTIME of the finished readout, duration =
// exposure, field rows = ns from the first to the last row) that our libcamerasrc
// attaches; without it from the PTS.
#include <gst/allocators/gstdmabuf.h>
#include <gst/gst.h>
#include <gst/video/video.h>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>

#include "cached_memory.hpp"
#include "eis.hpp"
#include "gles.hpp"
#include "ssc.hpp"

namespace {

enum Mode { kPass, kEis, kCalibrate };

struct Pending { int slot; GstClockTime pts, dts, duration; };

struct State {
  // properties
  int mode = kEis, delay = 0, out_width = 0, out_height = 0;
  double readout = 0;
  bool pts_is_boottime = false, warp_on_cpu = false;
  std::string gyro = "ssc", calibration, ois, render_node, log, stream = "auto";
  std::string tuning = "/usr/share/sunfish-shot/eis.tuning";

  std::mutex mutex;  // motion
  eis::Motion motion, no_motion;
  eis::Ois ois_track;
  std::atomic<bool> stop{false};
  std::thread gyro_thread;

  GstVideoInfo in;
  bool configured = false;
  eis::Calibration cal;
  eis::Tuning filter{};
  bool tuned = false;
  eis::StreamTurn turn;
  int turned = -1, applied = -1;  // by gravity; -1: undecided
  int held = 0;  // delay in use
  std::atomic<int64_t> latency{0};  // the same in ns, also before the caps are known
  std::atomic<bool> sensor_ended{false};
  GstSegment segment;
  std::unique_ptr<eis::Stabilizer> stabilizer;
  std::unique_ptr<eis::Gles> gles;
  std::vector<std::vector<uint8_t>> cpu_slots;
  std::deque<Pending> pending;
  int next_slot = 0, out_w = 0, out_h = 0;
  bool dmabuf_failed = false;
  // What the GPU draws into: one is free again when nobody downstream holds it.
  GstAllocator* allocator = gst_dmabuf_allocator_new();
  std::vector<GstMemory*> outputs;  // by the number of the target
  bool plain_output = false;
  ~State() { gst_object_unref(allocator); }
  uint64_t frames = 0, exposed = 0, imported = 0, cached = 0;
  double busy_us = 0;

  std::vector<eis::Pair> pairs;
  eis::Gray previous;
  eis::FrameTime previous_t;
};

}  // namespace

typedef struct {
  GstElement element;
  GstPad *sink, *src;
  State* s;
} SunfishEis;
typedef struct { GstElementClass parent; } SunfishEisClass;

static GstStaticPadTemplate sink_template =
    GST_STATIC_PAD_TEMPLATE("sink", GST_PAD_SINK, GST_PAD_ALWAYS, GST_STATIC_CAPS("video/x-raw,format=NV12"));
static GstStaticPadTemplate src_template =
    GST_STATIC_PAD_TEMPLATE("src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS("video/x-raw,format=NV12"));

G_DEFINE_TYPE(SunfishEis, sunfish_eis, GST_TYPE_ELEMENT)

// Frame capture time on CLOCK_BOOTTIME, independent of which clock the pipeline
// uses: the buffer's age in running time, subtracted from now.  Negative if the
// buffer lies outside the segment and is not meant to be shown.
static int64_t pipelineTime(SunfishEis* self, GstClockTime pts) {
  if (self->s->pts_is_boottime) return int64_t(pts);
  pts = gst_segment_to_running_time(&self->s->segment, GST_FORMAT_TIME, pts);
  if (!GST_CLOCK_TIME_IS_VALID(pts)) return -1;
  GstClock* clock = gst_element_get_clock(GST_ELEMENT(self));
  if (!clock) return int64_t(pts);
  const GstClockTime now = gst_clock_get_time(clock);
  const GstClockTime base = gst_element_get_base_time(GST_ELEMENT(self));
  gst_object_unref(clock);
  return ssc::bootNowNs() - (int64_t(now) - int64_t(base) - int64_t(pts));
}

static eis::FrameTime frameTime(SunfishEis* self, GstBuffer* buffer) {
  static GstStaticCaps readout = GST_STATIC_CAPS("timestamp/x-camera-readout");
  GstCaps* caps = gst_static_caps_get(&readout);
  const GstReferenceTimestampMeta* meta = gst_buffer_get_reference_timestamp_meta(buffer, caps);
  gst_caps_unref(caps);
  eis::FrameTime f;
  f.t = meta ? int64_t(meta->timestamp) : pipelineTime(self, GST_BUFFER_PTS(buffer));
  if (meta && meta->duration < GST_SECOND) f.exposure_ns = int64_t(meta->duration), self->s->exposed++;
  gint64 rows;  // ns from the first to the last row
  if (meta && gst_structure_get_int64(gst_caps_get_structure(meta->reference, 0), "rows", &rows)) self->s->cal.setReadout(rows * 1e-6);
  return f;
}

// A free picture of cached memory; its number is the render target.  -1: none.
static int cachedOutput(SunfishEis* self, gsize size) {
  State& s = *self->s;
  if (s.warp_on_cpu || s.plain_output) return -1;
  for (size_t i = 0; i < s.outputs.size(); i++)
    if (GST_MINI_OBJECT_REFCOUNT_VALUE(s.outputs[i]) == 1) return int(i);
  // ponytail: 16 are the app's queue of 8 and an encoder; whoever holds more gets plain memory
  if (s.outputs.size() == 16) return -1;
  std::string err = "no memory from /dev/udmabuf";
  const gsize whole = s.gles->targetSize();
  const int fd = cached_memory(whole), target = fd < 0 ? -1 : s.gles->addTarget(fd, &err);
  if (target < 0) {
    if (fd >= 0) close(fd);
    s.plain_output = true;
    GST_WARNING_OBJECT(self, "%s; reading back through GL instead", err.c_str());
    return -1;
  }
  GstMemory* memory = gst_dmabuf_allocator_alloc_with_flags(s.allocator, fd, whole, GST_FD_MEMORY_FLAG_KEEP_MAPPED);
  gst_memory_resize(memory, 0, size);
  s.outputs.push_back(memory);
  return target;
}

// Warps the oldest held frame into *result; the push is left to the caller, who
// may first have a camera buffer to give back.
static GstFlowReturn renderFrame(SunfishEis* self, const eis::Mesh& mesh, GstBuffer** result) {
  State& s = *self->s;
  const Pending p = s.pending.front();
  s.pending.pop_front();
  const gsize size = gsize(s.out_w) * s.out_h * 3 / 2;
  const int target = cachedOutput(self, size);
  GstBuffer* out = target < 0 ? gst_buffer_new_allocate(nullptr, size, nullptr) : gst_buffer_new();
  GstMapInfo map{};
  if (target >= 0) {
    gst_buffer_append_memory(out, gst_memory_ref(s.outputs[target]));
  } else if (!out || !gst_buffer_map(out, &map, GST_MAP_WRITE)) {
    gst_clear_buffer(&out);
    return GST_FLOW_ERROR;
  }
  std::string err;
  bool ok = true;
  if (s.warp_on_cpu) {
    uint8_t* src = s.cpu_slots[p.slot].data();
    const int w = GST_VIDEO_INFO_WIDTH(&s.in), h = GST_VIDEO_INFO_HEIGHT(&s.in);
    eis::warpNv12({src, src + size_t(w) * h, w, h, w, w},
                  {map.data, map.data + size_t(s.out_w) * s.out_h, s.out_w, s.out_h, s.out_w, s.out_w}, mesh);
  } else {
    ok = s.gles->warp(p.slot, mesh, target, map.data, &err);
  }
  if (target < 0) gst_buffer_unmap(out, &map);
  else s.cached++;
  if (!ok) {
    GST_ELEMENT_ERROR(self, STREAM, FAILED, ("%s", err.c_str()), (nullptr));
    gst_buffer_unref(out);
    return GST_FLOW_ERROR;
  }
  GST_BUFFER_PTS(out) = p.pts;
  GST_BUFFER_DTS(out) = p.dts;
  GST_BUFFER_DURATION(out) = p.duration;
  *result = out;
  return GST_FLOW_OK;
}

static GstFlowReturn drain(SunfishEis* self) {
  State& s = *self->s;
  eis::Mesh mesh;
  GstFlowReturn flow = GST_FLOW_OK;
  // The gyro of the last frames is still on its way: give it a moment.
  const gint64 patience = g_get_monotonic_time() + 600000;
  while (flow == GST_FLOW_OK && s.stabilizer && !s.pending.empty()) {
    bool have;
    while (s.gyro == "ssc" && s.tuned && !s.sensor_ended && g_get_monotonic_time() < patience) {
      {
        std::lock_guard<std::mutex> lock(s.mutex);
        if (s.motion.lastTime() >= s.stabilizer->wants()) break;
      }
      g_usleep(5000);
    }
    {
      std::lock_guard<std::mutex> lock(s.mutex);
      have = s.stabilizer->pop(&mesh, true);
    }
    if (!have) break;
    GstBuffer* out;
    flow = renderFrame(self, mesh, &out);
    if (flow == GST_FLOW_OK) flow = gst_pad_push(self->src, out);
  }
  return flow;
}

static void resetStream(State& s) {
  s.pending.clear();
  for (GstMemory* memory : s.outputs) gst_memory_unref(memory);  // whoever still reads one keeps it
  s.outputs.clear();
  s.next_slot = 0;
  s.stabilizer.reset();
  s.configured = false;
}

// Dmabuf planes of an NV12 buffer in one fd, or false.
static bool dmabufPlanes(GstBuffer* buffer, const GstVideoInfo& info, int* fd, int offset[2], int stride[2]) {
  const GstVideoMeta* meta = gst_buffer_get_video_meta(buffer);
  for (int i = 0; i < 2; i++) {
    const gsize at = meta ? meta->offset[i] : GST_VIDEO_INFO_PLANE_OFFSET(&info, i);
    stride[i] = meta ? meta->stride[i] : GST_VIDEO_INFO_PLANE_STRIDE(&info, i);
    guint index, length;
    gsize skip;
    if (!gst_buffer_find_memory(buffer, at, 1, &index, &length, &skip)) return false;
    GstMemory* memory = gst_buffer_peek_memory(buffer, index);
    if (!gst_is_dmabuf_memory(memory)) return false;
    const int this_fd = gst_dmabuf_memory_get_fd(memory);
    if (i && this_fd != *fd) return false;
    *fd = this_fd;
    offset[i] = int(memory->offset + skip);
  }
  return true;
}

static bool store(SunfishEis* self, GstBuffer* buffer, int slot) {
  State& s = *self->s;
  const int w = GST_VIDEO_INFO_WIDTH(&s.in), h = GST_VIDEO_INFO_HEIGHT(&s.in);
  std::string err;
  int fd = -1, offset[2], stride[2];
  if (!s.warp_on_cpu && !s.dmabuf_failed && dmabufPlanes(buffer, s.in, &fd, offset, stride)) {
    if (s.gles->uploadDmabuf(slot, fd, offset[0], stride[0], offset[1], stride[1], &err)) return ++s.imported;
    GST_WARNING_OBJECT(self, "%s; copying through the CPU instead", err.c_str());
    s.dmabuf_failed = true;
  }
  GstVideoFrame frame;
  if (!gst_video_frame_map(&frame, &s.in, buffer, GST_MAP_READ)) return false;
  uint8_t* y = static_cast<uint8_t*>(GST_VIDEO_FRAME_PLANE_DATA(&frame, 0));
  uint8_t* uv = static_cast<uint8_t*>(GST_VIDEO_FRAME_PLANE_DATA(&frame, 1));
  const int ys = GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 0), uvs = GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 1);
  bool ok = true;
  if (s.warp_on_cpu) {
    uint8_t* to = s.cpu_slots[slot].data();
    for (int r = 0; r < h; r++) memcpy(to + size_t(r) * w, y + size_t(r) * ys, w);
    for (int r = 0; r < h / 2; r++) memcpy(to + size_t(h + r) * w, uv + size_t(r) * uvs, w);
  } else {
    ok = s.gles->upload(slot, {y, uv, w, h, ys, uvs}, &err);
  }
  gst_video_frame_unmap(&frame);
  if (!ok) GST_ERROR_OBJECT(self, "%s", err.c_str());
  return ok;
}

static GstFlowReturn collect(SunfishEis* self, GstBuffer* buffer) {
  State& s = *self->s;
  // ponytail: one minute at 30 fps is plenty for a calibration clip
  if (s.pairs.size() >= 1800) return GST_FLOW_OK;
  const eis::FrameTime t = frameTime(self, buffer);
  if (t.t < 0) return GST_FLOW_OK;
  GstVideoFrame frame;
  if (!gst_video_frame_map(&frame, &s.in, buffer, GST_MAP_READ)) return GST_FLOW_ERROR;
  const int factor = std::max(1, GST_VIDEO_INFO_WIDTH(&s.in) / 480);
  eis::Gray gray = eis::downscale(static_cast<uint8_t*>(GST_VIDEO_FRAME_PLANE_DATA(&frame, 0)),
                                  GST_VIDEO_FRAME_WIDTH(&frame), GST_VIDEO_FRAME_HEIGHT(&frame),
                                  GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 0), factor);
  gst_video_frame_unmap(&frame);
  if (!s.previous.p.empty() && t.t > s.previous_t.t && t.t - s.previous_t.t < 100000000)
    s.pairs.push_back({s.previous_t.t, t.t, eis::matchBlocks(s.previous, gray, factor), s.previous_t.exposure_ns,
                       t.exposure_ns});
  s.previous = std::move(gray);
  s.previous_t = t;
  if (s.pairs.size() == 1800) {
    std::lock_guard<std::mutex> lock(s.mutex);
    s.motion.stopAt(t.t + GST_SECOND);
  }
  return GST_FLOW_OK;
}

static void finishCalibration(SunfishEis* self) {
  State& s = *self->s;
  eis::CalibrationReport r;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    const int w = GST_VIDEO_INFO_WIDTH(&s.in), h = GST_VIDEO_INFO_HEIGHT(&s.in);
    if (!s.log.empty() && !eis::saveClip(s.log, s.pairs, s.motion, s.cal, w, h))
      GST_WARNING_OBJECT(self, "cannot write %s", s.log.c_str());
    r = eis::calibrate(s.pairs, s.motion, s.cal, w, h);
  }
  g_printerr("sunfisheis calibration: %s; axes %s offset %.2f +- %.2f ms focal %.1f px; residual %.2f px, "
             "no-gyro %.2f px, next axes %.2f px, %zu vectors\n",
             r.ok ? "OK" : r.why.c_str(), r.cal.axes.str().c_str(), r.cal.offset_ms,
             r.offset_error_ms, r.cal.focal_px, r.residual_px, r.static_px, r.second_axes_px, r.vectors);
  if (!s.exposed) g_printerr("sunfisheis: the exposure of the frames is unknown, the offset includes half of it\n");
  if (!r.ok || !r.cal.save(s.calibration))
    GST_ELEMENT_ERROR(self, STREAM, FAILED, ("calibration failed: %s", r.ok ? "cannot write" : r.why.c_str()),
                      (nullptr));
}

static GstFlowReturn chain(GstPad*, GstObject* parent, GstBuffer* buffer) {
  SunfishEis* self = reinterpret_cast<SunfishEis*>(parent);
  State& s = *self->s;
  if (s.mode == kPass) return gst_pad_push(self->src, buffer);
  if (!s.configured || !GST_BUFFER_PTS_IS_VALID(buffer)) {
    gst_buffer_unref(buffer);
    return GST_FLOW_NOT_NEGOTIATED;
  }
  if (s.mode == kCalibrate) {
    GstFlowReturn flow = collect(self, buffer);
    if (flow != GST_FLOW_OK) {
      gst_buffer_unref(buffer);
      return flow;
    }
    return gst_pad_push(self->src, buffer);
  }
  const gint64 begin = g_get_monotonic_time();
  const eis::FrameTime t = frameTime(self, buffer);
  if (t.t < 0) {
    gst_buffer_unref(buffer);
    return GST_FLOW_OK;
  }
  const int slot = s.next_slot;
  s.next_slot = (s.next_slot + 1) % (s.held + 1);
  const bool stored = store(self, buffer, slot);
  const Pending p{slot, GST_BUFFER_PTS(buffer), GST_BUFFER_DTS(buffer), GST_BUFFER_DURATION(buffer)};
  if (!stored) {
    gst_buffer_unref(buffer);
    return GST_FLOW_ERROR;
  }
  s.pending.push_back(p);
  s.frames++;
  eis::Mesh mesh;
  bool have;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (!s.stabilizer->started()) s.stabilizer->setReadout(s.cal.readout_ms);  // the frames may say it
    // The map is settled before the first frame leaves and never changes in a clip.
    if (!s.stabilizer->started() && s.turned >= 0)
      s.stabilizer->setAxes(eis::AxisMap::rear(s.applied = s.turned));
    s.stabilizer->push(t);
    have = s.stabilizer->pop(&mesh);
  }
  GstBuffer* out = nullptr;
  const GstFlowReturn flow = have ? renderFrame(self, mesh, &out) : GST_FLOW_OK;
  if (!have && s.gles) s.gles->finish();
  gst_buffer_unref(buffer);  // the GPU has read it by now
  s.busy_us += g_get_monotonic_time() - begin;
  return out ? gst_pad_push(self->src, out) : flow;
}

static bool configure(SunfishEis* self, GstCaps* caps) {
  State& s = *self->s;
  drain(self);
  resetStream(s);
  if (!gst_video_info_from_caps(&s.in, caps)) return false;
  s.configured = true;
  if (s.mode != kEis) return gst_pad_push_event(self->src, gst_event_new_caps(caps));
  const int w = GST_VIDEO_INFO_WIDTH(&s.in), h = GST_VIDEO_INFO_HEIGHT(&s.in);
  s.out_w = s.out_width ? s.out_width : w;
  s.out_h = s.out_height ? s.out_height : h;
  std::string err;
  if (s.out_w % 4 || s.out_h % 2 || w % 2 || h % 2) {
    GST_ELEMENT_ERROR(self, STREAM, FORMAT, ("width must divide by 4 and height by 2"), (nullptr));
    return false;
  }
  // Stock: 26 frames, 13 for 4K.  The filter needs 0.35 s, less would starve it.
  s.held = s.delay ? s.delay : s.out_w >= 3840 ? 13 : 26;
  if (s.warp_on_cpu) {
    s.cpu_slots.assign(s.held + 1, std::vector<uint8_t>(size_t(w) * h * 3 / 2));
  } else {
    s.gles.reset(new eis::Gles);
    if (!s.gles->init(w, h, s.out_w, s.out_h, s.held + 1,
                      s.render_node.empty() ? nullptr : s.render_node.c_str(), &err)) {
      GST_ELEMENT_ERROR(self, LIBRARY, INIT, ("%s", err.c_str()), (nullptr));
      return false;
    }
  }
  const int fps = GST_VIDEO_INFO_FPS_N(&s.in);
  const int64_t latency = s.held * (fps ? gst_util_uint64_scale(GST_SECOND, GST_VIDEO_INFO_FPS_D(&s.in), fps) : GST_SECOND / 30);
  if (s.latency.exchange(latency) != latency)
    gst_element_post_message(GST_ELEMENT(self), gst_message_new_latency(GST_OBJECT(self)));
  eis::Config c;
  c.in_w = w, c.in_h = h, c.out_w = s.out_w, c.out_h = s.out_h;
  c.delay = s.held, c.cal = s.cal, c.tuning = s.filter;
  if (!s.tuned) c.tuning = eis::Tuning{}, c.tuning.crop_margin = 0.1;
  s.stabilizer.reset(new eis::Stabilizer(c, s.tuned ? &s.motion : &s.no_motion, s.ois.empty() ? nullptr : &s.ois_track));
  GstCaps* out = gst_caps_copy(caps);
  gst_caps_set_simple(out, "width", G_TYPE_INT, s.out_w, "height", G_TYPE_INT, s.out_h, nullptr);
  const bool ok = gst_pad_push_event(self->src, gst_event_new_caps(out));
  gst_caps_unref(out);
  return ok;
}

static gboolean sinkEvent(GstPad* pad, GstObject* parent, GstEvent* event) {
  SunfishEis* self = reinterpret_cast<SunfishEis*>(parent);
  State& s = *self->s;
  switch (GST_EVENT_TYPE(event)) {
    case GST_EVENT_CAPS: {
      GstCaps* caps;
      gst_event_parse_caps(event, &caps);
      const bool ok = configure(self, caps);
      gst_event_unref(event);
      return ok;
    }
    case GST_EVENT_SEGMENT:
      drain(self);  // held frames belong to the old one
      gst_event_copy_segment(event, &s.segment);
      break;
    case GST_EVENT_EOS:
      drain(self);
      if (s.mode == kCalibrate && s.configured) finishCalibration(self);
      break;
    case GST_EVENT_FLUSH_STOP:
      gst_segment_init(&s.segment, GST_FORMAT_TIME);
      s.pending.clear();
      if (s.stabilizer) {
        eis::Mesh mesh;
        std::lock_guard<std::mutex> lock(s.mutex);  // the gyro thread goes on
        while (s.stabilizer->pop(&mesh, true)) {}
      }
      break;
    default:
      break;
  }
  return gst_pad_event_default(pad, parent, event);
}

static gboolean srcQuery(GstPad* pad, GstObject* parent, GstQuery* query) {
  SunfishEis* self = reinterpret_cast<SunfishEis*>(parent);
  State& s = *self->s;
  if (GST_QUERY_TYPE(query) != GST_QUERY_LATENCY || s.mode != kEis)
    return gst_pad_query_default(pad, parent, query);
  if (!gst_pad_peer_query(self->sink, query)) return FALSE;
  gboolean live;
  GstClockTime min, max;
  gst_query_parse_latency(query, &live, &min, &max);
  min += s.latency;
  if (GST_CLOCK_TIME_IS_VALID(max)) max += s.latency;
  gst_query_set_latency(query, live, min, max);
  return TRUE;
}

static void gyroThread(SunfishEis* self) {
  State& s = *self->s;
  std::string err;
  int fd = ssc::connectQrtr(&err);
  if (fd >= 0) {
    ssc::Options options;
    options.accel = s.mode == kEis && s.stream == "auto" && !s.cal.axes_known;
    ssc::stream(fd, options, &s.stop, [&](const ssc::Sample& v, const ssc::Info&) {
      std::lock_guard<std::mutex> lock(s.mutex);
      if (v.kind == 'g') s.motion.add(v.t_ns, v.x, v.y, v.z);
      else s.turned = s.turn.accel(v.t_ns, {v.x, v.y, v.z});
    }, &err);
    close(fd);
  }
  s.sensor_ended = true;
  // Recording must survive a sensor failure: frames are then only cropped.
  if (!s.stop) GST_ELEMENT_WARNING(self, RESOURCE, READ, ("gyro unavailable: %s", err.c_str()), (nullptr));
}

static bool startStream(SunfishEis* self) {
  State& s = *self->s;
  std::string err;
  s.motion = eis::Motion();
  // Longer than any clip part still in use; the calibration keeps its whole minute.
  if (s.gyro == "ssc") s.motion.limit((s.mode == kCalibrate ? 90 : 30) * int64_t(GST_SECOND));
  s.sensor_ended = false;
  gst_segment_init(&s.segment, GST_FORMAT_TIME);
  // Until the caps are known, assume the longest: stock's 26 frames at 30 fps.
  s.latency = (s.delay ? s.delay : 26) * int64_t(GST_SECOND / 30);
  s.ois_track = eis::Ois();
  s.cal = eis::Calibration();
  s.pairs.clear();
  s.previous = eis::Gray();
  s.frames = s.exposed = s.imported = s.cached = 0;
  s.turn = eis::StreamTurn();
  s.turned = s.applied = -1;
  s.tuned = false;
  s.busy_us = 0;
  s.dmabuf_failed = s.plain_output = false;
  if (s.mode == kPass) return true;
  if (s.mode == kCalibrate && s.calibration.empty()) err = "mode=calibrate needs calibration=FILE";
  // In eis mode the file must load.  In calibrate mode it is the output, and an
  // existing one gives the starting values (readout and focal of this camera).
  if (err.empty() && s.mode == kEis && !s.calibration.empty()) s.cal.load(s.calibration, &err);
  if (err.empty() && s.mode == kCalibrate) {
    eis::Calibration start;
    std::string absent;
    if (start.load(s.calibration, &absent) && !start.outdated) s.cal = start;
  }
  if (err.empty() && s.mode == kEis) {
    std::string why;
    s.tuned = s.filter.load(s.tuning, &why);
    // Recording goes on, cropped: the app keeps the clip and says so.
    if (!s.tuned) GST_ELEMENT_WARNING(self, RESOURCE, NOT_FOUND, ("not stabilised, no tuning: %s", why.c_str()), (nullptr));
    if (s.tuned && s.cal.outdated) {
      s.tuned = false;
      GST_ELEMENT_WARNING(self, RESOURCE, SETTINGS, ("not stabilised, %s is from an older version: calibrate again",
                          s.calibration.c_str()), (nullptr));
    }
    if (s.stream != "auto") s.cal.axes = eis::AxisMap::rear(atoi(s.stream.c_str()));
  }
  if (s.readout > 0) s.cal.setReadout(s.readout);
  if (err.empty() && !s.ois.empty()) s.ois_track.load(s.ois, &err);
  if (err.empty() && s.gyro != "ssc") s.motion.load(s.gyro, &err);
  if (!err.empty()) {
    GST_ELEMENT_ERROR(self, RESOURCE, SETTINGS, ("%s", err.c_str()), (nullptr));
    return false;
  }
  if (s.gyro == "ssc") {
    s.stop = false;
    s.gyro_thread = std::thread(gyroThread, self);
  }
  return true;
}

static void stopStream(SunfishEis* self) {
  State& s = *self->s;
  s.stop = true;
  if (s.gyro_thread.joinable()) s.gyro_thread.join();
  if (s.stabilizer && s.frames)
    g_message("sunfisheis: %" G_GUINT64_FORMAT " frames, %.1f ms each, %" G_GUINT64_FORMAT " imported, %" G_GUINT64_FORMAT " into cached memory, %" G_GUINT64_FORMAT
              " without gyro, %" G_GUINT64_FORMAT " with known exposure, stream turned %s",
              s.frames, s.busy_us / 1000.0 / s.frames, s.imported, s.cached,
              s.stabilizer->framesWithoutGyro(), s.exposed,
              s.stream != "auto" ? s.stream.c_str() : s.cal.axes_known ? "as measured (file)" : s.applied == 0 ? "0 (gravity)"
              : s.applied > 0 ? "180 (gravity)" : "180 (default, gravity undecided)");
  resetStream(s);
  s.gles.reset();
  s.cpu_slots.clear();
}

static GstStateChangeReturn changeState(GstElement* element, GstStateChange change) {
  SunfishEis* self = reinterpret_cast<SunfishEis*>(element);
  if (change == GST_STATE_CHANGE_READY_TO_PAUSED && !startStream(self)) return GST_STATE_CHANGE_FAILURE;
  GstStateChangeReturn result =
      GST_ELEMENT_CLASS(sunfish_eis_parent_class)->change_state(element, change);
  if (change == GST_STATE_CHANGE_PAUSED_TO_READY) stopStream(self);
  return result;
}

enum { P_MODE = 1, P_GYRO, P_CALIBRATION, P_TUNING, P_STREAM, P_LOG, P_OIS, P_DELAY, P_WIDTH, P_HEIGHT,
       P_PTS_BOOT, P_CPU, P_NODE, P_READOUT };

static void setProperty(GObject* object, guint id, const GValue* v, GParamSpec* spec) {
  State& s = *reinterpret_cast<SunfishEis*>(object)->s;
  auto text = [v] { const char* t = g_value_get_string(v); return std::string(t ? t : ""); };
  switch (id) {
    case P_MODE: {
      const std::string m = text();
      if (m == "pass") s.mode = kPass;
      else if (m == "eis") s.mode = kEis;
      else if (m == "calibrate") s.mode = kCalibrate;
      else g_warning("sunfisheis: unknown mode '%s'", m.c_str());
      break;
    }
    case P_GYRO: s.gyro = text(); break;
    case P_CALIBRATION: s.calibration = text(); break;
    case P_OIS: s.ois = text(); break;
    case P_TUNING: s.tuning = text(); break;
    case P_LOG: s.log = text(); break;
    case P_STREAM: {
      const std::string t = text();
      if (t == "auto" || t == "0" || t == "90" || t == "180" || t == "270") s.stream = t;
      else g_warning("sunfisheis: stream is auto, 0, 90, 180 or 270, not '%s'", t.c_str());
      break;
    }
    case P_DELAY: s.delay = g_value_get_int(v); break;
    case P_WIDTH: s.out_width = g_value_get_int(v); break;
    case P_HEIGHT: s.out_height = g_value_get_int(v); break;
    case P_PTS_BOOT: s.pts_is_boottime = g_value_get_boolean(v); break;
    case P_CPU: s.warp_on_cpu = g_value_get_boolean(v); break;
    case P_NODE: s.render_node = text(); break;
    case P_READOUT: s.readout = g_value_get_double(v); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, spec);
  }
}

static void getProperty(GObject* object, guint id, GValue* v, GParamSpec* spec) {
  State& s = *reinterpret_cast<SunfishEis*>(object)->s;
  static const char* modes[] = {"pass", "eis", "calibrate"};
  switch (id) {
    case P_MODE: g_value_set_string(v, modes[s.mode]); break;
    case P_GYRO: g_value_set_string(v, s.gyro.c_str()); break;
    case P_CALIBRATION: g_value_set_string(v, s.calibration.c_str()); break;
    case P_OIS: g_value_set_string(v, s.ois.c_str()); break;
    case P_TUNING: g_value_set_string(v, s.tuning.c_str()); break;
    case P_LOG: g_value_set_string(v, s.log.c_str()); break;
    case P_STREAM: g_value_set_string(v, s.stream.c_str()); break;
    case P_DELAY: g_value_set_int(v, s.delay); break;
    case P_WIDTH: g_value_set_int(v, s.out_width); break;
    case P_HEIGHT: g_value_set_int(v, s.out_height); break;
    case P_PTS_BOOT: g_value_set_boolean(v, s.pts_is_boottime); break;
    case P_CPU: g_value_set_boolean(v, s.warp_on_cpu); break;
    case P_NODE: g_value_set_string(v, s.render_node.c_str()); break;
    case P_READOUT: g_value_set_double(v, s.readout); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, spec);
  }
}

static void finalize(GObject* object) {
  delete reinterpret_cast<SunfishEis*>(object)->s;
  G_OBJECT_CLASS(sunfish_eis_parent_class)->finalize(object);
}

static void sunfish_eis_class_init(SunfishEisClass* klass) {
  GObjectClass* object = G_OBJECT_CLASS(klass);
  GstElementClass* element = GST_ELEMENT_CLASS(klass);
  object->set_property = setProperty;
  object->get_property = getProperty;
  object->finalize = finalize;
  element->change_state = changeState;
  const GParamFlags rw = GParamFlags(G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  auto str = [&](guint id, const char* name, const char* help, const char* value) {
    g_object_class_install_property(object, id, g_param_spec_string(name, name, help, value, rw));
  };
  auto num = [&](guint id, const char* name, const char* help, int min, int max, int value) {
    g_object_class_install_property(object, id, g_param_spec_int(name, name, help, min, max, value, rw));
  };
  auto flag = [&](guint id, const char* name, const char* help) {
    g_object_class_install_property(object, id, g_param_spec_boolean(name, name, help, FALSE, rw));
  };
  str(P_MODE, "mode", "pass, eis or calibrate", "eis");
  str(P_GYRO, "gyro", "'ssc' for the sensor core or a sunfish-imu log", "ssc");
  str(P_CALIBRATION, "calibration", "calibration file", "");
  str(P_OIS, "ois", "OIS shift log, optional", "");
  str(P_NODE, "render-node", "DRM render node; empty = surfaceless EGL", "");
  str(P_TUNING, "tuning", "filter tuning (private, from eis-tuning.py)", "/usr/share/sunfish-shot/eis.tuning");
  str(P_STREAM, "stream", "how the IMU stream lies in the phone: 0 (Android device frame), 90, 180, 270 or auto "
      "(as measured in the calibration, else from gravity)", "auto");
  str(P_LOG, "log", "mode=calibrate: also save gyro and motion vectors here", "");
  num(P_DELAY, "delay", "frames held back; 0 = as stock, 26, or 13 for 4K", 0, 60, 0);
  num(P_WIDTH, "output-width", "0 = input width", 0, 8192, 0);
  num(P_HEIGHT, "output-height", "0 = input height", 0, 8192, 0);
  g_object_class_install_property(object, P_READOUT, g_param_spec_double("readout", "readout",
      "ms from the first to the last row in this sensor mode, unless the frames say it; 0 = as in the calibration", 0, 1000, 0, rw));
  flag(P_PTS_BOOT, "pts-is-boottime", "buffer PTS already is CLOCK_BOOTTIME (offline replay)");
  flag(P_CPU, "cpu", "warp on the CPU (slow, for tests)");
  gst_element_class_add_static_pad_template(element, &sink_template);
  gst_element_class_add_static_pad_template(element, &src_template);
  gst_element_class_set_static_metadata(element, "sunfish video stabiliser", "Filter/Effect/Video",
                                        "Gyro stabilisation and rolling-shutter correction", "sunfish");
}

static void sunfish_eis_init(SunfishEis* self) {
  self->s = new State;
  self->sink = gst_pad_new_from_static_template(&sink_template, "sink");
  gst_pad_set_chain_function(self->sink, chain);
  gst_pad_set_event_function(self->sink, sinkEvent);
  GST_PAD_SET_PROXY_ALLOCATION(self->sink);
  self->src = gst_pad_new_from_static_template(&src_template, "src");
  gst_pad_set_query_function(self->src, srcQuery);
  gst_element_add_pad(GST_ELEMENT(self), self->sink);
  gst_element_add_pad(GST_ELEMENT(self), self->src);
}

static gboolean plugin_init(GstPlugin* plugin) {
  return gst_element_register(plugin, "sunfisheis", GST_RANK_NONE, sunfish_eis_get_type());
}

#define PACKAGE "sunfish-camera-video"
GST_PLUGIN_DEFINE(GST_VERSION_MAJOR, GST_VERSION_MINOR, sunfisheis, "Pixel 4a video stabiliser", plugin_init,
                  "1", "GPL", PACKAGE, "local")
