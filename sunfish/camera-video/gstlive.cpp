// SPDX-License-Identifier: GPL-3.0-or-later
// GStreamer element "sunfishlive": the viewfinder with the brightness and colours of the finished photo.
// GL textures in, NV12 as the camera makes it or RGBA, and RGBA out, of the size the next element asks for: stock limits its viewfinder to 768 lines while
// this is on, and has the zoom in the picture. A small linear picture is made on the GPU, a thread runs the tone path
// of the photo on it (hdrplus/src/live_tone.h), and the GPU applies its lines to every pixel, in the place of the
// stock HDRnet node.
// The lines are those of two frames ago, like the statistics of the image processor: waiting for them would cost more
// than a frame. The brightness of the frame itself is always its own.
// The exposure targets come from a GstCustomMeta "SunfishMetering" of our libcamerasrc. Whatever is missing, the
// picture only gets its size and zoom.
#include <gst/gl/gl.h>
#include <gst/gl/gstglfilter.h>
#include <gst/gl/gstglfuncs.h>
#include <gst/gst.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "cached_image.hpp"
#include "live_tone.h"

GST_DEBUG_CATEGORY_STATIC(live_debug);
#define GST_CAT_DEFAULT live_debug

using namespace hdrplus;

namespace {

constexpr int kSmall = 252, kLinear = 1024, kPoint = 1024, kBlack = 4096;
constexpr int kPatience = 60;    // frames without a measurement before it gives up

// One triangle over everything.
const char *const kVertex = R"(
out vec2 at;
void main() { at = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2)); gl_Position = vec4(at * 2.0 - 1.0, 0.0, 1.0); }
)";

// Brightness and colour differences (full range, BT.601) of the picture at a place of the zoomed one: one look
// between four pixels, or four of them if it shrinks by more.
const char *const kTaken = R"(
in vec2 at;
uniform sampler2D picture, chroma;
uniform bool planes;    // brightness and colour apart, or RGB
uniform float zoom;
uniform vec2 apart;    // of the four, 0: one
vec3 differences(vec3 c) {
  float y = dot(c, vec3(0.299, 0.587, 0.114));
  return vec3(y, (c.b - y) / 1.772, (c.r - y) / 1.402);
}
vec3 centred(float y, vec2 c) { return vec3(y, c - 128.0 / 255.0); }
vec3 taken() {
  vec2 p = 0.5 + (at - 0.5) / zoom, q = vec2(apart.x, -apart.y);
  if (planes) {
    float y = apart.x == 0.0 ? texture(picture, p).r :
        (texture(picture, p + apart).r + texture(picture, p - apart).r + texture(picture, p + q).r + texture(picture, p - q).r) / 4.0;
    return centred(y, texture(chroma, p).rg);
  }
  if (apart.x == 0.0) return differences(texture(picture, p).rgb);
  return differences((texture(picture, p + apart).rgb + texture(picture, p - apart).rgb + texture(picture, p + q).rgb + texture(picture, p - q).rgb) / 4.0);
}
)";
const char *const kPlainShader = R"(
out vec4 colour;
void main() {
  vec3 v = taken();
  colour = vec4(v.x + 1.402 * v.z, v.x - (0.299 * 1.402 * v.z + 0.114 * 1.772 * v.y) / 0.587, v.x + 1.772 * v.y, 1.0);
}
)";

// Undoes the camera's colour conversion and tone curve; LiveLook::decode() and linear().
const char *const kDecode = R"(
uniform sampler2D back;
uniform vec4 luma, blue, red;
vec3 light_of(vec3 c) {
  float y = c.x, u = c.y, w = c.z;
  float cb = u / (u >= 0.0 ? blue.x : blue.y), cr = w / (w >= 0.0 ? red.x : red.y), r = cr, b = cb;
  for (int i = 0; i < 2; ++i) {
    float k = r >= 0.0 ? blue.z : blue.w, l = b >= 0.0 ? red.z : red.w, d = 1.0 - k * l;
    r = (cr - l * cb) / d;
    b = (cb - k * cr) / d;
  }
  float g = (y - luma.w - luma.x * r - luma.z * b) / (luma.x + luma.y + luma.z);
  vec3 v = clamp(vec3(g + r, g, g + b), 0.0, 1.0) * (1023.0 / 1024.0) + 0.5 / 1024.0;
  return vec3(texture(back, vec2(v.r, 0.5)).r, texture(back, vec2(v.g, 0.5)).r, texture(back, vec2(v.b, 0.5)).r);
}
)";

const char *const kSmallShader = R"(
uniform vec2 cell;    // size of one pixel of the small picture
out vec4 colour;
void main() {
  vec3 sum = vec3(0.0);
  vec2 whole = vec2(textureSize(picture, 0));    // single pixels: a mean of their codes would be too dark
  for (int j = 0; j < 4; ++j) for (int i = 0; i < 4; ++i) {
    ivec2 p = ivec2((0.5 + (at - 0.5 + (vec2(i, j) - 1.5) * 0.25 * cell) / zoom) * whole);
    vec4 c = texelFetch(picture, p, 0);
    sum += light_of(planes ? centred(c.r, texelFetch(chroma, p / 2, 0).rg) : differences(c.rgb));
  }
  colour = vec4(sum / 16.0, 1.0);
}
)";

// live_pixel()
const char *const kFullShader = R"(
uniform sampler2D dark, bright, black, point;    // point: night_linear() and night_display()
uniform sampler2D colours;    // night_colour_table(): red by green, one such picture for each blue
uniform vec2 size;    // of the small picture
uniform float then;    // its zoom, over that of this frame
out vec4 colour;
float looked_up(float x, int k) {
  vec2 v = texture(point, vec2(clamp(x, 0.0, 1.0) * (1023.0 / 1024.0) + 0.5 / 1024.0, 0.5)).rg;
  return k == 0 ? v.r : v.g;
}
void main() {
  vec3 c = light_of(taken());
  float light = 0.75 * max(c.r, max(c.g, c.b)) + 0.25 * min(c.r, min(c.g, c.b)), guide = 128.0 * sqrt(light * 16383.0);
  ivec2 last = textureSize(dark, 0) - 1;
  vec2 place = clamp(((0.5 + (at - 0.5) * then) * size + 1.0) / 2.0, vec2(0.0), vec2(last) - 0.001), f = fract(place);
  ivec2 a = ivec2(place), b = min(a + 1, last);
  vec4 d = mix(mix(texelFetch(dark, a, 0), texelFetch(dark, ivec2(b.x, a.y), 0), f.x),
               mix(texelFetch(dark, ivec2(a.x, b.y), 0), texelFetch(dark, b, 0), f.x), f.y);
  vec2 e = mix(mix(texelFetch(bright, a, 0), texelFetch(bright, ivec2(b.x, a.y), 0), f.x),
               mix(texelFetch(bright, ivec2(a.x, b.y), 0), texelFetch(bright, b, 0), f.x), f.y).rg;
  float share = clamp((d.y - guide) / (d.y - d.x), 0.0, 1.0);
  float code = clamp((share * (d.z + d.w * guide) + (1.0 - share) * (e.x + e.y * guide)) / 4095.0, 0.0, 1.0);
  c = min(c * max(looked_up(code, 0) / max(light, 1e-6), 1.0), 1.0);
  c *= texelFetch(black, ivec2(int(clamp((c.r + c.g + c.b) / 3.0 * 4095.0, 0.0, 4095.0)), 0), 0).r;
  c = sqrt(clamp(c, 0.0, 1.0));
  c = vec3(looked_up(c.r, 1), looked_up(c.g, 1), looked_up(c.b, 1));
  vec3 v = clamp(c, 0.0, 1.0) * 24.0;
  float k = min(floor(v.b), 23.0);
  vec2 q = vec2((v.r + 25.0 * k + 0.5) / 625.0, (v.g + 0.5) / 25.0);
  colour = vec4(mix(texture(colours, q).rgb, texture(colours, q + vec2(0.04, 0.0)).rgb, v.b - k), 1.0);
}
)";

// What goes with a small picture on its way to the lines.
struct Shot { NightFinish finish; double zoom = 1; };

// A small picture in memory the CPU reads fast. Without such memory GL copies it to `raw`.
struct Small {
  CachedImage image;
  int fd = -1;
  size_t line = 0;    // bytes
  size_t size = 0;
  void *at = nullptr;
  std::vector<_Float16> raw;
};

struct State {
  std::mutex mutex;    // the properties and what they show
  std::string look, tables = "/usr/share/sunfish-shot", metering;
  bool active = true, front = false, night = false;
  double shadows = 0, zoom = 1;
  float ratio = 0, shown_gain = 0;

  LiveLook seen;
  std::unique_ptr<LiveShot> shot;    // under `mutex`, like `usable`
  bool usable = false;     // the GL side is ready and has not failed
  bool was_active = false;
  int without = 0;         // frames in a row
  Shot now;                // this frame
  GstGLMemory *chroma = nullptr;    // its second plane, while it is transformed
  bool lift = false, fresh = false;    // this frame; the lines are of an older scene

  GstGLShader *plain = nullptr, *small = nullptr, *full = nullptr;
  GLuint points = 0, back = 0, dark = 0, bright = 0, black = 0, point = 0, colours = 0;
  Small pictures[2];    // the thread reads one while the other is drawn
  int drawn = 0, taken = 0;
  int w = 0, h = 0;
  float gain = 0;    // of the table in `back`
  bool reading = false, mapped = false;    // `drawn` waits to be read; the line textures are filled
  Shot read;
  int map_cols = 0, map_rows = 0;    // of the textures
  double map_zoom = 1;
  double apart[2] = {};

  // The thread owns these while `job` is set, the GL side otherwise.
  std::thread worker;
  std::mutex work;
  std::condition_variable turn;
  bool job = false, made = false, quit = false, failed = false;
  Shot making;
  std::vector<float> pixels, a, b;
  LiveMap map;
  std::atomic<uint64_t> frames{0}, passed{0};
  std::atomic<double> spent{0}, waited{0};
};

enum { kPropLook = 1, kPropTables, kPropFront, kPropActive, kPropNight, kPropShadows, kPropZoom, kPropMetering, kPropStats };

}  // namespace

struct GstSunfishLive { GstGLFilter parent; State *s; };
struct GstSunfishLiveClass { GstGLFilterClass parent; };
G_DEFINE_TYPE(GstSunfishLive, gst_sunfish_live, GST_TYPE_GL_FILTER)
#define LIVE(o) reinterpret_cast<GstSunfishLive *>(o)

static void live_set(GObject *object, guint id, const GValue *value, GParamSpec *spec) {
  State &s = *LIVE(object)->s;
  std::lock_guard<std::mutex> lock(s.mutex);
  auto text = [&] { const char *t = g_value_get_string(value); return std::string(t ? t : ""); };
  switch (id) {
    case kPropLook: s.look = text(); break;
    case kPropTables: s.tables = text(); break;
    case kPropMetering: s.metering = text(); break;
    case kPropFront: s.front = g_value_get_boolean(value); break;
    case kPropActive: s.active = g_value_get_boolean(value); break;
    case kPropNight: s.night = g_value_get_boolean(value); break;
    case kPropShadows: s.shadows = g_value_get_double(value); break;
    case kPropZoom: s.zoom = g_value_get_double(value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, spec);
  }
}

static void live_get(GObject *object, guint id, GValue *value, GParamSpec *spec) {
  State &s = *LIVE(object)->s;
  std::lock_guard<std::mutex> lock(s.mutex);
  switch (id) {
    case kPropLook: g_value_set_string(value, s.look.c_str()); break;
    case kPropTables: g_value_set_string(value, s.tables.c_str()); break;
    case kPropMetering: g_value_set_string(value, s.metering.c_str()); break;
    case kPropFront: g_value_set_boolean(value, s.front); break;
    case kPropActive: g_value_set_boolean(value, s.active); break;
    case kPropNight: g_value_set_boolean(value, s.night); break;
    case kPropShadows: g_value_set_double(value, s.shadows); break;
    case kPropZoom: g_value_set_double(value, s.zoom); break;
    case kPropStats: {
      const double n = std::max<double>(double(s.frames), 1);
      g_value_take_string(value, g_strdup_printf("lifted %" G_GUINT64_FORMAT " passed %" G_GUINT64_FORMAT
                                                 " tone path %.2f ms gl thread %.2f ms ratio %.2f gain %.2f",
                                                 uint64_t(s.frames), uint64_t(s.passed), s.spent / n, s.waited / n, s.ratio, s.shown_gain));
      break;
    }
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, spec);
  }
}

static GLuint texture(const GstGLFuncs *gl, GLenum filter) {
  GLuint t;
  gl->GenTextures(1, &t);
  gl->BindTexture(GL_TEXTURE_2D, t);
  gl->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
  gl->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
  gl->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  gl->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  return t;
}

static GstGLShader *shader(GstGLContext *context, const std::string &body) {
  const bool es = gst_gl_context_get_gl_api(context) & GST_GL_API_GLES2;
  const std::string fragment = kTaken + body, head = es ? "#version 300 es\nprecision highp float; precision highp sampler2D; precision highp int;\n" : "#version 330 core\n";
  const GstGLSLVersion version = es ? GST_GLSL_VERSION_300 : GST_GLSL_VERSION_330;
  const GstGLSLProfile profile = es ? GST_GLSL_PROFILE_ES : GST_GLSL_PROFILE_CORE;
  GError *error = nullptr;
  auto stage = [&](GLenum type, const std::string &body) {
    return gst_glsl_stage_new_with_string(context, type, version, profile, (head + body).c_str());
  };
  GstGLShader *made = gst_gl_shader_new_link_with_stages(context, &error, stage(GL_VERTEX_SHADER, kVertex), stage(GL_FRAGMENT_SHADER, fragment), nullptr);
  if (!made) {
    GST_WARNING("shader: %s", error ? error->message : "?");
    g_clear_error(&error);
  }
  return made;
}

// The tone path of the photo on the small picture.
static void make_lines(State &s) {
  const gint64 before = g_get_monotonic_time();
  const Small &from = s.pictures[s.taken];
  if (from.fd >= 0) cached_read(from.fd, true);
  for (int y = 0; y < s.h; ++y) {
    const _Float16 *in = reinterpret_cast<const _Float16 *>(static_cast<const char *>(from.at) + y * from.line);
    float *out = &s.pixels[size_t(y) * s.w * 4];
    for (int x = 0; x < s.w * 4; ++x) out[x] = float(in[x]);
  }
  if (from.fd >= 0) cached_read(from.fd, false);
  live_map(s.w, s.h, s.pixels.data(), 4, s.making.finish, s.map);
  const size_t n = size_t(s.map.cols) * s.map.rows;
  s.a.resize(n * 4);
  s.b.resize(n * 2);
  for (size_t i = 0; i < n; ++i) {
    const float *l = &s.map.lines[i * kLineParts];
    std::copy_n(l, 4, &s.a[i * 4]);
    std::copy_n(l + 4, 2, &s.b[i * 2]);
  }
  s.spent = s.spent + (g_get_monotonic_time() - before) / 1000.;
}

static void work(State &s) {
  std::unique_lock<std::mutex> lock(s.work);
  for (;;) {
    s.turn.wait(lock, [&] { return s.job || s.quit; });
    if (s.quit) return;
    lock.unlock();
    bool good = true;
    try {
      make_lines(s);
    } catch (const std::bad_alloc &) {
      good = false;
    }
    lock.lock();
    s.job = false;
    s.made = good;
    s.failed = !good;
  }
}

// Also from finalize: a lost context never gets its gl_stop.
static void end_worker(State &s) {
  if (!s.worker.joinable()) return;
  { std::lock_guard<std::mutex> lock(s.work); s.quit = true; }
  s.turn.notify_one();
  s.worker.join();
}

static gboolean live_gl_start(GstGLBaseFilter *base) {
  if (!GST_GL_BASE_FILTER_CLASS(gst_sunfish_live_parent_class)->gl_start(base)) return FALSE;
  State &s = *LIVE(base)->s;
  const GstGLFuncs *gl = base->context->gl_vtable;
  end_worker(s);
  if (!s.plain) s.plain = shader(base->context, kPlainShader);
  if (!s.plain) return FALSE;    // the app has a pipeline without OpenGL
  if (gl->GenVertexArrays && !s.points) gl->GenVertexArrays(1, &s.points);
  std::string look, tables, error;
  bool front;
  { std::lock_guard<std::mutex> lock(s.mutex); look = s.look; tables = s.tables; front = s.front; s.usable = false; }
  auto models = std::make_unique<NightModels>();
  LiveLook seen;
  if (seen.load(look, error) && models->load(tables, front, error) && !models->tuning.photo()) error = "no photo tables";
  if (error.empty()) {
    if (!s.small) s.small = shader(base->context, std::string(kDecode) + kSmallShader);
    if (!s.full) s.full = shader(base->context, std::string(kDecode) + kFullShader);
    if (!s.small || !s.full) error = "shader";
  }
  s.job = s.made = s.quit = s.failed = false;
  if (error.empty()) {
    try {
      s.worker = std::thread(work, std::ref(s));
      pthread_setname_np(s.worker.native_handle(), "sunfishlive");
    } catch (const std::system_error &) {
      error = "no thread";
    }
  }
  if (!error.empty()) {
    GST_ELEMENT_WARNING(base, RESOURCE, SETTINGS, ("The viewfinder stays without live HDR+."), ("%s", error.c_str()));
    return TRUE;
  }
  if (!s.back) {
    s.back = texture(gl, GL_LINEAR);
    s.dark = texture(gl, GL_NEAREST);
    s.bright = texture(gl, GL_NEAREST);
    s.black = texture(gl, GL_NEAREST);
    gl->TexImage2D(GL_TEXTURE_2D, 0, GL_R32F, kBlack, 1, 0, GL_RED, GL_FLOAT, nullptr);
    s.point = texture(gl, GL_LINEAR);
    std::vector<float> two(kPoint * 2);
    for (int i = 0; i < kPoint; ++i) {
      const float x = float(i) / (kPoint - 1);
      two[2 * i] = night_linear(x);
      two[2 * i + 1] = night_display(x * x);
    }
    gl->TexImage2D(GL_TEXTURE_2D, 0, GL_RG16F, kPoint, 1, 0, GL_RG, GL_FLOAT, two.data());
    s.colours = texture(gl, GL_LINEAR);
    std::vector<float> all(kColours * kColours * kColours * 4);
    for (int g = 0, i = 0; g < kColours; ++g)
      for (int b = 0; b < kColours; ++b)
        for (int r = 0; r < kColours; ++r, i += 4) {
          float v[3] = {float(r) / (kColours - 1), float(g) / (kColours - 1), float(b) / (kColours - 1)};
          night_colour_table(v, false);
          std::copy_n(v, 3, &all[i]);
        }
    gl->TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, kColours * kColours, kColours, 0, GL_RGBA, GL_FLOAT, all.data());
    gl->BindTexture(GL_TEXTURE_2D, 0);
  }
  s.w = s.h = 0;
  s.gain = 0;
  s.reading = s.mapped = false;
  std::lock_guard<std::mutex> lock(s.mutex);
  s.seen = seen;
  s.shot = std::make_unique<LiveShot>(models->tuning, models->ae.h.sensitivity);
  s.was_active = false;
  s.without = 0;
  return s.usable = true;
}

static void drop_small(Small &p, const GstGLFuncs *gl) {
  p.image.drop(gl);
  if (p.fd >= 0) munmap(p.at, p.size), close(p.fd);
  p = {};
}

static void live_gl_stop(GstGLBaseFilter *base) {
  State &s = *LIVE(base)->s;
  const GstGLFuncs *gl = base->context->gl_vtable;
  end_worker(s);
  { std::lock_guard<std::mutex> lock(s.mutex); s.usable = false; }
  for (Small &p : s.pictures) drop_small(p, gl);
  if (s.back) {
    for (GLuint *t : {&s.back, &s.dark, &s.bright, &s.black, &s.point, &s.colours}) gl->DeleteTextures(1, t), *t = 0;
    s.map_cols = s.map_rows = 0;
  }
  if (s.points) gl->DeleteVertexArrays(1, &s.points), s.points = 0;
  for (GstGLShader **program : {&s.plain, &s.small, &s.full}) g_clear_object(program);
  GST_GL_BASE_FILTER_CLASS(gst_sunfish_live_parent_class)->gl_stop(base);
}

// Reads the measurement of the frame and decides whether it is lifted.
static void live_before(GstBaseTransform *base, GstBuffer *buffer) {
  State &s = *LIVE(base)->s;
  GstMemory *second = gst_buffer_n_memory(buffer) > 1 ? gst_buffer_peek_memory(buffer, 1) : nullptr;
  s.chroma = second && gst_is_gl_memory(second) ? GST_GL_MEMORY_CAST(second) : nullptr;
  LiveMetering now;
  auto from = [&](const GstStructure *m) {
    double share, level;
    if (!m || !gst_structure_get(m, "frame", G_TYPE_DOUBLE, &now.frame, "digital", G_TYPE_DOUBLE, &now.digital, "short", G_TYPE_DOUBLE, &now.short_tet,
                                 "long", G_TYPE_DOUBLE, &now.long_tet, "share", G_TYPE_DOUBLE, &share, "level", G_TYPE_DOUBLE, &level, nullptr)) return false;
    now.share = float(share);
    now.level = float(level);
    return true;
  };
  bool gone = false;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    bool measured;
    if (!s.metering.empty()) {
      GstStructure *m = gst_structure_from_string(s.metering.c_str(), nullptr);
      measured = from(m);
      if (m) gst_structure_free(m);
    } else {
      GstCustomMeta *meta = gst_meta_get_info("SunfishMetering") ? gst_buffer_get_custom_meta(buffer, "SunfishMetering") : nullptr;
      measured = from(meta ? gst_custom_meta_get_structure(meta) : nullptr);
    }
    const bool wanted = s.active && s.usable;
    if (wanted && !s.was_active) s.shot->reset(), s.fresh = true, s.without = 0;    // not the scene of before
    s.was_active = wanted;
    s.lift = wanted && s.shot->next(measured ? &now : nullptr, s.shadows, s.now.finish, s.night ? kNightSlider : kPhotoSlider);
    s.now.zoom = s.zoom;
    s.ratio = float(s.now.finish.ratio);
    s.shown_gain = s.now.finish.gain;
    s.without = measured ? 0 : s.without + 1;
    // The camera leaves the pictures dark for this. If it does not say how dark, better the old look.
    if (wanted && s.without == kPatience) gone = true, s.usable = s.lift = false;
    if (!s.lift) s.passed++;
  }
  if (gone) GST_ELEMENT_WARNING(base, RESOURCE, FAILED, ("The viewfinder goes on without live HDR+."), ("no measurements"));
}

static void bind(const GstGLFuncs *gl, GstGLShader *program, int unit, const char *name, GLuint t) {
  gl->ActiveTexture(GL_TEXTURE0 + unit);
  gl->BindTexture(GL_TEXTURE_2D, t);
  gst_gl_shader_set_uniform_1i(program, name, unit);
}

static void draw(State &s, const GstGLFuncs *gl, GstGLShader *program, GLuint in) {
  bind(gl, program, 0, "picture", in);
  if (s.chroma) bind(gl, program, 6, "chroma", gst_gl_memory_get_texture_id(s.chroma));
  else gst_gl_shader_set_uniform_1i(program, "chroma", 6);
  gst_gl_shader_set_uniform_1i(program, "planes", s.chroma != nullptr);
  gst_gl_shader_set_uniform_1f(program, "zoom", float(s.now.zoom));
  gst_gl_shader_set_uniform_2f(program, "apart", float(s.apart[0]), float(s.apart[1]));
  if (s.points) gl->BindVertexArray(s.points);
  gl->DrawArrays(GL_TRIANGLES, 0, 3);
  if (s.points) gl->BindVertexArray(0);
}

static void draw_light(State &s, const GstGLFuncs *gl, GstGLShader *program, GLuint in) {
  bind(gl, program, 1, "back", s.back);
  const auto &v = s.seen.yuv;
  gst_gl_shader_set_uniform_4f(program, "luma", v[0], v[1], v[2], v[3]);
  gst_gl_shader_set_uniform_4f(program, "blue", v[4], v[5], v[6], v[7]);
  gst_gl_shader_set_uniform_4f(program, "red", v[8], v[9], v[10], v[11]);
  draw(s, gl, program, in);
}

static gboolean draw_full(GstGLFilter *filter, GstGLMemory *in, gpointer) {
  State &s = *LIVE(filter)->s;
  const GstGLFuncs *gl = GST_GL_BASE_FILTER(filter)->context->gl_vtable;
  gst_gl_shader_use(s.full);
  bind(gl, s.full, 2, "dark", s.dark);
  bind(gl, s.full, 3, "bright", s.bright);
  bind(gl, s.full, 4, "black", s.black);
  bind(gl, s.full, 5, "point", s.point);
  bind(gl, s.full, 7, "colours", s.colours);
  gst_gl_shader_set_uniform_2f(s.full, "size", float(s.w), float(s.h));
  gst_gl_shader_set_uniform_1f(s.full, "then", float(s.map_zoom / s.now.zoom));
  draw_light(s, gl, s.full, gst_gl_memory_get_texture_id(in));
  return TRUE;
}

static gboolean draw_plain(GstGLFilter *filter, GstGLMemory *in, gpointer) {
  State &s = *LIVE(filter)->s;
  gst_gl_shader_use(s.plain);
  draw(s, GST_GL_BASE_FILTER(filter)->context->gl_vtable, s.plain, gst_gl_memory_get_texture_id(in));
  return TRUE;
}

static bool make_small(Small &p, const GstGLFuncs *gl, int w, int h) {
  drop_small(p, gl);
  p.line = gpu_line(size_t(w) * 8);
  const size_t size = p.line * gpu_lines(h);
  if ((p.fd = cached_memory(size)) >= 0) {
    p.at = mmap(nullptr, size, PROT_READ, MAP_SHARED, p.fd, 0);
    if (p.at != MAP_FAILED && p.image.make(gl, p.fd, DRM_FORMAT_ABGR16161616F, w, h, p.line, 0)) {
      p.size = size;
      return true;
    }
    GST_WARNING("the GPU does not draw into memory of ours: slower");
    if (p.at != MAP_FAILED) munmap(p.at, size);
    close(p.fd);
    p.fd = -1;
    p.image.drop(gl);
    while (gl->GetError()) {}
  }
  p.line = size_t(w) * 8;
  p.raw.resize(size_t(w) * h * 4);
  p.at = p.raw.data();
  p.image.texture = texture(gl, GL_NEAREST);
  gl->TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_HALF_FLOAT, nullptr);
  return p.image.frame(gl);
}

// The small picture of this frame, on its way to memory.
static bool draw_small(State &s, const GstGLFuncs *gl, GstGLMemory *in) {
  const int w = kSmall, h = std::clamp(int(std::lround(double(kSmall) * gst_gl_memory_get_texture_height(in) / gst_gl_memory_get_texture_width(in))), 8, 1024);
  if (h != s.h) {
    s.job = s.mapped = false;
    for (Small &p : s.pictures) if (!make_small(p, gl, w, h)) return false;
    s.w = w;
    s.h = h;
    s.pixels.resize(size_t(w) * h * 4);
  }
  s.drawn ^= 1;
  Small &to = s.pictures[s.drawn];
  gl->BindFramebuffer(GL_FRAMEBUFFER, to.image.buffer);
  gl->Viewport(0, 0, w, h);
  gst_gl_shader_use(s.small);
  gst_gl_shader_set_uniform_2f(s.small, "cell", 1.f / w, 1.f / h);
  draw_light(s, gl, s.small, gst_gl_memory_get_texture_id(in));
  if (to.fd >= 0) gl->Flush();    // or the thread would not find the GPU at work on it
  else gl->ReadPixels(0, 0, w, h, GL_RGBA, GL_HALF_FLOAT, to.raw.data());
  s.read = s.now;
  return s.reading = true;
}

static void take_small(State &s) {
  s.taken = s.drawn;
  s.making = s.read;
  s.reading = false;
}

static void use_lines(State &s, const GstGLFuncs *gl) {
  int w = 0;
  gl->BindTexture(GL_TEXTURE_2D, s.dark);
  if (s.map_cols != s.map.cols || s.map_rows != s.map.rows) {
    s.map_cols = w = s.map.cols;
    s.map_rows = s.map.rows;
  }
  if (w) gl->TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, s.map.cols, s.map.rows, 0, GL_RGBA, GL_FLOAT, s.a.data());
  else gl->TexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, s.map.cols, s.map.rows, GL_RGBA, GL_FLOAT, s.a.data());
  gl->BindTexture(GL_TEXTURE_2D, s.bright);
  if (w) gl->TexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, s.map.cols, s.map.rows, 0, GL_RG, GL_FLOAT, s.b.data());
  else gl->TexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, s.map.cols, s.map.rows, GL_RG, GL_FLOAT, s.b.data());
  gl->BindTexture(GL_TEXTURE_2D, s.black);
  gl->TexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, kBlack, 1, GL_RED, GL_FLOAT, s.map.black.data());
  s.map_zoom = s.making.zoom;
  s.made = false;
  s.mapped = true;
}

static bool make_map(State &s, const GstGLFuncs *gl, GstGLMemory *in) {
  const gint64 before = g_get_monotonic_time();
  if (s.gain != s.now.finish.gain) {
    s.gain = s.now.finish.gain;
    const std::vector<float> t = s.seen.linear(kLinear, s.gain);
    gl->BindTexture(GL_TEXTURE_2D, s.back);
    gl->TexImage2D(GL_TEXTURE_2D, 0, GL_R16F, kLinear, 1, 0, GL_RED, GL_FLOAT, t.data());
  }
  bool good = true;
  {
    std::lock_guard<std::mutex> lock(s.work);
    if (s.failed) return false;
    if (!s.job) {
      if (s.fresh) s.fresh = s.made = s.reading = s.mapped = false;
      if (s.made) use_lines(s, gl);
      if (s.reading) take_small(s), s.job = true;
      good = draw_small(s, gl, in);
      if (good && !s.mapped && !s.job) {    // the first frame waits for its own
        take_small(s);
        make_lines(s);
        use_lines(s, gl);
      }
    }
  }
  s.turn.notify_one();
  s.waited = s.waited + (g_get_monotonic_time() - before) / 1000.;
  return good && !gl->GetError();
}

static gboolean live_texture(GstGLFilter *filter, GstGLMemory *in, GstGLMemory *out) {
  State &s = *LIVE(filter)->s;
  const GstGLFuncs *gl = GST_GL_BASE_FILTER(filter)->context->gl_vtable;
  while (gl->GetError()) {}
  // Pointers below are memory, whatever the other elements of this context left bound.
  gl->BindBuffer(GL_PIXEL_PACK_BUFFER, 0);
  gl->BindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
  gl->PixelStorei(GL_PACK_ROW_LENGTH, 0);
  gl->PixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  gl->PixelStorei(GL_PACK_ALIGNMENT, 4);
  gl->PixelStorei(GL_UNPACK_ALIGNMENT, 4);
  const double w = gst_gl_memory_get_texture_width(in), h = gst_gl_memory_get_texture_height(in);
  const double shrink = w / gst_gl_memory_get_texture_width(out) / s.now.zoom;
  s.apart[0] = shrink > 2.2 ? shrink / 4 / w : 0;
  s.apart[1] = shrink > 2.2 ? shrink / 4 / h : 0;
  bool made = false;
  if (s.lift) {
    try {
      made = make_map(s, gl, in);
    } catch (const std::bad_alloc &) {}
    gl->BindFramebuffer(GL_FRAMEBUFFER, 0);
    if (made) made = gst_gl_filter_render_to_target(filter, in, out, draw_full, nullptr) && !gl->GetError();
    if (made) s.frames++;
    else {    // this frame and the later ones as they are
      { std::lock_guard<std::mutex> lock(s.mutex); s.usable = false; }
      GST_ELEMENT_WARNING(filter, RESOURCE, FAILED, ("The viewfinder goes on without live HDR+."), ("OpenGL"));
    }
  }
  if (!made) made = gst_gl_filter_render_to_target(filter, in, out, draw_plain, nullptr);
  for (int i = 7; i >= 0; --i) gl->ActiveTexture(GL_TEXTURE0 + i), gl->BindTexture(GL_TEXTURE_2D, 0);
  gst_gl_context_clear_shader(GST_GL_BASE_FILTER(filter)->context);
  return made;
}

// Any size, and RGBA after the camera's planes.
static GstCaps *live_caps(GstGLFilter *, GstPadDirection direction, GstCaps *caps, GstCaps *) {
  GstCaps *other = gst_caps_copy(caps);
  for (guint i = 0; i < gst_caps_get_size(other); ++i) {
    GstStructure *c = gst_caps_get_structure(other, i);
    gst_structure_set(c, "width", GST_TYPE_INT_RANGE, 1, G_MAXINT, "height", GST_TYPE_INT_RANGE, 1, G_MAXINT, nullptr);
    gst_structure_remove_fields(c, "format", "colorimetry", "chroma-site", nullptr);
  }
  GstCaps *formats = gst_caps_from_string(direction == GST_PAD_SINK ? "video/x-raw(ANY),format=RGBA" : "video/x-raw(ANY),format={NV12,RGBA}");
  GstCaps *made = gst_caps_intersect_full(other, formats, GST_CAPS_INTERSECT_FIRST);
  gst_caps_unref(other);
  gst_caps_unref(formats);
  return made;
}

static void gst_sunfish_live_init(GstSunfishLive *self) { self->s = new State; }

static void live_finalize(GObject *object) {
  end_worker(*LIVE(object)->s);
  delete LIVE(object)->s;
  G_OBJECT_CLASS(gst_sunfish_live_parent_class)->finalize(object);
}

static void gst_sunfish_live_class_init(GstSunfishLiveClass *klass) {
  GObjectClass *object = G_OBJECT_CLASS(klass);
  object->set_property = live_set;
  object->get_property = live_get;
  object->finalize = live_finalize;
  const GParamFlags rw = GParamFlags(G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_property(object, kPropLook, g_param_spec_string("look", "Look",
      "Tuning file of the image processor for this picture (JSON): its tone curve and colour conversion are undone first", nullptr, rw));
  g_object_class_install_property(object, kPropTables, g_param_spec_string("tables", "Tables", "Directory of the photo finish tables", "/usr/share/sunfish-shot", rw));
  g_object_class_install_property(object, kPropFront, g_param_spec_boolean("front", "Front", "The front camera", FALSE, rw));
  g_object_class_install_property(object, kPropActive, g_param_spec_boolean("active", "Active", "Off: the picture only gets its size and zoom", TRUE, rw));
  g_object_class_install_property(object, kPropNight, g_param_spec_boolean("night", "Night", "Night Sight: the shadow slider goes further", FALSE, rw));
  g_object_class_install_property(object, kPropShadows, g_param_spec_double("shadows", "Shadows", "Shadow slider, 0 = untouched", -1, 1, 0, rw));
  g_object_class_install_property(object, kPropZoom, g_param_spec_double("zoom", "Zoom", "The middle 1/zoom of the picture is the output", 1, 100, 1, rw));
  g_object_class_install_property(object, kPropMetering, g_param_spec_string("metering", "Metering",
      "For tests, in place of the camera's: m,frame=,digital=,short=,long=,share=,level= (doubles)", nullptr, rw));
  g_object_class_install_property(object, kPropStats, g_param_spec_string("stats", "Statistics", "Frames and mean cost", nullptr,
      GParamFlags(G_PARAM_READABLE | G_PARAM_STATIC_STRINGS)));
  auto pad = [&](const char *name, GstPadDirection direction, const char *format) {
    GstCaps *caps = gst_caps_from_string((std::string("video/x-raw(memory:GLMemory),texture-target=2D,width=[1,2147483647],height=[1,2147483647],"
                                                      "framerate=[0/1,2147483647/1],format=") + format).c_str());
    gst_element_class_add_pad_template(GST_ELEMENT_CLASS(klass), gst_pad_template_new(name, direction, GST_PAD_ALWAYS, caps));
    gst_caps_unref(caps);
  };
  pad("sink", GST_PAD_SINK, "{NV12,RGBA}");
  pad("src", GST_PAD_SRC, "RGBA");
  gst_element_class_set_static_metadata(GST_ELEMENT_CLASS(klass), "Pixel 4a live HDR+", "Filter/Effect/Video", "Viewfinder with the tones of the finished photo", "local");
  GST_GL_BASE_FILTER_CLASS(klass)->supported_gl_api = GstGLAPI(GST_GL_API_GLES2 | GST_GL_API_OPENGL3);
  GST_GL_BASE_FILTER_CLASS(klass)->gl_start = live_gl_start;
  GST_GL_BASE_FILTER_CLASS(klass)->gl_stop = live_gl_stop;
  GST_GL_FILTER_CLASS(klass)->filter_texture = live_texture;
  GST_GL_FILTER_CLASS(klass)->transform_internal_caps = live_caps;
  GST_BASE_TRANSFORM_CLASS(klass)->before_transform = live_before;
}

gboolean register_grab(GstPlugin *plugin);    // gstgrab.cpp

static gboolean plugin_init(GstPlugin *plugin) {
  GST_DEBUG_CATEGORY_INIT(live_debug, "sunfishlive", 0, "live HDR+");
  set_threads(1);    // as fast as two on pictures this small
  return gst_element_register(plugin, "sunfishlive", GST_RANK_NONE, gst_sunfish_live_get_type()) && register_grab(plugin);
}

#define PACKAGE "sunfishlive"
GST_PLUGIN_DEFINE(GST_VERSION_MAJOR, GST_VERSION_MINOR, sunfishlive, "Pixel 4a live HDR+", plugin_init, "1", "GPL", PACKAGE, "local")
