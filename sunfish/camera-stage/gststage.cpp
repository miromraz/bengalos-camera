// SPDX-License-Identifier: GPL-3.0-or-later
// GStreamer element "stagecam", for tests: right behind the camera source it puts another picture into every frame, what
// this camera would see in a given scene from where the simulated person (stage-person) points it. The real camera runs on;
// time, exposure time and metadata of the frame are its own. Rolling shutter, motion blur, noise and lens distortion are drawn.
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <gst/allocators/gstdmabuf.h>
#include <gst/video/video.h>

#include <cstring>
#include <mutex>
#include <vector>

#include "../camera-video/cached_image.hpp"
#include "live_tone.h"
#include "scene.hpp"
#include "stage.hpp"

using eis::Quat;
using eis::Vec3;

namespace {
constexpr int kTimes = 33, kRows = 64, kColumns = 32;

const char* kVertex = R"(#version 300 es
precision highp float;
uniform vec4 u_q[33];      // upright camera to world, from the first exposed moment of the frame to the last
uniform vec3 u_p[33];
uniform vec4 u_time;       // first row's start, last row's start, exposure: in steps of u_q; radius of the world
uniform vec4 u_lens;       // width/2/f, height/2/f, k1, k2
uniform float u_half;      // 0 luma, 1 chroma
uniform vec2 u_line;       // used and whole width of the target
out highp vec3 v_from, v_to;
vec3 turn(vec4 q, vec3 v) { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }
vec3 look(float t, vec3 d) {
  t = clamp(t, 0.0, 32.0);
  int i = min(int(t), 31);
  float k = t - float(i);
  vec4 a = u_q[i], b = u_q[i + 1];
  if (dot(a, b) < 0.0) b = -b;
  vec3 r = turn(normalize(mix(a, b, k)), d);
  vec3 p = mix(u_p[i], u_p[i + 1], k);
  if (u_time.w <= 0.0) return r;
  float c = dot(p, r);
  return p + (sqrt(c * c - dot(p, p) + u_time.w * u_time.w) - c) * r;    // where it meets the wall
}
void main() {
  vec2 g = vec2(gl_VertexID % 33, gl_VertexID / 33) / vec2(32.0, 64.0);
  float top = u_half == 0.0 ? 0.0 : 2.0 / 3.0, part = u_half == 0.0 ? 2.0 / 3.0 : 1.0 / 3.0;
  gl_Position = vec4(g.x * u_line.x / u_line.y * 2.0 - 1.0, (top + g.y * part) * 2.0 - 1.0, 0.0, 1.0);
  vec2 n = (g * 2.0 - 1.0) * u_lens.xy;
  float r = dot(n, n);
  n *= 1.0 + r * (u_lens.z + r * u_lens.w);
  vec3 d = normalize(vec3(-n.y, n.x, 1.0));    // the sensor's picture stands upright after a quarter turn clockwise
  float start = mix(u_time.x, u_time.y, g.y);
  v_from = look(start, d);
  v_to = look(start + u_time.z, d);
})";

const char* kFragment = R"(#version 300 es
precision highp float;
precision highp samplerCube;
uniform samplerCube u_world;
uniform float u_half, u_level, u_seed;
uniform vec2 u_noise;      // variance: signal part, constant part; of the linear value, 1 = full
uniform int u_steps;
uniform vec3 u_white;
uniform mat3 u_yuv;
uniform vec3 u_low, u_scale;
uniform bool u_own;        // the camera's own tone curve and colour conversion: LiveLook::encode()
uniform highp sampler2D u_curve;
uniform float u_look[12];
in highp vec3 v_from, v_to;
out vec4 color;
float dice(vec2 p) {
  vec3 q = fract(vec3(p.xyx) * vec3(.1031, .1030, .0973));
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}
float curve(float x) {
  int i = min(int(x * 256.0), 255);
  return mix(texelFetch(u_curve, ivec2(i, 0), 0).r, texelFetch(u_curve, ivec2(i + 1, 0), 0).r, x * 256.0 - float(i));
}
vec3 own(vec3 c) {
  c = vec3(curve(c.r), curve(c.g), curve(c.b));
  float r = c.r - c.g, b = c.b - c.g, y = clamp(u_look[0] * c.r + u_look[1] * c.g + u_look[2] * c.b + u_look[3], 0.0, 1.0);
  float cb = b + (r >= 0.0 ? u_look[6] : u_look[7]) * r, cr = r + (b >= 0.0 ? u_look[10] : u_look[11]) * b;
  return vec3(y, clamp(cb * (cb >= 0.0 ? u_look[4] : u_look[5]), -0.5, 0.5), clamp(cr * (cr >= 0.0 ? u_look[8] : u_look[9]), -0.5, 0.5));
}
vec3 see(vec3 a, vec3 b, vec2 at) {
  vec3 c = vec3(0.0);
  for (int i = 0; i < u_steps; i++) c += texture(u_world, mix(a, b, (float(i) + 0.5) / float(u_steps))).rgb;
  c *= u_level / float(u_steps) * u_white;
  vec3 r = vec3(dice(at + u_seed) + dice(at + 17.0 + u_seed) + dice(at + 41.0 + u_seed),
                dice(at + 5.0 + u_seed) + dice(at + 23.0 + u_seed) + dice(at + 47.0 + u_seed),
                dice(at + 11.0 + u_seed) + dice(at + 31.0 + u_seed) + dice(at + 59.0 + u_seed));
  c += (r - 1.5) * 2.0 * sqrt(max(vec3(0.0), min(c, 1.0) * u_noise.x + u_noise.y));
  c = clamp(c, 0.0, 1.0);
  if (u_own) return u_low + u_scale * own(c);
  c = mix(12.92 * c, 1.055 * pow(max(c, vec3(1e-6)), vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
  return u_low + u_scale * (u_yuv * c);
}
void main() {
  vec3 a = dFdx(v_from) / 4.0, b = dFdx(v_to) / 4.0;    // one byte of the target to the right
  vec2 at = floor(gl_FragCoord.xy) * vec2(4.0, 1.0);
  if (u_half == 0.0) {
    color = vec4(see(v_from - 1.5 * a, v_to - 1.5 * b, at).x, see(v_from - 0.5 * a, v_to - 0.5 * b, at + vec2(1.0, 0.0)).x,
                 see(v_from + 0.5 * a, v_to + 0.5 * b, at + vec2(2.0, 0.0)).x, see(v_from + 1.5 * a, v_to + 1.5 * b, at + vec2(3.0, 0.0)).x);
  } else {
    color = vec4(see(v_from - a, v_to - b, at).yz, see(v_from + a, v_to + b, at + vec2(2.0, 0.0)).yz);
  }
})";

struct Slot {
  int fd = -1;
  GLuint texture = 0, buffer = 0;
  EGLImageKHR image = EGL_NO_IMAGE_KHR;
  std::atomic<bool> busy{false};
  bool plain = false;
};

struct State {
  std::string scene, shm = "/camera-stage", truth, look;    // look: a tuning file of the image processor, empty: sRGB
  double level = 1, exposure_ms = 0, readout_ms = 7.7, stamp_ms = 1.15, focal = 1564. / 2016, k1 = 0, k2 = 0, radius = 0, noise_s = 4e-4, noise_o = 2e-6, red = 1, blue = 1,
         still = 0,    // 1: the picture is painted once and shown again until a property changes, for sizes the GPU does not paint in time
         meter_short = 0, meter_long = 0, meter_share = .5, meter_level = 120;    // ms x gain and so on: what the exposure control would say of the scene; 0: what it says of the sensor's picture
  std::mutex mutex;
  GstVideoInfo info;
  EGLDisplay display = EGL_NO_DISPLAY;
  EGLContext context = EGL_NO_CONTEXT;
  GLuint program = 0, vao = 0, indices = 0, world = 0, curve = 0;
  std::string loaded, curved;
  hdrplus::LiveLook own;
  const stage::Shared* person = nullptr;
  std::vector<Slot*> slots;
  GstAllocator* allocator = nullptr;
  GstMemory* kept = nullptr;    // the picture of `still`
  FILE* log = nullptr;
  int stride = 0, lines = 0;
  uint64_t frames = 0, late = 0;
  double busy_us = 0;
};
}  // namespace

typedef struct { GstElement element; GstPad *sink, *src; State* s; } StageCam;
typedef struct { GstElementClass parent; } StageCamClass;
G_DEFINE_TYPE(StageCam, stage_cam, GST_TYPE_ELEMENT)
static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE("sink", GST_PAD_SINK, GST_PAD_ALWAYS, GST_STATIC_CAPS("video/x-raw,format=NV12"));
static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE("src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS("video/x-raw,format=NV12"));

static bool fail(StageCam* self, const char* what) {
  GST_ELEMENT_ERROR(self, LIBRARY, FAILED, ("stagecam: %s", what), ("GL %#x EGL %#x", glGetError(), eglGetError()));
  return false;
}

static bool begin(StageCam* self) {
  State& s = *self->s;
  if (s.context != EGL_NO_CONTEXT) return eglMakeCurrent(s.display, EGL_NO_SURFACE, EGL_NO_SURFACE, s.context);
  auto platform = PFNEGLGETPLATFORMDISPLAYEXTPROC(eglGetProcAddress("eglGetPlatformDisplayEXT"));
  if (!platform) return fail(self, "no EGL platforms");
  s.display = platform(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
  if (!eglInitialize(s.display, nullptr, nullptr)) return fail(self, "no display");
  eglBindAPI(EGL_OPENGL_ES_API);
  const EGLint attributes[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  s.context = eglCreateContext(s.display, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, attributes);
  if (s.context == EGL_NO_CONTEXT || !eglMakeCurrent(s.display, EGL_NO_SURFACE, EGL_NO_SURFACE, s.context)) return fail(self, "no context");
  s.program = glCreateProgram();
  for (auto kind : {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER}) {
    const GLuint shader = glCreateShader(kind);
    const char* text = kind == GL_VERTEX_SHADER ? kVertex : kFragment;
    glShaderSource(shader, 1, &text, nullptr);
    glCompileShader(shader);
    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
      char why[1024] = "";
      glGetShaderInfoLog(shader, sizeof why, nullptr, why);
      return fail(self, why);
    }
    glAttachShader(s.program, shader);
  }
  glLinkProgram(s.program);
  GLint ok = 0;
  glGetProgramiv(s.program, GL_LINK_STATUS, &ok);
  if (!ok) return fail(self, "shader does not link");
  std::vector<uint16_t> triangles;
  for (int j = 0; j < kRows; j++)
    for (int i = 0; i < kColumns; i++) {
      const int a = j * (kColumns + 1) + i, b = a + kColumns + 1;
      for (int v : {a, a + 1, b, b, a + 1, b + 1}) triangles.push_back(uint16_t(v));
    }
  glGenVertexArrays(1, &s.vao);
  glBindVertexArray(s.vao);
  glGenBuffers(1, &s.indices);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, s.indices);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(triangles.size() * 2), triangles.data(), GL_STATIC_DRAW);
  return true;
}

// A cube map goes to the GPU as it is, a flat picture is painted on the cube's faces first (see scene.hpp).
static bool load(StageCam* self) {
  State& s = *self->s;
  if (s.loaded == s.scene) return true;
  Scene scene;
  if (!scene.load(s.scene.c_str())) return fail(self, "cannot read the scene");
  const int side = scene.w ? 2048 : scene.side;
  glDeleteTextures(1, &s.world);
  glGenTextures(1, &s.world);
  glBindTexture(GL_TEXTURE_CUBE_MAP, s.world);
  glTexStorage2D(GL_TEXTURE_CUBE_MAP, 1, GL_RGB9_E5, side, side);
  std::vector<float> face(scene.w ? size_t(side) * side * 3 : 0);
  for (int i = 0; i < 6; i++) {
    const GLenum target = GL_TEXTURE_CUBE_MAP_POSITIVE_X + GLenum(i);
    if (!scene.w) {
      glTexSubImage2D(target, 0, 0, 0, side, side, GL_RGB, GL_UNSIGNED_INT_5_9_9_9_REV, &scene.texels[size_t(i) * side * side]);
      continue;
    }
    std::fill(face.begin(), face.end(), 0.f);
    for (int y = 0; y < side && i != 5; y++)    // the last face lies behind
      for (int x = 0; x < side; x++) {
        const double u = (x + .5) * 2 / side - 1, v = (y + .5) * 2 / side - 1;
        const Vec3 d = i == 0 ? Vec3{1, -v, -u} : i == 1 ? Vec3{-1, -v, u} : i == 2 ? Vec3{u, 1, v} : i == 3 ? Vec3{u, -1, -v} : Vec3{u, -v, 1};
        scene.see(d, &face[(size_t(y) * side + x) * 3], 1);
      }
    glTexSubImage2D(target, 0, 0, 0, side, side, GL_RGB, GL_FLOAT, face.data());
  }
  glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  if (glGetError()) return fail(self, "cannot load the scene");
  s.loaded = s.scene;
  return true;
}

static bool load_look(StageCam* self) {
  State& s = *self->s;
  if (s.curved == s.look) return true;
  std::string error;
  if (!s.look.empty()) {
    if (!s.own.load(s.look, error)) return fail(self, error.c_str());
    glDeleteTextures(1, &s.curve);
    glGenTextures(1, &s.curve);
    glBindTexture(GL_TEXTURE_2D, s.curve);
    glTexStorage2D(GL_TEXTURE_2D, 1, GL_R32F, GLsizei(s.own.gamma.size()), 1);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, GLsizei(s.own.gamma.size()), 1, GL_RED, GL_FLOAT, s.own.gamma.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    if (glGetError()) return fail(self, "cannot load the tone curve");
  }
  s.curved = s.look;
  return true;
}

static void forget(State& s) {
  if (s.kept) gst_memory_unref(s.kept);
  s.kept = nullptr;
}

static Slot* target(StageCam* self) {
  State& s = *self->s;
  for (Slot* slot : s.slots)
    if (!slot->busy) return slot;
  if (s.slots.size() >= 40) return nullptr;
  Slot* slot = new Slot;
  if (getenv("STAGE_PLAIN")) {    // to try it where no GPU shares its memory
    slot->plain = true;
    slot->fd = memfd_create("stage", MFD_CLOEXEC);
    if (ftruncate(slot->fd, off_t(s.stride) * s.lines)) return delete slot, nullptr;
    glGenTextures(1, &slot->texture);
    glBindTexture(GL_TEXTURE_2D, slot->texture);
    glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA8, s.stride / 4, s.lines);
    glGenFramebuffers(1, &slot->buffer);
    glBindFramebuffer(GL_FRAMEBUFFER, slot->buffer);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, slot->texture, 0);
    s.slots.push_back(slot);
    return slot;
  }
  slot->fd = cached_memory(size_t(s.stride) * s.lines);
  const auto create = PFNEGLCREATEIMAGEKHRPROC(eglGetProcAddress("eglCreateImageKHR"));
  const auto use = PFNGLEGLIMAGETARGETTEXTURE2DOESPROC(eglGetProcAddress("glEGLImageTargetTexture2DOES"));
  const EGLint what[] = {EGL_WIDTH, s.stride / 4, EGL_HEIGHT, s.lines, EGL_LINUX_DRM_FOURCC_EXT, EGLint(DRM_FORMAT_ABGR8888),
                         EGL_DMA_BUF_PLANE0_FD_EXT, slot->fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0, EGL_DMA_BUF_PLANE0_PITCH_EXT, s.stride, EGL_NONE};
  slot->image = slot->fd < 0 ? EGL_NO_IMAGE_KHR : create(s.display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, what);
  if (slot->image != EGL_NO_IMAGE_KHR) {
    glGenTextures(1, &slot->texture);
    glBindTexture(GL_TEXTURE_2D, slot->texture);
    use(GL_TEXTURE_2D, slot->image);
    glGenFramebuffers(1, &slot->buffer);
    glBindFramebuffer(GL_FRAMEBUFFER, slot->buffer);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, slot->texture, 0);
  }
  if (slot->image == EGL_NO_IMAGE_KHR || glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    if (slot->fd >= 0) close(slot->fd);
    delete slot;
    fail(self, "no picture memory");
    return nullptr;
  }
  s.slots.push_back(slot);
  return slot;
}

static void given_back(gpointer slot, GstMiniObject*) { static_cast<Slot*>(slot)->busy = false; }

static bool draw(StageCam* self, Slot* slot, int64_t end, int64_t exposure) {
  State& s = *self->s;
  if (!s.person) s.person = stage::attach(s.shm.c_str(), false);
  end -= int64_t(s.stamp_ms * 1e6);    // the camera stamps a frame that much after its last line (Pixel 4a, measured with the LED)
  const double readout = s.readout_ms * 1e6, first = double(end) - readout - double(exposure), step = (double(end) - first) / (kTimes - 1);
  float q[kTimes][4], p[kTimes][3];
  Quat middle;
  for (int i = 0; i < kTimes; i++) {
    Quat now;
    double at[3] = {};
    if (!s.person || !stage::poseAt(*s.person, first + i * step, &now, at)) s.late += i == 0;
    q[i][0] = float(now.x), q[i][1] = float(now.y), q[i][2] = float(now.z), q[i][3] = float(now.w);
    for (int k = 0; k < 3; k++) p[i][k] = float(at[k]);
    if (i == kTimes / 2) middle = now;
  }
  const int w = GST_VIDEO_INFO_WIDTH(&s.info), h = GST_VIDEO_INFO_HEIGHT(&s.info);
  if (s.log)
    fprintf(s.log, "%lld %lld %.7f %.7f %.7f %.7f\n", (long long)((double(end) + first) / 2), (long long)exposure, middle.w, middle.x, middle.y, middle.z);
  // How far the picture moves in the exposure: as many steps as it takes.
  const Quat a{q[0][3], q[0][0], q[0][1], q[0][2]}, b{q[kTimes - 1][3], q[kTimes - 1][0], q[kTimes - 1][1], q[kTimes - 1][2]};
  const Vec3 v = eis::toRotvec(eis::conj(a) * b);
  const double blur = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z) * s.focal * w * double(exposure) / (double(end) - first);
  double kr = .299, kb = .114;
  gst_video_color_matrix_get_Kr_Kb(s.info.colorimetry.matrix, &kr, &kb);
  const double kg = 1 - kr - kb;
  const float yuv[9] = {float(kr), float(-kr / (2 * (1 - kb))), .5f, float(kg), float(-kg / (2 * (1 - kb))), float(-kg / (2 * (1 - kr))),
                        float(kb), .5f, float(-kb / (2 * (1 - kr)))};
  const bool full = s.info.colorimetry.range != GST_VIDEO_COLOR_RANGE_16_235;
  auto at = [&](const char* name) { return glGetUniformLocation(s.program, name); };
  glUseProgram(s.program);
  glBindVertexArray(s.vao);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, s.indices);
  glBindFramebuffer(GL_FRAMEBUFFER, slot->buffer);
  glViewport(0, 0, s.stride / 4, s.lines);
  glDisable(GL_DITHER);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_CUBE_MAP, s.world);
  glUniform1i(at("u_world"), 0);
  glUniform1i(at("u_own"), !s.look.empty());
  glUniform1i(at("u_curve"), 1);
  if (!s.look.empty()) {
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, s.curve);
    glActiveTexture(GL_TEXTURE0);
    glUniform1fv(at("u_look"), 12, s.own.yuv.data());
  }
  glUniform4fv(at("u_q"), kTimes, q[0]);
  glUniform3fv(at("u_p"), kTimes, p[0]);
  glUniform4f(at("u_time"), 0, float(readout / step), float(double(exposure) / step), float(s.radius));
  glUniform4f(at("u_lens"), float(.5 / s.focal), float(.5 * h / w / s.focal), float(s.k1), float(s.k2));
  glUniform2f(at("u_line"), float(w), float(s.stride));
  glUniform1f(at("u_level"), float(s.level));
  glUniform1f(at("u_seed"), float(s.frames % 997) * 3.7f);
  glUniform2f(at("u_noise"), float(s.noise_s), float(s.noise_o));
  glUniform1i(at("u_steps"), std::min(8, std::max(1, int(std::ceil(blur / 1.5)))));
  glUniform3f(at("u_white"), float(s.red), 1, float(s.blue));
  glUniformMatrix3fv(at("u_yuv"), 1, GL_FALSE, yuv);
  if (full) glUniform3f(at("u_low"), 0, 128 / 255.f, 128 / 255.f), glUniform3f(at("u_scale"), 1, 1, 1);
  else glUniform3f(at("u_low"), 16 / 255.f, 128 / 255.f, 128 / 255.f), glUniform3f(at("u_scale"), 219 / 255.f, 224 / 255.f, 224 / 255.f);
  for (int half = 0; half < 2; half++) {
    glUniform1f(at("u_half"), float(half));
    glDrawElements(GL_TRIANGLES, kRows * kColumns * 6, GL_UNSIGNED_SHORT, nullptr);
  }
  glFinish();    // the readers of a dma-buf do not all wait for its fence
  if (slot->plain) {
    std::vector<uint8_t> copy(size_t(s.stride) * s.lines);
    glReadPixels(0, 0, s.stride / 4, s.lines, GL_RGBA, GL_UNSIGNED_BYTE, copy.data());
    if (pwrite(slot->fd, copy.data(), copy.size(), 0) != ssize_t(copy.size())) return fail(self, "memory");
  }
  return !glGetError() || fail(self, "drawing");
}

static GstFlowReturn chain(GstPad*, GstObject* parent, GstBuffer* in) {
  StageCam* self = reinterpret_cast<StageCam*>(parent);
  State& s = *self->s;
  std::unique_lock<std::mutex> lock(s.mutex);
  if (s.scene.empty()) {
    lock.unlock();
    return gst_pad_push(self->src, in);
  }
  const gint64 began = g_get_monotonic_time();
  static GstStaticCaps readout = GST_STATIC_CAPS("timestamp/x-camera-readout");
  GstCaps* caps = gst_static_caps_get(&readout);
  const GstReferenceTimestampMeta* time = gst_buffer_get_reference_timestamp_meta(in, caps);
  int64_t end = time ? int64_t(time->timestamp) : stage::now() - 20000000;
  int64_t exposure = time && time->duration < GST_SECOND ? int64_t(time->duration) : 10000000;
  if (s.exposure_ms > 0) exposure = int64_t(s.exposure_ms * 1e6);
  GstMemory* memory = s.kept ? gst_memory_ref(s.kept) : nullptr;
  if (!memory) {
    Slot* slot = nullptr;
    if (begin(self) && load(self) && load_look(self)) slot = target(self);
    const bool ok = slot && draw(self, slot, end, exposure);
    eglMakeCurrent(s.display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    if (!ok) {
      gst_caps_unref(caps);
      gst_buffer_unref(in);
      return GST_FLOW_ERROR;
    }
    slot->busy = true;
    memory = gst_dmabuf_allocator_alloc_with_flags(s.allocator, slot->fd, gsize(s.stride) * s.lines, GST_FD_MEMORY_FLAG_DONT_CLOSE);
    gst_mini_object_weak_ref(GST_MINI_OBJECT(memory), given_back, slot);
    if (s.still > 0) s.kept = gst_memory_ref(memory);
  }
  GstBuffer* out = gst_buffer_new();
  gst_buffer_append_memory(out, memory);
  const int w = GST_VIDEO_INFO_WIDTH(&s.info), h = GST_VIDEO_INFO_HEIGHT(&s.info);
  gsize offset[GST_VIDEO_MAX_PLANES] = {0, gsize(s.stride) * h};
  gint stride[GST_VIDEO_MAX_PLANES] = {s.stride, s.stride};
  gst_buffer_add_video_meta_full(out, GST_VIDEO_FRAME_FLAG_NONE, GST_VIDEO_FORMAT_NV12, w, h, 2, offset, stride);
  gst_buffer_copy_into(out, in, GstBufferCopyFlags(GST_BUFFER_COPY_FLAGS | GST_BUFFER_COPY_TIMESTAMPS), 0, gsize(-1));
  // What the camera says about the frame goes along; where the bytes lie does not.
  gpointer walk = nullptr;
  while (GstMeta* meta = gst_buffer_iterate_meta(in, &walk)) {
    if (meta->info->api == GST_VIDEO_META_API_TYPE || !meta->info->transform_func) continue;
    if (s.exposure_ms > 0 && meta == reinterpret_cast<const GstMeta*>(time)) {
      gst_buffer_add_reference_timestamp_meta(out, caps, GstClockTime(end), GstClockTime(exposure));
      continue;
    }
    GstMetaTransformCopy copy = {FALSE, 0, gsize(-1)};
    meta->info->transform_func(out, meta, in, _gst_meta_transform_copy, &copy);
  }
  GstCustomMeta* metering = s.meter_short > 0 && gst_meta_get_info("SunfishMetering") ? gst_buffer_get_custom_meta(out, "SunfishMetering") : nullptr;
  if (metering)
    gst_structure_set(gst_custom_meta_get_structure(metering), "short", G_TYPE_DOUBLE, s.meter_short, "long", G_TYPE_DOUBLE, s.meter_long,
                      "share", G_TYPE_DOUBLE, s.meter_share, "level", G_TYPE_DOUBLE, s.meter_level, nullptr);
  gst_caps_unref(caps);
  gst_buffer_unref(in);
  s.frames++;
  s.busy_us += double(g_get_monotonic_time() - began);
  lock.unlock();
  return gst_pad_push(self->src, out);
}

static void clear(State& s) {
  forget(s);
  if (s.context == EGL_NO_CONTEXT) return;
  eglMakeCurrent(s.display, EGL_NO_SURFACE, EGL_NO_SURFACE, s.context);
  const auto destroy = PFNEGLDESTROYIMAGEKHRPROC(eglGetProcAddress("eglDestroyImageKHR"));
  for (Slot* slot : s.slots) {
    glDeleteFramebuffers(1, &slot->buffer);
    glDeleteTextures(1, &slot->texture);
    destroy(s.display, slot->image);
    close(slot->fd);
    if (!slot->busy) delete slot;    // else someone still holds the memory; its last word would come to nowhere
  }
  s.slots.clear();
  eglMakeCurrent(s.display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
}

static gboolean sink_event(GstPad* pad, GstObject* parent, GstEvent* event) {
  StageCam* self = reinterpret_cast<StageCam*>(parent);
  State& s = *self->s;
  if (GST_EVENT_TYPE(event) == GST_EVENT_CAPS) {
    GstCaps* caps;
    gst_event_parse_caps(event, &caps);
    std::lock_guard<std::mutex> lock(s.mutex);
    clear(s);
    if (!gst_video_info_from_caps(&s.info, caps)) return FALSE;
    s.stride = int(gpu_line(size_t(GST_VIDEO_INFO_WIDTH(&s.info))));
    s.lines = GST_VIDEO_INFO_HEIGHT(&s.info) * 3 / 2;
  }
  return gst_pad_event_default(pad, parent, event);
}

// The buffers behind this element are its own: nothing of the camera's pool passes through.
static gboolean sink_query(GstPad* pad, GstObject* parent, GstQuery* query) {
  if (GST_QUERY_TYPE(query) == GST_QUERY_ALLOCATION && !reinterpret_cast<StageCam*>(parent)->s->scene.empty()) return FALSE;
  return gst_pad_query_default(pad, parent, query);
}

static GstStateChangeReturn change(GstElement* element, GstStateChange what) {
  State& s = *reinterpret_cast<StageCam*>(element)->s;
  if (what == GST_STATE_CHANGE_READY_TO_PAUSED && !s.truth.empty()) s.log = fopen(s.truth.c_str(), "a");
  const GstStateChangeReturn result = GST_ELEMENT_CLASS(stage_cam_parent_class)->change_state(element, what);
  if (what == GST_STATE_CHANGE_PAUSED_TO_READY) {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.frames) g_printerr("stagecam: %" G_GUINT64_FORMAT " frames, %.1f ms each, %" G_GUINT64_FORMAT " without a pose\n", s.frames, s.busy_us / 1000 / double(s.frames), s.late);
    clear(s);
    if (s.context != EGL_NO_CONTEXT) eglDestroyContext(s.display, s.context);
    s.context = EGL_NO_CONTEXT;
    s.loaded.clear(), s.curved.clear();
    s.world = s.curve = 0;
    s.frames = s.late = 0, s.busy_us = 0;
    if (s.log) fclose(s.log);
    s.log = nullptr;
    if (s.person) munmap(const_cast<stage::Shared*>(s.person), sizeof(stage::Shared));
    s.person = nullptr;
  }
  return result;
}

struct Number { const char* name; double State::*value; };
static const Number numbers[] = {{"level", &State::level}, {"exposure-ms", &State::exposure_ms}, {"readout-ms", &State::readout_ms}, {"stamp-ms", &State::stamp_ms},
    {"focal", &State::focal}, {"k1", &State::k1}, {"k2", &State::k2}, {"radius", &State::radius}, {"noise-s", &State::noise_s},
    {"noise-o", &State::noise_o}, {"red", &State::red}, {"blue", &State::blue}, {"still", &State::still},
    {"meter-short", &State::meter_short}, {"meter-long", &State::meter_long}, {"meter-share", &State::meter_share}, {"meter-level", &State::meter_level}};
struct Text { const char* name; std::string State::*value; };
static const Text texts[] = {{"scene", &State::scene}, {"stage", &State::shm}, {"truth", &State::truth}, {"look", &State::look}};
constexpr guint kText = 50;

static void set(GObject* object, guint id, const GValue* v, GParamSpec*) {
  State& s = *reinterpret_cast<StageCam*>(object)->s;
  std::lock_guard<std::mutex> lock(s.mutex);
  forget(s);
  if (id >= kText) s.*texts[id - kText].value = g_value_get_string(v) ? g_value_get_string(v) : "";
  else s.*numbers[id - 1].value = g_value_get_double(v);
}
static void get(GObject* object, guint id, GValue* v, GParamSpec*) {
  State& s = *reinterpret_cast<StageCam*>(object)->s;
  if (id >= kText) g_value_set_string(v, (s.*texts[id - kText].value).c_str());
  else g_value_set_double(v, s.*numbers[id - 1].value);
}
static void finalize(GObject* object) {
  delete reinterpret_cast<StageCam*>(object)->s;
  G_OBJECT_CLASS(stage_cam_parent_class)->finalize(object);
}
static void stage_cam_class_init(StageCamClass* klass) {
  GObjectClass* object = G_OBJECT_CLASS(klass);
  GstElementClass* element = GST_ELEMENT_CLASS(klass);
  object->set_property = set, object->get_property = get, object->finalize = finalize;
  element->change_state = change;
  const GParamFlags rw = GParamFlags(G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  const State plain{};
  for (guint i = 0; i < G_N_ELEMENTS(numbers); i++)
    g_object_class_install_property(object, i + 1, g_param_spec_double(numbers[i].name, numbers[i].name, "", -1e6, 1e6, plain.*numbers[i].value, rw));
  for (guint i = 0; i < G_N_ELEMENTS(texts); i++)
    g_object_class_install_property(object, kText + i, g_param_spec_string(texts[i].name, texts[i].name, "", (plain.*texts[i].value).c_str(), rw));
  gst_element_class_add_static_pad_template(element, &sink_template);
  gst_element_class_add_static_pad_template(element, &src_template);
  gst_element_class_set_static_metadata(element, "stage camera", "Filter/Effect/Video", "Another scene in front of the camera, for tests", "sunfish");
}
static void stage_cam_init(StageCam* self) {
  self->s = new State;
  self->s->allocator = gst_dmabuf_allocator_new();
  self->sink = gst_pad_new_from_static_template(&sink_template, "sink");
  gst_pad_set_chain_function(self->sink, chain);
  gst_pad_set_event_function(self->sink, sink_event);
  gst_pad_set_query_function(self->sink, sink_query);
  GST_PAD_SET_PROXY_CAPS(self->sink);
  self->src = gst_pad_new_from_static_template(&src_template, "src");
  GST_PAD_SET_PROXY_CAPS(self->src);
  gst_element_add_pad(GST_ELEMENT(self), self->sink);
  gst_element_add_pad(GST_ELEMENT(self), self->src);
}
static gboolean plugin_init(GstPlugin* plugin) { return gst_element_register(plugin, "stagecam", GST_RANK_NONE, stage_cam_get_type()); }
#define PACKAGE "sunfish-camera-stage"
GST_PLUGIN_DEFINE(GST_VERSION_MAJOR, GST_VERSION_MINOR, stagecam, "Test scenes for the camera app", plugin_init, "1", "GPL", PACKAGE, "local")
