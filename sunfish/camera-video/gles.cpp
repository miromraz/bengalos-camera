// SPDX-License-Identifier: GPL-2.0-or-later
#include "gles.hpp"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <fcntl.h>
#include <gbm.h>
#include <unistd.h>
#include <vector>

namespace eis {
namespace {

constexpr EGLint kFourccR8 = 0x20203852, kFourccGR88 = 0x38385247, kFourccABGR8888 = 0x34324241;

// The mesh is drawn as triangles, once over the luma rows of the target and once
// over the chroma rows, so the rasteriser does the interpolation.
const char* kVertex = R"(#version 300 es
precision highp float;
layout(location = 0) in vec2 a_source;  // input pixels
uniform vec2 u_in;
out highp vec2 v_source;
flat out int v_chroma;
void main() {
  vec2 p = vec2(gl_VertexID % 33, gl_VertexID / 33) / 32.0;
  p.y = gl_InstanceID == 0 ? p.y * 2.0 / 3.0 : (2.0 + p.y) / 3.0;
  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
  v_source = a_source / u_in;
  v_chroma = gl_InstanceID;
})";

// Each RGBA texel of the target is four bytes of the NV12 image: four luma
// samples or two chroma pairs, side by side around the texel's centre.
const char* kFragment = R"(#version 300 es
precision highp float;
uniform sampler2D u_y, u_uv;
in highp vec2 v_source;
flat in int v_chroma;
out vec4 color;
void main() {
  vec2 d = dFdx(v_source) / 4.0;  // one output pixel to the right
  if (v_chroma == 0)
    color = vec4(textureLod(u_y, v_source - 1.5 * d, 0.0).r, textureLod(u_y, v_source - 0.5 * d, 0.0).r,
                 textureLod(u_y, v_source + 0.5 * d, 0.0).r, textureLod(u_y, v_source + 1.5 * d, 0.0).r);
  else
    color = vec4(textureLod(u_uv, v_source - d, 0.0).rg, textureLod(u_uv, v_source + d, 0.0).rg);
})";

}  // namespace

struct Gles::Impl {
  EGLDisplay display = EGL_NO_DISPLAY;
  EGLContext context = EGL_NO_CONTEXT;
  gbm_device* gbm = nullptr;
  int node = -1;
  int in_w = 0, in_h = 0, out_w = 0, out_h = 0;
  GLuint program = 0, vao = 0, vertices = 0, indices = 0, target = 0, fbo = 0, source_fbo = 0;
  std::vector<GLuint> y, uv, targets;  // targets: framebuffers
  PFNEGLCREATEIMAGEKHRPROC createImage = nullptr;
  PFNEGLDESTROYIMAGEKHRPROC destroyImage = nullptr;
  PFNGLEGLIMAGETARGETTEXTURE2DOESPROC imageTarget = nullptr;

  bool current(bool on) {
    return eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, on ? context : EGL_NO_CONTEXT);
  }
  ~Impl() {
    if (display != EGL_NO_DISPLAY) {
      current(false);
      if (context != EGL_NO_CONTEXT) eglDestroyContext(display, context);  // frees all GL objects
      eglTerminate(display);
    }
    if (gbm) gbm_device_destroy(gbm);
    if (node >= 0) close(node);
  }
};

// Releases the context on every return path: the caller's thread may change.
struct Current {
  Gles::Impl* impl;
  bool ok;
  explicit Current(Gles::Impl* i) : impl(i), ok(i && i->current(true)) {}
  ~Current() {
    if (ok) impl->current(false);
  }
};

static GLuint texture(GLenum format, int w, int h, GLint filter) {
  GLuint t;
  glGenTextures(1, &t);
  glBindTexture(GL_TEXTURE_2D, t);
  glTexStorage2D(GL_TEXTURE_2D, 1, format, w, h);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  return t;
}

Gles::Gles() = default;
Gles::~Gles() = default;

std::string Gles::renderer() const {
  Current c(impl_.get());
  return c.ok ? reinterpret_cast<const char*>(glGetString(GL_RENDERER)) : "";
}

bool Gles::init(int in_w, int in_h, int out_w, int out_h, int slots, const char* render_node,
                std::string* err) {
  if (in_w < 4 || in_h < 2 || out_w < 4 || out_h < 2 || in_w % 2 || in_h % 2 || out_w % 4 || out_h % 2 ||
      slots < 1) {
    *err = "unsupported frame size";
    return false;
  }
  impl_.reset(new Impl);
  Impl& m = *impl_;
  m.in_w = in_w, m.in_h = in_h, m.out_w = out_w, m.out_h = out_h;
  auto fail = [&](const char* what) {
    *err = std::string("GLES: ") + what;
    impl_.reset();
    return false;
  };
  auto getDisplay = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
  if (!getDisplay) return fail("no EGL platform support");
  if (render_node) {
    m.node = open(render_node, O_RDWR | O_CLOEXEC);
    if (m.node < 0 || !(m.gbm = gbm_create_device(m.node))) return fail("cannot open render node");
    m.display = getDisplay(EGL_PLATFORM_GBM_KHR, m.gbm, nullptr);
  } else {
    m.display = getDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
  }
  if (m.display == EGL_NO_DISPLAY || !eglInitialize(m.display, nullptr, nullptr)) return fail("no display");
  eglBindAPI(EGL_OPENGL_ES_API);
  const EGLint attrs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  m.context = eglCreateContext(m.display, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, attrs);
  if (m.context == EGL_NO_CONTEXT) return fail("no GLES 3 context");
  Current current(&m);
  if (!current.ok) return fail("cannot make the context current");
  m.createImage = reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(eglGetProcAddress("eglCreateImageKHR"));
  m.destroyImage = reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
  m.imageTarget = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
      eglGetProcAddress("glEGLImageTargetTexture2DOES"));

  m.program = glCreateProgram();
  for (auto stage : {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER}) {
    GLuint s = glCreateShader(stage);
    const char* source = stage == GL_VERTEX_SHADER ? kVertex : kFragment;
    glShaderSource(s, 1, &source, nullptr);
    glCompileShader(s);
    glAttachShader(m.program, s);
    glDeleteShader(s);
  }
  glLinkProgram(m.program);
  GLint ok = 0;
  glGetProgramiv(m.program, GL_LINK_STATUS, &ok);
  if (!ok) return fail("shader did not link");
  glUseProgram(m.program);
  glUniform1i(glGetUniformLocation(m.program, "u_y"), 0);
  glUniform1i(glGetUniformLocation(m.program, "u_uv"), 1);
  glUniform2f(glGetUniformLocation(m.program, "u_in"), in_w, in_h);
  std::vector<uint16_t> triangles;
  for (int j = 0; j < kGrid; j++)
    for (int i = 0; i < kGrid; i++) {
      const int a = j * (kGrid + 1) + i, b = a + kGrid + 1;
      for (int v : {a, a + 1, b, b, a + 1, b + 1}) triangles.push_back(uint16_t(v));
    }
  glGenVertexArrays(1, &m.vao);
  glBindVertexArray(m.vao);
  glGenBuffers(1, &m.vertices);
  glBindBuffer(GL_ARRAY_BUFFER, m.vertices);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr);
  glEnableVertexAttribArray(0);
  glGenBuffers(1, &m.indices);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.indices);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangles.size() * 2, triangles.data(), GL_STATIC_DRAW);
  for (int i = 0; i < slots; i++) {
    m.y.push_back(texture(GL_R8, in_w, in_h, GL_LINEAR));
    m.uv.push_back(texture(GL_RG8, in_w / 2, in_h / 2, GL_LINEAR));
  }
  m.target = texture(GL_RGBA8, out_w / 4, out_h * 3 / 2, GL_NEAREST);
  glGenFramebuffers(1, &m.fbo);
  glGenFramebuffers(1, &m.source_fbo);
  glBindFramebuffer(GL_FRAMEBUFFER, m.fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m.target, 0);
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE || glGetError() != GL_NO_ERROR)
    return fail("cannot create the render targets");
  return true;
}

bool Gles::upload(int slot, const Nv12& f, std::string* err) {
  Current c(impl_.get());
  Impl& m = *impl_;
  if (!c.ok || slot < 0 || slot >= int(m.y.size()) || f.w != m.in_w || f.h != m.in_h || f.uvstride % 2) {
    *err = "GLES: bad upload";
    return false;
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, f.ystride);
  glBindTexture(GL_TEXTURE_2D, m.y[slot]);
  glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, f.w, f.h, GL_RED, GL_UNSIGNED_BYTE, f.y);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, f.uvstride / 2);
  glBindTexture(GL_TEXTURE_2D, m.uv[slot]);
  glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, f.w / 2, f.h / 2, GL_RG, GL_UNSIGNED_BYTE, f.uv);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  if (glGetError() != GL_NO_ERROR) {
    *err = "GLES: texture upload failed";
    return false;
  }
  return true;
}

bool Gles::uploadDmabuf(int slot, int fd, int y_offset, int y_stride, int uv_offset, int uv_stride,
                        std::string* err) {
  Current c(impl_.get());
  Impl& m = *impl_;
  if (!c.ok || slot < 0 || slot >= int(m.y.size()) || !m.createImage || !m.destroyImage || !m.imageTarget) {
    *err = "GLES: dmabuf import unsupported";
    return false;
  }
  const struct { EGLint fourcc; int w, h, offset, stride; GLuint texture; } planes[2] = {
      {kFourccR8, m.in_w, m.in_h, y_offset, y_stride, m.y[slot]},
      {kFourccGR88, m.in_w / 2, m.in_h / 2, uv_offset, uv_stride, m.uv[slot]}};
  bool ok = true;
  for (const auto& p : planes) {
    const EGLint attrs[] = {EGL_WIDTH, p.w, EGL_HEIGHT, p.h, EGL_LINUX_DRM_FOURCC_EXT, p.fourcc,
                            EGL_DMA_BUF_PLANE0_FD_EXT, fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT, p.offset,
                            EGL_DMA_BUF_PLANE0_PITCH_EXT, p.stride, EGL_NONE};
    EGLImageKHR image = m.createImage(m.display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attrs);
    if (image == EGL_NO_IMAGE_KHR) {
      ok = false;
      break;
    }
    GLuint external;
    glGenTextures(1, &external);
    glBindTexture(GL_TEXTURE_2D, external);
    m.imageTarget(GL_TEXTURE_2D, image);
    glBindFramebuffer(GL_FRAMEBUFFER, m.source_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, external, 0);
    ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    if (ok) {
      glBindTexture(GL_TEXTURE_2D, p.texture);
      glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 0, 0, p.w, p.h);
    }
    glDeleteTextures(1, &external);
    m.destroyImage(m.display, image);
    if (!ok) break;
  }
  if (!ok || glGetError() != GL_NO_ERROR) {
    *err = "GLES: dmabuf import failed";
    return false;
  }
  return true;
}

void Gles::finish() {
  Current c(impl_.get());
  if (c.ok) glFinish();
}

// The GPU counts lines up to a multiple of 16.
size_t Gles::targetSize() const { return size_t(impl_->out_w) * ((impl_->out_h * 3 / 2 + 15) / 16 * 16); }

int Gles::addTarget(int fd, std::string* err) {
  Current c(impl_.get());
  Impl& m = *impl_;
  if (!c.ok || m.out_w % 64 || !m.createImage || !m.destroyImage || !m.imageTarget) {
    *err = "GLES: no render target in a dmabuf of this width";
    return -1;
  }
  const EGLint attrs[] = {EGL_WIDTH, m.out_w / 4, EGL_HEIGHT, m.out_h * 3 / 2, EGL_LINUX_DRM_FOURCC_EXT, kFourccABGR8888,
                          EGL_DMA_BUF_PLANE0_FD_EXT, fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
                          EGL_DMA_BUF_PLANE0_PITCH_EXT, m.out_w, EGL_NONE};
  EGLImageKHR image = m.createImage(m.display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attrs);
  bool ok = image != EGL_NO_IMAGE_KHR;
  GLuint made[2] = {0, 0};  // texture, framebuffer; both live as long as the context
  if (ok) {
    glGenTextures(1, &made[0]);
    glBindTexture(GL_TEXTURE_2D, made[0]);
    m.imageTarget(GL_TEXTURE_2D, image);
    m.destroyImage(m.display, image);  // the texture keeps the memory
    glGenFramebuffers(1, &made[1]);
    glBindFramebuffer(GL_FRAMEBUFFER, made[1]);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, made[0], 0);
    ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
  }
  if (glGetError() != GL_NO_ERROR || !ok) {
    glDeleteFramebuffers(1, &made[1]);
    glDeleteTextures(1, &made[0]);
    *err = "GLES: cannot draw into a dmabuf";
    return -1;
  }
  m.targets.push_back(made[1]);
  return int(m.targets.size()) - 1;
}

bool Gles::warp(int slot, const Mesh& mesh, int target, uint8_t* nv12, std::string* err) {
  Current c(impl_.get());
  Impl& m = *impl_;
  if (!c.ok || slot < 0 || slot >= int(m.y.size()) || target >= int(m.targets.size()) ||
      mesh.xy.size() != (kGrid + 1) * (kGrid + 1) * 2) {
    *err = "GLES: bad warp request";
    return false;
  }
  glActiveTexture(GL_TEXTURE1);
  glBindTexture(GL_TEXTURE_2D, m.uv[slot]);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, m.y[slot]);
  glBindFramebuffer(GL_FRAMEBUFFER, target < 0 ? m.fbo : m.targets[target]);
  glViewport(0, 0, m.out_w / 4, m.out_h * 3 / 2);
  glDisable(GL_DITHER);
  glUseProgram(m.program);
  glBindVertexArray(m.vao);
  glBindBuffer(GL_ARRAY_BUFFER, m.vertices);
  glBufferData(GL_ARRAY_BUFFER, mesh.xy.size() * sizeof(float), mesh.xy.data(), GL_STREAM_DRAW);
  glDrawElementsInstanced(GL_TRIANGLES, kGrid * kGrid * 6, GL_UNSIGNED_SHORT, nullptr, 2);
  if (target < 0) glReadPixels(0, 0, m.out_w / 4, m.out_h * 3 / 2, GL_RGBA, GL_UNSIGNED_BYTE, nv12);
  else glFinish();
  if (glGetError() != GL_NO_ERROR) {
    *err = "GLES: warp failed";
    return false;
  }
  return true;
}

}  // namespace eis
