// SPDX-License-Identifier: GPL-3.0-or-later
// GStreamer element "sunfishgrab": a GL picture for the CPU, turned clockwise like the phone is held, as NV12 or grey of
// the size the next element asks for. The GPU turns, scales and converts it straight into memory the CPU reads fast
// (cached_image.hpp); gldownload and videoflip take a third of a core for the same.
#include <gst/allocators/gstdmabuf.h>
#include <gst/gl/gl.h>
#include <gst/gl/gstglfuncs.h>
#include <gst/video/video.h>

#include <algorithm>
#include <iterator>
#include <tuple>

#include "cached_image.hpp"

namespace {

const char *const kVertex = R"(#version 300 es
out vec2 at;
void main() { at = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2)); gl_Position = vec4(at * 2.0 - 1.0, 0.0, 1.0); }
)";
// Full range, BT.601: what JPEG takes for granted.
const char *const kFragment = R"(#version 300 es
precision highp float;
in vec2 at;
uniform sampler2D picture;
uniform bool colours;
out vec4 value;
void main() {
  vec3 c = texture(picture, vec2(at.y, 1.0 - at.x)).rgb;
  float y = dot(c, vec3(0.299, 0.587, 0.114));
  value = colours ? vec4((c.b - y) / 1.772 + 128.0 / 255.0, (c.r - y) / 1.402 + 128.0 / 255.0, 0.0, 1.0) : vec4(y, 0.0, 0.0, 1.0);
}
)";

struct Slot { GstMemory *memory = nullptr; CachedImage plane[2]; };

struct Grab {
  GstGLShader *shader = nullptr;
  GLuint points = 0;
  GstAllocator *allocator = nullptr;
  Slot slot[4];    // one is drawn, one is worked on, one may wait
  Slot *now = nullptr;
  GstVideoInfo info;
  gsize offset[4] = {};
  gint stride[4] = {};
  bool ready = false;
};

}  // namespace

struct GstSunfishGrab { GstGLBaseFilter parent; Grab *g; };
struct GstSunfishGrabClass { GstGLBaseFilterClass parent; };
G_DEFINE_TYPE(GstSunfishGrab, gst_sunfish_grab, GST_TYPE_GL_BASE_FILTER)
static Grab &grab_of(gpointer object) { return *static_cast<GstSunfishGrab *>(object)->g; }

static void drop_slots(Grab &g, const GstGLFuncs *gl) {
  for (Slot &s : g.slot) {
    for (CachedImage &p : s.plane) p.drop(gl);
    if (s.memory) gst_memory_unref(s.memory), s.memory = nullptr;    // whoever still reads it keeps it
  }
  g.ready = false;
}

static gboolean grab_gl_start(GstGLBaseFilter *base) {
  Grab &g = grab_of(base);
  if (!GST_GL_BASE_FILTER_CLASS(gst_sunfish_grab_parent_class)->gl_start(base)) return FALSE;
  GError *error = nullptr;
  auto stage = [&](GLenum type, const char *text) {
    return gst_glsl_stage_new_with_string(base->context, type, GST_GLSL_VERSION_300, GST_GLSL_PROFILE_ES, text);
  };
  if (!g.shader) g.shader = gst_gl_shader_new_link_with_stages(base->context, &error, stage(GL_VERTEX_SHADER, kVertex), stage(GL_FRAGMENT_SHADER, kFragment), nullptr);
  if (!g.shader) {
    GST_ELEMENT_ERROR(base, LIBRARY, INIT, (nullptr), ("%s", error ? error->message : "shader"));
    g_clear_error(&error);
    return FALSE;
  }
  if (!g.points) base->context->gl_vtable->GenVertexArrays(1, &g.points);
  return TRUE;
}

static void grab_gl_stop(GstGLBaseFilter *base) {
  Grab &g = grab_of(base);
  const GstGLFuncs *gl = base->context->gl_vtable;
  drop_slots(g, gl);
  if (g.points) gl->DeleteVertexArrays(1, &g.points), g.points = 0;
  g_clear_object(&g.shader);
  GST_GL_BASE_FILTER_CLASS(gst_sunfish_grab_parent_class)->gl_stop(base);
}

static gboolean grab_gl_set_caps(GstGLBaseFilter *base, GstCaps *, GstCaps *out) {
  Grab &g = grab_of(base);
  const GstGLFuncs *gl = base->context->gl_vtable;
  if (!gst_video_info_from_caps(&g.info, out)) return FALSE;
  drop_slots(g, gl);
  const int w = GST_VIDEO_INFO_WIDTH(&g.info), h = GST_VIDEO_INFO_HEIGHT(&g.info);
  const bool colours = GST_VIDEO_INFO_FORMAT(&g.info) == GST_VIDEO_FORMAT_NV12;
  const int half = (w + 1) / 2, low = (h + 1) / 2;
  const size_t line = gpu_line(size_t(half) * 2), luma = line * gpu_lines(h), size = luma + (colours ? line * gpu_lines(low) : 0);
  g.stride[0] = g.stride[1] = int(line);
  g.offset[1] = luma;
  for (Slot &s : g.slot) {
    const int fd = cached_memory(size);
    if (fd >= 0) s.memory = gst_dmabuf_allocator_alloc_with_flags(g.allocator, fd, size, GST_FD_MEMORY_FLAG_KEEP_MAPPED);
    if (!s.memory || !s.plane[0].make(gl, fd, DRM_FORMAT_R8, w, h, line, 0) ||
        (colours && !s.plane[1].make(gl, fd, DRM_FORMAT_GR88, half, low, line, luma))) {
      drop_slots(g, gl);
      GST_ELEMENT_ERROR(base, RESOURCE, SETTINGS, (nullptr), ("no memory the GPU and the CPU can share"));
      return FALSE;
    }
  }
  return g.ready = true;
}

static GstFlowReturn grab_prepare(GstBaseTransform *base, GstBuffer *in, GstBuffer **out) {
  Grab &g = grab_of(base);
  g.now = std::find_if(std::begin(g.slot), std::end(g.slot), [](const Slot &s) { return s.memory && GST_MINI_OBJECT_REFCOUNT_VALUE(s.memory) == 1; });
  if (g.now == std::end(g.slot)) return GST_BASE_TRANSFORM_FLOW_DROPPED;    // the reader is late
  *out = gst_buffer_new();
  gst_buffer_append_memory(*out, gst_memory_ref(g.now->memory));
  gst_buffer_copy_into(*out, in, GstBufferCopyFlags(GST_BUFFER_COPY_FLAGS | GST_BUFFER_COPY_TIMESTAMPS), 0, gsize(-1));
  gst_buffer_add_video_meta_full(*out, GST_VIDEO_FRAME_FLAG_NONE, GST_VIDEO_INFO_FORMAT(&g.info), GST_VIDEO_INFO_WIDTH(&g.info),
                                 GST_VIDEO_INFO_HEIGHT(&g.info), GST_VIDEO_INFO_N_PLANES(&g.info), g.offset, g.stride);
  return GST_FLOW_OK;
}

static GstFlowReturn grab_transform(GstBaseTransform *base, GstBuffer *in, GstBuffer *) {
  Grab &g = grab_of(base);
  GstGLContext *context = GST_GL_BASE_FILTER(base)->context;
  GstMemory *memory = gst_buffer_peek_memory(in, 0);
  GstMapInfo map;
  if (!g.ready || !gst_is_gl_memory(memory) || !gst_memory_map(memory, &map, GstMapFlags(GST_MAP_READ | GST_MAP_GL))) return GST_FLOW_ERROR;
  if (GstGLSyncMeta *drawn = gst_buffer_get_gl_sync_meta(in)) gst_gl_sync_meta_wait(drawn, context);
  struct Job { Grab &g; GLuint picture; bool good; } job{g, *reinterpret_cast<GLuint *>(map.data), false};
  gst_gl_context_thread_add(context, [](GstGLContext *context, gpointer data) {
    Job &job = *static_cast<Job *>(data);
    const GstGLFuncs *gl = context->gl_vtable;
    while (gl->GetError()) {}
    gst_gl_shader_use(job.g.shader);
    gl->ActiveTexture(GL_TEXTURE0);
    gl->BindTexture(GL_TEXTURE_2D, job.picture);
    gst_gl_shader_set_uniform_1i(job.g.shader, "picture", 0);
    gl->BindVertexArray(job.g.points);
    for (int k = 0; k < 2 && job.g.now->plane[k].buffer; ++k) {
      gst_gl_shader_set_uniform_1i(job.g.shader, "colours", k);
      gl->BindFramebuffer(GL_FRAMEBUFFER, job.g.now->plane[k].buffer);
      gl->Viewport(0, 0, k ? (GST_VIDEO_INFO_WIDTH(&job.g.info) + 1) / 2 : GST_VIDEO_INFO_WIDTH(&job.g.info),
                   k ? (GST_VIDEO_INFO_HEIGHT(&job.g.info) + 1) / 2 : GST_VIDEO_INFO_HEIGHT(&job.g.info));
      gl->DrawArrays(GL_TRIANGLES, 0, 3);
    }
    gl->BindVertexArray(0);
    gl->BindFramebuffer(GL_FRAMEBUFFER, 0);
    gl->BindTexture(GL_TEXTURE_2D, 0);
    gst_gl_context_clear_shader(context);
    job.good = !gl->GetError();
    gl->Flush();    // the reader waits for the GPU at the memory
  }, &job);
  gst_memory_unmap(memory, &map);
  return job.good ? GST_FLOW_OK : GST_FLOW_ERROR;
}

static GstCaps *grab_caps(GstBaseTransform *base, GstPadDirection direction, GstCaps *caps, GstCaps *filter) {
  GstCaps *made = gst_caps_new_empty();
  for (guint i = 0; i < gst_caps_get_size(caps); ++i) {
    GstStructure *c = gst_structure_new_empty("video/x-raw");
    if (const GValue *rate = gst_structure_get_value(gst_caps_get_structure(caps, i), "framerate")) gst_structure_set_value(c, "framerate", rate);
    gst_caps_append_structure(made, c);
  }
  if (direction == GST_PAD_SRC) gst_caps_set_features_simple(made, gst_caps_features_new(GST_CAPS_FEATURE_MEMORY_GL_MEMORY, nullptr));
  GstCaps *template_caps = gst_pad_get_pad_template_caps(direction == GST_PAD_SINK ? GST_BASE_TRANSFORM_SRC_PAD(base) : GST_BASE_TRANSFORM_SINK_PAD(base));
  for (GstCaps *with : {template_caps, filter ? gst_caps_ref(filter) : nullptr}) {
    if (!with) continue;
    GstCaps *both = gst_caps_intersect_full(with, made, GST_CAPS_INTERSECT_FIRST);
    gst_caps_unref(made);
    gst_caps_unref(with);
    made = both;
  }
  return made;
}

// The size of the input on its side, unless another is asked for.
static GstCaps *grab_fixate(GstBaseTransform *, GstPadDirection direction, GstCaps *caps, GstCaps *other) {
  int w = 0, h = 0;
  const GstStructure *from = gst_caps_get_structure(caps, 0);
  if (direction == GST_PAD_SINK && gst_structure_get(from, "width", G_TYPE_INT, &w, "height", G_TYPE_INT, &h, nullptr)) {
    other = gst_caps_make_writable(gst_caps_truncate(other));
    gst_structure_fixate_field_nearest_int(gst_caps_get_structure(other, 0), "width", h);
    gst_structure_fixate_field_nearest_int(gst_caps_get_structure(other, 0), "height", w);
  }
  return gst_caps_fixate(other);
}

static void grab_finalize(GObject *object) {
  Grab *g = &grab_of(object);
  gst_clear_object(&g->allocator);
  delete g;
  G_OBJECT_CLASS(gst_sunfish_grab_parent_class)->finalize(object);
}

static void gst_sunfish_grab_init(GstSunfishGrab *self) {
  self->g = new Grab;
  self->g->allocator = gst_dmabuf_allocator_new();
}

static void gst_sunfish_grab_class_init(GstSunfishGrabClass *klass) {
  G_OBJECT_CLASS(klass)->finalize = grab_finalize;
  GstBaseTransformClass *transform = GST_BASE_TRANSFORM_CLASS(klass);
  transform->transform_caps = grab_caps;
  transform->fixate_caps = grab_fixate;
  transform->prepare_output_buffer = grab_prepare;
  transform->transform = grab_transform;
  GstGLBaseFilterClass *base = GST_GL_BASE_FILTER_CLASS(klass);
  base->supported_gl_api = GST_GL_API_GLES2;
  base->gl_start = grab_gl_start;
  base->gl_stop = grab_gl_stop;
  base->gl_set_caps = grab_gl_set_caps;
  for (auto [name, direction, text] : {std::tuple{"sink", GST_PAD_SINK, "video/x-raw(memory:GLMemory),format=RGBA,texture-target=2D,width=[1,2147483647],height=[1,2147483647]"},
                                       {"src", GST_PAD_SRC, "video/x-raw,format={NV12,GRAY8},colorimetry=1:4:0:0,pixel-aspect-ratio=1/1,width=[1,2147483647],height=[1,2147483647]"}}) {
    GstCaps *caps = gst_caps_from_string(text);
    gst_element_class_add_pad_template(GST_ELEMENT_CLASS(klass), gst_pad_template_new(name, direction, GST_PAD_ALWAYS, caps));
    gst_caps_unref(caps);
  }
  gst_element_class_set_static_metadata(GST_ELEMENT_CLASS(klass), "Pixel 4a upright grab", "Filter/Converter/Video", "A GL picture for the CPU, upright", "local");
}

gboolean register_grab(GstPlugin *plugin);
gboolean register_grab(GstPlugin *plugin) { return gst_element_register(plugin, "sunfishgrab", GST_RANK_NONE, gst_sunfish_grab_get_type()); }
