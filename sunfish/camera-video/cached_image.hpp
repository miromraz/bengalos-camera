// SPDX-License-Identifier: GPL-3.0-or-later
// Pictures the GPU draws into cached_memory.
#pragma once
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <drm/drm_fourcc.h>
#include <gst/gl/gl.h>
#include <gst/gl/gstglfuncs.h>

#include "cached_memory.hpp"

// A texture and framebuffer in such memory. On the GL thread.
struct CachedImage {
  EGLImageKHR image = EGL_NO_IMAGE_KHR;
  GLuint texture = 0, buffer = 0;

  bool make(const GstGLFuncs *gl, int fd, uint32_t fourcc, int w, int h, size_t line, size_t offset) {
    const auto create = PFNEGLCREATEIMAGEKHRPROC(eglGetProcAddress("eglCreateImageKHR"));
    const auto use = PFNGLEGLIMAGETARGETTEXTURE2DOESPROC(eglGetProcAddress("glEGLImageTargetTexture2DOES"));
    if (!create || !use || eglGetCurrentDisplay() == EGL_NO_DISPLAY) return false;
    const EGLint what[] = {EGL_WIDTH, w, EGL_HEIGHT, h, EGL_LINUX_DRM_FOURCC_EXT, EGLint(fourcc), EGL_DMA_BUF_PLANE0_FD_EXT, fd,
                           EGL_DMA_BUF_PLANE0_OFFSET_EXT, EGLint(offset), EGL_DMA_BUF_PLANE0_PITCH_EXT, EGLint(line), EGL_NONE};
    image = create(eglGetCurrentDisplay(), EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, what);
    if (image == EGL_NO_IMAGE_KHR) {
      GST_WARNING("no image of a dma-buf: EGL %#x", eglGetError());
      return false;
    }
    gl->GenTextures(1, &texture);
    gl->BindTexture(GL_TEXTURE_2D, texture);
    use(GL_TEXTURE_2D, image);
    gl->BindTexture(GL_TEXTURE_2D, 0);
    return frame(gl);
  }
  bool frame(const GstGLFuncs *gl) {
    gl->GenFramebuffers(1, &buffer);
    gl->BindFramebuffer(GL_FRAMEBUFFER, buffer);
    gl->FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);
    const GLenum status = gl->CheckFramebufferStatus(GL_FRAMEBUFFER), error = gl->GetError();
    gl->BindFramebuffer(GL_FRAMEBUFFER, 0);
    if (status != GL_FRAMEBUFFER_COMPLETE || error) GST_WARNING("no framebuffer: %#x, error %#x", status, error);
    return status == GL_FRAMEBUFFER_COMPLETE && !error;
  }
  void drop(const GstGLFuncs *gl) {
    if (buffer) gl->DeleteFramebuffers(1, &buffer);
    if (texture) gl->DeleteTextures(1, &texture);
    if (image != EGL_NO_IMAGE_KHR) PFNEGLDESTROYIMAGEKHRPROC(eglGetProcAddress("eglDestroyImageKHR"))(eglGetCurrentDisplay(), image);
    *this = {};
  }
};
