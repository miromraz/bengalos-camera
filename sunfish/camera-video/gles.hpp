// SPDX-License-Identifier: GPL-2.0-or-later
// Off-screen GLES 3 warp of NV12.  Input: system memory or dmabuf planes.
// Output: tightly packed NV12 (stride = width) in system memory or a dmabuf.
#pragma once
#include <memory>
#include <string>

#include "eis.hpp"

namespace eis {

class Gles {
 public:
  Gles();
  ~Gles();
  // out_w must be a multiple of 4 and out_h even.  render_node: nullptr uses
  // Mesa's surfaceless display, otherwise GBM on that node.  slots = number of
  // input frames kept.
  bool init(int in_w, int in_h, int out_w, int out_h, int slots, const char* render_node, std::string* err);
  bool upload(int slot, const Nv12& frame, std::string* err);
  // The buffer may be reused only after the next warp() or finish().
  bool uploadDmabuf(int slot, int fd, int y_offset, int y_stride, int uv_offset, int uv_stride,
                    std::string* err);
  // A picture the GPU writes in memory of the caller, a dma-buf: tightly packed
  // NV12 as well, so out_w must be a multiple of 64 (the GPU's lines), and
  // targetSize() long.  Its number, or -1.  The caller keeps the descriptor.
  int addTarget(int fd, std::string* err);
  size_t targetSize() const;
  // Into the target, done when it returns; or into nv12 by glReadPixels, slow
  // where GL's memory is not cached for the CPU.
  bool warp(int slot, const Mesh& mesh, int target, uint8_t* nv12, std::string* err);
  void finish();
  std::string renderer() const;

  struct Impl;  // defined in gles.cpp

 private:
  std::unique_ptr<Impl> impl_;
};

}  // namespace eis
