// SPDX-License-Identifier: GPL-3.0-or-later
// Memory for pictures the GPU draws and the CPU reads. GL's own buffers are not cached by the CPU on this phone, 50 MB/s;
// memory of our own, as a dma-buf from /dev/udmabuf like the camera's, is. Include GStreamer first, for GST_WARNING.
#pragma once
#include <errno.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/udmabuf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

// The GPU takes lines of a multiple of 64 bytes, and counts their number up to a multiple of 16.
constexpr size_t kGpuLine = 64;
inline size_t gpu_line(size_t bytes) { return (bytes + kGpuLine - 1) / kGpuLine * kGpuLine; }
inline size_t gpu_lines(size_t h) { return (h + 15) / 16 * 16; }

// A dma-buf of whole pages, -1 without.
inline int cached_memory(size_t size) {
  const size_t page = size_t(sysconf(_SC_PAGESIZE));
  size = (size + page - 1) / page * page;
  const int device = open("/dev/udmabuf", O_RDWR | O_CLOEXEC);
  if (device < 0) {
    GST_WARNING("/dev/udmabuf: %s", g_strerror(errno));
    return -1;
  }
  int made = -1;
  const int memory = memfd_create("sunfishlive", MFD_ALLOW_SEALING | MFD_CLOEXEC);
  if (memory >= 0 && !ftruncate(memory, off_t(size)) && !fcntl(memory, F_ADD_SEALS, F_SEAL_SHRINK)) {
    udmabuf_create create{};
    create.memfd = __u32(memory);
    create.flags = UDMABUF_FLAGS_CLOEXEC;
    create.size = size;
    made = ioctl(device, UDMABUF_CREATE, &create);
  }
  if (memory >= 0) close(memory);
  close(device);
  return made;
}

// Before (start) and after the CPU reads; the first waits for the GPU.
inline void cached_read(int fd, bool start) {
  dma_buf_sync sync{__u64(DMA_BUF_SYNC_READ | (start ? DMA_BUF_SYNC_START : DMA_BUF_SYNC_END))};
  while (ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) && (errno == EINTR || errno == EAGAIN)) {}
}
