/*
 * mfhelper: the stock multi-frame libraries behind a socket (standard input), for libcamera's photo path.
 * One connection is one photo. Unit: a52q-mf@.service, client: libcamera camss_multiframe.cpp. Build: build.sh.
 *
 * Every request is a struct mf_request with its buffers as SCM_RIGHTS, every answer a struct mf_reply.
 *   N  start a night merge of count frames        F  add a frame (raw)      E  merge into the raw of this request
 *   I  experimental ideal RAW Night, same F/E sequence, tightly packed 16-bit words, black 0
 *   R  register_mf(first buffer, second buffer), luma of width x height at the start of each
 *   H  HDR merge of count pictures (their EVs in ev, the first is the reference) into the last buffer; kind is
 *      stock's type >> 4: 6 = MFHDR, 10 = low-light HDR
 * N uses 10-bit GRBG, MIPI packed. Pictures are NV12, chroma after stride * height bytes of luma.
 * The end of the connection ends the process at any point.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <linux/dma-buf.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "stocklibs.h"

#define MAX_FDS 5	/* of one request */

struct mf_request {
	uint32_t op, count, width, height, stride;
	float shutter, iso, wb_r, wb_b;
	uint32_t lux, kind;
	float ev[4];
	uint32_t reserved;
};
struct mf_reply {
	int32_t status;
	uint32_t ms, confidence;
	int32_t crop[4];
	float matrix[9];
};
_Static_assert(sizeof(struct mf_request) == 64 && sizeof(struct mf_reply) == 64, "protocol");

static void die(const char *what)
{
	fprintf(stderr, "mfhelper: %s\n", what);
	_exit(1);
}

static void *sym(void *lib, const char *name)
{
	void *p = lib ? dlsym(lib, name) : NULL;

	if (!p)
		die(dlerror());
	return p;
}

/* After a reply the client closes immediately. Only abort a library call,
 * never race the main thread deciding whether the stream ended normally. */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t started = PTHREAD_COND_INITIALIZER;
static int busy;

static void processing(int active)
{
	pthread_mutex_lock(&lock);
	busy = active;
	if (busy)
		pthread_cond_signal(&started);
	pthread_mutex_unlock(&lock);
}

static void *watch(void *arg)
{
	struct pollfd p = { .events = POLLRDHUP };

	(void)arg;
	while (poll(&p, 1, -1) < 0 && errno == EINTR)
		;
	if (!(p.revents & (POLLRDHUP | POLLHUP)))
		die("poll");
	pthread_mutex_lock(&lock);
	while (!busy)
		pthread_cond_wait(&started, &lock);
	_exit(1);
}

struct buffer { uint8_t *mem; size_t size; int fd; };

static void sync_dma(const struct buffer *b, uint64_t flags)
{
	struct dma_buf_sync s = { flags };

	ioctl(b->fd, DMA_BUF_IOCTL_SYNC, &s);	/* shared memory has no such call */
}

static struct buffer map(int fd, size_t size, int prot, int flags)
{
	struct buffer b = { NULL, size, fd };

	if (fd < 0 || lseek(fd, 0, SEEK_END) < (off_t)size)
		die("buffer missing or too small");
	b.mem = mmap(NULL, size, prot, flags, fd, 0);
	if (b.mem == MAP_FAILED)
		die("cannot map a buffer");
	return b;
}

static void unmap(struct buffer *b)
{
	munmap(b->mem, b->size);
	close(b->fd);
}

static void unpack(const uint8_t *in, uint16_t *out, uint32_t w, uint32_t h, uint32_t stride)
{
	uint8_t line[w * 5 / 4];

	for (uint32_t y = 0; y < h; y++, in += stride) {
		/* The source can be uncached: one copy per line. */
		memcpy(line, in, sizeof(line));
		for (const uint8_t *p = line; p < line + sizeof(line); p += 5, out += 4)
			for (int i = 0; i < 4; i++)
				out[i] = p[i] << 2 | (p[4] >> 2 * i & 3);
	}
}

static void pack(const uint16_t *in, uint8_t *out, uint32_t w, uint32_t h, uint32_t stride)
{
	uint8_t line[w * 5 / 4];

	for (uint32_t y = 0; y < h; y++, out += stride) {
		for (uint8_t *p = line; p < line + sizeof(line); p += 5, in += 4) {
			uint16_t v[4];

			for (int i = 0; i < 4; i++) {
				v[i] = in[i] > 1023 ? 1023 : in[i];
				p[i] = v[i] >> 2;
			}
			p[4] = (v[0] & 3) | (v[1] & 3) << 2 | (v[2] & 3) << 4 | (v[3] & 3) << 6;
		}
		memcpy(out, line, sizeof(line));
	}
}

static long go_on(void)		/* called with (long progress, long, void *user) */
{
	return 0;		/* non-zero cancels */
}

static struct {
	void *lib, *h;
	struct mf_request rq;
	struct sn_images in, out;
	struct sn_raw raw;
	uint16_t *frame, *result;
	int32_t crop[4];
	pthread_t worker;
} sn;

static long night_begin(const struct mf_request *rq)
{
	size_t size = (size_t)rq->width * rq->height * 2;
	long r;

	/* With fewer than 5 frames the library's thread waits forever. */
	if (rq->op == 'I' && (rq->width != 4624 || rq->height != 3468 ||
			      rq->stride != rq->width * 2 || rq->count != 12))
		die("bad ideal RAW layout");
	if (sn.lib || rq->count < 5 || rq->count > 20)
		die("bad night request");
	sn.lib = dlopen("libarcsoft_super_night_raw.so", RTLD_NOW);
	long (*init)(int, void **) = sym(sn.lib, "ARC_SN_Init");
	long (*pre)(void *, int) = sym(sn.lib, "ARC_SN_PreProcess");
	long (*process)(void *, struct sn_images *, void *, int, int32_t *, void *, void *,
			pthread_t *) = sym(sn.lib, "ARC_SN_Process");

	sn.rq = *rq;
	sn.frame = malloc(size);
	sn.result = calloc(1, size);
	if (!sn.frame || !sn.result)
		die("no memory");
	sn.raw = (struct sn_raw){ .type = SN_GRBG, .white = { 1023, 1023, 1023, 1023 },
				  .black = { 64, 64, 64, 64 }, .wb = { rq->wb_r, 1, 1, rq->wb_b },
				  .shutter = rq->shutter, .sensor_gain = rq->iso, .isp_gain = 1,
				  .lux = rq->lux, .drc_gain = 1 };
	if (rq->op == 'I')
		memset(sn.raw.black, 0, sizeof(sn.raw.black));
	r = init(0x501, &sn.h);		/* the main camera */
	if (r)
		return r;
	r = pre(sn.h, 0x20);
	if (r)
		return r;
	sn.in.state = sn.out.state = 1;	/* hand-held; 2 = tripod */
	sn.in.count = rq->count;
	sn.out.count = 1;
	sn.in.img[0] = (struct asvl){ .format = SN_GRBG, .width = rq->width, .height = rq->height,
				      .plane = { (uint8_t *)sn.frame }, .pitch = { 2 * rq->width } };
	sn.out.img[0] = sn.in.img[0];
	sn.out.img[0].plane[0] = (uint8_t *)sn.result;
	return process(sn.h, &sn.out, NULL, 0, sn.crop, go_on, NULL, &sn.worker);
}

/* A52 little-endian GRBG10 in 16-bit words. Never infer it from stride. */
static void check_ideal(const uint16_t *pixels, size_t size)
{
	uint16_t bits = 0;

	for (size_t i = 0; i < size / sizeof(*pixels); i++)
		bits |= pixels[i];
	if (bits > 1023)
		die("ideal RAW outside 10-bit range");
}

static long night_add(int fd)
{
	long (*add)(void *, struct sn_raw *, struct sn_images *, struct sn_faces *) =
		sym(sn.lib, "ARC_SN_AddOneInputInfo");
	struct sn_faces faces = { 0 };
	struct buffer b = map(fd, (size_t)sn.rq.stride * sn.rq.height, PROT_READ, MAP_SHARED);
	long r;

	sync_dma(&b, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
	if (sn.rq.op == 'I')
		memcpy(sn.frame, b.mem, b.size);
	else
		unpack(b.mem, sn.frame, sn.rq.width, sn.rq.height, sn.rq.stride);
	sync_dma(&b, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
	unmap(&b);
	if (sn.rq.op == 'I')
		check_ideal(sn.frame, b.size);
	/* The library copies the frame (checked: README.md, section 6). */
	r = add(sn.h, &sn.raw, &sn.in, &faces);
	if (!r)
		sn.in.index++;
	return r;
}

static long night_end(int fd, struct mf_reply *rp)
{
	long (*finish)(void *) = sym(sn.lib, "ARC_SN_AddInputFrameFinish");
	struct buffer b = map(fd, (size_t)sn.rq.stride * sn.rq.height, PROT_READ | PROT_WRITE, MAP_SHARED);
	long r, *code = NULL;

	r = finish(sn.h);
	if (r)
		return r;
	pthread_join(sn.worker, (void **)&code);
	r = code ? *code : -1;
	memcpy(rp->crop, sn.crop, sizeof(rp->crop));
	if (r)
		return r;
	if (sn.rq.op == 'I')
		check_ideal(sn.result, b.size);
	sync_dma(&b, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
	if (sn.rq.op == 'I')
		memcpy(b.mem, sn.result, b.size);
	else
		pack(sn.result, b.mem, sn.rq.width, sn.rq.height, sn.rq.stride);
	sync_dma(&b, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
	unmap(&b);
	return 0;
}

static long align(const struct mf_request *rq, const int *fds, struct mf_reply *rp)
{
	static int (*register_mf)(void *, void *, void *, float *, uint32_t *);
	size_t size = (size_t)rq->stride * rq->height;
	struct reg_param prm = { { 0 }, rq->width / 2, rq->height / 2, 1.0, 1.0 };
	struct buffer b[2];
	struct reg_image img[2];
	long r;

	if (!register_mf)
		register_mf = sym(dlopen("libswregistrationalgo.so", RTLD_NOW), "register_mf");
	for (int i = 0; i < 2; i++) {
		b[i] = map(fds[i], size, PROT_READ, MAP_SHARED);
		sync_dma(&b[i], DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
		img[i] = (struct reg_image){ b[i].mem, rq->width, rq->height, rq->stride, 8, { 0 } };
	}
	r = register_mf(&img[0], &img[1], &prm, rp->matrix, &rp->confidence);
	for (int i = 0; i < 2; i++) {
		sync_dma(&b[i], DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
		unmap(&b[i]);
	}
	return r;
}

static long mfhdr(struct hdr_input *in, struct asvl *out)
{
	void *lib = dlopen("libhigh_dynamic_range.arcsoft.so", RTLD_NOW), *h = NULL;
	long (*init)(void **, int) = sym(lib, "ARC_HDR_Init");
	long (*def)(void *, struct hdr_param *) = sym(lib, "ARC_HDR_GetDefaultParam");
	long (*pre)(void *, struct hdr_input *, int) = sym(lib, "ARC_HDR_PreProcess");
	long (*process)(void *, struct hdr_param *, void *, struct asvl *) = sym(lib, "ARC_HDR_Process");
	struct hdr_param prm = { 0 };
	long r = init(&h, 0);		/* the main camera */

	if (!r)
		r = def(h, &prm);
	for (int i = 0; !r && i < in->num; i++)
		r = pre(h, in, i);
	if (!r)
		r = process(h, &prm, NULL, out);
	return r >= 0x19 && r <= 0x1b ? 0 : r;	/* success for the app, too */
}

static long llhdr(struct hdr_input *in, const float *ev, int iso, struct asvl *out)
{
	void *lib = dlopen("liblow_light_hdr.arcsoft.so", RTLD_NOW), *h = NULL;
	long (*init)(void **) = sym(lib, "ARC_LLHDR_Init");
	long (*def)(struct ll_param *, int, int) = sym(lib, "ARC_LLHDR_GetDefaultParam");
	void (*drc)(float, void *) = sym(lib, "ARC_LLHDR_SetDRCGain");
	void (*isp)(float, void *) = sym(lib, "ARC_LLHDR_SetISPGain");
	void (*setev)(float, void *) = sym(lib, "ARC_LLHDR_SetEVValue");
	void (*ori)(void *, int) = sym(lib, "ARC_LLHDR_SetImgOri");
	long (*process)(void *, struct ll_input *, struct ll_face *, struct asvl *, int *,
			struct ll_param *, int, int) = sym(lib, "ARC_LLHDR_Process");
	struct ll_input input = { .num = in->num };
	struct ll_param prm = { 0 };
	struct ll_face face = { 0 };
	long r = init(&h);

	if (!r)
		r = def(&prm, iso, 0);
	if (r)
		return r;
	drc(1, h);
	isp(1, h);
	setev(ev[0], h);
	ori(h, 0);
	/*
	 * The library gives up after { 1, 2000 } ms at 0x50: it returns 24 and the reference
	 * picture. Emulation is slower than that.
	 */
	if (getenv("MF_NO_LIMIT"))
		((int64_t *)h)[10] = 0;
	for (int i = 0; i < in->num; i++) {
		input.img[i] = &in->img[i];
		input.ev[i] = ev[i] - ev[0];
	}
	return process(h, &input, &face, out, NULL, &prm, iso, 0);
}

/*
 * The libraries get the app's NV21. Given NV12 as such (0x801), low-light HDR has the same result, but
 * MFHDR returns 0 with a picture half as bright (README.md, section 4).
 */
static void swap_chroma(const struct asvl *a)
{
	uint16_t *p = (uint16_t *)a->plane[1];

	for (size_t i = 0, n = (size_t)a->pitch[1] * a->height / 4; i < n; i++)
		p[i] = p[i] << 8 | p[i] >> 8;
}

static long hdr(const struct mf_request *rq, const int *fds)
{
	size_t luma = (size_t)rq->stride * rq->height;
	struct hdr_input in = { .num = rq->count };
	struct asvl out;
	long r;

	if (rq->count < 3 || rq->count >= MAX_FDS || rq->height & 1 || (rq->kind != 6 && rq->kind != 10))
		die("bad HDR request");
	for (unsigned int i = 0; i <= rq->count; i++) {
		struct asvl *a = i < rq->count ? &in.img[i] : &out;
		/* Low-light HDR writes to its inputs, too. The end of the process unmaps all. */
		struct buffer b = map(fds[i], luma * 3 / 2, PROT_READ | PROT_WRITE, a == &out ? MAP_SHARED : MAP_PRIVATE);

		*a = (struct asvl){ .format = 0x802, .width = rq->width, .height = rq->height,
				    .plane = { b.mem, b.mem + luma }, .pitch = { rq->stride, rq->stride } };
		if (a != &out)
			swap_chroma(a);
	}
	r = rq->kind == 6 ? mfhdr(&in, &out) : llhdr(&in, rq->ev, rq->iso, &out);
	if (!r)
		swap_chroma(&out);
	return r;
}

static int receive(struct mf_request *rq, int *fds)
{
	char control[CMSG_SPACE(MAX_FDS * sizeof(int))];
	struct iovec iov = { rq, sizeof(*rq) };
	struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = control,
			    .msg_controllen = sizeof(control) };
	ssize_t n;

	memset(fds, -1, MAX_FDS * sizeof(int));
	do
		n = recvmsg(0, &m, MSG_WAITALL | MSG_CMSG_CLOEXEC);
	while (n < 0 && errno == EINTR);
	if (!n && !sn.lib)
		return 0;
	if (n != sizeof(*rq) || (m.msg_flags & MSG_CTRUNC))
		die("incomplete request");
	for (struct cmsghdr *c = CMSG_FIRSTHDR(&m); c; c = CMSG_NXTHDR(&m, c))
		if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS)
			memcpy(fds, CMSG_DATA(c), c->cmsg_len - CMSG_LEN(0));
	return 1;
}

int main(void)
{
	struct mf_request rq;
	pthread_t t;
	int fds[MAX_FDS];
	int watching = 0;

	while (receive(&rq, fds)) {
		struct mf_reply rp = { 0 };
		struct timespec a, b;

		if (rq.width < 64 || rq.width > 9248 || rq.width & 3 || rq.height < 64 || rq.height > 6936 ||
		    rq.stride > 32768 || rq.stride < (rq.op == 'R' || rq.op == 'H' ? rq.width : rq.width * 5 / 4) ||
		    ((rq.op == 'F' || rq.op == 'E') && !sn.lib))
			die("bad request");
		if (sn.lib && ((rq.op != 'F' && rq.op != 'E') || rq.width != sn.rq.width ||
			       rq.height != sn.rq.height || rq.stride != sn.rq.stride ||
			       (rq.op == 'F' ? sn.in.index >= sn.in.count : sn.in.index != sn.in.count)))
			die("inconsistent night sequence");
		if (!watching) {
			if (pthread_create(&t, NULL, watch, NULL))
				die("no thread");
			watching = 1;
		}
		processing(1);
		clock_gettime(CLOCK_MONOTONIC, &a);
		rp.status = (rq.op == 'N' || rq.op == 'I') ? night_begin(&rq) : rq.op == 'F' ? night_add(fds[0]) :
			    rq.op == 'E' ? night_end(fds[0], &rp) : rq.op == 'R' ? align(&rq, fds, &rp) :
			    rq.op == 'H' ? hdr(&rq, fds) : -1;
		clock_gettime(CLOCK_MONOTONIC, &b);
		processing(0);
		rp.ms = (b.tv_sec - a.tv_sec) * 1000 + (b.tv_nsec - a.tv_nsec) / 1000000;
		if (send(0, &rp, sizeof(rp), MSG_NOSIGNAL) != sizeof(rp))
			_exit(1);
		/* The library's own clean-up frees what the end of the process frees too. */
		if (sn.lib && rp.status)
			_exit(1);
		if (rq.op == 'E' || rq.op == 'H')
			_exit(0);
	}
	_exit(0);
}
