/*
 * mfmerge: run the stock ArcSoft HDR merges of the Samsung camera app on NV21 files.
 *
 *   mfmerge mfhdr W H OUT IN.nv21...              3..5 frames
 *   mfmerge llhdr W H OUT ISO IN.nv21:EV...       2..8 frames
 *   mfmerge night W H OUT.raw ISO SHUTTER_S LUX WB_R WB_B IN.raw...   5..20 frames, night mode
 *   mfmerge reg W H REF.y CUR.y                   Qualcomm's MFNR alignment, 8-bit luma
 *
 * Frames: tightly packed NV21, W x H. EV relative to the first frame, darker = negative
 * (the app's samsung.android.sensor.captureEv / 256 grows the other way; it passes ev0 - evi).
 * The calls, their order and every argument follow libnode-jni.so
 * (mfhdr::arcsoft::v1 and llhdr::arcsoft::v1), see README.md. Build: build.sh.
 * night: 10-bit GRBG in 16-bit words, black level 64, rows of 2 * W bytes; the output has the same
 * layout. It follows libsuper_night_interface.so.
 * reg follows SWRegistrationNodeProcRequest of com.qti.node.swregistration.so.
 * Prints one line per library call; exit status 0 only if the merge succeeded.
 */
#include <dlfcn.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include "stocklibs.h"

static void die(const char *what) { fprintf(stderr, "mfmerge: %s\n", what); exit(2); }

static void *sym(void *lib, const char *name)
{
	void *p = dlsym(lib, name);

	if (!p)
		die(dlerror());
	return p;
}

static struct asvl frame(const char *path, int w, int h)
{
	size_t size = (size_t)w * h * 3 / 2;
	struct asvl f = { .format = 0x802, .width = w, .height = h, .pitch = { w, w } };
	uint8_t *p = NULL;
	FILE *in;

	if (posix_memalign((void **)&p, 4096, size))
		die("no memory");
	memset(p, 0, size);
	if (path) {
		in = fopen(path, "rb");
		if (!in || fread(p, 1, size, in) != size || fgetc(in) != EOF)
			die(path);
		fclose(in);
	}
	f.plane[0] = p;
	f.plane[1] = p + (size_t)w * h;
	return f;
}

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

static long mfhdr(int w, int h, struct asvl *out, char **in, int n)
{
	void *l = dlopen("libhigh_dynamic_range.arcsoft.so", RTLD_NOW), *hd = NULL;
	struct hdr_input input = { .num = n };
	struct hdr_param prm = { 0 };
	double t;
	long r;

	if (!l)
		die(dlerror());
	long (*init)(void **, int) = sym(l, "ARC_HDR_Init");
	long (*def)(void *, struct hdr_param *) = sym(l, "ARC_HDR_GetDefaultParam");
	long (*pre)(void *, struct hdr_input *, int) = sym(l, "ARC_HDR_PreProcess");
	long (*process)(void *, struct hdr_param *, void *, struct asvl *) = sym(l, "ARC_HDR_Process");
	long (*uninit)(void **) = sym(l, "ARC_HDR_Uninit");

	r = init(&hd, 0);	/* 0 = main camera; 0x500 / 0x400 for camera 50 / 52 */
	printf("Init %ld\n", r);
	if (r)
		return r;
	r = def(hd, &prm);
	printf("GetDefaultParam %ld: tone %d brightness %d saturation %d\n", r, prm.tone,
	       prm.brightness, prm.saturation);
	for (int i = 0; i < n; i++) {
		input.img[i] = frame(in[i], w, h);
		t = now();
		r = pre(hd, &input, i);
		printf("PreProcess[%d] %ld (%.2f s)\n", i, r, now() - t);
	}
	t = now();
	r = process(hd, &prm, NULL, out);
	printf("Process %ld (%.2f s)\n", r, now() - t);
	printf("Uninit %ld\n", uninit(&hd));
	/* the app also takes 0x19..0x1b as success */
	return r >= 0x19 && r <= 0x1b ? 0 : r;
}

static long go_on(void)		/* called with (long progress, long, void *user) */
{
	return 0;		/* non-zero cancels */
}

static void *load(const char *name, size_t size)
{
	void *p = calloc(1, size);
	FILE *f = name ? fopen(name, "rb") : NULL;

	if (!p || (name && (!f || fread(p, 1, size, f) != size)))
		die(name ? name : "no memory");
	if (f)
		fclose(f);
	return p;
}

static long night(int w, int h, uint8_t **result, char **a, int n)
{
	void *l = dlopen("libarcsoft_super_night_raw.so", RTLD_NOW), *hd = NULL;
	static struct sn_images in, out;
	struct sn_raw raw = { .type = SN_GRBG, .white = { 1023, 1023, 1023, 1023 }, .black = { 64, 64, 64, 64 },
			      .wb = { atof(a[3]), 1, 1, atof(a[4]) }, .shutter = atof(a[1]),
			      .sensor_gain = atof(a[0]) /* ISO */, .isp_gain = 1, .lux = atoi(a[2]), .drc_gain = 1 };
	struct sn_faces faces = { 0 };
	int32_t rect[4] = { 0 };
	pthread_t worker = 0;
	long r, *code = NULL;
	double t;

	if (!l)
		die(dlerror());
	long (*init)(int, void **) = sym(l, "ARC_SN_Init");
	long (*pre)(void *, int) = sym(l, "ARC_SN_PreProcess");
	long (*process)(void *, struct sn_images *, void *, int, int32_t *, void *, void *,
			pthread_t *) = sym(l, "ARC_SN_Process");
	long (*add)(void *, struct sn_raw *, struct sn_images *, struct sn_faces *) =
		sym(l, "ARC_SN_AddOneInputInfo");
	long (*finish)(void *) = sym(l, "ARC_SN_AddInputFrameFinish");
	long (*post)(void *) = sym(l, "ARC_SN_PostProcess");
	long (*uninit)(void **) = sym(l, "ARC_SN_Uninit");

	a += 5;
	n -= 5;
	r = init(0x501, &hd);
	printf("Init %ld\n", r);
	if (r)
		return r;
	printf("PreProcess %ld\n", pre(hd, 0x20));
	in.state = out.state = 1;	/* hand-held; 2 = tripod */
	out.count = 1;
	in.count = n;
	in.img[0] = (struct asvl){ .format = SN_GRBG, .width = w, .height = h, .pitch = { 2 * w } };
	out.img[0] = in.img[0];
	out.img[0].plane[0] = *result = load(NULL, (size_t)w * h * 2);
	t = now();
	r = process(hd, &out, NULL, 0, rect, go_on, NULL, &worker);
	printf("Process started %ld\n", r);
	if (r)
		return r;
	for (int i = 0; i < n; i++) {
		in.index = i;
		in.img[0].plane[0] = load(a[i], (size_t)w * h * 2);
		r = add(hd, &raw, &in, &faces);
		printf("AddOneInputInfo[%d] %ld\n", i, r);
	}
	printf("AddInputFrameFinish %ld\n", finish(hd));
	pthread_join(worker, (void **)&code);
	r = code ? *code : -1;
	printf("result %ld (%.2f s), valid area %d,%d..%d,%d\n", r, now() - t, rect[0], rect[1], rect[2], rect[3]);
	printf("PostProcess %ld\n", post(hd));
	printf("Uninit %ld\n", uninit(&hd));
	return r;
}

static long llhdr(int w, int h, struct asvl *out, int iso, char **in, int n)
{
	void *l = dlopen("liblow_light_hdr.arcsoft.so", RTLD_NOW), *hd = NULL;
	struct ll_input input = { .num = n };
	struct ll_param prm = { 0 };
	struct ll_face face = { 0 };
	struct asvl img[8];
	float ev[8] = { 0 };
	double t;
	long r;

	if (!l)
		die(dlerror());
	long (*init)(void **) = sym(l, "ARC_LLHDR_Init");
	long (*def)(struct ll_param *, int, int) = sym(l, "ARC_LLHDR_GetDefaultParam");
	void (*drc)(float, void *) = sym(l, "ARC_LLHDR_SetDRCGain");
	void (*isp)(float, void *) = sym(l, "ARC_LLHDR_SetISPGain");
	void (*setev)(float, void *) = sym(l, "ARC_LLHDR_SetEVValue");
	void (*ori)(void *, int) = sym(l, "ARC_LLHDR_SetImgOri");
	long (*process)(void *, struct ll_input *, struct ll_face *, struct asvl *, int *,
			struct ll_param *, int, int) = sym(l, "ARC_LLHDR_Process");
	long (*uninit)(void **) = sym(l, "ARC_LLHDR_Uninit");

	r = init(&hd);
	printf("Init %ld\n", r);
	if (r)
		return r;
	for (int i = 0; i < n; i++) {
		char *c = strrchr(in[i], ':');

		if (!c)
			die("llhdr frames are FILE:EV");
		*c = 0;
		ev[i] = atof(c + 1);
		img[i] = frame(in[i], w, h);
	}
	r = def(&prm, iso, 0);
	printf("GetDefaultParam %ld: intensity %d light %d saturation %d sharpen %d fd %lld\n", r,
	       prm.v[0], prm.v[1], prm.v[2], prm.v[3], (long long)prm.fd_inside);
	/* the app passes gain 1.0 for both, and the first frame's EV */
	drc(1.0f, hd);
	isp(1.0f, hd);
	setev(ev[0], hd);
	ori(hd, 0);
	/*
	 * ARC_LLHDR_Init sets { 1, 2000 } at +0x50: a limit of 2000 ms, after which Process
	 * copies the reference frame to the output and returns 24. Off, emulation is too slow.
	 */
	((int64_t *)hd)[10] = 0;
	for (int i = 0; i < n; i++) {
		input.img[i] = &img[i];
		input.ev[i] = ev[i] - ev[0];
	}
	t = now();
	r = process(hd, &input, &face, out, NULL, &prm, iso, 0);
	printf("Process %ld (%.2f s)\n", r, now() - t);
	printf("Uninit %ld\n", uninit(&hd));
	return r;
}

static uint8_t *plane(const char *path, size_t size)
{
	uint8_t *p = NULL;
	FILE *in = fopen(path, "rb");

	if (posix_memalign((void **)&p, 4096, size) || !in || fread(p, 1, size, in) != size)
		die(path);
	fclose(in);
	return p;
}

static long reg(int w, int h, const char *a, const char *b)
{
	void *l = dlopen("libswregistrationalgo.so", RTLD_NOW);
	struct reg_image ref = { plane(a, (size_t)w * h), w, h, w, 8, { 0 } };
	struct reg_image cur = { plane(b, (size_t)w * h), w, h, w, 8, { 0 } };
	struct reg_param prm = { { 0 }, w / 2, h / 2, 1.0, 1.0 };
	uint32_t confidence = 0;
	float m[9] = { 0 };
	double t = now();
	long r;

	if (!l)
		die(dlerror());
	int (*register_mf)(void *, void *, void *, float *, uint32_t *) = sym(l, "register_mf");

	r = register_mf(&ref, &cur, &prm, m, &confidence);
	printf("register_mf %ld confidence %u (%.2f s)\n", r, confidence, now() - t);
	for (int i = 0; i < 9; i += 3)
		printf("%.9g %.9g %.9g\n", m[i], m[i + 1], m[i + 2]);
	return r;
}

int main(int argc, char **argv)
{
	struct rusage ru;
	int w, h, ll, sn;
	struct asvl out;
	uint8_t *data;
	size_t size;
	FILE *f;
	long r;

	setvbuf(stdout, NULL, _IOLBF, 0);
	if (argc == 6 && !strcmp(argv[1], "reg"))
		return !!reg(atoi(argv[2]), atoi(argv[3]), argv[4], argv[5]);
	if (argc < 7)
		die("usage: see the top of mfmerge.c");
	sn = !strcmp(argv[1], "night");
	ll = !strcmp(argv[1], "llhdr");
	w = atoi(argv[2]);
	h = atoi(argv[3]);
	if (w < 64 || h < 64 || w > 9248 || h > 6936 || w & 1 || h & 1 || (sn ? argc < 15 || argc > 30 : argc - (ll ? 6 : 5) > 8))
		die("bad size or frame count");
	size = (size_t)w * h * (sn ? 4 : 3) / 2;
	if (sn) {
		r = night(w, h, &data, argv + 5, argc - 5);
	} else {
		out = frame(NULL, w, h);
		data = out.plane[0];
		r = ll ? llhdr(w, h, &out, atoi(argv[5]), argv + 6, argc - 6)
		       : mfhdr(w, h, &out, argv + 5, argc - 5);
	}
	if (r)
		return 1;
	f = fopen(argv[4], "wb");
	if (!f || fwrite(data, 1, size, f) != size || fclose(f))
		die("cannot write the output");
	getrusage(RUSAGE_SELF, &ru);
	printf("peak memory %ld MB (with the emulator's own)\n", ru.ru_maxrss / 1024);
	return 0;
}
