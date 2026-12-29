/* Calling conventions of the stock multi-frame libraries, read from their callers (README.md, sections 2 and 6). */
#include <stdint.h>

struct asvl {			/* ASVLOFFSCREEN, LP64 */
	uint32_t format;	/* 0x802 = NV21 */
	int32_t width, height;
	uint8_t *plane[4];
	int32_t pitch[4];
};
_Static_assert(sizeof(struct asvl) == 0x40, "ASVLOFFSCREEN");

/* libhigh_dynamic_range.arcsoft.so (ARC_HDR_*) and liblow_light_hdr.arcsoft.so (ARC_LLHDR_*) */
struct hdr_input { int32_t num; int32_t pad; struct asvl img[8]; };
struct hdr_param { int32_t tone, brightness, saturation, extra; };	/* GetDefaultParam writes 16 bytes */
struct ll_input { int32_t num; int32_t pad; struct asvl *img[8]; float ev[8]; };
/* {intensity, light, saturation, sharpen, face detection} */
struct ll_param { int32_t v[4]; int64_t fd_inside; };
struct ll_face { int32_t n, pad; void *rect, *orient; int32_t angle, pad2; };

/* libarcsoft_super_night_raw.so */
#define SN_GRBG 0xd0a		/* ASVL_PAF_RAW10_GRBG_16B; the plugin's other choice is 0xd09 */

struct sn_images {		/* input (one frame per call) and output */
	int32_t state, index, count, pad;
	struct asvl img[20];
	float ev[20];
	int32_t fd[20];
};
_Static_assert(sizeof(struct sn_images) == 0x5b0, "night images");

struct sn_raw {
	int32_t type;
	float ev[20];
	int32_t white[4], black[4];
	float wb[4], shutter, sensor_gain, isp_gain;
	int32_t lux, pad;
	float drc_gain, pad2;
};
_Static_assert(sizeof(struct sn_raw) == 0xa0, "night raw info");

struct sn_faces {
	int32_t num, pad;
	void *rects;
	int32_t orientation, pad2;
};

/* libswregistrationalgo.so */
struct reg_image { void *luma; uint32_t width, height, stride, bits, zero[2]; };
struct reg_param { uint32_t zero[2], centre_x, centre_y; double scale_x, scale_y; };
_Static_assert(sizeof(struct reg_image) == 0x20 && sizeof(struct reg_param) == 0x20, "register_mf");
