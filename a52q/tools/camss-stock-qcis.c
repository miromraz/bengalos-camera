/* SPDX-License-Identifier: MIT
 * Full-mode Titan170 QCIS validation and stock AEC/AWB input conversion.
 * Byte access is explicit little endian; no aligned pointers or libc needed.
 * Caller supplies disjoint buffers. Invalid input leaves outputs untouched.
 */
#include <stdint.h>

#define EXPORT __attribute__((visibility("default")))
#define QCIS_SIZE 302216u
#define GRID_SIZE 147504u
#define CELLS 3072u
#define AEC_SIZE 80896u
#define AWB_SIZE 73728u

static uint32_t u16(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8);
}

static uint32_t u32(const uint8_t *p)
{
    return u16(p) | (u16(p + 2) << 16);
}

/* camss_stock_profiles.py */
static const struct sensor {
    uint32_t width, height, order, histogram, saturation;
} sensors[] = {
    { 4624, 3468, 0x300a, 0xf48, 16285 },
    { 4624, 2604, 0x300a, 0xd48, 16285 },
    { 4000, 3000, 0x300a, 0xd48, 16383 },
    { 3264, 2448, 0x300f, 0xd48, 16383 },
    { 2576, 1932, 0x300a, 0xb48, 16383 },
};

static int grid_valid(const uint8_t *p, uint32_t kind, uint32_t threshold,
                      const struct sensor *s)
{
    const uint32_t w = s->width/64 & ~1u, h = s->height/48 & ~1u;

    if (u16(p) != kind || u16(p+2) || u32(p+4) != GRID_SIZE ||
        u32(p+8) != 1 || u32(p+12) != s->order || u16(p+16) || u16(p+18) ||
        u16(p+20) != 64 || u16(p+22) != 48 || u16(p+24) != w || u16(p+26) != h ||
        u16(p+44) != 65535 || p[46] || p[47])
        return 0;
    for (unsigned c = 0; c < 4; c++)
        if (u16(p+28+c*2) || u16(p+36+c*2) != threshold)
            return 0;
    for (unsigned i = 0; i < CELLS; i++) {
        const uint8_t *cell = p + 48 + i*48;
        for (unsigned c = 0; c < 4; c++) {
            uint32_t count = u16(cell+16+c*2);
            if (count > w*h/4 || u32(cell+c*4) > count*16383)
                return 0;
        }
        for (unsigned j = 24; j < 48; j++)
            if (cell[j])
                return 0;
    }
    return 1;
}

static void copy(uint8_t *to, const uint8_t *from, unsigned n)
{
    for (unsigned i = 0; i < n; i++)
        to[i] = from[i];
}

EXPORT uint32_t camss_stock_qcis_abi(void)
{
    return 1;
}

EXPORT uint32_t camss_stock_qcis_v1(const uint8_t *in, uint32_t length,
                                  uint8_t *aec, uint32_t aec_length,
                                  uint8_t *awb, uint32_t awb_length)
{
    if (!in || !aec || !awb || length != QCIS_SIZE ||
        aec_length != AEC_SIZE || awb_length != AWB_SIZE)
        return 1;
    if (u32(in) != 1 || u32(in+4) != QCIS_SIZE-8 ||
        u16(in+8) != 0x8004 || u16(in+10) || u32(in+12) != 4104)
        return 2;
    const uint8_t *bg = in + 4112, *be = bg + GRID_SIZE, *hist = be + GRID_SIZE;
    const struct sensor *s = sensors;
    while (u16(hist+20) != s->width || u16(hist+22) != s->height)
        if (++s == sensors + sizeof(sensors) / sizeof(*sensors))
            return 4;
    if (!grid_valid(bg, 0x8001, 15423, s) || !grid_valid(be, 0x8002, s->saturation, s))
        return 3;
    if (u16(hist) != 0x8003 || u16(hist+2) || u32(hist+4) != 3096 ||
        u32(hist+8) != s->histogram || u32(hist+12) != s->order || u16(hist+16) ||
        u16(hist+18))
        return 4;
    for (unsigned i = 0; i < 1024; i++)
        if (u32(in+16+i*4) >= (1u << 25))
            return 5;
    for (unsigned i = 0; i < 768; i++)
        if (u32(hist+24+i*4) >= (1u << 25))
            return 5;
    for (unsigned i = 0; i < CELLS; i++) {
        copy(awb+i*24, bg+48+i*48, 24);
        copy(aec+i*24, be+48+i*48, 24);
    }
    copy(aec+AWB_SIZE, in+16, 4096);
    for (unsigned c = 0; c < 3; c++)
        for (unsigned i = 0; i < 256; i++)
            copy(aec+AWB_SIZE+4096+(c*256+i)*4, hist+24+(i*3+c)*4, 4);
    return 0;
}
