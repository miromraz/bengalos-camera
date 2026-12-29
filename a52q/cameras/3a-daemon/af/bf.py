"""Stock AF BAF output -> the BF registers and windows CamX programs.

Checked against the register dumps of the s3a-pdaf4 capture, the only two
configurations seen: startup (requests 1..4) and running (5 on).
"""
NROI = 25
# A second H biquad left at zero keeps CamX's default stage: b0, b2, a1, a2.
DEFAULT_STAGE = (6554, -6554, 3446, -9018)


def window(x, y, w, h):
    """pixels as the ROI LUT holds them with one IFE: left and top rounded down to even, the size up"""
    return x & ~1, y & ~1, (w + 1) & ~1, (h + 1) & ~1


def registers(iir, h_threshold, v_threshold):
    """iir: b0 b1 b2 a1 a2 of the two H biquads, as floats.

    Returns 0xb00..0xb10, 0xb40, 0xb44, 0xb48, 0xc9c, 0xca0, 0xb50, 0xb78.
    Stock programs the H coefficients into the V filter too (the AF output's V
    stage is the same first biquad).
    """
    q = [round(v * 16384) for v in iir]
    first = q[0], q[2], q[3], q[4]
    second = (q[5], q[7], q[8], q[9]) if any(q[5:]) else DEFAULT_STAGE
    pair = lambda lo, hi: lo & 0xffff | (hi & 0xffff) << 16
    h = (first[0] & 0xffff, pair(first[1], second[1]), pair(first[2], first[3]),
         second[0] & 0xffff, pair(second[2], second[3]))
    return (*h, *h[:3], h[3], h[4], h_threshold, v_threshold)


def parse(text):
    """the harness's baf= field -> (100 window values, 12 registers)"""
    *rois, tail = text.split(';')
    assert len(rois) == NROI, text
    *iir, h_thr, v_thr = tail.split(',')
    windows = [v for r in rois for v in window(*map(int, r.split(',')))]
    return windows, registers([float(v) for v in iir], int(h_thr), int(v_thr))


# the two stock configurations
assert registers([.285699993, 0, -.285699993, 1.2572, -.675700009] + [0] * 5, 200, 200) == (
    0x1249, 0xe666edb7, 0xd4c15076, 0x199a, 0xdcc60d76, 0x1249, 0xe666edb7, 0xd4c15076,
    0x199a, 0xdcc60d76, 200, 200)
assert registers([.0781000033, 0, -.0781000033, 1.73539996, -.843800008,
                  .257200003, 0, -.257200003, 1.47710001, -.760100007], 400, 400) == (
    0x500, 0xef8afb00, 0xc9ff6f11, 0x1076, 0xcf5b5e89, 0x500, 0xef8afb00, 0xc9ff6f11,
    0x1076, 0xcf5b5e89, 400, 400)
# The windows of recordings sam-view (4624x3468) and sam-video30 (4624x2604), one IFE. The left values 1620 and
# 2728 of s3a-pdaf4 are those of the left one of two IFEs.
assert window(1618, 1214, 276, 210) == (1618, 1214, 276, 210)
assert window(1850, 1529, 183, 140) == (1850, 1528, 184, 140)
assert window(2449, 1214, 276, 210)[0] == 2448 and window(2726, 2058, 276, 210)[0] == 2726
