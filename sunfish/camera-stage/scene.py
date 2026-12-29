#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Make a scene file for stagecam: six cube faces of RGB9E5, linear light.
scene.py pano IN.hdr OUT.scn [SIDE [GREY]]      an equirectangular Radiance picture; its middle is straight ahead
scene.py flat IN.jpg OUT.scn DEGREES [SIDE]     a picture on a wall ahead, DEGREES wide, on grey
scene.py wall IN.jpg OUT.scn DEGREES            the same with every pixel kept, nothing around it: a flat scene, not a cube
scene.py chart - OUT.scn [LENS]                 nine stars of 72 spokes for judge_photo.py, three texels to a pixel of the rear
                                                sensor, as wide pixels behind a lens with a blur of LENS (0.45) pixels see them
scene.py night - OUT.scn [LEVEL]                an even sky for the stars of stage-raw
The median brightness becomes GREY (0.12)."""
import sys
import numpy as np


def radiance(path):
    data = open(path, "rb").read()
    head, rest = data.split(b"\n\n", 1)
    line, rest = rest.split(b"\n", 1)
    _, h, _, w = line.split()
    h, w = int(h), int(w)
    b, at, out = np.frombuffer(rest, np.uint8), 0, np.empty((h, w, 4), np.uint8)
    for y in range(h):
        assert b[at] == 2 and b[at + 1] == 2, "old run lengths"
        at += 4
        for c in range(4):
            row, x = out[y, :, c], 0
            while x < w:
                n = int(b[at])
                if n > 128:
                    row[x:x + n - 128] = b[at + 1]
                    x, at = x + n - 128, at + 2
                else:
                    row[x:x + n] = b[at + 1:at + 1 + n]
                    x, at = x + n, at + 1 + n
    return out


def pack(rgb):
    rgb = np.clip(rgb, 0, 65408).astype(np.float32)
    most = np.maximum(rgb.max(-1), 1e-9)
    e = np.maximum(-16, np.floor(np.log2(most))) + 16
    scale = np.exp2(e - 24)
    over = np.floor(most / scale + .5) == 512
    e, scale = e + over, scale * np.where(over, 2, 1)
    m = np.floor(rgb / scale[..., None] + .5).astype(np.uint32)
    return m[..., 0] | m[..., 1] << 9 | m[..., 2] << 18 | e.astype(np.uint32) << 27


def faces(side):
    """Directions of each face's pixels, in OpenGL's order. World: x right, y down, z ahead."""
    c = (np.arange(side, dtype=np.float32) + .5) / side * 2 - 1
    s, t = np.meshgrid(c, c)
    one = np.ones_like(s)
    for d in ((one, -t, -s), (-one, -t, s), (s, one, t), (s, -one, -t), (s, -t, one), (-s, -t, -one)):
        yield d


def linear(source):
    from PIL import Image
    picture = np.asarray(Image.open(source).convert("RGB"), np.float32) / 255
    return np.where(picture <= .04045, picture / 12.92, ((picture + .055) / 1.055) ** 2.4).astype(np.float32)


def wall(target, picture, half):
    """half: tangent of half the width."""
    h, w = picture.shape[:2]
    with open(target, "wb") as f:
        np.array([0x31464353, w, h, round(half * 1e6)], np.uint32).tofile(f)
        pack(picture).tofile(f)


def chart(lens):
    """Upright 1200 x 1560 sensor pixels: more than the view at a zoom of 3, a star every 336 pixels."""
    fine, over = 3, 3
    w, h = 1200 * fine, 1560 * fine
    out = np.empty((h, w, 3), np.float32)
    x = ((np.arange(w * over, dtype=np.float32) + .5) / over / fine - 600 + 168) % 336 - 168
    for top in range(0, h, 120):
        y = (((np.arange(120 * over, dtype=np.float32) + .5) / over + top) / fine - 780 + 168) % 336 - 168
        X, Y = np.meshgrid(x, y)
        r = np.hypot(X, Y)
        v = np.where((r < 150) & (r > 8), .3 + .25 * np.sign(np.sin(72 * np.arctan2(Y, X))), .3)
        out[top:top + 120] = v.reshape(120, over, w, over).mean((1, 3))[..., None]
    if lens:
        k = np.exp(-np.arange(-9, 10) ** 2 / (2 * (lens * fine) ** 2))
        k = np.convolve(k / k.sum(), np.full(fine, 1 / fine)).astype(np.float32)    # the lens, then the pixel's own width
        flat = out[..., 0]
        for axis in (0, 1):
            flat = sum(c * np.roll(flat, i - len(k) // 2, axis) for i, c in enumerate(k))
        out[:] = flat[..., None]
    return out, 600 / 3129


def main():
    kind, source, target = sys.argv[1:4]
    if kind == "wall":
        return wall(target, linear(source), np.tan(np.radians(float(sys.argv[4])) / 2))
    if kind == "chart":
        return wall(target, *chart(float(sys.argv[4]) if len(sys.argv) > 4 else .45))
    if kind == "night":
        return wall(target, np.full((64, 64, 3), float(sys.argv[4]) if len(sys.argv) > 4 else .02, np.float32) * [.8, .95, 1.2], 2.)
    if kind == "pano":
        side = int(sys.argv[4]) if len(sys.argv) > 4 else 2048
        grey = float(sys.argv[5]) if len(sys.argv) > 5 else .12
        rgbe = radiance(source)
        h, w = rgbe.shape[:2]
        some = rgbe[::16, ::16].astype(np.float32)
        value = some[..., :3] * np.exp2(some[..., 3:] - 136)
        gain = grey / np.median(value @ np.array([.21, .72, .07], np.float32))

        def fetch(x, y):
            p = rgbe[np.clip(y, 0, h - 1), x % w]
            return p[..., :3].astype(np.float32) * np.exp2(p[..., 3:].astype(np.float32) - 136) * gain

        def look(x, y, z):
            u = np.arctan2(x, z) / (2 * np.pi) * w + w / 2 - .5
            v = np.arctan2(y, np.hypot(x, z)) / np.pi * h + h / 2 - .5
            x0, y0 = np.floor(u).astype(int), np.floor(v).astype(int)
            a, b = (u - x0)[..., None], (v - y0)[..., None]
            return ((fetch(x0, y0) * (1 - a) + fetch(x0 + 1, y0) * a) * (1 - b) +
                    (fetch(x0, y0 + 1) * (1 - a) + fetch(x0 + 1, y0 + 1) * a) * b)
    else:
        side = int(sys.argv[5]) if len(sys.argv) > 5 else 2048
        half = np.tan(np.radians(float(sys.argv[4])) / 2)
        picture = linear(source)
        h, w = picture.shape[:2]

        def look(x, y, z):
            ahead = z > 0
            z = np.where(ahead, z, 1)
            u, v = (x / z / half + 1) * w / 2 - .5, (y / z / half * w / h + 1) * h / 2 - .5
            inside = ahead & (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
            u, v = np.where(inside, u, 0), np.where(inside, v, 0)
            x0, y0 = u.astype(int), v.astype(int)
            a, b = (u - x0)[..., None], (v - y0)[..., None]
            p = ((picture[y0, x0] * (1 - a) + picture[y0, x0 + 1] * a) * (1 - b) +
                 (picture[y0 + 1, x0] * (1 - a) + picture[y0 + 1, x0 + 1] * a) * b)
            return np.where(inside[..., None], p, .12)
    with open(target, "wb") as f:
        np.array([0x314e4353, side], np.uint32).tofile(f)
        # OpenGL's cube has y up in the sense of its t axis; the direction is what counts, so nothing is turned here.
        for x, y, z in faces(side):
            for top in range(0, side, 256):
                cut = slice(top, top + 256)
                pack(look(x[cut], y[cut], z[cut])).tofile(f)


main()
