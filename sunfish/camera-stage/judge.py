# SPDX-License-Identifier: GPL-3.0-or-later
"""How true a stitched picture is to the scene it was taken of.
usage: judge.py PICTURE.jpg SCENE.scn [arm=M radius=M] [sphere=1] [scale=PX_PER_RADIAN] [lying=1]
The scene is drawn in the picture's own projection (equirectangular); every patch of the picture is then looked for in it.
Prints one JSON line. shift: how far patches lie from where they belong once the whole picture is turned the best way, in
degrees; torn: the difference between neighbours; like: how equal the best match is (1 = the same). A patch that is blurred or
double is not like the scene."""
import json
import sys

import numpy as np
from PIL import Image

Image.MAX_IMAGE_PIXELS = None
o = dict(a.split("=") for a in sys.argv[3:])
arm, radius, lying = float(o.get("arm", 0)), float(o.get("radius", 0)), "lying" in o
im = Image.open(sys.argv[1]).convert("L")
if lying:
    im = im.transpose(Image.Transpose.ROTATE_90)    # as it was stitched, up to the right
scale = float(o.get("scale", (im.width if "sphere" in o else 8192) / (2 * np.pi)))    # a sphere goes all the way round
half = 2 if im.width * im.height > 6e6 else 1    # the eye does not see more on the phone, and it is quicker
if half > 1:
    im, scale = im.resize((im.width // half, im.height // half), Image.Resampling.BOX), scale / half
im = np.asarray(im, np.float32)
H, W = im.shape
with open(sys.argv[2], "rb") as f:
    side = np.frombuffer(f.read(8), np.uint32)[1]
    texels = np.fromfile(f, np.uint32).reshape(6, side, side)
grey = np.empty(texels.shape, np.float16)
for i in range(6):
    t = texels[i]
    e = np.exp2((t >> 27).astype(np.float32) - 24)
    c = np.minimum(1, (.2126 * (t & 511) + .7152 * (t >> 9 & 511) + .0722 * (t >> 18 & 511)) * e)
    # no finer than the picture
    grey[i] = 255 * np.where(c < .0031308, 12.92 * c, 1.055 * np.maximum(c, 1e-6) ** (1 / 2.4) - .055)
del texels
if scale < side / 2:    # a texel is 2/side radians in the middle of a face
    n = max(1, round(side / 2 / scale))
    if n > 1:
        grey = grey[:, :side // n * n, :side // n * n].astype(np.float32).reshape(6, side // n, n, side // n, n).mean((2, 4))
        side //= n
grey = grey.astype(np.float32)


def see(d):
    """The scene in directions d (..., 3): x right, y down, z ahead."""
    x, y, z = d[..., 0], d[..., 1], d[..., 2]
    a = np.abs(d)
    k = np.argmax(a, -1)
    m = np.take_along_axis(a, k[..., None], -1)[..., 0]
    face = np.where(k == 0, np.where(x > 0, 0, 1), np.where(k == 1, np.where(y > 0, 2, 3), np.where(z > 0, 4, 5)))
    s = np.choose(face, [-z, z, x, x, x, -x]) / m
    t = np.choose(face, [-y, -y, z, -z, -y, -y]) / m
    u, v = (s + 1) / 2 * side - .5, (t + 1) / 2 * side - .5
    i, j = np.floor(u).astype(int), np.floor(v).astype(int)
    fu, fv = (u - i).astype(np.float32), (v - j).astype(np.float32)
    def at(p, q):
        return grey[face, np.clip(q, 0, side - 1), np.clip(p, 0, side - 1)]
    return (at(i, j) * (1 - fu) + at(i + 1, j) * fu) * (1 - fv) + (at(i, j + 1) * (1 - fu) + at(i + 1, j + 1) * fu) * fv


def look(u, v, R, lie=0):
    """Pixel offsets from the horizon's middle -> directions, seen from arm's length if so."""
    yaw, down = u / scale, v / scale
    d = np.stack([np.sin(yaw) * np.cos(down), np.sin(down), np.cos(yaw) * np.cos(down)], -1)
    out = np.stack([np.sin(yaw), np.zeros_like(yaw), np.cos(yaw)], -1)    # where the phone was held for this column
    if lie:    # the axis lies across: x right of the picture as it was stitched is up (1) or down (-1)
        d, out = (np.stack([lie * v_[..., 1], -lie * v_[..., 0], v_[..., 2]], -1) for v_ in (d, out))
    if radius:
        p = arm * out
        e = (p * d).sum(-1)
        d = p + (np.sqrt(e * e - arm * arm + radius * radius) - e)[..., None] * d
    return d @ R.T


def turn(yaw, pitch=0, roll=0):
    a, b, c = yaw, pitch, roll
    Y = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    P = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    Q = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return Y @ P @ Q


def normal(a):
    a = a - a.mean()
    return a / (np.sqrt((a * a).sum()) + 1e-6)


# Where in the scene: a small whole scene against the small picture, at every turn and height.
n = max(1, round(scale / (512 / (2 * np.pi))))
small = im[:H // n * n, :W // n * n].reshape(H // n, n, W // n, n).mean((1, 3))
s = scale / n
whole_w, whole_h = round(2 * np.pi * s), round(np.pi * s)
best = (-1,)
keep, scale = scale, s
for lie in ([1, -1] if lying else [0]):
    yy, xx = np.mgrid[:whole_h, :whole_w]
    world = see(look(xx + .5 - whole_w / 2, yy + .5 - whole_h / 2, np.eye(3), lie))
    h, w = small.shape
    w = min(w, whole_w)
    a = small[:, :w] - small[:, :w].mean()
    F = np.fft.rfft2(world, (whole_h + h, whole_w))
    G = np.fft.rfft2(a, (whole_h + h, whole_w))
    corr = np.fft.irfft2(F * np.conj(G), (whole_h + h, whole_w))[:whole_h - h + 1]
    ones = np.fft.rfft2(np.ones_like(a), (whole_h + h, whole_w))
    mean = np.fft.irfft2(F * np.conj(ones), (whole_h + h, whole_w))[:whole_h - h + 1] / a.size
    square = np.fft.irfft2(np.fft.rfft2(world * world, (whole_h + h, whole_w)) * np.conj(ones), (whole_h + h, whole_w))[:whole_h - h + 1] / a.size
    like = corr / np.sqrt(np.maximum(1, square - mean ** 2) * a.size * (a * a).sum())
    j, i = np.unravel_index(np.argmax(like), like.shape)
    best = max(best, (float(like[j, i]), int(i), int(j), lie))
scale = keep
first, i, j, lie = best
left, top = (i - whole_w / 2) * n, (j - whole_h / 2) * n    # pixel offsets of the picture's corner from the horizon's middle
turned = turn(0)

size = 64
reach = 20
grid = [(x, y) for y in range(reach, H - size - reach, max(size, (H - size - 2 * reach) // 14)) for x in range(reach, W - size - reach, max(size, (W - 2 * reach - size) // 60))]


def find(R, reach):
    """Every patch looked for in the scene: its error in pixels and how alike."""
    found = []
    for x, y in grid:
        patch = im[y:y + size, x:x + size]
        if patch.std() < 4:
            continue
        yy, xx = np.mgrid[y - reach:y + size + reach, x - reach:x + size + reach]
        area = see(look(xx + .5 + left, yy + .5 + top, R, lie))
        a = normal(patch)
        n1 = size + 2 * reach
        corr = np.fft.irfft2(np.fft.rfft2(area) * np.conj(np.fft.rfft2(a, (n1, n1))), (n1, n1))[:2 * reach + 1, :2 * reach + 1]
        c = np.pad(np.cumsum(np.cumsum(np.stack([area, area * area]).astype(np.float64), 1), 2), ((0, 0), (1, 0), (1, 0)))
        box = c[:, size:, size:] - c[:, :-size, size:] - c[:, size:, :-size] + c[:, :-size, :-size]
        dev = np.sqrt(np.maximum(box[1] - box[0] ** 2 / size ** 2, 1))
        like = corr / dev
        v, u = np.unravel_index(np.argmax(like), like.shape)
        value = like[v, u]
        du = dv = 0.
        if 0 < u < 2 * reach and 0 < v < 2 * reach:    # between pixels
            du = (like[v, u + 1] - like[v, u - 1]) / 2 / max(1e-6, 2 * value - like[v, u + 1] - like[v, u - 1])
            dv = (like[v + 1, u] - like[v - 1, u]) / 2 / max(1e-6, 2 * value - like[v + 1, u] - like[v - 1, u])
        found.append((x, y, u + du - reach, v + dv - reach, value))
    return np.array(found)


R, spread = turned, None
for step, reach_ in enumerate((40, 20, 20)):
    found = find(R, reach_)
    good = found[found[:, 4] > .6]
    if len(good) < 6:
        print(json.dumps({"picture": sys.argv[1], "ok": False, "first": round(first, 3), "patches": len(found), "alike": len(good)}))
        sys.exit(1)
    # The turn that explains the errors: directions of the patches against those found.
    u, v = good[:, 0] + size / 2 + left, good[:, 1] + size / 2 + top
    if step < 2:
        a = look(u, v, np.eye(3), lie)
        b = look(u + good[:, 2], v + good[:, 3], R, lie)
        a, b = (q / np.linalg.norm(q, axis=1)[:, None] for q in (a, b))
        weight = np.ones(len(a))
        for _ in range(8):
            U, _, Vt = np.linalg.svd((b * weight[:, None]).T @ a)
            R1 = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
            error = np.linalg.norm(b - a @ R1.T, axis=1)
            weight = 1 / np.maximum(error, np.median(error) + 1e-6)
        R = R1
deg = np.degrees(1 / scale)
error = np.hypot(good[:, 2], good[:, 3]) * deg
cells = {(int(x), int(y)): (dx, dy) for x, y, dx, dy, _ in good}
xs, ys = sorted({x for x, _ in grid}), sorted({y for _, y in grid})
torn = []
for (x, y), (dx, dy) in cells.items():
    for other in ((xs[min(len(xs) - 1, xs.index(x) + 1)], y), (x, ys[min(len(ys) - 1, ys.index(y) + 1)])):
        if other != (x, y) and other in cells:
            torn.append(np.hypot(cells[other][0] - dx, cells[other][1] - dy) * deg)
width = np.polyfit(good[:, 0], good[:, 2], 1)[0]
q = lambda a, p: round(float(np.percentile(a, p)), 3) if len(a) else None
worst = found[np.argsort(found[:, 4])[:4]]
print(json.dumps({"picture": sys.argv[1].split("/")[-2] + "/" + sys.argv[1].split("/")[-1], "ok": True, "size": [W * half, H * half], "degrees": [round(W * deg, 1), round(H * deg, 1)],
                  "patches": len(found), "alike": round(float(np.mean(found[:, 4] > .8)), 3), "like": [q(found[:, 4], 5), q(found[:, 4], 50)],
                  "shift": [q(error, 50), q(error, 95), q(error, 100)], "torn": [q(torn, 50), q(torn, 95), q(torn, 100)],
                  "stretch": round(float(width), 4), "px_deg": round(deg, 4),
                  "worst": [[int(v[0]) * half, int(v[1]) * half, round(float(v[4]), 2)] for v in worst]}))
