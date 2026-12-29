# SPDX-License-Identifier: GPL-3.0-or-later
"""How true a photo is to the scene stage-raw painted into its frames.
usage: judge_photo.py chart PICTURE.jpg [zoom=3] [focal=3129]
           nine stars of scene.py: the finest pattern still seen (cycles per pixel of the sensor) and the noise; along the
           spokes speckle (what does not repeat from spoke to spoke) and false colour. All of it as parts of white minus black
       judge_photo.py stars PICTURE.jpg LOG [base=N]
           the stars of stage-raw: how many of those that should be there, how round, how sharp
       judge_photo.py pair PICTURE.jpg VIEW.ppm
           the viewfinder against the photo of the same moment, 0 to 255: how far off, and the darkest, middle and brightest third
       judge_photo.py portrait PICTURE.jpg ORIGINAL.jpg MATTE.png [zoom=1.5] [log=LOG base=N]    log, base: where the hand held the base frame
           where the person of the matte kept the detail of the original (kept) and the rest lost it (blurred); near: the same within
           2 % of the width of the true edge
       judge_photo.py scene PICTURE.jpg SCENE.scn LOG [base=N] [clip=1.0] [mover="X Y R VX VY REACH TX TY"] [out=MAP.jpg]
           every patch of the photo against the scene: likeness and noise in the dark, the middle and the parts brighter than
           `clip`, and where something moved
Prints one JSON line."""
import json
import sys

import numpy as np
from PIL import Image, ImageOps

Image.MAX_IMAGE_PIXELS = None
kind, picture, *rest = sys.argv[1:]
o = dict(a.split("=", 1) for a in rest if "=" in a)
files = [a for a in rest if "=" not in a]
im = ImageOps.exif_transpose(Image.open(picture)).convert("RGB")
W, H = im.size
if W > H:
    im = im.transpose(Image.Transpose.ROTATE_270)    # upright, as the phone was held
    W, H = im.size
cut = max(0, round(H * 3 / 4) - W) // 2    # at each side of a 16:9 photo: black here, and not judged
if cut:
    im = ImageOps.expand(im, (cut, 0))
    W += 2 * cut
grey = np.asarray(im.convert("L"), np.float32)
r3 = lambda v: None if v is None or not np.isfinite(v) else round(float(v), 3)


def bilinear(a, x, y):
    h, w = a.shape
    x, y = np.clip(x, 0, w - 1.001), np.clip(y, 0, h - 1.001)
    i, j = x.astype(int), y.astype(int)
    u, v = x - i, y - j
    return (a[j, i] * (1 - u) + a[j, i + 1] * u) * (1 - v) + (a[j + 1, i] * (1 - u) + a[j + 1, i + 1] * u) * v


def chart():
    scale = W / 3024 * float(o.get("zoom", 3))    # pixels of the picture for one of the sensor
    values, noise, speckle, colour = [], [], [], []
    rgb = np.asarray(im, np.float32)
    radii = np.geomspace(10, 140, 60)
    angles = np.arange(72 * 56) / (72 * 56) * 2 * np.pi
    for row in (-1, 0, 1):
        for column in (-1, 0, 1):
            x, y = W / 2 + column * 336 * scale, H / 2 + row * 336 * scale
            n = int(150 * scale)
            if min(x, y) < n + 40 * scale or x > W - n - 40 * scale or y > H - n - 40 * scale:
                n = int(min(x, y, W - x, H - y)) - 2
                if n < 100 * scale:
                    continue
            for _ in range(3):    # a star looks the same upside down: that finds its middle
                i, j = int(round(x)), int(round(y))
                if min(i, j) < n or i + n >= W or j + n >= H:
                    break
                a = grey[j - n:j + n + 1, i - n:i + n + 1]
                a = a - a.mean()
                F = np.fft.rfft2(a, (4 * n, 4 * n))
                c = np.fft.irfft2(F * F, (4 * n, 4 * n))
                v, u = np.unravel_index(np.argmax(c), c.shape)
                x, y = i + (u - 2 * n) / 2, j + (v - 2 * n) / 2
            def wave(px, py):
                ring = bilinear(grey, px + np.outer(radii * scale, np.cos(angles)), py + np.outer(radii * scale, np.sin(angles)))
                return (ring * np.exp(-72j * angles)).mean(1), ring
            best = max(((abs(wave(x + dx, y + dy)[0][20:45]).sum(), dx, dy) for dx in np.arange(-1.5, 1.6, .5) for dy in np.arange(-1.5, 1.6, .5)))
            a, ring = wave(x + best[1], y + best[2])
            low = a[radii > 100].mean()
            values.append((a * np.conj(low)).real / abs(low) ** 2)    # what is out of step counts against it
            fine = (radii > 24) & (radii < 100)    # 0.11 to 0.48 cycles a pixel
            wide = ring[fine].reshape(fine.sum(), 72, 56)
            slow = np.stack([np.fft.irfft(np.fft.rfft(r, axis=-1) * (np.arange(56 * 36 + 1) < 18), 56 * 72, -1) for r in ring[fine]]).reshape(wide.shape)
            wide = wide - slow    # light that changes over a quarter of the star is no speckle
            speckle.append((wide - wide.mean(1, keepdims=True)).std() / (2 * abs(low)))
            px, py = (x + best[1] + np.outer(radii[fine] * scale, np.cos(angles)), y + best[2] + np.outer(radii[fine] * scale, np.sin(angles)))
            red, green, blue = (bilinear(rgb[..., k], px, py) for k in range(3))
            colour.append(np.hypot(red - green, blue - green).std() / (2 * abs(low)))
            c = int(168 * scale)
            i, j, k = int(x + c), int(y + c), int(12 * scale)
            if i + k < W and j + k < H:    # the grey between four stars
                part = grey[j - k:j + k, i - k:i + k]
                noise.append(part.std() / (2 * abs(low)))
    f = 72 / (2 * np.pi * radii)
    mtf = np.median(values, 0)

    def falls(to):
        if not np.isfinite(mtf).all():
            return np.nan    # no star in the picture
        below = np.nonzero(mtf[::-1] < to)[0]    # from coarse to fine
        return float(f[::-1][below[0]]) if len(below) else float(f[0])
    return {"stars": len(values), "scale": r3(scale), "mtf50": r3(falls(.5)), "mtf20": r3(falls(.2)), "mtf10": r3(falls(.1)),
            "at": {str(q): r3(float(np.interp(q, f[::-1], mtf[::-1]))) for q in (.1, .2, .3, .4, .5)}, "noise": r3(np.median(noise)) if noise else None,
            "speckle": r3(np.median(speckle)) if speckle else None, "colour": r3(np.median(colour)) if colour else None}


def rotation(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def kabsch(a, b):
    """The turn R with R a = b."""
    U, _, Vt = np.linalg.svd(b.T @ a)
    return U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt


def frames(log):
    return [json.loads(line) for line in open(log) if line.startswith('{"frame"')]


def stars():
    from scipy import ndimage
    listed = frames(files[0])
    base = listed[int(o.get("base", len(listed) // 2))]
    truth = np.array([[float(v) for v in line.split()] for line in open(files[0] + ".stars")])    # x y z flux
    f = 3129 * W / 3024
    light = (grey / 255) ** 2.2
    back = ndimage.median_filter(light[::4, ::4], 15).repeat(4, 0).repeat(4, 1)[:H, :W]
    back = np.pad(back, ((0, H - back.shape[0]), (0, W - back.shape[1])), "edge")
    d = ndimage.gaussian_filter(light - back, 1.2 * W / 3024)
    sigma = 1.4826 * np.median(np.abs(d - np.median(d)))
    peaks = (d == ndimage.maximum_filter(d, 9)) & (d > 6 * max(sigma, 1e-5)) & (ndimage.maximum_filter(grey, 3) - 255 * back ** (1 / 2.2) > 4)    # and 4 of 255
    y, x = np.nonzero(peaks)
    order = np.argsort(-d[y, x])[:4000]
    y, x = y[order], x[order]
    seen = np.stack([(x + .5 - W / 2) / f, (y + .5 - H / 2) / f, np.ones(len(x))], 1)
    seen /= np.linalg.norm(seen, axis=1)[:, None]
    # The sky turned with time; stage-raw logs where it was in the middle of each frame.
    R = rotation(base["q"]).T @ rotation(base.get("sky", [1, 0, 0, 0]))
    there = truth[:, :3]
    for limit in (40, 12, 5, 3):
        p = there @ R.T
        front = p[:, 2] > .5
        at = p[:, :2] / np.maximum(p[:, 2:], .1) * f + [W / 2 - .5, H / 2 - .5]
        inside = front & (at[:, 0] > 60) & (at[:, 0] < W - 60) & (at[:, 1] > 60) & (at[:, 1] < H - 60)
        ids = np.nonzero(inside)[0]
        if not len(ids) or not len(x):
            return {"found": 0, "should": int(len(ids)), "peaks": len(x)}
        bright = ids[np.argsort(-truth[ids, 3])]
        far = np.hypot(at[bright, 0][:, None] - x[None], at[bright, 1][:, None] - y[None])
        near = far.argmin(1)
        hit = far[np.arange(len(bright)), near] < limit
        use = hit & (np.arange(len(bright)) < 60)
        if use.sum() >= 4:
            R = kabsch(there[bright[use]], seen[near[use]])
    off = far[np.arange(len(bright)), near][hit]
    long, short = [], []
    for k in near[hit][:80]:
        i, j = x[k], y[k]
        part = np.maximum(0, light[j - 12:j + 13, i - 12:i + 13] - back[j, i])
        part = np.where(part > .15 * part.max(), part, 0)
        v, u = np.mgrid[-12:13, -12:13]
        n = part.sum()
        cu, cv = (part * u).sum() / n, (part * v).sum() / n
        c = np.array([[(part * (u - cu) ** 2).sum(), (part * (u - cu) * (v - cv)).sum()], [0, (part * (v - cv) ** 2).sum()]]) / n
        c[1, 0] = c[0, 1]
        e = np.linalg.eigvalsh(c)
        short.append(2.355 * np.sqrt(max(e[0], .01))), long.append(2.355 * np.sqrt(e[1]))
    false = len(x) - len(set(near[hit]))
    first = np.cumsum(hit) / np.arange(1, len(hit) + 1)
    deep = int(np.nonzero(first >= .8)[0].max(initial=0)) + 1
    return {"found": int(hit.sum()), "should": len(bright), "peaks": len(x), "false": false, "off_px": r3(np.median(off)), "width_px": r3(np.median(short)),
            "length_px": r3(np.median(long)), "long": r3(np.median(np.array(long) / short)), "faintest": r3(truth[bright[deep - 1], 3]), "noise": float("%.3g" % sigma)}


def portrait():
    from scipy import ndimage
    w, h = 1512, 2016
    z = float(o.get("zoom", 1.5))
    matte = Image.open(files[1]).convert("L")
    x, y = matte.width / z, matte.height / z
    real = np.asarray(matte.resize((w, h), Image.BILINEAR, ((matte.width - x) / 2, (matte.height - y) / 2, (matte.width + x) / 2, (matte.height + y) / 2)), np.float32) / 255

    if "log" in o:    # the matte follows the hand's pose; its roll is left out, a third of a degree is 4 pixels at the edge
        q = [json.loads(line) for line in open(o["log"]) if line.startswith('{"frame"')][int(o["base"])]["q"]
        f = 3129 * w / 3024 * z
        real = ndimage.shift(real, (2 * q[1] * f, -2 * q[2] * f), order=1, mode="nearest")

    def detail(p):
        a = ImageOps.exif_transpose(Image.open(p)).convert("L")
        a = np.asarray((a if a.width < a.height else a.transpose(Image.Transpose.ROTATE_270)).resize((w, h), Image.BOX), np.float32)
        return ndimage.uniform_filter(abs(a - ndimage.gaussian_filter(a, 3)), 17)
    got, had = detail(picture), detail(files[0])
    ratio, seen = got / np.maximum(had, .1), had > 1.2    # where there was nothing to lose nothing can be told
    person, rest = real > .95, real < .05
    far_in, far_out = (ndimage.distance_transform_edt(v) for v in (person, rest))
    grid = np.zeros((h, w), bool)
    grid[8::16, 8::16] = True
    share = lambda where, good: (r3(good[where & grid & seen].mean()), int((where & grid & seen).sum()))
    near = .02 * w
    return {"kept": share(person & (far_in > near), ratio > .7), "blurred": share(rest & (far_out > near), ratio < .5),
            "near_kept": share(person & (far_in > 9) & (far_in <= near), ratio > .7), "near_blurred": share(rest & (far_out > 9) & (far_out <= near), ratio < .6)}


def pair():
    def small(p):
        return np.asarray(ImageOps.exif_transpose(Image.open(p)).convert("RGB").resize((252, 336), Image.BOX), np.float32)
    a, b = small(picture), small(files[0])
    if W == 2464:    # the front viewfinder has 3264 x 2448 of the 3280 x 2464 pixels
        a = np.asarray(im.crop((8, 8, W - 8, H - 8)).resize((252, 336), Image.BOX), np.float32)
    mirrored = abs(a - b[:, ::-1]).mean() < abs(a - b).mean()    # the front viewfinder is a mirror, the photo need not be one
    b = b[:, ::-1] if mirrored else b
    ya, yb = (v @ np.array([.299, .587, .114], np.float32) for v in (a, b))
    parts = np.array_split(np.argsort(ya.ravel()), 3)
    return {"mirrored": bool(mirrored), "photo": r3(ya.mean()), "view": r3(yb.mean()), "off": r3(abs(ya - yb).mean()), "colour_off": r3(abs((a - ya[..., None]) - (b - yb[..., None])).mean()),
            "thirds_photo": [r3(ya.ravel()[i].mean()) for i in parts], "thirds_view": [r3(yb.ravel()[i].mean()) for i in parts]}


def scene():
    log = frames(files[1])
    with open(files[0], "rb") as f:
        head = np.frombuffer(f.read(8), np.uint32)
        flat = head[0] == 0x31464353
        if flat:
            tw = int(head[1])
            th, half = np.frombuffer(f.read(8), np.uint32).astype(int)
            half = half * 1e-6
            texels = np.fromfile(f, np.uint32).reshape(1, th, tw)
        else:
            side = int(head[1])
            texels = np.fromfile(f, np.uint32).reshape(6, side, side)
    n = 2    # half size: the noise is grainy, the scene no finer
    small = grey[:H // n * n, :W // n * n].reshape(H // n, n, W // n, n).mean((1, 3))
    h, w = small.shape
    f = 3129 * w / 3024 * float(o.get("zoom", 1))
    light = np.empty(texels.shape, np.float32)
    for i, t in enumerate(texels):
        light[i] = (.2126 * (t & 511) + .7152 * (t >> 9 & 511) + .0722 * (t >> 18 & 511)) * np.exp2((t >> 27).astype(np.float32) - 24)
    del texels
    if not flat and side / 2 > 1.5 * f:
        k = round(side / 2 / f)
        light = light[:, :side // k * k, :side // k * k].reshape(6, side // k, k, side // k, k).mean((2, 4))
        side //= k
    mover = [float(v) for v in o["mover"].split()] if "mover" in o else None

    def see(d):
        x, y, z = d[..., 0], d[..., 1], d[..., 2]
        if flat:
            u, v = (x / z / half + 1) / 2 * tw - .5, y / z / half / 2 * tw + th / 2 - .5
            face, across, down = np.zeros(x.shape, int), tw, th
        else:
            a = np.abs(d)
            k = np.argmax(a, -1)
            m = np.take_along_axis(a, k[..., None], -1)[..., 0]
            face = np.where(k == 0, np.where(x > 0, 0, 1), np.where(k == 1, np.where(y > 0, 2, 3), np.where(z > 0, 4, 5)))
            u = (np.choose(face, [-z, z, x, x, x, -x]) / m + 1) / 2 * side - .5
            v = (np.choose(face, [-y, -y, z, -z, -y, -y]) / m + 1) / 2 * side - .5
            across = down = side
        i, j = np.floor(u).astype(int), np.floor(v).astype(int)
        fu, fv = (u - i).astype(np.float32), (v - j).astype(np.float32)
        at = lambda p, q: light[face, np.clip(q, 0, down - 1), np.clip(p, 0, across - 1)]
        return (at(i, j) * (1 - fu) + at(i + 1, j) * fu) * (1 - fv) + (at(i, j + 1) * (1 - fu) + at(i + 1, j + 1) * fu) * fv

    deg = np.pi / 180

    def view(x, y, R, frame):
        """Linear light at pixels of the half-size picture, and whether the moving part covers them."""
        u, v = (x + .5 - w / 2) / f, (y + .5 - h / 2) / f
        d = np.stack([u, v, np.ones_like(u)], -1) @ R.T
        out, on = see(d), np.zeros(u.shape, bool)
        if mover:
            X, Y = d[..., 0] / d[..., 2], d[..., 1] / d[..., 2]
            late = -u * 3129 * 10514e-9    # s: the sensor's lines are the columns, the right one first
            cx, cy = (frame["mover"][0] + mover[3] * late) * deg, (frame["mover"][1] + mover[4] * late) * deg
            on = (X - cx) ** 2 + (Y - cy) ** 2 < (mover[2] * deg) ** 2
            other = see(np.stack([X - cx + mover[6] * deg, Y - cy + mover[7] * deg, np.ones_like(X)], -1))
            out = np.where(on, other, out)
        return out, on

    clip = float(o.get("clip", 1))
    tone = lambda c: np.log1p(np.maximum(c, 0) * 20 / clip)    # local likeness hardly depends on the curve
    size, reach = 48, 12

    def normal(a):
        a = a - a.mean()
        return a / (np.sqrt((a * a).sum()) + 1e-9)

    def find(R, frame, reach, grid):
        rows = []
        for x, y in grid:
            patch = small[y:y + size, x:x + size]
            yy, xx = np.mgrid[y - reach:y + size + reach, x - reach:x + size + reach]
            raw, on = view(xx, yy, R, frame)
            area = tone(raw)
            n1 = size + 2 * reach
            a = normal(patch)
            corr = np.fft.irfft2(np.fft.rfft2(area) * np.conj(np.fft.rfft2(a, (n1, n1))), (n1, n1))[:2 * reach + 1, :2 * reach + 1]
            c = np.pad(np.cumsum(np.cumsum(np.stack([area, area * area]).astype(np.float64), 1), 2), ((0, 0), (1, 0), (1, 0)))
            box = c[:, size:, size:] - c[:, :-size, size:] - c[:, size:, :-size] + c[:, :-size, :-size]
            dev = np.sqrt(np.maximum(box[1] - box[0] ** 2 / size ** 2, 1e-6))
            like = corr / dev
            v, u = np.unravel_index(np.argmax(like), like.shape)
            truth = area[v:v + size, u:u + size]
            part = on[v:v + size, u:u + size].mean()
            detail = truth.std()
            # Contrast of the scene against what does not follow it: noise, ghosts, blur.
            value = float(like[v, u])
            rows.append((x, y, u - reach, v - reach, value, float(np.median(raw[v:v + size, u:u + size])), detail, part, patch.mean(), (patch > 250).mean()))
        return np.array(rows)

    kept = lambda x: x * n >= cut and (x + size) * n <= W - cut
    coarse = [(x, y) for y in range(60, h - size - 60, 160) for x in range(60, w - size - 60, 130) if kept(x)]
    best = None
    bases = [log[int(o["base"])]] if "base" in o else log
    for frame in bases:
        rows = find(rotation(frame["q"]), frame, 20, coarse)
        score = float(np.median(rows[:, 4])) - .002 * float(np.median(np.hypot(rows[:, 2], rows[:, 3])))
        if best is None or score > best[0]:
            best = (score, frame, rows)
    _, frame, rows = best
    R = rotation(frame["q"])
    for _ in range(2):
        good = rows[rows[:, 4] > .6]
        if len(good) < 6:
            return {"ok": False, "alike": len(good), "patches": len(rows)}
        ray = lambda x, y: np.stack([(x + size / 2 - w / 2) / f, (y + size / 2 - h / 2) / f, np.ones(len(x))], 1)
        a, b = ray(good[:, 0], good[:, 1]), ray(good[:, 0] + good[:, 2], good[:, 1] + good[:, 3])
        a, b = (v / np.linalg.norm(v, axis=1)[:, None] for v in (a, b))
        weight = np.ones(len(a))
        for _ in range(8):
            Q = kabsch(a * weight[:, None], b)
            error = np.linalg.norm(b - a @ Q.T, axis=1)
            weight = 1 / np.maximum(error, np.median(error) + 1e-6)
        R = R @ Q
        rows = find(R, frame, reach, coarse)
    fine = [(x, y) for y in range(reach, h - size - reach, size) for x in range(reach, w - size - reach, size) if kept(x)]
    rows = find(R, frame, 4, fine)
    textured = rows[:, 6] > .06
    where = {"dark": rows[:, 5] < .05 * clip, "middle": (rows[:, 5] >= .05 * clip) & (rows[:, 5] < clip), "bright": rows[:, 5] >= clip}
    trail = np.zeros(len(rows), bool)
    if mover:
        X, Y = ((rows[:, 0] + size / 2 - w / 2) / f, (rows[:, 1] + size / 2 - h / 2) / f)
        d = np.stack([X, Y, np.ones_like(X)], -1) @ R.T
        X, Y = d[:, 0] / d[:, 2] / deg - mover[0], d[:, 1] / d[:, 2] / deg - mover[1]
        n2 = np.hypot(mover[3], mover[4])
        along, across = (X * mover[3] + Y * mover[4]) / n2, (X * mover[4] - Y * mover[3]) / n2
        trail = (np.abs(across) < mover[2] + 1) & (np.abs(along) < mover[5] + mover[2] + 1)
        still = {k: v & ~trail for k, v in where.items()}
        where = {**still, "moving": trail}
    out = {"ok": True, "frame": frame["frame"], "patches": len(rows)}
    for name, at in where.items():
        at = at & textured
        v = rows[at]
        # likeness L of a noisy picture: signal/noise = L / sqrt(1 - L^2)
        snr = v[:, 4] / np.sqrt(np.maximum(1e-4, 1 - np.minimum(v[:, 4], .99995) ** 2))
        out[name] = {"n": int(at.sum())} if not at.sum() else {
            "n": int(at.sum()), "alike": r3((v[:, 4] > .8).mean()), "like5": r3(np.percentile(v[:, 4], 5)), "like50": r3(np.median(v[:, 4])), "snr50": r3(np.median(snr)),
            "white": r3(v[:, 9].mean()), "grey": r3(v[:, 8].mean())}
    shift = np.hypot(rows[textured][:, 2], rows[textured][:, 3])
    out["shift95"] = r3(np.percentile(shift, 95) * n * 3024 / W)
    if "out" in o:
        canvas = np.zeros((h, w), np.uint8)
        for x, y, _, _, value, *_ in rows:
            canvas[int(y):int(y) + size, int(x):int(x) + size] = np.uint8(255 * max(0, value))
        Image.fromarray(np.hstack([np.uint8(small), canvas])[::2, ::2]).save(o["out"])
    return out


result = {"chart": chart, "stars": stars, "scene": scene, "pair": pair, "portrait": portrait}[kind]()
print(json.dumps({"picture": picture.split("/")[-1], "size": [W - 2 * cut, H], **result}))
sys.exit(result.get("ok") is False or kind == "chart" and not result["mtf50"])
