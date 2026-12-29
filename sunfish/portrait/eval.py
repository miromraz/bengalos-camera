#!/usr/bin/env python3
"""Image tests of sunfish-faces and sunfish-portrait.

usage: python3 -I eval.py TOOLS_DIR MODELS_DIR DATA_DIR WORK_DIR [faces|portrait|pd|files|bench ...]

Needs numpy and Pillow. Test pictures are fetched into DATA_DIR and never
committed: NASA crew portraits (US government work) and COCO val2017 images
under CC BY, CC BY-SA, "no known restrictions" or US government licences, with
COCO's CC BY 4.0 annotations in DATA_DIR/coco/instances_val2017.json
(http://images.cocodataset.org/annotations/annotations_trainval2017.zip).
RUN_PREFIX (for example "qemu-aarch64") runs the binaries under an emulator.
"""
import hashlib
import io
import json
import os
import shlex
import struct
import subprocess
import sys
import time
import urllib.request

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

TOOLS, MODELS, DATA, WORK = (os.path.abspath(a) for a in sys.argv[1:5])
PARTS = sys.argv[5:] or ['faces', 'portrait', 'files', 'pd', 'bench']
PREFIX = shlex.split(os.environ.get('RUN_PREFIX', ''))
ENV = dict(os.environ, SUNFISH_PORTRAIT_MODELS=MODELS)
FAILED = []

# NASA image library id, number of faces in the picture, sha256 of ~medium.jpg
NASA = [
    ('jsc2025e068207_alt', 1, '91eb3a34ac12c6fe'),
    ('jsc2025e058846_alt', 1, 'c102bfc05f0e659f'),
    ('jsc2016e096719', 1, 'a6dc6675c67d7dfc'),
    ('jsc2025e078605_alt', 1, '3177035d2ef10190'),
    ('jsc2024e061425', 2, 'efbe6b1bcaf799f0'),
    ('jsc2019e022584_alt', 3, '5de775523164ac9b'),
    ('iss004-s-002', 3, '50ca9ca6c14d89b6'),
    ('53585829605_886005b260_o', 4, '4cdf6b0cdcf8307f'),
    ('S83-35017', 6, '686aac38735376fd'),
    ('iss013e49464', 7, '98519c823ee8c570'),
    ('iss075-s-002', 7, '8433e1c7391aa105'),
]


def check(ok, text):
    print(('  ok   ' if ok else '  FAIL ') + text)
    if not ok:
        FAILED.append(text)


def nasa(name, digest):
    path = f'{DATA}/nasa/{name}.jpg'
    if not os.path.exists(path):
        os.makedirs(f'{DATA}/nasa', exist_ok=True)
        urllib.request.urlretrieve(f'https://images-assets.nasa.gov/image/{name}/{name}~medium.jpg', path)
    assert hashlib.sha256(open(path, 'rb').read()).hexdigest().startswith(digest), path
    return Image.open(path).convert('RGB')


def coco():
    """40 pictures of one large person and 40 without people, openly licensed."""
    root = f'{DATA}/coco'
    d = json.load(open(f'{root}/instances_val2017.json'))
    people, crowd = {}, set()
    for a in d['annotations']:
        if a['category_id'] == 1:
            people.setdefault(a['image_id'], []).append(a)
            if a['iscrowd']:
                crowd.add(a['image_id'])
    pos, neg = [], []
    for im in sorted(d['images'], key=lambda i: i['id']):
        if im['license'] not in (4, 5, 7, 8):
            continue
        p = people.get(im['id'], [])
        if not p:
            neg.append(im)
        elif im['id'] not in crowd:
            frac = sorted((a['area'] / im['width'] / im['height'] for a in p), reverse=True)
            if frac[0] >= 0.20 and sum(frac[1:]) < 0.02:
                pos.append(im)

    def fetch(im, sub):
        os.makedirs(f'{root}/{sub}', exist_ok=True)
        path = f"{root}/{sub}/{im['id']:012d}.jpg"
        if not os.path.exists(path):
            urllib.request.urlretrieve(f"http://images.cocodataset.org/val2017/{im['id']:012d}.jpg", path)
        return path

    positives = []
    for im in pos[:40]:
        mask = Image.new('L', (im['width'], im['height']), 0)
        draw = ImageDraw.Draw(mask)
        for a in people[im['id']]:
            for poly in a['segmentation']:
                draw.polygon(poly, fill=255)
        positives.append((fetch(im, 'pos'), np.asarray(mask) > 127))
    negatives = [fetch(im, 'neg') for im in neg[::max(1, len(neg) // 40)][:40]]
    return positives, negatives


def run(tool, args, data=None):
    return subprocess.run(PREFIX + [f'{TOOLS}/{tool}'] + args, input=data, env=ENV,
                          capture_output=True)


# ---- faces ---------------------------------------------------------------

W, H = 2016, 1512


def nv12(img):
    """Full-range BT.601, chroma from every second pixel."""
    a = np.asarray(img, np.float32)
    y = a @ np.array([.299, .587, .114], np.float32)
    s = a[::2, ::2]
    sy = y[::2, ::2]
    uv = np.stack([(s[..., 2] - sy) * .564 + 128, (s[..., 0] - sy) * .713 + 128], axis=-1)
    return np.clip(y + .5, 0, 255).astype(np.uint8).tobytes() + np.clip(uv + .5, 0, 255).astype(np.uint8).tobytes()


def sensor_frame(upright, turn):
    """The 2016x1512 frame for a phone turned so that `turn` degrees clockwise
    make it upright. Returns the frame and the upright canvas placement."""
    cw, ch = (H, W) if turn % 180 else (W, H)
    k = min(cw / upright.width, ch / upright.height)
    fit = upright.resize((round(upright.width * k), round(upright.height * k)), Image.BILINEAR)
    canvas = Image.new('RGB', (cw, ch), (70, 70, 70))
    canvas.paste(fit, ((cw - fit.width) // 2, (ch - fit.height) // 2))
    frame = canvas.rotate(turn, expand=True)  # PIL turns counter-clockwise
    assert frame.size == (W, H)
    return frame


def to_upright(box, turn):
    """A box in frame pixels to the upright canvas of sensor_frame()."""
    x, y, w, h = box
    if turn == 90:
        return (H - y - h, x, h, w)
    if turn == 180:
        return (W - x - w, H - y - h, w, h)
    if turn == 270:
        return (y, W - x - w, h, w)
    return box


def iou(a, b):
    w = min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0])
    h = min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0
    return w * h / (a[2] * a[3] + b[2] * b[3] - w * h)


def detect(frame, frames=1, extra=(), fmt='nv12'):
    data = nv12(frame) if fmt == 'nv12' else frame.convert('L').tobytes()
    p = run('sunfish-faces', ['--width', str(W), '--height', str(H), '--format', fmt, '--hz', '0',
                              *extra], data * frames)
    assert p.returncode == 0, p.stderr
    return [json.loads(line) for line in p.stdout.splitlines()]


def dark(img, level=0.1, sigma=4.0, seed=0):
    a = np.asarray(img, np.float32) * level
    a += np.random.default_rng(seed).normal(0, sigma, a.shape)
    return Image.fromarray(np.clip(a + .5, 0, 255).astype(np.uint8))


def test_faces():
    print('== faces')
    positives, negatives = coco()
    tally = {}
    base = {}
    overlap = []

    def count(case, found, truth):
        t = tally.setdefault(case, [0, 0, 0])
        t[0] += truth
        t[1] += min(found, truth)
        t[2] += max(0, found - truth)

    for name, truth, digest in NASA:
        img = nasa(name, digest)
        upright = detect(sensor_frame(img, 90))[-1]['faces']
        base[name] = [to_upright(f['box'], 90) for f in upright]
        case = 'one face' if truth == 1 else 'several faces'
        count(case, len(upright), truth)
        # Turned phone, rotation unknown to the tool
        for turn in (0, 180, 270):
            last = detect(sensor_frame(img, turn), 20)[-1]
            count('turned %d, --rotate auto' % turn, len(last['faces']), truth)
            if turn != 90:
                # Same canvas only for turns of the same shape
                if turn == 270:
                    for f in last['faces']:
                        b = to_upright(f['box'], turn)
                        overlap.append(max((iou(b, u) for u in base[name]), default=0))
        noisy = detect(sensor_frame(dark(img), 90))[-1]['faces']
        count('dark (10 %) and noisy', len(noisy), truth)
        gray = detect(sensor_frame(img, 90), fmt='gray')[-1]['faces']
        count('GRAY input', len(gray), truth)

    rng = np.random.default_rng(1)
    synthetic = [
        Image.new('RGB', (1200, 1600), (0, 0, 0)),
        Image.fromarray(np.clip(rng.normal(12, 6, (1600, 1200, 3)), 0, 255).astype(np.uint8)),
        Image.fromarray(rng.integers(0, 256, (400, 300, 3), np.uint8)).resize((1200, 1600), Image.NEAREST),
        Image.fromarray(np.tile(np.linspace(0, 255, 1200, dtype=np.uint8), (1600, 1))).convert('RGB'),
        Image.fromarray((((np.indices((1600, 1200)) // 60).sum(0) % 2) * 255).astype(np.uint8)).convert('RGB'),
    ]
    for img in synthetic:
        # 8 frames go through every orientation
        found = sum(len(r['faces']) for r in detect(sensor_frame(img, 90), 8, ['--hold', '0']))
        count('no face: synthetic (noise, flat, pattern)', found, 0)
    dirty = []
    for path in negatives:
        found = max(len(r['faces']) for r in detect(sensor_frame(Image.open(path).convert('RGB'), 90), 8,
                                                      ['--hold', '0']))
        count('no face: COCO without people, all 4 turns', found, 0)
        if found:
            dirty.append(os.path.basename(path))
    for case, (truth, hit, fp) in tally.items():
        print(f'  {case}: faces {truth}, detected {hit}, false positives {fp}')
    print('  pictures without people that gave a detection:', dirty)
    total = sum(t for _, t, _ in NASA)
    check(tally['one face'][1] == 4 and tally['one face'][2] == 0, 'single faces all found, nothing extra')
    check(tally['several faces'][1] >= total - 4 - 2 and tally['several faces'][2] == 0, 'group faces')
    for turn in (0, 180, 270):
        t = tally['turned %d, --rotate auto' % turn]
        check(t[1] >= 0.9 * t[0], f'turned {turn}: {t[1]}/{t[0]}')
    check(tally['dark (10 %) and noisy'][1] >= 0.8 * total, 'dark and noisy')
    check(tally['no face: synthetic (noise, flat, pattern)'][2] == 0, 'synthetic negatives')
    check(tally['no face: COCO without people, all 4 turns'][2] <= 4, 'photo negatives')
    check(np.mean(overlap) > 0.8, 'boxes of a turned phone map to the same place: mean IoU %.2f' % np.mean(overlap))

    # Sensor coordinates: a crop offsets and scales the boxes
    img = nasa(*NASA[0][::2])
    frame = sensor_frame(img, 90)
    a = detect(frame)[-1]['faces'][0]['box']
    b = detect(frame, extra=['--crop', '0,376,4032,2272'])[-1]['faces'][0]['box']
    want = (2 * a[0], 376 + a[1] * 2272 / H, 2 * a[2], a[3] * 2272 / H)
    check(iou(want, b) > 0.95, f'--crop maps {a} to {b}')
    draw = img.copy()
    d = ImageDraw.Draw(draw)
    group = nasa('iss013e49464', '98519c823ee8c570')
    r = detect(sensor_frame(group, 90))[-1]
    k = min(H / group.width, W / group.height)
    ox, oy = (H - round(group.width * k)) // 2, (W - round(group.height * k)) // 2
    d = ImageDraw.Draw(group)
    for f in r['faces']:
        x, y, w, h = to_upright(f['box'], 90)
        d.rectangle([(x - ox) / k, (y - oy) / k, (x + w - ox) / k, (y + h - oy) / k], outline=(0, 255, 0), width=3)
        for px, py in f['landmarks']:
            ux, uy = H - py, px
            d.ellipse([(ux - ox) / k - 2, (uy - oy) / k - 2, (ux - ox) / k + 2, (uy - oy) / k + 2], fill=(255, 0, 0))
    group.save(f'{WORK}/faces_overlay.jpg')

    # Rate limit: 2 s of 15 fps frames, 5 Hz asked
    p = subprocess.Popen(PREFIX + [f'{TOOLS}/sunfish-faces', '--width', str(W), '--height', str(H)],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=ENV)
    data = nv12(frame)
    time.sleep(0.5)
    for _ in range(30):
        p.stdin.write(data)
        p.stdin.flush()
        time.sleep(1 / 15)
    p.stdin.close()
    lines = p.stdout.read().splitlines()
    p.wait()
    if not PREFIX:
        check(8 <= len(lines) <= 13, f'--hz 5 over 2 s gave {len(lines)} results')

    # Shared memory: sequence, then the frame at byte 64
    path = f'{WORK}/shm.frame'
    open(path, 'wb').write(struct.pack('<Q', 2).ljust(64, b'\0') + data)
    p = run('sunfish-faces', ['--width', str(W), '--height', str(H), '--shm', path, '--count', '1'])
    check(p.returncode == 0 and len(json.loads(p.stdout)['faces']) == 1, 'shared memory input')
    check(run('sunfish-faces', ['--width', '10', '--height', '10'], b'').returncode == 1, 'bad size refused')
    check(run('sunfish-faces', ['--width', str(W), '--height', str(H)], data[:1000]).stdout == b'', 'short frame ignored')


# ---- portrait ------------------------------------------------------------

def portrait(src, out, *extra):
    if os.path.exists(out):
        os.remove(out)
    p = run('sunfish-portrait', [src, '-o', out, *extra])
    info = json.loads(p.stdout) if p.stdout.startswith(b'{') else {}
    return p.returncode, info, p.stderr.decode()


def read_mask(path):
    return np.asarray(Image.open(path)) > 127


def test_portrait():
    print('== portrait: mask IoU on COCO (ground truth polygons), negative control')
    positives, negatives = coco()
    out, mask = f'{WORK}/p.jpg', f'{WORK}/mask.pgm'
    ious, written = [], []
    for path, gt in positives:
        code, info, err = portrait(path, out, '--mask', mask)
        assert code in (0, 2), err
        if code == 0:
            m = read_mask(mask)
            written.append((m & gt).sum() / max(1, (m | gt).sum()))
        ious.append(written[-1] if code == 0 else 0.0)
    false = []
    for path in negatives:
        code, info, err = portrait(path, out)
        assert code in (0, 2), err
        if code == 0:
            false.append(os.path.basename(path))
    print(f'  {len(positives)} person pictures: portrait made for {len(written)}, '
          f'IoU of those mean {np.mean(written):.3f} median {np.median(written):.3f}; '
          f'over all (no face = 0) mean {np.mean(ious):.3f}')
    print(f'  {len(negatives)} pictures without people: portrait made for {len(false)} {false}')
    check(np.median(written) >= 0.85 and np.mean(written) >= 0.75, 'mask IoU')
    check(len(false) <= 3, 'false portraits')
    # NASA portraits for a visual check
    for name in ('jsc2025e058846_alt', 'jsc2024e061425', 'iss004-s-002'):
        nasa(name, dict((n, d) for n, _, d in NASA)[name])
        code, info, err = portrait(f'{DATA}/nasa/{name}.jpg', f'{WORK}/portrait_{name}.jpg', '--strength', '0.9')
        print(f'  {name}: {info}')
        check(code == 0 and info.get('subject') == 'person', name)


def test_files():
    print('== files: EXIF, originals, damaged input')
    img = nasa(*NASA[1][::2])
    plain, turned = f'{WORK}/plain.jpg', f'{WORK}/turned.jpg'
    img.save(plain, quality=95)
    exif = Image.Exif()
    exif[0x0112] = 6  # stored pixels need 90 degrees clockwise
    exif[0x010F] = 'Google'
    exif[0x0110] = 'Pixel 4a'
    img.rotate(90, expand=True).save(turned, quality=95, exif=exif, comment=b'kept')
    before = hashlib.sha256(open(turned, 'rb').read()).hexdigest()
    out, m1, m2 = f'{WORK}/out.jpg', f'{WORK}/m1.pgm', f'{WORK}/m2.pgm'
    code, info, err = portrait(turned, out, '--mask', m1)
    check(code == 0 and info['subject'] == 'person', f'turned picture: {code} {err}')

    def app1(path):
        return dict(Image.open(path).applist).get('APP1')

    check(app1(out) == app1(turned) and app1(out) is not None, 'EXIF block is byte identical')
    check(open(out, 'rb').read(4) == b'\xff\xd8\xff\xe1', 'Exif stays the first segment')
    check(Image.open(out).size == Image.open(turned).size, 'size and stored orientation kept')
    check(hashlib.sha256(open(turned, 'rb').read()).hexdigest() == before, 'original unchanged')
    # The small picture that sunfish-shot adds to the Exif block shows the effect too: put in a grey one.
    grey = io.BytesIO()
    Image.new('RGB', (img.height // 8, img.width // 8), (128, 128, 128)).save(grey, 'jpeg')
    block = (b'Exif\0\0MM\0*' + struct.pack('>I', 8) + struct.pack('>HHHIHHI', 1, 0x112, 3, 1, 6, 0, 26) +
             struct.pack('>HHHIIHHIII', 2, 0x201, 4, 1, 56, 0x202, 4, 1, grey.tell(), 0) + grey.getvalue())
    img.rotate(90, expand=True).save(turned, quality=95, exif=block)
    before = hashlib.sha256(open(turned, 'rb').read()).hexdigest()
    code, info, err = portrait(turned, out)
    made = app1(out)
    small = Image.open(io.BytesIO(made[62:]))
    # Through the same JPEG quality, which alone costs 4.4 here; without the effect it is 4.7 off.
    full = io.BytesIO()
    Image.open(out).convert('RGB').resize(small.size, Image.BOX).save(full, 'jpeg', quality=69)
    off = np.abs(np.asarray(small, float) - np.asarray(Image.open(full), float)).mean()
    check(code == 0 and made[:54] == block[:54] and struct.unpack('>I', made[54:58])[0] == len(made) - 62 and
          max(small.size) == max(img.size) // 8 and off < 2.5, f'thumbnail made again: {small.size}, off by {off:.2f}')
    portrait(plain, f'{WORK}/out2.jpg', '--mask', m2)
    a, b = read_mask(m1), np.rot90(read_mask(m2))
    check((a & b).sum() / (a | b).sum() > 0.97, 'Exif orientation used: IoU with upright %.3f' % ((a & b).sum() / (a | b).sum()))

    for other in (turned, f'{WORK}/./turned.jpg'):
        p = run('sunfish-portrait', [turned, '-o', other])
        check(p.returncode == 1 and hashlib.sha256(open(turned, 'rb').read()).hexdigest() == before,
              'refuses to overwrite the input')
    link = f'{WORK}/link.jpg'
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(turned, link)
    check(run('sunfish-portrait', [turned, '-o', link]).returncode == 1, 'refuses a link to the input')

    cut = f'{WORK}/cut.jpg'
    open(cut, 'wb').write(open(plain, 'rb').read()[:20000])
    for bad in (cut, f'{WORK}/missing.jpg'):
        code, info, err = portrait(bad, out)
        check(code == 1 and not os.path.exists(out), f'{os.path.basename(bad)}: error, nothing written')
    # Padding before the end marker, as some hardware encoders write it
    padded = f'{WORK}/padded.jpg'
    data = open(plain, 'rb').read()
    open(padded, 'wb').write(data[:-2] + b'\0' * 64 + data[-2:])
    os.chmod(padded, 0o600)
    code, info, err = portrait(padded, out)
    check(code == 0, f'harmless libjpeg warning accepted {err}')
    check(code == 0 and os.stat(out).st_mode & 0o777 == 0o600, 'output keeps the file mode of the input')
    check(portrait(plain, out, '--strength', '2')[0] == 1, 'strength out of range refused')
    check(portrait(plain, out, '--depth', plain)[0] == 1, 'wrong PD size refused')
    portrait(plain, out, '--strength', '0')
    diff = np.abs(np.asarray(Image.open(out), np.int16) - np.asarray(Image.open(plain), np.int16))
    check(diff.mean() < 1.5, 'strength 0 keeps the picture, mean difference %.2f' % diff.mean())
    check([f for f in os.listdir(WORK) if '.jpg.' in f] == [], 'no temporary files left')


# ---- dual pixel depth, end to end ----------------------------------------

def pd_frame(disparity, noise=3.0, seed=3):
    """Binned RAW10 PD frame (2528 x 378) of a textured scene. `disparity` is a
    function of the view column 0..1007 giving full-frame pixels."""
    rng = np.random.default_rng(seed)
    # Sinusoids, so that any sub-pixel shift is exact
    fx, fy = rng.uniform(.05, 1.6, 24), rng.uniform(-.75, .8, 24)
    phase = rng.uniform(0, 2 * np.pi, 24)
    x = np.arange(1008)
    y = np.arange(378)

    def texture(pos):
        v = np.full((378, 1008), 300.0)
        for a, b, c in zip(fx, fy, phase):
            v += 40 * np.sin(a * pos[None, :] + b * y[:, None] + c)
        return np.maximum(v, 0)

    left = texture(x.astype(float))
    right = texture(x - np.array([disparity(c) for c in x]) / 4)
    v = np.empty((378, 2016))
    v[:, 0::2], v[:, 1::2] = left, right
    v = np.clip(v + 64 + rng.normal(0, noise, v.shape), 0, 1023).round().astype(np.uint16)
    g = v.reshape(378, 504, 4)
    packed = np.empty((378, 504, 5), np.uint8)
    packed[..., :4] = g >> 2
    packed[..., 4] = sum((g[..., i] & 3) << (2 * i) for i in range(4))
    return np.pad(packed.reshape(378, 2520), ((0, 0), (0, 8))).tobytes()


def test_pd():
    print('== dual-pixel depth, end to end on a synthetic scene without a face')
    rng = np.random.default_rng(5)
    cells = rng.integers(40, 200, (189, 252), np.uint8)
    scene = Image.fromarray(cells).resize((4032, 3024), Image.NEAREST).convert('RGB')
    src, out, pd = f'{WORK}/scene.jpg', f'{WORK}/scene_out.jpg', f'{WORK}/scene.pd'
    scene.save(src, quality=97)
    # Subject in the middle fifth; farther to the right of it step by step
    bands = [1.2, 0.6, 0.0, 0.9, 2.6]
    open(pd, 'wb').write(pd_frame(lambda c: bands[min(4, c * 5 // 1008)]))
    code, info, err = portrait(src, out, '--depth', pd, '--strength', '0.3')
    print(' ', info)
    check(code == 0 and info.get('subject') == 'depth' and info.get('depth') == 'used', f'depth subject {err}')

    def sharp(path, band):
        a = np.asarray(Image.open(path).convert('L'), np.float32)[300:-300, band * 4032 // 5 + 200:(band + 1) * 4032 // 5 - 200]
        return float(np.mean(np.diff(a, axis=1) ** 2))

    ratio = [sharp(out, b) / sharp(src, b) for b in range(5)]
    print('  sharpness kept per band (disparity %s): %s' % (bands, ' '.join('%.3f' % r for r in ratio)))
    check(ratio[2] > 0.9, 'subject stays sharp')
    check(ratio[2] >= ratio[1] > ratio[3] > ratio[0] > ratio[4], 'blur grows with depth difference')
    check(ratio[0] < ratio[1], 'the other side too')
    open(pd, 'wb').write(pd_frame(lambda c: 0.5))
    code, info, err = portrait(src, out, '--depth', pd)
    check(code == 2 and not os.path.exists(out), f'negative control, flat scene: {info}')
    open(pd, 'wb').write(np.random.default_rng(9).integers(15, 17, 2528 * 378, np.uint8).tobytes())
    code, info, err = portrait(src, out, '--depth', pd)
    check(code == 2 and info.get('depth') == 'unsure', f'negative control, black PD frame: {info}')
    real = os.environ.get('DARK_PD')  # a private capture, never committed
    if real:
        code, info, err = portrait(src, out, '--depth', real)
        check(code == 2 and info.get('depth') == 'unsure', f'negative control, real dark PD frame: {info}')


def test_bench():
    print('== 12 MP timing and peak RSS on this machine')
    img = nasa(*NASA[0][::2])
    canvas = Image.new('RGB', (4032, 3024), (60, 70, 90))
    fit = img.resize((2418, 3024), Image.LANCZOS)
    canvas.paste(fit, (807, 0))
    src, pd = f'{WORK}/bench12.jpg', f'{WORK}/bench.pd'
    canvas.save(src, quality=95)
    open(pd, 'wb').write(pd_frame(lambda c: 0.0 if 250 < c < 750 else 2.0))
    for label, extra in (('mask only', []), ('with depth', ['--depth', pd])):
        for threads in ('1', '2'):
            t = time.time()
            code, info, err = portrait(src, f'{WORK}/bench_out.jpg', *extra, '--threads', threads, '--strength', '1')
            print(f"  {label}, {threads} thread(s): {time.time() - t:.2f} s wall, {info.get('ms')} ms, "
                  f"peak {info.get('peak_rss_mb')} MB")
            check(code == 0, f'{label} {err}')
    p = detect(sensor_frame(img, 90), 20)
    print('  sunfish-faces, one thread: median %.1f ms per frame' % np.median([r['ms'] for r in p]))


os.makedirs(WORK, exist_ok=True)
for part in PARTS:
    globals()['test_' + part]()
print('FAILED: %d %s' % (len(FAILED), FAILED) if FAILED else 'all image checks passed')
sys.exit(bool(FAILED))
