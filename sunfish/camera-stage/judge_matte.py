# SPDX-License-Identifier: GPL-3.0-or-later
"""How well sunfish-portrait cuts people out, against mattes drawn by hand.
usage: judge_matte.py PORTRAIT_PROGRAM MODELS DIR [JOBS]    DIR has NAME-image.jpg and NAME-mask.png (AIM-500's portraits, MIT)
Prints one line a picture and the medians: iou (over half opaque), mae (mean error, 0 to 1), band (the same within 1 % of the
width of the true edge, where hair is), white and hole (parts of the background kept sharp, of the person blurred)."""
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

tool, models, folder = sys.argv[1:4]
jobs = int(sys.argv[4]) if len(sys.argv) > 4 else 3


def one(path):
    truth = Image.open(str(path).replace("-image.jpg", "-mask.png")).convert("L")
    with tempfile.TemporaryDirectory() as d:
        done = subprocess.run([tool, str(path), "-o", d + "/o.jpg", "--mask", d + "/m.pgm", "--models", models], capture_output=True, text=True,
                              env={**os.environ, "OMP_NUM_THREADS": "4"})
        if done.returncode:
            return path.name, done.returncode, (done.stderr.strip().splitlines() or [""])[-1][:80]
        got = Image.open(d + "/m.pgm").convert("L")
    side = max(3, round(truth.width * .01)) | 1
    wide = np.asarray(truth.filter(ImageFilter.MaxFilter(side)), float) - np.asarray(truth.filter(ImageFilter.MinFilter(side)), float) > 25
    a, b = np.asarray(got.resize(truth.size, Image.BILINEAR), float) / 255, np.asarray(truth, float) / 255
    on, real = a > .5, b > .5
    e = abs(a - b)
    return path.name, 0, ((on & real).sum() / max(1, (on | real).sum()), e.mean(), e[wide].mean(), (a * (b < .02) * ~wide).sum() / real.sum(), ((1 - a) * (b > .98) * ~wide).sum() / real.sum())


with ThreadPoolExecutor(jobs) as pool:
    rows = list(pool.map(one, sorted(Path(folder).glob("*-image.jpg"))))
good = np.array([v for _, code, v in rows if not code])
for name, code, v in rows:
    print(name, f"exit {code} {v}" if code else " ".join(f"{k} {x:.3f}" for k, x in zip(("iou", "mae", "band", "white", "hole"), v)))
print(f"{len(good)} of {len(rows)} cut out;", " ".join(f"{k} {x:.3f}" for k, x in zip(("iou", "mae", "band", "white", "hole"), np.median(good, 0))),
      "| worst tenth:", " ".join(f"{k} {x:.3f}" for k, x in zip(("iou", "mae", "band"), [np.percentile(good[:, 0], 10), *np.percentile(good[:, 1:3], 90, 0)])))
