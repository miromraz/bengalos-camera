# SPDX-License-Identifier: GPL-3.0-or-later
"""How steady a clip is.   usage: judge_video.py CLIP.mp4 [SKIP_SECONDS=1]
Movement of the whole picture from frame to frame, by phase correlation of the middle, in pixels of the clip:
jitter: rms of what is left of the path after its one-second mean (what the eye sees as shaking), jump: rms change of speed from
frame to frame, wobble: rms difference between the movement of the upper and the lower half (rolling shutter), lost: share of frames whose
match stands less than 10 sigma out of the noise. Prints one JSON line."""
import json
import subprocess
import sys

import numpy as np

clip, skip = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 1
info = json.loads(subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v", "-show_entries", "stream=width,height,avg_frame_rate:stream_side_data=rotation",
                                  "-of", "json", clip], capture_output=True, text=True, check=True).stdout)["streams"][0]
W, H = info["width"], info["height"]
a, b = map(int, info["avg_frame_rate"].split("/"))
fps, k = a / b, 2
w, h = W // k, H // k
raw = subprocess.run(["ffmpeg", "-v", "error", "-noautorotate", "-ss", str(skip), "-i", clip, "-vf", f"scale={w}:{h}:flags=area", "-f", "rawvideo", "-pix_fmt", "gray", "-"],
                     capture_output=True, check=True).stdout
film = np.frombuffer(raw, np.uint8).reshape(-1, h, w)


def shift(a, b, box):
    """Movement from a to b inside the box, and how sure it is."""
    y, x, m, n = box
    a, b = (v[y:y + m, x:x + n].astype(np.float32) for v in (a, b))
    win = np.outer(np.hanning(m), np.hanning(n))
    A, B = (np.fft.rfft2((v - v.mean()) * win) for v in (a, b))
    c = np.conj(A) * B
    c = np.fft.irfft2(c / (abs(c) + 1e-3 * abs(c).max()), (m, n))
    j, i = np.unravel_index(c.argmax(), c.shape)

    def fine(p, q, r):
        d = p - 2 * q + r
        return 0 if d >= 0 else (p - r) / (2 * d)
    dy, dx = j + fine(c[j - 1, i], c[j, i], c[(j + 1) % m, i]), i + fine(c[j, i - 1], c[j, i], c[j, (i + 1) % n])
    return (dx - n if dx > n / 2 else dx) * k, (dy - m if dy > m / 2 else dy) * k, float(c[j, i] / c.std())


m, n = h // 2, w // 2
whole = np.array([shift(p, q, (h // 4, w // 4, m, n)) for p, q in zip(film, film[1:])])
up = np.array([shift(p, q, (0, w // 4, m, n)) for p, q in zip(film, film[1:])])
down = np.array([shift(p, q, (h - m, w // 4, m, n)) for p, q in zip(film, film[1:])])
path = np.vstack([[0, 0], np.cumsum(whole[:, :2], 0)])
r = round(fps) | 1
edge = np.pad(path, ((r // 2, r // 2), (0, 0)), mode="edge")
mean = np.stack([np.convolve(edge[:, i], np.ones(r) / r, "valid") for i in (0, 1)], 1)
rms = lambda v: round(float(np.sqrt((v ** 2).sum(1).mean())), 3)
inner = slice(r // 2, -(r // 2))
print(json.dumps({"clip": clip.rsplit("/", 1)[-1], "size": [W, H], "fps": round(fps, 2), "frames": len(film), "jitter": rms((path - mean)[inner]),
                  "jump": rms(np.diff(whole[:, :2], axis=0)), "wobble": rms(up[:, :2] - down[:, :2]), "lost": round(float((whole[:, 2] < 10).mean()), 3)}))
