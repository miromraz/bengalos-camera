# SPDX-License-Identifier: GPL-3.0-or-later
"""The guide's orientation of every frame against where stage-film knows it was. usage: hints.py DIR (kept with KEEP=1)"""
import json
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R
truth = {}
for line in open(sys.argv[1] + "/truth.txt"):
    name, t, w, x, y, z = line.split()
    truth[name] = R.from_quat([float(x), float(y), float(z), float(w)])
rows = []
for line in open(sys.argv[1] + "/frames/frames.jsonl"):
    f = json.loads(line)
    # world: x right, y down, z ahead; yaw right, pitch up, roll clockwise (pano::fromYpr)
    q = R.from_euler("YXZ", [f["yaw"], f["pitch"], f["roll"]], degrees=True)
    rows.append((f["file"], q, truth[f["file"]]))
first = rows[len(rows) // 2]
e = np.array([(R.from_euler("Y", 0) * q * t.inv()).as_rotvec(degrees=True) for _, q, t in rows])    # error about the world's axes: x pitch, y yaw, z
e[:, 1] -= e[0, 1]
for i in range(0, len(rows), max(1, len(rows) // 24)):
    print(rows[i][0], "yaw %.1f" % rows[i][2].as_euler("YXZ", degrees=True)[0], "error pitch %.2f yaw %.2f roll %.2f" % tuple(e[i]))
d = np.diff(e, axis=0)
print("largest step between frames, degrees:", np.abs(d).max(0).round(3), "at", [rows[i][0] for i in np.abs(d).argmax(0)])
