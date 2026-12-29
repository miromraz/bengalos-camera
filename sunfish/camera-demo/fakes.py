#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Stand-ins for the sunfish-* helpers, controlled by files in $HOME. Tests only."""
from pathlib import Path

import camera
from camera import GdkPixbuf, GLib

HEAD = '''#!/usr/bin/python3
import json, os, shutil, signal, socket, sys, time
from pathlib import Path
root = Path(os.environ["HOME"])
def mode(name):
    return (root / name).exists()
def record(line):
    with (root / "runs").open("a") as f:
        print(line, file=f)
'''

SHOT = HEAD + '''
def released(what):
    print("[1:02:03.4] [7] INFO Camera camera_manager.cpp:220 libcamera", file=sys.stderr)
    print("Camera released. " + what, file=sys.stderr, flush=True)
if sys.argv[1:] == ["--help"]:
    print((root / "flags").read_text(), file=sys.stderr)
    sys.exit(2)
out = Path(sys.argv[-1])
# Exit 2 where the real tool prints its usage: unlisted or repeated options, bad values.
rest, seen = sys.argv[1:-1], {}
while rest:
    name = rest.pop(0)
    count = {"--ev-thirds": 1, "--shadows": 1, "--zoom": 1, "--flash": 1, "--focus-window": 3,
             "--lens": 1, "--exposure": 2, "--face": 4, "--ring": 3}.get(name, 0)
    if name in seen and name != "--face" or f"[{name}" not in (root / "flags").read_text() or len(rest) < count:
        sys.exit(2)
    seen[name], rest = rest[:count], rest[count:]
if "--tripod" in seen and "--night" not in seen or "--front" in seen and {"--focus-window", "--lens", "--focus-locked"} & set(seen):
    sys.exit(2)
if seen.get("--flash", ["off"]) != ["off"] and ("--front" in seen or "--night" in seen):
    sys.exit(2)
for name, low, high in (("--zoom", 1, 7), ("--lens", -5, 20), ("--exposure", 1, 1e6), ("--shadows", -2, 2), ("--ev-thirds", -6, 6)):
    if name in seen and not low <= float(seen[name][0]) <= high:
        sys.exit(2)
if "--ring" in seen and ("--night" in seen or seen.get("--flash", ["on"]) != ["on"]):
    sys.exit(2)
record("shot " + " ".join(sys.argv[1:-1]))
if "--ring" in seen:
    frames, down, up = map(int, seen["--ring"])
    assert 0 < down <= up <= time.monotonic_ns()
    with socket.socket(fileno=frames) as sock:
        got = 0
        if "--flash" in seen:
            if mode("light-fail"):
                sys.exit(1)
            print("Flash light on", file=sys.stderr, flush=True)
            began = time.monotonic()
            record("light on")
            if mode("light-dies"):
                time.sleep(.3)
                os.kill(os.getpid(), signal.SIGKILL)
            asked = sock.recv(100)
            got = 0 if asked == b"b" else 1
            first = asked and sock.recv(100)
            record(f"light off after {time.monotonic() - began:.2f} {'with' if first else 'without'} frames")
            if not first:
                sys.exit(1)
            assert asked == b"b"
            got = 1
        while sock.recv(100):
            got += 1
        record(f"ring {got}")
        time.sleep(.1)
    if mode("ring-fail"):
        sys.exit(1)
signal.signal(signal.SIGTERM, lambda *_: (record("told to end"), os._exit(1)))
if "--night" in sys.argv:
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    done = 0
    for i in range(1, 16):
        if stop:
            break
        time.sleep(.2)
        done = i
        if i % 2 == 0:  # merging lags the capture
            print(f"NIGHT frame {i // 2}/15 exposure_ms=66.6", flush=True)
    print(f"NIGHT captured {done}", flush=True)
    if mode("release-late"):
        time.sleep(1)
    released(f"Finishing {done} frames")
    for i in range(done // 2 + 1, done + 1):
        time.sleep(.1)
        print(f"NIGHT frame {i}/{done} exposure_ms=66.6", flush=True)
    record(f"night frames={done} interrupted={bool(stop)}")
if mode("shot-hang"):
    time.sleep(60)
if "--night" not in sys.argv:
    time.sleep(.3)
    released("Merging 6 frames")
    time.sleep(.1)  # merging takes seconds; ended at once, its last line may come too late
if mode("merge-slow"):
    time.sleep(3)
if mode("merge-busy"):
    end = time.monotonic() + 5
    while time.monotonic() < end:
        pass
if mode("shot-fail"):
    out.write_bytes(b"partial")
    sys.exit(1)
shutil.copy(root / "still.jpg", out)
if mode("raw-fail"):
    sys.exit(1)
if "--raw" in sys.argv:
    out.with_suffix(".dng").write_bytes(b"dng")
'''

PORTRAIT = HEAD + '''
source, out = Path(sys.argv[1]), Path(sys.argv[sys.argv.index("-o") + 1])
record("portrait " + " ".join(sys.argv[4:]))
if mode("portrait-nobody"):
    sys.exit(2)
assert source.is_file()
if mode("portrait-hang"):
    time.sleep(60)
if mode("portrait-fail"):
    sys.exit(1)
shutil.copy(source, out)
'''

PANO = HEAD + r'''
# The command line and both protocols of PANO.md / pano_main.cpp.
USAGE = ("usage: sunfish-pano DIR|- -o OUT.jpg [--sphere|--film] [--focal-px F] [--max-input PX]\n"
         "                    [--max-width PX] [--no-exposure] [--no-crop]\n"
         "       sunfish-pano --plan [--sphere] [--hfov DEG] [--vfov DEG] [--sweep DEG]\n"
         "       sunfish-pano --guide DIR [--sphere] [--calibration FILE] [--hfov ..] [--sweep ..]\n"
         "       sunfish-pano --replay FILE   (a sweep-*.jsonl from BENGALOS_CAMERA_LOG_DIR)\n")
def usage():
    sys.stderr.write(USAGE)
    sys.exit(2)
def emit(**message):
    print(json.dumps(message), flush=True)
def fail(why):
    emit(ok=False, error=why)
    sys.exit(1)
rest, flags, values, source = sys.argv[1:], [], {}, None
while rest:
    arg = rest.pop(0)
    if arg in ("--sphere", "--film", "--plan", "--guide", "--no-exposure", "--no-crop"):
        flags.append(arg)
    elif arg in ("-o", "--focal-px", "--max-input", "--max-width", "--hfov", "--vfov",
                 "--sweep", "--calibration") and rest:
        values[arg] = rest.pop(0)
    elif source is None and (arg == "-" or not arg.startswith("-")):
        source = arg
    else:
        usage()
hfov, vfov = float(values.get("--hfov", 51.6)), float(values.get("--vfov", 65.6))
sweep = float(values.get("--sweep", 360))
if not (10 < hfov < 150 and 10 < vfov < 150 and 30 <= sweep <= 360):
    usage()
targets = [{"id": i, "yaw": 30 * i, "pitch": 0} for i in range(4 if "--sphere" in flags else 3)]
plan = targets if "--sphere" in flags else []  # a panorama has no fixed targets
if "--plan" in flags:
    emit(type="plan", hfov=hfov, vfov=vfov, targets=plan)
    sys.exit(0)
if "--guide" in flags and source is not None:
    record("guide " + " ".join(flags + list(values)))
    directory, done, asked, samples = Path(source), [], None, 0
    log = (directory / "frames.jsonl").open("a")
    grabbed, films = None, 0
    emit(type="plan", hfov=hfov, vfov=vfov, targets=plan)
    for line in sys.stdin:
        if line.startswith("{"):
            reply = json.loads(line)
            if "frame" in reply and not plan and targets:
                path = directory / reply["frame"]
                assert path.read_bytes()[:2] == b"\xff\xd8" and "/" not in reply["frame"]
                assert abs(time.clock_gettime_ns(time.CLOCK_BOOTTIME) - int(reply["t"])) < 3e9
                films += 1
                if films % 4 or not samples or mode("guide-silent") or (mode("guide-slow") and len(done) >= 2):
                    path.unlink()
                else:
                    done.append(len(done))
                    print(json.dumps({"file": reply["frame"], "yaw": 3 * len(done), "pitch": 0, "roll": 0}),
                          file=log, flush=True)
                    if not mode("guide-mute") or len(done) < 2:
                        emit(type="strip", angle=3.0 * len(done), pitch=1.0, file=reply["frame"])
            if "grabbed" in reply:
                grabbed = reply["grabbed"]
            if "captured" in reply and reply["captured"] == asked:
                assert grabbed == asked
                assert (directory / reply["file"]).read_bytes()[:2] == b"\xff\xd8"
                print(json.dumps({"file": reply["file"], "yaw": 30 * asked, "pitch": 0,
                                  "roll": 0}), file=log, flush=True)
                done.append(asked)
                asked, samples = None, 0
            if "failed" in reply:
                asked, samples = None, 0
            if "done" in reply:
                break
            continue
        fields = line.split()
        if len(fields) != 5 or fields[0] != "g" or mode("guide-silent"):
            continue
        samples += 1
        left = [t["id"] for t in targets if t["id"] not in done]
        if asked is None and not left:
            emit(type="done", captured=len(done), reason="complete")
            targets = []
        elif targets and samples % 5 == 0:
            if plan:
                emit(type="aim", yaw=0, pitch=0, roll=0, speed=1.0, ring=0.5, hint="move",
                     dots=[{"id": i, "dx": 12.0 + 6 * i, "dy": -3.0, "off": 12.0 + 6 * i} for i in left])
            else:
                hints = ["turn"] + ["move", "slow down", "roll", "tilt", "back"][:4 * len(done) + 1]
                hint = hints[samples // 5 % len(hints)]
                emit(type="sweep", hint=hint, strong=samples % 10 == 0 and hint not in ("turn", "move"),
                     warn="tilt" if hint == "turn" else hint if samples % 10 == 0 and hint != "move" else "",
                     angle=30.0 * len(done), vertical=False, roll=2.0, lean=2.0, tilt=3.0, back=4.0,
                     rate=30.0, limit=25.0)
            if plan and asked is None and samples >= 20 and not (mode("guide-slow") and len(done) >= 2):
                asked = left[0]
                emit(type="capture", target=asked, yaw=0, pitch=0, roll=0)
    record(f"guided {len(done)}")
    sys.exit(0)
if source is None or "-o" not in values:
    usage()
record(f"pano sphere={'--sphere' in flags} film={'--film' in flags} focal={values.get('--focal-px')}")
for _ in range(600):
    if not mode("pano-hang"):
        break
    time.sleep(.1)
if mode("pano-fail"):
    fail("not enough matches")
listing = Path(source) / "frames.jsonl"
if listing.exists():
    frames = [Path(source) / json.loads(line)["file"] for line in listing.read_text().split("\n")
              if line]
else:
    frames = sorted(p for p in Path(source).iterdir() if p.suffix.lower() in (".jpg", ".jpeg"))
if not 2 <= len(frames) <= 100:
    fail("need 2 to 100 frames")
assert all(p.read_bytes()[:2] == b"\xff\xd8" for p in frames)
record(f"stitched {len(frames)}")
shutil.copy(frames[0], values["-o"])
emit(ok=True, width=640, height=480, frames=len(frames), matches=50, reprojection_rms_px=0.5,
     coverage=1.0, focal_px=float(values.get("--focal-px", 1564)), seconds=0.1)
'''

IMU = HEAD + '''
if sys.argv[1:] != ["--rate", "100"]:
    sys.exit(2)
if mode("imu-fail"):
    print("sunfish-imu: no sensor", file=sys.stderr)
    sys.exit(1)
print("# sunfish-imu 1 clock=boottime map=qtimer offset_ns=0", flush=True)
while True:
    now = time.monotonic_ns()
    x, y, z = (root / "gravity").read_text().split() if mode("gravity") else ("9.81", "0", "0")
    print(f"a {now} {x} {y} {z}", flush=True)
    print(f"g {now} {1 if mode('imu-turn') else 0} 0 0", flush=True)
    time.sleep(.01)
'''

FACES = HEAD + '''
args = dict(zip(sys.argv[1::2], sys.argv[2::2]))
assert args["--format"] == "gray" and args["--rotate"] == "auto"
size = int(args["--width"]) * int(args["--height"])
count = 0
while True:
    frame = sys.stdin.buffer.read(size)
    if len(frame) < size:
        break
    count += 1
    if mode("faces-die") and count > 2:
        sys.exit(1)
    if count % 3 == 0:  # like the real one, not every frame is examined
        print(json.dumps({"faces": [{"id": 1, "box": [90, 120, 135, 180], "score": 0.9}]}),
              flush=True)
'''

FLAGS = ("Usage: sunfish-shot [--front] [--raw] [--ev-thirds N] [--focus-window X Y SIDE] "
         "[--night [--tripod]] [--wide] [--zoom R] [--shadows EV] [--flash on|auto|off] "
         "[--lens D] [--focus-locked] [--exposure US GAIN] [--face X Y W H]... OUTPUT.jpg")
RING_FLAGS = FLAGS.replace("OUTPUT", "[--ring FD DOWN_NS UP_NS] OUTPUT")
OLD_FLAGS = ("Usage: sunfish-shot [--front] [--raw] [--ev-thirds N] "
             "[--focus-window X Y SIDE] OUTPUT.jpg [CALIBRATION.json]")


def install(root, flags=FLAGS, helpers=("portrait", "pano", "faces", "imu")):
    """Point the app at fakes under root. Absent helpers stay absent."""
    root = Path(root)
    bin_ = root / "bin"
    bin_.mkdir(exist_ok=True)
    (root / "flags").write_text(flags)
    for name, attribute, text in (("shot", "BURST_PROGRAM", SHOT),
                                  ("portrait", "PORTRAIT_PROGRAM", PORTRAIT),
                                  ("pano", "PANO_PROGRAM", PANO),
                                  ("faces", "FACES_PROGRAM", FACES),
                                  ("imu", "IMU_PROGRAM", IMU)):
        path = bin_ / ("sunfish-" + name)
        if name == "shot" or name in helpers:
            path.write_text(text)
            path.chmod(0o700)
        setattr(camera, attribute, str(path))
    # A colour gradient, so thumbnails and stitched outputs can be looked at.
    width, height = 640, 480
    pixels = b"".join(bytes((x * 255 // width, y * 255 // height, 128))
                      for y in range(height) for x in range(width))
    image = GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(pixels), GdkPixbuf.Colorspace.RGB,
                                            False, 8, width, height, width * 3)
    image.savev(str(root / "still.jpg"), "jpeg", [], [])
    camera.FRONT_CALIBRATION = root / "calibration"
    camera.FRONT_CALIBRATION.touch()
    camera.REAR_CALIBRATION = root / "rear calibration"
    camera.REAR_CALIBRATION.touch()
    camera.FOCUS_PROFILE = root / "af.json"
    camera.VIDEO_MODES = root / "video-modes.json"
    camera.EIS_CALIBRATION = root / "eis.cal"  # absent: no stabiliser
    camera.EIS_TUNING = root / "eis.tuning"
    camera.EIS_TUNING.touch()
