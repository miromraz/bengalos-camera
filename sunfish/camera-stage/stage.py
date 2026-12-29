# SPDX-License-Identifier: GPL-3.0-or-later
"""Pixel 4a, as a regular user: the installed camera app in front of a test scene, see README.md.
usage: stage.py OUT < steps    each line one step in JSON: {"name", "kind", "scene", "move", "stage": {property: value}, "raw": {key: value}, ...}
stage: properties of stagecam, for the viewfinder and videos. raw: settings of paint.hpp, for photos; without it a photo shows what
the sensor sees.
pair: the viewfinder and the photo of one moment; "pattern": N shows the sensor's own test picture, the same for both. With a scene too the exposure
control still measures the test picture, and both show the scene as this exposure would see it; "level": what 1.0 of the scene is of full scale then.
"meter": what the viewfinder is told of the scene, the photo finds it itself: for each exposure time (ms) short and long target
in ms x gain, dark share and level (stage-meter).
Prints RESULT lines; exit 0 only if every step came to its end. Whether the pictures are right is judged elsewhere."""
import fcntl
import json
import math
import os
import re
import struct
import subprocess
import sys
import time
import traceback
from pathlib import Path

assert b"Pixel 4a" in Path("/proc/device-tree/model").read_bytes()
HERE, OUT = Path(__file__).resolve().parent, Path(sys.argv[1]).resolve()
STEPS = [json.loads(line) for line in sys.stdin if line.strip() and line[0] != "#"]
os.environ["GST_PLUGIN_PATH_1_0"] = f"{HERE}:{HERE}/next/lc/lib/aarch64-linux-gnu/gstreamer-1.0"    # and the elements of the next release
os.environ["STAGE"] = SHM = f"/camera-stage-{os.getpid()}"
PHOTOS = Path(os.environ["APP_PHOTOS"])
NEXT = HERE / "next"    # what a session brings of the coming release: camera.py, sunfish-shot, sunfish-pano; the rest is installed
if any(step["kind"] == "look" for step in STEPS):
    os.environ["LIBCAMERA_LOG_LEVELS"] = "IPACamss:DEBUG,IPAManager:DEBUG"    # one line a frame: what the exposure control made of the faces
sys.path.insert(0, "/usr/libexec/bengalos-camera")
if (NEXT / "camera.py").is_file():
    sys.path.insert(0, str(NEXT))
import camera    # noqa: E402

GLib, Gst = camera.GLib, camera.Gst
bad, frames, patience = [], [0], 60
camera.CameraWindow._hide = lambda *_: False    # a locked phone would give the camera back
person = subprocess.Popen([HERE / "stage-person", SHM, "--arm", "0.4"], stdin=subprocess.PIPE, text=True, bufsize=1)
journal = open(OUT / "journal.jsonl", "w", buffering=1)
now = {"scene": "", "stage": {}}


def note(**what):
    journal.write(json.dumps({"t": time.clock_gettime_ns(time.CLOCK_BOOTTIME), **what}) + "\n")


def say(ok, *a):
    print("RESULT", "ok  " if ok else "FAIL", *a, flush=True)
    note(result=" ".join(map(str, a)), ok=bool(ok))
    if not ok:
        bad.append(a)


def move(command):
    person.stdin.write(command + "\n")
    note(move=command)


# --- in front of the app: another picture, another motion sensor

plain_launch, plain_value, plain_message = Gst.parse_launch, camera.CameraView.sensor_value, camera.CameraWindow._guide_message


def dress(element):
    # From the full array the picture is read three times as slowly: 3024 lines of 8832 clocks at 840 MHz (imx363.c),
    # against 1512 of 3144 at 464 MHz.
    values = {"stage": SHM, "truth": str(OUT / "truth.txt"), "readout-ms": now.get("readout", 31.8), **now["stage"]}
    for name, value in values.items():
        element.set_property(name, value)
    element.set_property("scene", now["scene"] and str(HERE / now["scene"]))


def launch(description, *rest):
    pipeline = plain_launch(re.sub(r"(libcamerasrc name=sensor .*? ! video/x-raw[^!]*)!", r"\1! stagecam name=stage !", description, count=1), *rest)
    if stage := pipeline.get_by_name("stage"):
        dress(stage)
    note(pipeline=description)
    return pipeline


def value(view, name):
    fixed = now["stage"].get("exposure-ms")
    return fixed * 1000 if name == "exposure-time" and fixed and now["scene"] else plain_value(view, name)


def message(window, sweep, what):
    note(guide={k: v for k, v in what.items() if k != "picture"})
    if what.get("type") == "aim":
        dots = sorted(what["dots"], key=lambda d: d["dx"] ** 2 + d["dy"] ** 2)
        person.stdin.write(f"dot {dots[0]['dx']} {dots[0]['dy']}\n" if dots else "nodot\n")
    return plain_message(window, sweep, what)


Gst.parse_launch, camera.CameraView.sensor_value, camera.CameraWindow._guide_message = launch, value, message
camera.IMU_PROGRAM = str(HERE / "stage-imu")
if not camera.EIS_CALIBRATION.is_file():
    camera.EIS_CALIBRATION = OUT / "eis.cal"    # what the simulated person's phone is: the program's own defaults
    camera.EIS_CALIBRATION.write_text("version 2\nstream 180\noffset_ms -5.0\n")
for name in ("BURST_PROGRAM", "PANO_PROGRAM", "PORTRAIT_PROGRAM"):
    if (own := NEXT / Path(getattr(camera, name)).name).is_file():
        setattr(camera, name, str(own))
print("app", camera.__file__, "programs", camera.BURST_PROGRAM, camera.PANO_PROGRAM, flush=True)
PLAIN_SHOT = camera.BURST_PROGRAM
os.environ["STAGE_RAW"] = str(OUT / "raw.conf")


def show(w, step):
    now["scene"], now["stage"] = step.get("scene", ""), step.get("stage", {})
    if stage := w.view._element("stage"):
        dress(stage)


# --- steps

def ready(w):
    return w.state == "running" and w.capture.get_sensitive() and not w.saving and w.video_path is None


def settled(w):
    return ready(w) and not w.background


def files():
    return {p for p in PHOTOS.rglob("*.*") if p.is_file() and not p.name.startswith(".")}


def keep(step, old):
    """The new files under the name of the step."""
    new = sorted(files() - old)
    for i, path in enumerate(new):
        path.rename(OUT / (step["name"] + (f"-{i}" if i else "") + path.suffix))
    return [p.suffix for p in new]


def pick(w, name):
    if w.strip != name:
        w.strip_buttons[name].emit("clicked")
    yield 0.7
    yield lambda: ready(w)
    if w.strip != name:
        say(False, f"mode {name}: {w.hint.get_text()!r}")


def rate(w, seconds=2):
    n, t = frames[0], time.monotonic()
    yield seconds
    return (frames[0] - n) / (time.monotonic() - t)


def sweep(w, step):
    global patience
    yield from pick(w, step["kind"])
    old, hints = files(), []
    words = step["move"].split()
    roll = " ".join(words[4:5] if words[0] == "turn" else words[1:2]) or "0"
    move(f"still 0 {0 if words[0] == 'turn' else -3} {roll}")    # where the movement begins
    yield 1
    w.capture.emit("clicked")
    yield 0.3
    move(step["move"])
    began = time.monotonic()
    longest = step.get("seconds") or (1 + float(words[3]) / (abs(float(words[1])) + abs(float(words[2]))) + 2 if words[0] == "turn" else 180)
    n = frames[0]
    while w.sweep is not None and time.monotonic() - began < longest:
        hint = w.hint.get_text()
        if hint and (not hints or hints[-1] != hint):
            hints.append(hint)
        yield 0.1
    took, fps, own = time.monotonic() - began, (frames[0] - n) / (time.monotonic() - began), w.sweep is None
    if not own:
        w.capture.emit("clicked")
    move("still")
    t = time.monotonic()
    patience = 240
    yield 0.5
    yield lambda: settled(w) and w.job is None
    patience = 60
    kinds = keep(step, old)
    say(kinds == [".jpg"], f"{step['name']}: {'ended by itself' if own else 'finished'} after {took:.1f} s at {fps:.0f} fps, "
        f"ready {time.monotonic() - t:.1f} s later, {kinds}, {w.saved.get_text()!r}, hints {hints}")


def clip(w, step):
    yield from pick(w, step.get("mode", "video"))
    if w._selected_mode() == "mic":    # what a new installation starts with
        w._choose_format("silent")
        yield 0.5
        yield lambda: ready(w)
    assert w._selected_mode() != "mic", "this would record the room"
    if quality := step.get("quality"):
        w.quality_buttons[quality].emit("clicked")
        yield 0.5
        yield lambda: ready(w)
    w.stabilise.set_active(bool(step.get("eis")))
    old = files()
    move(step["move"])
    if step.get("eis"):
        gyro = OUT / "ahead.log"
        move(f"ahead {step['seconds'] + 12} {gyro}")
        camera.STABILISER = PLAIN_STABILISER + f" gyro={gyro}"
        yield 1.5
    yield 0.5
    w.capture.emit("clicked")
    yield lambda: w.video_path and w.state == "running"
    yield step["seconds"]
    fps = w.view.source_rate()
    w.capture.emit("clicked")
    yield 0.3
    yield lambda: settled(w)
    kinds = keep(step, old)
    say(kinds == [".mp4"], f"{step['name']}: {kinds}, sensor {fps:.2f} fps, {w.saved.get_text()!r}")


def raw(w, step, settings):
    lines = {"stage": SHM, "calibration": camera.FRONT_CALIBRATION if w.front else camera.REAR_CALIBRATION, "scene": HERE / step["scene"],
             "log": OUT / (step["name"] + ".log"), **settings}
    (OUT / "raw.conf").write_text("".join(f"{k} {v}\n" for k, v in lines.items()))


def photo(w, step):
    global patience
    yield from pick(w, step.get("mode", "camera"))
    w.tripod.set_active(bool(step.get("tripod")))
    if hasattr(w, "shape_choice"):
        w.shape_choice.set_selected(int(bool(step.get("wide"))))
    if step.get("mode") != "portrait":    # that one has a zoom of its own
        w._zoom_to(step.get("zoom", 1))
    if "raw" in step:
        raw(w, step, step["raw"])
    if step.get("move"):
        move(step["move"])
    yield step.get("seconds", 2)
    fps = yield from rate(w)
    old = files()
    camera.BURST_PROGRAM = str(HERE / "stage-shot") if "raw" in step else PLAIN_SHOT
    patience = 420 if step.get("tripod") else patience    # its frames alone take 240 s
    w.capture.emit("clicked")
    yield 0.3
    yield lambda: settled(w)
    patience = 60
    camera.BURST_PROGRAM = PLAIN_SHOT
    log = OUT / (step["name"] + ".log")
    if "raw" in step and not (log.exists() and '{"frame"' in log.read_text()):
        for path in files() - old:    # what the sensor saw is nobody's business
            path.unlink()
        say(False, f"{step['name']}: nothing was painted")
        return
    kinds = keep(step, old)
    lost = "raw" in step and '"lost"' in log.read_text()
    say(kinds and not lost, f"{step['name']}: preview {fps:.1f} fps, {kinds}, {w.saved.get_text()!r}{', painted from no pose' if lost else ''}")


def pattern(front, number):
    """V4L2_CID_TEST_PATTERN; libcamera sets it back at every start."""
    path, = [p for p in Path("/sys/class/video4linux").glob("v4l-subdev*") if (p / "name").read_text().startswith("imx355" if front else "imx363")]
    with open("/dev/" + path.name, "rb+", buffering=0) as f:
        fcntl.ioctl(f, 0xc008561c, struct.pack("<Ii", 0x009f0903, number))    # VIDIOC_S_CTRL


def pair(w, step):
    yield from pick(w, step.get("mode", "camera"))
    # The full-size branch has the picture before the tones: here the one that is shown is wanted.
    plain = camera.gpu_photo

    def shown(description, faces, tone=False):
        text = plain(description, faces, tone)
        if tone:
            # RGBA: the way from NV12 to RGB makes a picture 2 to 5 of 255 darker
            still = camera.GPU_STILL.replace(" split. ", " toned. ").replace("videocrop name=zoomstill ! ", f"glcolorconvert ! {camera.GL},format=RGBA ! gldownload ! ")
            assert text.count(camera.GPU_STILL) == 1
            text = text.replace(camera.GPU_STILL, still)
        return text
    camera.gpu_photo = shown
    w.view.stop()
    yield lambda: w.state == "stopped"
    w._start()
    yield lambda: ready(w) and w.view.frames
    camera.gpu_photo, flags = plain, w.shot_flags
    try:
        if "pattern" in step:
            pattern(w.front, step["pattern"])
        for slider in ("brightness", "shadows"):
            if slider in step:
                getattr(w, slider).set_value(step[slider])
        if step.get("lit"):    # the front camera sees what the phone lies on, by the light of the screen
            w.light.set_active(True)
        yield step.get("seconds", 5)
        tone, old, got = w.view._element("tone"), files(), []
        if step.get("scene"):
            stage, tet = w.view._element("stage"), math.prod(plain_value(w.view, name) for name in ("exposure-time", "analogue-gain", "digital-gain")) / 1000
            for name, value in {"look": tone.get_property("look"), "level": step["level"], "focal": 2266 / 3264 if w.front else 3129 / 4032,
                                "still": 1}.items():
                stage.set_property(name, value)
            raw(w, step, {"tet": tet / step["level"]})
            move(step["move"])
            camera.BURST_PROGRAM = str(HERE / "stage-shot")
            yield 3
            if step.get("face") is False:    # the control: the photo is not told of the face
                w.shot_flags = flags - {"--face"}
            for _ in range(20 if "meter" in step else 0):    # the exposure stands still, and the viewfinder is told what the photo will measure at it
                time_ms = plain_value(w.view, "exposure-time") / 1000
                value = min(step["meter"].items(), key=lambda one: abs(float(one[0]) - time_ms))[1]
                for name, v in zip(("meter-short", "meter-long", "meter-share", "meter-level"), value):
                    stage.set_property(name, v)
                yield 2
                if plain_value(w.view, "exposure-time") / 1000 == time_ms:
                    break
            note(pair=step["name"], tet=tet, meter=value if "meter" in step else None)
        if step.get("live") is False:    # the control: how far off without it
            tone.set_property("active", False)
            yield 1
        stats = tone and tone.get_property("stats")
        w.view.grab(got.append)
        yield lambda: got
        w.capture.emit("clicked")
        yield 0.3
        yield lambda: settled(w)
    finally:
        camera.BURST_PROGRAM, w.shot_flags = PLAIN_SHOT, flags
        if "pattern" in step:
            pattern(w.front, 0)
        w.brightness.set_value(0), w.shadows.set_value(0)
        if step.get("lit"):
            w.light.set_active(False)
    data, width, height, stride = got[0]
    (OUT / (step["name"] + ".ppm")).write_bytes(b"P6 %d %d 255\n" % (width, height) + b"".join(data[r * stride:r * stride + width * 3] for r in range(height)))
    kinds = keep(step, old)
    log = OUT / (step["name"] + ".log")
    painted = "scene" not in step or log.exists() and '{"frame"' in log.read_text() and '"lost"' not in log.read_text()
    say(".jpg" in kinds and tone is not None and painted, f"{step['name']}:{'' if painted else ' NOT PAINTED,'} view {width}x{height}, tones {stats}, {kinds}")


def look(w, step):
    """Only the preview, with what the 3A does in the meantime."""
    yield from pick(w, step.get("mode", "camera"))
    if step.get("move"):
        move(step["move"])
    if "pattern" in step:
        pattern(w.front, step["pattern"])
    (OUT / "lamp").touch() if step.get("lamp") else (OUT / "lamp").unlink(missing_ok=True)    # see stage-phone.sh
    sys.stdout.write(f"LOOK {step['name']}\n")    # in one piece: the camera library writes its lines in between
    names = ("exposure-time", "analogue-gain", "colour-temperature", "lux", "af-state", "lens-position")
    for _ in range(round(step.get("seconds", 4) * 5)):
        note(step=step["name"], sensor={name: plain_value(w.view, name) for name in names},
             faces=[[round(v, 3) for v in face] for face in getattr(w.guides, "faces", [])])
        yield 0.2
    sys.stdout.write("LOOK\n")
    if "pattern" in step:
        pattern(w.front, 0)
    fps = 0 if step.get("lamp") else (yield from rate(w))    # the lamp has only so many seconds
    chip = getattr(w, "chip", None)
    say(True, f"{step['name']}: preview {fps:.1f} fps, {({name: plain_value(w.view, name) for name in names})}, faces {len(w.guides.faces)}, "
        f"code {w.chip_text.get_text() if chip and chip.get_visible() else None!r}")


KINDS = {"pano": sweep, "sphere": sweep, "clip": clip, "photo": photo, "pair": pair, "look": look}
PLAIN_STABILISER = camera.STABILISER


def run(w):
    yield lambda: ready(w)
    yield 1
    assert w.flash_choice.get_selected() == 0, "flash is not off"
    w.sounds.set_active(False)
    w.keys_choice.set_selected(2)    # the volume and power keys stay with the desktop
    for step in STEPS:
        yield lambda: settled(w)
        note(begin=step)
        if bool(step.get("front")) != w.front:
            w.flip.emit("clicked")
            yield 1
            yield lambda: settled(w)
        show(w, step)
        yield from KINDS[step["kind"]](w, step)
        note(end=step["name"])


gen, wait, since, finished = None, 0, time.monotonic(), False


def tick():
    global gen, wait, since, finished
    app = camera.Gtk.Application.get_default()
    w = app and app.get_active_window()
    if not w:
        return True
    if gen is None:
        inner = w.view.on_frame
        w.view.on_frame = lambda *a: (frames.__setitem__(0, frames[0] + 1), inner(*a))[1]
        gen = run(w)
    t = time.monotonic()
    if callable(wait):
        if not wait():
            if t - since > patience:
                say(False, f"STUCK state {w.state} status {w.status.get_text()!r} saved {w.saved.get_text()!r} computing {len(w.background)}")
                w.close()
                return False
            return True
    elif t - since < wait:
        return True
    try:
        wait, since = next(gen), t
    except StopIteration:
        finished = True
        w.close()
        return False
    except Exception:
        traceback.print_exc()
        w.close()
        return False
    return True


GLib.timeout_add(50, tick)
sys.argv[1:] = ["--sunfish", "--venus", "--front"]
rc = camera.main()
person.stdin.close()
print("RESULT", "finished" if finished else "NOT FINISHED", "bad", len(bad), "rc", rc, flush=True)
os._exit(0 if finished and not bad else 1)
