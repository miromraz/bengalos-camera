#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Headless GTK/GStreamer integration on the isolated test host. No camera device or session bus required."""

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

import camera
from camera import GLib, Gst

# Retain the actual appsink, conversion, rotation and frame dropping.
PREVIEW = ("videotestsrc is-live=true ! video/x-raw,format=NV12,width=160,height=120 ! "
           + camera.PIPELINE.split(" ! ", 2)[2])
CHILD = '''#!/usr/bin/python3
import os, sys, time
from pathlib import Path
p = Path(sys.argv[1])
root = Path(os.environ["HOME"])
assert len(sys.argv) == 2 and not p.exists() and p.suffix == ".jpg"
assert str(os.getuid()) == (root/"uid").read_text()
with (root/"runs").open("a") as f:
    print("shot",file=f)
while not (root/"release").exists():
    time.sleep(.02)
mode = (root/"release").read_text()
if mode == "missing":
    sys.exit(0)
p.write_bytes(b"fixture")
sys.exit(1 if mode == "fail" else 0)
'''


def wait(condition, message):
    deadline = time.monotonic() + 6
    context = GLib.MainContext.default()
    while not condition():
        if time.monotonic() > deadline:
            raise AssertionError(message)
        context.iteration(False)
        time.sleep(0.003)


def exercise(case):
    root = Path(os.environ["HOME"])
    helper = root / "fake shot"
    helper.write_text(CHILD)
    helper.chmod(0o700)
    (root / "uid").write_text(str(os.getuid()))
    runs = root / "runs"
    release = root / "release"
    camera.BURST_PROGRAM = str(helper)
    camera.REAR_CALIBRATION = helper
    camera.PIPELINE = PREVIEW
    Gst.init(None)
    app = camera.CameraApplication(sunfish=case != "legacy")
    assert app.register(None)
    inhibits = []
    app.inhibit = lambda *args: inhibits.append("hold") or 71
    app.uninhibit = lambda cookie: inhibits.append(("release", cookie))
    app.activate()
    w = app.get_active_window()
    assert w is not None
    directory = root / "Pictures" / "Camera"

    def ready():
        return w.state == "running" and w.capture.get_sensitive()

    def photo():
        app.activate_action("photo", None)

    def desktop_action(action):
        process = subprocess.Popen(["gapplication", "action", camera.APP_ID, action])
        wait(lambda: process.poll() is not None, "D-Bus action blocked")
        assert process.returncode == 0

    def inactive():
        return not any(b.get_sensitive() for b in (w.mode, w.capture, w.toggle))

    wait(ready, "preview never received the first frame")
    assert w.texture.get_width() == 120 and w.texture.get_height() == 160
    if case == "dbus":
        desktop_action("photo")
        wait(runs.exists, "D-Bus photo action did not launch the helper")
        release.write_text("ok")
        wait(ready, "D-Bus photo action did not restart the preview")
        assert len(list(directory.glob("*.jpg"))) == 1
        desktop_action("quit")
        wait(lambda: w.closing and w.state == "stopped", "D-Bus quit action did not close")
    elif case == "legacy":
        assert w.mode is None
        photo()
        wait(lambda: not w.saving, "PNG save blocked")
        assert len(list(directory.glob("*.png"))) == 1 and not runs.exists()
    else:
        assert w.mode.get_selected() == 0 and w.mode.get_sensitive()
        if case == "stop-failure":
            def failed(pipeline, _message):
                pipeline.set_state(Gst.State.NULL)
                GLib.idle_add(w.view.on_state, "failed", "Could not stop")
            w.view._stop = failed
        photo()
        photo()
        assert w.burst_pending and w.state == "stopping" and inactive()
        if case == "close-before-stop":
            app.activate_action("quit", None)
            wait(lambda: w.closing and w.state == "stopped", "close did not finish")
            w._capture(None)
            assert not w.saving and not runs.exists()
        elif case == "stop-failure":
            wait(lambda: w.state == "failed", "stop failure not reported")
            assert not w.saving and not runs.exists() and inactive()
        else:
            wait(runs.exists, "child did not start")
            assert w.state == "capturing" and inactive()
            assert w.view.pipeline is None and not w.view.stopping
            assert inhibits == ["hold"]
            original = w.shot
            photo()
            # A real GTK timeout must run while the worker is blocked.
            ticks = []
            GLib.timeout_add(50, lambda: ticks.append(1) or GLib.SOURCE_REMOVE)
            wait(lambda: ticks, "GTK blocked while child ran")
            if case == "close-during-shot":
                app.activate_action("quit", None)
                wait(lambda: w.shot is None, "running child was not reaped")
                assert not list(directory.iterdir()) and w.view.pipeline is None
                w._burst_finished(original, None, None)
                w._capture(None)
                assert w.closing and not w.saving and w.view.pipeline is None
            else:
                release.write_text("ok")
                wait(ready, "preview did not resume")
                assert w.saved.get_text().startswith("Saved ")
                jpeg, = directory.glob("*.jpg")
                assert jpeg.read_bytes() == b"fixture" and inhibits == ["hold"]
                w._burst_finished(original, None, None)
                assert ready() and runs.read_text() == "shot\n"
                for mode in ("fail", "missing", "collision", "unavailable"):
                    release.write_text(mode)
                    if mode == "unavailable":
                        camera.BURST_PROGRAM = str(root / "absent")
                    if mode == "collision":
                        jpeg.write_bytes(b"preserve")
                    before = jpeg.read_bytes()
                    with patch.object(camera, "photo_name", return_value=jpeg.name):
                        w.capture.emit("clicked")
                        wait(ready, "preview did not recover from " + mode)
                    assert "Couldn’t" in w.saved.get_text(), mode
                    assert list(directory.iterdir()) == [jpeg] and jpeg.read_bytes() == before
                assert len(runs.read_text().splitlines()) == 4
                w._set_modes()  # the helper is gone by now
                assert w.mode_keys == ["quick"]
                w._format_changed()
                with patch.object(camera.threading.Thread, "start", side_effect=RuntimeError("test")):
                    photo()
                    assert ready() and not w.saving and w.mode.get_sensitive()
                photo()
                wait(ready, "quick save did not finish")
                png, = directory.glob("*.png")
                assert png.read_bytes().startswith(b"\x89PNG") and w.mode.get_sensitive()
                assert inhibits == ["hold"]
                assert len(runs.read_text().splitlines()) == 4
    if not w.closing:
        app.activate_action("quit", None)
        wait(lambda: w.state in ("stopped", "failed"), "window did not close")
    assert inhibits == ["hold", ("release", 71)]
    print(case, "PASS")


if __name__ == "__main__":
    if os.environ.get("CAMERA_TEST_SANDBOX") != "1" or os.environ.get("GDK_BACKEND") != "broadway":
        sys.exit("Use a disposable Broadway session and set CAMERA_TEST_SANDBOX=1")
    with tempfile.TemporaryDirectory() as home:
        os.environ["HOME"] = home
        os.environ.pop("BENGALOS_CAMERA_COLOUR_GAINS", None)
        with patch.object(camera, "CameraApplication") as factory, patch.object(
                sys, "argv", ["camera.py", "--sunfish"]):
            camera.main()
            factory.assert_called_once_with(sunfish=True, venus=False, front=False)
            assert sys.argv == ["camera.py"]
        exercise(sys.argv[1])
