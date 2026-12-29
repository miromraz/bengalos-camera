#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Framing overlay and photo timer tests on an isolated GTK display."""
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from unittest.mock import patch

import camera
from camera import GLib, Gst, Gtk
from test_sunfish import PREVIEW, wait


def geometry():
    # 3:4 viewfinder in a landscape window, then a 16:9 image letterboxed.
    for width, height, tw, th, image in ((500, 400, 300, 400, (100, 0, 300, 400)),
                                         (320, 420, 160, 90, (0, 120, 320, 180))):
        x, y, w, h = image
        for mode, fraction in ((1, 1/3), (3, (3-math.sqrt(5))/2)):
            segments = camera.grid_lines(width, height, tw, th, mode)
            assert len(segments) == 4
            for index, percent in enumerate((fraction, 1-fraction)):
                left, top, length, thickness = segments[index*2]
                assert abs(left-x-percent*w) < 1 and top == y and length == 1 and thickness == h
                left, top, length, thickness = segments[index*2+1]
                assert left == x and abs(top-y-percent*h) < 1 and length == w and thickness == 1
    assert [s[0] for s in camera.grid_lines(400, 400, 1, 1, 2) if s[2] == 1] == [100, 200, 300]
    assert not camera.grid_lines(320, 420, 4, 3, 0)
    assert not camera.grid_lines(0, 420, 4, 3, 1)


def exercise(case):
    Gst.init(None)
    camera.PIPELINE = PREVIEW
    camera.FRONT_PIPELINE = PREVIEW
    camera.video_available = lambda: True
    camera.VIDEO_SOURCE = ("videotestsrc is-live=true pattern=ball ! " +
                           camera.VIDEO_SOURCE.split(" ! ", 1)[1])
    camera.VIDEO_ENCODER = (
        "x264enc tune=zerolatency speed-preset=ultrafast threads=2 bitrate=17000 "
        "key-int-max=30 dct8x8=true cabac=true ! video/x-h264,profile=high,level=(string)4"
    )
    if case == "raw":
        helper = Path.home() / "camera-shot"
        helper.write_text('#!/usr/bin/python3\nimport sys\nfrom pathlib import Path\n'
                          'assert sys.argv[1]=="--raw" and len(sys.argv)==3\n'
                          'p=Path(sys.argv[2])\np.write_bytes(b"jpeg")\n'
                          'p.with_suffix(".dng").write_bytes(b"dng")\n')
        helper.chmod(0o700)
        camera.BURST_PROGRAM = str(helper)
        camera.REAR_CALIBRATION = helper
    app = camera.CameraApplication(sunfish=case != "legacy", front=True, venus=case == "video")
    assert app.register(None)
    app.activate()
    w = app.get_active_window()
    root = Path.home()
    directory = root / "Pictures" / "Camera"

    def ready():
        return w.state == "running" and w.capture.get_sensitive() and w.video_path is None

    def click():
        w.capture.emit("clicked")

    wait(ready, "initial camera")
    if case == "legacy":
        assert w.settings is None and w.timer_choice is None and w.guides is None
        click()
        wait(lambda: not w.saving, "legacy photo")
        assert len(list(directory.glob("*.png"))) == 1
    elif case == "guides":
        geometry()
        assert w.timer_choice.get_selected() == 0 and w.grid_choice.get_selected() == 0
        assert not w.guides.get_visible()
        w.settings.popup()
        for grid in (1, 2):
            w.grid_choice.set_selected(grid)
            wait(lambda: w.guides.get_visible() and w.guides.get_width() > 0, "missing grid")
            assert w.guides.get_width() == w.picture.get_width()
            assert w.guides.get_height() == w.picture.get_height()
            assert not w.guides.get_can_target()
            snapshot = Gtk.Snapshot()
            w.guides.do_snapshot(snapshot)
            assert snapshot.to_paintable(None)
        w.settings.popdown()
        # The stored PNG must use the unmodified source texture.
        w._choose_format("quick")
        w.texture.save_to_png(str(root / "before.png"))
        click()
        wait(lambda: not w.saving, "grid photo")
        png, = directory.glob("*.png")
        assert png.read_bytes() == (root / "before.png").read_bytes()
        w.grid_choice.set_selected(0)
        assert not w.guides.get_visible()
    elif case == "video":
        w.timer_choice.set_selected(2)
        app.activate_action("video", None)
        assert not w.countdown and not w.timer_choice.get_sensitive()
        wait(lambda: w.video_path and w.state == "running", "timer delayed video start")
        assert w.capture.get_label() == "Stop Video"
        click()
        wait(ready, "video did not finish")
        assert len(list(directory.glob("*.mp4"))) == 1
    else:
        delay = 10 if case == "timer10" else 3
        w.timer_choice.set_selected(2 if delay == 10 else 1)
        if case == "raw":
            command = "raw-photo"
        else:
            w._choose_format("quick")
            command = "photo"
        start = time.monotonic()
        app.activate_action(command, None)
        assert w.countdown and w.capture.get_label() == "Cancel"
        assert not any(b.get_sensitive() for b in (w.mode, w.toggle, w.selector, w.settings))
        assert w.count_label.get_visible() and w.count_label.get_text() == str(delay)
        app.activate_action("front", None)
        assert not w.front and not w.pending_front
        if case == "close":
            w.close()
        elif case == "cancel":
            click()
            assert ready() and not w.countdown and w.selector.get_sensitive()
            click()
            app.activate_action("photo", None)
            assert not w.countdown
        elif case == "interrupted":
            w.view.stop("Disconnected")
            wait(lambda: w.state == "stopped", "disconnect not handled")
            assert not w.countdown
            w.toggle.emit("clicked")
            wait(ready, "preview did not recover")
        seen = set()
        context = GLib.MainContext.default()
        while time.monotonic() - start < delay + 0.3:
            context.iteration(False)
            if w.countdown:
                seen.add(w.count_label.get_text())
            if time.monotonic() - start < delay - 0.02:
                assert not directory.exists()
            time.sleep(0.004)
        assert not w.countdown and not w.count_label.get_visible()
        if case in ("cancel", "close", "interrupted"):
            assert not directory.exists()
        else:
            wait(ready, "timed photo did not recover")
            assert seen == {str(i) for i in range(1, delay+1)}
            assert sorted(p.suffix for p in directory.iterdir()) == (
                [".dng", ".jpg"] if case == "raw" else [".png"])
    if not w.closing:
        w.close()
    wait(lambda: w.state == "stopped", "window still active")
    print(case, "PASS")


if __name__ == "__main__":
    if os.environ.get("CAMERA_TEST_SANDBOX") != "1" or os.environ.get("GDK_BACKEND") != "broadway":
        sys.exit("Use a disposable Broadway session and set CAMERA_TEST_SANDBOX=1")
    with tempfile.TemporaryDirectory() as home:
        os.environ["HOME"] = home
        exercise(sys.argv[1])
