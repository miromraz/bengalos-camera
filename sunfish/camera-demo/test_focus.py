#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Headless focus geometry, UI, reset and capture argument checks on the isolated test host."""
import os
from pathlib import Path
from unittest.mock import patch, call, Mock

import camera
from test_raw import CHILD
from test_sunfish import PREVIEW, wait


def geometry():
    p = camera.focus_point
    assert p(50, 20, 300, 500, 300, 400) is None
    assert p(10, 200, 400, 400, 300, 400) is None
    assert p(150, 250, 300, 500, 300, 400) == (2016, 1512)
    assert p(0, 0, 300, 400, 300, 400) == (0, 3023)
    assert p(300, 400, 300, 400, 300, 400) == (4031, 0)
    assert p(0, 0, 540, 960, 540, 960, True) == (0, 2647)
    assert p(540, 960, 540, 960, 540, 960, True) == (4031, 376)
    assert p(0, 0, 0, 960, 540, 960) is None
    assert camera.focus_window((0, 0, .25)) == (0, 0, 1008, 1008)
    assert tuple(round(v, 6) for v in camera.focus_box(300, 500, 300, 400, (2016, 1512, .25), False)) == (100, 200, 100, 100)
    for video, full in [(False, False), (False, True), (True, False)]:
        for x in (0, 8, 1500, 4031):
            for y in (0, 12, 1500, 3023):
                for ratio in (.01, .125, .213, .25, .45):
                    l, t, w, h = camera.focus_window((x, y, ratio), video, full)
                    assert 0 <= l <= 4032-w and w == h and w >= 16
                    assert (376 if video else 0) <= t <= (2648 if video else 3024)-32-h
                    assert all(v % (2 if full else 4) == 0 for v in (l, t, w))


def exercise(home):
    helper = home / "fake camera"
    helper.write_text(CHILD)
    helper.chmod(0o700)
    camera.BURST_PROGRAM = str(helper)
    camera.REAR_CALIBRATION = camera.FRONT_CALIBRATION = helper
    camera.FOCUS_PROFILE = home / "af.json"
    assert camera.focus_ratio() == .25
    camera.FOCUS_PROFILE.write_text('{"version":1,"normal":0.125}')
    assert camera.focus_ratio() == .125
    camera.PIPELINE = camera.FRONT_PIPELINE = PREVIEW
    camera.Gst.init(None)
    app = camera.CameraApplication(sunfish=True, front=True)
    assert app.register(None)
    app.activate()
    w = app.get_active_window()

    def ready():
        return w.state == "running" and w.capture.get_sensitive()

    wait(lambda: ready() and w.picture.get_width() > 0, "rear")
    width, height = w.picture.get_width(), w.picture.get_height()
    sensor = Mock()
    sensor.find_property.return_value = None
    with patch.object(w.view.pipeline, "get_by_name", return_value=sensor), \
            patch.object(camera.Gst, "util_set_object_arg") as send:
        w._focus_tap(None, 1, width / 2, height / 2)
        assert w.guides.get_visible() and w.view.focus == (2016, 1512, .125)
        assert send.call_args_list == [call(sensor, "af-windows", "<<1764,1260,504,504>>"),
                                       call(sensor, "af-metering", "windows")]
        w._reset_tap()
        assert not w.guides.get_visible() and w.view.focus is None
        assert send.call_args_list[-2:] == [call(sensor, "af-windows", "<>"),
                                            call(sensor, "af-metering", "auto")]
        w._focus_tap(None, 1, width / 2, height / 2)
    with patch.object(camera, "photo_name", return_value="focus.jpg"):
        app.activate_action("raw-photo", None)
        assert w.burst_pending
        wait(ready, "return after tap shot")
    assert (home / "Pictures/Camera/focus.jpg").read_text() == "--raw --focus-window 1764 1260 504"
    assert w.guides.get_visible()
    app.activate_action("front", None)
    wait(lambda: w.front and ready(), "front")
    w._focus_tap(None, 1, width / 2, height / 2)
    assert w.view.focus is None and not w.guides.get_visible()
    w.close()
    wait(lambda: w.state == "stopped", "close")
    print("Tap, clear, active-array conversion, guide, burst and front reset PASS")


if __name__ == "__main__":
    assert os.environ.get("CAMERA_TEST_SANDBOX") == "1" and os.environ.get("GDK_BACKEND") == "broadway"
    geometry()
    exercise(Path.home())
