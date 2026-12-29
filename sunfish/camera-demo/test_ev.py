#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the UI and capture arguments on the isolated test host without a physical sensor."""
import os
from pathlib import Path
from unittest.mock import Mock, patch

import camera
from test_raw import CHILD
from test_sunfish import PREVIEW, wait


def exercise(home):
    helper = home / "fake camera"
    helper.write_text(CHILD)
    helper.chmod(0o700)
    camera.BURST_PROGRAM = str(helper)
    camera.FRONT_CALIBRATION = home / "calibration"
    camera.FRONT_CALIBRATION.touch()
    camera.REAR_CALIBRATION = camera.FRONT_CALIBRATION
    for pipeline in (camera.PIPELINE, camera.FRONT_PIPELINE,
                     camera.VIDEO_SOURCE, camera.FRONT_VIDEO_SOURCE):
        assert pipeline.startswith("libcamerasrc name=sensor ")
    camera.PIPELINE = camera.FRONT_PIPELINE = PREVIEW
    camera.Gst.init(None)
    app = camera.CameraApplication(sunfish=True, front=True)
    assert app.register(None)
    app.activate()
    w = app.get_active_window()

    def ready():
        return w.state == "running" and w.capture.get_sensitive()

    wait(ready, "preview")
    assert w.view.ev_thirds == 0
    sensor = Mock()
    with patch.object(w.view.pipeline, "get_by_name", return_value=sensor):
        for step in (1, 6, -6, 0, -2):
            w.exposure.set_value(step)
            assert w.view.ev_thirds == step
            sensor.set_property.assert_called_with("exposure-value", step / 3)
        sensor.set_property.side_effect = TypeError
        with patch.object(camera.log, "exception") as logged:
            w.exposure.set_value(4)
            logged.assert_called_once()
        assert w.exposure.get_value() == w.view.ev_thirds == -2
    app.activate_action("front", None)
    wait(lambda: w.front and ready(), "front")
    assert w.view.ev_thirds == w.exposure.get_value() == 0  # nothing stays set unseen
    w.exposure.set_value(-2)
    with patch.object(camera, "photo_name", return_value="ev.jpg"):
        app.activate_action("raw-photo", None)
        assert w.burst_pending
        wait(ready, "return after EV shot")
    assert (home / "Pictures/Camera/ev.jpg").read_text() == "--front --raw --ev-thirds -2"
    assert w.view.ev_thirds == -2
    w.exposure.set_value(0)
    assert w.view.ev_thirds == 0 and "Auto" in w.exposure_label.get_text()
    w.close()
    wait(lambda: w.state == "stopped", "close")
    print("Exposure limits, auto, failed setter, switch and front burst PASS")


if __name__ == "__main__":
    assert os.environ.get("CAMERA_TEST_SANDBOX") == "1" and os.environ.get("GDK_BACKEND") == "broadway"
    exercise(Path.home())
