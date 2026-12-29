#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the GTK RAW action, sensor choice and failure handling on the isolated test host."""
import os
from pathlib import Path
import tempfile
from unittest.mock import patch
import camera
from test_sunfish import PREVIEW, wait

CHILD = '''#!/usr/bin/python3
import sys
from pathlib import Path
target = Path(sys.argv[-1])
target.write_text(" ".join(sys.argv[1:-1]))
if not (Path.home()/"missing").exists():
    target.with_suffix(".dng").write_text("raw")
'''


def exercise(home):
    helper = home / "fake camera"
    helper.write_text(CHILD)
    helper.chmod(0o700)
    camera.BURST_PROGRAM = str(helper)
    camera.FRONT_CALIBRATION = home / "calibration"
    camera.FRONT_CALIBRATION.touch()
    camera.REAR_CALIBRATION = camera.FRONT_CALIBRATION
    camera.PIPELINE = camera.FRONT_PIPELINE = PREVIEW
    camera.Gst.init(None)
    app = camera.CameraApplication(sunfish=True, front=True)
    assert app.register(None)
    app.activate()
    w = app.get_active_window()
    output = home / "Pictures" / "Camera"

    def ready():
        return w.state == "running" and w.capture.get_sensitive() and w.mode.get_sensitive()

    def shoot(stem):
        with patch.object(camera, "photo_name", return_value=stem + ".jpg"):
            app.activate_action("raw-photo", None)
            assert w.burst_pending and not w.selector.get_sensitive()
            wait(ready, "camera did not return after capture")
        assert not list(output.glob(".burst-*"))

    wait(ready, "rear did not start")
    shoot("rear")
    assert (output / "rear.jpg").read_text() == "--raw"
    assert (output / "rear.dng").read_text() == "raw"
    app.activate_action("front", None)
    wait(lambda: w.front and ready(), "front did not start")
    assert w._selected_mode() == "raw"  # a switch keeps the format
    shoot("front")
    assert (output / "front.jpg").read_text() == "--front --raw"
    assert (output / "front.dng").read_text() == "raw"
    (output / "collision.dng").write_text("previous")
    shoot("collision")
    assert (output / "collision.dng").read_text() == "previous"
    assert (output / "collision.jpg").is_file() and "JPEG saved" in w.saved.get_text()
    (home / "missing").touch()
    shoot("missing")
    assert [p.name for p in output.glob("missing.*")] == ["missing.jpg"]  # a finished JPEG stays
    assert "Couldn’t save the RAW file" in w.saved.get_text()
    w.close()
    wait(lambda: w.state == "stopped", "camera did not close")
    print("RAW front and rear, missing output and collision PASS")


if __name__ == "__main__":
    assert os.environ.get("CAMERA_TEST_SANDBOX") == "1" and os.environ.get("GDK_BACKEND") == "broadway"
    with tempfile.TemporaryDirectory() as tmp:
        os.environ["HOME"] = tmp
        exercise(Path(tmp))
