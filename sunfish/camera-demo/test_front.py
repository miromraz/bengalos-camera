#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Isolated GTK front camera tests using generated pictures and silent video."""
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

import camera
from camera import GLib, Gst
from test_sunfish import PREVIEW, wait
from test_video import action, probe


def exercise(case):
    Gst.init(None)
    assert 'i2c-bus@1/camera@1a' in camera.FRONT_ID
    assert camera.FRONT_ID in camera.FRONT_PIPELINE
    assert camera.FRONT_ID in camera.FRONT_VIDEO_SOURCE
    assert 'width=3264,height=2448' in camera.FRONT_PIPELINE
    assert 'width=1920,height=1080,framerate=30/1' in camera.FRONT_VIDEO_SOURCE
    with patch.object(camera, "CameraApplication") as factory, patch.object(
            sys, "argv", ["camera.py", "--front", "--venus", "--sunfish"]):
        camera.main()
        factory.assert_called_once_with(sunfish=True, venus=True, front=True)
        assert sys.argv == ["camera.py"]

    camera.PIPELINE = PREVIEW
    camera.BURST_PROGRAM = "/usr/bin/true"
    camera.REAR_CALIBRATION = Path(__file__)  # the front one is missing
    source = "videotestsrc is-live=true pattern=smpte ! "
    camera.FRONT_PIPELINE = source + camera.FRONT_PIPELINE.split(" ! ", 1)[1]
    if case == "front-missing":
        camera.FRONT_PIPELINE = "unavailable_front_sensor ! " + camera.PHOTO_VIEW
    camera.FRONT_VIDEO_SOURCE = source + camera.FRONT_VIDEO_SOURCE.split(" ! ", 1)[1]
    camera.VIDEO_SOURCE = "unexpected_rear_video"
    camera.VIDEO_ENCODER = (
        "x264enc tune=zerolatency speed-preset=ultrafast threads=2 bitrate=17000 "
        "key-int-max=30 dct8x8=true cabac=true ! video/x-h264,profile=high,level=(string)4"
    )
    camera.video_available = lambda: True
    app = camera.CameraApplication(sunfish=case != "front-gate", front=True, venus=case == "front-video")
    assert app.register(None)
    app.activate()
    w = app.get_active_window()
    w.video_format = "silent"  # there is no microphone here
    directory = Path.home() / "Pictures" / "Camera"

    def ready():
        return w.state == "running" and w.capture.get_sensitive() and w.video_path is None

    def choose(front):
        w.selector.set_selected(int(front))

    wait(ready, "no initial preview")
    if case == "front-gate":
        assert w.selector is None and not app.lookup_action("front") and not app.lookup_action("rear")
    else:
        assert not w.front and w.selector.get_sensitive() and w._selected_mode() == "burst"
        before = w.view.pipeline
        if case == "front-failed":
            def failed(pipeline, _message):
                pipeline.set_state(Gst.State.NULL)
                GLib.idle_add(w.view.on_state, "failed", "test failure")
            w.view._stop = failed
        if case == "front-busy":
            app.activate_action("photo", None)
            assert w.burst_pending and not w.selector.get_sensitive()
            choose(True)
            app.activate_action("front", None)
            assert not w.front and w.selector.get_selected() == 0
            w.close()
            wait(lambda: w.state == "stopped", "close during burst preparation")
        else:
            if case == "front-video":
                action("front")
            else:
                choose(True)
                assert w.state == "stopping" and not w.capture.get_sensitive()
                assert not w.selector.get_sensitive() and w.texture is None
                choose(False)
                app.activate_action("photo", None)
                assert w.pending_front and not w.saving
            if case == "front-closed":
                w.close()
                wait(lambda: w.state == "stopped", "close interrupted switch")
                assert not w.front and w.view.pipeline is None and w.pending_front is None
            elif case == "front-failed":
                wait(lambda: w.state == "failed", "shutdown failure was lost")
                assert not w.front and not w.selector.get_sensitive() and w.selector.get_selected() == 0
            elif case == "front-missing":
                wait(lambda: w.front and w.state == "stopped", "failed camera stayed busy")
                assert w.selector.get_sensitive() and not w.capture.get_sensitive()
                choose(False)
                wait(ready, "could not return to rear camera")
            else:
                wait(ready, "no front preview")
                assert before.get_state(0)[1] == Gst.State.NULL
                assert w.front and w._selected_mode() == "quick" and "burst" not in w.mode_keys
                assert (w.texture.get_width(), w.texture.get_height()) == (2448, 3264)
                if case == "front-photo":
                    assert w.mode_keys == ["quick"]
                    app.activate_action("photo", None)
                    assert w.saving and not w.selector.get_sensitive() and not w.burst_pending
                    choose(False)
                    app.activate_action("rear", None)
                    wait(ready, "front PNG encoding blocked")
                    assert w.front and w.selector.get_sensitive()
                    png, = directory.iterdir()
                    assert png.suffix == ".png" and png.stat().st_mode & 0o077 == 0
                    with png.open("rb") as f:
                        assert struct.unpack(">2I", f.read(24)[16:24]) == (2448, 3264)
                    # Clockwise SMPTE bars put yellow on the right, one fifth down.
                    rgb = subprocess.check_output([
                        "ffmpeg", "-v", "error", "-i", str(png), "-vf", "crop=1:1:2200:652",
                        "-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
                    assert rgb[0] > 170 and rgb[1] > 170 and rgb[2] < 60, rgb
                    action("rear")
                else:
                    assert w.mode_keys[:2] == ["quick", "silent"]
                    action("video")
                    wait(lambda: w.state == "running" and w.video_path, "no front recording")
                    assert not w.selector.get_sensitive() and w._selected_mode() == "silent"
                    assert (w.texture.get_width(), w.texture.get_height()) == (540, 960)
                    choose(False)
                    action("rear")
                    assert w.front and w.selector.get_selected() == 1
                    wait(w._long_enough, "no second of video")  # stopped earlier, it goes on until then
                    app.activate_action("photo", None)
                    assert w.state == "finalizing" and not w.selector.get_sensitive()
                    wait(ready, "no front preview after video")
                    assert w.front and w.selector.get_sensitive()
                    mp4, = directory.iterdir()
                    probe(mp4, False)
                    choose(False)
                wait(lambda: ready() and not w.front, "rear did not return")
                # Video stays Video; the front's photo format does not follow to the rear.
                assert w._selected_mode() == ("silent" if case == "front-video" else "burst")
                assert w.texture.get_width() == 120
    if not w.closing:
        w.close()
    wait(lambda: w.state in ("stopped", "failed"), "window still active")
    print(case, "PASS")


if __name__ == "__main__":
    if os.environ.get("CAMERA_TEST_SANDBOX") != "1" or os.environ.get("GDK_BACKEND") != "broadway":
        sys.exit("Use a disposable Broadway session and set CAMERA_TEST_SANDBOX=1")
    with tempfile.TemporaryDirectory() as home, patch.object(
            camera.Gio.Subprocess, "new", side_effect=AssertionError("unexpected rear burst")) as burst:
        os.environ["HOME"] = home
        exercise(sys.argv[1])
        burst.assert_not_called()
