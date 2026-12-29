#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Headless GTK / MP4 tests with simulated sources and a software H.264 encoder."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

import camera
from camera import Gst
from test_sunfish import PREVIEW, wait


def action(name):
    p = subprocess.Popen(["gapplication", "action", camera.APP_ID, name])
    wait(lambda: p.poll() is not None, "D-Bus did not return")
    assert p.returncode == 0


def probe(path, audio):
    result = json.loads(subprocess.check_output([
        "ffprobe", "-v", "error", "-show_streams", "-of", "json", str(path)]))
    streams = result["streams"]
    assert len(streams) == 1 + audio
    video, = [s for s in streams if s["codec_type"] == "video"]
    assert video["codec_name"] == "h264" and video["profile"] == "High" and video["level"] == 40
    assert (video["width"], video["height"]) == (1920, 1080)
    assert video["r_frame_rate"] == "30/1" and int(video["nb_frames"]) >= 5
    assert any(d.get("rotation") == -90 for d in video["side_data_list"])
    if audio:
        sound, = [s for s in streams if s["codec_type"] == "audio"]
        assert sound["codec_name"] == "aac" and sound["sample_rate"] == "48000"
    subprocess.run(["ffmpeg", "-v", "error", "-xerror", "-nostdin", "-i", str(path),
                    "-f", "null", "-"], check=True)


def exercise(case):
    Gst.init(None)
    assert "framerate=30/1" in camera.VIDEO_SOURCE and "width=2016,height=1136" in camera.VIDEO_SOURCE
    for v in ("v4l2h264enc", "video_bitrate=17000000", "video_bitrate_mode=1", "video_gop_size=30",
              "profile=high,level=(string)4"):
        assert v in camera.VIDEO_ENCODER
    assert "pulsesrc" not in camera.video_description(None)
    # 1080p60 at 1.2x kept up on the phone with this only: a thread each for stabiliser and zoom.
    line = camera.video_description(None, quality="1080p60", size=(640, 360), stabiliser="identity")
    assert "identity ! queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! videocrop name=zoom" in line, line
    available = camera.video_available
    for missing in ("v4l2h264enc", "h264parse", "taginject", "mp4mux", "videoscale"):
        assert not available(lambda name: None if name == missing else True)

    def lookup(name):
        if name == "v4l2h264enc" and case == "no-encoder":
            return None
        substitute = {"libcamerasrc": "videotestsrc", "v4l2h264enc": "x264enc"}
        return Gst.ElementFactory.find(substitute.get(name, name))

    camera.video_available = lambda: available(lookup)
    with patch.object(camera, "CameraApplication") as factory, patch.object(
            sys, "argv", ["camera.py", "--venus", "--sunfish"]):
        camera.main()
        factory.assert_called_once_with(sunfish=True, venus=True, front=False)
        assert sys.argv == ["camera.py"]
    camera.PIPELINE = PREVIEW
    camera.VIDEO_SOURCE = ("videotestsrc is-live=true pattern=ball ! " +
                           camera.VIDEO_SOURCE.split(" ! ", 1)[1])
    camera.VIDEO_ENCODER = (
        "x264enc tune=zerolatency speed-preset=ultrafast threads=2 bitrate=17000 "
        "key-int-max=30 dct8x8=true cabac=true ! video/x-h264,profile=high,level=(string)4"
    )
    app = camera.CameraApplication(sunfish=case != "no-sunfish", venus=case != "no-venus")
    assert app.register(None)
    app.activate()
    w = app.get_active_window()
    w.video_format = "silent"  # there is no microphone here
    directory = Path.home() / "Pictures" / "Camera"

    def ready():
        return w.state == "running" and w.capture.get_sensitive() and w.video_path is None

    wait(ready, "no initial preview")
    if case.startswith("no-"):
        assert not app.lookup_action("video") and not app.lookup_action("video-stop")
        assert w.mode is None or w.mode_keys == ["quick"]  # no helper here
    else:
        audio = case == "mic"
        assert w.mode.get_selected() == 0 and w.audio and "pulsesrc" in w.audio
        w.audio = w.audio.replace("pulsesrc", "audiotestsrc is-live=true wave=silence")
        if case == "missing":
            camera.VIDEO_ENCODER = "no_such_encoder"
        if case in ("silent", "close"):
            action("video")
        else:
            w._choose_format("mic" if audio else "silent")
            assert w.capture.get_label() == "Start Video" and not directory.exists()
            w.capture.emit("clicked")
        if case == "missing":
            wait(ready, "failed to recover after encoder error")
            assert not list(directory.iterdir())
        else:
            wait(lambda: w.state == "running" and w.video_path, "did not enter video mode")
            assert not w.mode.get_sensitive() and not w.toggle.get_sensitive()
            assert w.capture.get_label() == "Stop Video" and w.capture.get_sensitive()
            assert (w.texture.get_width(),w.texture.get_height()) == (540,960)
            assert not list(directory.glob("*.mp4"))
            wait(lambda: time.monotonic() - w.recording_since > 1.1, "recording clock stopped")
            if case == "close":
                action("quit")
            elif case == "silent":
                action("video-stop")
            elif case == "mic":
                action("photo")
            else:
                w.capture.emit("clicked")
            wait(lambda: w.video_path is None and not w.storing and (w.closing or ready()), "did not finalize or resume")
            mp4, = directory.glob("*.mp4")
            assert list(directory.iterdir()) == [mp4] and mp4.stat().st_mode & 0o077 == 0
            probe(mp4, audio)
    if not w.closing:
        w.close()
    wait(lambda: w.state == "stopped", "close failed")
    print(case, "PASS")


if __name__ == "__main__":
    if os.environ.get("CAMERA_TEST_SANDBOX") != "1" or os.environ.get("GDK_BACKEND") != "broadway":
        sys.exit("Use a disposable Broadway session and set CAMERA_TEST_SANDBOX=1")
    with tempfile.TemporaryDirectory() as home:
        os.environ["HOME"] = home
        exercise(sys.argv[1])
