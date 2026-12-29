#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Every camera mode on the isolated test host: GTK Broadway, test sources, software H.264, fake helpers.

Usage: test_modes.py CASE  (see check-modes.sh). Set EXIFTOOL to the exiftool
command to also verify Motion Photo tags with it."""
from collections import deque
import gc
import json
import math
import os
from pathlib import Path
import random
import shlex
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import camera
from camera import Gdk, Gio, GdkPixbuf, GLib, GObject, Gst, Gtk
from gi.repository import GstBase
import fakes
from test_sunfish import PREVIEW, wait

X264 = ("x264enc tune=zerolatency speed-preset=ultrafast threads=2 bitrate=17000 "
        "key-int-max=30 dct8x8=true cabac=true ! video/x-h264,profile=high,level=(string)4")


def pump(seconds):
    end = time.monotonic() + seconds
    context = GLib.MainContext.default()
    while time.monotonic() < end:
        context.iteration(False)
        time.sleep(0.003)


def sources(pattern="ball"):
    # Only the recording source is named: its rate is measured.
    camera.PIPELINE = camera.FRONT_PIPELINE = PREVIEW.replace(
        "videotestsrc is-live=true", f"videotestsrc is-live=true pattern={pattern}")
    source = f"videotestsrc name=sensor is-live=true pattern={pattern} ! "
    camera.VIDEO_SOURCE = source + camera.VIDEO_SOURCE.split(" ! ", 1)[1]
    camera.FRONT_VIDEO_SOURCE = source + camera.FRONT_VIDEO_SOURCE.split(" ! ", 1)[1]
    camera.VIDEO_ENCODER = X264
    camera.video_available = lambda: True


class App:
    def __init__(self, root, pattern="ball", modes=None, sink=None, sound=False, **helpers):
        self.root = Path(root)
        Gst.init(None)
        if os.environ.get("TEST_GPU"):
            # A directory holding gtk4paintablesink: run the GPU viewfinder
            # topology on system memory (no GL under Broadway).
            Gst.Registry.get().scan_path(os.environ["TEST_GPU"])
            camera.GPU_SINK = sink or "gtk4paintablesink name=paintable sync=false"
            # The sink runs main-thread work wherever nobody owns the context;
            # a running application always does.
            assert GLib.MainContext.default().acquire()
        sources(pattern)
        fakes.install(root, **helpers)
        if modes:
            camera.VIDEO_MODES.write_text(json.dumps({"version": 1, **modes}))
        self.app = camera.CameraApplication(sunfish=True, front=True, venus=True)
        assert self.app.register(None)
        self.inhibits = []
        self.app.inhibit = lambda window, flags, reason: self.inhibits.append(flags) or 7
        self.app.uninhibit = lambda cookie: None
        self.app.activate()
        self.w = self.app.get_active_window()
        if not sound:  # there is no microphone here
            self.w.video_format = "silent"
        self.directory = self.root / "Pictures" / "Camera"
        self.ready()

    def ready(self):
        w = self.w
        wait(lambda: w.state == "running" and w.capture.get_sensitive() and not w.saving
             and w.video_path is None and not w.storing, f"preview not ready: {w.state} {w.saved.get_text()}")

    def mode(self, name):
        self.w.strip_buttons[name].emit("clicked")

    def format(self, name):
        """"quick" is there only without the calibration of the photo program."""
        for path in (camera.REAR_CALIBRATION, camera.FRONT_CALIBRATION):
            path.unlink(missing_ok=True) if name == "quick" else path.touch()
        self.w._set_modes()
        self.w._choose_format(name)
        self.w._format_changed()

    def shoot(self):
        self.w.capture.emit("clicked")

    def done(self, timeout=30):
        wait_long(lambda: not self.w.saving and self.w.state == "running"
                  and self.w.capture.get_sensitive() and not self.w.background and not self.w.storing,
                  "capture did not finish", timeout)

    def files(self, pattern="*"):
        return sorted(p for p in self.directory.glob(pattern)) if self.directory.exists() else []

    def runs(self):
        path = self.root / "runs"
        return path.read_text().splitlines() if path.exists() else []

    def record(self, seconds):
        self.shoot()
        wait(lambda: self.w.state == "running" and self.w.video_path,
             "no recording: " + self.w.saved.get_text())
        start = self.w.recording_since
        pump(seconds)
        elapsed = time.monotonic() - start
        self.shoot()
        wait_long(lambda: self.w.video_path is None, "did not finalise", 20)
        self.ready()
        return elapsed

    def close(self):
        if not self.w.closing:
            self.w.close()
        # A close during capture leaves the state at "capturing": the app quits.
        wait_long(lambda: self.w.view.pipeline is None and not self.w.view.stopping
                  and not self.w.saving and not self.w.assembling and self.w.shot is None
                  and self.w.video_path is None and not self.w.background and not self.w.storing,
                  "close did not finish", 30)


def wait_long(condition, message, timeout):
    deadline = time.monotonic() + timeout
    context = GLib.MainContext.default()
    while not condition():
        assert time.monotonic() < deadline, message
        context.iteration(False)
        time.sleep(0.003)


def probe(path, count_frames=True):
    result = json.loads(subprocess.check_output(
        ["ffprobe", "-v", "error", "-count_frames", "-show_streams", "-show_format",
         "-of", "json", str(path)]))
    subprocess.run(["ffmpeg", "-v", "error", "-xerror", "-nostdin", "-i", str(path),
                    "-f", "null", "-"], check=True)
    video, = [s for s in result["streams"] if s["codec_type"] == "video"]
    video["duration"] = float(result["format"].get("duration", 0))
    video["audio"] = sum(s["codec_type"] == "audio" for s in result["streams"])
    return video


def packets(path, stream="v"):
    """The timestamps in order, and the packet flags in file order."""
    rows = [line.split(",") for line in subprocess.check_output(
        ["ffprobe", "-v", "error", "-select_streams", stream, "-show_entries", "packet=pts_time,flags",
         "-of", "csv=p=0", str(path)], text=True).split()]
    return sorted(float(row[0]) for row in rows), [row[1] for row in rows]


def longest_gap(times):
    return max(b - a for a, b in zip(times, times[1:]))


def pixel(path, x, y):
    return subprocess.check_output(
        ["ffmpeg", "-v", "error", "-nostdin", "-i", str(path), "-frames:v", "1", "-vf",
         f"format=rgb24,crop=1:1:{x}:{y}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"])


def check_motion(path, root):
    data = path.read_bytes()
    assert path.name.endswith(".MP.jpg") and path.stat().st_mode & 0o077 == 0
    xmp = data[data.index(b"<x:xmpmeta"):data.index(b"</x:xmpmeta>")].decode()
    assert 'GCamera:MotionPhoto="1"' in xmp and 'Item:Semantic="MotionPhoto"' in xmp
    length = int(xmp.split('Item:Semantic="MotionPhoto" Item:Length="')[1].split('"')[0])
    stamp = int(xmp.split('PresentationTimestampUs="')[1].split('"')[0])
    movie = data[-length:]
    assert movie[4:8] == b"ftyp" and data[-length - 2:-length] == b"\xff\xd9"
    clip = root / "embedded.mp4"
    clip.write_bytes(movie)
    video = probe(clip)
    assert video["codec_name"] == "h264" and 1.0 < video["duration"] < 3.0, video
    assert 0 < stamp < video["duration"] * 1e6, (stamp, video["duration"])
    assert int(video["nb_read_frames"]) >= 12
    still = probe(path)  # ordinary viewers open the still
    assert still["codec_name"] == "mjpeg"
    if os.environ.get("EXIFTOOL"):
        tags = json.loads(subprocess.check_output(
            shlex.split(os.environ["EXIFTOOL"]) + ["-j", "-G1", "-a", str(path)]))[0]
        assert tags["XMP-GCamera:MotionPhoto"] == 1, tags
        assert length in tags["XMP-GContainer:DirectoryItemLength"] if isinstance(
            tags["XMP-GContainer:DirectoryItemLength"], list) else \
            tags["XMP-GContainer:DirectoryItemLength"] == length, tags
        extracted = subprocess.check_output(
            shlex.split(os.environ["EXIFTOOL"]) + ["-b", "-MotionPhotoVideo", str(path)])
        assert extracted == movie, len(extracted)
    return video


# --- cases -----------------------------------------------------------------

def gates(root):
    """Old sunfish-shot and no other helpers: nothing pretends to work."""
    a = App(root, flags=fakes.OLD_FLAGS, helpers=())
    w = a.w
    for name, words in (("night", "newer sunfish-shot"), ("portrait", "sunfish-portrait"),
                        ("pano", "sunfish-pano"), ("sphere", "sunfish-pano"),
                        ("slowmo", "120 fps")):
        button = w.strip_buttons[name]
        assert button.has_css_class("unavailable"), name
        a.mode(name)
        assert w.strip == "camera" and words in w.hint.get_text(), (name, w.hint.get_text())
    assert not w.flash_choice.get_sensitive() and "newer" in w.flash_label.get_text()
    assert not w.shadows.get_sensitive()
    # 12 MP zoom is disabled with the reason; the preview-based quick photo zooms.
    a.mode("camera")
    assert not w.zoom_scale.get_sensitive() and "sunfish-shot" in w.hint.get_text()
    w.zoom_scale.set_value(3)
    assert w.zoom == 1 and w.zoom_scale.get_value() == 1
    a.shoot()
    a.done()
    assert a.runs() == ["shot "], a.runs()
    a.format("quick")
    assert w.zoom_scale.get_sensitive()
    w.zoom_scale.set_value(2)
    wait(lambda: preview_zoomed(w, 2, 60), "no zoomed preview")
    a.format("burst")
    wait(lambda: preview_zoomed(w, 1, 120), "zoom not dropped for 12 MP")
    a.mode("video")
    assert not w.stabilise.get_visible() and "Stabilisation" not in w.hint.get_text()
    for name in ("1080p60", "4K30"):
        assert w.quality_buttons[name].has_css_class("unavailable")
        w.quality_buttons[name].emit("clicked")
        assert w.quality == "1080p30" and "not installed" in w.hint.get_text()
    assert not w.stabilise.get_sensitive()
    a.close()


def strip(root):
    a = App(root)
    w = a.w
    labels = {"night": "Night Sight", "portrait": "Take Portrait", "camera": "Take Photo",
              "video": "Start Video", "pano": "Start Panorama", "sphere": "Start Photo Sphere",
              "timelapse": "Start Time Lapse", "camera ": "Take Photo"}
    for name, label in labels.items():
        name = name.strip()
        if name in ("pano", "sphere", "timelapse"):
            a.mode("more")
            assert w.more_box.get_visible()
        a.mode(name)
        assert w.strip == name and not w.more_box.get_visible()
        assert w.capture.get_label() == label, (name, w.capture.get_label())
        assert w.zoom_row.get_visible() == (name not in ("pano", "sphere"))
        assert w.strip_buttons["more" if name in ("pano", "sphere", "timelapse")
                               else name].has_css_class("active")
    # The format list and the strip stay in step, both ways.
    w._choose_format("raw")
    a.mode("video")
    assert w._selected_mode() == "silent"
    a.mode("camera")
    assert w._selected_mode() == "raw"
    a.mode("night")
    w.flip.emit("clicked")
    wait(lambda: w.front, "flip button did not switch")
    a.ready()
    assert w.strip == "night" and w.capture.get_label() == "Night Sight"
    assert not w.flash_choice.get_sensitive() and "front" in w.flash_label.get_text()
    w.flip.emit("clicked")
    wait(lambda: not w.front, "flip back")
    a.ready()
    a.close()


def burst(root):
    a = App(root)
    w = a.w
    w.zoom_scale.set_value(2.5)
    wait(lambda: w.view.viewfinder.zoom == 2.5 if w.view.live else w.texture.get_width() < 60,
         "preview not zoomed")
    w._pinch_begin()
    w._pinch_changed(None, 100)
    assert w.zoom == 7
    w._pinch_changed(None, 1.0)
    w._focus_tap(None, 1, 1, 1)
    assert not w.tap_box.get_visible()  # a pinch is not a tap
    w._pinch_end()
    wait(lambda: w.pinch is None, "pinch never ended")
    w.zoom_scale.set_value(2.5)
    width, height = w.picture.get_width(), w.picture.get_height()
    w._focus_tap(None, 1, width / 2, height / 2)
    assert w.tap_box.get_visible() and w.shadows_row.get_visible() and w.view.focus
    w.exposure.set_value(3)
    w.shadows.set_value(-2)
    assert abs(w.view.pipeline.get_by_name("shadowstill" if w.view.live else "shadows").get_property("gamma") - (1 - 2 / 3 * .35)) < .01
    w.flash_choice.set_selected(2)
    a.shoot()
    a.done()
    assert a.runs()[-1] == ("shot --focus-window 1512 1008 1008 --ev-thirds 3 --shadows -0.67 "
                            "--zoom 2.50 --flash on"), a.runs()
    jpeg, = a.files("*.jpg")
    assert w.last_item == jpeg and w.gallery.get_sensitive()
    wait(lambda: w.gallery_image.get_paintable() is not None, "no thumbnail")
    with patch.object(camera.Gio.AppInfo, "launch_default_for_uri") as launch:
        w.gallery.emit("clicked")
        launch.assert_called_once_with(jpeg.as_uri(), None)
    w._reset_tap()
    assert not w.tap_box.get_visible() and w.shadows.get_value() == 0 and w.view.focus is None
    a.close()
    # A second window finds the last item and the choices again.
    again = camera.CameraWindow(a.app)
    assert again.last_item == jpeg and again.gallery.get_sensitive()
    assert again.flash_choice.get_selected() == 2 and again.strip == "camera"
    again.close()
    settings = a.root / ".config" / "bengalos-camera.json"
    for text in ("[]", "{", settings.read_text().replace('"burst"', '"nonsense"')
                 .replace('"1080p30"', "[3]")):
        settings.write_text(text)
        again = camera.CameraWindow(a.app)
        assert (again.quality, again._selected_mode()) == ("1080p30", "burst"), text
        again.close()


def first_sound(root):
    """The first video of a new installation has sound, as in the stock camera. A chosen Silent stays."""
    a = App(root, sound=True)
    w = a.w
    w.audio = w.audio.replace("pulsesrc", "audiotestsrc is-live=true wave=silence")
    a.mode("video")
    assert w._selected_mode() == "mic"
    a.record(1.5)
    video, = a.files("*.mp4")
    assert probe(video)["audio"] == 1
    w._choose_format("silent")
    a.record(1.5)
    video, = set(a.files("*.mp4")) - {video}
    assert probe(video)["audio"] == 0
    a.close()
    again = camera.CameraWindow(a.app)
    assert again.video_format == "silent"
    again.close()
    for branch, wanted in ((None, "silent"), (w.audio, "mic")):  # without the plugins there is no such choice
        (a.root / ".config" / "bengalos-camera.json").unlink()
        with patch.object(camera, "microphone_branch", lambda: branch):
            again = camera.CameraWindow(a.app)
        assert again.video_format == wanted and wanted in again.mode_keys
        again.close()


def night(root):
    a = App(root)
    w = a.w
    a.mode("night")
    w.tripod.set_active(True)
    a.shoot()
    wait(lambda: w.capture.get_label() == "Finish now" and w.night_frames >= 3, "no night progress")
    assert w.capture.get_sensitive() and w.status.get_text() == "Hold still"
    a.shoot()
    a.shoot()
    a.done()
    assert a.runs()[0].startswith("shot --flash") is False and "--night --tripod" in a.runs()[0]
    assert "--flash" not in a.runs()[0]
    assert "interrupted=True" in a.runs()[1] and "frames=15" not in a.runs()[1], a.runs()
    assert len(a.files("*.jpg")) == 1 and w.capture.get_label() == "Night Sight"
    assert w.strip == "night"
    w.tripod.set_active(False)
    a.shoot()
    # The preview is back while the frames are still merged.
    wait_long(lambda: w.saved.get_text().startswith("Fine-tuning image "),
              "no processing progress", 15)
    assert w.capture.get_label() == "Night Sight" and w.background and not w.shot
    a.done()
    assert "interrupted=False" in a.runs()[-1] and "--tripod" not in a.runs()[-2]
    assert len(a.files("*.jpg")) == 2 and not a.files(".burst-*")
    # Night Sight at 2x, handheld then tripod: the real tool must accept these.
    w.zoom_scale.set_value(2)
    for tripod, expected in ((False, "shot --zoom 2.00 --night"), (True, "shot --zoom 2.00 --night --tripod")):
        w.tripod.set_active(tripod)
        a.shoot()
        a.done()
        assert a.runs()[-2] == expected, a.runs()
    assert len(a.files("*.jpg")) == 4 and not a.files(".burst-*")
    # Closed with all its frames before the camera is free, or after "Finish now": the photo is kept.
    (a.root / "release-late").touch()
    for photos, early in ((5, False), (6, True)):
        a.shoot()
        if early:
            wait(lambda: w.capture.get_label() == "Finish now" and w.night_frames >= 2, "no night progress")
            a.shoot()
        else:
            wait_long(lambda: w.job and w.job.get("captured"), "no captured line", 10)
        assert w.shot is not None and not w.job.get("released")
        w.close()
        wait_long(lambda: w.shot is None and not w.background, "the merge does not end", 15)
        assert len(a.files("*.jpg")) == photos and not a.files(".burst-*"), (photos, a.runs()[-1])
        assert f"interrupted={early}" in a.runs()[-1], a.runs()
        w.reopen()
        a.ready()
    a.close()


def night_close(root):
    a = App(root)
    a.mode("night")
    a.shoot()
    wait(lambda: a.w.night_frames >= 2, "no night progress")
    a.w.close()
    a.close()
    assert not a.files() and a.runs()[-1] == "told to end"  # killed, it would leave the flash on


def night_timer(root):
    a = App(root)
    a.mode("night")
    a.w.timer_choice.set_selected(1)
    a.shoot()
    assert a.w.countdown and a.w.capture.get_label() == "Cancel" and not a.runs()
    wait_long(lambda: a.w.night_frames >= 1, "timer never started night", 10)
    a.shoot()
    a.done()
    assert len(a.files("*.jpg")) == 1
    a.close()


def touch(w, widget):
    """The window's own look at a finger on the middle of widget: True if it goes no further."""
    native = widget.get_native()
    _found, area = widget.compute_bounds(native)
    left, top = native.get_surface_transform()
    event = SimpleNamespace(get_surface=native.get_surface, get_event_type=lambda: Gdk.EventType.TOUCH_BEGIN,
                            get_event_sequence=lambda: None,
                            get_position=lambda: (
        True, left + area.get_x() + area.get_width() / 2, top + area.get_y() + area.get_height() / 2))
    return w._touched(SimpleNamespace(get_current_event=lambda: event))


def stock_merge(root):
    """The merge of the stock camera only where it was measured: the photo without zoom, both cameras."""
    a = App(root, flags=fakes.FLAGS.replace("[--wide]", "[--wide] [--spatial-merge]"))
    w = a.w

    def asked(**job):
        return "--spatial-merge" in w._shot_arguments({"mode": "burst", "raw": False, "night": False, "zoom": 1, **job})

    assert asked() and asked(mode="raw", raw=True)
    assert not asked(zoom=2) and not asked(mode="night", night=True) and not asked(mode="portrait")
    a.shoot()
    a.done()
    assert "--spatial-merge" in a.runs()[-1], a.runs()
    w.front = True
    assert asked() and not asked(mode="night", night=True)
    w.front = False
    w.shot_flags -= {"--spatial-merge"}  # an older program
    assert not asked()
    a.close()


def options(root):
    """What opens never lies over the shutter's row. A touch beside it only closes it; the
    shutter's row, as in the stock camera, closes it and works."""
    a = App(root)
    w = a.w
    row = (w.capture, w.flip, w.gallery)

    def walk(widget):
        assert not widget.get_mapped() or not isinstance(widget, (Gtk.DropDown, Gtk.ComboBox)), widget
        child = widget.get_first_child()
        while child:
            walk(child)
            child = child.get_next_sibling()

    def clear(popover):
        surface, (left, top) = popover.get_surface(), w.get_surface_transform()
        _found, box = popover.get_first_child().compute_bounds(popover)  # without its shadow
        x = surface.get_position_x() + popover.get_surface_transform()[0] - left + box.get_x()
        y = surface.get_position_y() + popover.get_surface_transform()[1] - top + box.get_y()
        width, height = box.get_width(), box.get_height()
        for widget in row:
            _found, area = widget.compute_bounds(w)
            assert y + height <= area.get_y() + 1 or x + width <= area.get_x() + 1, (
                x, y, width, height, area.get_x(), area.get_y(), w.get_width(), w.get_height(), w.strip, w.body.get_orientation())

    w.top_box.append(Gtk.Box(width_request=440, height_request=90))
    for size in ((360, 700), (780, 320)):  # the phone's window, both ways
        w.set_size_request(*size)
        w.set_default_size(*size)
        w.queue_resize()  # Broadway without a browser does not lay out again by itself
        wait(lambda: (w.shutter_row.compute_bounds(w)[1].get_x() > 100) == (size[0] > size[1]), "layout")
        for strip in ("camera", "night", "portrait", "video"):
            a.mode(strip)
            pump(.2)
            for button in (w.settings, w.top_button):
                popover = button.get_popover()
                button.set_visible(True)
                before = w._selected_mode(), w.strip, w.front
                for widget in (w.picture, w.strip_buttons["night"], w.status, *row):
                    button.popup()
                    popover.queue_resize()
                    pump(.2)
                    assert popover.get_visible()
                    clear(popover)
                    walk(popover)
                    assert touch(w, widget) == (widget not in row), widget
                    assert not popover.get_visible()
                    assert not touch(w, widget)
                assert (w._selected_mode(), w.strip, w.front) == before
            w.top_button.set_visible(False)
    walk(w)
    a.close()


def no_hdr(root):
    """The plain picture of the preview is no choice, also not one from an old settings file.
    Without the photo program or its calibration it is what is left, and the screen says so."""
    settings = Path(root) / ".config" / "bengalos-camera.json"
    settings.parent.mkdir()
    settings.write_text(json.dumps({"quality": "1080p30", "speed": 30, "motion": False,
                                    "stabilise": False, "flash": 0, "grid": 0, "photo": "quick",
                                    "video": "silent"}))
    a = App(root)
    w = a.w
    for front in (False, True):
        assert w.mode_keys[:2] == ["burst", "raw"] and "quick" not in w.mode_keys
        assert w._selected_mode() == "burst" and "preview" not in w.hint.get_text()
        w.flip.emit("clicked")
        wait(lambda: w.front != front, "flip")
        a.ready()
    # The log names what was touched and what changed by it.
    events = []
    with patch.object(camera.diag, "event", lambda name, **what: events.append((name, what))):
        w.settings.popup()
        raw, view = w.mode.get_last_child(), w.settings.get_popover().get_child()
        wait(lambda: raw.get_width() > 0 and view.get_height() > 100, "options not laid out")
        pump(.3)
        assert not touch(w, raw) and w.settings.get_popover().get_visible()
        raw.emit("clicked")
        assert ("touch", {"on": "Label RAW + JPEG < Button RAW + JPEG"}) in events, events
        name, what = [event for event in events if event[0] == "controls"][-1]
        assert what["changed"] == ["mode"] and what["touched"].endswith("Button RAW + JPEG") and what["ago_ms"] < 999
    # The options have only the formats of the mode in front.
    for strip, formats in (("video", ["silent", "mic"]), ("camera", ["burst", "raw"])):
        a.mode(strip)
        assert list(w.formats_shown) == formats and len(w.mode.names) == 2, w.formats_shown
        assert w._selected_mode() == {"video": "silent", "camera": "raw"}[strip]
    a.format("quick")
    assert "raw" not in w.mode_keys and w._selected_mode() == "quick" and w.hint.get_visible()
    assert "calibration" in w.hint.get_text() and "copies of the preview" in w.hint.get_text()
    a.shoot()
    a.done()
    assert len(a.files("*.png")) == 1 and not a.runs()
    a.close()


def helper_fail(root):
    a = App(root)
    w = a.w
    (a.root / "shot-fail").touch()
    for mode in ("night", "portrait", "camera"):
        a.mode(mode)
        a.shoot()
        a.done()
        assert "Couldn’t take the photo" in w.saved.get_text(), (mode, w.saved.get_text())
        assert not a.files() and w.strip == mode
    a.close()


def helper_stuck(root):
    """A photo program that hangs is ended; one that only takes long and says so is not."""
    a = App(root)
    w = a.w
    quick = {"photo": 1.5, "night": 1.5, "tripod": 1.5, "released": 1.5}
    with patch.dict(camera.SILENT, quick):
        a.mode("night")
        a.shoot()
        a.done()
        assert len(a.files("*.jpg")) == 1, w.saved.get_text()
        for name, mode in (("shot-hang", "camera"), ("shot-hang", "night"), ("merge-slow", "camera")):
            (a.root / name).touch()
            a.mode(mode)
            started = time.monotonic()
            a.shoot()
            wait_long(lambda: not w.saving and not w.background and "Couldn’t take" in w.saved.get_text(),
                      "the camera is gone for ever", 12)
            a.done()
            assert len(a.files("*.jpg")) == 1 and not a.files(".burst-*") and w.strip == mode
            (a.root / name).unlink()
        a.mode("camera")
        a.shoot()
        a.done()
    assert len(a.files("*.jpg")) == 2
    a.close()


def leadin_stuck(root):
    """An encoder without a key frame: Stop, or a while, ends the recording and says so."""
    a = App(root, modes={"rear": {"1080p60": [320, 180]}})
    w = a.w
    a.mode("video")
    w.quality_buttons["1080p60"].emit("clicked")
    a.ready()
    with patch.object(type(w.view), "_lead_in", lambda *_: Gst.PadProbeReturn.OK), \
            patch.object(camera, "LEADIN_LIMIT", 2):
        for stop in (True, False):
            a.shoot()
            wait(lambda: w.video_path and w.state == "running", "no recording")
            if stop:
                a.shoot()
            wait_long(lambda: w.video_path is None, "it never ends", 10)
            a.ready()
            assert "encoder failed" in w.saved.get_text() and not a.files(), w.saved.get_text()
    a.close()


def portrait(root):
    a = App(root)
    w = a.w
    a.mode("portrait")
    a.shoot()
    a.done()
    assert a.runs()[-1] == "portrait --strength 0.60", a.runs()
    w.blur.set_value(.8)
    w.zoom_scale.set_value(2)
    a.shoot()
    a.done()
    assert a.runs()[-2].endswith("--zoom 2.00 --flash off") and a.runs()[-1] == "portrait --strength 0.80"
    assert len(a.files("*.jpg")) == 4 and len(a.files("*-PORTRAIT.jpg")) == 2
    assert w.last_item.name.endswith("-PORTRAIT.jpg") and not a.files(".burst-*")
    (a.root / "portrait-fail").touch()
    a.shoot()
    a.done()
    assert "Portrait failed" in w.saved.get_text()
    assert len(a.files("*.jpg")) == 5 and len(a.files("*-PORTRAIT.jpg")) == 2
    (a.root / "portrait-fail").unlink()
    (a.root / "portrait-nobody").touch()
    a.shoot()
    a.done()
    assert "No person found" in w.saved.get_text()
    (a.root / "portrait-nobody").unlink()
    for path in (w.last_item,):
        path.unlink()  # keep the counts below
    (a.root / "portrait-hang").touch()
    a.shoot()
    wait(lambda: len(a.runs()) and a.runs()[-1].startswith("portrait") and w.background
         and "subject" in w.saved.get_text(), "portrait step not reached")
    # It hangs: closing waits, then gives up on the effect and keeps the photo.
    with patch.object(camera, "CLOSE_LIMIT", 2):
        w.close()
        a.close()
    assert len(a.files("*.jpg")) == 6 and not a.files(".burst-*")


def motion(root):
    a = App(root, helpers=())  # without faces, the valve follows Motion alone
    w = a.w
    w.motion.set_active(True)
    wait(lambda: len(w.moments) > 25, "no preview moments")
    for key in ("burst", "raw", "quick"):
        a.format(key)
        wait(lambda: w.view.moments, "moments not running")
        pump(1.6)
        before = a.files("*.MP.jpg")
        a.shoot()
        assert not w.capture.get_sensitive() and "Motion" in w.saved.get_text()
        a.shoot()
        a.done()
        new, = set(a.files("*.MP.jpg")) - set(before)
        assert w.saved.get_text() == "Saved Motion Photo " + new.name, w.saved.get_text()
        check_motion(new, a.root)
        assert w.last_item == new and w.top_button.get_visible()
        if key == "raw":
            assert new.with_name(new.name.replace(".MP.jpg", ".dng")).read_bytes() == b"dng"
        assert not a.files(".burst-*") and not a.files(".motion-*")
    # Top Shot: ranked moments, another one can be kept.
    assert 2 <= len(w.topshot) <= 5
    button = w.top_box.get_first_child().get_next_sibling()
    button.emit("clicked")
    wait(lambda: "-TOP-" in w.saved.get_text(), "the moment is not saved")
    chosen, = a.files("*-TOP-*.jpg")
    assert chosen.read_bytes() == w.topshot[1][1] and w.last_item == chosen
    assert probe(chosen)["codec_name"] == "mjpeg"
    button.emit("clicked")
    wait(lambda: "already saved" in w.saved.get_text(), "saved twice")
    assert len(a.files("*-TOP-*.jpg")) == 1 and not a.files(".*")
    best = camera.best_moments([(0, b"a" * 10, 0), (0.1, b"a" * 30, 0), (1, b"a" * 20, 0),
                                (2, b"a" * 15, 1.5)])
    assert [f[0] for f in best] == [2, 0.1, 1]
    w.motion.set_active(False)
    wait(lambda: not w.view.moments, "moments still running")
    a.close()


def motion_fail(root):
    """A broken clip encoder keeps the still."""
    a = App(root)
    w = a.w
    w.motion.set_active(True)
    pump(2)
    camera.VIDEO_ENCODER = "no_such_encoder"
    for key in ("burst", "quick"):
        a.format(key)
        pump(1.6)
        a.shoot()
        a.done()
        assert "without motion" in w.saved.get_text(), w.saved.get_text()
    assert len(a.files("*.jpg")) == 2 and not a.files("*.MP.jpg") and len(a.files()) == 2
    a.close()


def motion_no_frames(root):
    a = App(root, helpers=())
    a.w.motion.set_active(True)
    pump(1)
    for key in ("burst", "quick"):
        a.format(key)
        pump(.5)
        with patch.object(a.w, "moments", deque(maxlen=0)):
            a.shoot()
            a.done()
        assert "without motion" in a.w.saved.get_text(), a.w.saved.get_text()
    assert len(a.files("*.jpg")) == 2 and not a.files("*.MP.jpg")
    a.close()


def motion_close(root):
    a = App(root)
    a.w.motion.set_active(True)
    pump(2)
    a.shoot()
    a.w.close()
    a.close()
    assert not a.files() and not a.runs()


def motion_close_saving(root):
    a = App(root)
    a.w.motion.set_active(True)
    pump(2)
    a.shoot()
    # In front of the preview, where the helper's end is noticed before its last line.
    wait_long(lambda: a.w.background or a.w.assembling, "never assembled", 20)
    a.w.close()
    assert a.w.closing
    a.close()
    movie, = a.files()
    check_motion(movie, a.root)


def guided_capture(a, kind, prefix, count):
    w = a.w
    w.strip_buttons["more"].emit("clicked")
    a.mode(kind)
    if kind == "pano":  # which way it can go shows before the start
        for held, text in (("left-up", "Sweep slowly up or down."), ("normal", "Turn slowly to either side.")):
            w._held(held)
            assert w.hint.get_text().startswith(text) and w.guides.turning["hint"] == "turn"
            assert w.guides.get_visible()
            w.guides.do_snapshot(camera.Gtk.Snapshot())
    else:
        assert w.guides.turning is None
    a.shoot()
    assert w.sweep and w.sweep["guide"] and w.toggle.get_label() == "Cancel"
    assert not w.zoom_row.get_visible() and not w.selector.get_sensitive()
    assert not w.strip_buttons["camera"].get_sensitive()
    guide = w.sweep["guide"]
    if kind == "pano":  # no dot: arrows, warnings and the angle
        wait_long(lambda: w.guides.turning is not camera.SWEEP_WAITS, "no guidance", 10)
        assert w.guides.aim is None and "°" in w.status.get_text()
        wait(lambda: w.guides.turning["hint"] == "turn" and w.hint.get_text() == camera.SWEEP_WAYS[False],
             "the wrong way is not said while the arrows show")
        for hint in ("move", "turn", "tilt", *camera.SWEEP_HINTS):  # each draws
            for vertical in (False, True):
                w.guides.turning = dict(w.guides.turning, hint=hint, vertical=vertical)
                w.guides.do_snapshot(camera.Gtk.Snapshot())
        wait_long(lambda: len(w.guides.strips) >= 2, "no strips", 10)
        assert w.capture.get_label() == "Finish"
        assert w.guides.strips[0][2].get_height() == camera.STRIP_HEIGHT
        w.guides.do_snapshot(camera.Gtk.Snapshot())
        w.guides.add_strip(-1.0, 0, w.guides.strips[0][2])
        assert [strip[0] for strip in w.guides.strips] == [-1.0]  # the first way was given up
        w.guides.do_snapshot(camera.Gtk.Snapshot())
    else:
        wait_long(lambda: w.guides.aim and w.guides.get_visible(), "no aim dot", 10)
        first = next(iter(w.guides.aim))
        assert w.guides.aim[first][0] > 0 and w.guides.aim[first][1] > 0  # right and below centre
        assert w.hint.get_text() in camera.GUIDE_HINTS.values()
        w.guides.do_snapshot(camera.Gtk.Snapshot())
        # Every dot is drawn where the newest message has it: easing trails the hand.
        grid, discs = camera.FramingGrid(), []
        with (patch.object(grid, "add_tick_callback") as eased,
              patch.object(grid, "_disc", lambda _snapshot, x, *_rest: discs.append(x))):
            for x in (0, .2):
                grid.set_aim({1: (x, 0, 3)})
            grid._draw_aim(camera.Gtk.Snapshot(), 0, 0, 100, 100)
            assert not eased.called and discs[0] == 70, discs
            # One behind the phone or outside of the picture is not held at its edge. Only the
            # last one of all is large wherever it is: not the last one in front.
            del discs[:]
            behind = (*camera.aim_offset(80, 5, *camera.VIEW), 117)
            for aim in ({1: behind}, {1: (*camera.aim_offset(60, 0, *camera.VIEW), 60)},
                        {1: (.3, 0, 23), 2: behind}):
                grid.set_aim(aim)
                grid._draw_aim(camera.Gtk.Snapshot(), 0, 0, 100, 100)
            assert discs == [50] * 3, discs
            grid.set_aim({1: (.3, 0, 23)})
            grid._draw_aim(camera.Gtk.Snapshot(), 0, 0, 100, 100)
            assert discs[3:] == [80, 50], discs
    if count:  # the guide says when it has every target
        wait_long(lambda: any(a.directory.glob(prefix + "*.jpg")) if a.directory.exists() else False,
                  "no stitched output", 20)
    a.done()
    wait(lambda: guide.pano.poll() is not None, "the helper still runs")
    assert guide.pano.poll() is not None and guide.imu.poll() is not None
    assert not a.files(".pano-*") and w.strip == kind and w.guides.aim is None
    assert not w.guides.strips and w.guides.turning == (camera.SWEEP_WAITS if kind == "pano" else None), (w.guides.strips, w.guides.turning)


def busy_guide(root):
    """A guide that does not read for a while: the pipe is full, and still no reply is lost."""
    (root / "busy").mkdir()
    slow, flood = root / "slow-guide", root / "flood-imu"
    slow.write_text("#!/usr/bin/python3\nimport sys, time, pathlib\ntime.sleep(4)\n"
                    "with open(sys.argv[2] + '/told', 'w') as told:\n"
                    "    for line in sys.stdin:\n"
                    "        if line[0] == '{': told.write(line)\n"
                    "        if 'done' in line: break\n")
    flood.write_text("#!/usr/bin/python3\nwhile True: print('g 1 0 0 0', flush=True)\n")
    slow.chmod(0o755), flood.chmod(0o755)
    with patch.object(camera, "IMU_PROGRAM", str(flood)):
        guide = camera.SweepGuide([str(slow), "--guide", str(root / "busy")], print)
        time.sleep(1)
        guide.reply({"captured": 3, "file": "f03.jpg"})
        good = guide.stop()
    told = (root / "busy" / "told").read_text()
    assert good and "captured" in told and "done" in told, (good, told)
    shutil.rmtree(root / "busy")


def pano(root):
    a = App(root)
    w = a.w
    busy_guide(a.root)
    size = []
    w.view.grab(lambda pixels: size.extend(pixels[1:3]))
    wait(lambda: size, "no picture")
    focal = f"focal={3129 / 4032 * max(size):.1f}"
    held = []
    w.view.hold_3a = held.append
    for kind, prefix, count in (("pano", "Pano-", 3), ("sphere", "Sphere-", 4)):
        a.runs() and (a.root / "runs").unlink()
        guided_capture(a, kind, prefix, count)
        extra = " --sphere" if kind == "sphere" else ""
        assert a.runs() == [f"guide --guide{extra}", f"guided {count}",
                            f"pano sphere={kind == 'sphere'} film={kind == 'pano'} {focal}",
                            f"stitched {count}"], a.runs()
        # Held for the film only: the sphere takes every picture with its own exposure.
        assert held == ([True, False] if kind == "pano" else [False])
        held.clear()
    # A broken stock rule ends the sweep and keeps what there is.
    (a.root / "guide-slow").touch()
    a.mode("more")
    a.mode("pano")
    a.shoot()
    wait_long(lambda: w.sweep["count"] == 2, "no frames", 10)
    sweep = w.sweep
    w._guide_message(sweep, {"type": "done", "captured": 2, "reason": "tilt"})
    assert w.saved.get_text() == camera.SWEEP_STOPS["tilt"] and w.job is sweep
    # The camera goes on while the stitcher works.
    wait(lambda: w.background and w.state == "running" and w.capture.get_sensitive(), "no preview")
    a.done()
    assert a.runs()[-1] == "stitched 2"
    (a.root / "guide-slow").unlink()
    # What the guide has kept counts, not what it has shown.
    (a.root / "guide-mute").touch(), (a.root / "guide-slow").touch()
    a.mode("more")
    a.mode("pano")
    a.shoot()
    kept = Path(w.sweep["stage"].name) / "frames/frames.jsonl"
    wait_long(lambda: kept.exists() and kept.read_text().count("\n") == 2, "no frames", 10)
    pump(.2)
    assert w.sweep["count"] == 1
    a.shoot()
    a.done()
    assert a.runs()[-1] == "stitched 2", w.saved.get_text()
    (a.root / "guide-mute").unlink(), (a.root / "guide-slow").unlink()
    # Finish early after two frames; the gyro axes file is passed on when there is one.
    camera.EIS_CALIBRATION.touch()
    (a.root / "guide-slow").touch()
    a.mode("more")
    a.mode("pano")
    a.shoot()
    wait_long(lambda: w.sweep["count"] == 2, "no frames", 10)
    sweep, stop = w.sweep, w.sweep["guide"].stop
    with patch.object(sweep["guide"], "stop", lambda: (time.sleep(1), stop())):
        began = time.monotonic()
        a.shoot()
        assert time.monotonic() - began < .5 and sweep["ending"].is_alive() and w.saving
        a.done()
    assert a.runs()[-1] == "stitched 2" and "--calibration" in a.runs()[-4], a.runs()
    (a.root / "guide-slow").unlink()
    camera.EIS_CALIBRATION.unlink()
    assert len(a.files("*.jpg")) == 5
    # A sensor that goes away in the middle ends the sweep at once.
    a.mode("more")
    a.mode("sphere")
    a.shoot()
    wait_long(lambda: w.guides.aim, "no aim dot", 10)
    w.sweep["guide"].imu.send_signal(signal.SIGSTOP)
    wait_long(lambda: not w.sweep, "a dead sensor is not noticed", 4)
    a.done()
    # A sensor that never answers: Panorama falls back to the timer, Photo Sphere gives up.
    camera.GUIDE_TIMEOUT = 2
    for name in ("imu-fail", "guide-silent"):
        (a.root / name).touch()
        a.mode("more")
        a.mode("sphere")
        a.shoot()
        wait_long(lambda: not w.sweep, "dead sensor ignored", 10)
        a.done()
        assert "Nothing was saved" in w.saved.get_text() and w.state == "running"
        a.mode("more")
        a.mode("pano")
        a.shoot()
        wait_long(lambda: w.sweep["count"] >= 2, "no timed frames", 15)
        assert w.sweep["guide"] is None and "Sweep slowly" in w.saved.get_text()
        a.shoot()
        a.done()
        assert a.runs()[-2].startswith("pano sphere=False") and a.runs()[-1].startswith("stitched")
        (a.root / name).unlink()
    camera.GUIDE_TIMEOUT = 8
    assert not a.files(".pano-*") and len(a.files("*.jpg")) == 7
    # The front camera and a phone without sunfish-imu sweep on the timer.
    w.flip.emit("clicked")
    wait(lambda: w.front, "front")
    a.ready()
    size.clear()
    w.view.grab(lambda pixels: size.extend(pixels[1:3]))
    wait(lambda: size, "no picture")
    front = f"focal={2266 / 3264 * max(size):.1f}"
    a.mode("more")
    a.mode("sphere")
    assert w.strip == "pano" and "rear camera" in w.hint.get_text()
    a.mode("more")  # close the tray again
    camera.SWEEP_FRAMES = {"pano": 3, "sphere": 60}  # reaches the limit by itself
    a.mode("more")
    a.mode("pano")
    a.shoot()
    assert w.sweep["guide"] is None
    wait_long(lambda: not w.sweep, "no limit", 10)
    a.done()
    assert a.runs()[-2:] == [f"pano sphere=False film=False {front}", "stitched 3"], a.runs()
    camera.SWEEP_FRAMES = {"pano": 30, "sphere": 60}
    w.flip.emit("clicked")
    wait(lambda: not w.front, "rear")
    a.ready()
    # Cancel, too short, helper failure, disk full, camera loss.
    a.mode("more")
    a.mode("pano")
    a.shoot()
    sweep, stop, held[:] = w.sweep, w.sweep["guide"].stop, []
    guide = sweep["guide"]
    # A helper that hangs may not stop the window: it is waited for on another thread.
    with patch.object(guide, "stop", lambda: (time.sleep(1), stop())):
        began = time.monotonic()
        w.toggle.emit("clicked")
        assert time.monotonic() - began < .5 and sweep["ending"].is_alive()
        assert not w.sweep and w.saved.get_text() == "Cancelled." and w.state == "running"
        assert held == [False] and w.view.film is None
        wait(lambda: sweep["ending"] is None, "the helper was not stopped")
    assert guide.pano.poll() is not None and guide.imu.poll() is not None
    assert not Path(sweep["stage"].name).exists()
    a.shoot()
    a.shoot()
    a.done()
    assert not w.sweep and "two frames" in w.saved.get_text()
    (a.root / "pano-fail").touch()
    a.shoot()
    wait_long(lambda: w.sweep is None, "no frames", 10)
    a.done()
    assert "Couldn’t stitch" in w.saved.get_text()
    (a.root / "pano-fail").unlink()
    (a.root / "guide-silent").touch()  # or the guide finishes before the first space check
    a.shoot()
    with patch.object(camera, "free_space", return_value=1):
        wait_long(lambda: not w.sweep, "full disk ignored", 10)
        a.done()
    assert "free storage" in w.saved.get_text()
    (a.root / "guide-silent").unlink()
    a.shoot()
    with patch.object(Path, "write_bytes", side_effect=OSError(28, "No space left on device")):
        wait_long(lambda: not w.sweep, "write failure ignored", 10)
        a.done()
    assert "free storage" in w.saved.get_text()
    a.ready()
    # Storage or camera fail later: what was taken is kept, and it says what is missing.
    (a.root / "guide-slow").touch()
    a.shoot()
    wait_long(lambda: w.sweep["count"] == 2, "no frames", 10)
    with patch.object(Path, "write_bytes", side_effect=OSError(28, "No space left on device")):
        wait_long(lambda: not w.sweep, "write failure ignored", 10)
    a.done()
    assert "last part is missing" in w.saved.get_text() and len(a.files("*.jpg")) == 9
    a.shoot()
    wait_long(lambda: w.sweep["count"] == 2, "no frames", 10)
    w.view.stop("lost")
    wait_long(lambda: len(a.files("*.jpg")) == 10, "the camera took the panorama with it", 10)
    a.ready() if w.state == "running" else w.toggle.emit("clicked")
    (a.root / "guide-slow").unlink()
    a.ready()
    a.shoot()
    w.view.stop("lost")
    wait(lambda: w.state == "stopped", "stop")
    wait(lambda: not w.sweep and "Nothing was saved" in w.saved.get_text(), "not said")
    wait(lambda: len(a.files()) == 10, "the frames were left behind")
    a.close()


def pano_close(root):
    a = App(root)
    (a.root / "guide-slow").touch()
    a.mode("more")
    a.mode("pano")
    a.shoot()
    wait_long(lambda: a.w.sweep["count"] >= 2, "no frames", 10)
    ending = a.w.sweep
    a.w.close()
    a.close()
    # Only Cancel throws pictures away.
    wait_long(lambda: ending["ending"] is None and len(a.files("Pano-*.jpg")) == 1, "nothing saved", 20)
    wait(lambda: len(a.files()) == 1 and not a.w.background, "left behind")


def pano_close_stitch(root):
    a = App(root, helpers=("portrait", "pano", "faces"))  # no sunfish-imu: timed frames
    a.mode("more")
    a.mode("sphere")
    assert a.w.strip == "camera" and "motion sensor" in a.w.hint.get_text()
    a.mode("more")
    a.mode("more")
    a.mode("pano")
    (a.root / "pano-hang").touch()
    a.shoot()
    wait_long(lambda: a.w.sweep["count"] >= 2, "no frames", 10)
    a.shoot()
    wait_long(lambda: a.w.background and a.runs(), "helper not started", 10)
    a.w.close()
    pump(1)
    assert not a.files("Pano-*.jpg") and a.w.background
    (a.root / "pano-hang").unlink()
    a.close()
    wait_long(lambda: len(a.files("Pano-*.jpg")) == 1, "closing lost the panorama", 10)
    wait(lambda: len(a.files()) == 1 and not a.w.background, "left behind")


# A sunfish-imu for the real guide: still, then turning to the yaw named in $HOME/yaw.
TURNING_IMU = '''#!/usr/bin/python3
import math, os, time
from pathlib import Path
home = Path(os.environ["HOME"])
target, turn, yaw, last = home / "yaw", home / "turn", 0.0, time.monotonic()
while True:
    time.sleep(.01)
    now = time.monotonic()
    step = float(target.read_text() or 0) - yaw if target.exists() else 0.0
    if turn.exists():  # start time: then 75 degrees at 15 a second
        since = time.clock_gettime(time.CLOCK_BOOTTIME) - float(turn.read_text() or 1e18)
        step = max(0, min(75, 15 * since)) - yaw
    step = max(-20 * (now - last), min(20 * (now - last), step))
    yaw, rate, last = yaw + step, math.radians(step) / (now - last), now
    stamp = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    # This phone's stream is the Android frame turned half round: up is -y when
    # it stands upright, so turning right is +y.
    print(f"a {stamp} 0 -9.81 0", flush=True)
    print(f"g {stamp} 0 {rate} 0", flush=True)
'''


def view_of_cylinder(width, height, yaw, focal):
    """Grey rectangles painted on a cylinder, seen by a camera turned yaw degrees right."""
    random_ = random.Random(1)
    paint = [bytearray([128]) * 1200 for _ in range(2048)]
    for _ in range(6000):
        x, y = random_.randrange(2048), random_.randrange(1200)
        w, h, grey = random_.randrange(8, 60), random_.randrange(8, 60), random_.randrange(256)
        for column in paint[x:x + w]:
            column[y:y + h] = bytes([grey]) * len(column[y:y + h])
    rows = bytearray(width * height * 3)
    for x in range(width):
        u = (x + .5 - width / 2) / focal
        azimuth, shrink = math.radians(yaw) + math.atan(u), 1 / math.hypot(1, u)
        source = paint[int(azimuth * focal) % len(paint)]
        column = bytes(source[int((y - height / 2) * shrink) + 600] for y in range(height))
        for channel in range(3):
            rows[x * 3 + channel::width * 3] = column
    return bytes(rows)


def real_faces(root):
    """The real sunfish-faces (SUNFISH_FACES=binary, FACE_PICTURE=a portrait JPEG,
    SUNFISH_PORTRAIT_MODELS=model directory), upright and lying on its side."""
    Gst.init(None)
    camera.FACES_PROGRAM = os.environ["SUNFISH_FACES"]
    width, height = camera.FACE_SIZE
    for turn in ("none", "clockwise"):
        pipeline = Gst.parse_launch(
            f'filesrc location="{os.environ["FACE_PICTURE"]}" ! jpegdec ! videoflip method={turn} ! '
            'videoscale add-borders=true ! videoconvert ! video/x-raw,format=GRAY8,'
            f'width={width},height={height},pixel-aspect-ratio=1/1 ! appsink name=out sync=false')
        pipeline.set_state(Gst.State.PLAYING)
        buffer = pipeline.get_by_name("out").emit("pull-sample").get_buffer()
        frame = buffer.extract_dup(0, buffer.get_size())
        pipeline.set_state(Gst.State.NULL)
        found = []
        tracker = camera.FaceTracker(lambda _t, boxes, _score, _when: found.append(boxes),
                                     lambda _t: found.append(None))
        wait_long(lambda: (tracker.submit(frame), any(found))[1], "no face found, " + turn, 30)
        tracker.stop()
        assert found[-1], "the helper went away"
        print(turn, [tuple(round(v, 3) for v in box) for box in found[-1]])


def real_tools(root):
    """The real sunfish-pano and sunfisheis (VIDEO_TOOLS=their build directory)."""
    global PREVIEW
    build = Path(os.environ["VIDEO_TOOLS"])
    PREVIEW = PREVIEW.replace("width=160,height=120", "width=1008,height=756")
    Gst.init(None)
    Gst.Registry.get().scan_path(str(build))
    a = App(root, helpers=("imu",))
    w = a.w
    (a.root / "bin" / "sunfish-imu").write_text(TURNING_IMU)
    camera.PANO_PROGRAM = str(build / "sunfish-pano")
    w.pano_flags = camera.probe_flags(camera.PANO_PROGRAM)
    assert {"--sphere", "--film", "--guide", "--focal-px"} <= w.pano_flags, w.pano_flags
    w.has_pano = w.has_guide = True
    w._sync()
    original = camera.save_jpeg
    # A panorama is a film: 15 frames a second while the phone turns 15 degrees a second.
    film, size = [], (378, 1008)
    for yaw in range(76):
        (a.root / "film.jpg").unlink(missing_ok=True)
        original((view_of_cylinder(*size, yaw, camera.PANO_FOCAL[False] * size[1]), *size,
                  size[0] * 3), a.root / "film.jpg")
        film.append((a.root / "film.jpg").read_bytes())
    a.mode("more")
    a.mode("pano")
    callbacks = []
    with patch.object(w.view, "set_film", callbacks.append):
        a.shoot()
        began = time.clock_gettime(time.CLOCK_BOOTTIME) + 1
        (a.root / "turn").write_text(str(began))
        for number, jpeg in enumerate(film):
            wait(lambda: time.clock_gettime(time.CLOCK_BOOTTIME) >= began + number / 15, "time")
            assert w.sweep, w.saved.get_text()
            callbacks[0](jpeg, int((began + number / 15) * 1e9), size)
        wait_long(lambda: w.guides.strips and w.guides.strips[-1][0] > 70,
                  f"{w.sweep['count']} strips: {w.hint.get_text()}", 10)
        kept = w.sweep["count"]
        a.shoot()
        a.done(60)
    (a.root / "turn").unlink()
    output, = a.directory.glob("Pano-*.jpg")
    _, width, height = GdkPixbuf.Pixbuf.get_file_info(str(output))
    print("pano strips", kept, "stitched", width, height, flush=True)
    degrees = 75 + 2 * math.degrees(math.atan(size[0] / 2 / (camera.PANO_FOCAL[False] * size[1])))
    turn = 2 * math.pi * camera.PANO_FOCAL[False] * size[1]  # pixels; not sharper than the film
    assert abs(width / turn * 360 - degrees) < 5 and height > .8 * size[1], degrees
    for kind, prefix in (("sphere", "Sphere-"),):
        plan = json.loads(subprocess.check_output(
            [camera.PANO_PROGRAM, "--plan"] + (["--sphere"] if kind == "sphere" else [])))
        ring = [target["yaw"] for target in plan["targets"] if target["pitch"] == 0]
        yaws = sorted(ring, key=lambda yaw: yaw % 360)[:3]
        (a.root / "yaw").unlink(missing_ok=True)
        saved = []

        def render(pixels, path):
            _, width, height, _ = pixels
            data = view_of_cylinder(width, height, yaws[len(saved)],
                                    camera.PANO_FOCAL[False] * height)
            original((data, width, height, width * 3), path)
            saved.append((width, height))
            (a.root / "yaw").write_text(str(yaws[min(len(saved), 2)]))

        w.strip_buttons["more"].emit("clicked")
        a.mode(kind)
        with patch.object(camera, "save_jpeg", render):
            a.shoot()
            assert w.sweep["guide"]
            wait_long(lambda: len(saved) == 3 and w.capture.get_label() == "Finish (3)",
                      f"the guide asked for {len(saved)} frames: {w.hint.get_text()}", 60)
            assert w.sweep["total"] == len(plan["targets"])
            a.shoot()
            a.done(60)
        output, = a.directory.glob(prefix + "*.jpg")
        _, width, height = GdkPixbuf.Pixbuf.get_file_info(str(output))
        print(kind, "frames", saved, "stitched", width, height, flush=True)
        assert width > 1.2 * saved[0][0]  # cropped
    # The stabiliser without a gyro: it crops, says so, and the clip is kept at 30 fps.
    camera.EIS_CALIBRATION.write_text("version 2\n")
    camera.EIS_TUNING.write_text(  # round numbers of our own, as in camera-video/synth.hpp
        "crop_margin 0.1\ninner_margin 0.04\nhistory_angle 1500\nhistory_limit 25\npan_window_s 0.6\n"
        "pan_offset -6\npan_slope 8\npan_speed 0.012\npan_entry_level 0.002\npan_entry_smooth 0.9\n"
        "lookahead 10\nwide_sigma 5\nprotrusion_ref 0.25\nprotrusion_exponent 1.5\nprotect_smooth 0.9\n"
        "protect_step 0.1\nblur_slope 1000\nblur_centre 0.008\nblur_linear 20\nblur_linear_offset -0.06\n"
        "blur_switch 0.004\nblur_decay 0.7\nblur_follow 0.4\n")
    a.mode("video")
    assert w.stabilise.get_sensitive(), w.hint.get_text()
    w.stabilise.set_active(True)
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording " + w.saved.get_text())
    assert any(e.get_factory().get_name() == "sunfisheis" for e in iterate(w.view.pipeline))
    wait_long(lambda: "gyro was unavailable" in w.saved.get_text(), "no warning", 10)
    pump(1.0)
    w.zoom_scale.set_value(2)
    pump(2.0)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 30)
    a.ready()
    assert w.saved.get_text().endswith("gyro was unavailable."), w.saved.get_text()
    movie, = a.files("*.mp4")
    video = probe(movie)
    print("stabilised", video["width"], video["height"], video["r_frame_rate"],
          video["nb_read_frames"], video["duration"], flush=True)
    assert (video["width"], video["height"]) == (1920, 1080) and video["r_frame_rate"] == "30/1"
    assert int(video["nb_read_frames"]) >= 75
    a.close()


def zoom_video(root):
    a = App(root, pattern="smpte")
    a.mode("video")
    w = a.w
    crops = []
    original = camera.CameraView.finish_video

    def spy(view, lost=False):
        crop = view.pipeline.get_by_name("zoom")
        crops.append(tuple(crop.get_property(side) for side in ("left", "right", "top", "bottom")))
        original(view, lost)

    with patch.object(camera.CameraView, "finish_video", spy):
        a.record(1.0)
    # At 1x the 2016x1136 sensor frame is cut to the encoder's size, not scaled.
    assert crops == [(48, 48, 28, 28)], crops
    wide, = a.files("*.mp4")
    w.zoom_scale.set_value(4)
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(.6)
    assert w.zoom_scale.get_sensitive() and preview_zoomed(w, 4, 540)
    w.zoom_scale.set_value(6)  # live zoom while recording
    pump(.6)
    w.zoom_scale.set_value(4)
    pump(.4)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    zoomed, = set(a.files("*.mp4")) - {wide}
    for path in (wide, zoomed):
        video = probe(path)
        assert (video["width"], video["height"]) == (1920, 1080) and video["r_frame_rate"] == "30/1"
    # SMPTE bars: far left is grey at 1x; the centred 4x crop starts in the green/cyan bars.
    # ffmpeg applies the 90 degree display matrix, so x/y below are portrait.
    left, inside = pixel(wide, 700, 60), pixel(zoomed, 700, 60)
    assert max(left) - min(left) < 30 and max(inside) - min(inside) > 80, (list(left), list(inside))
    a.close()


def stabiliser_stand_in():
    """identity in the place of sunfisheis, with the calibration file it needs."""
    camera.STABILISER = 'identity name="steady {2}x{3} {4}"'
    camera.EIS_CALIBRATION.touch()


def stabiliser_warning(root):
    """A stabiliser that lost its gyro says so instead of passing quietly."""
    a = App(root)
    w = a.w
    stabiliser_stand_in()
    a.mode("video")
    w.stabilise.set_active(True)
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    element, = [e for e in iterate(w.view.pipeline) if e.get_factory().get_name() == "identity"]
    for code, text in ((Gst.ResourceError.NOT_FOUND, "tuning file is missing"),
                       (Gst.ResourceError.SETTINGS, "calibration is out of date"),
                       (Gst.ResourceError.READ, "gyro was unavailable")):
        error = GLib.Error.new_literal(Gst.resource_error_quark(), "not stabilised", code)
        element.post_message(Gst.Message.new_warning(element, error, "test"))
        wait(lambda: text in w.saved.get_text(), "warning ignored: " + text)
    pump(.5)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    assert w.saved.get_text().endswith("gyro was unavailable.") and len(a.files("*.mp4")) == 1
    a.close()


def video_modes(root):
    modes = {"1080p60": [320, 180], "4K30": [640, 360], "1080p30": [2400, 1352]}
    a = App(root, modes={"rear": modes})
    w = a.w
    stabiliser_stand_in()
    camera.EIS_CALIBRATION.unlink()
    a.mode("video")
    assert not w.stabilise.get_sensitive() and "calibration file" in w.hint.get_text()
    camera.EIS_CALIBRATION.touch()
    camera.EIS_TUNING.unlink()
    a.mode("video")
    assert not w.stabilise.get_sensitive() and "tuning file" in w.hint.get_text()
    camera.EIS_TUNING.touch()
    a.mode("video")
    assert w.stabilise.get_sensitive()
    for name, rate, size in (("1080p60", "60/1", (1920, 1080)), ("4K30", "30/1", (3840, 2160)),
                             ("1080p30", "30/1", (1920, 1080))):
        w.quality_buttons[name].emit("clicked")
        assert w.zoom_scale.get_sensitive() == (name != "4K30")
        assert w.stabilise.get_sensitive() == (name != "4K30")  # too slow for 4K
        w.stabilise.set_active(True)
        before = set(a.files("*.mp4"))
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording " + name)
        caps = w.view.pipeline.get_by_name("sensor").get_static_pad("src").get_current_caps().get_structure(0)
        assert [caps.get_value("width"), caps.get_value("height")] == modes[name], (name, caps.to_string())
        crop = w.view.pipeline.get_by_name("zoom")  # the whole view
        assert not any(crop.get_property(side) for side in ("left", "right", "top", "bottom")), name
        # Told the size of the clip.
        assert (w.view.pipeline.get_by_name("steady {}x{} 0".format(*size)) is not None) == (name != "4K30")
        # The encoder is told the true rate.
        assert not [e for e in iterate(w.view.pipeline) if e.get_factory().get_name() == "capssetter"]
        valve = w.view.pipeline.get_by_name("leadin")
        assert (valve is not None) == (name != "1080p30")
        if valve is not None:  # the encoder gets over its start before anything is kept
            assert valve.get_static_pad("sink").get_peer().get_parent_element(
                ).get_factory().get_name() == "h264parse"
        for element in iterate(w.view.pipeline):
            if element.get_factory().get_name() == "identity":
                # In the recording branch: behind the split, before the zoom crop, each in its own thread.
                assert element.get_static_pad("sink").get_peer().get_parent_element(
                    ).get_factory().get_name() == "queue"
                queue = element.get_static_pad("src").get_peer().get_parent_element()
                assert queue.get_factory().get_name() == "queue"
                assert queue.get_static_pad("src").get_peer().get_parent_element().get_name() == "zoom"
        pump(2.3)
        a.shoot()
        wait_long(lambda: w.video_path is None, "finalise", 40)
        a.ready()
        path, = set(a.files("*.mp4")) - before
        video = probe(path)
        assert (video["width"], video["height"]) == size and video["r_frame_rate"] == rate, video
        assert video["level"] == {"1080p60": 42, "4K30": 51, "1080p30": 40}[name]
        times, flags = packets(path)
        assert flags[0].startswith("K") and times[0] < .1, (name, times[:3], flags[:3])
        if name != "4K30":  # this machine cannot encode 4K live
            assert longest_gap(times) < 1.5 / int(rate[:2]), (name, longest_gap(times))
    # The real stabiliser changes size. A snapshot branches off before it.
    with patch.object(camera, "STABILISER", "videoscale add-borders=false ! video/x-raw,width={2},height={3}"):
        w.stabilise.set_active(True)
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no wide recording")
        w.zoom_scale.set_value(2)
        assert w.view.zoom == 2
        w._snapshot(None)
        wait_long(lambda: not w.snapping, "no wide snapshot", 10)
        photo, = a.files("*.jpg")
        image = GdkPixbuf.Pixbuf.new_from_file(str(photo))
        assert (image.get_width(), image.get_height()) == (676, 1200)
        w.zoom_scale.set_value(1)
        a.shoot()
        wait_long(lambda: w.video_path is None, "wide stop", 20)
        a.ready()
    # The high modes open late, after the camera's start: the sound opens with the picture.
    w.audio = ("audiotestsrc is-live=true wave=silence ! queue ! audio/x-raw,rate=48000,channels=1 ! "
               "avenc_aac ! aacparse ! queue ! mux.audio_0")
    w._set_modes()
    w.video_format = "mic"
    a.mode("video")
    assert w._format_key() == "mic", w.mode_keys
    # Kernels before review18 cannot do the full width.
    for name, wide in (("7.4.0-sm7150-sunfish-review18", True), ("7.4.0-sm7150-sunfish-review17", False), ("7.2.8-sm7150-integ5h", False),
                       ("7.4.0-sm7150-sunfish-review17-dirty", False), ("7.5.1", True)):
        with patch.object(camera, "FULL_WIDTH", camera.full_width(name)):
            assert camera.FULL_WIDTH == wide and ("1080p30" in camera.camera_modes()["rear"]) == wide, name
    # Only an old kernel is told 15 fps for 4K, and half the bitrate.
    encoder, camera.VIDEO_ENCODER = camera.VIDEO_ENCODER, "encoder video_bitrate=17000000"
    for old in (True, False):
        camera.OLD_VENUS = old
        for name in ("1080p60", "4K30"):
            line = camera.video_description("", quality=name, size=(640, 360))
            lie = old and name == "4K30"
            assert ("capssetter" in line) == lie, line
            assert ("video_bitrate=24000000" in line) == lie, line
            assert ("video_bitrate=48000000" in line) == (name == "4K30" and not old), line
    # The encoder is told the true rate of slow motion, and stock's bitrate for it: it spreads the bits over that rate.
    for name, rate in (("1080p120", 120), ("720p240", 240)):
        line = camera.video_description("", kind="slowmo", quality=name, size=(640, 360))
        assert f"capssetter caps=video/x-raw,framerate={rate}/1 " in line and "video_bitrate=42000000" in line, line
    camera.VIDEO_ENCODER = encoder
    w.quality_buttons["4K30"].emit("clicked")
    before = set(a.files("*.mp4"))
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording with sound")
    pump(2.3)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 40)
    a.ready()
    path, = set(a.files("*.mp4")) - before
    streams = json.loads(subprocess.check_output(
        ["ffprobe", "-v", "error", "-show_entries", "stream=codec_type,start_time,duration",
         "-of", "json", str(path)]))["streams"]
    start = {s["codec_type"]: float(s["start_time"]) for s in streams}
    length = {s["codec_type"]: float(s["duration"]) for s in streams}
    # Both start together, however long the first picture waited in front of the encoder, and end
    # together, give or take what still waited there: long on a busy PC in 4K.
    assert start["video"] < .1 and start["audio"] < .1, (start, length, w.view.lag)
    assert abs(start["audio"] + length["audio"] - length["video"]) < w.view.lag + .5, (start, length, w.view.lag)
    # Even on a new release, the installed modules may refuse 2400x1352.
    w.quality_buttons["1080p30"].emit("clicked")
    attempts, play, describe = [], w.view._play, camera.video_description

    def remember(audio, front, kind, quality, size, *args):
        attempts.append(size)
        return describe(audio, front, kind, quality, size, *args)

    def reject_wide(pipeline, generation):
        if pipeline.get_by_name("recording") is not None:
            if attempts[-1] == (2400, 1352):
                GLib.idle_add(w.view._start_failed, generation)
                return
        play(pipeline, generation)

    before = set(a.files("*.mp4"))
    with patch.object(camera, "video_description", remember), patch.object(w.view, "_play", reject_wide):
        a.shoot()
        wait_long(lambda: w.video_path and w.state == "running" and attempts[-1] is None, "no narrower retry", 15)
        assert attempts[0] == (2400, 1352) and attempts.count(None) == 1 and len(attempts) <= 4
        caps = w.view.pipeline.get_by_name("sensor").get_static_pad("src").get_current_caps()
        assert caps.get_structure(0).get_value("width") == 2016
        pump(1.3)
        a.shoot()
        wait_long(lambda: w.video_path is None, "narrow stop", 20)
        a.ready()
    saved, = set(a.files("*.mp4")) - before
    assert probe(saved)["width"] == 1920
    # The front camera has its own list: nothing extra here.
    w.quality_buttons["4K30"].emit("clicked")
    w.flip.emit("clicked")
    wait(lambda: w.front, "front")
    a.ready()
    a.mode("video")
    assert w.quality == "1080p30" and w.quality_buttons["4K30"].has_css_class("unavailable")
    assert not w.stabilise.get_sensitive() and "rear camera" in w.hint.get_text()
    a.close()


def iterate(pipeline):
    found = []
    pipeline.iterate_elements().foreach(found.append)
    return found


def pause(root):
    """A pause leaves no gap and keeps sound and picture together, also with an encoder that is
    slow to start; a clip lasts a second; a photo while recording is one of its frames."""
    a = App(root, modes={"rear": {"1080p60": [320, 180]}})
    w = a.w
    w.audio = ("audiotestsrc is-live=true wave=silence ! queue ! audio/x-raw,rate=48000,channels=1 ! "
               "avenc_aac ! aacparse ! queue ! mux.audio_0")
    w._set_modes()
    w.video_format = "mic"
    a.mode("video")
    launch, stall = Gst.parse_launch, .8

    def slow_encoder(description):
        pipeline = launch(description)
        cut = pipeline.get_by_name("cut")
        if cut is not None:
            cut.get_static_pad("src").add_probe(
                Gst.PadProbeType.BUFFER, lambda *_: time.sleep(stall) or Gst.PadProbeReturn.REMOVE)
        return pipeline

    slow = patch.object(Gst, "parse_launch", slow_encoder)
    slow.start()
    for quality in ("1080p30", "1080p60"):
        w.quality_buttons[quality].emit("clicked")
        assert not w.pause_button.get_visible() and w.gallery.get_visible()
        before = set(a.files("*.mp4"))
        a.shoot()
        wait(lambda: w.video_path and w.state == "running" and w.view.leadin is None, "no recording")
        assert w.pause_button.get_visible() and w.snap.get_visible() and not w.gallery.get_visible()
        assert not w.flip.get_visible()
        start = time.monotonic() - w._recorded()  # on a busy host the file is older than this look at it
        pump(1.2)
        gone = 0
        for _ in range(2):
            w.pause_button.emit("clicked")
            paused = time.monotonic()
            shown = w.status.get_text()
            assert shown.startswith("PAUSED 00:0"), shown
            pump(1.5)
            assert w.status.get_text() == shown and w._recorded() < paused - start + .5 - gone
            w.pause_button.emit("clicked")
            assert w.paused  # until the start sound is over
            wait(lambda: not w.paused, "does not go on")
            assert time.monotonic() - paused > 1.75
            gone += time.monotonic() - paused
            pump(.7)
        a.shoot()
        length = time.monotonic() - start - gone
        wait_long(lambda: w.video_path is None, "finalise", 40)
        a.ready()
        path, = set(a.files("*.mp4")) - before
        video = probe(path)
        assert video["audio"] == 1 and abs(video["duration"] - length) < .4, (video["duration"], length)
        times, _flags = packets(path)
        assert longest_gap(times) < 2.1 / int(quality[5:]), (quality, longest_gap(times))
        streams = json.loads(subprocess.check_output(
            ["ffprobe", "-v", "error", "-show_entries", "stream=duration", "-of", "json", str(path)]))
        picture, sound = (float(s["duration"]) for s in streams["streams"])
        assert abs(picture - sound) < .15, (picture, sound)
        sound, _flags = packets(path, "a")
        steps = [b - a for a, b in zip(sound, sound[1:])]
        assert min(steps) > 0 and max(steps) < .08, (min(steps), max(steps))
    # Stopped at once, a clip still gets its second. Stopped in a pause it ends there.
    for quality, stall in (("1080p30", 2), ("1080p60", 0)):
        w.quality_buttons[quality].emit("clicked")
        before = set(a.files("*.mp4"))
        a.shoot()
        wait(lambda: w.video_path and w.state == "running" and w.view.leadin is None, "no recording")
        a.shoot()
        assert w.video_path and not w.capture.get_sensitive() and not w.pause_button.get_sensitive()
        wait_long(lambda: w.video_path is None, "finalise", 20)
        a.ready()
        path, = set(a.files("*.mp4")) - before
        length = probe(path)["duration"]
        assert length >= .95 and (stall or length < 1.6), (quality, length)
    slow.stop()
    before.add(path)
    a.shoot()
    wait(lambda: w.video_path and w.state == "running" and w.view.leadin is None, "no recording")
    pump(1.3)
    w.pause_button.emit("clicked")
    pump(1)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    path, = set(a.files("*.mp4")) - before
    assert 1 <= probe(path)["duration"] < 1.7
    # Photos while recording, zoomed too: the size of the picture, upright.
    w.quality_buttons["1080p30"].emit("clicked")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    # One that fails leaves the button as it was.
    pad = type("Pad", (), {"get_current_caps": lambda self: None})()
    crop = type("Crop", (), {"get_static_pad": lambda self, _name: pad})()
    with patch.object(w.view, "pipeline", type("P", (), {"get_by_name": lambda self, _name: crop})()):
        w._snapshot(None)
    assert not w.snapping
    with patch.object(camera.threading, "Thread", side_effect=RuntimeError):
        w._snapshot(None)
        wait(lambda: not w.snapping, "never again a photo")
    assert w.snap.get_sensitive() and w.capture.get_sensitive() and w.video_path
    for zoom, size in ((1, (1080, 1920)), (2, (568, 1008))):
        w.zoom_scale.set_value(zoom)
        before = set(a.files("*.jpg"))
        w.snap.emit("clicked")
        assert not w.snap.get_sensitive()
        w._snapshot(None)  # one at a time
        wait_long(lambda: not w.snapping, "no photo", 10)
        path, = set(a.files("*.jpg")) - before
        image = GdkPixbuf.Pixbuf.new_from_file(str(path))
        assert (image.get_width(), image.get_height()) == size, (image.get_width(), image.get_height())
        assert w.snap.get_sensitive() and w.last_item == path
    pump(.5)
    a.shoot()
    wait_long(lambda: w.video_path is None, "the closed photo branch held back the end", 8)
    a.ready()
    assert w.gallery.get_visible() and w.flip.get_visible() and not w.snap.get_visible()
    # Photos in the middle of a clip cost it no frame.
    assert longest_gap(packets(a.files("Video-*.mp4")[-1])[0]) < .05
    a.close()


def quick_video(root):
    """The shutter held in Camera: a video until it is let go, locked by the padlock."""
    a = App(root)
    w = a.w
    hold = type("Hold", (), {"set_state": lambda self, state: states.append(state)})()
    states = []
    begin = lambda: w._quick_begin(hold, 100, 30)
    recording = lambda: wait(lambda: w.video_path and w.state == "running", "no recording")
    a.mode("video")
    begin()
    assert not w.quick and not states  # in Camera only
    a.mode("camera")
    w.zoom_scale.set_value(2)
    begin()
    assert states and w._held_shutter() and w.capture.get_sensitive() and w.padlock.get_visible()
    recording()
    assert w.saved.get_text() == "Hold for quick video" and w.strip == "camera"
    assert w.capture.get_sensitive() and not w.snap.get_visible() and w.pause_button.get_visible()
    w._quick_drag(None, 0, -w.quick["way"] / 2)  # half the way up: half the way to 5x
    assert abs(w.zoom - 3.5) < .11, w.zoom
    w._quick_drag(None, 90, -9999)
    assert w.zoom == 5
    w._quick_drag(None, 0, w.capture.get_height() + 9)
    pump(.4)
    w._quick_drag(None, 0, 0)
    out = w.zoom
    assert 3.4 < out < 4.5, out
    pump(.2)
    assert w.zoom == out
    w._quick_drag(None, -90, 5)  # not yet on the padlock
    assert w._held_shutter()
    pump(.6)
    w._quick_end()
    wait_long(lambda: w.video_path is None, "letting go does not stop it", 10)
    a.ready()
    assert w.zoom == 2 and w._selected_mode() == "burst" and not w.padlock.get_visible()
    assert probe(a.files("Video-*.mp4")[0])["duration"] > 1 and not a.runs()
    # Onto the padlock: it goes on until the shutter is tapped.
    begin()
    recording()
    w._quick_drag(None, -130, 20)
    w._quick_end()
    assert not w._held_shutter() and w.snap.get_visible() and not w.padlock.get_visible()
    pump(1.3)
    assert w.state == "running" and w.video_path and w.capture.get_sensitive()
    a.shoot()
    wait_long(lambda: w.video_path is None, "no stop", 10)
    a.ready()
    # Let go before the recording has even begun: still a clip of one second.
    begin()
    w._quick_end()
    assert w.stop_wanted
    wait_long(lambda: w.video_path, "no recording", 10)
    wait_long(lambda: w.video_path is None, "no stop", 10)
    a.ready()
    assert len(a.files("Video-*.mp4")) == 3
    # Locked meanwhile, or no storage: nothing stays behind.
    begin()
    w._hide("locked", True)
    wait(lambda: w.state == "stopped" and not w.video_path, "recording began")
    assert not w.quick and not w.stop_wanted
    w._hide("locked", False)
    a.ready()
    with patch.object(camera, "free_space", return_value=1):
        begin()
    assert not w.quick and "storage" in w.saved.get_text() and w.zoom == 2
    w._quick_end()
    a.shoot()  # and a photo is a photo again
    a.done()
    assert len(a.files("*.jpg")) == 1
    a.close()


def volume_keys(root):
    """The setting of the volume keys, and the power key, which comes along with them."""
    a = App(root)
    w = a.w
    down, up, power = (camera.Gdk.KEY_AudioLowerVolume, camera.Gdk.KEY_AudioRaiseVolume,
                       camera.Gdk.KEY_PowerOff)
    press = lambda key: w._key(None, key, 0, 0)
    release = lambda key: w._key_released(None, key, 0, 0)
    # Nobody here could lock the screen, so the desktop keeps the power key, and with it all.
    assert not w.keys_held and w.keys_choice.get_selected() == 0
    calls = []
    answer = type("Bus", (), {"call": lambda self, *what: calls.append(what[3]) or what[-1](self, None),
                              "call_finish": lambda self, result: said})()
    a.app.get_dbus_connection = lambda: answer
    # Locked while the camera was starting: no signal has told, the answer does.
    said = GLib.Variant("(b)", (True,))
    w._screen_saver("GetActive")
    wait(lambda: w.state == "stopped" and w.view.pipeline is None, "the camera goes on behind the lock")
    said = GLib.Variant("()", ())  # that of "Lock"
    w._screen_saver("Lock")
    assert w.hidden == {"locked"}
    said = GLib.Variant("(b)", (False,))
    w._screen_saver("GetActive")
    a.ready()
    assert w.keys_held and calls == ["GetActive", "Lock", "GetActive"]
    calls.clear()
    del a.app.get_dbus_connection
    assert press(down) and w.saving
    a.done()
    assert press(down)  # a key that is held repeats: one photo
    pump(.2)
    release(down)
    a.ready()
    a.done()
    assert len(a.files("*.jpg")) == 1
    w.keys_choice.set_selected(1)
    press(up), press(up), release(up)
    assert abs(w.zoom - 1.2) < .01
    press(down), press(camera.Gdk.KEY_AudioPlay), press(down), press(down)
    assert w.zoom == 1 and not w.saving
    w.keys_choice.set_selected(3)
    assert w.keys_held and press(up) and w.zoom == 1 and not w.saving
    w.keys_choice.set_selected(2)
    assert not w.keys_held and not press(up)
    assert json.loads(w._settings_file().read_text())["keys"] == 2
    w.keys_choice.set_selected(0)
    assert w.keys_held and not press(camera.Gdk.KEY_a)
    # Not on the screen: the desktop has its keys.
    w._hide("locked", True)
    assert not w.keys_held and press(up) and not w.saving
    wait(lambda: w.state == "stopped", "stop")
    w._hide("locked", False)
    a.ready()
    assert w.keys_held
    # The power key locks the screen. Where that fails the desktop gets all keys back.
    a.app.get_dbus_connection = lambda: answer
    release(power)  # pressed elsewhere
    assert not calls
    press(power), release(power)
    assert calls == ["Lock"] and w.keys_held

    def fail(result):
        raise GLib.Error("nobody")
    answer.call_finish = fail
    press(power), release(power)
    assert len(calls) == 2 and not w.keys_held
    w._keys_lockable(True)  # a new desktop shell
    assert w.keys_held
    w._keys_lockable(False)  # it is gone
    assert not w.keys_held
    del a.app.get_dbus_connection
    a.close()


def slowmo(root):
    a = App(root, modes={"rear": {"1080p120": [320, 180]}})
    w = a.w
    a.mode("more")
    a.mode("slowmo")
    assert w.capture.get_label() == "Start Slow Motion"
    assert not w.zoom_scale.get_sensitive() and w.zoom == 1
    a.shoot()  # stopped before the sensor has settled: nothing is kept
    wait(lambda: w.video_path and w.state == "running", "no recording")
    w._finish_video()
    wait_long(lambda: w.video_path is None, "did not finalise", 20)
    a.ready()
    assert w.saved.get_text() == "Recording time too short" and not a.files(), w.saved.get_text()
    elapsed = a.record(3.0) - .5  # the lead-in is left out
    path, = a.files("Slow-*.mp4")
    video = probe(path)
    frames = int(video["nb_read_frames"])
    assert video["audio"] == 0 and video["r_frame_rate"] == "30/1", video
    assert abs(video["duration"] - 4 * elapsed) < 1.5, (video["duration"], elapsed)
    assert abs(frames - 120 * elapsed) < 45, (frames, elapsed)
    # One file frame per sensor frame from the first one on: no lead-in, no gaps.
    times, _flags = packets(path)
    assert times[0] < .1 and longest_gap(times) < .05, times[:5]
    a.close()


def slowmo_eighth(root):
    """The slower choice only where the camera has it, with every frame of the sensor in the file."""
    a = App(root, modes={"rear": {"1080p120": [320, 180], "720p240": [160, 90]}})
    w = a.w
    a.mode("more")
    a.mode("slowmo")
    size = w.video_modes["rear"].pop("720p240")
    w.slow_buttons[8].emit("clicked")
    assert not w.slow_row.get_visible() and "120 fps, plays 4×" in w.hint.get_text()
    w.video_modes["rear"]["720p240"] = size
    w._sync()
    assert w.slow_row.get_visible() and "240 fps, plays 8×" in w.hint.get_text(), w.hint.get_text()
    elapsed = a.record(3.0) - .5
    path, = a.files("Slow-*.mp4")
    video = probe(path)
    assert (video["width"], video["height"], video["r_frame_rate"]) == (1280, 720, "30/1"), video
    assert abs(int(video["nb_read_frames"]) - 240 * elapsed) < 90, (video["nb_read_frames"], elapsed)
    assert abs(video["duration"] - 8 * elapsed) < 3 and longest_gap(packets(path)[0]) < .05, video["duration"]
    assert json.loads(w._settings_file().read_text())["slower"] == 8
    a.close()


def selfie(root):
    """Saved as previewed: left and right exchanged in every kind of file, however the phone is held."""
    a = App(root)
    root = a.root
    w = a.w

    def looks(path):
        """The corners as a viewer shows them, red to the right and green down in the fake's photo."""
        image = GdkPixbuf.Pixbuf.new_from_file(str(path)).apply_embedded_orientation()
        data, high, wide = image.get_pixels(), image.get_height(), image.get_width()
        return [tuple(v > 127 for v in data[(y * image.get_rowstride() + x * 3):][:2])
                for y in (8, high - 8) for x in (8, wide - 8)]

    # As sunfish-shot writes it: sideways, with an Exif orientation.
    data = (root / "still.jpg").read_bytes()
    tag = b"Exif\0\0MM\0*\0\0\0\x08\0\x01" + struct.pack(">HHIHH", 274, 3, 1, 6, 0) + bytes(4)
    (root / "still.jpg").write_bytes(data[:2] + b"\xff\xe1" + struct.pack(">H", len(tag) + 2) + tag + data[2:])
    a.format("burst")
    for front in (False, True):
        if front:
            w.flip.emit("clicked")
            wait(lambda: w.front and w.state == "running", "flip")
            a.ready()
        if not w.view.live:  # the Viewfinder's own case is gpu
            pump(.3)
            shown, frame = w.picture.get_paintable(), w.texture
            snapshot = Gtk.Snapshot()
            shown.snapshot(snapshot, frame.get_width(), frame.get_height())
            seen, plain = (GdkPixbuf.Pixbuf.new_from_stream(Gio.MemoryInputStream.new_from_bytes(
                texture.save_to_png_bytes())) for texture in (w.get_native().get_renderer().render_texture(
                    snapshot.to_node(), None), frame))
            alike = [other.new_subpixbuf(0, 0, frame.get_width(), frame.get_height()).get_pixels() ==
                     seen.add_alpha(False, 0, 0, 0).get_pixels()
                     for other in (plain.add_alpha(False, 0, 0, 0), plain.flip(True).add_alpha(False, 0, 0, 0))]
            assert alike == [not front, front] and w.guides.mirror == front, (front, alike)
        for held in ("normal", "left-up", "right-up", "bottom-up"):
            w._held(held)
            seen = {}
            for mirror in (False, True):
                w.mirror.set_active(mirror)
                for mode in ("camera", "portrait"):
                    a.mode(mode)
                    a.ready()
                    before = set(a.files())
                    a.shoot()
                    a.done()
                    new = sorted(set(a.files()) - before)
                    assert len(new) == 1 + (mode == "portrait"), new
                    for path in new:
                        seen.setdefault(mirror, []).append(looks(path))
            plain, other = seen[False][0], seen[True][0]
            assert all(s == plain for s in seen[False]) and all(s == other for s in seen[True]), (front, held, seen)
            assert other == ([plain[1], plain[0], plain[3], plain[2]] if front else plain), (front, held, plain, other)
    a.mode("camera")
    w._held("normal")
    a.format("quick")  # from the preview, and with Motion
    pictures = {}
    for motion in (False, True):
        w.motion.set_active(motion)
        pump(2.5 if motion else .3)
        for mirror in (False, True):
            w.mirror.set_active(mirror)
            before = set(a.files())
            a.shoot()
            a.done()
            path, = set(a.files()) - before
            pictures[motion, mirror] = path
    if not os.environ.get("TEST_GPU"):
        # The test picture moves; its frame does not say which side is left. The clip carries the mark.
        for mirror in (False, True):
            data = pictures[True, mirror].read_bytes()
            clip = root / "clip.mp4"
            clip.write_bytes(data[data.rindex(b"ftyp") - 4:])
            video = probe(clip)
            matrix = "".join(s.get("displaymatrix", "") for s in video.get("side_data_list", ()))
            assert ("-65536" in matrix) == mirror, (mirror, matrix)
    a.close()


def shape(root):
    """16:9: the photo program cuts, and the viewfinder shows what the photo will not have."""
    a = App(root)
    w = a.w
    lines = lambda: sorted(x for x, _y, wide, _h in camera.grid_lines(302.4, 403.2, *w.guides.geometry) if wide == 1)
    part = lambda: w.guides.geometry[3] if w.guides.get_visible() else 1
    w.grid_choice.set_selected(1)
    a.shoot()
    a.done()
    assert "--wide" not in a.runs()[-1] and lines() == [101, 202], lines()
    w.shape_choice.set_selected(1)
    assert w.guides.get_visible() and lines() == [113, 189], lines()
    w.grid_choice.set_selected(0)
    assert part() == camera.WIDE
    for mode in ("camera", "portrait", "night"):
        a.mode(mode)
        a.ready()
        a.shoot()
        a.done()
        assert "--wide" in [run for run in a.runs() if run.startswith("shot")][-1], a.runs()
    for mode in ("video", "pano"):  # their own shapes
        a.mode(mode)
        a.ready()
        assert part() == 1 and not w.shape_choice.get_sensitive()
    a.mode("camera")
    a.ready()
    assert part() == camera.WIDE
    w.shot_flags -= {"--wide"}
    w._sync()  # as with an older photo program
    a.shoot()
    a.done()
    assert "--wide" not in a.runs()[-1] and part() == 1 and not w.shape_choice.get_sensitive()
    a.close()


# The part of logind that sets the backlight. Writes it to the panel's file and to a list.
DIMMER = """
import sys
from gi.repository import Gio, GLib
def call(_bus, _who, _path, _interface, method, arguments, reply):
    kind, name, level = arguments.unpack()
    open(f"{sys.argv[1]}/{name}/brightness", "w").write(f"{level}\\n")
    print(kind, level, file=open(sys.argv[2], "a"))
    reply.return_value(None)
node = Gio.DBusNodeInfo.new_for_xml("<node><interface name='org.freedesktop.login1.Session'><method name='SetBrightness'><arg type='s' direction='in'/>"
    "<arg type='s' direction='in'/><arg type='u' direction='in'/></method></interface></node>")
bus = Gio.bus_get_sync(Gio.BusType.SESSION)
bus.register_object("/org/freedesktop/login1/session/auto", node.interfaces[0], call, None, None)
Gio.bus_own_name_on_connection(bus, "org.freedesktop.login1", 0, lambda *_: print("here", file=open(sys.argv[2], "a")), None)
GLib.MainLoop().run()
"""


LOGIN = """
import os, sys
from gi.repository import Gio, GLib
note = lambda what: print(what, file=open(sys.argv[1], "a"))
def call(bus, _who, path, interface, method, arguments, reply):
    if method != "Inhibit":
        bus.emit_signal(None, path, interface, "PrepareForSleep", GLib.Variant("(b)", (method == "Suspend",)))
        return reply.return_value(None)
    ours, theirs = os.pipe()
    note("%s %s" % (arguments.unpack()[0], arguments.unpack()[3]))
    GLib.io_add_watch(ours, GLib.PRIORITY_DEFAULT, GLib.IO_HUP, lambda *_: note("free") or False)
    files = Gio.UnixFDList.new_from_array([theirs])
    reply.return_value_with_unix_fd_list(GLib.Variant("(h)", (0,)), files)
    GLib.timeout_add(100, lambda: list(map(os.close, files.steal_fds())) and False)
arg = "<arg type='s' direction='in'/>"
node = Gio.DBusNodeInfo.new_for_xml(f"<node><interface name='org.freedesktop.login1.Manager'><method name='Inhibit'>{arg * 4}"
    "<arg type='h' direction='out'/></method><method name='Suspend'/><method name='Wake'/></interface></node>")
bus = Gio.bus_get_sync(Gio.BusType.SESSION)
bus.register_object("/org/freedesktop/login1", node.interfaces[0], call, None, None)
Gio.bus_own_name_on_connection(bus, "org.freedesktop.login1", 0, lambda *_: note("here"), None)
GLib.MainLoop().run()
"""


def system_sleep(root):
    """The system may only sleep once the camera is off and a running video is whole."""
    os.environ["DBUS_SYSTEM_BUS_ADDRESS"] = os.environ["DBUS_SESSION_BUS_ADDRESS"]
    told = Path(root) / "login"
    told.touch()
    service = subprocess.Popen([sys.executable, "-c", LOGIN, str(told)])
    seen = lambda: told.read_text().splitlines()
    system = lambda method: Gio.bus_get_sync(Gio.BusType.SESSION).call_sync(
        "org.freedesktop.login1", "/org/freedesktop/login1", "org.freedesktop.login1.Manager", method, None, None, 0, 2000, None)
    try:
        wait(lambda: seen() == ["here"], "no service")
        a = App(root)
        w = a.w
        wait(lambda: seen()[1:] == ["sleep delay"] and w.sleep_lock is not None, "the sleep does not wait")
        states, real = [], os.close
        with patch.object(camera.os, "close", lambda fd: (fd == w.sleep_lock and states.append(w.state), real(fd))):
            system("Suspend")
            wait(lambda: seen()[2:] == ["free"], "the camera keeps the system awake")
            assert states == ["stopped"] and w.state == "stopped", states
            system("Wake")
            a.ready()
            wait(lambda: seen()[3:] == ["sleep delay"] and w.sleep_lock is not None, "the next sleep does not wait")
            a.mode("video")
            a.shoot()
            wait(lambda: w.video_path and w.state == "running", "no recording")
            pump(2)
            release, publish = threading.Event(), camera.publish
            with patch.object(camera, "publish", lambda *args: (release.wait(5), publish(*args))):
                try:
                    system("Suspend")
                    wait(lambda: w.storing and w.state == "stopped", "no pending write")
                    pump(.15)
                    assert w.sleep_lock is not None, "released before the recording was published"
                finally:
                    release.set()
                wait_long(lambda: seen()[4:] == ["free"], "the recording keeps the system awake", 10)
            assert len(a.files("*.mp4")) == 1 and states == ["stopped"] * 2, states
            system("Wake")
            a.ready()
            wait(lambda: w.sleep_lock is not None, "no lock after the video")
            # Awake again before the camera was off: the lock stays
            w._sleeps(True)
            w._sleeps(False)
            a.ready()
            assert w.sleep_lock is not None and seen()[5:] == ["sleep delay"], seen()
        a.close()
    finally:
        service.kill()


def night_focus(root):
    """Night Sight with the lens at a fixed distance: in the preview, for the photo, until a tap or another mode."""
    a = App(root)
    w = a.w
    a.ready()
    sent, real = {}, w.view.set_sensor
    tells = {"af-state": 0, "lens-position": 2.0, "exposure-time": 60000, "analogue-gain": 8.0, "digital-gain": 1.0}

    def send(name, value):
        sent[name] = value
        real(name, value)

    def photo():
        a.shoot()
        a.done()
        return [run for run in a.runs() if run.startswith("shot")][-1]

    with patch.object(w.view, "set_sensor", send), patch.object(w.view, "sensor_value", tells.get):
        assert not w.lens_choice.get_visible()
        a.mode("night")
        a.ready()
        assert w.lens_choice.get_visible() and w.view.fixed is None and "--focus-locked" not in photo()
        a.ready()
        for choice, lens in ((2, "0.1"), (1, "0.8")):
            w.lens_choice.set_selected(choice)
            assert (sent["af-mode"], sent["lens-position"]) == ("manual", lens), sent
            sent.clear()
            assert f"--lens {lens}00 --focus-locked" in (told := photo()), told
            a.ready()
            assert (sent["af-mode"], sent["lens-position"]) == ("manual", lens), sent  # the preview after it as well
        a.mode("camera")
        a.ready()
        assert w.view.fixed is None and sent["af-mode"] == "continuous" and not w.lens_choice.get_visible(), sent
        assert "--focus-locked" not in photo()
        a.mode("night")
        a.ready()
        assert w.view.fixed == .8 and sent["af-mode"] == "manual"
        layout(w)
        w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
        assert w.lens_choice.get_selected() == 0 and sent["af-mode"] == "continuous" and w.view.focus and w.tapped, sent
    a.close()


def selfie_light(root):
    """The screen lights the face only while the front camera is on it, and is as before after it."""
    os.environ["DBUS_SYSTEM_BUS_ADDRESS"] = os.environ["DBUS_SESSION_BUS_ADDRESS"]
    panels, told = Path(root) / "backlight", Path(root) / "told"
    panel = panels / "ae94000.dsi.0"
    panel.mkdir(parents=True)
    (panel / "max_brightness").write_text("1023\n")
    (panel / "brightness").write_text("37\n")
    told.touch()
    seen = lambda: told.read_text().split("\n")[1:-1]
    level = lambda: int((panel / "brightness").read_text())
    full = "backlight 1023"
    camera.BACKLIGHTS = panels
    a = App(root)
    w = a.w
    w.light.set_active(True)
    w.flip.emit("clicked")
    a.ready()
    assert w.front and w.has_css_class("lit") and level() == 37  # nobody sets the brightness: only the white
    w.flip.emit("clicked")
    a.ready()
    assert not w.front and not w.has_css_class("lit")
    service = subprocess.Popen([sys.executable, "-c", DIMMER, str(panels), str(told)])
    try:
        wait(lambda: told.read_text() == "here\n", "no service")
        w.flip.emit("clicked")
        a.ready()
        assert w.has_css_class("lit") and seen() == [full], seen()
        a.shoot()
        a.done()
        assert seen() == [full], seen()
        w._hide("locked", True)
        assert not w.has_css_class("lit") and seen() == [full, "backlight 37"], seen()
        w._hide("locked", False)
        a.ready()
        assert seen()[2:] == [full], seen()
        # The automatic brightness of the shell has a new level: bright again, and that one comes back.
        (panel / "brightness").write_text("512\n")
        wait(lambda: level() == 1023, "the light went down")
        w.light.set_active(False)
        assert level() == 512 and not w.has_css_class("lit")
        for before in (0, 1023):  # the lowest is a brightness as well, and the highest stays
            (panel / "brightness").write_text(f"{before}\n")
            w.light.set_active(True)
            assert level() == 1023
            w.light.set_active(False)
            assert level() == before, before
        (panel / "brightness").write_text("37\n")
        w.light.set_active(True)
        # A camera stopped by hand needs no light.
        w.toggle.emit("clicked")
        wait(lambda: w.state == "stopped", "stop")
        assert level() == 37 and not w.has_css_class("lit")
        w.toggle.emit("clicked")
        a.ready()
        assert level() == 1023 and w.has_css_class("lit")
        a.close()
        assert level() == 37 and seen()[-2:] == [full, "backlight 37"], seen()
    finally:
        service.kill()


# "https://sunfish.example/camera?x=1", made with qrencode -l M -m 0, a hexadecimal number a row
QR = """1fdb3c7f 104ad441 17597a5d 17454a5d 1746e45d 10532c41 1fd5557f 000a7400 146ad225 140bc363
0cd426ad 0e2885a8 00f2a161 090323e3 0eefeee1 031e54f0 1bd8c361 0100eb67 1df43b99 03218420
1e7581fa 001e331d 1fd2e951 104c7711 1745c3fb 174d663d 175fa593 104941f8 1fdd71b1"""


def codes(root):
    """A code in the preview is offered, never opened by itself, and goes away with the picture."""
    a = App(root)
    root = a.root
    w = a.w
    a.format("burst")
    wait(lambda: w.reader, "no reader")
    rows = [int(row, 16) for row in QR.split()]
    size, (width, height), step = len(rows), camera.FACE_SIZE, 6
    frame = bytearray(b"\xc0" * (width * height))
    for y in range(size * step):
        for x in range(size * step):
            if rows[y // step] >> (size - 1 - x // step) & 1:
                frame[(y + 90) * width + x + 70] = 40
    assert w.reader.read(bytes(width * height), width, height) is None
    assert not w.chip.get_visible()
    w.reader.last = 0
    w.reader.submit(bytes(frame))
    with patch.object(Gio.AppInfo, "launch_default_for_uri") as launch:
        wait(lambda: w.chip.get_visible(), "code not seen")
        assert w.chip_text.get_text() == "Open sunfish.example/camera", w.chip_text.get_text()
        pump(.3)
        assert not launch.called and not touch(w, w.chip) and "QR code" in w.touched and "sunfish" not in w.touched
        w.chip.emit("clicked")
        launch.assert_called_once_with("https://sunfish.example/camera?x=1", None)
        for text, label in (("https://bank.example@evil.example/x", "Open evil.example/x"),
                            ("javascript:alert(1)", "Copy “javascript:alert(1)”"),
                            ("file:///etc/passwd", "Copy “file:///etc/passwd”")):
            w._code_found(w.reader, text)
            assert w.chip_text.get_text() == label, w.chip_text.get_text()
        w.chip.emit("clicked")
        assert launch.call_count == 1
    assert "sunfish.example" not in "".join(p.read_text() for p in root.rglob("*.jsonl"))
    wait_long(lambda: not w.chip.get_visible(), "still offered", 6)
    reader = w.reader
    with patch.object(reader.lib, "zbar_image_scanner_destroy", wraps=reader.lib.zbar_image_scanner_destroy) as gone:
        a.mode("video")
        pump(.3)
        gone.assert_called_once_with(reader.scanner)
    assert w.reader is None
    a.close()


def level(root):
    assert camera.horizon(0, -9.8, 0) == camera.horizon(9.8, 0, 0) == camera.horizon(0, 9.8, 1) == 0
    lean = 9.8 * math.sin(math.radians(5)), -9.8 * math.cos(math.radians(5))
    # The top of the phone leans to the right (the stream's x points left): the horizon turns the other way.
    assert abs(camera.horizon(*lean, 0) + 5) < 1e-6 and camera.horizon(1, 1, -9.8) is None
    a = App(root)
    root = a.root
    w = a.w
    wait(lambda: w.leveller and w.guides.level == 0 and w.guides.get_visible(), "no level")
    for gravity, shown in ((f"{lean[0]} {lean[1]} 0", -5), ("5 -8 0", None), ("0 0 -9.8", None), ("0 -9.8 0", 0)):
        (root / "new").write_text(gravity)
        (root / "new").rename(root / "gravity")
        wait(lambda: w.guides.level == shown, f"{gravity}: {w.guides.level}")
        assert w.guides.get_visible() or shown is None
    imu = w.leveller.process
    a.mode("video")
    pump(.3)
    assert w.leveller is None and imu.poll() is not None and not w.guides.get_visible()
    a.mode("camera")
    wait(lambda: w.leveller, "no level again")
    w.level.set_active(False)
    pump(.2)
    assert w.leveller is None and not json.loads(w._settings_file().read_text())["level"]
    w.level.set_active(True)
    wait(lambda: w.leveller, "level")
    a.close()
    assert w.leveller is None


def slowmo_slow(root):
    """Caps say 120 fps but the sensor delivers 30: say so, and do not offer the mode again."""
    a = App(root, modes={"rear": {"1080p120": [320, 180]}})
    w = a.w
    camera.VIDEO_SOURCE = camera.VIDEO_SOURCE.replace(
        " ! ", " ! video/x-raw,width=320,height=180,framerate=30/1 ! videorate ! ", 1)
    for seconds in (1.0, 6):
        a.mode("more")
        if w._unavailable("slowmo"):
            break
        a.mode("slowmo")
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        if seconds < 2:
            pump(seconds)
            a.shoot()
        wait_long(lambda: w.video_path is None, "did not stop itself", 20)
        a.ready()
        assert "doesn’t deliver 120 fps" in w.saved.get_text(), w.saved.get_text()
        assert w.strip == "camera" and w._unavailable("slowmo") and not a.files(".*")
        w.unmeasured.clear()
        w._sync()
    assert probe(a.files("Slow-*.mp4")[-1])["codec_name"] == "h264"  # what there is stays
    a.close()


def timelapse(root):
    """As long as the clock says by its speed, also when the camera is slow to give a picture."""
    a = App(root, modes={"rear": {"1080p30": [2400, 1352]}})  # for recordings only
    w = a.w
    launch = Gst.parse_launch

    def slow_camera(description):
        pipeline = launch(description)
        if "name=mux" in description:
            assert "width=2016,height=1136" in description
            pipeline.get_by_name("sensor").get_static_pad("src").add_probe(
                Gst.PadProbeType.BUFFER, lambda _pad, info: Gst.PadProbeReturn.DROP
                if info.get_buffer().pts < 2 * Gst.SECOND else Gst.PadProbeReturn.REMOVE)
        return pipeline

    a.mode("more")
    a.mode("timelapse")
    assert w.speed_row.get_visible() and set(w.speed_buttons) == {5, 10, 30, 120}
    for speed, seconds in ((5, 3.0), (10, 4.0), (30, 4.0), (120, 8.5)):
        w.speed_buttons[speed].emit("clicked")
        before = set(a.files("*.mp4"))
        with patch.object(Gst, "parse_launch", slow_camera):
            elapsed = a.record(seconds)
        path, = set(a.files("*.mp4")) - before
        assert path.name.startswith("Timelapse-") and packets(path)[0][0] < .1
        video = probe(path)
        assert video["audio"] == 0 and video["r_frame_rate"] == "30/1"
        assert abs(video["duration"] - elapsed / speed) < 0.25, (speed, video["duration"], elapsed)
        assert abs(int(video["nb_read_frames"]) - 30 * elapsed / speed) <= 5, (speed, video)
    assert any(f & camera.Gtk.ApplicationInhibitFlags.SUSPEND for f in a.inhibits)
    a.close()


def slowmo_close(root):
    a = App(root, modes={"rear": {"1080p120": [320, 180]}})
    a.mode("more")
    a.mode("slowmo")
    a.shoot()
    wait(lambda: a.w.video_path and a.w.state == "running", "no recording")
    pump(2)
    a.w.close()
    a.close()
    path, = a.files()
    assert path.name.startswith("Slow-") and probe(path)["duration"] > 1


def preview_zoomed(w, zoom, width):
    """The CPU path crops the preview's pixels; the GPU path zooms the view."""
    if w.view.live:
        return w.view.viewfinder.zoom == zoom
    return w.texture is not None and w.texture.get_width() == width


def top_colour(pixels):
    data, width, _height, stride = pixels
    offset = 4 * stride + 3 * (width // 2)
    return tuple(data[offset:offset + 3])


def rendered(w):
    """The viewfinder as GTK draws it, as packed RGB."""
    view = w.texture
    snapshot = camera.Gtk.Snapshot()
    view.snapshot(snapshot, view.get_width(), view.get_height())
    texture = w.get_renderer().render_texture(snapshot.to_node(), None)
    downloader = camera.Gdk.TextureDownloader.new(texture)
    downloader.set_format(camera.Gdk.MemoryFormat.R8G8B8)
    data, stride = downloader.download_bytes()
    return data.get_data(), texture.get_width(), texture.get_height(), stride


def gpu(root):
    """The GPU viewfinder: upright, zoomed and lifted by GTK; stills on demand."""
    a = App(root, pattern="smpte")
    w = a.w
    assert w.view.live and isinstance(w.texture, camera.Viewfinder)
    assert (w.texture.get_width(), w.texture.get_height()) == (120, 160)
    got = []
    w.view.grab(got.append)
    wait(lambda: got, "no still")
    assert got[0][1:3] == (120, 160)
    # Same clockwise turn on screen as in the saved pixels.
    for drawn, saved in zip(top_colour(rendered(w)), top_colour(got[0])):
        assert abs(drawn - saved) < 40, (top_colour(rendered(w)), top_colour(got[0]))
    assert w.view.pipeline.get_by_name("stillvalve").get_property("drop")
    a.format("quick")
    w.zoom_scale.set_value(2)
    assert w.view.viewfinder.zoom == 2
    a.shoot()
    a.done()
    path, = a.files("*.png")
    assert (probe(path)["width"], probe(path)["height"]) == (60, 80), probe(path)
    w.view.set_shadows(3)
    assert abs(w.view.viewfinder.gamma - 1.35) < .01 and rendered(w)
    assert abs(w.view.pipeline.get_by_name("shadowstill").get_property("gamma") - 1.35) < .01
    w.view.set_shadows(0)
    w.strip_buttons["video"].emit("clicked")
    w.zoom_scale.set_value(2)
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    assert w.view.live and w.view.viewfinder.zoom == 2
    pump(1)
    a.shoot()
    wait_long(lambda: w.video_path is None, "did not finalise", 20)
    a.ready()
    video, = a.files("*.mp4")
    assert (probe(video)["width"], probe(video)["height"]) == (1920, 1080)
    assert w.last_item == video and w.gallery_image.get_paintable() is not None
    # Stop and switch with a still outstanding: the shot fails, nothing hangs.
    w.strip_buttons["camera"].emit("clicked")
    a.format("quick")
    for _ in range(3):
        w.flip.emit("clicked")
        front = not w.front
        wait(lambda: w.pending_front is None and w.state == "running" and w.view.frames, "switch")
    got = []
    w.view.grab(got.append)
    w.view.stop()
    wait(lambda: w.state == "stopped", "stop")
    assert got == [None] or got and got[0], got
    a.close()


def gpu_fallback(root):
    """A GPU path that cannot start leaves the old CPU viewfinder."""
    a = App(root, sink="identity error-after=1 ! gtk4paintablesink name=paintable sync=false")
    w = a.w
    wait(lambda: w.state == "running" and w.view.pixels, "no CPU preview: " + w.status.get_text())
    assert not w.view.live and not w.view.gpu
    assert not isinstance(w.texture, camera.Viewfinder)
    a.format("quick")
    a.shoot()
    a.done()
    assert len(a.files("*.png")) == 1
    a.close()


def gpu_tone(root):
    """The live HDR+: its element gets what the photo gets, and goes when it is not wanted."""
    kinds = {"look": str, "front": bool, "active": bool, "night": bool, "shadows": float, "zoom": float}
    Gst.init(None)

    class Tone(GstBase.BaseTransform):
        __gproperties__ = {
            name: (kind, name, name, *{str: ("",), bool: (False,), float: (-9, 99, 0)}[kind], GObject.ParamFlags.READWRITE)
            for name, kind in kinds.items()}

        def __init__(self):
            super().__init__()
            self.set_passthrough(True)
            self.now = {}

        def do_get_property(self, spec):
            return self.now.get(spec.name, kinds[spec.name]())

        def do_set_property(self, spec, value):
            self.now[spec.name] = value

    Tone.set_metadata("Tone", "Filter", "stands in for sunfishlive", "test")
    for name, way in ("sink", Gst.PadDirection.SINK), ("src", Gst.PadDirection.SRC):
        Tone.add_pad_template(Gst.PadTemplate.new(name, way, Gst.PadPresence.ALWAYS, Gst.Caps.new_any()))
    assert Gst.Element.register(None, "sunfishlive", 0, Tone)
    a = App(root, pattern="smpte")
    w, view, told, asked = a.w, a.w.view, [], {}
    camera.LIVE_SINK = "sunfishlive name=tone ! tee name=toned ! queue ! " + camera.GPU_SINK
    camera.LIVE_MOMENT, camera.LIVE_FACE = (s.replace(" split. ", " toned. ") for s in (camera.GPU_MOMENT, camera.GPU_FACE))
    set_sensor = view.set_sensor

    def sensor(name, value):
        if name == "live-tone":
            told.append(value)
        asked[name] = value
        set_sensor(name, value)

    def restart():
        view.stop()
        wait(lambda: w.state == "stopped", "stop")
        w.toggle.emit("clicked")
        wait(lambda: w.state == "running" and view.frames, "no preview: " + w.status.get_text())

    # A face picture whose lines the GPU padded reaches the helper without the padding.
    padded = Gst.Buffer.new_wrapped((bytes([7]) * 360 + bytes(24)) * 480)
    camera.GstVideo.buffer_add_video_meta_full(padded, 0, camera.GstVideo.VideoFormat.GRAY8, 360, 480, 1, [0] * 4, [384, 0, 0, 0])
    with patch.object(view, "on_face_frame", told.append):
        view._face_frame(SimpleNamespace(emit=lambda _name: Gst.Sample.new(padded)), view.generation)
    assert told.pop() == bytes([7]) * 360 * 480

    with patch.object(view, "set_sensor", sensor):
        assert view._element("tone") is None and not view.tone
        view.tone = True
        restart()
        tone = view._element("tone").now
        assert view.live and tone["active"] and told[-1] == "True" and not tone["front"], (tone, told)
        assert tone["look"].endswith("/imx363-ipe-2016x1512.yaml"), tone
        assert (asked["night-sight"], asked["zoom-ratio"]) == ("False", "1.000"), asked    # for the focus
        got = []
        view.grab(got.append)
        wait(lambda: got, "no still behind the element")
        assert got[0][1:3] == (120, 160)
        view.set_shadows(3)
        w.zoom_scale.set_value(2)
        assert tone["shadows"] == .5 and tone["zoom"] == 2 and view.viewfinder.gamma == view.viewfinder.zoom == 1, tone
        assert asked["zoom-ratio"] == "2.000", asked
        a.mode("more")
        a.mode("pano")
        assert not tone["active"] and told[-1] == "False", (tone, told)
        a.mode("night")
        assert tone["active"] and tone["night"] and asked["night-sight"] == "True", (tone, asked)
        a.mode("camera")
        assert tone["active"] and not tone["night"] and told[-1] == "True" and asked["night-sight"] == "False", (tone, told, asked)
        view.set_shadows(3)
        with patch.object(camera, "skin_temperature", return_value=48):
            w._check_heat()
            assert w.heat == 3 and not tone["active"] and view.viewfinder.gamma > 1
        w._check_heat()
        assert tone["active"] and view.viewfinder.gamma == 1
        # It cannot go on: the viewfinder does, as it was without it.
        element = view._element("tone")
        element.message_full(Gst.MessageType.WARNING, Gst.resource_error_quark(), Gst.ResourceError.FAILED,
                             "The viewfinder goes on without live HDR+.", None, "", "", 0)
        wait(lambda: not view.tone, "warning unheard")
        assert not tone["active"] and told[-1] == "False" and view.viewfinder.gamma > 1 and w.state == "running"
        restart()
        assert view._element("tone") is None and view.live
    a.close()


def timelapse_close(root):
    a = App(root)
    a.mode("more")
    a.mode("timelapse")
    a.w.speed_buttons[10].emit("clicked")
    a.shoot()
    wait(lambda: a.w.video_path and a.w.state == "running", "no recording")
    pump(3)
    a.w.close()
    a.close()
    path, = a.files()
    assert probe(path)["duration"] > .2


def timelapse_killed(root):
    """An interrupted long recording is still playable (fragmented MP4)."""
    a = App(root)
    a.mode("more")
    a.mode("timelapse")
    a.w.speed_buttons[5].emit("clicked")
    a.shoot()
    wait(lambda: a.w.video_path and a.w.state == "running", "no recording")
    pump(14)
    copy = a.root / "interrupted.mp4"
    copy.write_bytes(a.w.video_path.read_bytes())
    assert probe(copy)["duration"] > .5
    a.close()


def disk_full(root):
    a = App(root)
    w = a.w
    with patch.object(camera, "free_space", return_value=1):
        for name in ("night", "portrait", "camera", "video"):
            a.mode(name)
            a.shoot()
            assert "storage" in w.saved.get_text() and w.state == "running" and not w.saving, name
        a.mode("more")
        a.mode("pano")
        a.shoot()
        assert not w.sweep and "storage" in w.saved.get_text()
    assert not a.runs() and not a.files()
    # The disk fills while recording: finish the file and say why.
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(1.1)
    with patch.object(camera, "free_space", return_value=1):
        wait_long(lambda: w.video_path is None, "recording kept filling the disk", 20)
    a.ready()
    assert "almost full" in w.saved.get_text(), w.saved.get_text()
    path, = a.files()
    probe(path)
    path.unlink()
    # The disk tells only at the end that it could not write: the recording is kept, and nobody says "Saved".
    normal, asked = os.fsync, []

    def broken(fd):
        if ".Video-" in os.readlink(f"/proc/self/fd/{fd}"):
            asked.append(threading.current_thread())
            raise OSError(5, "late write error")
        normal(fd)
    with patch.object(camera.os, "fsync", broken):
        a.record(1.5)
    assert asked and threading.main_thread() not in asked
    path, = a.files(".*")
    assert not a.files("*.mp4") and w.saved.get_text().endswith("Kept " + path.name), w.saved.get_text()
    path.unlink()
    # A real ENOSPC from the file sink.
    real = tempfile.mkstemp

    def full(*args, **kwargs):
        link = Path(kwargs["dir"]) / ".Video-full.partial"
        link.symlink_to("/dev/full")
        return os.open(os.devnull, os.O_WRONLY), str(link)

    with patch.object(camera.tempfile, "mkstemp", full):
        a.shoot()
        wait_long(lambda: w.video_path is None and not w.saving and w.state == "running"
                  and "No video saved" in w.saved.get_text(), "full device not handled", 20)
    a.ready()
    assert not a.files()
    a.close()


def low_memory(root):
    a = App(root)
    w = a.w
    meminfo = a.root / "meminfo"
    # The next burst has to leave enough space for a growing Night helper.
    previous = {"night": True, "mode": "night", "zoom": 1}
    with patch.object(w, "background", [previous]), patch.object(camera, "memory_available",
            lambda: camera.capture_peak("burst", 1) + camera.CAPTURE_SPARE + 710984 * 1024 - 1):
        assert w._refusal("burst"), "a previous Night can still grow past the reserve"
    meminfo.write_text("MemAvailable:      200000 kB\n")
    camera.MEMINFO = meminfo
    for name in ("night", "portrait", "camera"):
        a.mode(name)
        a.shoot()
        assert "memory" in w.saved.get_text() and w.state == "running" and not w.saving, name
    a.mode("more")
    a.mode("sphere")
    a.shoot()
    assert not w.sweep and "memory" in w.saved.get_text() and not a.runs() and not a.files()
    a.close()


def faces(root):
    a = App(root)
    w = a.w
    w.level.set_active(False)
    wait_long(lambda: w.face_boxes, "no face boxes", 10)
    x, y, width, height = w.face_boxes[0]
    assert abs(x - 90 / 360) < .01 and abs(height - 180 / 480) < .01
    assert w.guides.get_visible() and w.guides.faces
    wait(lambda: w.guides.get_width() > 0, "overlay not mapped")
    snapshot = camera.Gtk.Snapshot()
    w.guides.do_snapshot(snapshot)
    assert snapshot.to_paintable(None)
    tracker = w.faces
    assert not w.face_ae  # no such property here: nothing is sent and recording runs no faces
    # A face has moved with the zoom, and is not believed for long: frames from before do not count.
    w.face_rects = [(1, 2, 3, 4)]
    w.zoom_scale.set_value(2)
    assert not w.face_boxes and not w.face_rects
    with patch.object(tracker, "submit", lambda _frame: None):  # nothing else answers
        pump(.5)
        w.face_boxes, w.zoomed = [], 0
        for age, found in ((1.5, False), (.2, True)):
            w._faces_found(tracker, [(0, 0, 1, 1)], .9, time.monotonic() - age)
            assert bool(w.face_boxes) == found, age
        w.zoom_scale.set_value(1)
        w._faces_found(tracker, [(0, 0, 1, 1)], .9, time.monotonic())
        assert not w.face_boxes
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    assert w.view.pipeline.get_by_name("facesink") is None
    assert w.faces is None and not w.face_boxes and tracker.stopped
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    (a.root / "faces-die").touch()
    a.mode("camera")
    wait_long(lambda: "Face boxes stopped" in w.saved.get_text(), "failure not noticed", 10)
    assert w.faces is None and not w.guides.get_visible() and w.state == "running"
    pump(.5)
    assert w.faces is None
    a.close()


def face_control(root):
    # A known sensor rectangle, drawn on the upright picture as portrait.md says, comes back.
    for (front, video), (left, top, width, height) in camera.FACE_CROPS.items():
        for zoom in (1, 2):
            rect = (left + .4 * width, top + .3 * height, .15 * width, .2 * height)
            u = 1 - (rect[1] + rect[3] - top) / height
            v = (rect[0] - left) / width
            box = [.5 + (u - .5) * zoom, .5 + (v - .5) * zoom,
                   rect[3] / height * zoom, rect[2] / width * zoom]
            back = camera.face_rect(box, front, video, zoom)
            assert all(abs(a - b) <= .01 * size for a, b, size in
                       zip(back, rect, (width, height, width, height))), (front, video, zoom, back)
            if not front:  # the same inverse as a tap, at the box's centre
                point = camera.focus_point((box[0] + box[2] / 2) * 300, (box[1] + box[3] / 2) * 400,
                                           300, 400, 300, 400, video, zoom)
                assert abs(point[0] - back[0] - back[2] / 2) <= 2, (point, back)
                assert abs(point[1] - back[1] - back[3] / 2) <= 2, (point, back)

    sent = []
    camera.face_control = lambda: True
    original = camera.CameraView.set_sensor
    camera.CameraView.set_sensor = lambda view, *x: (sent.append(x), original(view, *x))
    control = lambda: [value for name, value in sent if name == camera.FACE_CONTROL]
    windows = lambda: [value for name, value in sent if name == "af-windows"]
    a = App(root)
    w = a.w
    wait_long(lambda: control(), "no faces sent", 10)
    # The fake's box is (.25, .25, .375, .375) of the upright picture.
    face = "<<1008,1134,1512,1134>>"
    assert control()[-1] == face
    w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
    del sent[:]
    pump(1)
    assert control()[-1] == face
    w._reset_tap()
    pump(1)
    # The camera finds the focus on a face by itself. A window would be a tap, and that wins.
    assert face not in windows()

    del sent[:]
    a.mode("video")  # video preview: no detector
    assert w.faces is None and control()[-1] == "<>", sent
    del sent[:]
    a.shoot()
    wait_long(lambda: control(), "no faces while recording", 10)
    assert w.faces.video and w.faces.size == camera.FACE_VIDEO_SIZE
    box = (90 / 288, 120 / 512, 135 / 288, 180 / 512)
    assert control()[-1] == "<<%d,%d,%d,%d>>" % camera.face_rect(box, False, True), control()
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    (a.root / "faces-die").touch()
    del sent[:]
    a.mode("camera")
    wait_long(lambda: "Face boxes stopped" in w.saved.get_text(), "failure not noticed", 10)
    assert w.faces is None and control()[-1] == "<>", sent
    # The detector gone, before or during a recording: the file still ends properly.
    a.mode("video")
    for broken in (True, False):
        before = len(a.files("*.mp4"))
        w.has_faces = not broken
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        wait_long(lambda: not w.has_faces, "failure not noticed", 10)
        pump(1)
        a.shoot()
        wait_long(lambda: w.video_path is None, "the closed face branch held back the end", 8)
        a.ready()
        assert len(a.files("*.mp4")) == before + 1, w.saved.get_text()
    a.close()


def error_of(element, text="camera lost"):
    element.post_message(Gst.Message.new_error(element, GLib.Error.new_literal(
        Gst.resource_error_quark(), text, Gst.ResourceError.READ), "test"))


def layout(w, width=360, height=640):
    """No browser means no frame clock: allocate at once."""
    w.set_default_size(width, height)
    w.queue_resize()
    w.allocate(width, height, -1, None)


def restart_zoomed(root):
    """The preview comes back at every zoom: a crop set side by side must not make the
    source negotiate again. (Half of the starts failed and fell back to the CPU.)"""
    a = App(root, helpers=("faces",))
    w = a.w
    w.zoom_scale.set_value(2.5)
    failures = []
    with patch.object(w.view, "_fall_back", lambda *why: failures.append(why)):
        for number in range(25):
            w.view.stop()
            wait(lambda: w.state == "stopped", "stop")
            w._start()
            wait(lambda: w.state == "running" or failures, "start")
            pump(.35)
            for zoom in (2.6, 2.7, 1.3, 2.5):
                w.zoom_scale.set_value(zoom)
                pump(.02)
            assert not failures and w.state == "running", (number, failures, w.status.get_text())
    a.close()


def early_preview(root):
    """The preview and the shutter are back while the helper still merges."""
    a = App(root)
    w = a.w
    (a.root / "merge-slow").touch()
    started = time.monotonic()
    a.shoot()
    assert w.picture.has_css_class("shut") and w.picture.get_paintable()  # the shutter
    wait(lambda: w.picture.get_css_classes() == ["viewfinder", "frozen"], "the last frame does not stay, dimmed")
    wait(lambda: w.state == "running" and w.capture.get_sensitive() and not w.saving, "no preview")
    assert time.monotonic() - started < 2.5 and not a.files("*.jpg") and len(w.background) == 1
    assert not w.picture.has_css_class("frozen")
    a.mode("portrait")  # the first photo's mode and message are its own
    a.shoot()
    wait(lambda: w.state == "running" and len(w.background) == 2, "no second photo")
    # The helpers behind the preview step back, and their memory is counted. A press that comes
    # too early is answered.
    for job in w.background:
        pid = int(job["process"].get_identifier())
        assert os.getpriority(os.PRIO_PROCESS, pid) == 10
        assert 400 * camera.MB < camera.still_growing(job) < camera.capture_peak(job["mode"], job["zoom"])
    # What is enough for a third plain photo is too little for a third portrait.
    for limit in ({"PORTRAITS": 1}, {"memory_available": lambda: 2000 * camera.MB}):
        with patch.multiple(camera, **limit):
            w.saved.set_text("")
            a.shoot()
            assert not w.saving and w.state == "running" and "Still saving" in w.saved.get_text()
    with patch.object(camera, "memory_available", lambda: 2000 * camera.MB):
        a.mode("camera")
        a.shoot()  # a third behind the two
        wait(lambda: w.state == "running" and len(w.background) == 3, "no third photo")
    a.mode("portrait")
    a.done()
    wait(lambda: w.last_item == max(a.files("*.jpg"), key=lambda p: p.stat().st_mtime), "thumbnail")
    assert len(a.files("*.jpg")) == 4 and len(a.files("*-PORTRAIT.jpg")) == 1
    assert not a.files(".burst-*") and w.strip == "portrait"
    # Closing waits for the file, out of sight; opening again meanwhile brings the window back.
    a.shoot()
    wait(lambda: w.background and w.state == "running", "no third photo")
    w.close()
    wait(lambda: w.state == "stopped" and not w.get_visible(), "did not hide")
    a.app.activate()
    a.ready()
    assert w.get_visible() and not w.closing
    a.shoot()
    wait(lambda: len(w.background) == 2 or w.background and len(a.files("*.jpg")) > 4, "no fourth")
    quits = []
    a.app.quit = lambda: quits.append(len(a.files("*-PORTRAIT.jpg")))
    w.close()
    a.close()
    wait(lambda: quits, "did not quit")
    assert quits == [3] and len(a.files("*.jpg")) == 8 and not a.files(".burst-*"), a.files()


def hidden_reset(root):
    """Nothing stays set that the screen no longer shows."""
    a = App(root)
    w = a.w
    middle = lambda: (w.picture.get_width() / 2, w.picture.get_height() / 2)
    for leave in (w._reset_tap, lambda: a.mode("portrait"),
                  lambda: w.flip.emit("clicked")):
        w._focus_tap(None, 1, *middle())
        w.exposure.set_value(4)
        w.shadows.set_value(2)
        assert w.view.ev_thirds == 4 and (w.view.focus or w.front)
        leave()
        assert w.view.pipeline is None or w.view.focus is None
        wait(lambda: w.pending_front is None, "flip")
        a.ready()
        assert not w.view.ev_thirds and not w.shadows.get_value() and not w.tap_box.get_visible()
    assert w.strip == "portrait"  # the other camera has it too
    # A drag is not a tap, and a swipe changes the mode.
    a.mode("camera")
    w.flip.emit("clicked")
    wait(lambda: not w.front, "flip")
    a.ready()
    w._tap_pressed(None, 1, 20, 100)
    w._focus_tap(None, 1, 90, 100)
    assert w.view.focus is None and not w.tap_box.get_visible()
    for vx, strip in ((-900, "video"), (-900, "video"), (900, "camera"),
                      (900, "portrait"), (900, "night"), (900, "night"), (100, "night")):
        w.swiped = False
        w._swiped(None, vx / 10, 50)
        w._swiped(None, vx, 50)  # the same finger, further on
        assert w.strip == strip, (vx, w.strip)
    a.close()


def stock_touch(root):
    """Taps as in the stock camera: ring, 4 s hold, lock, double tap zoom, screen on for 2 min."""
    assert camera.focus_ring(0, None) == (96, 0) and camera.focus_ring(9, None) == (56, 1)
    assert camera.focus_ring(1.2, .5)[1] < camera.focus_ring(.8, .5)[1] < 1
    assert camera.focus_ring(1.2, .5)[0] == 56 and camera.focus_ring(1.2, .1)[1] == 0
    a = App(root)
    w = a.w
    tap = lambda presses=1: w._focus_tap(None, presses, w.picture.get_width() / 2,
                                         w.picture.get_height() / 2)
    with patch.multiple(camera, FOCUS_HOLD_PHOTO=2, FOCUS_HOLD={"silent": 3}, SLIDERS_SHOWN=1):
        tap()
        assert w.view.focus and w.tap_box.get_visible()
        wait(lambda: not w.tap_box.get_visible(), "the sliders stay")
        assert w.view.focus
        wait(lambda: w.view.focus is None, "focus held for ever")
        # Set by hand or locked, it stays without a time, until the next tap.
        tap()
        w.exposure.set_value(3)
        pump(2.4)
        assert w.view.focus and w.view.ev_thirds == 3 and not w.tap_box.get_visible()
        w._focus_tap(None, 1, 60, 200)
        assert not w.view.ev_thirds and w.view.focus and w.tap_box.get_visible()
        w.hold.set_active(True)
        pump(2.4)
        assert w.view.focus and w.saved.get_text() == "AF / AE lock"
        tap()
        assert w.view.focus and not w.hold.get_active()
        w._focus_tap(None, 1, w.picture.get_width() / 2 + 20, w.picture.get_height() / 2)
        assert w.view.focus is None and not w.tap_box.get_visible()  # inside the ring: over
        # A slider too lasts until the scene changes, but not while it was moved just now.
        seen, real = [7], w.view.sensor_value
        with (patch.object(camera, "SLID", 3), patch.object(w.view, "sensor_value", lambda name:
                           seen[0] if name == "debug-af-scene-changes" else real(name))):
            tap()
            w.exposure.set_value(3)
            seen[0] = 8  # before the tap has lasted its time: does not count
            pump(2.4)
            seen[0] = 9  # the slider was moved less than 3 s ago
            pump(1)
            assert w.view.focus and w.view.ev_thirds == 3
            w.hold.set_active(True)
            seen[0] = 10
            pump(.4)
            assert w.view.ev_thirds == 3  # locked
            w.hold.set_active(False)
            assert w.view.focus is None and not w.view.ev_thirds  # opened
            tap()
            w.exposure.set_value(3)
            pump(3.4)
            assert w.view.ev_thirds == 3
            seen[0] = 11
            wait(lambda: not w.view.ev_thirds and w.view.focus is None, "held in a new scene")
            assert not w.exposure.get_value() and not w.focus_timer
        a.mode("video")
        tap()
        pump(2.4)
        assert w.view.focus  # longer in Video
        w.exposure.set_value(3)
        wait(lambda: w.view.focus is None, "focus held for ever")
        assert not w.view.ev_thirds
        a.mode("camera")
    # The lens reports; reports from before the tap do not count.
    states = [2, 2, 1, 1, 2]
    with patch.object(w.view, "sensor_value",
                      lambda name: states.pop(0) if len(states) > 1 else states[0]):
        tap()
        assert w.guides.focus_found is None
        wait(lambda: w.guides.focus_found is not None, "the ring stays")
    for zoom in (2, 1):
        tap(2)
        wait(lambda: w.zoom == zoom, "no double tap zoom")
        assert w.view.focus is None
    # The crop changes only in the stream's own thread, or the elements may fail to agree on a size.
    crop, threads = w.view.pipeline.get_by_name("zoom"), set()
    if crop is not None:  # the GPU viewfinder has none
        crop.connect("notify::left", lambda *_: threads.add(threading.get_ident()))
    w.zoom_scale.set_value(3.5)
    tap(2)
    wait(lambda: w.zoom == 1 and (crop is None or threads), "double tap from 3.5x")
    assert threading.get_ident() not in threads
    # A pinch goes step by step; limits and start of each mode; a logarithmic slider.
    assert abs(camera.pinched(1, 2) - 4.99) < 1e-9 and camera.pinched(3, 1) == 3
    w._pinch_begin()
    for step in range(1, 41):
        w._pinch_changed(None, 1.01 ** step)
    assert abs(w.zoom - camera.pinched(1, 1.01 ** 40)) < .02, w.zoom
    assert w.zoom_stack.get_visible_child_name() == "slider"
    w._pinch_end()
    w.zoom_scale.set_value(7)
    assert w.zoom_label.get_text() == "7×" and w.zoom_slider.get_value() == math.log(7)
    w.zoom_slider.set_value(math.log(7) / 2)
    assert abs(w.zoom - 7 ** .5) < .01 and w.zoom_label.get_text() == "2.6×"
    pump(.2)
    with patch.object(camera, "SLIDERS_SHOWN", 1):
        w.zoom_scale.set_value(3)
        wait(lambda: w.zoom_stack.get_visible_child_name() == "buttons", "the slider stays")
    for mode, start, stops, most in (("portrait", 1.5, ["1.5×", "2×"], 7), ("video", 1, ["1×", "2×"], 5)):
        a.mode(mode)
        assert w.zoom == start and [b.get_label() for b in w.zoom_buttons] == stops
        w.zoom_buttons[1].emit("clicked")
        started = time.monotonic()
        wait(lambda: w.zoom == 2, "no glide")
        assert time.monotonic() - started > .4 and w.zoom_buttons[1].has_css_class("active")
        w.zoom_scale.set_value(99)
        assert w.zoom == most
        tap(2)
        wait(lambda: w.zoom == start, "double tap does not go back")
        tap(2)
        wait(lambda: w.zoom == 2, "double tap does not zoom")
    a.mode("camera")
    assert w.zoom == 1
    # A button held for 150 ms turns into the slider under the finger.
    claimed = []
    finger = type("Finger", (), {"set_state": lambda self, state: claimed.append(state)})()
    w._zoom_press(finger)
    w._zoom_release()
    pump(.3)
    assert not claimed and w.zoom_stack.get_visible_child_name() == "buttons"
    w._zoom_press(finger)
    wait(lambda: claimed, "not held")
    w._zoom_drag(None, w.zoom_stack.get_width() / 2, 0)
    assert abs(w.zoom - 7 ** .5) < .02 and w.zoom_stack.get_visible_child_name() == "slider"
    w._zoom_release()
    w._zoom_drag(None, 0, 0)
    assert w.zoom > 2
    w._pinch_end()
    pump(.05)
    tap(2)
    wait(lambda: w.zoom == 1, "double tap")
    w.swiped = False
    w._swiped(None, 20, 90)
    assert w.settings.get_popover().get_visible()
    w.settings.popdown()
    w._blink()
    assert w.picture.has_css_class("shut")
    wait(lambda: not w.picture.has_css_class("shut"), "the shutter stays")
    with patch.object(camera, "AWAKE", 1):
        w._stay_awake()
        assert w.inhibit_cookie
        wait(lambda: not w.inhibit_cookie, "the screen stays on for ever")
        w._stay_awake()
        assert w.inhibit_cookie
        a.mode("video")
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        pump(1.5)
        assert w.inhibit_cookie
        a.shoot()
        wait_long(lambda: w.video_path is None, "finalise", 30)
        a.ready()
    a.close()


def camera_retry(root):
    """A camera that was busy for a moment does not cost the GPU viewfinder; one that sends
    nothing at all ends with a message instead of "Opening camera" for ever."""
    a = App(root)
    w = a.w
    good = camera.PIPELINE
    w.view.stop()
    wait(lambda: w.state == "stopped", "stop")
    busy = "filesrc location=/nowhere ! " + good.split(" ! ", 1)[1].replace(
        "video/x-raw,", "video/x-raw,framerate=30/1,", 1)
    gpu, starts = w.view.gpu, []
    original = camera.CameraView.start

    def start(view, description=None, *rest, **more):
        starts.append(1)
        original(view, busy if len(starts) == 1 else good, *rest, **more)

    with patch.object(camera.CameraView, "start", start):
        w._start()
        if gpu:
            a.ready()
            assert w.view.live and len(starts) == 2, starts
    pump(.5)
    w.view.stop()
    wait(lambda: w.state in ("stopped", "running"), "stop")
    camera.PIPELINE = ("appsrc is-live=true format=time caps=video/x-raw,format=NV12,width=160,"
                       "height=120,framerate=30/1 ! " + good.split(" ! ", 1)[1])
    if w.state == "stopped":
        w._start()
    wait_long(lambda: w.state == "stopped" and "no picture" in w.status.get_text(),
              "still opening the camera", 30)
    assert w.toggle.get_sensitive()
    camera.PIPELINE = good
    w.toggle.emit("clicked")
    a.ready()
    a.close()


def camera_lost(root):
    """The camera dies while recording: the clip up to then is kept."""
    a = App(root)
    w = a.w
    good = camera.VIDEO_SOURCE
    camera.VIDEO_SOURCE = good + " ! identity error-after=75"
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    wait_long(lambda: w.video_path is None, "failure not noticed", 20)
    a.ready()
    path, = a.files()
    assert path.suffix == ".mp4" and probe(path)["duration"] > 1.5
    assert "The camera stopped." in w.saved.get_text(), w.saved.get_text()
    # The same when it only falls silent and never says so.
    path.unlink()
    camera.VIDEO_SOURCE = good
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(1.5)
    error_of(w.view.pipeline.get_by_name("sensor"))
    wait_long(lambda: w.video_path is None, "failure not noticed", 20)
    a.ready()
    path, = a.files()
    assert path.suffix == ".mp4" and probe(path)["duration"] > .5
    a.close()


def slows_down(root):
    """A hot camera slows down in the middle: that recording is kept, and says so."""
    a = App(root, modes={"rear": {"1080p60": [320, 180]}})
    w = a.w
    a.mode("video")
    w.quality_buttons["1080p60"].emit("clicked")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    assert w.status.get_text() == "Get ready…", w.status.get_text()
    wait(lambda: w.status.get_text().startswith("Recording 00:0"), "never recorded")
    pump(2.6)
    with patch.object(camera.CameraView, "source_rate", lambda view: 41):
        pump(1)
        assert w.video_path and w.state == "running", "stopped a good recording"
        a.shoot()
        wait_long(lambda: w.video_path is None, "finalise", 20)
        a.ready()
    assert "slowed to 41 fps" in w.saved.get_text(), w.saved.get_text()
    path, = a.files()
    assert probe(path)["duration"] > 2 and not w.unmeasured
    a.close()


def hide(root):
    """Lock, another app or suspend: the camera is released, files are finished, and the
    preview returns by itself."""
    a = App(root)
    w = a.w
    a.app.release_calls = []
    for seen in (True, False):  # with a running preview, then while it is starting
        if not seen:
            w.view.stop()
            wait(lambda: w.state == "stopped", "stop")
            w._start()
        w._hide("locked", True)
        w._hide("suspended", True)
        wait(lambda: w.state == "stopped" and w.view.pipeline is None, "the camera stayed on")
        w._hide("suspended", False)
        pump(.2)
        assert w.state == "stopped"
        w._hide("locked", False)
        a.ready()
    # A photo in progress is finished; only then the camera rests.
    a.shoot()
    wait(lambda: w.shot is not None, "no helper")
    w._hide("locked", True)
    wait_long(lambda: a.files("*.jpg") and w.state == "stopped" and not w.background, "photo lost", 10)
    pump(.3)
    assert w.view.pipeline is None
    w._hide("locked", False)
    a.ready()
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(1)
    w._hide("locked", True)
    wait_long(lambda: w.video_path is None and w.state == "stopped" and not w.storing, "recording went on", 20)
    assert "hidden" in w.saved.get_text() and len(a.files("*.mp4")) == 1, w.saved.get_text()
    w._hide("locked", False)
    a.ready()
    a.mode("timelapse")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no time lapse")
    pump(1)
    w._hide("locked", True)
    wait_long(lambda: w.video_path is None and w.state == "stopped", "time lapse went on", 20)
    w._hide("locked", False)
    a.ready()
    a.mode("video")
    before = len(a.files("*.mp4"))
    w._hide("locked", True)
    # Locked again before a recording has begun: none begins.
    w._hide("locked", False)
    a.ready()
    a.shoot()
    w._hide("locked", True)
    wait(lambda: w.state == "stopped" and not w.video_path, "recording began")
    pump(.3)
    w._hide("locked", False)
    a.ready()
    assert len(a.files("*.mp4")) == before
    # So with a photo: not yet begun, none begins; a Night Sight photo is made of what it has got.
    a.mode("night")
    w.tripod.set_active(True)
    begun, count = a.runs(), len(a.files("*.jpg"))
    a.shoot()
    assert w.burst_pending
    w._hide("locked", True)
    wait(lambda: w.state == "stopped" and not w.saving, "stuck")
    pump(.3)
    assert a.runs() == begun and w.shot is None and w.inhibit_cookie == 0 and w.saved.get_text() == camera.UNSEEN
    w._hide("locked", False)
    a.ready()
    a.shoot()
    wait(lambda: w.shot is not None and w.night_frames >= 2, "no exposures")
    w._hide("locked", True)
    wait_long(lambda: w.state == "stopped" and not w.background and not w.saving, "the exposures went on", 10)
    assert "interrupted=True" in a.runs()[-1] and len(a.files("*.jpg")) == count + 1, a.runs()[-1]
    w._hide("locked", False)
    a.ready()
    w.tripod.set_active(False)
    a.mode("camera")
    begun = a.runs()
    w.motion.set_active(True)
    a.shoot()
    assert w.motion_wait
    w._hide("locked", True)
    wait(lambda: w.state == "stopped" and not w.saving, "stuck")
    pump(camera.MOTION_WAIT + .3)
    assert a.runs() == begun and len(a.files("*.jpg")) == count + 1 and w.view.pipeline is None
    w._hide("locked", False)
    a.ready()
    w.motion.set_active(False)
    # An entire hide/show fits between the shutter and the stop callback.
    for mode in ("night", "video"):
        a.mode(mode)
        began = a.runs()
        a.shoot()
        assert w.video_pending or w.burst_pending
        w._hide("locked", True)
        w._hide("locked", False)
        assert not w.video_pending and not w.burst_pending
        a.ready()
        assert a.runs() == began and not w.video_path
    # The mux can be well ahead of the first preview paint. Hide once,
    # then show before any paint. End the clip and keep the completed frames.
    before = set(a.files("*.mp4"))
    with patch.object(w.view, "on_frame", lambda *_: None):
        a.shoot()
        wait_long(lambda: w.video_path and w.view.written >= 12, "no encoded frames", 5)
        assert w.state == "starting"
        w._hide("locked", True)
        w._hide("locked", False)
        assert w.state == "finalizing"
    a.ready()
    saved, = set(a.files("*.mp4")) - before
    assert probe(saved)["duration"] > 0
    # Stopped by hand stays stopped.
    w.toggle.emit("clicked")
    wait(lambda: w.state == "stopped", "stop")
    w._hide("locked", True)
    w._hide("locked", False)
    pump(.3)
    assert w.state == "stopped" and w.picture.get_paintable() is None
    a.close()


def sideways(root):
    """A phone on its side: picture, taps and files are upright."""
    exif = lambda value: b"Exif\0\0MM\0*\0\0\0\x08\0\x01\x01\x12\0\x03\0\0\0\x01\0" + bytes([value]) + b"\0\0"
    a = App(root)
    w = a.w
    plain = (a.root / "still.jpg").read_bytes()
    # The picture's directory, and the same tag again in the one of the thumbnail.
    body = exif(6) + b"\0\0\0\x1a\0\x01" + exif(6)[16:] + b"\0\0\0\0"
    (a.root / "still.jpg").write_bytes(plain[:2] + b"\xff\xe1" + (len(body) + 2).to_bytes(2, "big")
                                      + body + plain[2:])
    for held, value, degrees in (("left-up", 3, 180), ("right-up", 1, 0), ("normal", 6, 90)):
        w._held(held)
        w._held("undefined")
        before = set(a.files())
        a.shoot()
        a.done()
        new, = set(a.files()) - before
        head = new.read_bytes()[:200]
        assert exif(value) in head and head.count(exif(value)[16:]) == 2, held
        before = set(a.files())
        a.format("quick")
        a.shoot()
        a.done()
        new, = set(a.files()) - before
        size = probe(new)["width"], probe(new)["height"]
        assert size == ((120, 160) if held == "normal" else (160, 120)), (held, size)
        a.format("burst")
    for held, degrees in (("left-up", 180), ("bottom-up", 270)):
        w._held(held)
        before = set(a.files())
        a.mode("video")
        a.record(.8)
        a.mode("camera")
        new, = set(a.files()) - before
        rotation, = [side["rotation"] for side in probe(new)["side_data_list"] if "rotation" in side]
        assert (-rotation) % 360 == degrees, (held, rotation)
    w.flip.emit("clicked")
    wait(lambda: w.front, "flip")
    a.ready()
    w._held("left-up")
    assert w._photo_turn() == 0
    w.flip.emit("clicked")
    wait(lambda: not w.front, "flip")
    a.ready()
    # The window lies on its side too.
    w._orient(720, 360)
    if w.view.live:
        assert w.view.viewfinder.turn == 90 and w.texture.get_width() == 160
        width, height = w.picture.get_width(), w.picture.get_height()
        scale = min(width / 160, height / 120)
        # Left of the middle on the screen is the lower half of the portrait picture.
        w._focus_tap(None, 1, width / 2 - 40 * scale, height / 2)
        assert abs(w.view.focus[0] - 3024) < 60 and abs(w.view.focus[1] - 1512) < 60, w.view.focus
        layout(w, 720, 360)
        assert w.guides.get_width() == w.picture.get_height() > 0
        a.mode("video")
        assert (w.texture.get_width(), w.texture.get_height()) == (160, 90)
    w._orient(360, 720)
    assert not w.view.live or w.view.viewfinder.turn == 0
    dng = a.root / "x.dng"
    dng.write_bytes(b"II*\0\x08\0\0\0\x01\0\x12\x01\x03\0\x01\0\0\0\x06\0\0\0")
    camera.set_orientation(dng, 180)
    assert dng.read_bytes()[10:] == b"\x12\x01\x03\0\x01\0\0\0\x03\0\0\0"
    a.close()


def framing(root):
    """The preview of a video mode shows what will be recorded, and the focus marker is
    where the finger was, at every size."""
    a = App(root, modes={"rear": {"1080p60": [320, 180], "4K30": [640, 360]}})
    w = a.w
    if not w.view.live:
        return a.close()
    assert abs(w.texture.get_width() / w.texture.get_height() - 3 / 4) < .02
    a.mode("video")
    assert abs(w.texture.get_width() / w.texture.get_height() - 9 / 16) < .02

    def tap(x, y):
        """Where the marker's centre is, for a tap at x, y (fractions of the picture)."""
        layout(w)
        width, height = w.picture.get_width(), w.picture.get_height()
        image = w.texture.get_width(), w.texture.get_height()
        scale = min(width / image[0], height / image[1])
        w._reset_tap()  # a tap close to the last one would only end that
        w._focus_tap(None, 1, width / 2 + (x - .5) * image[0] * scale,
                     height / 2 + (y - .5) * image[1] * scale)
        left, top, dx, dy = camera.focus_box(width, height, *image, *w.guides.focus, zoom=w.zoom)
        return ((left + dx / 2 - width / 2) / image[0] / scale + .5,
                (top + dy / 2 - height / 2) / image[1] / scale + .5, w.view.focus[:2])

    for quality in ("1080p30", "1080p60", "4K30"):
        w.quality_buttons[quality].emit("clicked")
        for recording in (False, True):
            if recording:
                a.shoot()
                wait(lambda: w.video_path and w.state == "running", "no recording")
            for x, y in ((.5, .5), (.35, .6), (.65, .4)):
                got = tap(x, y)
                assert abs(got[0] - x) < .02 and abs(got[1] - y) < .02, (quality, recording, x, y, got)
                assert abs(got[2][0] - y * 4032) < 60
                assert abs(got[2][1] - 376 - (1 - x) * 2272) < 60
        pump(1)
        a.shoot()
        wait_long(lambda: w.video_path is None, "finalise", 30)
        a.ready()
    a.close()


def housekeeping(root):
    """Leftovers, a deleted last photo, the gallery while recording, refusals before the timer."""
    directory = Path(root) / "Pictures" / "Camera"
    (directory / ".burst-old" / "x").mkdir(parents=True)
    (directory / ".burst-old" / camera.STAGING_MARK).touch()
    picture = b"\xff\xd8 a finished picture \xff\xd9"

    # A snapshot or a quick picture is complete when the disk refuses its name.
    pixel = camera.GdkPixbuf.Pixbuf.new(camera.GdkPixbuf.Colorspace.RGB, False, 8, 1, 1)
    pixel.fill(0x123456FF)
    png = bytes(pixel.save_to_bufferv("png", [], [])[1])
    for suffix, data in ((".jpg", picture), (".png", png)):
        public = directory / ("Photo-complete" + suffix)
        with patch.object(camera.os, "link", side_effect=OSError(28, "no space")):
            try:
                with camera.unseen(public) as private:
                    private.write_bytes(data)
            except OSError as error:
                assert error.errno == 28
            else:
                raise AssertionError("false success")
        assert not public.exists() and private.read_bytes() == data
        if suffix == ".png":
            # A short file sorted before the good one must not delay rescue.
            for length in (8, 9, 10, 11):
                short = private.with_name(f"Photo-bad-{length}.png")
                short.write_bytes(png[:length])
                assert not camera.whole(short)
        os.utime(private.parent, (1, 1))
        assert camera.remove_leftovers() == [public.name] and public.read_bytes() == data
        public.unlink()
    partial = directory / "Photo-broken.png"
    partial.write_bytes(png[:-1])
    assert not camera.whole(partial)
    partial.unlink()

    def stage_with(**files):
        stage = camera.staging(".burst-", directory)
        for kind, data in files.items():
            (Path(stage.name) / f"Photo-same.{kind}").write_bytes(data)
        return stage

    # Another picture has the name: both stay, and the RAW file goes along with its own.
    old = directory / "Photo-same.jpg"
    old.write_bytes(b"older")
    raw, new = camera.clear(stage_with(jpg=picture, dng=b"new RAW"))
    assert raw.stem == new.stem != old.stem and raw.read_bytes() == b"new RAW"
    assert new.read_bytes() == picture and old.read_bytes() == b"older" and len(list(directory.iterdir())) == 4
    # The same file is there already: nothing twice.
    stage = stage_with()
    os.link(new, Path(stage.name) / new.name)
    assert not camera.clear(stage) and not Path(stage.name).exists()
    for path in (old, new, raw):
        path.unlink()
    # Nothing can be saved now: the only copy outlives the program, for the next start.
    stage = stage_with(jpg=picture)
    held = Path(stage.name) / "Photo-same.jpg"
    # The class, not an instance: that one would keep the stage alive through its traceback.
    with patch.object(camera.os, "link", side_effect=OSError), patch.object(camera.os, "rename", side_effect=OSError):
        assert not camera.clear(stage)
    del stage
    gc.collect()
    assert held.read_bytes() == picture
    # Nor is one deleted that cannot be read now.
    os.utime(held.parent, (1, 1))
    with patch.object(Path, "open", side_effect=OSError(5, "read error")):
        assert not camera.remove_leftovers()
    assert held.exists() and camera.remove_leftovers() == [old.name]
    assert old.read_bytes() == picture and not held.parent.exists()
    old.unlink()
    (directory / ".burst-old" / "Photo-0.jpg").write_bytes(picture)
    (directory / ".burst-old" / "Photo-0.dng").write_bytes(b"dng")
    (directory / ".burst-old" / "Photo-9.jpg").write_bytes(picture[:-2])
    (directory / ".burst-old" / "still.jpg").write_bytes(picture)
    (directory / ".burst-archive").mkdir()  # somebody else's
    (directory / ".burst-new").mkdir()
    (directory / ".Video-old.partial").touch()
    (directory / ".Video-kept.partial").write_bytes(b"x")
    (directory / "Photo-1.jpg").write_bytes(b"x")
    (directory / "Photo-2.jpg").write_bytes(b"x")
    for name in (".burst-old", ".burst-archive", ".Video-old.partial", ".Video-kept.partial", "Photo-1.jpg"):
        os.utime(directory / name, (1, 1))
    a = App(root)
    w = a.w
    wait(lambda: not (directory / ".burst-old").exists(), "leftovers stay")
    assert (directory / "Photo-0.jpg").read_bytes() == picture
    wait(lambda: w.saved.get_text() == "Recovered Photo-0.jpg", "recovery is not reported")
    for name in ("Photo-0.jpg", "Photo-0.dng"):
        (directory / name).unlink()
    w._load_last()
    assert {p.name for p in directory.iterdir()} == {".burst-new", ".burst-archive", ".Video-kept.partial",
                                                     "Photo-1.jpg", "Photo-2.jpg"}
    assert w.last_item.name == "Photo-2.jpg"
    # The latest of ours by its name, whatever was copied here or touched since; one that is gone hides no other.
    ours = [directory / name for name in ("Video-20261226-101010-000001.mp4", "Photo-20261226-101009-000001.jpg",
                                          "Photo-20261226-111111-000001.jpg")]
    for path in ours[:2]:
        path.write_bytes(b"x")
        os.utime(path, (1, 1))
    ours[2].symlink_to("gone")
    w._load_last()
    assert w.last_item == ours[0], w.last_item
    for path in ours:
        path.unlink()
    w._load_last()
    assert w.last_item.name == "Photo-2.jpg"
    w.last_item.unlink()
    w.gallery.emit("clicked")
    assert "Couldn’t open" in w.saved.get_text() and w.last_item.name == "Photo-1.jpg"
    w.last_item.unlink()
    w.gallery.emit("clicked")
    assert w.last_item is None and not w.gallery.get_sensitive()
    w.timer_choice.set_selected(1)
    with patch.object(camera, "free_space", return_value=1):
        a.shoot()
    assert not w.countdown and "storage" in w.saved.get_text()
    w.timer_choice.set_selected(0)
    # A long exposure keeps the phone awake; the preview after it does not.
    SUSPEND = camera.Gtk.ApplicationInhibitFlags.SUSPEND
    a.mode("night")
    w.tripod.set_active(True)
    a.shoot()
    a.done()
    assert a.inhibits[-2] & SUSPEND and not a.inhibits[-1] & SUSPEND, a.inhibits
    assert w.gallery.get_sensitive()
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    assert not w.gallery.get_sensitive()
    pump(1)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    assert w.gallery.get_sensitive()
    a.close()


def unseen_video(root):
    """The viewfinder dies while its recording runs: that file is kept, the next one goes on."""
    a = App(root)
    w = a.w
    if not w.view.gpu:  # the CPU path never starts again by itself
        a.close()
        return
    a.mode("video")
    with patch.object(camera.CameraView, "_gpu_frame", lambda *_: None):
        a.shoot()
        wait_long(lambda: w.state == "starting" and w.view.written, "nothing recorded", 5)
        first = w.video_path
        wait_long(lambda: w.video_path not in (None, first) and w.state == "running",
                  "did not record on", 20)
    assert not w.view.gpu and not w.view.live
    kept, = a.files("*.mp4")
    assert probe(kept)["duration"] > 3
    pump(1)
    a.shoot()
    wait_long(lambda: w.video_path is None, "finalise", 20)
    a.ready()
    assert len(a.files("*.mp4")) == 2 and not a.files(".*")
    a.close()


def locked_fallback(root):
    """The phone is locked while a failed viewfinder is being replaced: no camera until unlocked."""
    a = App(root)
    w = a.w
    w.view._fall_back("test")
    assert w.view.retry and w.state == "stopping"
    w._hide("locked", True)
    wait(lambda: w.state == "stopped", "stop")
    pump(.5)
    assert w.view.pipeline is None and w.state == "stopped"
    w._hide("locked", False)
    a.ready()
    # Hide and return within the asynchronous stop of a recording.
    # Reject the full-width mode, then fail the microphone instead.
    a.mode("video")
    w.video_modes["rear"]["1080p30"] = (2400, 1352)
    w.quality_buttons["1080p30"].emit("clicked")
    play = w.view._play
    for microphone in (False, True):
        attempts = []

        def intercept(pipeline, generation):
            if pipeline.get_by_name("recording") is None:
                return play(pipeline, generation)
            GLib.idle_add(cancel_recording, generation)

        def cancel_recording(generation):
            attempts.append((w.video_wide, generation))
            if microphone:
                w.view.deaf = True
                w.view.stop()
            else:
                w.view._fall_back("rejected size")
                assert w.view.retry
            w._hide("locked", True)
            w._hide("locked", False)
            return GLib.SOURCE_REMOVE

        with patch.object(w.view, "_play", intercept):
            a.shoot()
            wait_long(lambda: attempts and w.state == "running" and w.video_path is None,
                      "expected only a preview after unlock", 15)
            assert len(attempts) == 1 and attempts[0][0] and not a.files("*.mp4")
            assert "1080p30" in w.video_modes["rear"]
    a.close()


def motion_flip(root):
    """Motion has nothing of the other camera, and waits for a picture that comes late."""
    a = App(root)
    w = a.w
    a.format("quick")
    w.motion.set_active(True)
    wait(lambda: len(w.moments) > 3, "no motion frames")
    w.flip.emit("clicked")
    flipped = time.monotonic()
    wait(lambda: w.front and w.state == "running", "flip")
    assert all(when > flipped for when, *_rest in w.moments), "frames of the other camera"
    w.flip.emit("clicked")
    wait(lambda: not w.front, "flip")
    a.ready()
    a.format("quick")
    pump(1.5)
    grab = w.view.grab
    w.view.grab = lambda callback: GLib.timeout_add(1500, lambda: grab(callback))
    a.shoot()
    a.done()
    w.view.grab = grab
    assert len(a.files("*.MP.jpg")) == 1, (a.files(), w.saved.get_text())
    # The helper's end is noticed before its last line has been read.
    a.format("burst")
    read, late = w._read_shot, []
    w._read_shot = lambda *what: late.append(what)
    publish = w._publish
    w._publish = lambda *what, **more: (publish(*what, **more), read(*late.pop()))
    a.shoot()
    a.done()
    del w._read_shot, w._publish
    assert len(a.files("*.MP.jpg")) == 2, (a.files(), w.saved.get_text())
    w.motion.set_active(False)
    a.close()


def portrait_blur(root):
    """A portrait keeps the blur of its shutter."""
    a = App(root)
    w = a.w
    (a.root / "merge-slow").touch()
    a.mode("portrait")
    w.blur.set_value(.35)
    a.shoot()
    wait(lambda: w.background and w.state == "running", "no preview")
    w.blur.set_value(.9)
    a.done()
    assert [line for line in a.runs() if line.startswith("portrait")] == ["portrait --strength 0.35"], a.runs()
    a.close()


def zoom_flip(root):
    """A double tap and a camera switch right after it."""
    a = App(root)
    w = a.w
    middle = w.picture.get_width() / 2, w.picture.get_height() / 2
    w._focus_tap(None, 2, *middle)
    wait(lambda: w.zoom > 1, "no zoom")
    w.flip.emit("clicked")
    wait(lambda: w.front, "flip")
    a.ready()
    pump(.7)
    assert w.zoom == 1, w.zoom
    a.close()


def lost_video(root):
    """The storage takes the recording away."""
    a = App(root)
    w = a.w
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(1)
    w.video_path.unlink()
    with patch.object(Path, "exists", lambda path: True):  # gone just after a look
        a.shoot()
        wait_long(lambda: w.video_path is None, "finalise", 20)
        a.ready()
    assert "lost" in w.saved.get_text() and w.toggle.get_sensitive()
    assert w.mode.get_sensitive(), w.saved.get_text()
    a.close()


def log_limits(root):
    """The log knows no directory, and neither a hanging disk nor long text makes it grow."""
    log = camera.SessionLog()
    pictures = camera.photo_directory()
    log.open(Path(root) / "log")
    for text in (f"Saved to {pictures}/a.jpg", f"[Errno 13] no: '{Path.home()}/x/b.jpg'",
                 "File \"/usr/libexec/c.py\", line 3", "file:///run/media/someone/d.jpg 30/1 fps",
                 f"in {Path.home()}"):
        log.event("text", text=text)
    log.finish()
    lines = [json.loads(line)["text"] for line in log.path.read_text().splitlines()]
    assert lines == ["Saved to a.jpg", "[Errno 13] no: 'b.jpg'", 'File "c.py", line 3',
                     "file:d.jpg 30/1 fps", "in "], lines
    with patch.object(camera, "SESSION_BYTES", 1000):
        log.open(Path(root) / "log")
        for _ in range(100):
            log.event("text", text="ž" * 30)
        log.finish()
    assert 800 < log.path.stat().st_size <= 1000
    with patch.object(camera.SessionLog, "_write", lambda self: None):
        log.open(Path(root) / "log")
        for _ in range(3 * camera.LOG_WAITING):
            log.event("text")
    assert log.waiting.qsize() == camera.LOG_WAITING and log.dropped == 2 * camera.LOG_WAITING
    # The trace a camera still writes stays, and no other.
    for number, camera_ in enumerate(("355", "363", "363", "363", "363")):
        with (log.path.parent / f"3a-imx{camera_}-{number}.csv").open("wb") as stream:
            stream.truncate(25 * camera.MB)
        os.utime(stream.name, (number + 1, number + 1))
    log._prune()
    assert sorted(p.name for p in log.path.parent.glob("*.csv")) == ["3a-imx355-0.csv", "3a-imx363-4.csv"]
    # The panorama's logs count too, all but the one being written.
    for number in range(4):
        with (log.path.parent / f"sweep-{number}.jsonl").open("wb") as stream:
            stream.truncate(25 * camera.MB)
        os.utime(stream.name, (number + 1, number + 1))
    log._prune()
    assert sorted(p.name for p in log.path.parent.glob("sweep-*")) == ["sweep-3.jsonl"]


def killed(root):
    """What was recorded up to a crash plays, sound and pause included, and gets its name."""
    a = App(root)
    w = a.w
    w.audio = w.audio.replace("pulsesrc", "audiotestsrc is-live=true")
    w.video_format = "mic"
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(2.5)
    w._pause(None)
    pump(1)
    os.utime(w.video_path, (1e9, 1e9))  # a long pause; meanwhile another window opens
    assert camera.remove_leftovers() == [] and w.video_path.exists()
    w._pause(None)
    pump(3.5)
    recorded = w._recorded()
    # A copy of the file as it is on the disk now is what a killed app leaves.
    copy = w.video_path.with_name(".Video-killed.partial")
    copy.write_bytes(w.video_path.read_bytes())
    os.utime(copy, (1e9, 1e9))
    broken = copy.with_name(".Video-broken.partial")
    broken.write_bytes(copy.read_bytes()[:200000].replace(b"moov", b"xxxx"))
    os.utime(broken, (1e9, 1e9))
    cut = copy.with_name(".Video-cut.partial")
    cut.write_bytes(copy.read_bytes()[:copy.read_bytes().index(b"moov") + 60])
    os.utime(cut, (1e9, 1e9))
    name, = camera.remove_leftovers()
    assert name.startswith("Video-2001") and not copy.exists() and broken.exists() and cut.exists()
    video = probe(copy.with_name(name))
    print("recorded", recorded, "recovered", video["duration"])
    assert video["audio"] == 1 and recorded - 2.5 < video["duration"] < recorded + .1, (recorded, video)
    # Its name says when it began and what it is, whatever the clock said last. One that got its
    # name before the crash gets no second one.
    stem = "Timelapse-20020102-235959-111111"
    late, whole = copy.with_name(f".Video-{stem}-abc_1.partial"), copy.with_name(stem + ".mp4")
    copy.with_name(name).rename(late)
    os.utime(late, (1e9, 1e9))
    assert camera.remove_leftovers() == [stem + ".mp4"] and whole.exists() and not late.exists()
    os.link(whole, late)
    assert camera.remove_leftovers() == [stem + ".mp4"] and not late.exists()
    assert [p.name for p in a.files("*.mp4")] == [stem + ".mp4"]
    begun = w.video_path.name
    a.shoot()
    wait_long(lambda: w.video_path is None, "did not finalise", 20)
    a.ready()
    # The finished file is an ordinary one: a single index, no fragments.
    path, = a.files("Video-*.mp4")
    assert begun.startswith(".Video-" + path.stem), (begun, path)
    kinds, at, data = [], 0, path.read_bytes()
    while at < len(data):
        size, kind = struct.unpack(">I4s", data[at:at + 8])
        size = struct.unpack(">Q", data[at + 8:at + 16])[0] if size == 1 else size
        kinds.append(kind)
        at += size
    assert kinds.count(b"moov") == 1 and b"moof" not in kinds and at == len(data), kinds
    a.close()


def released(root):
    """The viewfinder of a quick video fails: let go before, it ends; held on, it goes on."""
    a = App(root)
    w = a.w
    hold = type("Hold", (), {"set_state": lambda *_: None})()
    for held in (False, True):
        w._quick_begin(hold, 100, 30)
        wait(lambda: w.video_path and w.state == "running", "no recording")
        first = w.video_path
        pump(.3)
        if not held:
            w._quick_end()
        assert w.video_path == first
        w._video_unseen(False)
        if held:
            wait_long(lambda: w.video_path not in (None, first) and w.state == "running",
                      "did not record on", 20)
            assert w._held_shutter()
            pump(1.2)
            w._quick_end()
        wait_long(lambda: w.video_path is None, "no stop", 20)
        a.ready()
        pump(.5)
        assert w.video_path is None and not w.quick and w.state == "running"
    assert len(a.files("*.mp4")) == 3 and not a.files(".*")
    a.close()


def closed_late(root):
    """The photo is ready, but Close is handled first."""
    a = App(root)
    a.shoot()
    wait(lambda: a.w.shot, "no helper")
    while not a.files(".burst-*/Photo-*.jpg"):
        time.sleep(.01)
    a.w.close()
    a.close()
    assert len(a.files("*.jpg")) == 1 and not a.files(".*"), a.files()


def closed_writing(root):
    """Closed while a photo without early preview is written, and opened again before it has left."""
    a = App(root)
    w, disk, publish = a.w, threading.Event(), camera.publish
    with patch.object(camera, "EARLY_PREVIEW", False), \
            patch.object(camera, "publish", lambda *what: (disk.wait(20), publish(*what))):
        a.shoot()
        wait(lambda: w.assembling, "not being written")
        assert w.shot is not None and w.job["released"]
        w.close()
        w.reopen()
        wait(lambda: w.state == "running" and w.capture.get_sensitive(), "no preview")
        assert w.background and not a.files("*.jpg")
        disk.set()
        a.done()
    assert len(a.files("*.jpg")) == 1
    a.shoot()
    a.done()
    assert len(a.files("*.jpg")) == 2 and not a.files(".*") and w.state == "running", a.files()
    a.close()


def closed_busy(root):
    """Closing waits for a helper that still computes, however long it takes."""
    a = App(root)
    (a.root / "merge-busy").touch()
    a.shoot()
    wait(lambda: a.w.background and a.w.state == "running", "no preview")
    with patch.object(camera, "CLOSE_LIMIT", 1):
        a.w.close()
        a.close()
    assert len(a.files("*.jpg")) == 1 and not a.files(".*"), a.files()


def raw_fail(root):
    """The RAW file fails after the JPEG is there."""
    a = App(root)
    (a.root / "raw-fail").touch()
    a.w._choose_format("raw")
    a.shoot()
    a.done()
    assert len(a.files("*")) == 1 and "Couldn’t save the RAW file" in a.w.saved.get_text(), a.files()
    a.close()


def short_video(root):
    """Paused and stopped within the first second: short, but it plays, so it stays."""
    a = App(root)
    w = a.w
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(.6)
    w._pause(None)
    pump(.3)
    assert w._recorded() < 1
    a.shoot()
    wait_long(lambda: w.video_path is None, "did not finalise", 20)
    a.ready()
    path, = a.files("*.mp4")
    assert 0 < probe(path)["duration"] < 1
    a.close()


def on_disk(root):
    """A name is only given to a file that is whole and on the disk, and the viewfinder does not wait for that."""
    a = App(root)
    w = a.w
    synced, early, link, fsync = set(), [], os.link, os.fsync

    def note(fd):
        assert threading.current_thread() is not threading.main_thread(), "the viewfinder waits for the disk"
        fsync(fd)
        synced.add((os.fstat(fd).st_ino, os.fstat(fd).st_size))

    def named(path, public):
        status = os.stat(path)
        if (status.st_ino, status.st_size) not in synced:
            early.append(public)
        link(path, public)

    with patch.object(camera.os, "fsync", note), patch.object(camera.os, "link", named):
        for key in ("burst", "raw"):
            a.format(key)
            a.shoot()
            a.done()
        for mode, files in (("portrait", 2), ("night", 1)):
            before = len(a.files())
            a.mode(mode)
            a.shoot()
            a.done()
            assert len(a.files()) == before + files
        a.mode("camera")
        a.format("burst")
        w.motion.set_active(True)
        pump(2)
        a.shoot()
        a.done()
        w.top_box.get_first_child().emit("clicked")
        wait(lambda: "-TOP-" in w.saved.get_text(), "the moment is not saved")
        a.mode("video")
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        pump(1.2)
        w._snapshot(None)
        wait(lambda: not w.snapping, "no photo")
        a.shoot()
        a.done()
        a.mode("camera")
        a.format("quick")
        w.motion.set_active(False)
        a.shoot()
        a.done()
        assert not early and w.saved.get_text().startswith("Saved "), (early, w.saved.get_text())
        names = [path.name for path in a.files()]
        assert len(names) == 11 and not any(name.startswith(".") for name in names), names
        # Interrupted while it is encoded: nobody sees half a picture.
        seen = []

        def interrupted(name):
            Path(name).write_bytes(b"half")
            seen.extend(path.name for path in a.files("Photo-*"))
            return False
        w._encode(w._save, SimpleNamespace(save_to_png=interrupted))
        wait(lambda: "Couldn’t" in w.saved.get_text(), "a failure is not reported")
        assert seen and seen == [name for name in names if name.startswith("Photo-")]
        with patch.object(camera, "turned_jpeg", side_effect=GLib.Error("broken")):
            w.saved.set_text("")
            w._save_moment(None, a.directory / "Photo-bad.jpg", (0, b""), 1)
            wait(lambda: "Couldn’t" in w.saved.get_text(), "a failure is not reported")
        assert [path.name for path in a.files()] == names
    a.close()


def snap_stop(root):
    """A photo while recording, and Stop right behind it."""
    a = App(root)
    w = a.w
    a.mode("video")
    for count in (1, 2, 3):
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        pump(1.2)
        w._snapshot(None)
        a.shoot()
        wait_long(lambda: w.video_path is None and not w.snapping, "did not finalise", 20)
        a.ready()
        assert len(a.files("*.jpg")) == count, w.saved.get_text()
    a.close()


def buffers(root):
    """A photo while recording gives the camera its buffer back. It has four, and 60 fps loses
    frames with three."""
    Gst.init(None)
    view = camera.CameraView(lambda *_: None, lambda *_: None)
    view.start("appsrc name=sensor format=time caps=video/x-raw,format=NV12,width=64,height=64,"
               "framerate=60/1 ! tee name=camera camera. ! queue ! valve drop=true ! "
               "appsink name=viewfinder async=false " + camera.RECORD_STILL +
               "camera. ! queue ! valve drop=true ! filesink name=recording async=false",
               Path(root) / "x")
    pool = Gst.BufferPool()
    config = pool.get_config()
    Gst.BufferPool.config_set_params(config, None, 6144, 4, 4)
    pool.set_config(config)
    pool.set_active(True)
    at_once = Gst.BufferPoolAcquireParams()
    at_once.flags = Gst.BufferPoolAcquireFlags.DONTWAIT
    photos = []
    view.grab(photos.append)
    for number in range(30):
        buffer = pool.acquire_buffer(at_once)[1]
        if buffer is not None:
            buffer.pts = number * Gst.SECOND // 60
            view.pipeline.get_by_name("sensor").emit("push-buffer", buffer)
        del buffer
        pump(.02)
    kept = []
    while (buffer := pool.acquire_buffer(at_once)[1]) is not None:
        kept.append(buffer)
    assert len(photos) == 1 and photos[0].get_buffer().get_size() == 6144, photos
    assert len(kept) == 4, f"{4 - len(kept)} of the camera's buffers are kept"
    kept.clear()
    view.stop()
    pump(.5)


def hand_over(root):
    """The photo starts from the viewfinder's lens and exposure, and waits for the lens, not long."""
    a = App(root)
    w = a.w
    w.motion.set_active(False)
    events = []
    tells = {"af-state": 2, "lens-position": 1.236, "exposure-time": 20000, "analogue-gain": 8.0,
             "digital-gain": 1.5}

    def photo(pause=1.1):
        """What the helper was told, and how long it took from the press to its start."""
        pump(pause)
        before, pressed = len(a.runs()), time.monotonic()
        a.shoot()
        wait(lambda: len(a.runs()) > before, "no photo")
        took = time.monotonic() - pressed
        a.done()
        return a.runs()[before], took

    def later(seconds, **values):
        GLib.timeout_add(int(seconds * 1000), lambda: tells.update(
            {name.replace("_", "-"): value for name, value in values.items()}))

    light = "--exposure 20000 12.00"
    with patch.object(w.view, "sensor_value", tells.get), patch.object(camera, "SEARCH_LIMIT", 2), \
            patch.object(camera.diag, "event", lambda name, **what: events.append((name, what))):
        told, quick = photo()
        assert f"--lens 1.236 {light}" in told and "--face" not in told, told
        w.hold.set_active(True)
        assert f"--lens 1.236 --focus-locked {light}" in (told := photo()[0]), told
        w.hold.set_active(False)
        events.clear()
        assert "--focus-locked" not in photo()[0]
        names = [name for name, _what in events]
        assert names.index("hand-over") < names.index("camera-free") < names.index("preview-back")
        assert dict(events)["preview-back"]["ms"] > dict(events)["camera-free"]["ms"] > 0
        # The state is ahead of the lens: "focused" on the very first look, one step still to go.
        pump(1.1)
        tells["lens-position"] = 1.1
        later(.03, lens_position=1.236)
        assert "--lens 1.236" in (told := photo(0)[0]), told
        # At once after a photo the preview knows nothing yet: that photo's lens and exposure go on.
        # Not after a pause or with another choice, and the lens not from before a turn of the phone
        # or where no gyro tells.
        unchanged = lambda: None
        for change, back, lens, exposure in (
                (unchanged, unchanged, True, True),
                (lambda: pump(1.1), unchanged, False, False),
                (lambda: w.zoom_scale.set_value(2), lambda: w.zoom_scale.set_value(1), False, False),
                (lambda: w.exposure.set_value(3), lambda: w.exposure.set_value(0), False, False),
                (lambda: w.mode.set_selected(w.mode_keys.index("raw")),
                 lambda: w.mode.set_selected(w.mode_keys.index("burst")), False, False),
                (lambda: w._held("left-up"), lambda: w._held("normal"), False, False),
                ("imu-turn", None, False, True), ("imu-fail", None, False, True)):
            tells.update({"af-state": 2, "lens-position": 1.236, "exposure-time": 20000})
            if back is None:
                (a.root / change).touch()
            photo()
            assert w.stillness is not None
            tells.update({"af-state": 0, "lens-position": 9.0, "exposure-time": 9999})
            if back is not None:
                change()
            told, _took = photo(0)
            assert ("--lens 1.236" in told, light in told) == (lens, exposure), (change, told)
            assert lens or "--lens" not in told, told
            if back is None:
                (a.root / change).unlink()
            else:
                back()
        wait_long(lambda: w.stillness is None, "the gyro is read for ever", 12)
        tells["exposure-time"] = 20000
        # The picture is that of the press, whatever moves while the lens is waited for.
        tells["af-state"] = 1
        w.zoom_scale.set_value(2)
        pump(1.1)
        turns = []
        with patch.object(camera, "set_orientation", lambda _path, turn: turns.append(turn)):
            a.shoot()
            w.zoom_slider.set_value(math.log(3))
            w._zoom_to(1)
            w._held("left-up")
            pump(.7)
            assert w.zoom == 2 and abs(w.zoom_slider.get_value() - math.log(2)) < .01 and w.motion_wait
            a.done()
        assert "--zoom 2.00" in a.runs()[-1] and turns == [90], (a.runs()[-1], turns)
        w._held("normal")
        w.zoom_scale.set_value(1)
        # Its own search: the lens of a look after the one that says "found", or none after a while.
        tells["af-state"] = 1
        later(1.5, af_state=2)
        later(1.55, lens_position=2.5)
        told, took = photo()
        assert "--lens 2.500" in told and took < quick + 1, (told, took, quick)  # no lens is at 2.5 before the wait
        tells["af-state"] = 1
        told, took = photo()
        assert "--lens" not in told and light in told and quick + 1.8 < took < quick + 2.6, (told, took)
        # After a tap the old "found" does not count.
        for found in (True, False):
            tells["af-state"] = 2
            w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
            later(.2, af_state=1)
            if found:
                later(1.4, af_state=2, lens_position=4.0)
            told, took = photo(0)
            assert ("--lens 4.000" in told) == found and "--focus-window" in told, told
            assert quick + (1.2 if found else 1.8) < took < quick + (1.9 if found else 2.6), took
            w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
            wait(lambda: not w.seeking, "the search never ends")
        # The camera stops while it waits: no photo, and the shutter works again.
        before = len(a.runs())
        a.shoot()
        assert w.motion_wait
        w.view.stop()
        wait(lambda: w.state == "stopped", "did not stop")
        assert not w.motion_wait and not w.saving
        w._start()
        a.ready()
        assert len(a.runs()) == before
        tells["af-state"] = 3  # nothing found: the lens stays where it is, as in the viewfinder
        a.mode("night")
        w.has_faces = False
        w._stop_faces()
        pump(1.1)
        faces = [(-4, 10, 300, 320), (5, 6, 0, 9)] + [(1, 2, 30, 40)] * 9
        w.face_rects, w.faces_at = faces, time.monotonic() - 2  # the detector hangs
        assert "--face" not in (told := photo(0)[0]), told
        pump(1.1)
        w.face_rects, w.faces_at = faces, time.monotonic()
        told, _took = photo(0)
        assert "--night --face 0 10 300 320 --face 1 2" in told and f"--lens 4.000 {light}" in told, told
        assert told.count("--face ") == 9, told
        a.mode("camera")
        # A lens nobody has moved, a missing gain, an old helper: as before.
        # Nor is there a wait whose end would be of no use.
        w.face_rects = []
        for state in (2, 1):
            tells.update({"lens-position": 0.0, "digital-gain": 0.0, "af-state": state})
            told, took = photo()
            assert "--lens" not in told and "--exposure" not in told and took < quick + .5, (told, took)
            tells.update({"lens-position": 1.5, "digital-gain": 1.0})
            with patch.object(w, "shot_flags", w.shot_flags - {"--lens", "--exposure"}):
                told, took = photo()
            assert "--lens" not in told and "--exposure" not in told and took < quick + .5, (told, took)
        tells["af-state"] = 1
        w.selector.set_selected(1)
        wait(lambda: w.front and w.state == "running", "no front camera")
        a.ready()
        told, took = photo()
        assert "--front" in told and "--exposure 20000 8.00" in told and "--lens" not in told, told
        assert took < quick + .5, took
        tells.clear()
        assert "--exposure" not in photo()[0]
    a.close()


REAL_TAKE_RAW = camera.CameraView.take_raw


def raw_frames(taken, there=lambda: True):
    """CameraView.take_raw() with a ring that has frames as long as there() says so."""
    def take_raw(view, count, to=None):
        if not view.ring or not there():
            return None
        if to is not None:
            for _ in range(count):
                to.send(b"frame")
            taken.append(count)
            return True
        ours, theirs = camera.socket.socketpair(camera.socket.AF_UNIX, camera.socket.SOCK_SEQPACKET)
        for _ in range(count):
            ours.send(b"frame")
        ours.close()
        taken.append(count)
        return theirs

    return take_raw


def ring(root):
    """Photos of the frames of the viewfinder: it never stops, and the shutter is free at once."""
    taken = []
    taken_from = True
    tells = {"analogue-gain": 4.0, "digital-gain": 1.5}
    with patch.object(camera, "raw_ring", lambda: True), \
            patch.object(camera.CameraView, "take_raw", raw_frames(taken, lambda: taken_from)):
        a = App(root, flags=fakes.RING_FLAGS)
        w = a.w
        assert w.has_ring and w.view.ring == camera.RING
        w.motion.set_active(False)
        starts, states = w.view.generation, []
        w.status.connect("notify::label", lambda label, _what: states.append(label.get_text()))

        def press(pause=.3):
            began = time.monotonic()
            a.shoot()
            wait(lambda: not w.saving and w.capture.get_sensitive(), "the shutter stays off")
            pump(pause)
            return time.monotonic() - began - pause

        with patch.object(w.view, "sensor_value", tells.get):
            # Ten in a row, faster than they are merged
            (a.root / "merge-slow").touch()
            took = [press(.1) for _ in range(10)]
            assert max(took) < .3 and len(w.background) == 10 and w.state == "running", took
            a.done()
            (a.root / "merge-slow").unlink()
            assert len(a.files("*.jpg")) == 10 and taken == [9] * 10 and a.runs().count("ring 9") == 10
            assert w.view.generation == starts and not states, "the viewfinder stopped"
            assert not a.files(".*") and "--flash" not in a.runs()[0], a.runs()[0]
            # Metered by the faces of the viewfinder, not by those of a while ago
            w.has_faces = False
            w._stop_faces()
            for ago, told in (-9, True), (2, False):
                w.face_rects, w.faces_at = [(5, 6, 300, 320)], time.monotonic() - ago
                press()
                a.done()
                assert ("--face 5 6 300 320" in [run for run in a.runs() if run.startswith("shot")][-1]) == told, a.runs()[-1]
            w.face_rects = []
            # A finger: down and up are told apart. A key has no finger.
            now = time.monotonic_ns()
            w.finger, w.lifted = now - 90_000_000, now
            press()
            w.lifted = now - 10**9
            press()
            told = [list(map(int, run.split()[-2:])) for run in a.runs() if run.startswith("shot")][-2:]
            assert told[0][0] == now - 90_000_000 < told[0][1] and told[1][0] == told[1][1], told
            # More frames for a crop, and what a photo takes itself
            for zoom, count in ((1.1, 9), (1.2, 12), (3, 13)):
                w.zoom_scale.set_value(zoom)
                press()
                assert taken[-1] == count, (zoom, taken)
            w.zoom_scale.set_value(1)
            a.done()
            before = len(taken)
            w.flash_choice.set_selected(1)
            press()
            assert len(taken) == before + 1  # bright enough
            a.done()
            a.mode("night")
            a.shoot()
            wait_long(lambda: w.capture.get_sensitive() and w.state == "running" and not w.background, "night", 20)
            assert len(taken) == before + 1 and w.view.generation > starts
            # RAW and Portrait keep their own ways after it
            a.mode("camera")
            a.format("raw")
            press()
            a.mode("portrait")
            press()
            a.done()
            assert len(taken) == before + 3 and len(a.files("*.dng")) == 1 and len(a.files("*-PORTRAIT.jpg")) == 1
            # Motion: the moments after the press come while the photo is made
            a.mode("camera")
            a.format("burst")
            w.motion.set_active(True)
            pump(2)
            assert press() < .3
            a.done()
            assert len(taken) == before + 4
            movies = a.files("*.MP.jpg")
            assert len(movies) == 1, a.files()
            w.motion.set_active(False)
            # The new photo counts, two merge at a time, the others only keep their frames
            plain = {"night": False, "mode": "burst", "zoom": 1}
            grows = lambda job, peak=None: peak or camera.capture_peak(job["mode"], job["zoom"])
            merge, keep = (camera.capture_peak("burst", 1) - camera.waiting_peak(1)) / camera.MB, camera.waiting_peak(1) / camera.MB
            spare = camera.CAPTURE_SPARE / camera.MB
            with patch.object(camera, "still_growing", grows):
                for others, wanted in ([], merge + keep), ([plain], 2 * (merge + keep)), ([plain] * 5, 2 * merge + 6 * keep), \
                        ([plain | {"released": True}] * 5, 2 * merge + 3 * keep), \
                        ([plain | {"mode": "night", "night": True}], camera.capture_peak("night", 1) / camera.MB + merge + keep):
                    with patch.object(w, "background", others):
                        for more, fits in (1, True), (-1, False):
                            with patch.object(camera, "memory_available", lambda: (wanted + spare + more) * camera.MB):
                                assert bool(w._refusal("burst")) != fits, (len(others), wanted)
                # Night Sight at 1.2x keeps its frames, if there is room; at 3x they are small
                kept = [plain | {"mode": "night", "night": True, "zoom": 1.2}]
                night = camera.capture_peak("night", 1) / camera.MB
                with patch.object(w, "zoom", 1.2), patch.object(camera, "memory_available", lambda: (night + merge + keep + spare + 1) * camera.MB):
                    assert not w._refusal("night") and not w._refusal("burst")
                    with patch.object(w, "background", kept):
                        assert w._refusal("burst")
                    with patch.object(w, "background", [kept[0] | {"zoom": 3}]):
                        assert not w._refusal("burst")
            # Nothing in the ring: the old way
            count = len(a.files("*.jpg"))
            taken_from = False
            generation = w.view.generation
            a.shoot()
            a.done()
            assert len(a.files("*.jpg")) == count + 1 and "--ring" not in a.runs()[-1] and w.view.generation > generation
            # and not behind the lock, where a photo of its own would begin
            begun = a.runs()
            a.shoot()
            assert w.handing
            w._hide("locked", True)
            wait(lambda: w.state == "stopped" and not w.saving, "stuck")
            pump(.3)
            assert a.runs() == begun and w.saved.get_text() == camera.UNSEEN
            w._hide("locked", False)
            a.ready()
            # The photo fails: a new one. The second time the ring is not asked again
            taken_from = True
            (a.root / "ring-fail").touch()
            before = len(taken)
            for failures in 1, 2:
                press(0)
                wait(lambda: w.ring_failures == failures, "the failure went unseen")
                a.done()
                assert w.has_ring == (failures == 1)
                assert len(a.files("*.jpg")) == count + 1 + failures and "--ring" not in a.runs()[-1], a.runs()[-3:]
            a.shoot()
            a.done()
            assert len(taken) == before + 2 and len(a.files("*.jpg")) == count + 4 and not a.files(".*")
        a.close()


def ring_flash(root):
    """The flash in the running viewfinder: one search, exposure held, frames, light out whatever comes."""
    taken, sets = [], []
    tells = {"analogue-gain": 8.0, "digital-gain": 1.0, "exposure-time": 33000, "af-state": 2,
             "colour-temperature": 3000, "lens-position": 3.0}

    def controls(view, name, value):
        sets.append((name, value))
        if (name, value) == ("af-trigger", "start"):  # a search of half a second
            tells["af-state"] = 1
            GLib.timeout_add(tells.get("search", 500), lambda: tells.update({"af-state": 2}))

    with patch.object(camera, "raw_ring", lambda: True), \
            patch.object(camera.CameraView, "take_raw", raw_frames(taken)), \
            patch.object(camera.CameraView, "set_sensor", controls):
        a = App(root, flags=fakes.RING_FLAGS)
        w = a.w
        w.motion.set_active(False)
        generation = w.view.generation

        def lit():
            sets.clear()
            before = len(a.runs())
            a.shoot()
            wait(lambda: "light on" in a.runs()[before:], "no light")
            assert w.saving and w.handing and w.lighting is not None and w.view.generation == generation

        def out(frames):
            wait(lambda: a.runs() and a.runs()[-1].startswith("light off") or f"ring {camera.FLASH_FRAMES}" in a.runs()[-1:], "the light stays on")
            line = [run for run in a.runs() if run.startswith("light off")][-1]
            assert line.endswith(("without", "with")[frames] + " frames"), line
            wait(lambda: {name: value for name, value in sets}.items() >= {
                "ae-enable": "true", "af-mode": "continuous", "torch": "false"}.items() or w.closing, "3A stays held")
            return float(line.split()[3])

        with patch.object(w.view, "sensor_value", tells.get):
            w.flash_choice.set_selected(2)
            w.has_faces = False
            w._stop_faces()
            w.face_rects, w.faces_at = [(5, 6, 300, 320)], time.monotonic() + 9
            lit()
            assert .7 < out(True) < 2.2 and taken == [camera.FLASH_FRAMES]
            wait(lambda: w.capture.get_sensitive() and not w.saving and w.lighting is None, "the shutter stays off")
            a.done()
            assert len(a.files("*.jpg")) == 1 and w.view.generation == generation
            names = [name for name, _value in sets]
            assert ("torch", "true") in sets
            assert names.count("af-trigger") == 1 and sets.index(("ae-enable", "false")) > names.index("af-trigger")
            assert "--face 5 6 300 320 --flash on --ring" in " ".join(run for run in a.runs() if run.startswith("shot"))
            # A search without an end: the light has one
            tells["search"] = 6000
            lit()
            took = out(True)
            assert 1.9 < took < 2.9, (took, w.view.source_step)
            a.done()
            tells["search"] = 500
            # Two in a row: the end of the first photo does not touch the light of the second
            (a.root / "merge-slow").touch()
            lit()
            out(True)
            wait(lambda: not w.saving, "the shutter stays off")
            pump(1.6)
            lit()
            out(True)
            (a.root / "merge-slow").unlink()
            a.done()
            assert len(a.files("*.jpg")) == 4 and w.view.generation == generation and w.ring_failures == 0
            # Auto: long exposure and a dark scene, as stock; else the photo of the press
            w.flash_choice.set_selected(1)
            assert w._flash_wanted("burst")  # a library that does not tell: by the gain
            for ms, scene, flash in ((33, -3, True), (33, -2.8, False), (17, -3, False)):
                tells |= {"exposure-time": ms * 1000, "debug-gcam-scene-brightness": scene}
                assert w._flash_wanted("burst") == flash and not w._flash_wanted("night"), (ms, scene)
            a.shoot()
            a.done()
            assert "--flash" not in [run for run in a.runs() if run.startswith("shot")][-1]
            w.flash_choice.set_selected(2)
            # A saved On choice must not turn a missing option back on.
            with patch.object(w, "shot_flags", w.shot_flags - {"--flash"}):
                assert not w._flash_wanted("burst") and w._ring_count("burst")
            # The padlock keeps the exposure: the photo program does that one alone
            w.view.held = (10000, 1.0, 0, False)
            a.shoot()
            a.done()
            assert "--ring" not in [run for run in a.runs() if run.startswith("shot")][-1]
            w.view.held = None
            # No light: the old way, and the ring stays. It dies in the light: no second one
            for failure in "light-fail", "light-dies":
                count = len(a.files("*.jpg"))
                (a.root / failure).touch()
                a.shoot()
                # Changed after the press but before an unlit failure retries.
                w.flash_choice.set_selected(0)
                wait(lambda: w.lighting is not None or w.shot is not None, "nothing began")
                a.done()
                (a.root / failure).unlink()
                w.flash_choice.set_selected(2)
                again = failure == "light-fail"
                shots = [run for run in a.runs() if run.startswith("shot")][-1 - again:]
                assert "--ring" in shots[0] and (not again or "--ring" not in shots[1] and "--flash on" in shots[1]), shots
                assert len(a.files("*.jpg")) == count + again and w.has_ring and w.lighting is None and w.capture.get_sensitive()
            generation = w.view.generation
            # Hidden: the light goes out at once, and the camera with it
            count = len(a.files("*.jpg"))
            lit()
            pump(.4)
            w._hide("test", True)
            assert out(False) < 1 and w.lighting is None
            wait(lambda: w.state == "stopped" and not w.background, "the camera stays on")
            w._hide("test", False)
            wait(lambda: w.state == "running" and w.capture.get_sensitive(), "no camera")
            generation = w.view.generation
            # The camera stops, and the window is closed
            lit()
            w.view.stop()
            assert out(False) < 1
            wait(lambda: w.state == "stopped" and not w.saving and not w.background, "still busy")
            w._start()
            wait(lambda: w.state == "running" and w.capture.get_sensitive(), "no camera")
            generation = w.view.generation
            lit()
            w.close()
            assert out(False) < 1
            assert len(a.files("*.jpg")) == count
        a.close()


def ring_edges(root):
    """What may come between a press, its frames and its photo."""
    taken = []
    with patch.object(camera, "raw_ring", lambda: True), \
            patch.object(camera.CameraView, "take_raw", raw_frames(taken)):
        a = App(root, flags=fakes.RING_FLAGS)
        w = a.w
        w.motion.set_active(False)

        def press():
            a.shoot()
            wait(lambda: not w.saving and w.capture.get_sensitive(), "the shutter stays off")

        with patch.object(w.view, "sensor_value", {"analogue-gain": 4.0, "digital-gain": 1.5}.get):
            # The disk is full only when the photo program starts
            with patch.object(camera, "staging", side_effect=OSError(28, "no space")):
                press()
            assert "Couldn’t start" in w.saved.get_text() and not w.background and not a.files(), w.saved.get_text()
            # A failed photo is taken again only into the viewfinder it is from
            job = {"generation": w.view.generation, "mode": w._selected_mode(), "zoom": 1, "turn": 90, "front": False, "press": w.presses}
            for name, value in (("hidden", True), ("video_path", Path("x.mp4")), ("video_pending", True), ("sweep", {"x": 1}),
                                ("countdown", 1), ("saving", True), ("closing", True)):
                with patch.object(w, name, value):
                    assert w._ring_failed(None, job) is False, name
                w.ring_failures = 0
                w.has_ring, w.view.ring = True, camera.RING
            assert w._ring_failed(None, job | {"generation": job["generation"] - 1}) is False
            assert w._ring_failed(None, job | {"mode": "portrait"}) is False
            w.ring_failures, w.has_ring, w.view.ring = 0, True, camera.RING
            assert w.state == "running" and not w.saving and w.view.generation == job["generation"]
            # The older photo is ready last: thumbnail and Top Shot stay with the later one
            press()
            press()
            older = w.background[0]
            assert older["press"] < w.presses and older["generation"] == w.view.generation
            with patch.object(w, "_capture_burst") as recapture:
                assert not w._ring_failed(None, older)
                recapture.assert_not_called()
            a.done()
            newest = w.last_item
            w._saved_item(newest.with_name("older.jpg"), older)
            assert w.last_item == newest
            # A camera started anew: the moments are those from before
            w.motion.set_active(True)
            pump(1)
            (a.root / "merge-slow").touch()
            press()
            job = w.background[0]
            assert job["frames"] is None
            old = list(w.moments)
            w.view.stop()
            wait(lambda: w.state == "stopped", "did not stop")
            w._start()
            a.ready()
            assert job["frames"] and {f[0] for f in job["frames"]} >= {f[0] for f in old if f[0] > job["shutter"] - camera.MOTION_BEFORE}
            assert max(f[0] for f in job["frames"]) < w.since
            a.done()
            (a.root / "merge-slow").unlink()
            w.motion.set_active(False)
            # Hidden between the press and the frames: the photo is made, the camera stops
            before = len(a.files("*.jpg"))
            a.shoot()
            assert w.handing
            w.hidden = True
            w._park()
            wait(lambda: w.state == "stopped", "the camera runs behind a hidden window")
            wait(lambda: not w.background, "no photo")
            assert len(a.files("*.jpg")) == before + 1 and w.resume
            w.hidden = False
            w._start()
            a.ready()
            # The app has no socket left: the old way
            sensor = Mock()
            with patch.object(w.view, "_element", lambda _name: sensor), \
                    patch.object(camera.socket, "socketpair", side_effect=OSError(24, "Too many open files")):
                assert REAL_TAKE_RAW(w.view, 9) is None
            # Closed right after the press
            before, photos = len(taken), len(a.files("*.jpg"))
            a.shoot()
            assert w.handing and len(taken) == before
            w.close()
            wait(lambda: w.state == "stopped" and not w.background, "did not close")
            assert len(taken) == before + 1 and len(a.files("*.jpg")) == photos + 1 and not a.files(".*")


def padlock(root):
    """It holds the lens and the exposure, through a restart of the camera too."""
    a = App(root)
    w = a.w
    sent = {}
    tells = {"exposure-time": 20000, "analogue-gain": 2.0}
    with patch.object(w.view, "sensor_value", tells.get), \
            patch.object(w.view, "set_sensor", lambda name, value: sent.update({name: value})):
        tap = lambda: w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
        tap()
        w.hold.set_active(True)
        assert sent["af-mode"] == "auto" and sent["ae-enable"] == "false", sent
        says = w.exposure_label.get_text
        assert says() == "Exposure · Locked", says()
        w.exposure.set_value(3)  # a stop brighter: the gain; two darker: the time
        assert sent["exposure-time"] == "20000" and sent["analogue-gain"] == "4.000", sent
        w.exposure.set_value(-6)
        assert sent["exposure-time"] == "10000" and sent["analogue-gain"] == "1.000", sent
        w.exposure.set_value(0)
        sent.clear()
        w.view.stop()
        wait(lambda: w.state == "stopped", "stop")
        w._start()
        a.ready()
        assert sent["ae-enable"] == "false" and sent["exposure-time"] == "20000", sent
        w._focus_tap(None, 1, 60, 200)  # a tap somewhere else lets go
        assert sent["af-mode"] == "continuous" and sent["ae-enable"] == "true", sent
        assert not w.hold.get_active() and w.view.held is None
        assert says() == "Exposure · Auto", says()
        w.exposure.set_value(3)  # the camera still exposes by itself, a stop brighter
        assert "ae-enable" in sent and sent["ae-enable"] == "true" and says() == "Exposure · Auto · +1.00 EV", says()
    a.close()


def sounds(root):
    """The sounds of the stock camera at its places, night hints, a dead microphone."""
    a = App(root)
    w = a.w
    heard = []
    w._feedback = lambda event, hints: hints and heard.append(
        (Path(hints["sound-file"].unpack()).stem, time.monotonic(), event))

    def names():
        result = [name for name, *_ in heard]
        heard.clear()
        return result

    assert w.sounds.get_active() and w.settings.get_popover() is not None
    w.timer_choice.set_selected(1)
    a.shoot()
    wait(lambda: w.saving, "the timer took no photo")
    a.done()
    times = [when for _name, when, _event in heard]
    assert [name for name, *_ in heard] == ["audio-volume-change"] * 2 + [
        "dialog-information", "camera-shutter"], heard
    heard.clear()
    assert all(abs(b - a_ - 1) < .2 for a_, b in zip(times, times[1:])), times
    w.timer_choice.set_selected(0)
    a.mode("video")
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording")
    pump(1.1)
    w._pause(None)
    paused = time.monotonic()
    pump(.3)
    w._pause(None)
    start = heard[-1][1]
    wait(lambda: w.paused is None, "did not go on")
    assert .28 < time.monotonic() - start < .5 and start > paused
    w._snapshot(None)  # silent, as in the stock camera
    pump(.5)
    a.shoot()
    wait_long(lambda: w.video_path is None, "did not finalise", 20)
    a.ready()
    assert names() == ["device-added", "bell", "device-added", "device-removed"]
    w.sounds.set_active(False)
    assert json.loads(w._settings_file().read_text())["sounds"] is False
    a.mode("camera")
    a.shoot()
    a.done()
    assert not heard
    # There is no sound server here: the video goes on without sound and says so.
    w.video_format = "mic"
    a.mode("video")
    before = set(a.files("*.mp4"))
    a.shoot()
    wait(lambda: w.video_path and w.state == "running", "no recording without a microphone")
    assert w.deaf and w.saved.get_text().startswith("Can’t record audio."), w.saved.get_text()
    pump(1.3)
    a.shoot()
    wait_long(lambda: w.video_path is None, "did not finalise", 20)
    a.ready()
    path, = set(a.files("*.mp4")) - before
    assert probe(path)["audio"] == 0
    # Hints during a night capture.
    seen = []
    w.status.connect("notify::label", lambda label, _: seen.append(label.get_text()))
    with patch.object(camera, "NIGHT_EVERY", 1), patch.object(camera, "NIGHT_SHOWN", 1):
        a.mode("night")
        a.shoot()
        a.done()
    assert seen.index("Hold still") < seen.index("Capturing more light") < seen.index("Fine-tuning image"), seen
    a.close()


def limits(root):
    """Storage, heat and the dark screen of a time lapse."""
    a = App(root)
    w = a.w
    assert not w.room.get_visible() and w.heat == 0
    with patch.object(camera, "free_space", return_value=450 << 20):
        w._check_limits()  # room for 134 photos, but 2 minutes of video
        assert "Storage low" not in w.saved.get_text() and w.room.get_visible()
        a.mode("video")
        assert w.saved.get_text().startswith("Storage low")
        assert w.room.get_text() == "Room for 134 photos or 2 min of video", w.room.get_text()
        w.saved.set_text("")
        w._check_limits()
        assert not w.saved.get_text()
    with patch.object(camera, "free_space", return_value=420 << 20):
        w._check_limits()  # 25 MB less: once more
        assert w.saved.get_text().startswith("Storage low")
    with patch.object(camera, "free_space", return_value=399 << 20):
        a.shoot()
        assert "Not enough free storage" in w.saved.get_text() and w.video_path is None
    # Heat, by the sensor under the cover.
    assert [camera.heat_level(t) for t in (42.9, 43, 45, 48, 50, 54, 58)] == list(range(7))
    assert camera.heat_level(52.2, 5) == 5 and camera.heat_level(52, 5) == 4
    zone = a.root / "thermal" / "thermal_zone7"
    zone.mkdir(parents=True)
    (zone / "type").write_text("skin-thermal\n")
    (zone / "temp").write_text("53900\n")
    with patch.object(camera, "THERMAL", zone.parent):
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        pump(1.2)
        (zone / "temp").write_text("54000\n")
        w._check_limits()
        wait_long(lambda: w.video_path is None, "did not stop", 20)
        a.ready()
        assert "until device cools off" in w.saved.get_text() and len(a.files("*.mp4")) == 1
        a.shoot()
        assert w.saved.get_text().startswith("Device is too hot") and not w.saving
        (zone / "temp").write_text("52000\n")
        w._check_limits()
        assert not w._too_hot()
    # A time lapse that nobody touches.
    a.mode("more")
    a.mode("timelapse")
    with patch.object(camera, "DIM_AFTER", (1, 1, 1)):
        a.shoot()
        wait(lambda: w.video_path and w.state == "running", "no recording")
        wait(lambda: w.dimmed == 1, "the picture stays")
        assert w.picture.has_css_class("dimmed") and w.get_titlebar().get_visible()
        wait(lambda: w.dimmed == 3, "the screen stays")
        assert w.cover.get_reveal_child() and not w.get_titlebar().get_visible()
        assert touch(w, w.capture) and not w.dimmed and not w.cover.get_can_target()
        assert not w.picture.has_css_class("dimmed") and w.get_titlebar().get_visible()
        wait(lambda: w.dimmed == 2, "not dark again")
        a.shoot()
        wait_long(lambda: w.video_path is None, "did not finalise", 20)
        a.ready()
        assert not w.dimmed and not w.dim_timer and not w.cover.get_reveal_child()
    a.close()


def monkey(root):
    """Any order of touches: the app always comes back, and nothing half-made stays."""
    seed = int(os.environ.get("SEED", "1"))
    rng = random.Random(seed)
    a = App(root, modes={"rear": {"1080p60": [320, 180], "4K30": [640, 360]}})
    w = a.w
    w.audio = w.audio and w.audio.replace("pulsesrc", "audiotestsrc is-live=true wave=silence")
    # The test source of a recording has no exposure-value; every libcamerasrc has.
    w.view.set_exposure = lambda thirds: setattr(w.view, "ev_thirds", thirds)
    errors, trail = [], []
    camera.log.addHandler(type("Errors", (camera.logging.Handler,), {
        "emit": lambda self, record: record.levelno >= 40 and errors.append(record.getMessage())})())
    unhandled = sys.excepthook
    sys.excepthook = lambda *what: (errors.append(repr(what[1])), unhandled(*what))
    click = lambda button: button.get_sensitive() and button.emit("clicked")
    middle = lambda: (w.picture.get_width() * rng.random(), w.picture.get_height() * rng.random())
    actions = {
        "shoot": lambda: click(w.capture), "shoot ": lambda: click(w.capture),
        "strip": lambda: click(w.strip_buttons[rng.choice(["night", "portrait", "camera", "video"])]),
        "more": lambda: (click(w.strip_buttons["more"]),
                         click(w.strip_buttons[rng.choice(["pano", "sphere", "timelapse"])])),
        "flip": lambda: click(w.flip), "toggle": lambda: click(w.toggle),
        "hide": lambda: w._hide("locked", True), "show": lambda: w._hide("locked", False),
        "tap": lambda: w._focus_tap(None, rng.choice([1, 1, 2]), *middle()),
        "swipe": lambda: (setattr(w, "swiped", False),
                          w._swiped(None, *rng.choice([(-900, 0), (900, 0), (0, 900)]))),
        "hold": lambda: w.hold.set_active(rng.random() < .5),
        "zoom": lambda: w.zoom_scale.get_sensitive() and w.zoom_scale.set_value(rng.uniform(1, 7)),
        "exposure": lambda: w.exposure.set_value(rng.randint(-6, 6)),
        "press": lambda: w._quick_begin(rng_hold, 100, 30),
        "drag": lambda: w._quick_drag(None, rng.choice([-150, 0]), rng.choice([0, 0, -200, 80])),
        "release": lambda: w._quick_end(), "pause": lambda: click(w.pause_button),
        "snap": lambda: click(w.snap),
        "motion": lambda: w.motion.get_sensitive() and w.motion.set_active(rng.random() < .5),
        "quality": lambda: click(rng.choice(list(w.quality_buttons.values()))),
        "format": lambda: w.mode.get_sensitive() and w.mode.set_selected(rng.randrange(len(w.formats_shown))),
        "timer": lambda: w.timer_choice.set_selected(rng.choice([0, 0, 0, 1])),
        "turn": lambda: w._held(rng.choice(["normal", "left-up", "right-up"])),
        "rotate": lambda: w._orient(*rng.choice([(720, 360), (360, 720)])),
        "gone": lambda: w.last_item and w.last_item.unlink(missing_ok=True),
    }

    rng_hold = type("Hold", (), {"set_state": lambda self, state: None})()

    def settled():
        w._quick_end()
        if w.state == "stopped" and w.toggle.get_sensitive() and not w.background:
            w.toggle.emit("clicked")
        if w.sweep or w.video_path and w.state == "running" and w.view.leadin is None:
            w.capture.emit("clicked")
        return (w.state == "running" and w.capture.get_sensitive() and not w.saving
                and not w.video_path and not w.storing and not w.background and not w.countdown and not w.sweep
                and not a.files(".pano-*"))

    end = time.monotonic() + 60
    while time.monotonic() < end:
        for _ in range(rng.randint(2, 9)):
            name = rng.choice(list(actions))
            trail.append(name.strip())
            actions[name]()
            pump(rng.choice([0, .02, .1, .4, 1.2]))
        w._hide("locked", False)
        w.timer_choice.set_selected(0)
        try:
            wait_long(settled, "stuck", 30)
        except AssertionError:
            camera.faulthandler.dump_traceback()
            raise AssertionError(f"seed {seed}: stuck in {w.state} saving={w.saving} "
                                 f"behind={len(w.background)} after {trail[-12:]}; "
                                 f"{w.status.get_text()} / {w.saved.get_text()}") from None
        assert not errors, (seed, errors, trail[-12:])
        assert w.mode.get_sensitive() and w.toggle.get_sensitive() and w.flip.get_sensitive()
        assert all(button.get_sensitive() for button in w.strip_buttons.values())
        assert not w.picture.has_css_class("frozen")
        assert not a.files(".*"), (a.files(".*"), trail[-12:])
        trail.append("|")
    print(len(trail), "steps,", len(a.files()), "files")
    a.close()


def diagnostics(root):
    """The whole program: its log, and a stop by the system during a recording."""
    state = Path(root) / ".local/state/bengalos-camera"
    state.mkdir(parents=True)
    for number in range(4):  # 80 MB of old files
        old = state / f"3a-imx363-{number}.csv"
        with old.open("wb") as stream:
            stream.truncate(20 * camera.MB)
        os.utime(old, (number + 1, number + 1))
    (state / "keep.txt").touch()
    os.environ.pop("BENGALOS_CAMERA_LOG_DIR", None)
    os.environ.pop("LIBCAMERA_CAMSS_TRACE", None)
    Gst.init(None)
    if os.environ.get("TEST_GPU"):
        Gst.Registry.get().scan_path(os.environ["TEST_GPU"])
        camera.GPU_SINK = "gtk4paintablesink name=paintable sync=false"
    sources()
    fakes.install(root)
    steps = []

    def drive():
        w = Gio.Application.get_default().get_active_window()
        ready = w and w.state == "running" and w.capture.get_sensitive() and not w.saving
        if ready and not steps:
            steps.append("photo")
            w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
            for value in range(1, 5):
                w.exposure.set_value(value)
            w.capture.emit("clicked")
        elif ready and steps == ["photo"] and not w.background:
            steps.append("video")
            w.video_format = "silent"  # there is no microphone here
            w._select_strip("video")
            w.capture.emit("clicked")
        elif steps == ["photo", "video"] and w.video_path and w.state == "running":
            steps.append("term")
            GLib.idle_add(lambda: 1 / 0)
            GLib.timeout_add(6500, lambda: os.kill(os.getpid(), 15))
        return len(steps) < 3

    GLib.timeout_add(100, drive)
    with patch.object(sys, "argv", ["camera.py", "--sunfish", "--venus", "--front"]):
        assert camera.main() == 0
    pictures = Path(root) / "Pictures" / "Camera"
    movie, = pictures.glob("*.mp4")
    assert probe(movie)["duration"] > 4
    log, = state.glob("session-*.jsonl")
    assert os.environ["LIBCAMERA_CAMSS_TRACE"] == str(state)
    assert state.stat().st_mode & 0o777 == 0o700 and log.stat().st_mode & 0o777 == 0o600
    assert not (state / "3a-imx363-0.csv").exists() and (state / "3a-imx363-3.csv").exists()
    assert sum(p.stat().st_size for p in state.iterdir()) <= camera.LOG_BYTES
    lines = [json.loads(line) for line in log.read_text().splitlines()]
    events = {}
    for line in lines:
        assert line["t"] > 1e9 and line["up"] > 0
        events.setdefault(line["event"], []).append(line)
    print(json.dumps(lines[:40], indent=0)[:6000])
    assert len(events["versions"][0]["running"]["app"]) == 12
    assert [line["ev"] for line in events["exposure"]][0] == 1.33 and len(events["exposure"]) <= 3
    assert len(events["tap"]) == 1 and events["shutter"][0]["mode"] == "burst"
    assert events["camera-free"][0]["ms"] > 200 and "helper" in events
    end, = events["recording-end"]
    assert end["asked_fps"] == 30 and 25 < end["sensor_fps"] < 35 and end["written"] > 100, end
    assert end["complete"] and end["system"]["storage_mb"] > 0 and end["system"]["memory_mb"] > 0
    assert events["recording"][0]["first_frame_ms"] > 0 and events["recording-asked"][0]["turn"] == 90
    assert any("ZeroDivisionError" in line.get("trace", "") for line in events["log"])
    assert events["preview"] and events["preview"][-1]["sensor_fps"] > 20, events["preview"]
    assert any(line["text"].startswith("Saved Video-") for line in events["shown"])
    assert "exit" in events


def front_tap(root):
    """A tap with the front camera ends by time alone, also with a moved slider."""
    a = App(root)
    w = a.w
    w.flip.emit("clicked")
    wait(lambda: w.front, "flip")
    a.ready()
    tap = lambda: w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
    over = lambda: w.tapped is None and not w.view.ev_thirds and not w.focus_timer
    assert camera.FOCUS_HOLD_FRONT == 4
    with patch.object(camera, "FOCUS_HOLD_FRONT", 2):
        tap()
        pump(1.4)
        assert w.tapped
        pump(1)
        assert over(), "held without a slider"
        tap()
        pump(1)
        w.exposure.set_value(3)
        pump(1.4)
        assert w.view.ev_thirds == 3  # the time counts from the slider
        pump(1)
        assert over(), "held with a slider"
        tap()
        w.exposure.set_value(3)
        w.brightness.add_css_class("dragging")  # as GTK does, while a finger is on it
        pump(2.6)
        assert w.view.ev_thirds == 3
        w.brightness.remove_css_class("dragging")
        pump(1.4)
        assert w.view.ev_thirds == 3
        pump(1)
        assert over(), "held after the finger left"
        tap()
        w.hold.set_active(True)
        pump(2.6)
        assert w.tapped  # locked
        w.hold.set_active(False)
        assert over()
        w.timer_choice.set_selected(1)
        tap()
        pump(4.4)
        assert w.tapped  # 3 s more with the photo timer at 3
        pump(1)
        assert over(), "held for ever"
    a.close()


def night_tap(root):
    """In Night Sight a turn of the phone ends a tap, seen by the gyro; the scene change does not."""
    turn = camera.CornerShift.__new__(camera.CornerShift)
    turn.shift, turn.offset = 0, None
    turn.set_lens(0, 1)
    turn._start(turn.focal)
    for rates, least, most in (((.6, 0, 0), 0, 0), ((.02, .009, .003), 60, 100),  # turned at first
                               ((.02, .009, .003), 0, 2), ((.02, .009, .003), 0, 2)):
        for _ in range(50):
            turn._turn(rates, .0100001)
        assert least <= turn.shift <= most, (rates, turn.shift)  # the offset at rest is no turn
    turn.offset = [0, 0, 0]
    # A tenth of a radian. A roll moves each corner on a circle of 2520 px.
    def tilted(along, across):
        at = math.atan(along / 3129)
        return math.hypot(3129 * math.tan(at + .1) - along,
                          across * (math.cos(at) / math.cos(at + .1) - 1))
    for rates, expected in (((0, 0, .2), 5040 * math.sin(.05)), ((0, .2, 0), tilted(1512, 2016)),
                            ((-.2, 0, 0), tilted(2016, 1512)), ((0, 0, 0), 0)):
        for _ in range(50):
            turn._turn(rates, .0100001)
        assert abs(turn.shift - expected) < 2 and not turn.time, (rates, turn.shift, expected)
    turn.set_lens(0, 2)  # a zoom moves them too
    for _ in range(50):
        turn._turn((0, 0, 0), .0100001)
    assert abs(turn.shift - 2520) < 1, turn.shift

    a = App(root)
    w = a.w
    a.mode("night")
    a.ready()
    tap = lambda: w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
    seen, real = [7], w.view.sensor_value
    with (patch.object(camera, "FOCUS_HOLD_PHOTO", 1), patch.object(w.view, "sensor_value",
          lambda name: seen[0] if name == "debug-af-scene-changes" else real(name))):
        w.zoom_scale.set_value(2)
        tap()
        pump(.7)
        assert w.focus_timer and w.moving is None  # no gyro before its time
        wait(lambda: w.moving, "no gyro")
        reader = w.moving.process
        for _ in range(4):
            seen[0] += 1
            pump(.4)
        assert w.view.focus and w.moving.process is reader and w.moving.focal == 6258
        (a.root / "imu-turn").touch()
        wait(lambda: w.view.focus is None, "held in spite of a turn")
        assert w.moving is None and reader.returncode is not None and not w.focus_timer
        (a.root / "imu-turn").unlink()
        tap()
        wait(lambda: w.moving, "no gyro")
        reader = w.moving.process
        w.hold.set_active(True)
        assert w.moving is None and reader.returncode is not None and w.view.focus  # locked
        w.hold.set_active(False)
        with patch.object(camera, "IMU_PROGRAM", "/nonexistent"):
            tap()
            wait(lambda: not w.focus_timer, "still looking for a gyro")
            assert w.view.focus and w.moving is None
            w._reset_tap()
        tap()
        wait(lambda: w.moving, "no gyro")
        reader = w.moving.process
        a.close()
        assert w.moving is None and reader.returncode is not None


CASES = {name.replace("_", "-"): value for name, value in list(globals().items())
         if name in ("gates strip burst first_sound night night_close night_timer no_hdr options stock_merge helper_fail helper_stuck leadin_stuck portrait motion "
                     "motion_fail motion_no_frames motion_close motion_close_saving pano pano_close "
                     "pano_close_stitch pause quick_video volume_keys zoom_video real_tools real_faces video_modes stabiliser_warning slowmo slowmo_eighth slowmo_slow slowmo_close selfie shape selfie_light system_sleep night_focus codes level timelapse "
                     "timelapse_close timelapse_killed disk_full low_memory faces face_control restart_zoomed "
                     "early_preview ring ring_flash ring_edges hand_over hidden_reset stock_touch front_tap night_tap camera_retry camera_lost slows_down hide sideways framing "
                     "housekeeping unseen_video locked_fallback motion_flip portrait_blur zoom_flip lost_video log_limits killed released closed_late closed_writing closed_busy raw_fail short_video snap_stop on_disk buffers padlock sounds limits monkey diagnostics gpu gpu_fallback gpu_tone").split()}

if __name__ == "__main__":
    if os.environ.get("CAMERA_TEST_SANDBOX") != "1" or os.environ.get("GDK_BACKEND") != "broadway":
        sys.exit("Use a disposable Broadway session and set CAMERA_TEST_SANDBOX=1")
    with tempfile.TemporaryDirectory() as home:
        os.environ["HOME"] = home
        if sys.argv[1].startswith("gpu") and not os.environ.get("TEST_GPU"):
            sys.exit("Set TEST_GPU to a directory holding gtk4paintablesink")
        CASES[sys.argv[1]](home)
        print(sys.argv[1], "PASS")
