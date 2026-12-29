#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""A small GTK viewfinder for the matched Pixel 4a libcamera runtime.

The appsink/MemoryTexture path follows tools/hwcheck/hwcheck.py. Camera state
changes and PNG encoding run outside the GTK thread. Only one sample is held
between redraws, so a slow display never accumulates camera buffers.
"""

from collections import deque
import contextlib
from contextlib import contextmanager
import ctypes
import faulthandler
import fcntl
import hashlib
import json
import logging
import math
import os
from pathlib import Path
import queue
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import urllib.parse
from datetime import datetime

import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Gdk", "4.0")
gi.require_version("Gsk", "4.0")
gi.require_version("Graphene", "1.0")
gi.require_version("GdkPixbuf", "2.0")
gi.require_version("Gst", "1.0")
gi.require_version("GstVideo", "1.0")
from gi.repository import Gdk, GdkPixbuf, Gio, GLib, GObject, Graphene, Gsk, Gst, GstVideo, Gtk, Pango


APP_ID = "org.bengalos.CameraDemo"
PHOTO_DELAYS = (0, 3, 10)
NIGHT_FOCUS = (None, .8, .1)  # dioptres: automatic, 1.2 m, and from 5 m to the stars within a pixel (ours)
# As in the stock camera, in seconds: a tap and its sliders last 8 in Video and 5 in Time Lapse,
# from the last touch. In Photo they last at least 5, and SLID after the last move of a slider,
# and then until the scene changes; in Night Sight until a corner of the picture moves by more
# than MOVED pixels of the sensor in half a second. The front camera has no focus to tell a
# change by: there they last 4 and the photo timer's delay, from the last touch.
FOCUS_HOLD = {"silent": 8, "mic": 8, "timelapse": 5}
FOCUS_HOLD_PHOTO = 5
FOCUS_HOLD_FRONT = 4
SLID = 3
MOVED = 300
SLIDERS_SHOWN = 4  # the tap sliders and the zoom slider, after their last touch
AWAKE = 120  # the screen stays on untouched
BURST_PROGRAM = "/usr/bin/sunfish-shot"
PORTRAIT_PROGRAM = "/usr/bin/sunfish-portrait"
PANO_PROGRAM = "/usr/bin/sunfish-pano"
FACES_PROGRAM = "/usr/bin/sunfish-faces"
IMU_PROGRAM = "/usr/bin/sunfish-imu"
# Stabiliser calibration; its gyro axes also serve the panorama guide.
EIS_CALIBRATION = Path("/usr/share/sunfish-shot/eis.cal")
# The stock filter's numbers: private, installed on the phone, in no package.
EIS_TUNING = Path("/usr/share/sunfish-shot/eis.tuning")
# 26 frames of delay and the whole frame of the sensor: recording branch only.
STABILISER = 'sunfisheis calibration="{}" tuning="{}" output-width={} output-height={} readout={}'
# The ms from the first to the last row; 0: as in the calibration, 2016x1136. Stock stabilises 4K30 too (23.89),
# but here a picture takes 29 of its 33 ms, and with a photo in between two were lost.
STABILISED = {"1080p30": 0, "1080p60": 0}
# Written by the integrator once a sensor mode has been measured on the phone:
# {"version": 1, "rear": {"1080p60": [W, H], "4K30": [..], "1080p120": [..], "720p240": [..]},
#  "front": {..}}.  With "1080p30" recordings use that picture in place of 2016x1136: 2400x1352 is
# made from every pixel of the sensor, as in stock.
VIDEO_MODES = Path("/usr/share/sunfish-shot/video-modes.json")
VIDEO_RATES = {"1080p30": 30, "1080p60": 60, "4K30": 30, "1080p120": 120, "720p240": 240}
# H.264 level and bitrate for the modes beyond the qualified 1080p30 setting.
VIDEO_LEVELS = {"1080p60": ("4.2", 28000000), "4K30": ("5.1", 48000000), "720p240": ("5.1", 42000000)}
# These kernels refuse 3840x2160 at a declared 30 fps, so there the encoder is told 15 (only the
# caps change, the timestamps stay at 30 fps) and asked for half the bitrate, which it spreads over
# the frames it is told. Later ones take memory bandwidth for the declared rate: it must be the true one.
OLD_VENUS = os.uname().release.endswith(("integ5h", "review6", "review7"))
if not OLD_VENUS:  # they refuse 120 of 1080p and are told 30
    VIDEO_LEVELS["1080p120"] = ("5.1", 42000000)  # as stock


def full_width(release):
    """The image processor takes 2400x1352 since review18; kernels before record 1080p30 from 2016x1136."""
    kernel = re.search(r"(?:review|integ)(\d+)[a-z]?(?:[-+].*)?$", release)
    return kernel is None or int(kernel[1]) >= 18


FULL_WIDTH = full_width(os.uname().release)
CAPS_15FPS = "capssetter caps=video/x-raw,framerate=15/1 join=true replace=false ! "
MEMINFO = Path("/proc/meminfo")
MB = 1000 * 1000
PHOTO_SPACE = 50 << 20      # these two as in the stock camera
VIDEO_SPACE = 400 << 20     # needed to start recording
SWEEP_SPACE = 150 * MB      # the frames of a panorama; ours
VIDEO_RESERVE = 300 * MB    # recording finishes itself below this
CAPTURE_SPARE = 210 * MB    # stays free beside what the photos take, see capture_peak()
# Raw frames kept beside the photo viewfinder: 13 as in the stock camera, 4 on their way through
# the sensor and the driver, one spare. 15 MB each, so only with room for a photo besides.
RING, RING_MEMORY = 18, 1200 * MB
RING_FD = 3              # where the photo program finds them
# With the flash: frames to look at (7 are taken, the light may miss two when it is renewed), frames
# until a control has reached the sensor and its pictures the ring, and the time for focus, exposure
# and white balance, in seconds.
FLASH_FRAMES, FLASH_UNDER_WAY, FLASH_SETTLE = 9, 8, 1.95
MERGES = 2               # photos it merges at the same time; the others wait with their raw frames
# What the stock camera counts for a photo (more with Motion or RAW), and bits a second.
PHOTO_COUNTS, VIDEO_COUNTS = 3.5 * MB, {"1080p30": 22 * MB, "1080p60": 33 * MB, "4K30": 48 * MB}
# Heat goes by the skin temperature: light, moderate, severe, critical, emergency, shutdown, and
# how far it has to fall again. thermal_info_config_sunfish.json of Android 12 (AOSP).
THERMAL = Path("/sys/class/thermal")
SKIN_STEPS, SKIN_BACK = (43, 45, 48, 50, 54, 58), 1.9
EMERGENCY = 5
BACKLIGHTS = Path("/sys/class/backlight")
SOUNDS = Path("/usr/share/sounds/freedesktop/stereo")  # feedbackd depends on them
# The choice of sounds is ours, their places are those of the stock camera.
SHUTTER_SOUND, START_SOUND, STOP_SOUND, PAUSE_SOUND = (
    "camera-shutter", "device-added", "device-removed", "bell")
TICK_SOUND, LAST_TICK_SOUND = "audio-volume-change", "dialog-information"
# A time lapse left alone: the picture goes dark, then the screen, then the words wander.
DIM_AFTER = (60, 600, 60)
DIMMED = "Still recording. Screen dimmed to save power"
NIGHT_EVERY, NIGHT_SHOWN = 12, 4  # a hint every 12 s, for 4 s
NIGHT_HINTS = ("Capturing more light", "Wait longer for a better photo")
PORTRAITS = 4  # processed at the same time at most, as in the stock camera
MAX_ZOOM = 7.0  # photos, rear; ours: the stock figure is not known
QUICK_ZOOM_STEP = .1  # every 33 ms while the finger is below the shutter; the step is ours
KEY_ZOOM_STEP = .1  # for each press or repeat of a volume key; ours
KEYS = (Gdk.KEY_AudioLowerVolume, Gdk.KEY_AudioRaiseVolume,
        Gdk.KEY_AudioPlay, Gdk.KEY_AudioPause, Gdk.KEY_AudioMedia)  # the last three: a headset
TIMELAPSE_SPEEDS = (5, 10, 30, 120)
SLOW_MOTION = {4: "1080p120", 8: "720p240"}  # times slower
SWEEP_INTERVAL_MS = 800
SWEEP_FRAMES = {"pano": 30, "sphere": 60}  # timed sweeps; the guide ends its own
GUIDE_PATIENCE = 10  # seconds for a guide that is behind to finish its list
GUIDE_TIMEOUT = 8  # seconds without a first word from the guide: the sensor is not answering
GUIDE_SILENCE = 2  # the same once it has spoken: it does so many times a second
GUIDE_HINTS = {"move": "Bring a dot to the centre.", "level": "Hold the phone straight.",
               "slow down": "Too fast. Slow down."}
# A panorama has no dot: it warns, and ends by itself, as the stock camera does.
SWEEP_HINTS = {"slow down": "Too fast. Slow down.", "roll": "Hold the phone straight.",
               "back": "Keep to one direction."}
# Tilted across the sweep, by "vertical": the phone is held the wrong way for it (stock, ebk.a).
SWEEP_WAYS = {False: "For up or down, hold the phone on its side.",
              True: "For a turn to the side, hold the phone upright."}
SWEEP_STOPS = {"slow down": "Stopped: too fast.", "roll": "Stopped: the phone leaned over.",
               "tilt": "Stopped: the phone tipped away.", "back": "Stopped: keep to one direction.",
               "sensor": "Stopped: the motion sensor paused."}
SWEEP_WAITS = {"hint": "turn", "strong": False, "angle": 0, "vertical": False, "roll": 0}  # either way
STRIP_HEIGHT = 256
VIEW = 51.6, 65.6  # degrees that the upright rear picture shows
# Focal length per pixel of the longer side, rear (False) and front (True). Rear: 3129 px on
# 4032 (PANO.md). Front: 2266 on 3264, from the 84 degree diagonal of the spec sheet
# (inferred; the stitcher refines it).
PANO_FOCAL = {False: 3129 / 4032, True: 2266 / 3264}
# How long the rear sensor reads one picture, in ms, with raw frames beside the preview (3024 lines
# of 8832 clocks at 840 MHz) and without (1512 of 3144 at 464 MHz): kernel, imx363.c.
READOUT = {True: 31.8, False: 10.2}
GO_ON_AFTER = 300  # ms from the start sound to the recording, so that it is not in the file
MOTION_BEFORE, MOTION_AFTER = 1.5, 1.5
MOTION_WAIT = 0.7  # after the press, where the photo itself is taken only then
STILL_LIMIT = 5  # seconds to wait for a slow viewfinder's picture
VIDEO_STRIPS = ("silent", "mic", "slowmo", "timelapse")
SWEEPS = ("pano", "sphere")
STILLS = ("quick", "burst", "raw", "night", "portrait")
BURSTS = ("burst", "raw", "night", "portrait")
WIDE = 2272 / 3024  # of the picture's shorter side is left in a 16:9 photo
# Clockwise degrees that make the sensor's picture upright, by front camera and by how
# iio-sensor-proxy says the phone is held.
TURNS = {False: {"normal": 90, "left-up": 180, "right-up": 0, "bottom-up": 270},
         True: {"normal": 90, "left-up": 0, "right-up": 180, "bottom-up": 270}}
MIRRORED = 360           # added to such a turn: then left and right exchanged, as the front preview shows it
EXIF_TURNS = {90: 6, 180: 3, 0: 1, 270: 8, 90 + MIRRORED: 5, 180 + MIRRORED: 4, MIRRORED: 2, 270 + MIRRORED: 7}
# A still's helper frees the camera long before it has merged the frames; the preview comes
# back then. 0 waits for the finished file, as before.
EARLY_PREVIEW = os.environ.get("BENGALOS_CAMERA_EARLY_PREVIEW") != "0"
STAGING_MARK = ".bengalos-camera"  # in every working directory of the app
# A press while the lens still searches waits for the end of the search. The stock camera waits 3 s
# at most for its focus lock; in the dark our search takes up to 4 s, and a photo without its
# result would search anew.
SEARCH_LIMIT = 5
# A press this soon after the preview is back goes on from the photo before, as stock, whose preview
# never stopped; but not from a lens found longer ago than the second number.
AT_ONCE, KEPT = 1, 10
TURNED = 10  # degrees the phone may turn before that lens is for something else
# Seconds without a line from the photo program before it counts as stuck. A tripod's exposures go
# on for up to 240 s. "released": the camera is free again and the pictures are merged.
SILENT = {"photo": 30, "night": 60, "tripod": 300, "released": 120}
LEADIN_LIMIT = 8  # seconds; a lead-in ends after 3 and the encoder's delay
FACE_AGE = 1  # seconds after which a face is no longer where it was seen
UNSEEN = "The photo was not taken: the camera was hidden."
CLOSE_LIMIT = 45  # seconds a closing window may wait for the next thing to be saved
TITLES = {"night": "Night Sight", "portrait": "Portrait", "camera": "Camera", "video": "Video",
          "pano": "Panorama", "sphere": "Photo Sphere", "slowmo": "Slow Motion",
          "timelapse": "Time Lapse"}
CSS = """
.mode-strip button { padding: 4px 5px; min-width: 0; min-height: 36px; font-size: 0.9em; }
.mode-strip button.active, .choice button.active { background: #1c71d8; color: white; }
button.unavailable { opacity: 0.45; }
.choice button { padding: 4px 8px; min-width: 0; min-height: 34px; }
.choices checkbutton { min-height: 34px; }
.moments button { padding: 2px; }
.shutter:disabled { transition: all 150ms linear 500ms; }
.tap-sliders { padding: 4px 8px; border-radius: 12px; }
.viewfinder { transition: filter 166ms linear; }
.viewfinder.frozen { filter: brightness(0.4); }
.viewfinder.dimmed { filter: brightness(0); transition: filter 5s linear; }
.cover { background: black; color: #9a9996; }
.viewfinder.shut { filter: brightness(0.24); transition: none; }
.lit, .lit headerbar { background: #fff6ec; color: black; }
"""
FOCUS_PROFILE = Path("/usr/share/sunfish-shot/imx363-af-touch.json")
FRONT_CALIBRATION = Path("/usr/share/sunfish-shot/imx355-hdrplus.json")
REAR_CALIBRATION = Path("/usr/share/sunfish-shot/imx363-hdrplus.json")
CAMERA_ID = "/base/soc@0/cci@ac4a000/i2c-bus@0/camera@1a"
FRONT_ID = "/base/soc@0/cci@ac4a000/i2c-bus@1/camera@1a"
# Keep the sensor stream at the qualified size. Drop preview frames before RGB
# conversion rather than requesting another sensor mode or ISP configuration.
# The DT records a 270-degree mounting rotation. libcamerasrc in runtime49 does
# not emit orientation tags, so correct the native pixels in the consumer.
PHOTO_VIEW = (
    'queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! '
    'videorate drop-only=true ! video/x-raw,framerate=15/1 ! '
    'videocrop name=zoom ! gamma name=shadows ! '
    'videoflip method=clockwise ! tee name=split ! '
    'videoconvert ! video/x-raw,format=RGB ! '
    'appsink name=viewfinder max-buffers=1 drop=true sync=false'
)
# Half-size JPEG frames for Motion Photos and Top Shot. The valve stays shut,
# at no cost, unless Motion is on.
MOMENT_VIEW = (
    ' split. ! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! '
    'valve name=momentvalve drop=true ! videoscale add-borders=false ! '
    'video/x-raw,height=[2,1008],pixel-aspect-ratio=1/1 ! jpegenc quality=85 ! '
    'appsink name=moments max-buffers=4 drop=true sync=false async=false'
)
# Small upright grey frames for sunfish-faces.
FACE_SIZE = (360, 480)
FACE_VIEW = (
    ' split. ! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! '
    'valve name=facevalve drop=true ! videoscale add-borders=false ! videoconvert ! '
    f'video/x-raw,format=GRAY8,width={FACE_SIZE[0]},height={FACE_SIZE[1]},pixel-aspect-ratio=1/1 ! '
    'appsink name=facesink max-buffers=1 drop=true sync=false async=false'
)
# GPU viewfinder, used in place of PHOTO_VIEW and VIDEO_VIEW when it can start:
# the sensor's buffers go to GTK, which turns, zooms and lifts shadows while
# drawing. PHOTO_VIEW stays as the fallback. CPU pixels are made only when a
# still, Motion or face consumer asks, each on its own valve.
LEAKY = 'queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! '
GPU_SINK = ('glupload ! capsfilter caps=video/x-raw(memory:GLMemory) ! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 ! '
            'glcolorconvert ! gtk4paintablesink name=paintable sync=false')
# A photo preview with the tones of the finished photo. As with the stock camera everything that
# comes from the preview has them, so the other branches start behind the element too. What the image
# processor did is undone by its tuning file, one for each picture it makes.
GL = "video/x-raw(memory:GLMemory)"
# The element also zooms and makes the picture as small as Motion wants it; the stock viewfinder has 768 lines then.
LIVE_SINK = GPU_SINK.replace("glcolorconvert ! gtk4paintablesink", "sunfishlive name=tone ! " +
                             GL + ",width=1008,height=756,pixel-aspect-ratio=1/1 ! tee name=toned ! "
                             "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 ! gtk4paintablesink")
LIVE_LOOKS = {(False, True): "imx363-ipe-4032x3024.yaml",    # by front camera and raw frames beside it
              (False, False): "imx363-ipe-2016x1512.yaml",
              (True, True): "imx355-ipe-3264x2448.yaml", (True, False): "imx355-ipe-3264x2448.yaml"}
IPA_FILES = Path("/usr/share/libcamera/ipa/camss")
TONE_HEAT = 3            # Android's "severe", the stock default of Thermal/hdr_net_threshold
GPU_STILL = (
    ' split. ! ' + LEAKY + 'valve name=stillvalve drop=true ! videocrop name=zoomstill ! '
    'gamma name=shadowstill ! videoflip method=clockwise ! videoconvert ! video/x-raw,format=RGB ! '
    'appsink name=still max-buffers=1 drop=true sync=false async=false'
)
GPU_MOMENT = (
    ' split. ! ' + LEAKY + 'valve name=momentvalve drop=true ! videorate drop-only=true ! '
    'video/x-raw,framerate=15/1 ! videocrop name=zoommoment ! gamma name=shadowmoment ! '
    'videoscale add-borders=false ! video/x-raw,width=[2,1008],pixel-aspect-ratio=1/1 ! '
    'videoflip method=clockwise ! jpegenc quality=85 ! '
    'appsink name=moments max-buffers=4 drop=true sync=false async=false'
)
# The same behind the live HDR+: sunfishgrab hands out the picture upright, in memory the processor reads fast.
LIVE_MOMENT = (
    ' toned. ! ' + LEAKY + 'valve name=momentvalve drop=true ! videorate drop-only=true ! '
    f'{GL},framerate=15/1 ! sunfishgrab ! video/x-raw,format=NV12 ! jpegenc quality=85 ! '
    'appsink name=moments max-buffers=4 drop=true sync=false async=false'
)
LIVE_FACE = (
    ' toned. ! ' + LEAKY + 'valve name=facevalve drop=true ! videorate drop-only=true ! '
    f'{GL},framerate=15/1 ! sunfishgrab ! video/x-raw,format=GRAY8,width={FACE_SIZE[0]},height={FACE_SIZE[1]} ! '
    'appsink name=facesink max-buffers=1 drop=true sync=false async=false'
)
GPU_FACE = (
    ' split. ! ' + LEAKY + 'valve name=facevalve drop=true ! videorate drop-only=true ! '
    'video/x-raw,framerate=15/1 ! videocrop name=zoomface ! videoscale add-borders=false ! '
    f'video/x-raw,width={FACE_SIZE[1]},height={FACE_SIZE[0]},pixel-aspect-ratio=1/1 ! '
    'videoflip method=clockwise ! videoconvert ! video/x-raw,format=GRAY8 ! '
    'appsink name=facesink max-buffers=1 drop=true sync=false async=false'
)
# The same while recording, upright from the 16:9 video frames.
FACE_VIDEO_SIZE = (288, 512)
FACE_RECORD = (
    # Shut it still lets the end of the stream through, or no recording could finish.
    'camera. ! ' + LEAKY + 'valve name=facevalve drop=true drop-mode=forward-sticky-events ! '
    'videorate drop-only=true ! video/x-raw,framerate=5/1 ! videocrop name=zoomface ! videoscale add-borders=false ! '
    f'video/x-raw,width={FACE_VIDEO_SIZE[1]},height={FACE_VIDEO_SIZE[0]},pixel-aspect-ratio=1/1 ! '
    'videoflip method=clockwise ! videoconvert ! video/x-raw,format=GRAY8 ! '
    'appsink name=facesink max-buffers=1 drop=true sync=false async=false '
)
# One frame of a recording as a photo. The camera has four buffers, so the frame is copied at
# once and converted later.
RECORD_STILL = ('camera. ! ' + LEAKY + 'valve name=stillvalve drop=true '
                'drop-mode=forward-sticky-events ! '
                # Not an appsink: that keeps its last buffer, here one of the camera's four,
                # until the next one comes. 60 fps does not run on three.
                'fakesink name=still signal-handoffs=true enable-last-sample=false '
                'sync=false async=false ')
# The film of a panorama: the middle half of every frame, the full length of the phone,
# which is all that a sweep along the short side needs.
FILM_VIEW = (
    ' split. ! ' + LEAKY + 'valve name=filmvalve drop=true ! aspectratiocrop aspect-ratio=3/8 ! '
    'jpegenc quality=90 ! appsink name=film max-buffers=8 sync=false async=false'
)
GPU_FILM = FILM_VIEW.replace("aspect-ratio=3/8", "aspect-ratio=8/3 ! videoflip method=clockwise")
FACE_CONTROL = "draft-face-detect-face-rectangles"
# The sensor rectangle that a frame covers, by (front, recording): portrait.md, Integration.
FACE_CROPS = {(False, False): (0, 0, 4032, 3024), (False, True): (0, 376, 4032, 2272),
              (True, False): (8, 8, 3264, 2448), (True, True): (680, 692, 1920, 1080)}
CROPS = ("zoom", "zoomview", "zoomstill", "zoommoment", "zoomface")
CURVES = ("shadows", "shadowstill", "shadowmoment")
PIPELINE = (
    f'libcamerasrc name=sensor camera-name="{CAMERA_ID}" ! '
    'video/x-raw,format=NV12,width=2016,height=1512 ! ' + PHOTO_VIEW
)
# Both sensors report rotation 270 in the sunfish DT. Keep the saved selfie
# and viewfinder in the same orientation, including left and right.
FRONT_PIPELINE = (
    f'libcamerasrc name=sensor camera-name="{FRONT_ID}" ! '
    'video/x-raw,format=NV12,width=3264,height=2448 ! ' + PHOTO_VIEW
)
log = logging.getLogger("camera")
LOG_BYTES = 60 * MB      # the whole diagnostic directory, 3A traces included
SESSION_BYTES = 10 * MB  # one app run
LOG_WAITING = 2000       # events in memory while the disk hangs


class SessionLog(logging.Handler):
    """The owner's diagnostic log: one JSON line per event in session-<time>.jsonl.

    Callers only queue; one thread formats and writes, so no frame waits for the disk.
    Numbers, modes and messages only: never pictures, sound or places."""

    def __init__(self):
        super().__init__()
        self.waiting = queue.SimpleQueue()
        self.path = self.thread = None
        self.dropped = 0

    def open(self, directory):
        directory.mkdir(parents=True, exist_ok=True)
        directory.chmod(0o700)
        self.path = directory / datetime.now().strftime("session-%Y%m%d-%H%M%S-%f.jsonl")
        descriptor = os.open(self.path, os.O_CREAT | os.O_APPEND | os.O_WRONLY, 0o600)
        self.stream, self.size = os.fdopen(descriptor, "ab", buffering=1 << 16), 0
        self.places = [str(photo_directory(create=False)), str(Path.home())]
        faulthandler.enable(self.stream)  # a crash leaves its stack as plain text at the end
        self.thread = threading.Thread(target=self._write, name="camera-log", daemon=True)
        self.thread.start()

    def event(self, name, settle=False, **fields):
        """A value may be a function, which the writer calls. settle: a slider is moving,
        only its last value matters."""
        if self.thread is not None:
            if self.waiting.qsize() < LOG_WAITING:
                self.waiting.put((time.time(), time.monotonic(), name, settle, fields))
            else:
                self.dropped += 1  # the disk hangs

    def emit(self, record):
        fields = {"level": record.levelname, "text": record.getMessage()}
        if record.exc_info:
            fields["trace"] = "".join(traceback.format_exception(*record.exc_info))
        self.event("log", **fields)

    def finish(self):
        if self.thread is not None:
            self.waiting.put(None)
            self.thread.join(3)
            self.thread = None

    def _write(self):
        moving, item = {}, ()
        flushed = pruned = -math.inf
        while item is not None:
            try:
                item = self.waiting.get(timeout=1)
                if item and item[3]:
                    moving[item[2]] = item
                    continue
            except queue.Empty:
                item = ()
            lines = [*moving.values(), *([item] if item else [])]
            moving.clear()
            try:
                for when, clock, name, _settle, fields in lines:
                    line = {"t": round(when, 3), "up": round(clock, 3), "event": name}
                    for key, value in fields.items():
                        line[key] = value() if callable(value) else value
                    if self.dropped:
                        line["dropped"], self.dropped = self.dropped, 0
                    text = json.dumps(line, ensure_ascii=False, default=str) + "\n"
                    data = self._base_names(text).encode(errors="replace")
                    if self.size + len(data) <= SESSION_BYTES:
                        self.size += self.stream.write(data)
                now = time.monotonic()
                if item is None or now - flushed > 3:
                    flushed = now
                    self.stream.flush()
                if now - pruned > 60:
                    pruned = now
                    self._prune()
            except Exception:
                pass  # a full disk or an odd value must not stop the camera

    def _base_names(self, text):
        """No directory and so no account name goes into the log, whoever wrote the text."""
        for place in self.places:
            text = text.replace(place, "") if len(place) > 1 else text
        return re.sub(r"(?<![\w.])/(?:[^/\s\"'\\]*/)*(?=[^/\s])", "", text)

    def _prune(self):
        """Oldest files first, until the directory fits. Only files that belong here, and never
        the last trace of a camera or a sweep: it may still be written. The camera library starts
        another one after 20 MB and whenever the camera starts."""
        files, last = [], {}
        for pattern in ("session-*.jsonl", "sweep-*.jsonl", "3a-*.csv"):
            for path in self.path.parent.glob(pattern):
                status = path.stat()
                files.append((status.st_mtime, status.st_size, path))
                kind = path.name.rsplit("-", 1)[0]
                if not kind.startswith("session") and files[-1] > last.get(kind, (0,)):
                    last[kind] = files[-1]
        in_use = {self.path, *(path for _time, _size, path in last.values())}
        total = sum(size for _time, size, _path in files)
        for _time, size, path in sorted(files):
            if total <= LOG_BYTES:
                break
            if path not in in_use:
                path.unlink(missing_ok=True)
                total -= size


diag = SessionLog()


def build_id(path):
    """The GNU build ID near the start of an ELF file or note, or None."""
    try:
        with open(path, "rb") as stream:
            data = stream.read(65536)
    except OSError:
        return None
    at = data.find(b"\x14\0\0\0\x03\0\0\0GNU\0")
    return data[at + 12:at + 32].hex() if at >= 0 else None


def versions():
    """What is running: this file, the camera library with its plugins, tools and drivers."""
    files = {Path(line.split()[-1]) for line in Path("/proc/self/maps").read_text().splitlines()
             if "libcamera" in line}
    for path in list(files):
        files |= set(path.parent.glob("libcamera/ipa/*.so"))
    files |= {Path(program) for program in (BURST_PROGRAM, PORTRAIT_PROGRAM, PANO_PROGRAM,
                                            FACES_PROGRAM, IMU_PROGRAM)}
    files |= set(Path("/sys/module").glob("*/notes/.note.gnu.build-id"))
    ids = {}
    for path in files:
        name = path.parts[3] if path.parts[1] == "sys" else path.name
        if path.parts[1] != "sys" or re.search(r"camss|imx3|icp|venus|drv2624", name):
            ids[name] = build_id(path)
    return {"app": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:12],
            "kernel": os.uname().release, "gstreamer": Gst.version_string(),
            "gtk": f"{Gtk.MAJOR_VERSION}.{Gtk.MINOR_VERSION}.{Gtk.MICRO_VERSION}",
            "build_ids": {name: value for name, value in sorted(ids.items()) if value}}


def system_state():
    """Memory, storage and the five warmest sensors. Slow to read: the log thread calls it."""
    warm = []
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        try:
            degrees = int((zone / "temp").read_text()) / 1000
            if 0 < degrees < 150:
                warm.append((degrees, (zone / "type").read_text().strip()))
        except (OSError, ValueError):
            pass
    return {"memory_mb": (memory_available() or 0) // MB, "storage_mb": free_space() // MB,
            "warmest": {name: degrees for degrees, name in sorted(warm, reverse=True)[:5]}}


def skin_temperature():
    """Degrees, or None: only a kernel that describes the sensor below the cover has it."""
    for zone in THERMAL.glob("thermal_zone*"):
        try:
            if (zone / "type").read_text().startswith("skin"):
                return int((zone / "temp").read_text()) / 1000
        except (OSError, ValueError):
            pass
    return None


def heat_level(degrees, before=0):
    """Android's thermal status, 0 to 6."""
    return sum(degrees >= step - (SKIN_BACK if number < before else 0)
               for number, step in enumerate(SKIN_STEPS))


VIDEO_SOURCE = (
    f'libcamerasrc name=sensor camera-name="{CAMERA_ID}" ! '
    'video/x-raw,format=NV12,width=2016,height=1136,framerate=30/1'
)
FRONT_VIDEO_SOURCE = (
    f'libcamerasrc name=sensor camera-name="{FRONT_ID}" ! '
    'video/x-raw,format=NV12,width=1920,height=1080,framerate=30/1'
)
VIDEO_ENCODER = (
    'v4l2h264enc extra-controls=encode,video_bitrate=17000000,video_bitrate_mode=1,video_gop_size=30 ! '
    'video/x-h264,profile=high,level=(string)4'
)
VIDEO_VIEW = (
    'queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! '
    'videorate drop-only=true ! video/x-raw,framerate=15/1 ! videocrop name=zoomview ! '
    'videoscale add-borders=false ! '
    'video/x-raw,width=960,height=540,pixel-aspect-ratio=1/1 ! videoflip method=clockwise ! '
    'videoconvert ! video/x-raw,format=RGB ! '
    'appsink name=viewfinder max-buffers=1 drop=true sync=false wait-on-eos=false'
)


def video_available(lookup=Gst.ElementFactory.find):
    required = ("libcamerasrc", "tee", "queue", "videorate", "videoscale", "videocrop",
                "videoflip", "videoconvert", "appsink", "v4l2h264enc",
                "h264parse", "taginject", "mp4mux", "filesink")
    return all(lookup(name) is not None for name in required)


def microphone_branch():
    """Only build the source when explicitly recording with microphone audio."""
    if not all(Gst.ElementFactory.find(name) for name in
               ("pulsesrc", "audioconvert", "audioresample", "aacparse")):
        return None
    for encoder in ("avenc_aac", "voaacenc", "fdkaacenc"):
        if Gst.ElementFactory.find(encoder):
            return ("pulsesrc ! queue ! audioconvert ! audioresample ! "
                    f"audio/x-raw,rate=48000,channels=1 ! {encoder} bitrate=128000 ! "
                    "aacparse ! queue ! mux.audio_0")
    return None


def moments_available():
    return all(Gst.ElementFactory.find(name) for name in ("valve", "videoscale", "jpegenc", "jpegdec"))


def film_available():
    return all(Gst.ElementFactory.find(name) for name in ("valve", "aspectratiocrop", "jpegenc"))


def gpu_available():
    return hasattr(Gsk, "ComponentTransfer") and all(
        Gst.ElementFactory.find(part.split()[0]) for part in GPU_SINK.split(" ! "))


def live_tone():
    """Whether the viewfinder can have the tones of the photo."""
    source = Gst.ElementFactory.make("libcamerasrc")
    return (source is not None and source.find_property("live-tone") is not None and
            Gst.ElementFactory.find("sunfishlive") is not None)


def gpu_photo(description, faces, tone=False):
    """The photo preview with the GPU viewfinder and its CPU consumers."""
    branches = ""
    if moments_available():
        moment, face = (LIVE_MOMENT, LIVE_FACE) if tone else (GPU_MOMENT, GPU_FACE)
        branches += moment + (face if faces else "")
    branches += GPU_STILL    # full size: for a sphere, and for photos without the photo program
    if film_available():
        branches += GPU_FILM
    sink = LIVE_SINK if tone else GPU_SINK
    return description.replace(
        " ! " + PHOTO_VIEW,
        ",framerate=30/1 ! tee name=split split. ! " + LEAKY + sink + branches)


def face_rect(box, front, video, zoom=1.0):
    """A box (x, y, w, h, as fractions) of the upright, zoomed picture in sensor pixels:
    focus_point's inverse of zoom and clockwise rotation, for a whole rectangle."""
    x, y, w, h = box
    x, y = .5 + (x - .5) / zoom, .5 + (y - .5) / zoom
    w, h = w / zoom, h / zoom
    left, top, width, height = FACE_CROPS[front, video]
    return (left + round(y * width), top + round((1 - x - w) * height),
            round(h * width), round(w * height))


def face_control():
    """Whether this userspace can tell the exposure about faces."""
    source = Gst.ElementFactory.make("libcamerasrc")
    return source is not None and source.find_property(FACE_CONTROL) is not None


def raw_ring():
    """Whether the camera source can keep raw frames beside the viewfinder."""
    source = Gst.ElementFactory.make("libcamerasrc")
    return source is not None and source.find_property("raw-ring") is not None


def video_size(quality):
    return {"4K30": (3840, 2160), "720p240": (1280, 720)}.get(quality, (1920, 1080))


def video_description(audio, front=False, kind="video", quality="1080p30", size=None,
                      speed=1, stabiliser=None, gpu=False, faces=False, turn=90):
    source = FRONT_VIDEO_SOURCE if front else VIDEO_SOURCE
    encoder = VIDEO_ENCODER
    if size is not None:
        source = (source.rsplit(" ! ", 1)[0] + " ! video/x-raw,format=NV12,"
                  f"width={size[0]},height={size[1]},framerate={VIDEO_RATES[quality]}/1")
    if quality in VIDEO_LEVELS:
        level, bitrate = VIDEO_LEVELS[quality]
        if quality == "4K30" and OLD_VENUS:
            bitrate //= 2
        encoder = (encoder.replace("level=(string)4", f"level=(string){level}")
                   .replace("video_bitrate=17000000", f"video_bitrate={bitrate}"))
    width, height = video_size(quality)
    retime = leadin = encoded = ""
    # The valve drops everything until the sensor runs steadily (CameraView._count): the
    # camera loses a frame or two while it and the encoder start.
    valve = "valve name=leadin drop=true drop-mode=forward-sticky-events ! "
    preview = VIDEO_VIEW
    if gpu:
        limit = ("videorate drop-only=true ! video/x-raw,framerate=30/1 ! "
                 if VIDEO_RATES[quality] > 30 else "")
        preview = LEAKY + limit + GPU_SINK
    scaled = (f"videocrop name=zoom ! videoscale add-borders=false ! video/x-raw,format=NV12,width={width},"
              f"height={height},pixel-aspect-ratio=1/1 ! ")
    if kind == "timelapse":
        # videorate divides every timestamp by the rate, so most frames are
        # dropped before the scaler. The time before the first picture is no picture: videorate
        # would fill it with copies of that one.
        retime = f"videorate rate={speed} skip-to-first=true ! video/x-raw,framerate=30/1 ! " + scaled
    elif kind == "slowmo":
        # Behind the crop, which copies, a deep queue takes the encoder's start-up stall
        # without holding camera buffers.
        leadin = valve
        rate = VIDEO_RATES[quality]
        retime = (scaled + f"queue max-size-buffers={rate // 2} max-size-bytes=0 max-size-time=0 ! "
                  f"videorate rate={30 / rate} skip-to-first=true ! video/x-raw,framerate=30/1 ! ")
        if quality in VIDEO_LEVELS:
            # The encoder gets memory bandwidth for the rate it is told: with 30 it makes 165 a second
            # of 720p and 73 of 1080p. It also spreads the bitrate over that rate.
            retime += f"capssetter caps=video/x-raw,framerate={rate}/1 join=true replace=false ! "
    else:
        retime = scaled
        if quality in VIDEO_LEVELS:
            # Behind the encoder, which so gets over its start-up stall unrecorded.
            encoded = valve
            retime += "queue max-size-buffers=8 max-size-bytes=0 max-size-time=0 ! "
        # A pause is cut out here (CameraView._cut): behind the stabiliser, which needs every
        # frame, and in front of the encoder.
        retime += "valve name=cut ! "
        if audio:
            audio = audio.replace(" ! ", " ! valve name=cut-sound ! ", 1)
        if quality == "4K30" and OLD_VENUS:
            retime += CAPS_15FPS
    # Keep portrait rotation out of the encoder path. mp4mux consumes the
    # stream orientation tag and writes a track display matrix.
    return (
        f"{source} ! tee name=camera "
        f"camera. ! {preview} "
        # The stabiliser copies each frame at once, so this queue never pins more
        # than four camera buffers.
        "camera. ! queue max-size-buffers=4 max-size-bytes=0 max-size-time=0 ! "
        # Behind it a queue: stabiliser and zoom together take longer than a picture lasts.
        f"{stabiliser + ' ! queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! ' if stabiliser else ''}"
        f"{leadin}{retime}{encoder} ! h264parse ! {encoded}taginject tags=image-orientation=rotate-{turn} ! "
        f"queue ! mux.video_0 {FACE_RECORD if faces else ''}"
        f"{RECORD_STILL if kind == 'video' else ''}"
        # An index after every second keeps a recording playable that a crash or an empty
        # battery cuts short; a clean stop rewrites a normal MP4.
        "mp4mux name=mux fragment-duration=1000 fragment-mode=first-moov-then-finalise ! "
        # A sink that waits for its first buffer holds up the viewfinder until the encoder has
        # started, and behind a closed valve the camera for ever.
        f"filesink name=recording async=false {audio or ''}"
    )


def probe_flags(program):
    """Options named by a helper's --help text. Empty if it is missing or older."""
    if not os.access(program, os.X_OK):
        return frozenset()
    try:
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run([program, "--help"], capture_output=True, text=True,
                                    errors="replace", timeout=3, cwd=cwd)
    except (OSError, subprocess.SubprocessError):
        return frozenset()
    return frozenset(re.findall(r"--[a-z][a-z-]*", result.stdout + result.stderr))


def camera_modes():
    """Video modes beyond the usual 1080p30."""
    modes = {"rear": {}, "front": {}}
    try:
        data = json.loads(VIDEO_MODES.read_text())
        if data["version"] != 1:
            raise ValueError("version")
        for camera, found in modes.items():
            for name, size in data.get(camera, {}).items():
                if (name in VIDEO_RATES and len(size) == 2 and
                        all(isinstance(v, int) and 64 <= v <= 4096 and not v % 2 for v in size)):
                    found[name] = tuple(size)
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        pass
    if not FULL_WIDTH:
        modes["rear"].pop("1080p30", None)
    return modes


def free_space():
    path = photo_directory(create=False)
    while not path.exists():
        path = path.parent
    return shutil.disk_usage(path).free


def memory_available():
    try:
        match = re.search(r"^MemAvailable:\s+(\d+) kB", MEMINFO.read_text(), re.M)
    except OSError:
        return None
    return int(match.group(1)) * 1024 if match else None


def capture_peak(mode, zoom):
    """The most memory the helper of such a photo takes, at 12 MP: at 1x as measured on the phone,
    what zoom changes as measured on a computer. A zoomed photo merges at the size of the sensor's
    pixels and stays below; a zoomed Night Sight keeps what the zoom shows of all its frames."""
    if mode == "night":
        # At 1x the 13 x 460 ms rear plan peaked at 710984 KiB on v24.
        return (729 if zoom < 1.2 else max(729, round(390 + 920 / zoom ** 2))) * MB
    return (710 if mode == "portrait" else 530) * MB


def waiting_peak(zoom):
    """And what it takes until it merges, for up to 6 raw frames, zoomed 13."""
    return (360 if zoom >= 1.2 else 200) * MB


def still_growing(job, peak=None):
    """Memory that a photo helper may yet take, up to peak. One that is not started takes all."""
    pages = 0
    if "process" in job:
        try:
            pages = int(Path(f"/proc/{job['process'].get_identifier()}/statm").read_text().split()[1])
        except (OSError, ValueError, IndexError):
            return 0  # it has ended
    if peak is None:
        peak = capture_peak(job["mode"], job.get("zoom", 1))
    return max(0, peak - pages * os.sysconf("SC_PAGE_SIZE"))


def memory_wanted(jobs, turns):
    """What the photos on their way may yet take together. turns: the photo program merges MERGES
    at a time."""
    waiting, merging = 0, []
    for job in jobs:
        grows = still_growing(job)
        if turns and not (job.get("night") or job.get("effect") or job["mode"] in SWEEPS):
            # Once it says that it has its frames it grows only with its turn.
            waits = 0 if job.get("released") else min(grows, still_growing(job, waiting_peak(job.get("zoom", 1))))
            merging.append(grows - waits)
            grows = waits
        waiting += grows
    return waiting + sum(sorted(merging)[-MERGES:])


def processor_time(process):
    """What a photo helper has computed so far, in clock ticks."""
    try:
        text = Path(f"/proc/{process.get_identifier()}/stat").read_text()
        return sum(map(int, text.rpartition(")")[2].split()[11:13]))
    except (OSError, ValueError):
        return None  # it has ended


def no_huge_pages(off=True):
    """For this program and those it starts from now on. The stock kernel has none. Here khugepaged now
    and then takes the lock of a program's memory, and at the lowest priority it keeps it while the
    photo program has all CPUs: every thread of ours stood still for .13 s, the viewfinder lost frames."""
    PR_SET_THP_DISABLE = 41
    ctypes.CDLL(None).prctl(PR_SET_THP_DISABLE, *map(ctypes.c_ulong, (off, 0, 0, 0)))


@contextmanager
def for_computing():
    """A program started in here may have huge pages: a photo merges .2 s faster with them."""
    no_huge_pages(False)
    try:
        yield
    finally:
        no_huge_pages()


def step_back(process):
    """What only computes gives way to the preview and to the next capture."""
    try:
        for task in Path(f"/proc/{process.get_identifier()}/task").iterdir():
            os.setpriority(os.PRIO_PROCESS, int(task.name), 10)
    except OSError:
        pass  # it has ended


XMP = """<x:xmpmeta xmlns:x="adobe:ns:meta/">
 <rdf:RDF xmlns:rdf="http://www.w3.org/1999/02/22-rdf-syntax-ns#">
  <rdf:Description rdf:about=""
    xmlns:GCamera="http://ns.google.com/photos/1.0/camera/"
    xmlns:Container="http://ns.google.com/photos/1.0/container/"
    xmlns:Item="http://ns.google.com/photos/1.0/container/item/"
    GCamera:MotionPhoto="1" GCamera:MotionPhotoVersion="1"
    GCamera:MotionPhotoPresentationTimestampUs="{timestamp}">
   <Container:Directory>
    <rdf:Seq>
     <rdf:li rdf:parseType="Resource">
      <Container:Item Item:Mime="image/jpeg" Item:Semantic="Primary" Item:Length="0" Item:Padding="0"/>
     </rdf:li>
     <rdf:li rdf:parseType="Resource">
      <Container:Item Item:Mime="video/mp4" Item:Semantic="MotionPhoto" Item:Length="{length}" Item:Padding="0"/>
     </rdf:li>
    </rdf:Seq>
   </Container:Directory>
  </rdf:Description>
 </rdf:RDF>
</x:xmpmeta>"""


def motion_photo(jpeg, mp4, timestamp_us):
    """Android Motion Photo 1.0: XMP container in the JPEG, the MP4 appended."""
    if jpeg[:2] != b"\xff\xd8":
        raise ValueError("Not a JPEG")
    xmp = b"http://ns.adobe.com/xap/1.0/\0" + XMP.format(
        timestamp=int(timestamp_us), length=len(mp4)).encode()
    position = 2
    # Stay behind the JFIF and Exif headers.
    while jpeg[position:position + 2] in (b"\xff\xe0", b"\xff\xe1"):
        position += 2 + struct.unpack(">H", jpeg[position + 2:position + 4])[0]
    segment = b"\xff\xe1" + struct.pack(">H", len(xmp) + 2) + xmp
    return jpeg[:position] + segment + jpeg[position:] + mp4


def set_orientation(path, turn):
    """sunfish-shot always writes Exif orientation 6, a phone held upright. Correct the JPEG
    and its thumbnail, or the DNG, in place for one that was not."""
    if turn == 90:
        return
    with open(path, "r+b") as stream:
        head = stream.read(4096)
        jpeg = head[:2] == b"\xff\xd8"
        order = ">" if jpeg else "<"
        entry = struct.pack(order + "HHI", 274, 3, 1)
        places = [place.start() for place in re.finditer(re.escape(entry), head)]
        if not 1 <= len(places) <= 1 + jpeg:
            log.warning("No orientation to correct in %s", path.name)
        else:
            for place in places:
                stream.seek(place)
                stream.write(struct.pack(order + "HHIH", 274, 3, 1, EXIF_TURNS[turn]))


def beyond_upright(turn):
    """What is left of a photo's turn for a preview picture, which stands upright already."""
    return (turn - 90) % 360 + turn // MIRRORED * MIRRORED


def turned(image, turn):
    if turn % 360:
        image = image.rotate_simple(GdkPixbuf.PixbufRotation(360 - turn % 360))
    return image.flip(True) if turn >= MIRRORED else image


def turned_jpeg(jpeg, turn):
    """An upright preview JPEG, turned clockwise for a phone that lay on its side."""
    if not turn:
        return jpeg
    loader = GdkPixbuf.PixbufLoader()
    loader.write(jpeg)
    loader.close()
    return turned(loader.get_pixbuf(), turn).save_to_bufferv("jpeg", ["quality"], ["92"])[1]


def staging(prefix, directory):
    """A working directory that remove_leftovers may delete after a crash. Only cleanup() removes
    it, never Python by itself at the end: it may hold the only copy of a picture."""
    stage = tempfile.TemporaryDirectory(prefix=prefix, dir=directory, delete=False)
    try:
        (Path(stage.name) / STAGING_MARK).touch()
    except OSError:
        stage.cleanup()
        raise
    return stage


def publish(path, public):
    """Give a finished file its name once it is on the disk: a loss of power would else leave the name
    without the picture. Replaces nothing. The disk takes its time, so not on the GTK thread."""
    with path.open("rb") as stream:
        os.fsync(stream.fileno())
    os.link(path, public)
    folder = os.open(public.parent, os.O_DIRECTORY)
    try:
        os.fsync(folder)
    finally:
        os.close(folder)


@contextmanager
def unseen(public):
    """Where to write a file that nobody shall see half: it gets its name when it is whole."""
    stage = staging(".burst-", public.parent)
    try:
        path = Path(stage.name) / public.name
        path.touch(mode=0o600)
        yield path
    except BaseException:
        stage.cleanup()  # the writer did not finish
        raise
    try:
        publish(path, public)
    except FileExistsError:
        # Choosing the same Top Shot twice is intentional. On any other
        # collision keep both pictures for rescue(), as for a burst.
        if "-TOP-" in public.name and public.read_bytes() == path.read_bytes():
            stage.cleanup()
        raise
    # On a storage failure leave the finished file for remove_leftovers().
    stage.cleanup()


def whole(path):
    """A picture that its helper has finished. sunfish-shot gives its files their names last;
    for the others a JPEG has its end mark. One that cannot be read is not called unfinished."""
    try:
        with path.open("rb") as stream:
            if path.suffix == ".png":
                if stream.read(8) != b"\x89PNG\r\n\x1a\n":
                    return False
                # IHDR, an IDAT and IEND need at least 57 bytes including the signature.
                if stream.seek(0, os.SEEK_END) < 57:
                    return False
                stream.seek(-12, os.SEEK_END)
                return stream.read() == b"\0\0\0\0IEND\xaeB\x60\x82"
            if path.suffix != ".jpg":
                return bool(stream.read(1))
            if stream.read(2) != b"\xff\xd8":
                return False
            stream.seek(-2, os.SEEK_END)
            return stream.read() == b"\xff\xd9"
    except FileNotFoundError:
        return False


def rescue(work):
    """Publish the finished pictures of a working directory that were not published yet. Where
    another file has the name, a picture and its RAW file get a new one together."""
    waiting, saved = {}, []
    for path in sorted(work.iterdir()):
        if path.name.startswith(("Photo-", "Pano-", "Sphere-")) and path.suffix in (".jpg", ".dng", ".png") and whole(path):
            public = work.with_name(path.name)
            if not (public.exists() and path.samefile(public)):
                waiting.setdefault(path.stem, []).append(path)
    for stem, paths in waiting.items():
        name, number = stem, 1
        while any(work.with_name(name + path.suffix).exists() for path in paths):
            number += 1
            name = f"{stem}-{number}"
        for path in paths:
            public = work.with_name(name + path.suffix)
            publish(path, public)
            log.info("Kept %s from %s", public.name, work.name)
            saved.append(public)
    return saved


def clear(stage):
    """Remove a working directory, but never a finished picture: returns what was saved here. What
    cannot be saved now stays in it for a later start."""
    saved = []
    try:
        saved = rescue(Path(stage.name))
        stage.cleanup()
    except OSError:
        log.exception("Could not remove %s", stage.name)
    return saved


def plays(path):
    """Whether a frame of this recording can be read."""
    pipeline = Gst.parse_launch("filesrc name=in ! qtdemux ! video/x-h264 ! appsink name=out")
    pipeline.get_by_name("in").set_property("location", str(path))
    try:
        pipeline.set_state(Gst.State.PAUSED)
        return (pipeline.get_state(5 * Gst.SECOND)[0] == Gst.StateChangeReturn.SUCCESS and
                pipeline.get_by_name("out").emit("try-pull-preroll", 0) is not None)
    finally:
        pipeline.set_state(Gst.State.NULL)


def video_name(path):
    """The name a recording gets, that of its start: its working file has it from then on."""
    stem = re.match(r"\.Video-(\w+-\d{8}-\d{6}-\d{6})-", path.name)
    return stem and stem[1] + ".mp4"


def recovered(path, when):
    """The name that a recording got which nobody finished, or None if it does not play or is
    still running, here or in another camera window."""
    with path.open("rb") as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            return None
        if not plays(path):
            return None
        name = video_name(path) or photo_name(".mp4", "Video-", datetime.fromtimestamp(when))
        destination = path.with_name(name)
        if not (destination.exists() and destination.samefile(path)):  # it has its name already
            publish(path, destination)
        path.unlink()
        return name


def remove_leftovers():
    """After a run that crashed or lost power: recordings get their name, and working files go
    after an hour. Finished pictures among them are published."""
    names = []
    try:
        paths = [path for path in photo_directory(create=False).iterdir()
                 if path.name.startswith((".Video-", ".burst-", ".motion-", ".pano-"))]
    except OSError:
        return names
    for path in paths:
        try:
            status = path.stat()
            video = path.name.startswith(".Video-") and path.suffix == ".partial"
            if video and status.st_size:
                name = recovered(path, status.st_mtime)
                if name:
                    log.info("Recovered %s from %s", name, path.name)
                    names.append(name)
            elif time.time() - status.st_mtime < 3600:
                continue
            elif video:
                path.unlink()
            elif (path / STAGING_MARK).is_file():
                names.extend(picture.name for picture in rescue(path))
                shutil.rmtree(path, ignore_errors=True)
        except OSError:
            log.warning("Left %s as it is", path.name, exc_info=True)
    return names


def write_clip(frames, path, turn=0):
    """Encode (time, jpeg, ...) preview frames into an MP4 with their real spacing."""
    loader = GdkPixbuf.PixbufLoader()
    loader.write(frames[-1][1])
    loader.close()
    image = loader.get_pixbuf()
    kind = "flip-" if turn >= MIRRORED else ""
    pipeline = Gst.parse_launch(
        "appsrc name=src format=time ! jpegdec ! videoconvert ! videoscale add-borders=false ! "
        f"video/x-raw,format=NV12,width={image.get_width() & ~1},height={image.get_height() & ~1},"
        f"pixel-aspect-ratio=1/1 ! {VIDEO_ENCODER} ! h264parse ! "
        f"{f'taginject tags=image-orientation={kind}rotate-{turn % 360} ! ' if turn else ''}"
        "mp4mux ! filesink name=out")
    try:
        pipeline.get_by_name("out").set_property("location", str(path))
        source = pipeline.get_by_name("src")
        source.set_property("caps", Gst.Caps.from_string("image/jpeg,framerate=15/1"))
        pipeline.set_state(Gst.State.PLAYING)
        for index, frame in enumerate(frames):
            buffer = Gst.Buffer.new_wrapped(frame[1])
            buffer.pts = buffer.dts = int((frame[0] - frames[0][0]) * Gst.SECOND)
            following = frames[index + 1][0] if index + 1 < len(frames) else frame[0] + 1 / 15
            buffer.duration = max(1, int((following - frame[0]) * Gst.SECOND))
            source.emit("push-buffer", buffer)
        source.emit("end-of-stream")
        message = pipeline.get_bus().timed_pop_filtered(
            20 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
        if message is None or message.type != Gst.MessageType.EOS:
            raise OSError("Motion clip encoding failed")
    finally:
        pipeline.set_state(Gst.State.NULL)


def save_motion(still, frames, shutter, destination, workdir, turn=0):
    """Publish one Motion Photo without replacing anything. Returns False if the
    clip could not be made, so the caller can publish the plain still."""
    try:
        clip, output = Path(workdir) / "clip.mp4", Path(workdir) / "motion.jpg"
        write_clip(frames, clip, turn)
        data = motion_photo(Path(still).read_bytes(), clip.read_bytes(),
                            (shutter - frames[0][0]) * 1e6)
        fd = os.open(output, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
    except Exception:
        log.exception("Could not build the Motion Photo")
        return False
    publish(output, destination)
    return True


def best_moments(frames, count=5, spacing=0.25):
    """Top Shot candidates, best first. frames: (time, jpeg, face_score)."""
    picked = []
    # ponytail: at equal quality a sharper frame makes a larger JPEG; add a
    # blink/blur measure when the face helper reports more than a box score.
    for frame in sorted(frames, key=lambda f: len(f[1]) * (1 + f[2]), reverse=True):
        if all(abs(frame[0] - other[0]) >= spacing for other in picked):
            picked.append(frame)
            if len(picked) == count:
                break
    return picked


def save_jpeg(pixels, path, turn=0, kind="jpeg", options=(["quality"], ["92"])):
    data, width, height, stride = pixels
    image = GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(data), GdkPixbuf.Colorspace.RGB,
                                            False, 8, width, height, stride)
    image = turned(image, turn)
    path.touch(mode=0o600)
    try:
        if not image.savev(str(path), kind, *options):
            raise OSError("Picture encoding failed")
    except Exception:
        path.unlink()  # half a picture
        raise


class FaceTracker:
    """Stream grey preview frames to sunfish-faces; it prints one JSON line,
    {"faces": [{"box": [x, y, w, h], "score": S}, ...]}, per frame it examines."""

    def __init__(self, on_faces, on_failure, size=FACE_SIZE, front=False, video=False):
        self.on_faces, self.on_failure = on_faces, on_failure
        self.size, self.front, self.video = size, front, video  # what its frames show
        self.stopped = False
        self.frames = queue.Queue(maxsize=1)
        # When the last two frames were taken. A frame is larger than the pipe, so while one is
        # examined at most the next is on its way: an answer is not about an older one.
        self.taken = deque(maxlen=2)
        width, height = size
        self.process = subprocess.Popen(
            [FACES_PROGRAM, "--width", str(width), "--height", str(height),
             "--format", "gray", "--rotate", "auto"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        for target in (self._write, self._read):
            threading.Thread(target=target, name="camera-faces", daemon=True).start()

    def submit(self, frame):
        try:
            self.frames.put_nowait((time.monotonic(), frame))
        except queue.Full:
            pass

    def _write(self):
        try:
            while not self.stopped and self.process.poll() is None:
                try:
                    when, frame = self.frames.get(timeout=0.1)
                except queue.Empty:
                    continue
                self.taken.append(when)
                self.process.stdin.write(frame)
                self.process.stdin.flush()
        except (OSError, ValueError):
            pass  # the reader reports a helper that went away
        finally:
            try:
                self.process.stdin.close()
            except OSError:
                pass

    def _read(self):
        width, height = self.size
        try:
            for line in self.process.stdout:
                boxes, best = [], 0.0
                for face in json.loads(line)["faces"]:
                    x, y, w, h = face["box"]
                    left, top = max(0, x / width), max(0, y / height)
                    right, bottom = min(1, (x + w) / width), min(1, (y + h) / height)
                    if left < right and top < bottom:
                        boxes.append((left, top, right - left, bottom - top))
                        best = max(best, float(face.get("score", 0)))
                GLib.idle_add(self.on_faces, self, boxes, best, self.taken[0])
        except (OSError, ValueError, TypeError, KeyError):
            log.warning("Face detection sent an unreadable reply", exc_info=True)
        finally:
            self.process.kill()
            self.process.wait()
            if not self.stopped:
                GLib.idle_add(self.on_failure, self)

    def stop(self):
        self.stopped = True
        self.process.kill()


def photo_directory(create=True):
    pictures = GLib.get_user_special_dir(GLib.UserDirectory.DIRECTORY_PICTURES)
    directory = (Path(pictures) if pictures else Path.home() / "Pictures") / "Camera"
    if create:
        directory.mkdir(parents=True, exist_ok=True)
    return directory


def photo_name(extension, prefix="Photo-", when=None):
    return prefix + (when or datetime.now()).strftime("%Y%m%d-%H%M%S-%f") + extension


def taken_at(path):
    """To sort files of ours by their time, and those of others before them."""
    stamp = re.match(r"\w+-(\d{8}-\d{6}-\d{6}.*)", path.stem)
    return bool(stamp), stamp[1] if stamp else path.name


def pipeline_description():
    """Apply an optional manual startup WB pair to the fixed camera pipeline."""
    value = os.environ.get("BENGALOS_CAMERA_COLOUR_GAINS")
    if value is None:
        return PIPELINE
    parts = value.split(",")
    if len(parts) != 2:
        raise ValueError("Colour gains must contain two comma-separated numbers")
    try:
        gains = tuple(float(part) for part in parts)
    except ValueError as error:
        raise ValueError("Colour gains must contain two numbers") from error
    if any(not math.isfinite(gain) or not 0.25 <= gain <= 8.0 for gain in gains):
        raise ValueError("Colour gains must be finite numbers between 0.25 and 8.0")
    # libcamerasrc exposes a GstValueArray of two floats, ordered red then blue.
    array = ",".join(f"(float){gain:.9g}" for gain in gains)
    source, remaining = PIPELINE.split(" ! ", 1)
    return f'{source} awb-enable=false colour-gains="<{array}>" ! {remaining}'


def sample_pixels(sample):
    """Copy a packed RGB sample, including its actual row stride."""
    info = GstVideo.VideoInfo.new_from_caps(sample.get_caps())
    if info is None or info.finfo.name != "RGB":
        raise ValueError("The viewfinder did not receive an RGB image")
    buffer = sample.get_buffer()
    meta = GstVideo.buffer_get_video_meta(buffer)
    offset = meta.offset[0] if meta else info.offset[0]
    stride = meta.stride[0] if meta else info.stride[0]
    size = stride * info.height
    if stride < info.width * 3 or offset + size > buffer.get_size():
        raise ValueError("The viewfinder image is incomplete")
    return buffer.extract_dup(offset, size), info.width, info.height, stride


def frame_pixels(sample, crop):
    """A raw camera frame as packed RGB, without the (left, right, top, bottom) edges."""
    pipeline = Gst.parse_launch(
        "appsrc name=src format=time ! videocrop name=crop ! videoconvert ! "
        "video/x-raw,format=RGB ! appsink name=out sync=false")
    try:
        for side, size in zip(("left", "right", "top", "bottom"), crop):
            pipeline.get_by_name("crop").set_property(side, size)
        pipeline.set_state(Gst.State.PLAYING)
        pipeline.get_by_name("src").emit("push-sample", sample)
        pipeline.get_by_name("src").emit("end-of-stream")
        return sample_pixels(pipeline.get_by_name("out").emit("try-pull-sample", 5 * Gst.SECOND))
    finally:
        pipeline.set_state(Gst.State.NULL)


def pixel_texture(pixels):
    data, width, height, stride = pixels
    return Gdk.MemoryTexture.new(width, height, Gdk.MemoryFormat.R8G8B8,
                                 GLib.Bytes.new(data), stride)


class Viewfinder(GObject.Object, Gdk.Paintable):
    """The sink's frames, turned upright, zoomed and shadow-lifted by the renderer.

    turn: degrees clockwise beyond the portrait picture, for a window that lies on its side.
    mirror: left and right exchanged, as in a mirror. part: the centred share of the sensor's
    width and height to show."""

    def __init__(self, frames, zoom=1.0, gamma=1.0, turn=0, mirror=False, part=(1, 1)):
        super().__init__()
        self.frames, self.zoom, self.gamma = frames, zoom, gamma
        self.turn, self.mirror, self.part = turn, mirror, part
        frames.connect("invalidate-contents", lambda *_: self.invalidate_contents())
        frames.connect("invalidate-size", lambda *_: self.invalidate_size())

    def set_view(self, zoom, gamma, turn=0, mirror=False, part=(1, 1)):
        resized = (turn, part) != (self.turn, self.part)
        self.zoom, self.gamma = zoom, gamma
        self.turn, self.mirror, self.part = turn, mirror, part
        if resized:
            self.invalidate_size()
        self.invalidate_contents()

    def upright(self):
        """The size of the portrait picture: the sensor's width is its height."""
        return (round(self.frames.get_intrinsic_height() * self.part[1]),
                round(self.frames.get_intrinsic_width() * self.part[0]))

    def get_width(self):
        return self.upright()[self.turn % 180 != 0]

    def get_height(self):
        return self.upright()[self.turn % 180 == 0]

    do_get_intrinsic_width = get_width
    do_get_intrinsic_height = get_height

    def do_snapshot(self, snapshot, width, height):
        snapshot.save()
        snapshot.push_clip(Graphene.Rect().init(0, 0, width, height))
        if self.gamma != 1:
            curve = Gsk.ComponentTransfer.new_gamma(1, 1 / self.gamma, 0)
            snapshot.push_component_transfer(curve, curve, curve,
                                             Gsk.ComponentTransfer.new_identity())
        snapshot.translate(Graphene.Point().init(width / 2, height / 2))
        if self.turn % 180:
            width, height = height, width
        width, height = width / self.part[1], height / self.part[0]
        if self.mirror:  # across the portrait picture's width
            snapshot.rotate(self.turn)
            snapshot.scale(-1, 1)
            snapshot.rotate(90)
        else:
            snapshot.rotate(90 + self.turn)
        snapshot.scale(self.zoom, self.zoom)
        snapshot.translate(Graphene.Point().init(-height / 2, -width / 2))
        self.frames.snapshot(snapshot, height, width)
        if self.gamma != 1:
            snapshot.pop()
        snapshot.pop()
        snapshot.restore()


class CameraView:
    """Own a single pipeline; all UI callbacks run in the GTK main context."""

    def __init__(self, on_state, on_frame, on_moment=None, on_face_frame=None,
                 on_warning=None, on_lost=None, on_unseen=None):
        self.on_state = on_state
        self.on_lost = on_lost  # may finish a recording whose camera failed
        self.on_unseen = on_unseen  # finishes one that the viewfinder never showed
        self.on_frame = on_frame
        self.on_moment = on_moment
        self.on_face_frame = on_face_frame
        self.on_warning = on_warning
        self.face_frames = False  # add the face branch to photo previews
        self.faces = False
        self.zoom = 1.0
        self.look = (0, False, (1, 1))  # Viewfinder's turn, mirror and part
        self.shadows = 0
        self.moments = False
        self.film = None
        self.ring = 0         # raw frames to keep beside the photo preview
        self.tone = False     # give the photo preview the tones of the photo
        self.toned = True     # wanted now
        self.night = False    # for Night Sight
        self.pixels = None
        self.gpu = False      # prefer the GPU viewfinder
        self.live = False     # the running pipeline uses it
        self.fallback = False  # running on the CPU because it did not start
        self.gpu_at_fault = self.again = False
        self.finishing = False
        self.trouble = ""
        self.deaf = False
        self.viewfinder = None
        self.frames = 0
        self.still_callback = None
        self.still_when = None  # end of the readout of the last one, CLOCK_BOOTTIME
        self.request = self.retry = None
        self.source_times = [0, 0, 0]  # buffers, first and last timestamp
        self.rate = 0  # what a recording asked for; its missing and written frames:
        self.missing = self.longest = self.written = 0
        self.crops_due = set()
        self.fit = video_size("1080p30")  # what a recording encodes
        self.leadin = None  # the slow motion valve, until it opens
        self.steady_since = self.source_step = 0
        self.opened = 0  # when the first picture of the file was taken
        self.heard = None  # its running time: the sound starts there
        self.lag = 0  # how long its first picture had waited and been encoded, in seconds
        self.pauses = []  # [from, to] in running time; to is None while it lasts
        self.pipeline = None
        self.bus = None
        self.watch = 0
        self.timer = 0
        self.generation = 0
        self.sample = None
        self.lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.stopping = False
        self.ev_thirds = 0
        self.focus = None
        self.held = None  # exposure time, gain, brightness and camera of the padlock
        self.fixed = None  # dioptres: where the lens stays, for a place too dark to focus on

    def _search(self, held):
        """The lens: at the fixed distance, held where it is (AfModeAuto without a trigger) or automatic."""
        self.set_sensor("af-mode", "manual" if self.fixed is not None else "auto" if held else "continuous")
        if self.fixed is not None:
            self.set_sensor("lens-position", str(self.fixed))

    def fix_lens(self, distance):
        if distance != self.fixed:
            self.fixed = distance
            self._search(self.held is not None)

    def hold(self, on, front):
        """The padlock: the lens and the exposure stay as they are. The slider still acts."""
        self.held = (self.sensor_value("exposure-time"), self.sensor_value("analogue-gain"),
                     self.ev_thirds, front) if on else None
        self.set_sensor("ae-enable", "false" if on else "true")
        if not front:
            self._search(on)

    def _hold_again(self):
        """The camera was started anew, where nothing is left of what was held: the same
        exposure, and one search in the same place."""
        self.set_sensor("ae-enable", "false")
        self._expose()
        sensor = self._element("sensor")
        if not self.held[3] and sensor is not None and sensor.find_property("af-trigger"):
            self._search(True)
            self.set_sensor("af-trigger", "start")

    def _expose(self):
        """The held exposure, moved by the slider: the camera's own control of it does nothing
        while the automatic is off."""
        shutter, gain, thirds, _front = self.held
        if not shutter or not gain:
            return  # the camera does not tell
        light = shutter * gain * 2 ** ((self.ev_thirds - thirds) / 3)
        if self.request[1] is not None:
            shutter = min(shutter, 1e6 / self.rate)
        gain = min(max(8, gain), max(1, light / shutter))
        self.set_sensor("exposure-time", str(round(light / gain)))
        self.set_sensor("analogue-gain", f"{gain:.3f}")

    def set_focus(self, point, video):
        if self.pipeline is not None and not self.stopping:
            sensor = self.pipeline.get_by_name("sensor")
            if sensor is not None:
                # The GI overrides for nested GstValueArrays are optional.
                rect = ("<<" + ",".join(map(str, focus_window(point, video))) + ">>"
                        if point is not None else "<>")
                Gst.util_set_object_arg(sensor, "af-windows", rect)
                Gst.util_set_object_arg(sensor, "af-metering", "windows" if point else "auto")
        self.focus = point

    def set_sensor(self, name, value):
        """A control of the running camera, where the installed element has it."""
        sensor = self._element("sensor")
        if sensor is not None and sensor.find_property(name):
            Gst.util_set_object_arg(sensor, name, value)

    def sensor_value(self, name):
        """What the running camera reports, or None where the element does not tell."""
        sensor = self._element("sensor")
        if sensor is None or not sensor.find_property(name):
            return None
        value = sensor.get_property(name)
        return round(value, 3) if isinstance(value, float) else int(value)

    def set_exposure(self, thirds):
        if self.pipeline is not None and not self.stopping:
            sensor = self.pipeline.get_by_name("sensor")
            if sensor is not None:
                sensor.set_property("exposure-value", thirds / 3)
        self.ev_thirds = thirds
        if self.held:
            self._expose()

    def _element(self, name):
        if self.pipeline is None or self.stopping:
            return None
        return self.pipeline.get_by_name(name)

    def _gamma(self):
        if self.tone and self.toned and self._element("tone") is not None:
            return 1.0  # done there
        return 1.0 + self.shadows / 3 * 0.35

    def _show(self):
        if self.viewfinder is not None:
            self.viewfinder.set_view(*self._viewing())

    def _viewing(self):
        turn, mirror, part = self.look
        if self.request[1] is not None:
            part = (1, 1)  # a recording's frames are what is recorded
        zoom = 1 if self._element("tone") is not None else self.zoom  # done there
        return zoom, self._gamma(), turn, mirror, part

    def set_look(self, *look):
        if look != self.look:
            self.look = look
            self._show()

    def _set_tone(self):
        tone = self._element("tone")
        if tone is not None:
            tone.set_property("shadows", max(-1.0, min(1.0, self.shadows / 6)))
            tone.set_property("zoom", max(1.0, self.zoom))
            tone.set_property("night", self.night)
            tone.set_property("active", self.tone and self.toned)
            self.set_sensor("live-tone", str(self.tone and self.toned))

    def _tell_focus(self):
        """What stock's focus goes by beside the picture."""
        self.set_sensor("night-sight", str(self.night))
        self.set_sensor("zoom-ratio", f"{max(1.0, self.zoom):.3f}")

    def set_toned(self, wanted, night):
        if (wanted, night) != (self.toned, self.night):
            self.toned, self.night = wanted, night
            self._tell_focus()
            self.set_shadows(self.shadows)

    def set_zoom(self, zoom):
        self.zoom = zoom
        self._tell_focus()
        self._set_tone()
        self._show()
        for name in CROPS:
            crop = self._element(name)
            if crop is not None and name not in self.crops_due:
                self.crops_due.add(name)
                crop.get_static_pad("sink").add_probe(Gst.PadProbeType.BUFFER, self._zoom_due, crop)

    def _zoom_due(self, pad, _info, crop):
        """In the stream's own thread, before its next picture. From another thread the four
        sides could change while the elements agree on a size: "not negotiated", camera stopped."""
        self.crops_due.discard(crop.get_name())
        caps = pad.get_current_caps()
        if caps is not None:
            self._crop(crop, caps)
        return Gst.PadProbeReturn.REMOVE

    def sides(self, crop, caps):
        """What the zoom cuts off: left, right, top, bottom."""
        structure, cuts = caps.get_structure(0), []
        # Recording at 1x cuts the sensor frame to the encoder's size, so nothing is
        # scaled: scaling cannot keep up with 120 fps. A much larger frame is scaled, or a
        # fifth of the view would be lost.
        exact = self.zoom == 1 and crop.get_name() == "zoom" and self.request[1] is not None
        for size, fit in zip((structure.get_value("width"), structure.get_value("height")), self.fit):
            cuts += [max(0, size - fit) // 2 if exact and size < 1.1 * fit else int(size * (1 - 1 / self.zoom) / 2) & ~1] * 2
        return cuts

    def _crop(self, crop, caps):
        for side, cut in zip(("left", "right", "top", "bottom"), self.sides(crop, caps)):
            crop.set_property(side, cut)

    def _zoom_caps(self, _pad, info, crop):
        # Crop before the first buffer of a new stream is negotiated.
        event = info.get_event()
        if event.type == Gst.EventType.CAPS:
            self._crop(crop, event.parse_caps())
        return Gst.PadProbeReturn.OK

    def set_shadows(self, thirds):
        """The live HDR+ does what the photo does. Without it an approximation."""
        self.shadows = thirds
        self._set_tone()
        self._show()
        for name in CURVES:
            element = self._element(name)
            if element is not None:
                element.set_property("gamma", self._gamma())

    def set_moments(self, wanted):
        self.moments = wanted
        valve = self._element("momentvalve")
        if valve is not None:
            valve.set_property("drop", not wanted)

    def set_film(self, callback):
        """callback(jpeg, when, size) gets every frame, on the streaming thread; None stops."""
        self.film = callback
        valve = self._element("filmvalve")
        if valve is not None:
            valve.set_property("drop", callback is None)

    @staticmethod
    def _read_at(sink, buffer):
        """The end of a picture's readout on the clock of the motion sensor."""
        age = sink.get_clock().get_time() - sink.get_base_time() - buffer.pts
        return time.clock_gettime_ns(time.CLOCK_BOOTTIME) - age

    def _film_frame(self, sink, generation):
        sample, callback = sink.emit("pull-sample"), self.film
        if generation == self.generation and not self.stopping and callback:
            buffer, structure = sample.get_buffer(), sample.get_caps().get_structure(0)
            callback(buffer.extract_dup(0, buffer.get_size()), self._read_at(sink, buffer),
                     (structure.get_value("width"), structure.get_value("height")))
        return Gst.FlowReturn.OK

    def hold_3a(self, hold):
        """Keep exposure, white balance and focus as they are now, or let them go again."""
        padlock = hold or self.held is not None
        self.set_sensor("ae-enable", "false" if padlock else "true")
        if not os.environ.get("BENGALOS_CAMERA_COLOUR_GAINS"):
            self.set_sensor("awb-enable", "false" if hold else "true")
        self._search(padlock)

    def light(self, on):
        """The flash goes on in the running viewfinder: one focus search in its light. Off: as before."""
        self.set_sensor("torch", "true" if on else "false")  # it has a lens shading of its own
        self.set_sensor("frame-duration-limits", "<33333,33333>" if on else "<33333,66666>")
        self.set_sensor("ae-enable", "false" if self.held else "true")
        self._search(on or self.held is not None)
        if on:
            self.set_sensor("af-trigger", "start")

    def set_faces(self, wanted):
        self.faces = wanted
        valve = self._element("facevalve")
        if valve is not None:
            valve.set_property("drop", not wanted)

    def _face_frame(self, sink, generation):
        sample = sink.emit("pull-sample")
        if generation == self.generation and not self.stopping and self.on_face_frame:
            buffer = sample.get_buffer()
            data, meta = buffer.extract_dup(0, buffer.get_size()), GstVideo.buffer_get_video_meta(buffer)
            width, height = FACE_SIZE
            line = meta.stride[0] if meta is not None else width
            if line != width:  # the GPU pads its lines, the helper wants none
                data = b"".join(data[i:i + width] for i in range(0, line * height, line))
            self.on_face_frame(data)
        return Gst.FlowReturn.OK

    def _moment(self, sink, generation):
        sample = sink.emit("pull-sample")
        if generation == self.generation and not self.stopping and self.on_moment:
            buffer = sample.get_buffer()
            self.on_moment(time.monotonic(), buffer.extract_dup(0, buffer.get_size()))
        return Gst.FlowReturn.OK

    def take_raw(self, count, to=None):
        """A socket with the latest raw frames, or None. They go back when it is closed.
        to: send them through this one instead, and say whether there were any."""
        sensor = self._element("sensor")
        if not self.ring or sensor is None or not sensor.find_property("raw-ring"):
            return None
        if to is not None:
            return sensor.emit("take-raw", to.fileno(), count) > 0
        try:
            ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        except OSError as error:
            log.error("No socket for the raw frames: %s", error)
            return None
        with ours:
            sent = sensor.emit("take-raw", ours.fileno(), count)
        if sent > 0:
            return theirs
        theirs.close()
        log.warning("No raw frames beside the viewfinder (%d)", sent)
        return None

    def grab(self, callback):
        """Hand callback the full-size upright pixels of what the viewfinder shows, or while
        recording a copy of a camera frame as it is."""
        self.still_when = None
        if not self.live and self.request[1] is None:
            callback(self.pixels)
            return
        with self.lock:
            self.still_callback = callback
        valve = self._element("stillvalve")
        if valve is not None:
            valve.set_property("drop", False)

    def _still(self, sink, valve):
        sample = sink.emit("pull-sample")
        if callback := self._still_wanted(valve):
            self.still_when = self._read_at(sink, sample.get_buffer())
            GLib.idle_add(self._still_ready, sample, callback)
        return Gst.FlowReturn.OK

    def _record_still(self, _sink, buffer, pad, valve):
        if callback := self._still_wanted(valve):
            sample = Gst.Sample.new(buffer.copy_deep(), pad.get_current_caps(), None, None)
            GLib.idle_add(self._still_ready, sample, callback)

    def _still_wanted(self, valve):
        with self.lock:
            callback, self.still_callback = self.still_callback, None
        if callback:
            # Shut here, so a late frame can never answer the next request.
            valve.set_property("drop", True)
        return callback

    def _still_ready(self, sample, callback):
        try:
            pixels = sample if self.request[1] is not None else sample_pixels(sample)
        except Exception:
            log.exception("Could not copy the camera image")
            pixels = None
        callback(pixels)
        return GLib.SOURCE_REMOVE

    def _gpu_frame(self, frames, generation):
        if (generation == self.generation and not self.stopping and
                frames.get_intrinsic_width() > 0):
            self.frames += 1
            self.again = self.gpu_at_fault = False
            self.on_frame(self.viewfinder)

    def _fall_back(self, why, element=None):
        """Once more with the GPU when the camera itself gave nothing, else on the CPU."""
        sensor = not self.source_times[0] and (element is None or not element.numsinkpads)
        again = sensor and not self.again
        self.gpu_at_fault = self.gpu_at_fault or not sensor
        log.warning("The GPU viewfinder did not start (%s); trying %s", why,
                    "again" if again else "the CPU path")
        if self.request[1] is not None and self.written and self.on_unseen:
            # The file is good, only the picture on the screen is missing. Starting again
            # would overwrite it: the window ends this one and records on in a new file.
            self.gpu = self.live = False
            self.on_unseen(element is not None)
            return
        request = self.request
        self.stop()
        self.again, self.retry = again, (*request, not again)

    def _watch_frames(self, generation, seen, quiet=0):
        """Every five seconds: has the camera started, and does it still run?"""
        if generation != self.generation or self.stopping:
            return GLib.SOURCE_REMOVE
        painted, count = self.frames, self.source_times[0]
        diag.event("preview", painted_fps=round((painted - seen[0]) / 5, 1),
                   sensor_fps=round((count - seen[1]) / 5, 1), gpu=self.live,
                   **{name: value for name in ("exposure-time", "analogue-gain", "lens-position")
                      if (value := self.sensor_value(name)) is not None})
        if not painted:
            if self.live:
                self._fall_back("no frames")
                return GLib.SOURCE_REMOVE
            if quiet:
                self.stop("The camera sent no picture. Tap Start to try again.")
                return GLib.SOURCE_REMOVE
        quiet = quiet + 1 if count == seen[1] or not painted else 0
        if quiet == 2:
            log.error("The camera stopped sending pictures")
            self._lost("The camera stopped sending pictures. Tap Start to try again.")
        GLib.timeout_add_seconds(5, self._watch_frames, generation, (painted, count), quiet)
        return GLib.SOURCE_REMOVE

    def _lost(self, message):
        if self.finishing:
            return
        if not (self.request[1] is not None and self.frames and self.on_lost and self.on_lost()):
            self.stop(message)

    def _count(self, _pad, info):
        buffer = info.get_buffer()
        if buffer.pts != Gst.CLOCK_TIME_NONE:
            if not self.source_times[0]:
                self.source_times[1] = self.steady_since = buffer.pts
                if self.leadin is None:
                    self.opened, self.heard = time.monotonic(), buffer.pts
            elif buffer.pts - self.source_times[2] > 1.5 * self.source_step:
                self.steady_since = buffer.pts  # a frame is missing
            if self.source_times[0]:
                self.source_step = buffer.pts - self.source_times[2]
                self.longest = max(self.longest, self.source_step)
                if self.rate:
                    steps = round(self.source_step * self.rate / Gst.SECOND)
                    self.missing += max(0, steps - 1)
            self.source_times[0] += 1
            self.source_times[2] = buffer.pts
            valve = self.leadin
            # Open after half a second without a gap; after 3 s regardless.
            if valve is not None and (buffer.pts - self.steady_since >= Gst.SECOND // 2 or
                                      buffer.pts - self.source_times[1] >= 3 * Gst.SECOND):
                if not self.leadin_asked:
                    self.leadin_asked = True
                    # From now on, by the time a picture is taken and a sound is heard: an encoder
                    # that is slow to start still has older pictures, and their sound is gone.
                    self.heard = self.pipeline.get_current_running_time()
                    sink = valve.get_static_pad("sink")
                    sink.add_probe(Gst.PadProbeType.BUFFER, self._lead_in, valve)
                    sink.push_event(GstVideo.video_event_new_upstream_force_key_unit(
                        self.heard, True, 0))
        return Gst.PadProbeReturn.OK

    def _lead_in(self, pad, info, valve):
        """Open on a key frame, which the file has to start with. Raw frames all count as one."""
        if info.get_buffer().has_flags(Gst.BufferFlags.DELTA_UNIT):
            return Gst.PadProbeReturn.OK
        taken = pad.get_sticky_event(Gst.EventType.SEGMENT, 0).parse_segment().to_running_time(
            Gst.Format.TIME, info.get_buffer().pts)
        if taken < self.heard:
            return Gst.PadProbeReturn.OK
        self.lag = (self.pipeline.get_current_running_time() - taken) / Gst.SECOND
        self.opened = time.monotonic() - self.lag
        self.leadin = None
        valve.set_property("drop", False)
        return Gst.PadProbeReturn.REMOVE

    def _hear(self, _pad, info):
        """No sound from before the first picture."""
        buffer = info.get_buffer()
        return (Gst.PadProbeReturn.DROP if self.heard is None or buffer.pts < self.heard
                else Gst.PadProbeReturn.OK)

    def pause(self):
        """Leave out what the camera and the microphone deliver from now on."""
        if not self.pauses:
            for name in ("cut", "cut-sound"):
                cut = self._element(name)
                if cut is not None:
                    cut.get_static_pad("sink").add_probe(
                        Gst.PadProbeType.BUFFER, self._cut, cut.get_static_pad("src"),
                        name == "cut-sound")
        self.pauses = self.pauses + [[self.pipeline.get_current_running_time(), None]]

    def go_on(self):
        self.pauses[-1][1] = self.pipeline.get_current_running_time()

    def _cut(self, _pad, info, after, sound):
        """Picture and sound go by the same times, so they stay together. An offset closes the
        gap; it is moved in whole pauses, before the first buffer that needs it."""
        buffer, gone = info.get_buffer(), 0
        when = until = buffer.pts
        # Sound that reaches into the pause would overlap the rest. Of the pictures only the
        # time counts: without the last one the gap could be three pictures long.
        if sound and buffer.duration != Gst.CLOCK_TIME_NONE:
            until += buffer.duration
        for start, end in self.pauses:
            if until > start:
                if end is None or when < end:
                    return Gst.PadProbeReturn.DROP
                gone += end - start
        if after.get_offset() != -gone:
            after.set_offset(-gone)
        return Gst.PadProbeReturn.OK

    def _count_written(self, _pad, _info):
        self.written += 1
        return Gst.PadProbeReturn.OK

    @staticmethod
    def _keep_format(_pad, info):
        """The formats are fixed. A crop that changes one side at a time asks the source to
        negotiate again, which stops a real camera, or fails on the half-made crop."""
        return (Gst.PadProbeReturn.DROP if info.get_event().type == Gst.EventType.RECONFIGURE
                else Gst.PadProbeReturn.OK)

    def source_rate(self):
        count, first, last = self.source_times
        return (count - 1) * Gst.SECOND / (last - first) if count > 1 and last > first else 0

    def start(self, description=None, output=None, cpu=False):
        """description is a launch string, or a function of "use the GPU"."""
        if self.pipeline is not None or self.stopping:
            return
        self.request = (description, output)
        self.fallback = cpu
        gpu = self.gpu and not cpu
        self.generation += 1
        generation = self.generation
        self.on_state("starting", "Opening camera…")
        try:
            if callable(description):
                description = description(gpu)
            if description is None:
                description = pipeline_description()
            if output is None and gpu and PHOTO_VIEW in description:
                description = gpu_photo(description, self.face_frames, self.tone)
            elif output is None and "tee name=split" in description:
                if moments_available():
                    description += MOMENT_VIEW + (FACE_VIEW if self.face_frames else "")
                if film_available():
                    description += FILM_VIEW
            pipeline = Gst.parse_launch(description)
            if output is not None:
                # Filenames never enter the GStreamer description.
                pipeline.get_by_name("recording").set_property("location", str(output))
            paintable = pipeline.get_by_name("paintable")
            sink = paintable or pipeline.get_by_name("viewfinder")
            if sink is None:
                raise ValueError("Missing viewfinder")
            self.pipeline = pipeline
            self.live = paintable is not None
            self.frames = 0
            self.finishing, self.trouble, self.deaf = False, "", False
            self.pixels = None
            self.source_times = [0, 0, 0]
            self.missing = self.longest = self.written = 0
            self.lag = 0  # a pipeline without a lead-in never calls _lead_in
            self.pauses = []
            self.opened, self.heard = 0, None
            self.leadin, self.leadin_asked = pipeline.get_by_name("leadin"), False
            sensor = pipeline.get_by_name("sensor")
            if output is None and sensor is not None and sensor.find_property("frame-duration-limits"):
                # Photo preview: 30 fps, down to 15 when the exposure needs longer. The
                # caps alone pin one rate.
                Gst.util_set_object_arg(sensor, "frame-duration-limits", "<33333,66666>")
            if output is None and self.ring and sensor is not None and sensor.find_property("raw-ring"):
                sensor.set_property("raw-ring", self.ring)
            self._tell_focus()
            tone = pipeline.get_by_name("tone")
            if tone is not None:
                front = FRONT_ID in description
                tone.set_property("look", str(IPA_FILES / LIVE_LOOKS[front, bool(self.ring)]))
                tone.set_property("front", front)
                self._set_tone()
            self.crops_due.clear()
            for name in CROPS:
                crop = pipeline.get_by_name(name)
                if crop is not None:
                    crop.get_static_pad("sink").add_probe(Gst.PadProbeType.EVENT_DOWNSTREAM,
                                                          self._zoom_caps, crop)
            sources = []
            pipeline.iterate_sources().foreach(sources.append)
            for source in sources:
                # Behind the source: its own pad would take note before any probe.
                source.get_static_pad("src").get_peer().add_probe(
                    Gst.PadProbeType.EVENT_UPSTREAM, self._keep_format)
            source = sensor or sources[0]
            source.get_static_pad("src").add_probe(Gst.PadProbeType.BUFFER, self._count)
            sound = pipeline.get_by_name("cut-sound")
            if sound is not None:
                sound.get_static_pad("sink").add_probe(Gst.PadProbeType.BUFFER, self._hear)
            mux = pipeline.get_by_name("mux")
            if mux is not None:
                mux.get_static_pad("video_0").add_probe(Gst.PadProbeType.BUFFER, self._count_written)
            moments = pipeline.get_by_name("moments")
            if moments is not None:
                moments.set_property("emit-signals", True)
                moments.connect("new-sample", self._moment, generation)
                self.set_moments(self.moments)
            film = pipeline.get_by_name("film")
            if film is not None:
                film.set_property("emit-signals", True)
                film.connect("new-sample", self._film_frame, generation)
                self.set_film(self.film)
            face_sink = pipeline.get_by_name("facesink")
            if face_sink is not None:
                face_sink.set_property("emit-signals", True)
                face_sink.connect("new-sample", self._face_frame, generation)
                self.set_faces(self.faces)
            still = pipeline.get_by_name("still")
            if still is not None and output is not None:
                still.connect("handoff", self._record_still, pipeline.get_by_name("stillvalve"))
            elif still is not None:
                still.set_property("emit-signals", True)
                still.connect("new-sample", self._still, pipeline.get_by_name("stillvalve"))
            if self.shadows:
                self.set_shadows(self.shadows)
            if self.focus is not None:
                self.set_focus(self.focus, output is not None)
            if self.fixed is not None:
                self._search(self.held is not None)
            if self.ev_thirds:
                self.set_exposure(self.ev_thirds)
            if self.held:
                self._hold_again()
            if self.live:
                frames = paintable.get_property("paintable")
                self.viewfinder = Viewfinder(frames, *self._viewing())
                frames.connect("invalidate-contents", self._gpu_frame, generation)
            else:
                sink.set_property("emit-signals", True)
                sink.connect("new-sample", self._sample, generation)
                self.timer = GLib.timeout_add(66, self._redraw)
            GLib.timeout_add_seconds(5, self._watch_frames, generation, (0, 0))
            self.bus = pipeline.get_bus()
            self.bus.add_signal_watch()
            self.watch = self.bus.connect("message", self._message)
            threading.Thread(target=self._play, args=(pipeline, generation),
                             name="camera-start").start()
        except ValueError:
            log.exception("Invalid camera settings")
            self.stop("Camera settings are invalid. Check the colour gains and try again.")
        except Exception:
            log.exception("Could not create the camera pipeline")
            if gpu and self.pipeline is None:
                self.start(*self.request, cpu=True)
            elif gpu:
                self._fall_back("pipeline setup")
            else:
                self.stop("Couldn’t open the camera. Close other camera apps and try again.")

    def _play(self, pipeline, generation):
        try:
            with self.state_lock:
                if generation != self.generation:
                    return
                failed = pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE
        except Exception:
            log.exception("Could not start the camera")
            failed = True
        if failed:
            GLib.idle_add(self._start_failed, generation)

    def _start_failed(self, generation):
        if generation == self.generation and not self.stopping:
            if self.live:
                self._fall_back("state change")
            else:
                self.stop("Couldn’t start the camera. Close other camera apps and try again.")
        return GLib.SOURCE_REMOVE

    def _sample(self, sink, generation):
        sample = sink.emit("pull-sample")
        with self.lock:
            if generation == self.generation and not self.stopping:
                self.sample = sample
        return Gst.FlowReturn.OK

    def _redraw(self):
        with self.lock:
            sample, self.sample = self.sample, None
        if sample is not None:
            try:
                self.pixels = sample_pixels(sample)
                self.frames += 1
                self.again = False
                if self.fallback and self.gpu_at_fault:
                    self.gpu = False  # the camera works, so the GPU path was at fault
                self.on_frame(pixel_texture(self.pixels))
            except Exception:
                log.exception("Could not display the camera image")
                self.timer = 0
                self.stop("Couldn’t display the camera image. Tap Start to try again.")
                return GLib.SOURCE_REMOVE
        return GLib.SOURCE_CONTINUE

    def _message(self, _bus, message):
        if self.stopping or _bus != self.bus:
            return
        if message.type == Gst.MessageType.ERROR:
            error, debug = message.parse_error()
            log.error("Camera error: %s; %s", error.message, debug)
            element = message.src if isinstance(message.src, Gst.Element) else None
            if element is not None and element.get_factory().get_name() == "pulsesrc":
                self.trouble = "The microphone failed. Try again, or record without sound."
                if not self.frames:
                    self.deaf = True
                    self.stop(self.trouble)
                    return
            # A branch for motion or faces first runs when it is wanted, so its GPU part may fail late.
            late = element is not None and element.get_factory().get_name() == "sunfishgrab"
            if self.live and (late or not self.frames):
                self._fall_back(error.message, element)
                return
            text = "The camera stopped. Close other camera apps and tap Start to try again."
            if element is not None and element.get_name() == "recording":
                self.stop(text)  # the file itself failed
            elif not self.finishing:
                self._lost(text)
        elif message.type == Gst.MessageType.WARNING:
            warning, debug = message.parse_warning()
            log.warning("Camera warning: %s; %s", warning.message, debug)
            tone = self._element("tone")
            if tone is not None and message.src == tone:
                self.tone = False  # the preview goes on as it was without it
                self.set_shadows(self.shadows)
            if self.on_warning and isinstance(message.src, Gst.Element):
                factory = message.src.get_factory()
                if factory is not None:
                    self.on_warning(factory.get_name(), warning)
        elif message.type == Gst.MessageType.EOS:
            if self.pipeline.get_by_name("recording") is not None:
                self.on_state("video-eos", "Finalizing video…")
            self.stop("Camera stopped")

    def finish_video(self, lost=False):
        self.finishing = True
        # A muxer can block while it drains both streams. The bus EOS is
        # the only successful completion, including when the window closes.
        def send(pipeline, generation):
            try:
                # A photo asked for just before still gets its frame.
                late = time.monotonic() + .5
                while self.still_callback is not None and not lost and time.monotonic() < late:
                    time.sleep(.01)
                sent = pipeline.send_event(Gst.Event.new_eos())
                if lost:
                    # A source that failed forwards nothing; end the picture behind it.
                    camera = pipeline.get_by_name("camera").get_static_pad("sink")
                    sent = camera.send_event(Gst.Event.new_eos()) or sent
                if sent:
                    return
            except Exception:
                log.exception("Could not request video finalization")
            GLib.idle_add(self._video_timeout, generation)

        try:
            threading.Thread(target=send, args=(self.pipeline, self.generation),
                             name="video-eos", daemon=True).start()
        except RuntimeError:
            log.exception("Could not start video finalization")
            self.stop("Couldn’t finish recording.")

    def _video_timeout(self, generation):
        if generation == self.generation and not self.stopping:
            self.stop("Couldn’t finish recording.")
        return GLib.SOURCE_REMOVE

    def stop(self, message="Camera stopped"):
        self.retry = None  # an explicit stop wins over a pending fallback
        if self.stopping:
            return
        self.generation += 1
        self.stopping = True
        self.live = False
        self.viewfinder = None
        with self.lock:
            waiting, self.still_callback = self.still_callback, None
        with self.lock:
            self.sample = None
        if self.timer:
            GLib.source_remove(self.timer)
            self.timer = 0
        if self.bus is not None:
            if self.watch:
                self.bus.disconnect(self.watch)
                self.watch = 0
            self.bus.remove_signal_watch()
            self.bus = None
        pipeline, self.pipeline = self.pipeline, None
        self.on_state("stopping", "Closing camera…")
        if waiting:
            waiting(None)
        if pipeline is None:
            self._stopped(message)
        else:
            try:
                threading.Thread(target=self._stop, args=(pipeline, message),
                                 name="camera-stop").start()
            except RuntimeError:
                # The streaming pipeline may still own the device.
                self.pipeline = pipeline
                log.exception("Could not start camera shutdown")
                self.on_state("failed", "Couldn’t close the camera. Close this window before trying again.")

    def _stop(self, pipeline, message):
        try:
            with self.state_lock:
                result = pipeline.set_state(Gst.State.NULL)
                if result == Gst.StateChangeReturn.ASYNC:
                    result, current, _ = pipeline.get_state(5 * Gst.SECOND)
                    if current != Gst.State.NULL:
                        raise RuntimeError("Camera is still in use")
            if result != Gst.StateChangeReturn.SUCCESS:
                raise RuntimeError("Camera refused to stop")
        except Exception:
            # Keep restart disabled when the previous owner could still exist.
            log.exception("Could not stop the camera cleanly")
            GLib.idle_add(self.on_state, "failed", "Couldn’t close the camera. Close this window before trying again.")
            return
        if not self.rate and self.source_times[0] > 1:
            diag.event("preview-end", sensor_frames=self.source_times[0],
                       sensor_fps=round(self.source_rate(), 2),
                       longest_gap_ms=round(self.longest / Gst.MSECOND, 1))
        GLib.idle_add(self._stopped, message)

    def _stopped(self, message):
        self.stopping = False
        if self.retry:
            request, self.retry = self.retry, None
            self.start(*request)
            return GLib.SOURCE_REMOVE
        self.again = False
        self.on_state("stopped", message)
        return GLib.SOURCE_REMOVE


def focus_point(x, y, width, height, image_width, image_height, video=False, zoom=1.0):
    """Undo CONTAIN and clockwise rotation, returning rear active-array pixels."""
    if min(width, height, image_width, image_height) <= 0:
        return None
    scale = min(width / image_width, height / image_height)
    w, h = image_width * scale, image_height * scale
    u, v = (x - (width - w) / 2) / w, (y - (height - h) / 2) / h
    if not (0 <= u <= 1 and 0 <= v <= 1):
        return None
    u, v = 0.5 + (u - 0.5) / zoom, 0.5 + (v - 0.5) / zoom  # centred crop
    top, rows = (376, 2272) if video else (0, 3024)
    return min(4031, int(v * 4032)), top + min(rows - 1, int((1 - u) * rows))


def focus_ratio():
    try:
        profile = json.loads(FOCUS_PROFILE.read_text())
        ratio = float(profile["normal"])
        if profile["version"] == 1 and 0.01 <= ratio <= 0.45:
            return ratio
    except (OSError, ValueError, TypeError, KeyError):
        pass
    return 0.25


def zoom_text(zoom, most):
    return f"{zoom:.0f}×" if zoom == most else f"{zoom:.1f}×"


def pinched(zoom, scale):
    """The stock camera's zoom after one event of a pinch."""
    return (zoom + .33) * scale * scale - .33


def focus_window(point, video=False, full=False):
    """Match the square Google AF region, then return to active-array coordinates."""
    x, y, ratio = point
    step = 1 if full else 2
    top, rows = (376, 2272) if video else (0, 3024)
    width, height = 4032 // step, rows // step
    side = int(struct.unpack("f", struct.pack("f", width * ratio))[0])
    # Clamp before subtraction. An unsigned underflow in the original
    # edge calculation would move a top-left tap to the opposite edge.
    left = max(0, x // step - side // 2)
    upper = max(0, (y - top) // step - side // 2)
    if left + side > width:
        left = width - side - 1
    if upper + side > height - 32:
        upper = height - 32 - side - 1
    return ((left & ~1) * step, (upper & ~1) * step + top,
            (side & ~1) * step, (side & ~1) * step)


def focus_box(width, height, image_width, image_height, point, video, zoom=1.0):
    scale = min(width / image_width, height / image_height)
    w, h = image_width * scale, image_height * scale
    x, y, dx, dy = focus_window(point, video)
    top, rows = (376, 2272) if video else (0, 3024)
    left, upper = 1 - (y + dy - top) / rows, x / 4032
    return ((width - w) / 2 + w * (0.5 + (left - 0.5) * zoom),
            (height - h) / 2 + h * (0.5 + (upper - 0.5) * zoom),
            w * dy / rows * zoom, h * dx / 4032 * zoom)


def grid_lines(width, height, image_width, image_height, mode, part=1):
    """Return guides inside the centred CONTAIN picture, or the middle part of its width."""
    if mode not in (1, 2, 3) or min(width, height, image_width, image_height) <= 0:
        return []
    scale = min(width / image_width, height / image_height)
    w, h = image_width * scale * part, image_height * scale
    x, y = (width - w) / 2, (height - h) / 2
    fraction = (3 - math.sqrt(5)) / 2
    lines = []
    for position in ((1 / 3, 2 / 3), (1 / 4, 1 / 2, 3 / 4), (fraction, 1 - fraction))[mode - 1]:
        lines.append((round(x + position * w), y, 1, h))
        lines.append((x, round(y + position * h), w, 1))
    return lines


def focus_ring(age, found):
    """(diameter, opacity) of the ring age seconds after a tap whose focus was found that long
    after it, or None. Sizes and times are those of the stock camera's focus indicator."""
    size = 96 - 40 * min(1, age / .4)
    gone = 0 if found is None else (age - max(found, .4)) / .633
    return size, max(0, min(1, age / .2) * (1 - max(0, gone)))


def aim_offset(dx, dy, hfov, vfov):
    """Where a direction dx degrees right and dy up of the lens axis falls, as fractions of
    the picture from its centre (right and down). Beyond .5 it is outside of the picture."""
    def part(angle, fov):
        return math.tan(math.radians(angle)) / (2 * math.tan(math.radians(fov / 2)))
    return part(dx, hfov), -part(dy, vfov)


def strip_picture(path):
    return Gdk.Texture.new_for_pixbuf(GdkPixbuf.Pixbuf.new_from_file_at_scale(str(path), -1, STRIP_HEIGHT, True))


class SweepGuide:
    """sunfish-imu feeds `sunfish-pano --guide`; our replies share that pipe (PANO.md)."""

    def __init__(self, arguments, on_message):
        self.frames = Path(arguments[arguments.index("--guide") + 1])
        read, replies = os.pipe()
        self.outbox = queue.SimpleQueue()
        self.pano = self.imu = None
        self.aims = deque(maxlen=1)
        self.heard = None  # when it last said something about the phone
        threading.Thread(target=self._write, args=(replies,), name="camera-guide-replies",
                         daemon=True).start()
        try:
            self.pano = subprocess.Popen(arguments, stdin=read, stdout=subprocess.PIPE)
            # It flushes each sample by itself, so lines never interleave with replies.
            self.imu = subprocess.Popen([IMU_PROGRAM, "--rate", "100"], stdout=replies)
        except OSError:
            self.stop()
            raise
        finally:
            os.close(read)
        threading.Thread(target=self._read, args=(on_message,), name="camera-guide",
                         daemon=True).start()

    def _read(self, on_message):
        def newest():
            if self.aims:  # else a later one was drawn already
                on_message(self.aims.pop())

        for line in self.pano.stdout:
            try:
                message = json.loads(line)
                if message.get("type") == "strip":
                    message["picture"] = strip_picture(self.frames / message["file"])
            except ValueError:
                log.warning("sunfish-pano sent an unreadable line")
                continue
            except (OSError, GLib.Error):
                log.warning("Could not show a frame of the panorama", exc_info=True)
                continue
            if message.get("type") != "plan":
                self.heard = time.monotonic()
            if message.get("type") == "aim":
                self.aims.append(message)
                GLib.idle_add(newest, priority=GLib.PRIORITY_DEFAULT)
            else:  # the same priority: the plan comes before the first dots
                GLib.idle_add(on_message, message, priority=GLib.PRIORITY_DEFAULT)

    def _write(self, pipe):
        """A busy guide lets the pipe fill up: wait for it here, no reply may be lost."""
        try:
            while (message := self.outbox.get()) is not None:
                os.write(pipe, (json.dumps(message) + "\n").encode())
        except OSError:
            log.warning("The panorama guide is gone")
        os.close(pipe)

    def reply(self, message):
        self.outbox.put(message)

    def stop(self):
        """Wait until the guide has written its list of frames; False if it could not."""
        self.outbox.put({"done": True})
        self.outbox.put(None)
        if self.imu is not None:
            self.imu.kill()  # it never ends by itself, and only fills the pipe
            self.imu.wait()
        if self.pano is None:
            return False
        try:
            return self.pano.wait(GUIDE_PATIENCE) == 0
        except subprocess.TimeoutExpired:
            self.pano.kill()
            self.pano.wait()
            return False


class Stillness:
    """Whether the phone was turned since a photo, from the gyro that also guides a panorama."""

    def __init__(self):
        self.turned, self.last = None, 0  # degrees at most; the last sample
        self.angles = [0, 0, 0]
        self.process = subprocess.Popen([IMU_PROGRAM, "--rate", "100"], stdout=subprocess.PIPE,
                                        stderr=subprocess.DEVNULL)
        threading.Thread(target=self._read, name="camera-stillness", daemon=True).start()

    def _read(self):
        before = None
        for line in self.process.stdout:
            kind, *numbers = line.split()
            if kind != b"g" or len(numbers) != 4:
                continue
            when, *rates = map(float, numbers)
            if before is not None:
                self._turn(rates, (when - before) / 1e9)
            before, self.last = when, time.monotonic()

    def _turn(self, rates, seconds):
        # ponytail: the gyro alone. A step towards the subject without any turn goes unseen.
        self.angles = [a + rate * seconds for a, rate in zip(self.angles, rates)]
        self.turned = max(self.turned or 0, math.degrees(math.hypot(*self.angles)))

    def still(self):
        """False also when nothing is known."""
        return (self.turned is not None and self.turned < TURNED
                and time.monotonic() - self.last < .5)

    def stop(self):
        self.process.kill()
        self.process.wait()


class CornerShift(Stillness):
    """How far the last half second moved a corner of the rear picture, in pixels of the sensor."""

    CORNERS = [(x, y) for x in (-1512, 1512) for y in (-2016, 2016)]  # upright, from the centre

    def __init__(self, dioptres, zoom):
        self.shift, self.offset = 0, None  # of the gyro at rest: Android's has it taken off
        self.set_lens(dioptres, zoom)
        self._start(self.focal)
        super().__init__()

    def set_lens(self, dioptres, zoom):
        """The stock camera's formula, for 3129 px or 4.38 mm at infinity."""
        self.focal = 3129 / (1 - .00438 * dioptres) * zoom

    def _start(self, focal):
        self.rays, self.time = [(x, y, focal) for x, y in self.CORNERS], 0
        self.angles = [0, 0, 0]

    def _turn(self, rates, seconds):
        # The picture's axes are right, down and ahead; the gyro's left, down and back.
        self.angles = [a + rate * seconds for a, rate in zip(self.angles, rates)]
        x, y, z = (rate - rest for rate, rest in zip(rates, self.offset or (0, 0, 0)))
        a, b, c = -x * seconds, y * seconds, -z * seconds
        self.rays = [(x + y * c - z * b, y + z * a - x * c, z + x * b - y * a)
                     for x, y, z in self.rays]
        self.time += seconds
        if self.time >= .5:
            focal, mean = self.focal, [angle / self.time for angle in self.angles]
            if self.offset is not None:
                self.shift = max(math.dist((x / z * focal, y / z * focal), corner)
                                 if z > 0 else math.inf
                                 for (x, y, z), corner in zip(self.rays, self.CORNERS))
            if self.offset is None or math.hypot(*mean) < math.hypot(*self.offset):
                turning = max(1, math.hypot(*mean) / .05)  # as sunfish_imu.h: more is a turn
                self.offset = [rate / turning for rate in mean]
            self._start(focal)


def horizon(x, y, z):
    """Clockwise degrees from the picture's nearer side to the horizon, by what the accelerometer
    says in the axes of sunfish-imu. None for a phone that lies more than it stands."""
    if math.hypot(x, y) < abs(z):
        return None
    return (math.degrees(math.atan2(-x, -y)) + 45) % 90 - 45


class Level(Stillness):
    """Tells how the horizon lies, in half degrees, whenever that changes."""

    def __init__(self, on_change):
        self.on_change = on_change
        super().__init__()

    def _read(self):
        down, told, last = None, (), 0
        for line in self.process.stdout:
            kind, *numbers = line.split()
            if kind != b"a" or len(numbers) != 4:
                continue
            _when, *now = map(float, numbers)
            down = [old + (new - old) * .1 for old, new in zip(down or now, now)]
            if time.monotonic() - last < .1:
                continue
            last, tilt = time.monotonic(), horizon(*down)
            tilt = None if tilt is None else round(tilt * 2) / 2
            if tilt != told:
                told = tilt
                GLib.idle_add(self.on_change, self, tilt)


class CodeReader:
    """Finds QR codes in the small grey frames, with the library of GStreamer's zbar element."""

    QR, ENABLE = 64, 0

    def __init__(self, on_code):
        self.on_code, self.last = on_code, 0
        self.frames = queue.Queue(maxsize=1)
        self.lib = lib = ctypes.CDLL("libzbar.so.0")
        for name in ("image_scanner_create", "image_create", "image_first_symbol", "symbol_next"):
            getattr(lib, "zbar_" + name).restype = ctypes.c_void_p
        lib.zbar_symbol_get_data.restype = ctypes.c_char_p
        lib.zbar_image_scanner_destroy.restype = None
        self.scanner = ctypes.c_void_p(lib.zbar_image_scanner_create())
        lib.zbar_image_scanner_set_config(self.scanner, 0, self.ENABLE, 0)  # not the bar codes
        lib.zbar_image_scanner_set_config(self.scanner, self.QR, self.ENABLE, 1)
        threading.Thread(target=self._work, name="camera-codes", daemon=True).start()

    def submit(self, frame):
        if time.monotonic() - self.last > .3:
            with contextlib.suppress(queue.Full):
                self.frames.put_nowait(frame)
                self.last = time.monotonic()

    def read(self, frame, width, height):
        """The text of the first code, or None."""
        lib, image = self.lib, ctypes.c_void_p(self.lib.zbar_image_create())
        try:
            lib.zbar_image_set_format(image, ctypes.c_ulong(int.from_bytes(b"Y800", "little")))
            lib.zbar_image_set_size(image, width, height)
            lib.zbar_image_set_data(image, frame, ctypes.c_ulong(width * height), None)
            if lib.zbar_scan_image(self.scanner, image) <= 0:
                return None
            symbol = ctypes.c_void_p(lib.zbar_image_first_symbol(image))
            return lib.zbar_symbol_get_data(symbol).decode(errors="replace")
        finally:
            lib.zbar_image_destroy(image)

    def _work(self):
        while (frame := self.frames.get()) is not None:
            if text := self.read(frame, *FACE_SIZE):
                GLib.idle_add(self.on_code, self, text)
        self.lib.zbar_image_scanner_destroy(self.scanner)

    def stop(self):
        with contextlib.suppress(queue.Empty):
            self.frames.get_nowait()
        self.frames.put(None)


def web_address(text):
    """The address of a web page in a code, else None. Everything else is only text."""
    try:
        parts = urllib.parse.urlsplit(text.strip())
    except ValueError:  # its message has the address in it
        return None
    return text.strip() if parts.scheme.lower() in ("http", "https") and parts.hostname else None


def upright_size(texture):
    return (texture.upright() if isinstance(texture, Viewfinder) else
            (texture.get_width(), texture.get_height()))


def mirrored(texture):
    """What the front camera shows without the GPU, whose Viewfinder does it itself. Files are made of the texture."""
    width, height = texture.get_width(), texture.get_height()
    snapshot = Gtk.Snapshot()
    snapshot.translate(Graphene.Point().init(width, 0))
    snapshot.scale(-1, 1)
    texture.snapshot(snapshot, width, height)
    return snapshot.to_paintable(Graphene.Size().init(width, height))


class FramingGrid(Gtk.Widget):
    """A display-only overlay. No pixels are added to the capture texture."""

    def __init__(self):
        super().__init__(visible=False, can_target=False, overflow=Gtk.Overflow.HIDDEN)
        self.geometry = (0, 0, 0, 1)
        self.focus = None
        self.faces = []
        self.zoom = 1.0
        self.aim = self.turning = None
        self.aim_hint, self.aim_roll, self.aim_ring = "", 0, 0
        self.strips = []
        self.turn, self.mirror = 0, False  # like the Viewfinder under it
        self.level = None  # degrees to the horizon, drawn where it is near
        self.focus_since, self.focus_found = -math.inf, None
        self.focus_colour = Gdk.RGBA()
        self.focus_colour.parse("#ffda68")
        self.warning = Gdk.RGBA()
        self.warning.parse("#ff3b30")
        self.line = Gdk.RGBA()
        self.line.parse("rgba(255,255,255,0.78)")
        self.shadow = Gdk.RGBA()
        self.shadow.parse("rgba(0,0,0,0.36)")
        self.shade = Gdk.RGBA()
        self.shade.parse("rgba(0,0,0,0.5)")
        self.cut = Gdk.RGBA()
        self.cut.parse("rgba(0,0,0,0.85)")

    def set_grid(self, texture, mode, point=None, video=False, faces=(), zoom=1.0, part=1):
        if texture is None or (mode == 0 and point is None and not faces and part == 1
                               and self.aim is None and self.turning is None and self.level is None):
            self.set_visible(False)
            return
        geometry = (*upright_size(texture), mode, part)
        focus = (point, video) if point is not None else None
        if (self.geometry, self.focus, self.faces, self.zoom) != (geometry, focus, list(faces), zoom):
            self.focus, self.faces, self.zoom = focus, list(faces), zoom
            self.geometry = geometry
            self.queue_draw()
        self.set_visible(True)

    def set_aim(self, aim, hint="", roll=0, ring=0):
        """The photo sphere's dots, nearest first, as {id: (*aim_offset, degrees off)}, or None.
        Drawn where they are, not eased: that would trail the hand."""
        self.aim, self.aim_hint, self.aim_roll, self.aim_ring = aim, hint, roll, ring
        self.queue_draw()

    def set_turning(self, message):
        """What the panorama guide says about the sweep ("sweep" in PANO.md), or None."""
        self.turning = message
        if message is None:
            self.strips = []
        self.queue_draw()

    def add_strip(self, angle, pitch, picture):
        """One more piece of the panorama, about every two degrees."""
        # A new sign: the first way was given up.
        self.strips = [strip for strip in self.strips if strip[0] * angle >= 0]
        self.strips.append((angle, pitch, picture))
        self.queue_draw()

    def _bar(self, snapshot, x, y, angle, start, length, colour):
        """A bar from start to start + length along angle (degrees, clockwise) at x, y."""
        snapshot.save()
        snapshot.translate(Graphene.Point().init(x, y))
        snapshot.rotate(angle)
        snapshot.append_color(self.shadow, Graphene.Rect().init(start - 1, -3, length + 2, 6))
        snapshot.append_color(colour, Graphene.Rect().init(start, -2, length, 4))
        snapshot.restore()

    def _arrow(self, snapshot, x, y, angle, colour):
        for side in (150, 210):
            self._bar(snapshot, x, y, angle + side, 0, 22, colour)

    def _horizon(self, snapshot, middle, w, tilt, colour):
        self._bar(snapshot, *middle, 0, -w / 4, w / 2, self.line)
        self._bar(snapshot, *middle, tilt, -w / 4, w / 2, colour)

    def _draw_strips(self, snapshot, middle, w, h, ahead):
        """The finished part, zoomed out as it grows, and a box where the camera points."""
        turning = self.turning
        side = 1 if math.cos(math.radians(ahead)) > 0 else -1  # the sweep runs along the short side
        wide, tall = VIEW
        picture = self.strips[0][2]
        slice_ = tall * picture.get_width() / picture.get_height()
        reach = [side * angle for angle, _pitch, _picture in self.strips] + [side * turning["angle"]]
        size = min(.5 * h / tall, .96 * w / (max(reach) - min(reach) + wide))  # per degree
        origin = middle[0] - size * (max(reach) + min(reach)) / 2
        snapshot.append_color(self.shade, Graphene.Rect().init(middle[0] - w / 2, middle[1] - h / 2, w, h))
        ordered = sorted((side * angle, 0 if turning["vertical"] else pitch - self.strips[0][1], picture)
                         for angle, pitch, picture in self.strips)
        for number, (at, up, picture) in enumerate(ordered):
            left = (ordered[number - 1][0] + at) / 2 if number else at - slice_ / 2
            right = (ordered[number + 1][0] + at) / 2 if number + 1 < len(ordered) else at + slice_ / 2
            top = middle[1] - size * (tall / 2 + up)
            snapshot.push_clip(Graphene.Rect().init(origin + size * left, top, size * (right - left) + .5, size * tall))
            snapshot.append_texture(picture, Graphene.Rect().init(
                origin + size * (at - slice_ / 2), top, size * slice_, size * tall))
            snapshot.pop()
        # Shifted by the tilt and turned by the lean, against the strip.
        off = size * turning["tilt"] * (-1 if not turning["vertical"] else side)
        snapshot.save()
        snapshot.translate(Graphene.Point().init(origin + size * reach[-1], middle[1] + off))
        snapshot.rotate(turning["lean"])
        box = Gsk.RoundedRect()
        box.init_from_rect(Graphene.Rect().init(-size * wide / 2, -size * tall / 2, size * wide, size * tall), 4)
        snapshot.append_border(box, [2] * 4, [self.warning if turning["strong"] else self.line] * 4)
        snapshot.restore()

    def _draw_turning(self, snapshot, left, top, w, h):
        middle = left + w / 2, top + h / 2
        turning, hint = self.turning, self.turning["hint"]
        colour = self.warning if turning["strong"] else self.line
        # The way of the sweep in the picture, however the phone is held.
        ahead = -turning["roll"] - (90 if turning["vertical"] else 0)
        way = ahead + (180 if turning["angle"] < 0 else 0)
        if self.strips:
            self._draw_strips(snapshot, middle, w, h, ahead)

        def arrows(angle, colour):
            x, y = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            for reach in (56, 72):
                self._arrow(snapshot, middle[0] + reach * x, middle[1] + reach * y, angle, colour)

        if hint == "turn":
            arrows(ahead, colour)
            arrows(ahead + 180, colour)
        elif hint == "back":
            arrows(way, colour)
        elif hint == "tilt":  # towards where the phone should point again
            arrows(ahead + (90 if (turning["tilt"] > 0) != turning["vertical"] else -90), colour)
        elif hint == "roll":
            self._horizon(snapshot, middle, w, -turning["lean"], colour)
        elif hint == "slow down":  # a tail that grows with the speed
            over = (abs(turning["rate"]) - turning["limit"]) / (140 - turning["limit"])
            self._bar(snapshot, *middle, way + 180, 0, w / 2 * (.1 + .9 * min(1, max(0, over))), colour)

    def _draw_aim(self, snapshot, left, top, w, h):
        middle = left + w / 2, top + h / 2
        dots = list(self.aim.values())
        snapshot.push_clip(Graphene.Rect().init(left, top, w, h))
        for x, y, off in reversed(dots):
            # Stock (eta, esr): a dot fades in and grows from 22 to 12 degrees off the centre, the
            # last one is always large. None behind the phone, none held at the edge.
            near = max(0, min(1, (22 - off) / 10))
            alone = len(dots) == 1
            if (near or alone) and off < 90 and max(abs(x), abs(y)) < .6:
                colour = self.focus_colour.copy()
                colour.alpha = max(near, .75) if alone else near
                self._disc(snapshot, middle[0] + x * w, middle[1] + y * h,
                           28 * (1 if alone else .4 + .6 * near), colour)
        snapshot.pop()
        x, y, off = dots[0]
        if off > 12:  # ours: the way to the nearest one while it is faint
            angle = math.degrees(math.atan2(y * h, x * w))
            self._arrow(snapshot, middle[0] + 64 * math.cos(math.radians(angle)),
                        middle[1] + 64 * math.sin(math.radians(angle)), angle, self.focus_colour)
        for quarter in range(int(self.aim_ring * 4)):  # the wait on the first dot
            self._bar(snapshot, *middle, 90 * quarter - 45, 20, 12, self.focus_colour)
        if self.aim_hint == "level":  # the horizon against the frame
            self._horizon(snapshot, middle, w, 90 * round(self.aim_roll / 90) - self.aim_roll,
                          self.focus_colour)
        self._disc(snapshot, *middle, 14, self.line)

    @staticmethod
    def _disc(snapshot, x, y, size, colour):
        rect = Graphene.Rect().init(x - size / 2, y - size / 2, size, size)
        circle = Gsk.RoundedRect()
        circle.init_from_rect(rect, size / 2)
        snapshot.push_rounded_clip(circle)
        snapshot.append_color(colour, rect)
        snapshot.pop()

    def focusing(self, found=False):
        """Start the ring of a tap, or let it fade when the lens has settled."""
        now = time.monotonic()
        if found:
            self.focus_found = now - self.focus_since
        else:
            self.focus_since, self.focus_found = now, None
        end = now + 1.1
        self.queue_draw()
        GLib.timeout_add(16, lambda: self.queue_draw() or time.monotonic() < end)

    def set_look(self, turn, mirror):
        if (turn, mirror) != (self.turn, self.mirror):
            self.turn, self.mirror = turn, mirror
            self.queue_draw()

    # Everything is drawn on the portrait picture, which is then turned like the picture.
    def get_width(self):
        return Gtk.Widget.get_height(self) if self.turn % 180 else Gtk.Widget.get_width(self)

    def get_height(self):
        return Gtk.Widget.get_width(self) if self.turn % 180 else Gtk.Widget.get_height(self)

    def do_snapshot(self, snapshot):
        width, height = self.get_width(), self.get_height()
        snapshot.save()
        middle = (height, width) if self.turn % 180 else (width, height)
        snapshot.translate(Graphene.Point().init(middle[0] / 2, middle[1] / 2))
        snapshot.rotate(self.turn)
        snapshot.scale(-1 if self.mirror else 1, 1)
        snapshot.translate(Graphene.Point().init(-width / 2, -height / 2))
        self._draw(snapshot)
        snapshot.restore()

    def _draw(self, snapshot):
        image_width, image_height, _mode, part = self.geometry
        if part < 1:  # what the photo will not have
            scale = min(self.get_width() / image_width, self.get_height() / image_height)
            w, h = image_width * scale, image_height * scale
            for side in (-w / 2, w * part / 2):
                snapshot.append_color(self.cut, Graphene.Rect().init(
                    self.get_width() / 2 + side, (self.get_height() - h) / 2, w * (1 - part) / 2, h))
        for x, y, w, h in grid_lines(self.get_width(), self.get_height(), *self.geometry):
            dx, dy = int(w == 1), int(h == 1)
            snapshot.append_color(self.shadow, Graphene.Rect().init(x-dx, y-dy, w+2*dx, h+2*dy))
            snapshot.append_color(self.line, Graphene.Rect().init(x, y, w, h))
        boxes = []
        if self.focus:
            x, y, w, h = focus_box(self.get_width(), self.get_height(), *self.geometry[:2],
                                   *self.focus, zoom=self.zoom)
            size, opacity = focus_ring(time.monotonic() - self.focus_since, self.focus_found)
            ring = Gsk.RoundedRect()
            ring.init_from_rect(Graphene.Rect().init(x + (w - size) / 2, y + (h - size) / 2,
                                                     size, size), size / 2)
            white = Gdk.RGBA(red=1, green=1, blue=1, alpha=opacity)
            snapshot.append_border(ring, [2] * 4, [white] * 4)
        if self.faces or self.aim or self.turning:
            image_width, image_height = self.geometry[:2]
            scale = min(self.get_width() / image_width, self.get_height() / image_height)
            w, h = image_width * scale, image_height * scale
            left, top = (self.get_width() - w) / 2, (self.get_height() - h) / 2
            boxes += [((left + x * w, top + y * h, dx * w, dy * h), self.line)
                      for x, y, dx, dy in self.faces]
        if self.aim:
            self._draw_aim(snapshot, left, top, w, h)
        if self.turning:
            self._draw_turning(snapshot, left, top, w, h)
        elif self.level is not None and not self.aim:
            middle = self.get_width() / 2, self.get_height() / 2
            self._bar(snapshot, *middle, -self.level if self.mirror else self.level, -60, 120,
                      self.focus_colour if abs(self.level) < 1 else self.line)
        for (x, y, w, h), colour in boxes:
            for x0, y0, dx, dy in ((x, y, w, 2), (x, y+h-2, w, 2),
                                   (x, y, 2, h), (x+w-2, y, 2, h)):
                snapshot.append_color(self.shadow, Graphene.Rect().init(x0-1, y0-1, dx+2, dy+2))
                snapshot.append_color(colour, Graphene.Rect().init(x0, y0, dx, dy))


class Choice(Gtk.Box):
    """One of a few, side by side as in the options of the stock camera: nothing that opens a
    list over something else. Used like a Gtk.DropDown."""
    selected = GObject.Property(type=int, default=0)

    def __init__(self, names):
        super().__init__(spacing=4, css_classes=["choice"])
        self.connect("notify::selected", self._mark)
        self.offer(names)

    def offer(self, names):
        self.names = list(names)
        while child := self.get_first_child():
            self.remove(child)
        for index, name in enumerate(self.names):
            button = Gtk.Button(label=name)
            button.connect("clicked", lambda _button, index=index: self.set_selected(index))
            self.append(button)
        self._mark()

    def _mark(self, *_args):
        for index, button in enumerate(self):
            (button.add_css_class if index == self.selected else button.remove_css_class)("active")

    def get_selected(self):
        return self.selected

    def set_selected(self, index):
        if index != self.selected:
            self.selected = index


class CameraWindow(Gtk.ApplicationWindow):
    def __init__(self, application):
        super().__init__(application=application, title="Camera")
        self.set_default_size(390, 720)
        self.set_size_request(280, 360)
        sunfish = application.sunfish
        self.closing = False
        self.state = "stopped"
        self.texture = None
        self.saving = False
        self.burst_pending = False
        self.shot = None
        self.job = None
        self.night_frames = 0
        self.assembling = False
        self.mode = None
        self.front = False
        self.pending_front = None
        self.selector = None
        self.settings = None
        self.timer_choice = None
        self.guides = None
        self.countdown = 0
        self.video_pending = False
        self.video_again = False  # record on after this file
        self.recording_since = 0.0
        self.paused = None        # since when
        self.stop_wanted = self.snapping = False
        self.keys_held = self.keys_ready = False
        self.key_down = None
        self.power_down = False
        self.quick = None  # a video for as long as the shutter is held
        self.quick_out = 0
        self.go_on_timer = 0
        self.video_path = self.video_lock = None
        self.storing = 0  # finished recordings on their way to the disk
        self.video_timer = 0
        self.video_complete = False
        self.video_kind, self.video_quality, self.video_speed = "video", "1080p30", 1
        self.video_cancelled = False
        self.video_wide = False
        self.video_note = ""
        self.video_thumbnail = None
        self.audio = None
        self.inhibit_cookie = 0
        self.holding = False
        self.background = []  # photos whose helper still computes behind the preview
        self.hidden = set()   # why the camera is off although nobody stopped it
        self.sleep_lock = None  # the file that keeps the system from sleeping at once
        self.light = self.dimmer = None  # the screen as a light, and how bright it was before
        self.resume = False
        self.close_timer = 0
        self.frozen = False   # the picture is the last frame of a closed camera
        self.swiped = False
        self.tap_timer = self.focus_timer = self.awake = 0
        self.tapped, self.slid = None, False
        self.press = None
        self.finger = self.lifted = 0  # monotonic ns of the last touch of the shutter
        self.finger_sequence = None
        self.handing = False  # a press waits for the frames under way
        self.lighting = None  # the photo that has the flash on
        self.presses = self.shown = 0  # captures so far, and that of the thumbnail
        self.has_ring = False  # photos from the frames of the viewfinder
        self.ring_failures = 0  # in a row
        self.since = self.pressed = time.monotonic()
        self.logged = self.kept = None
        self.touched, self.touched_at = "", time.monotonic()
        self.versions_logged = False
        # Sunfish features
        self.strip = "camera"
        self.photo_format, self.video_format = "burst", "silent"
        self.formats = {}  # the photo format last used on each camera
        self.zoom = 1.0
        self.pinch = None
        self.glide = self.slider_timer = self.zoom_held = 0
        self.zoom_dragged = None
        self.quality = "1080p30"
        self.speed, self.slower = 30, 4
        self.more_open = False
        self.sweep = None
        self.motion_wait = 0  # also waits for the lens
        self.seeking = 0  # when a tap began a search that is not over yet
        self.framed = 1, 90  # zoom and turn at the press
        self.flash_at_press = 0
        self.taken = 0  # the press of a photo until the preview is back
        self.back = 0  # when it was back
        self.held_3a = {}  # lens and exposure of the photo before
        self.stillness = self.leveller = self.reader = self.mirror = None
        self.code, self.chip_timer = "", 0
        self.moving = None  # a CornerShift, while a tap in Night Sight holds
        self.moments = deque(maxlen=64)
        self.topshot = []
        self.faces = None
        self.face_boxes = []
        self.face_score = 0.0
        self.face_ae = False
        self.face_rects = []  # what the exposure was last told
        self.faces_at = self.zoomed = 0
        self.topshot_turn = 0
        self.orientation = "normal"
        self.landscape = "left-up"  # the last way it lay on its side
        self.last_item = None
        self.dimmed = self.dim_timer = 0
        self.heat = 0
        self.room_told = None  # free bytes below which it is said again
        self.deaf = False  # the microphone failed: this video goes without
        self.unmeasured = set()  # video modes that failed to deliver their rate
        self.view = CameraView(self._state_changed, self._frame, self._moment,
                               self._face_frame, self._warning, self._camera_lost,
                               self._video_unseen)
        if sunfish:
            self.shot_flags = probe_flags(BURST_PROGRAM)
            self.pano_flags = probe_flags(PANO_PROGRAM)
            self.has_pano = os.access(PANO_PROGRAM, os.X_OK)
            self.has_guide = "--guide" in self.pano_flags and os.access(IMU_PROGRAM, os.X_OK)
            self.has_portrait = os.access(PORTRAIT_PROGRAM, os.X_OK)
            self.has_faces = os.access(FACES_PROGRAM, os.X_OK) and moments_available()
            self.video_modes = camera_modes()
            self.view.face_frames = self.has_faces
            self.face_ae = self.has_faces and face_control()
            self.has_ring = "--ring" in self.shot_flags and raw_ring()
            self.view.gpu = gpu_available()
            self.view.tone = self.view.gpu and live_tone()

        header = Gtk.HeaderBar()
        if application.front:
            self.selector = Gtk.DropDown.new_from_strings(["Rear camera", "Front camera"])
            self.selector.set_sensitive(False)
            self.selector.connect("notify::selected", self._camera_changed)
            header.set_title_widget(self.selector)
        else:
            header.set_title_widget(Gtk.Label(label="Camera"))
        self.set_titlebar(header)

        self.picture = Gtk.Picture(content_fit=Gtk.ContentFit.CONTAIN,
                                   hexpand=True, vexpand=True, can_shrink=True)
        self.status = Gtk.Label(label="Camera ready", wrap=True)
        self.toggle = Gtk.Button(label="Start", height_request=48)
        self.capture = Gtk.Button(label="Take Photo", height_request=48,
                                  sensitive=False, css_classes=["suggested-action"])
        self.toggle.connect("clicked", self._toggle)
        self.capture.connect("clicked", self._capture)
        self.saved = Gtk.Label(label="Photos save to Pictures/Camera", wrap=True,
                               css_classes=["dim-label"])
        if sunfish:
            if application.venus:
                self.audio = microphone_branch()
                if self.audio:  # the first video has sound, as in the stock camera
                    self.video_format = "mic"
            self._build_sunfish(header)
        else:
            content = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12,
                              margin_start=12, margin_end=12,
                              margin_top=12, margin_bottom=18)
            self.set_child(content)
            content.append(self.picture)
            content.append(self.status)
            buttons = Gtk.Box(spacing=12, homogeneous=True)
            buttons.append(self.toggle)
            buttons.append(self.capture)
            content.append(buttons)
            content.append(self.saved)
        self.connect("close-request", self._close)
        # Not a gesture: one that claims a touch beside a popover spoils the next one inside it.
        for widget in (self, *([self.settings.get_popover(), self.top_button.get_popover()] if sunfish else [])):
            touch = Gtk.EventControllerLegacy(propagation_phase=Gtk.PropagationPhase.CAPTURE)
            touch.connect("event", self._touched)
            widget.add_controller(touch)
        for label in (self.status, self.saved):
            label.connect("notify::label", self._said)
        GLib.idle_add(self._start)

    # --- construction

    def _build_sunfish(self, header):
        css = Gtk.CssProvider()
        if hasattr(css, "load_from_string"):
            css.load_from_string(CSS)
        else:
            css.load_from_data(CSS.encode())
        Gtk.StyleContext.add_provider_for_display(self.get_display(), css,
                                                  Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        vertical = Gtk.Orientation.VERTICAL
        self.body = Gtk.Box(orientation=vertical, spacing=6, margin_start=8, margin_end=8,
                            margin_top=6, margin_bottom=8)
        self.cover_text = Gtk.Label(label=DIMMED, wrap=True, valign=Gtk.Align.START, margin_top=48)
        cover = Gtk.Box(css_classes=["cover"])
        cover.append(self.cover_text)
        self.cover_text.set_hexpand(True)
        self.cover = Gtk.Revealer(child=cover, can_target=False, transition_duration=3000,
                                  transition_type=Gtk.RevealerTransitionType.CROSSFADE)
        whole = Gtk.Overlay(child=self.body)
        whole.add_overlay(self.cover)
        self.set_child(whole)

        self.picture.add_css_class("viewfinder")
        overlay = Gtk.Overlay(child=self.picture, hexpand=True, vexpand=True)
        self.body.append(overlay)
        tap = Gtk.GestureClick()
        tap.connect("pressed", self._tap_pressed)
        tap.connect("released", self._focus_tap)
        self.picture.add_controller(tap)
        pinch = Gtk.GestureZoom()
        pinch.connect("begin", self._pinch_begin)
        pinch.connect("scale-changed", self._pinch_changed)
        pinch.connect("end", self._pinch_end)
        pinch.connect("cancel", self._pinch_end)
        self.picture.add_controller(pinch)
        swipe = Gtk.GestureDrag()
        swipe.connect("drag-begin", lambda *_: setattr(self, "swiped", False))
        swipe.connect("drag-update", self._swiped)
        self.picture.add_controller(swipe)
        self.guides = FramingGrid()
        overlay.add_overlay(self.guides)
        self.count_label = Gtk.Label(halign=Gtk.Align.CENTER, valign=Gtk.Align.CENTER,
                                     can_target=False, visible=False,
                                     css_classes=["title-1", "osd"], width_chars=3)
        overlay.add_overlay(self.count_label)
        self.chip = Gtk.Button(visible=False, halign=Gtk.Align.CENTER, valign=Gtk.Align.START, margin_top=12,
                               css_classes=["osd"])
        # With a hint, for the log names the hint of what was touched and not its text.
        self.chip_text = Gtk.Label(ellipsize=Pango.EllipsizeMode.END, max_width_chars=30, tooltip_text="QR code")
        self.chip.set_child(self.chip_text)
        self.chip.connect("clicked", self._use_code)
        overlay.add_overlay(self.chip)

        self._add_settings(header)
        self.toggle.set_size_request(-1, -1)
        header.pack_start(self.toggle)
        if self.selector is not None:
            # The switch button beside the shutter drives it; the bar stays narrow.
            self.selector.set_visible(False)

        # Brightness and shadows, shown after a tap.
        self.tap_box = Gtk.Box(orientation=vertical, valign=Gtk.Align.CENTER, visible=False,
                               halign=Gtk.Align.END, margin_end=16,
                               css_classes=["osd", "tap-sliders"])
        self.shadows = Gtk.Scale.new_with_range(vertical, -6, 6, 1)
        self.shadows.set_inverted(True)
        self.shadows.set_round_digits(0)
        self.shadows.set_value(0)
        self.shadows.connect("value-changed", self._shadows_changed)
        self.brightness = Gtk.Scale(orientation=vertical, inverted=True, halign=Gtk.Align.CENTER,
                                    adjustment=self.exposure.get_adjustment(), draw_value=False)
        self.brightness.set_round_digits(0)
        self.shadows.set_draw_value(False)
        self.shadows.set_halign(Gtk.Align.CENTER)
        self.hold = Gtk.ToggleButton(icon_name="changes-prevent-symbolic", halign=Gtk.Align.CENTER,
                                     tooltip_text="AF / AE lock")
        self.hold.connect("toggled", self._locked)
        self.tap_box.append(self.hold)
        self.tap_box.append(Gtk.Label(label="Brightness", css_classes=["caption"]))
        self.tap_box.append(self.brightness)
        self.shadows_row = Gtk.Box(orientation=vertical)
        self.shadows_row.append(Gtk.Label(label="Shadows", css_classes=["caption"]))
        self.shadows_row.append(self.shadows)
        self.tap_box.append(self.shadows_row)
        overlay.add_overlay(self.tap_box)

        self.controls = Gtk.Box(orientation=vertical, spacing=6, valign=Gtk.Align.END)
        self.body.append(self.controls)
        # On a phone lying on its side these scroll; the modes and the shutter always show.
        adjust = Gtk.Box(orientation=vertical, spacing=4)
        self.controls.append(Gtk.ScrolledWindow(
            child=adjust, hscrollbar_policy=Gtk.PolicyType.NEVER, propagate_natural_height=True))

        self.zoom_scale = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 1, MAX_ZOOM, 0.1)
        self.zoom_scale.set_draw_value(False)
        self.zoom_scale.connect("value-changed", self._zoom_changed)
        # zoom_scale is not shown: it holds the zoom and its limits. On the screen are two
        # buttons, or after a pinch or a held button a slider with a logarithmic scale.
        self.zoom_slider = Gtk.Scale.new_with_range(
            Gtk.Orientation.HORIZONTAL, 0, math.log(MAX_ZOOM), .01)
        self.zoom_slider.set_draw_value(False)
        self.zoom_slider.set_round_digits(4)
        self.zoom_slider.connect("value-changed", self._zoom_slid)
        self.zoom_stops, self.zoom_buttons = (), []
        buttons = Gtk.Box(spacing=8, halign=Gtk.Align.CENTER, css_classes=["choice"])
        for index in range(2):
            button = Gtk.Button(width_request=48)
            button.connect("clicked", lambda _button, index=index:
                           self._zoom_to(self.zoom_stops[index]))
            self.zoom_buttons.append(button)
            buttons.append(button)
        self.zoom_stack = Gtk.Stack(hexpand=True,
                                    transition_type=Gtk.StackTransitionType.CROSSFADE)
        self.zoom_stack.add_named(buttons, "buttons")
        self.zoom_stack.add_named(self.zoom_slider, "slider")
        held = Gtk.GestureDrag(propagation_phase=Gtk.PropagationPhase.CAPTURE)
        held.connect("drag-begin", self._zoom_press)
        held.connect("drag-update", self._zoom_drag)
        held.connect("drag-end", self._zoom_release)
        held.connect("cancel", self._zoom_release)
        self.zoom_stack.add_controller(held)
        self.zoom_label = Gtk.Label(label="1.0×", width_chars=4)
        self.zoom_row = Gtk.Box(spacing=6)
        self.zoom_row.append(self.zoom_label)
        self.zoom_row.append(self.zoom_stack)
        adjust.append(self.zoom_row)

        # Options of the selected mode.
        self.format_handler = self.mode.connect("notify::selected", self._format_changed)
        self.formats_shown = {}
        self._set_modes()
        self.mode.set_sensitive(False)
        self.options = Gtk.Box(orientation=vertical, spacing=4, css_classes=["choices"])
        adjust.append(self.options)
        self.quality_row = Gtk.Box(spacing=4, halign=Gtk.Align.CENTER, css_classes=["choice"])
        self.quality_buttons = {}
        for name in ("1080p30", "1080p60", "4K30"):
            button = Gtk.Button(label=name)
            button.connect("clicked", self._quality_clicked, name)
            self.quality_buttons[name] = button
            self.quality_row.append(button)
        self.stabilise = Gtk.CheckButton(label="Stabilise", active=True)  # as stock
        self.stabilise.connect("toggled", lambda *_: self._sync())
        self.quality_row.append(self.stabilise)
        self.options.append(self.quality_row)
        self.speed_row = Gtk.Box(spacing=4, halign=Gtk.Align.CENTER, css_classes=["choice"])
        self.speed_buttons = {}
        for speed in TIMELAPSE_SPEEDS:
            button = Gtk.Button(label=f"{speed}×")
            button.connect("clicked", self._speed_clicked, speed)
            self.speed_buttons[speed] = button
            self.speed_row.append(button)
        self.options.append(self.speed_row)
        self.slow_row = Gtk.Box(spacing=4, halign=Gtk.Align.CENTER, css_classes=["choice"])
        self.slow_buttons = {}
        for slower in SLOW_MOTION:
            button = Gtk.Button(label=f"1/{slower}×")
            button.connect("clicked", self._slower_clicked, slower)
            self.slow_buttons[slower] = button
            self.slow_row.append(button)
        self.options.append(self.slow_row)
        self.motion = Gtk.CheckButton(label="Motion", halign=Gtk.Align.CENTER)
        self.motion.connect("toggled", lambda *_: self._sync())
        self.options.append(self.motion)
        self.tripod = Gtk.CheckButton(label="Tripod (stars)", halign=Gtk.Align.CENTER)
        self.options.append(self.tripod)
        self.blur = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0, 1, 0.05)
        self.blur.set_value(0.6)  # sunfish-portrait's own default
        self.blur.set_draw_value(False)
        self.portrait_box = self._labelled("Blur", self.blur)
        self.options.append(self.portrait_box)
        self.more_box = Gtk.Grid(column_spacing=6, row_spacing=6, column_homogeneous=True)
        self.strip_buttons = {}
        for index, name in enumerate(("pano", "sphere", "slowmo", "timelapse")):
            button = Gtk.Button(label=TITLES[name])
            button.connect("clicked", lambda _button, name=name: self._select_strip(name))
            self.strip_buttons[name] = button
            self.more_box.attach(button, index % 2, index // 2, 1, 1)
        self.options.append(self.more_box)

        self.hint = Gtk.Label(wrap=True, max_width_chars=34, justify=Gtk.Justification.CENTER,
                              css_classes=["caption"])
        self.hint_reason = ""
        adjust.append(self.hint)

        strip = Gtk.Box(spacing=4, homogeneous=False, halign=Gtk.Align.CENTER,
                        css_classes=["mode-strip"])
        for name, label in (("night", "Night Sight"), ("portrait", "Portrait"),
                            ("camera", "Camera"), ("video", "Video"), ("more", "More")):
            button = Gtk.Button(label=label)
            if name == "more":
                button.connect("clicked", self._more_clicked)
            else:
                button.connect("clicked", lambda _button, name=name: self._select_strip(name))
            self.strip_buttons[name] = button
            strip.append(button)
        self.controls.append(strip)

        # Shutter row, reachable with the thumb.
        self.shutter_row = row = Gtk.Box(spacing=10)
        self.gallery_image = Gtk.Image(icon_name="image-x-generic-symbolic", pixel_size=44)
        self.gallery = Gtk.Button(child=self.gallery_image, sensitive=False,
                                  width_request=60, height_request=60,
                                  tooltip_text="Open the last photo or video")
        self.gallery.connect("clicked", self._open_last)
        row.append(self.gallery)
        self.snap = Gtk.Button(icon_name="camera-photo-symbolic", visible=False, width_request=60,
                               height_request=60, tooltip_text="Take a photo while recording")
        self.snap.connect("clicked", self._snapshot)
        row.append(self.snap)
        self.padlock = Gtk.Image(icon_name="changes-prevent-symbolic", pixel_size=32,
                                 visible=False, width_request=60)
        row.append(self.padlock)
        self.capture.set_hexpand(True)
        self.capture.add_css_class("shutter")
        hold = Gtk.GestureLongPress(propagation_phase=Gtk.PropagationPhase.CAPTURE)
        hold.connect("pressed", self._quick_begin)
        self.capture.add_controller(hold)
        drag = Gtk.GestureDrag(propagation_phase=Gtk.PropagationPhase.CAPTURE)
        drag.connect("drag-update", self._quick_drag)
        drag.connect("drag-end", self._quick_end)
        drag.connect("cancel", self._quick_end)
        self.capture.add_controller(drag)
        drag.group(hold)
        self.capture.set_size_request(-1, 60)
        row.append(self.capture)
        self.flip = Gtk.Button(icon_name="camera-switch-symbolic", sensitive=False,
                               width_request=60, height_request=60,
                               visible=self.selector is not None,
                               tooltip_text="Switch camera")
        self.flip.connect("clicked", lambda *_: self.selector.set_selected(
            1 - self.selector.get_selected()))
        row.append(self.flip)
        self.pause_button = Gtk.Button(icon_name="media-playback-pause-symbolic", visible=False,
                                       width_request=60, height_request=60, tooltip_text="Pause")
        self.pause_button.connect("clicked", self._pause)
        row.append(self.pause_button)
        self.controls.append(row)

        # Both lines keep their height, or the picture would jump with every message.
        self.info = info = Gtk.Box(spacing=6, halign=Gtk.Align.CENTER, height_request=36)
        info.append(self.status)
        self.top_box = Gtk.Box(spacing=2, css_classes=["moments"])
        # On the picture: below the shutter its pictures would open over the shutter.
        self.top_button = Gtk.MenuButton(label="Top Shot", visible=False,
                                         direction=Gtk.ArrowType.UP, halign=Gtk.Align.CENTER,
                                         valign=Gtk.Align.END, margin_bottom=8, css_classes=["osd"],
                                         popover=Gtk.Popover(autohide=False, child=Gtk.ScrolledWindow(
                                             child=self.top_box, propagate_natural_width=True,
                                             vscrollbar_policy=Gtk.PolicyType.NEVER)))
        self.top_button.set_create_popup_func(self._fit)
        overlay.add_overlay(self.top_button)
        self.controls.append(info)
        self.controls.append(self.saved)
        self.saved.set_max_width_chars(48)
        self.saved.add_css_class("caption")
        self.saved.set_size_request(-1, 32)
        self.saved.set_yalign(0)

        keys = Gtk.EventControllerKey(propagation_phase=Gtk.PropagationPhase.CAPTURE)
        keys.connect("key-pressed", self._key)
        keys.connect("key-released", self._key_released)
        self.add_controller(keys)
        self.connect("realize", self._watch_size)
        self.connect("map", self._claim_keys)
        self._load_last()
        self._recall()
        self._format_changed()
        for widget, signal_ in ((self.timer_choice, "notify::selected"),
                                (self.flash_choice, "notify::selected"),
                                (self.grid_choice, "notify::selected"),
                                (self.keys_choice, "notify::selected"), (self.tripod, "toggled"),
                                (self.sounds, "toggled"), (self.mirror, "toggled"),
                                (self.shape_choice, "notify::selected")):
            widget.connect(signal_, lambda *_: self._log_controls())
        for widget in (self.level, self.codes, self.light):
            widget.connect("toggled", lambda *_: self._sync())
        if self.find_property("suspended"):
            self.connect("notify::suspended",
                         lambda *_: self._hide("suspended", self.is_suspended()))
        self._watch_desktop()
        session = self.get_application().get_dbus_connection()
        if session is not None:
            Gio.bus_watch_name_on_connection(
                session, "org.gnome.ScreenSaver", Gio.BusNameWatcherFlags.NONE,
                lambda *_: self._screen_saver("GetActive"), lambda *_: self._keys_lockable(False))
        GLib.timeout_add_seconds(30, self._check_limits)

        def tidy():
            names = remove_leftovers()
            if names:
                GLib.idle_add(lambda: self._settle_recovered(names[-1]))

        threading.Thread(target=tidy, name="camera-tidy", daemon=True).start()

    @staticmethod
    def _labelled(text, widget):
        row = Gtk.Box(spacing=6)
        row.append(Gtk.Label(label=text, width_chars=10, xalign=0))
        widget.set_hexpand(True)
        row.append(widget)
        return row

    def _watch_size(self, _window):
        self.get_surface().connect(
            "layout", lambda _surface, width, height: GLib.idle_add(self._orient, width, height))

    def _orient(self, width, height):
        landscape = width > height
        if landscape != (self.body.get_orientation() == Gtk.Orientation.HORIZONTAL):
            self.body.set_orientation(Gtk.Orientation.HORIZONTAL if landscape
                                      else Gtk.Orientation.VERTICAL)
            self.controls.set_size_request(340 if landscape else -1, -1)
            self.controls.set_valign(Gtk.Align.CENTER if landscape else Gtk.Align.END)
            # A phone on its side has some 260 points below the title bar.
            for widget, upright, flat in ((self.capture, 60, 48), (self.gallery, 60, 48),
                                          (self.flip, 60, 48), (self.snap, 60, 48),
                                          (self.pause_button, 60, 48), (self.info, 36, 24),
                                          (self.saved, 32, 16)):
                widget.set_size_request(widget.get_size_request()[0], flat if landscape else upright)
            self.gallery_image.set_pixel_size(32 if landscape else 44)
            self._look()
        return GLib.SOURCE_REMOVE

    # --- the desktop around the window: how the phone is held, lock, suspend

    def _watch_desktop(self):
        """All of it is optional: without a service the camera works upright and unlocked."""
        def sensors(_source, result):
            try:
                proxy = Gio.DBusProxy.new_for_bus_finish(result)
                self.system = proxy.get_connection()
                self.system.signal_subscribe(
                    "org.freedesktop.login1", "org.freedesktop.login1.Manager", "PrepareForSleep",
                    None, None, Gio.DBusSignalFlags.NONE,
                    lambda *event: self._sleeps(event[5].unpack()[0]))
                self._delay_sleep()
                self.sensors = proxy
                proxy.connect("g-properties-changed", held)
                proxy.call("ClaimAccelerometer", None, Gio.DBusCallFlags.NONE, 5000, None, claimed)
            except GLib.Error as error:
                log.info("The phone's orientation is unknown: %s", error.message)

        def claimed(proxy, result):
            try:
                proxy.call_finish(result)
                held(proxy)
            except GLib.Error as error:
                log.info("The phone's orientation is unknown: %s", error.message)

        def held(proxy, *_args):
            value = proxy.get_cached_property("AccelerometerOrientation")
            if value is not None:
                self._held(value.unpack())

        Gio.DBusProxy.new_for_bus(Gio.BusType.SYSTEM, Gio.DBusProxyFlags.NONE, None,
                                  "net.hadess.SensorProxy", "/net/hadess/SensorProxy",
                                  "net.hadess.SensorProxy", None, sensors)
        session = self.get_application().get_dbus_connection()
        if session is not None:
            session.signal_subscribe(
                None, "org.gnome.ScreenSaver", "ActiveChanged", None, None,
                Gio.DBusSignalFlags.NONE,
                lambda *event: self._hide("locked", event[5].unpack()[0]))

    def _delay_sleep(self):
        """The system waits with its sleep until the camera is off, 5 s at most."""
        def taken(system, result):
            try:
                reply, files = system.call_with_unix_fd_list_finish(result)
                self.sleep_lock = files.get(reply.unpack()[0])
            except GLib.Error as error:
                log.info("The system sleeps without waiting for the camera: %s", error.message)

        if self.sleep_lock is None:
            self.system.call_with_unix_fd_list(
                "org.freedesktop.login1", "/org/freedesktop/login1", "org.freedesktop.login1.Manager", "Inhibit",
                GLib.Variant("(ssss)", ("sleep", "Camera", "The camera goes off first", "delay")),
                GLib.VariantType("(h)"), Gio.DBusCallFlags.NONE, 5000, None, None, taken)

    def _sleeps(self, asleep):
        self._hide("asleep", asleep)
        if not asleep:
            self._delay_sleep()
            return

        def off():
            if self.sleep_lock is None or "asleep" not in self.hidden:
                return GLib.SOURCE_REMOVE
            if self.state not in ("stopped", "failed") or self.shot is not None or self.storing:
                return GLib.SOURCE_CONTINUE
            os.close(self.sleep_lock)
            self.sleep_lock = None
            return GLib.SOURCE_REMOVE

        if off():
            GLib.timeout_add(50, off)

    def _held(self, orientation):
        if orientation in TURNS[False] and orientation != self.orientation:
            self.orientation = orientation
            if orientation in ("left-up", "right-up"):
                self.landscape = orientation
            diag.event("orientation", held=orientation, window=self._window_turn())
            self._look()
            if self.guides is not None and self.strip == "pano":
                self._sync()  # which way it goes

    def _window_turn(self):
        """Clockwise degrees from the phone's own portrait to the window."""
        if self.guides is None or self.body.get_orientation() != Gtk.Orientation.HORIZONTAL:
            return 0
        return 90 if self.landscape == "left-up" else -90

    def _photo_turn(self):
        return TURNS[self.front][self.orientation]

    def _framed(self):
        """The preview shows the part of the photo picture that a recording would use."""
        return self.guides is not None and (
            self.video_path is not None or
            self.view.live and self._selected_mode() in VIDEO_STRIPS)

    def _look(self):
        part = (1, 1)
        if self._framed():
            (_, _, width, height), (_, _, whole, high) = (
                FACE_CROPS[self.front, True], FACE_CROPS[self.front, False])
            part = (width / whole, height / high)
        turn = self._window_turn()
        self.view.set_look(turn, self.front, part)
        live = self.view.live
        self.guides.set_look(turn if live else 0, self.front)
        self._grid_changed()

    def _light_face(self):
        """The screen as the light of the front camera: white around the picture and at its brightest."""
        lit = bool(self.light and self.light.get_active() and self.front and not self.hidden and not self.closing
                   and (self.state not in ("stopped", "failed") or self.resume))
        if lit != (self.dimmer is not None):
            self._css(self, "lit", lit)
            if lit:
                self.dimmer = self._screen()
                self.lighter = GLib.timeout_add_seconds(1, self._stay_lit)
            else:
                GLib.source_remove(self.lighter)
                before, self.dimmer = self.dimmer, None
                if before >= 0:
                    self._screen(before)

    def _stay_lit(self):
        """The shell's automatic brightness sets its own whenever the light of the room changes: that one comes back later."""
        if (changed := self._screen()) >= 0:
            self.dimmer = changed
        return GLib.SOURCE_CONTINUE

    def _screen(self, level=None):
        """Set the backlight, without a level to its brightest, through logind as the shell does. Returns what it was, -1 if nothing changed."""
        try:
            panel, = BACKLIGHTS.iterdir()
            before, most = (int((panel / name).read_text()) for name in ("brightness", "max_brightness"))
            level = most if level is None else level
            if level == before:
                return -1
            Gio.bus_get_sync(Gio.BusType.SYSTEM).call_sync(
                "org.freedesktop.login1", "/org/freedesktop/login1/session/auto", "org.freedesktop.login1.Session", "SetBrightness",
                GLib.Variant("(ssu)", ("backlight", panel.name, level)), None, Gio.DBusCallFlags.NONE, 500, None)
            return before
        except (GLib.Error, OSError, ValueError) as error:
            log.info("The brightness of the screen stays: %s", error)
            return -1

    def _hide(self, reason, hidden):
        """The app is not on the screen: give the camera back and finish what runs."""
        before = bool(self.hidden)
        (self.hidden.add if hidden else self.hidden.discard)(reason)
        self._light_face()
        if bool(self.hidden) != before:
            diag.event("visible", value=before, why=reason)
            self._claim_keys()
            if self.closing:
                pass
            elif not before:
                self._park()
            else:
                if self.last_item is not None and not self.last_item.is_file():
                    self._load_last()
                if self.resume and self.state == "stopped":
                    self._start()
        return GLib.SOURCE_REMOVE

    def _park(self):
        self.video_again = False
        # The window may return before the asynchronous stop. A cancelled
        # recording must never restart silently or with a narrower crop.
        if self.video_path is not None:
            self.video_cancelled = True
        # A photo that has yet to begin is not taken behind the lock. One whose frames the viewfinder
        # has, or the program takes, is finished, a Night Sight photo with those it has got.
        if self.lighting is not None or self.motion_wait and not self.handing and self._selected_mode() in BURSTS:
            self._cancel_motion_wait()
            self.saved.set_text(UNSEEN)
        if self.shot is not None and self.job["night"]:
            self._finish_night(0)
        if self.video_pending or self.burst_pending:
            # Preview shutdown is asynchronous. Unlock may arrive before
            # "stopped", but must never revive the pending shutter.
            self.video_pending = self.burst_pending = self.saving = False
            self.resume = True
            self.job = None
            self._quick_over()
            self.saved.set_text(UNSEEN)
            return
        if self.view.retry:  # the camera is between a failed start and another try
            self.view.retry = None
            self.resume = self.video_path is None
        elif self.video_path is not None:
            self.video_note = "Stopped when the camera was hidden."
            self._end_recording()
        elif self.sweep:
            self._finish_sweep()
        elif self.state in ("starting", "running") and not self.saving:
            self.resume = True
            self.view.stop("Camera paused")

    # --- diagnostics

    def _said(self, label, _param):
        diag.event("shown", where="status" if label is self.status else "message",
                   text=label.get_text())

    def _log_controls(self):
        now = {"mode": self._selected_mode(), "camera": self._camera(), "quality": self.quality,
               "speed": self.speed, "motion": self.motion.get_active(),
               "stabilise": self.stabilise.get_active(), "tripod": self.tripod.get_active(),
               "flash": self.flash_choice.get_selected(), "grid": self.grid_choice.get_selected(),
               "timer": self.timer_choice.get_selected(), "keys": self.keys_choice.get_selected(),
               "shape": self.shape_choice.get_selected(), "lens": self.lens_choice.get_selected(),
               "sounds": self.sounds.get_active(), "slower": self.slower, "mirror": self.mirror.get_active(),
               "light": self.light.get_active(), "level": self.level.get_active(), "codes": self.codes.get_active()}
        if now != self.logged:
            diag.event("controls", changed=[name for name in now if self.logged is None or
                                            now[name] != self.logged[name]],
                       touched=self.touched, ago_ms=round((time.monotonic() - self.touched_at) * 1000), **now)
            self.logged = now
            kept = {name: now[name] for name in ("quality", "speed", "motion", "flash", "grid", "keys", "shape",
                                               "sounds", "slower", "mirror", "level", "codes")}
            # Not under its old name: until there was a calibration that said "off" for everybody.
            kept.update(photo=self.photo_format, video=self.video_format, steady=now["stabilise"])
            if kept != self.kept:
                self.kept = kept
                try:
                    self._settings_file().parent.mkdir(parents=True, exist_ok=True)
                    self._settings_file().write_text(json.dumps(kept))
                except OSError:
                    log.warning("Could not remember the settings", exc_info=True)

    @staticmethod
    def _settings_file():
        return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "bengalos-camera.json"

    def _recall(self):
        """The choices of the last run. The mode itself always starts as Camera."""
        try:
            kept = json.loads(self._settings_file().read_text())
            self.quality = kept["quality"] if kept["quality"] in self.quality_buttons else "1080p30"
            self.speed = kept["speed"] if kept["speed"] in self.speed_buttons else 30
            self.motion.set_active(kept["motion"] is True)
            self.slower = kept["slower"] if kept.get("slower") in SLOW_MOTION else 4
            self.mirror.set_active(kept.get("mirror") is True)
            for widget, name in ((self.stabilise, "steady"), (self.level, "level"), (self.codes, "codes")):
                widget.set_active(kept.get(name) is not False)
            for widget, name in ((self.flash_choice, "flash"), (self.grid_choice, "grid")):
                widget.set_selected(kept[name] if kept[name] in range(len(widget.names))
                                    else 0)
            self.shape_choice.set_selected(int(kept.get("shape") == 1))
            if kept.get("keys") in range(4):
                self.keys_choice.set_selected(kept["keys"])
            self.sounds.set_active(kept.get("sounds") is not False)
            if kept["video"] in self.mode_keys:
                self.video_format = kept["video"]
            if kept["photo"] in self.mode_keys:
                self._choose_format(kept["photo"])
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def _add_settings(self, header):
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8, margin_start=10,
                      margin_end=10, margin_top=10, margin_bottom=10)
        self.exposure = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, -6, 6, 1)
        self.exposure.set_round_digits(0)
        self.exposure.set_size_request(200, -1)
        self.exposure.set_value(0)
        for stop in (-2, 0, 2):
            self.exposure.add_mark(stop * 3, Gtk.PositionType.BOTTOM, str(stop))
        self.exposure_label = Gtk.Label(label="Exposure · Auto", xalign=0)
        row = Gtk.Box(spacing=8)
        self.exposure_label.set_hexpand(True)
        row.append(self.exposure_label)
        reset = Gtk.Button(label="Reset")
        reset.connect("clicked", lambda *_: self.exposure.set_value(0))
        row.append(reset)
        box.append(row)
        box.append(self.exposure)
        self.exposure.connect("value-changed", self._exposure_changed)
        self.timer_choice = Choice(["Off", "3 seconds", "10 seconds"])
        self.flash_choice = Choice(["Off", "Auto", "On"])
        self.flash_label = Gtk.Label(label="Flash", xalign=0, wrap=True, max_width_chars=28)
        self.lens_choice = Choice(["Auto", "Near", "Far"])
        self.lens_label = Gtk.Label(label="Night Sight focus", xalign=0)
        self.shape_choice = Choice(["4:3", "16:9"])
        self.grid_choice = Choice(["No grid", "3 × 3", "4 × 4", "Golden ratio"])
        self.keys_choice = Choice(["Shutter", "Zoom", "Volume", "Off"])
        self.mode, self.format_label = Choice([]), Gtk.Label(xalign=0)
        for label, choice in ((self.format_label, self.mode), ("Photo shape", self.shape_choice),
                              ("Photo timer", self.timer_choice), (self.flash_label, self.flash_choice),
                              (self.lens_label, self.lens_choice), ("Framing grid", self.grid_choice),
                              ("Volume keys", self.keys_choice)):
            box.append(Gtk.Label(label=label, xalign=0) if isinstance(label, str) else label)
            box.append(choice)
        self.sounds = Gtk.CheckButton(label="Camera sounds", active=True)
        self.mirror = Gtk.CheckButton(label="Save selfies as previewed", visible=self.selector is not None)
        self.light = Gtk.CheckButton(label="Light selfies with the screen", visible=self.selector is not None)
        self.level = Gtk.CheckButton(label="Level", active=True, visible=self.has_guide)
        self.codes = Gtk.CheckButton(label="Read QR codes", active=True)
        for button in (self.sounds, self.mirror, self.light, self.level, self.codes):
            box.append(button)
        self.room = Gtk.Label(xalign=0, visible=False, css_classes=["caption"])
        box.append(self.room)
        self.timer_choice.connect("notify::selected", self._mode_changed)
        self.grid_choice.connect("notify::selected", self._grid_changed)
        self.shape_choice.connect("notify::selected", self._grid_changed)
        self.lens_choice.connect("notify::selected", lambda *_: (self._reset_tap(), self._sync()))
        self.keys_choice.connect("notify::selected", self._claim_keys)
        self.settings = Gtk.MenuButton(icon_name="open-menu-symbolic",
                                       tooltip_text="Exposure, RAW, photo timer, flash, framing grid and volume keys",
                                       popover=Gtk.Popover(autohide=False, child=Gtk.ScrolledWindow(
                                           child=box, hscrollbar_policy=Gtk.PolicyType.NEVER,
                                           propagate_natural_height=True)))
        self.settings.set_create_popup_func(self._fit)
        header.pack_start(self.settings)

    def _fit(self, button):
        """What opens stays clear of the row of the shutter and scrolls: above it, or on a phone
        on its side left of it."""
        flat = self.body.get_orientation() == Gtk.Orientation.HORIZONTAL
        _found, row = self.shutter_row.compute_bounds(self)
        _found, above = button.compute_bounds(self)
        view = button.get_popover().get_child()
        if button == self.settings:
            view.set_max_content_height(max(100, round(
                (self.get_height() if flat else row.get_y()) - above.get_y() - above.get_height()) - 60))
        else:
            view.set_max_content_width(max(100, round(row.get_x() if flat else row.get_width()) - 40))

    # --- what the helpers and the sensor offer

    def _camera(self):
        return "front" if self.front else "rear"

    def _has_quality(self, quality):
        if quality == "4K30" and OLD_VENUS and Gst.ElementFactory.find("capssetter") is None:
            return False
        return (quality == "1080p30" or
                (quality in self.video_modes[self._camera()] and
                 (self._camera(), quality) not in self.unmeasured))

    def _unavailable(self, name):
        """A short plain reason, or None when the mode really works here."""
        venus = self.get_application().venus
        if name == "camera":
            return None
        if name in ("video", "timelapse", "slowmo") and not venus:
            return f"{TITLES[name]} needs the video encoder."
        if name == "slowmo" and not self._has_quality("1080p120"):
            return "Slow Motion needs a 120 fps camera mode. None is installed."
        if name in ("night", "portrait") and "burst" not in self.mode_keys:
            return f"{TITLES[name]} needs 12 MP calibration for this camera."
        if name == "night" and "--night" not in self.shot_flags:
            return "Night Sight needs a newer sunfish-shot."
        if name == "portrait" and not self.has_portrait:
            return "Portrait needs sunfish-portrait."
        if name == "pano" and not self.has_pano:
            return "Panorama needs sunfish-pano."
        if name == "sphere" and "--sphere" not in self.pano_flags:
            return "Photo Sphere needs sunfish-pano with sphere support."
        if name == "sphere" and not self.has_guide:
            return "Photo Sphere needs the motion sensor."
        if name == "sphere" and self.front:
            return "Photo Sphere uses the rear camera."
        return None

    def _stabiliser_reason(self):
        if Gst.ElementFactory.find(STABILISER.split()[0]) is None:
            return "Stabilisation is not installed."
        if not EIS_CALIBRATION.is_file():
            return "Stabilisation needs a calibration file."
        if not EIS_TUNING.is_file():
            return "Stabilisation needs its tuning file."
        if self.front:
            return "Stabilisation needs the rear camera."
        if self._quality() not in STABILISED:
            return f"{self._quality()} has no stabilisation."
        return None

    def _zoom_reason(self):
        mode = self._selected_mode()
        if Gst.ElementFactory.find("videocrop") is None:
            return "Zoom needs the GStreamer videocrop plugin."
        if mode == "slowmo":
            return "Slow Motion has no zoom."
        if mode in ("silent", "mic") and self._quality() == "4K30":
            return "4K30 has no zoom."
        if mode in BURSTS and "--zoom" not in self.shot_flags:
            return "12 MP photos cannot zoom until sunfish-shot is updated."
        return None

    def _flash_reason(self):
        if "--flash" not in self.shot_flags:
            return "Flash needs a newer sunfish-shot."
        if self.front:
            return "The front camera has no flash."
        if self._selected_mode() not in ("burst", "raw", "portrait"):
            return "Flash applies to 12 MP photos."
        return None

    def _motion_reason(self):
        if not (self.get_application().venus and moments_available()):
            return "Motion needs the video encoder."
        return None

    def _motion_on(self, mode):
        return (mode in ("quick", "burst", "raw") and self.guides is not None and
                self.motion.get_active() and self._motion_reason() is None)

    # --- mode selection

    def _set_modes(self):
        modes = {}
        self.no_hdr = (
            "The photo program is missing" if not os.access(BURST_PROGRAM, os.X_OK) else
            "The camera’s calibration file is missing" if not os.access(
                FRONT_CALIBRATION if self.front else REAR_CALIBRATION, os.R_OK) else "")
        if self.no_hdr:
            # Not a choice, as the stock camera has none: only what is left without HDR+.
            log.warning("%s: photos are copies of the preview", self.no_hdr)
            modes["quick"] = "PNG"
        else:
            modes["burst"] = "JPEG"
            modes["raw"] = "RAW + JPEG"
        if self.get_application().venus:
            modes["silent"] = "Silent"
            if self.audio:
                modes["mic"] = "Microphone"
        self.modes, self.mode_keys = modes, list(modes)
        self._choose_format(self.mode_keys[0])

    def _choose_format(self, key):
        """The options have the formats of the mode in front, never those of the other."""
        before, video = self._format_key(), key in ("silent", "mic")
        shown = {name: text for name, text in self.modes.items()
                 if (name in ("silent", "mic")) == video}
        index = list(shown).index(key)
        with self.mode.handler_block(self.format_handler):
            if shown != self.formats_shown:
                self.formats_shown = shown
                self.mode.offer(shown.values())
            self.mode.set_selected(index)
        if before not in (None, key):
            self._format_changed()

    def _format_key(self):
        index = self.mode.get_selected()
        return list(self.formats_shown)[index] if index < len(self.formats_shown) else None

    def _selected_mode(self):
        """A capture format in Camera and Video, else the mode itself."""
        if self.mode is None:
            return "quick"
        if self.quick:
            return self.quick["mode"]
        if self.strip in ("camera", "video"):
            return self._format_key()
        return self.strip

    def _format_changed(self, *_args):
        key = self._format_key()
        if key in ("silent", "mic"):
            self.strip, self.video_format = "video", key
        elif key is not None:
            self.strip, self.photo_format = "camera", key
        self._mode_changed(self.mode, None)
        self._sync()

    def _select_strip(self, name):
        if not self._idle(starting=True):
            return
        reason = self._unavailable(name)
        if reason:
            self.hint_reason = reason
            self._sync()
            return
        self.more_open = False
        changed = name != self.strip
        if changed:
            self._reset_tap()
            self._buzz()
        if name in ("camera", "video"):
            wanted = self.photo_format if name == "camera" else self.video_format
            if wanted not in self.mode_keys:
                wanted = self.mode_keys[0] if name == "camera" else "silent"
            self.strip = name
            self._choose_format(wanted)
        self.strip = name
        self.hint_reason = ""
        self._mode_changed(self.mode, None)
        self._sync()
        if changed:
            self._end_glide()
            self.zoom_scale.set_value(self._zoom_start())
            self._check_limits()

    def _more_clicked(self, _button):
        if self._idle(starting=True):
            self.more_open = not self.more_open
            self.hint_reason = ""
            self._sync()

    def _quality_clicked(self, _button, name):
        if not self._has_quality(name):
            self.hint_reason = f"{name} needs a camera mode that is not installed."
        else:
            self.quality, self.hint_reason = name, ""
        self._sync()

    def _speed_clicked(self, _button, speed):
        self.speed = speed
        self._sync()

    def _slower_clicked(self, _button, slower):
        self.slower = slower
        self._sync()

    def _slower(self):
        """How many times slower a recording would be now."""
        return self.slower if self._has_quality(SLOW_MOTION[self.slower]) else 4

    def _swiped(self, _gesture, dx, dy):
        """As in the stock camera a finger moved 80 px sideways brings the next mode at once, up
        to the ends of the strip and without its last entry. One moved down opens the options."""
        if self.swiped or max(abs(dx), abs(dy)) < 80 or self.pinch is not None:
            return
        self.swiped = True
        if abs(dy) > abs(dx):
            if dy > 0 and self.settings.get_sensitive() and not self.sweep:
                self.settings.popup()
            return
        if self.more_open and dx > 0:
            self._more_clicked(None)
            return
        names = [name for name in ("night", "portrait", "camera", "video")
                 if self._unavailable(name) is None]
        at = names.index(self.strip) if self.strip in names else len(names)
        at += 1 if dx < 0 else -1
        if 0 <= at < len(names):
            self._select_strip(names[at])

    @staticmethod
    def _css(widget, name, wanted):
        (widget.add_css_class if wanted else widget.remove_css_class)(name)

    def _sync(self):
        """Show the controls of the selected mode and apply it to the preview."""
        if self.guides is None or not hasattr(self, "gallery"):
            return
        mode, strip = self._selected_mode(), self.strip
        recording = self.video_path is not None
        for name, button in self.strip_buttons.items():
            active = name == strip or (name == "more" and (self.more_open or
                                       strip in ("pano", "sphere", "slowmo", "timelapse")))
            self._css(button, "active", active)
            self._css(button, "unavailable", name != "more" and self._unavailable(name) is not None)
        self.more_box.set_visible(self.more_open)
        for name, button in self.quality_buttons.items():
            self._css(button, "active", name == self.quality)
            self._css(button, "unavailable", not self._has_quality(name))
        if not self._has_quality(self.quality):
            self.quality = "1080p30"
            self._css(self.quality_buttons["1080p30"], "active", True)
        for speed, button in self.speed_buttons.items():
            self._css(button, "active", speed == self.speed)
        shown = not self.more_open
        self.quality_row.set_visible(shown and strip == "video")
        stabilise = self._stabiliser_reason()
        self.stabilise.set_sensitive(stabilise is None)
        installed = Gst.ElementFactory.find(STABILISER.split()[0]) is not None
        self.stabilise.set_visible(installed)
        self.speed_row.set_visible(shown and strip == "timelapse")
        for slower, button in self.slow_buttons.items():
            self._css(button, "active", slower == self._slower())
        self.slow_row.set_visible(shown and strip == "slowmo" and self._has_quality(SLOW_MOTION[8]))
        self.mode.set_visible(strip in ("camera", "video"))
        self.format_label.set_visible(self.mode.get_visible())
        self.format_label.set_text("Sound" if strip == "video" else "File type")
        self.motion.set_visible(shown and strip == "camera")
        self.motion.set_sensitive(self._motion_reason() is None)
        self.tripod.set_visible(shown and strip == "night")
        self.tripod.set_sensitive("--tripod" in self.shot_flags)
        self.portrait_box.set_visible(shown and strip == "portrait")

        reason = self._zoom_reason()
        self._zoom_limits()
        self.zoom_row.set_visible(mode not in SWEEPS)
        if reason or mode in SWEEPS:
            self.zoom_scale.set_value(1)
        self.zoom_scale.set_sensitive(reason is None and not self.saving)
        self.zoom_stack.set_sensitive(reason is None)

        flash = self._flash_reason()
        self.flash_choice.set_sensitive(flash is None)
        self.flash_label.set_text(flash or "Flash")

        dark = mode == "night" and not self.front and {"--lens", "--focus-locked"} <= self.shot_flags
        self.lens_choice.set_visible(dark)
        self.lens_label.set_visible(dark)
        self.view.fix_lens(NIGHT_FOCUS[self.lens_choice.get_selected()] if dark else None)

        self.shape_choice.set_sensitive(mode in BURSTS and "--wide" in self.shot_flags)
        shadows = mode in BURSTS and "--shadows" in self.shot_flags
        self.shadows_row.set_visible(mode in BURSTS)
        self.shadows.set_sensitive(shadows)
        # 150 points each, 300 for one alone, and 0.7 of that where it would not fit;
        # half on a phone lying on its side, where even that is too long (ours).
        flat = self.body.get_orientation() == Gtk.Orientation.HORIZONTAL
        fit = .5 if flat else 1 if .9 * self.picture.get_height() > 400 else .7
        for slider in (self.brightness, self.shadows):
            slider.set_size_request(48, (150 if mode in BURSTS else 300) * fit)
        self.shadows.set_tooltip_text(None if shadows else "Shadows need a newer sunfish-shot.")
        self.view.set_shadows(round(self.shadows.get_value()) if shadows else 0)

        # Before the start of a guided panorama the arrows show which way it can go.
        arrows = strip == "pano" and self.has_guide and not self.front
        aside = self.orientation in ("left-up", "right-up")
        if self.sweep is None:
            self.guides.set_turning(SWEEP_WAITS if arrows else None)
        hint = self.hint_reason
        if not hint:
            if (strip == "video" and shown and
                    not all(map(self._has_quality, self.quality_buttons))):
                hint = "Dimmed sizes are not offered by this camera."
            if strip == "video" and stabilise and installed:
                hint = (hint + " " if hint else "") + stabilise
            if strip == "camera" and self._motion_reason():
                hint = self._motion_reason()
            if strip == "camera" and self.no_hdr:
                hint = f"{self.no_hdr}. Photos are only copies of the preview, with more noise."
            if reason and mode not in SWEEPS:
                hint = reason
            if strip == "slowmo":
                hint = f"Recorded at {30 * self._slower()} fps, plays {self._slower()}× slower, no sound."
            if strip == "timelapse":
                hint = f"A minute becomes {60 / self.speed:g} s, no sound."
            if strip in SWEEPS:
                hint = ("Bring each dot to the centre." if strip == "sphere" else
                        "Sweep slowly up or down. " + SWEEP_WAYS[True] if arrows and aside else
                        "Turn slowly to either side. " + SWEEP_WAYS[False] if arrows else
                        "Sweep slowly in one direction and overlap.")
            if strip == "night":
                hint = "Hold still. Tap Finish now to stop early."
            if shadows is False and mode in BURSTS and self.tap_box.get_visible():
                hint = "Shadows need a newer sunfish-shot."
        self.hint.set_text(hint)
        self.hint.set_visible(bool(hint) and not recording)
        self._light_face()
        self._look()
        self._grid_changed()
        self._apply_moments()
        self._log_controls()

    # --- volume keys

    def _claim_keys(self, *_args):
        """phosh keeps the volume keys for itself unless the window in front asks for all keys.
        That includes the power key, which _key_released therefore hands back: without a desktop
        that locks on request the keys stay with it."""
        surface = self.get_surface()
        if self.guides is None:
            return
        wanted = (self.keys_choice.get_selected() != 2 and not self.hidden and not self.closing
                  and self.keys_ready)
        if surface is None or wanted == self.keys_held or not hasattr(surface, "inhibit_system_shortcuts"):
            return
        self.keys_held = wanted
        diag.event("keys", held=wanted)
        surface.inhibit_system_shortcuts(None) if wanted else surface.restore_system_shortcuts()

    def _key(self, _controller, key, _code, _modifiers):
        """As the setting says: shutter, or zoom out with the lower key and in with any other."""
        if key == Gdk.KEY_PowerOff:
            self.power_down = True
            return True
        if key not in KEYS or self.keys_choice.get_selected() == 2:
            return False
        self._stay_awake()
        if self.hidden:
            return True
        if self.keys_choice.get_selected() == 1:
            if self.zoom_scale.get_sensitive() and self.zoom_row.get_visible():
                self.zoom_scale.set_value(self.zoom_scale.get_value() + (
                    -KEY_ZOOM_STEP if key == Gdk.KEY_AudioLowerVolume else KEY_ZOOM_STEP))
        elif self.keys_choice.get_selected() == 0 and self.key_down != key:
            if self.capture.get_sensitive():
                self.lifted = 0  # no finger on the shutter
                self.capture.emit("clicked")
        self.key_down = key
        return True

    def _key_released(self, _controller, key, _code, _modifiers):
        self.key_down = None
        if key != Gdk.KEY_PowerOff or not self.power_down:
            return
        self.power_down = False
        self._screen_saver("Lock")

    def _keys_lockable(self, ready):
        self.keys_ready = ready
        self._claim_keys()

    def _screen_saver(self, method):
        """Ask the desktop's lock. As long as it answers the camera may have the keys."""
        session = self.get_application().get_dbus_connection()

        def answered(_connection, result):
            try:
                active = session.call_finish(result).unpack()
            except GLib.Error as error:
                log.warning("The desktop cannot lock the screen and keeps its keys: %s",
                            error.message)
                self._keys_lockable(False)
            else:
                self._keys_lockable(True)
                if active:  # "GetActive": locked while the camera was starting, which no signal has told
                    self._hide("locked", active[0])

        if session is None:
            self._keys_lockable(False)
        else:
            session.call("org.gnome.ScreenSaver", "/org/gnome/ScreenSaver", "org.gnome.ScreenSaver",
                         method, None, None, Gio.DBusCallFlags.NO_AUTO_START, 2000, None, answered)

    # --- zoom, tap controls, faces

    def _zoom_most(self):
        """The stock limits: 5x in Video at 30 fps, 3x at 60 and in Slow Motion, 4x in front."""
        mode, most = self._selected_mode(), MAX_ZOOM
        if mode in VIDEO_STRIPS:
            most = 3.0 if mode == "slowmo" or (
                mode != "timelapse" and VIDEO_RATES[self._quality()] > 30) else 5.0
        return min(most, 4.0) if self.front else most

    def _zoom_start(self):
        if self._zoom_reason():
            return 1
        return 1.5 if self.strip == "portrait" and not self.front else 1

    def _zoom_limits(self):
        most = self._zoom_most()
        if most != self.zoom_scale.get_adjustment().get_upper():
            self.zoom_slider.set_range(0, math.log(most))
            self.zoom_scale.set_range(1, most)  # brings the zoom into it, too
        self.zoom_stops = () if self.front else (1.5, 2) if self.strip == "portrait" else (1, 2)
        for index, button in enumerate(self.zoom_buttons):
            button.set_visible(bool(self.zoom_stops))
            if self.zoom_stops:
                button.set_label(f"{self.zoom_stops[index]:g}×")
        self._show_zoom()

    def _show_zoom(self):
        self.zoom_label.set_text(zoom_text(self.zoom, self._zoom_most()))
        self.zoom_slider.set_value(math.log(self.zoom))
        for stop, button in zip(self.zoom_stops, self.zoom_buttons):
            self._css(button, "active", abs(stop - self.zoom) < .05)

    def _zoom_changed(self, scale):
        zoom = round(scale.get_value(), 3)
        if zoom > 1 and (self._zoom_reason() or self._selected_mode() in SWEEPS):
            scale.set_value(1)
            return
        self.zoom = zoom
        self._show_zoom()
        if self.slider_timer:
            self._show_slider()
        diag.event("zoom", settle=True, zoom=zoom)
        self.view.set_zoom(zoom)
        self.zoomed = time.monotonic()
        self.face_boxes, self.face_rects = [], []
        if self.face_ae:
            self.view.set_sensor(FACE_CONTROL, "<>")
        self._grid_changed()

    def _zoom_slid(self, slider):
        if abs(slider.get_value() - math.log(self.zoom)) > .002:  # not an echo
            if self.zoom_scale.get_sensitive():
                self.zoom_scale.set_value(math.exp(slider.get_value()))
            else:
                self._show_zoom()  # a photo is being taken

    def _show_slider(self):
        """In place of the buttons, until 4 s after its last use."""
        if self.slider_timer:
            GLib.source_remove(self.slider_timer)

        def over():
            if self.pinch is not None or self.zoom_dragged is not None:
                return GLib.SOURCE_CONTINUE
            self.slider_timer = 0
            self.zoom_stack.set_visible_child_name("buttons")
            return GLib.SOURCE_REMOVE

        self.slider_timer = GLib.timeout_add_seconds(SLIDERS_SHOWN, over)
        self.zoom_stack.set_visible_child_name("slider")

    def _zoom_press(self, gesture, *_args):
        """A button held for 150 ms becomes the slider, and the finger moves it."""
        def held():
            self.zoom_held = 0
            gesture.set_state(Gtk.EventSequenceState.CLAIMED)  # so letting go is not a tap
            self.zoom_dragged = math.log(self.zoom)
            self._show_slider()
            return GLib.SOURCE_REMOVE

        if not self.slider_timer and not self.zoom_held:
            self.zoom_held = GLib.timeout_add(150, held)

    def _zoom_drag(self, _gesture, dx, _dy):
        if self.zoom_dragged is not None and self.zoom_scale.get_sensitive():
            most = math.log(self._zoom_most())
            part = self.zoom_dragged + most * dx / max(1, self.zoom_stack.get_width())
            self.zoom_scale.set_value(math.exp(max(0, min(most, part))))

    def _zoom_release(self, *_args):
        if self.zoom_held:
            GLib.source_remove(self.zoom_held)
            self.zoom_held = 0
        self.zoom_dragged = None

    def _pinch_begin(self, *_args):
        self.pinch = 1.0  # the scale of the last event

    def _pinch_changed(self, _gesture, scale):
        if self.pinch is not None and self.zoom_scale.get_sensitive() and self.zoom_row.get_visible():
            self._show_slider()
            self.zoom_scale.set_value(pinched(self.zoom, scale / self.pinch))
            self.pinch = scale

    def _pinch_end(self, *_args):
        # The click gesture releases after the pinch ends; keep ignoring it.
        def clear():
            self.pinch = None
            return GLib.SOURCE_REMOVE
        GLib.idle_add(clear)

    def _shadows_changed(self, scale):
        diag.event("shadows", settle=True, ev=round(scale.get_value() / 3, 2))
        self.slid = time.monotonic()
        self._tap_used()
        if self.shadows.get_sensitive():
            self.view.set_shadows(round(scale.get_value()))

    def _reset_tap(self):
        """Back to automatic: a new tap, another mode or camera, or the time is over."""
        self.tap_box.set_visible(False)
        self.hold.set_active(False)
        self.shadows.set_value(0)
        self.exposure.set_value(0)
        self.tapped, self.slid = None, False
        self._end_hold()
        self._release_focus()

    def _end_hold(self):
        if self.focus_timer:
            GLib.source_remove(self.focus_timer)
            self.focus_timer = 0
        self._end_moving()

    def _end_moving(self):
        if self.moving is not None:
            self.moving.stop()
            self.moving = None

    def _release_focus(self):
        if self.view.focus is not None:
            self.view.set_focus(None, self.video_path is not None)
            self._grid_changed()

    def _locked(self, button):
        self.view.hold(button.get_active(), self.front)
        self._show_exposure()
        diag.event("lock", on=button.get_active(), held=self.view.held)
        self._tap_used()
        if button.get_active():
            self._end_hold()
            self.saved.set_text("AF / AE lock")
        else:
            self._reset_tap()  # opened, everything is automatic again

    def _tap_used(self):
        """The sliders go 4 s after their last touch. What they set stays, see _hold_focus."""
        if self.tap_timer:
            GLib.source_remove(self.tap_timer)
        self.tap_timer = 0

        def over():
            self.tap_timer = 0
            self.tap_box.set_visible(False)
            return GLib.SOURCE_REMOVE

        if self.tap_box.get_visible():
            self.tap_timer = GLib.timeout_add_seconds(SLIDERS_SHOWN, over)

    def _hold_focus(self):
        """Back to automatic by itself, unless it is locked: see FOCUS_HOLD."""
        mode, start, seen = self._selected_mode(), time.monotonic(), None
        lasts = FOCUS_HOLD.get(mode)
        if lasts is None and self.front:
            lasts = FOCUS_HOLD_FRONT + PHOTO_DELAYS[self.timer_choice.get_selected()]

        def over():
            nonlocal seen
            if self.saving or self.countdown or self.closing:
                return GLib.SOURCE_CONTINUE  # the picture is taken with what was chosen for it
            now = time.monotonic()
            if any(scale.has_css_class("dragging") for scale in (self.brightness, self.shadows)):
                self.slid = now
            if lasts is not None:
                if now - max(start, self.slid) < lasts:
                    return GLib.SOURCE_CONTINUE
            elif now - start < FOCUS_HOLD_PHOTO:
                return GLib.SOURCE_CONTINUE
            elif mode == "night":
                lens = self.view.sensor_value("lens-position") or 0, self.zoom
                if self.moving is None:
                    try:
                        self.moving = CornerShift(*lens)
                    except OSError:  # without a gyro it holds until the next tap
                        self.focus_timer = 0
                        return GLib.SOURCE_REMOVE
                self.moving.set_lens(*lens)
                if self.moving.shift <= MOVED:
                    return GLib.SOURCE_CONTINUE
            else:
                before, seen = seen, self.view.sensor_value("debug-af-scene-changes")
                if seen is None:
                    if self.slid:
                        return GLib.SOURCE_CONTINUE
                elif before in (None, seen) or now - self.slid < SLID:
                    return GLib.SOURCE_CONTINUE
            self.focus_timer = 0
            diag.event("tap-over", slid=bool(self.slid), scene=seen)
            self._reset_tap()
            return GLib.SOURCE_REMOVE

        self.focus_timer = GLib.timeout_add(100, over)

    def _show_exposure(self):
        ev = self.view.ev_thirds / 3
        self.exposure_label.set_text(("Exposure · Auto" if self.view.held is None else "Exposure · Locked") +
                                     (f" · {ev:+.2f} EV" if ev else ""))

    def _exposure_changed(self, scale):
        thirds = round(scale.get_value())
        if self.view.ev_thirds == thirds:
            return
        try:
            self.view.set_exposure(thirds)
        except (TypeError, ValueError):
            log.exception("Exposure adjustment failed")
            scale.set_value(self.view.ev_thirds)
            self.saved.set_text("Exposure adjustment unavailable")
            return
        self._show_exposure()
        self.slid = time.monotonic()
        self._tap_used()
        diag.event("exposure", settle=True, lock=self.view.held is not None, ev=round(thirds / 3, 2))

    def _tap_pressed(self, _gesture, _presses, x, y):
        self.press = x, y

    def _canvas(self, x, y):
        """A point of the picture widget on its upright content, and the size of that."""
        width, height = self.picture.get_width(), self.picture.get_height()
        turn = self.view.look[0] if self.view.live else 0
        if turn == 90:
            return y, width - x, height, width
        if turn == -90:
            return height - y, x, height, width
        return x, y, width, height

    def _focus_tap(self, _gesture, presses, x, y):
        press, self.press = self.press, None
        if press is not None and math.dist(press, (x, y)) > 24:
            return  # a swipe or a drag
        if (self.state != "running" or self.saving or self.closing or self.countdown or
                self.texture is None or self.pending_front is not None or self.sweep or
                self.pinch is not None):
            return
        point = focus_point(*self._canvas(x, y), *upright_size(self.texture), self._framed(),
                            self.zoom)
        if point is None:
            return
        diag.event("tap", presses=presses, x=round(x), y=round(y), sensor=point,
                   picture=(self.picture.get_width(), self.picture.get_height()))
        again = (presses == 1 and self.view.focus is not None and self.tapped is not None
                 and math.dist(self.tapped, (x, y)) <= 28)
        self._reset_tap()  # each tap starts from automatic
        if again:
            return  # a second one inside the ring only ends the first
        if presses > 1:
            if self.zoom_scale.get_sensitive() and self.zoom_row.get_visible():
                start = self._zoom_start()
                self._zoom_to(2 if abs(self.zoom - start) < .01 else start)
            return
        self.lens_choice.set_selected(0)
        self.tapped = x, y
        self.tap_box.set_visible(True)
        self._tap_used()
        self._hold_focus()
        self._sync()
        if self.front:
            return
        self.view.set_focus((*point, focus_ratio()), self.video_path is not None)
        self._grid_changed()
        self.guides.focusing()
        self._follow_focus()

    def _zoom_to(self, wanted):
        """The stock glide of a zoom button or a double tap: half a second, slower to its end."""
        before, start = self.zoom, time.monotonic()

        def step(*_args):
            part = min(1, (time.monotonic() - start) / .5)
            if part == 1 or self.pinch is not None or not self.zoom_scale.get_sensitive():
                self.glide = 0
            if self.pinch is None and self.zoom_scale.get_sensitive():
                self.zoom_scale.set_value(before + (wanted - before) * (1 - (1 - part) ** 2))
            return self.glide != 0

        self._end_glide()
        self.glide = GLib.timeout_add(16, step)

    def _end_glide(self):
        if self.glide:
            GLib.source_remove(self.glide)
            self.glide = 0

    def _follow_focus(self):
        """Fade the ring once the lens has settled. Needs a libcamerasrc that exposes AfState;
        without one the ring stays until the focus is released."""
        point, started, searched = self.view.focus, time.monotonic(), []
        self.seeking = started
        self._forget_3a()

        def over():
            if self.seeking == started:  # and no later tap
                self.seeking = 0
            return GLib.SOURCE_REMOVE

        def look():
            state, late = self.view.sensor_value("af-state"), time.monotonic() - started
            if state is None or self.view.focus != point or late > 5:
                return over()
            if state == 1:
                searched.append(late)
            # The first reports still belong to the focus before the tap.
            if state in (2, 3) and (searched or late > 1.5):
                diag.event("focus", state=state, ms=round(late * 1000))
                self.guides.focusing(found=True)
                return over()
            return GLib.SOURCE_CONTINUE

        GLib.timeout_add(100, look)

    def _grid_changed(self, *_args):
        if self.guides is not None:
            texture = self.texture if self.state == "running" else None
            self.guides.set_grid(texture, self.grid_choice.get_selected(),
                                 self.view.focus, self._framed(),
                                 self.face_boxes, self.zoom, WIDE if self._is_wide() else 1)

    def _is_wide(self):
        return bool(self.shape_choice.get_selected() and "--wide" in self.shot_flags and
                    self._selected_mode() in BURSTS)

    def _apply_moments(self):
        photo = (self.state == "running" and self.video_path is None and not self.closing
                 and self.guides is not None)
        recording = (self.face_ae and self.video_path is not None and self.state == "running"
                     and not self.closing and self.video_kind == "video"
                     and self.video_quality == "1080p30")
        wanted = recording or (photo and self._selected_mode() in STILLS)
        if wanted and self.has_faces and self.faces is None:
            try:
                self.faces = FaceTracker(self._faces_found, self._faces_failed,
                                         FACE_VIDEO_SIZE if recording else FACE_SIZE,
                                         self.front, recording)
            except (OSError, RuntimeError):
                log.warning("Face detection could not start", exc_info=True)
                self.has_faces = False
        elif self.faces is not None and not wanted:
            self._stop_faces()
        self._aids(photo)
        self.view.set_faces(self.faces is not None or self.reader is not None)
        self.view.set_moments(photo and self._motion_on(self._selected_mode()))
        # As the stock camera: only for photos, and not on a hot phone.
        mode = self._selected_mode()
        self.view.set_toned(mode in BURSTS and self.heat < TONE_HEAT, mode == "night")

    def _aids(self, photo):
        """The level and the reader of QR codes run only beside a photo preview."""
        level = photo and self.level.get_active() and self.has_guide and self._selected_mode() in STILLS
        if level and self.leveller is None:
            try:
                self.leveller = Level(self._levelled)
            except OSError:
                log.warning("No level", exc_info=True)
        elif self.leveller is not None and not level:
            self.leveller.stop()
            self.leveller, self.guides.level = None, None
            self._grid_changed()
        codes = photo and self.codes.get_active() and self._selected_mode() in ("quick", "burst", "raw")
        if codes and self.reader is None:
            try:
                self.reader = CodeReader(self._code_found)
            except (OSError, AttributeError):
                log.warning("QR codes cannot be read", exc_info=True)
                self.codes.set_active(False)
        elif self.reader is not None and not codes:
            self.reader.stop()
            self.reader = None

    def _levelled(self, sensor, tilt):
        """The line shows near the level, as in the stock camera; how near is ours."""
        if sensor is self.leveller:
            self.guides.level = tilt if tilt is not None and abs(tilt) <= 10 else None
            self.guides.queue_draw()
            self._grid_changed()
        return GLib.SOURCE_REMOVE

    def _code_found(self, reader, text):
        """Only shown: nothing opens without a press."""
        if reader is self.reader:
            self.code = text
            page = web_address(text)
            # By the name of its host: what stands before an @ is not where it leads.
            self.chip_text.set_text("Open " + urllib.parse.urlsplit(page).hostname + urllib.parse.urlsplit(page).path
                                    if page else "Copy “" + " ".join(text.split()) + "”")
            self.chip.set_visible(True)
            if self.chip_timer:
                GLib.source_remove(self.chip_timer)
            self.chip_timer = GLib.timeout_add_seconds(4, self._hide_chip)
        return GLib.SOURCE_REMOVE

    def _hide_chip(self):
        self.chip_timer = 0
        self.chip.set_visible(False)
        return GLib.SOURCE_REMOVE

    def _use_code(self, _button):
        page = web_address(self.code)
        try:
            if page:
                Gio.AppInfo.launch_default_for_uri(page, None)
            else:
                self.get_clipboard().set(self.code)
                self.saved.set_text("Copied the text of the code.")
        except GLib.Error:
            log.warning("Could not open a code")
            self.saved.set_text("Couldn’t open the address.")

    def _stop_faces(self):
        if self.faces is not None:
            self.faces.stop()
            self.faces = None
            if self.face_ae:
                self.view.set_sensor(FACE_CONTROL, "<>")
        self.face_boxes, self.face_score, self.face_rects = [], 0.0, []

    def _faces_found(self, tracker, boxes, score, when):
        # Frames cut before the last zoom, or on their way then, show the faces elsewhere.
        if (tracker is self.faces and when > self.zoomed + .15
                and time.monotonic() - when < FACE_AGE):
            self.face_boxes, self.face_score, self.faces_at = boxes, score, when
            if self.face_ae:
                rects = [face_rect(box, tracker.front, tracker.video, self.zoom) for box in boxes]
                self.face_rects = rects
                self.view.set_sensor(FACE_CONTROL,
                                     "<%s>" % ",".join("<%d,%d,%d,%d>" % r for r in rects))
            self._grid_changed()
        return GLib.SOURCE_REMOVE

    def _faces_failed(self, tracker):
        if tracker is self.faces:
            self.has_faces = False
            self._stop_faces()
            self._grid_changed()
            self.saved.set_text("Face boxes stopped working.")
        return GLib.SOURCE_REMOVE

    def _moment(self, when, jpeg):
        # Streaming thread. deque appends and the face queue are thread safe.
        self.moments.append((when, jpeg, self.face_score))

    def _face_frame(self, frame):
        tracker, reader = self.faces, self.reader
        if tracker is not None:
            tracker.submit(frame)
        if reader is not None:
            reader.submit(frame)

    def _warning(self, element, warning):
        if self.video_path and element == STABILISER.split()[0]:
            why = "the gyro was unavailable"
            if warning.matches(Gst.ResourceError.quark(), Gst.ResourceError.NOT_FOUND):
                why = "its tuning file is missing or damaged"
            elif warning.matches(Gst.ResourceError.quark(), Gst.ResourceError.SETTINGS):
                why = "its calibration is out of date"
            self.video_note = f"This clip is not stabilised: {why}."
            self.saved.set_text(self.video_note)

    # --- camera and state

    def _idle(self, starting=False):
        return ((self.state in ("running", "stopped") or starting and self.state == "starting") and not self.saving and not self.closing
                and self.video_path is None and self.pending_front is None and not self.countdown
                and self.sweep is None)

    def _update_selector(self):
        idle = self._idle()
        if self.settings is not None:
            self.settings.set_sensitive(idle or (self.state == "running" and
                                                self.video_path is not None and not self.closing))
        if self.selector is not None:
            self.selector.set_sensitive(idle)
        if self.guides is not None:
            self.flip.set_sensitive(idle and self.selector is not None)
            self.options.set_sensitive(idle)
            for button in self.strip_buttons.values():
                button.set_sensitive(self._idle(starting=True))
            # While recording two other buttons stand beside the shutter.
            clip = self.video_path is not None and self.video_kind == "video"
            running = clip and self.state == "running" and not self.stop_wanted
            held = self._held_shutter()
            self.padlock.set_visible(held)
            self.snap.set_visible(clip and not held)
            self.pause_button.set_visible(clip)
            self.gallery.set_visible(not clip and not held)
            self.flip.set_visible(not clip and self.selector is not None)
            self.pause_button.set_sensitive(running)
            self.snap.set_sensitive(running and not self.snapping)
            # Another app on the screen would end a recording.
            self.gallery.set_sensitive(self.last_item is not None and self.video_path is None
                                       and not self.video_pending and self.sweep is None)
            self.zoom_scale.set_sensitive(self._zoom_reason() is None and not self.saving
                                          and self.sweep is None)

    def _camera_changed(self, selector, _param):
        # A switch completes only after GStreamer confirms NULL. Never start
        # another camera on a late callback, failed shutdown or closing window.
        current = self.front if self.pending_front is None else self.pending_front
        selected = selector.get_selected()
        if selected == int(current):
            return
        if not selector.get_sensitive() or selected not in (0, 1) or self.closing:
            selector.set_selected(int(current))
            return
        self.pending_front = bool(selected)
        self._freeze()
        self.texture = None
        self.saved.set_text("Switching camera…")
        if self.state == "running":
            self.view.stop()
        else:
            self._switch_camera()

    def _switch_camera(self):
        self.front, self.pending_front = self.pending_front, None
        self.view.focus = None
        strip = self.strip
        self.formats[not self.front] = photo = self.photo_format
        self.more_open, self.hint_reason = False, ""
        self._set_modes()
        if self.guides is not None:
            # Stay in the mode where the other camera has it.
            strip = "camera" if self._unavailable(strip) else strip
            wanted = (self.video_format if strip == "video" else
                      self.formats.get(self.front, photo))
            if wanted in self.mode_keys:
                self._choose_format(wanted)
            self.strip = strip
            self._reset_tap()
            self._end_glide()
            self._zoom_limits()
            self.zoom_scale.set_value(self._zoom_start())
            self._forget_topshot()
        self._mode_changed(self.mode, None)
        self.saved.set_text("Photos save to Pictures/Camera")
        self._start()

    def _start(self):
        if not self.closing and not self.burst_pending and self.shot is None and not self.assembling:
            self.resume = bool(self.hidden)
            if self.hidden:
                self._state_changed("stopped", "Camera paused")
                return GLib.SOURCE_REMOVE
            self.texture = None
            self.view.rate = 0
            description = FRONT_PIPELINE if self.front else PIPELINE
            room = memory_available()
            self.view.ring = RING if self.has_ring and (room is None or room > RING_MEMORY) else 0
            self.view.start(description if self.mode is not None else None)
        return GLib.SOURCE_REMOVE

    def _toggle(self, _button):
        if self.sweep:
            self._cancel_sweep("Cancelled.")
            return
        if self.closing or self.burst_pending or self.shot is not None or self.video_path or self.video_pending:
            return
        self.hidden.clear()  # whoever presses it sees the window
        if self.state == "running":
            self.view.stop()
        elif self.state == "stopped":
            self._start()

    def _freeze(self):
        """Keep the last frame, dimmed, until the next pipeline shows one."""
        if self.guides is None or self.texture is None or self.hidden:
            return
        still = (self._thumbnail(max(160, self.picture.get_height()))
                 if isinstance(self.texture, Viewfinder) else self.picture.get_paintable())
        if still is not None:
            self.frozen = True
            self.picture.set_paintable(still)
            self._shade()

    def _shade(self):
        self._css(self.picture, "frozen", self.frozen)

    def _blink(self):
        """The shutter of the stock camera: 76 % black for 66 ms, then gone in 166 ms."""
        def back():
            self._css(self.picture, "shut", False)
            return GLib.SOURCE_REMOVE
        self._css(self.picture, "shut", True)
        GLib.timeout_add(66, back)

    def _feedback(self, event, hints):
        """Through feedbackd, which knows whether the user wants sound and vibration."""
        session = self.get_application().get_dbus_connection()
        if session is not None:
            session.call("org.sigxcpu.Feedback", "/org/sigxcpu/Feedback", "org.sigxcpu.Feedback",
                         "TriggerFeedback", GLib.Variant("(ssa{sv}i)", (APP_ID, event, hints, -1)),
                         None, Gio.DBusCallFlags.NO_AUTO_START, 500, None, None)

    def _buzz(self):
        """A short tick."""
        if os.environ.get("BENGALOS_CAMERA_HAPTICS") != "0":
            self._feedback("button-pressed", {})

    def _sound(self, name):
        if self.guides is not None and self.sounds.get_active():
            self._feedback("camera-shutter",
                           {"sound-file": GLib.Variant("s", str(SOUNDS / (name + ".oga")))})

    # --- storage, heat, and the screen of a long time lapse

    def _check_limits(self):
        """Every 30 s and when the mode changes, as in the stock camera."""
        if self.closing:
            return GLib.SOURCE_REMOVE
        self._check_heat()
        if self._too_hot() and self.video_path is not None and self.state == "running":
            self.video_note = "Recording stopped. Close Camera until device cools off."
            self._finish_video()
        try:
            self._tell_room(free_space())
        except OSError:
            log.exception("Could not check free storage")
        return GLib.SOURCE_CONTINUE

    def _check_heat(self):
        degrees = skin_temperature()
        level = 0 if degrees is None else heat_level(degrees, self.heat)
        if level != self.heat:
            self.heat = level
            diag.event("heat", level=level, skin=degrees)
            self._apply_moments()

    def _too_hot(self):
        return self.heat >= EMERGENCY

    def _tell_room(self, free):
        """Said below 50 photos or 6 minutes, and again for every 25 MB less."""
        size = PHOTO_COUNTS + (4.3 * MB if self.motion.get_active() else 0) + (
            13 * MB if self.photo_format == "raw" else 0)
        photos, minutes = int(free / size), int(free * 8 / VIDEO_COUNTS[self.quality] / 60)
        self.room.set_text(f"Room for {photos} photos or {minutes} min of video")
        self.room.set_visible(photos < 50 or minutes < 6)
        if not (self.strip in ("camera", "portrait", "night") and photos < 50 or
                self.strip == "video" and minutes < 6):
            self.room_told = None
        elif self._idle() and (self.room_told is None or free < self.room_told):
            self.room_told = max(0, free - 25 * MB)
            self.saved.set_text("Storage low. The menu shows what is left.")

    def _light(self):
        """The picture is back; a running time lapse goes dark again in a minute."""
        if self.dim_timer:
            GLib.source_remove(self.dim_timer)
            self.dim_timer = 0
        if self.dimmed:
            self.dimmed = 0
            self._css(self.picture, "dimmed", False)
            self.cover.set_transition_duration(0)
            self.cover.set_reveal_child(False)
            self.cover.set_can_target(False)
            self.get_titlebar().set_visible(True)
        if self.video_path is not None and self.video_kind == "timelapse" and self.state == "running":
            self.dim_timer = GLib.timeout_add_seconds(DIM_AFTER[0], self._dim)

    def _dim(self):
        self.dimmed += 1
        if self.dimmed == 1:
            self._css(self.picture, "dimmed", True)
            self.saved.set_text(DIMMED)
        elif self.dimmed == 2:
            self.cover.set_transition_duration(3000)
            self.cover.set_reveal_child(True)
            self.cover.set_can_target(True)
            self.get_titlebar().set_visible(False)
        else:  # so that the words do not burn in
            self.cover_text.set_margin_top(48 + 30 * (self.dimmed % 2))
        self.dim_timer = GLib.timeout_add_seconds(DIM_AFTER[min(self.dimmed, 2)], self._dim)
        return GLib.SOURCE_REMOVE

    def _touched(self, controller, _event=None):
        """As in the stock camera a touch beside the open options only closes them, but the row
        of the shutter still works. For the log: the words under the finger, inside out.
        True: the touch goes no further."""
        event = controller.get_current_event()  # the argument is empty in Python
        if (event.get_event_type() in (Gdk.EventType.BUTTON_RELEASE, Gdk.EventType.TOUCH_END)
                and event.get_event_sequence() == self.finger_sequence):
            self.lifted = time.monotonic_ns()
        if event.get_event_type() not in (Gdk.EventType.BUTTON_PRESS, Gdk.EventType.TOUCH_BEGIN):
            return False
        now = time.monotonic_ns()
        native = Gtk.Native.get_for_surface(event.get_surface())
        _found, x, y = event.get_position()
        left, top = native.get_surface_transform()
        widget, words, shutter = native.pick(x - left, y - top, Gtk.PickFlags.DEFAULT), [], False
        while widget not in (None, native):
            kind = type(widget).__name__
            text = widget.get_tooltip_text() or (hasattr(widget, "get_label") and widget.get_label())
            if text or kind in ("Scale", "Picture"):
                words.append(f"{kind} {text}" if text else kind)
            shutter = shutter or widget == getattr(self, "shutter_row", None)
            if widget == self.capture:
                self.finger, self.lifted = now, 0
                self.finger_sequence = event.get_event_sequence()
            widget = widget.get_parent()
        self.touched, self.touched_at = " < ".join(words[:3]), time.monotonic()
        diag.event("touch", on=self.touched)
        taken = self.dimmed > 0  # this touch only brings the picture back
        if self.guides is not None and native == self:
            for button in (self.settings, self.top_button):
                if button.get_popover().get_visible():
                    button.popdown()
                    taken = taken or not shutter
        self._stay_awake()
        return taken

    def _inhibit(self, flags):
        try:
            return self.get_application().inhibit(self, flags, "Using the camera") or 0
        except Exception:
            log.warning("The desktop could not inhibit idle while using the camera",
                        exc_info=True)
            return 0

    def _stay_awake(self, *_args):
        """The screen stays on for two minutes after the last touch, as in the stock camera,
        and for as long as something is being taken."""
        if self.guides is not None:
            self._light()
        if self.awake:
            GLib.source_remove(self.awake)
            self.awake = 0
        if self.state != "running" or self.closing:
            return
        if not self.inhibit_cookie:
            self.inhibit_cookie = self._inhibit(Gtk.ApplicationInhibitFlags.IDLE)

        def over():
            if self.video_path or self.saving or self.sweep or self.countdown or self.holding:
                return GLib.SOURCE_CONTINUE
            self.awake = 0
            self._release_inhibit()
            return GLib.SOURCE_REMOVE

        self.awake = GLib.timeout_add_seconds(AWAKE, over)

    def _hold_suspend(self):
        """Time lapses and tripod nights run long enough for automatic suspend."""
        self._release_inhibit()
        self.holding = True
        self.inhibit_cookie = self._inhibit(Gtk.ApplicationInhibitFlags.IDLE |
                                            Gtk.ApplicationInhibitFlags.SUSPEND)

    def _release_inhibit(self):
        self.holding = False
        if self.inhibit_cookie:
            cookie, self.inhibit_cookie = self.inhibit_cookie, 0
            try:
                self.get_application().uninhibit(cookie)
            except Exception:
                log.warning("The desktop could not release the camera idle inhibitor",
                            exc_info=True)

    def _state_changed(self, state, message):
        now = time.monotonic()
        diag.event("state", state=state, before=self.state, after_ms=round((now - self.since) * 1000),
                   text=message)
        self.since, self.state = now, state
        if state == "stopping":
            self._freeze()
        if state != "running":
            if self.countdown:
                self._cancel_countdown()
            if self.motion_wait:
                lost = self.handing
                self._cancel_motion_wait()
                if lost:
                    self.saved.set_text("The camera stopped. The photo was not taken.")
                    if self.closing:
                        self._shut()
            if self.sweep:
                self._finish_sweep("The camera stopped.")
            if self.guides is not None:
                self._stop_faces()
                self._aids(False)
        if state == "starting":
            for job in self.background:
                if job.get("motion") and job["frames"] is None:
                    job["frames"] = self._moments_around(job["shutter"])
            self.moments.clear()  # they may show the other camera
        self._grid_changed()
        if state == "video-eos":
            self.video_complete = True
        if state in ("stopped", "failed"):
            if self.pending_front is not None:
                if state == "stopped" and not self.closing:
                    self._switch_camera()
                    return GLib.SOURCE_REMOVE
                self.pending_front = None
                self.selector.set_selected(int(self.front))
                self.saved.set_text("Camera switch cancelled")
            if self.video_pending:
                self.video_pending = False
                self.saving = False
                if state == "stopped" and not self.closing and not self.hidden:
                    self._start_video()
                    return GLib.SOURCE_REMOVE
                self._quick_over()
                self.saved.set_text("Recording cancelled")
                self.resume = bool(self.hidden)
            if self.video_path:
                self._publish_video()
                again, self.video_again = self.video_again, False
                if state == "stopped" and not self.closing:
                    self._start_video() if again else self._start()
                    return GLib.SOURCE_REMOVE
        if state == "running":
            if not self.versions_logged:
                self.versions_logged = True  # now the camera library is loaded
                diag.event("versions", running=versions, system=system_state)
                if self.guides is not None:
                    GLib.idle_add(lambda: self._check_limits() and False)
            log.info("Preview running, first frame displayed (%s)", "front" if self.front else "rear")
            if self.holding and not self.video_path:
                self._release_inhibit()  # the long exposure is over
            if self.video_path:
                log.info("Video recording started")
                diag.event("recording", path=self.video_path.name,
                           first_frame_ms=round((now - self.pressed) * 1000), system=system_state)
                self.leadin_since = time.monotonic()
                self.recording_since = self.view.opened or self.leadin_since
                self.paused = None
                self._show_pause()
                self.video_timer = GLib.timeout_add(200, self._recording_time)
                message = "Get ready…" if self.view.leadin is not None else "Recording 00:00"
                self.capture.set_label("Stop" if self.video_kind == "timelapse" else "Stop Video")
                if self.video_kind == "timelapse":
                    self._hold_suspend()
            elif self.taken:
                diag.event("preview-back", ms=round((now - self.taken) * 1000))
                self.back = now
            self.taken = 0
            self._stay_awake()
        elif state == "failed" or (state == "stopped" and (not self.burst_pending or self.closing)):
            self._release_inhibit()
        if self.burst_pending and state in ("stopped", "failed"):
            self.burst_pending = False
            if state == "stopped" and not self.closing and not self.hidden:
                self._start_burst()
                return GLib.SOURCE_REMOVE
            self.saving = False
            self.job = None
            self.resume = bool(self.hidden)
            self._release_inhibit()
            self.saved.set_text(UNSEEN if self.hidden else "Burst cancelled")
        if self.mode is not None:
            self.mode.set_sensitive(state == "running" and not self.saving and not self.closing
                                    and self.video_path is None)
        if state in ("stopped", "failed"):
            self.frozen = False
            self.picture.set_paintable(None)
            self._shade()
        self.status.set_text(message)
        if self.guides is not None:
            self._sync()
        self._update_selector()
        self.toggle.set_label("Stop" if state == "running" else "Start")
        self.toggle.set_sensitive(state in ("running", "stopped") and self.video_path is None)
        self.capture.set_sensitive(state == "running" and self.texture is not None
                                   and not self.saving and not self.stop_wanted
                                   or self._held_shutter())
        if self.closing and state in ("stopped", "failed"):
            self._leave()
        elif self.hidden and state == "running" and self.video_path:
            self._park()
        elif self.resume and state == "stopped" and not self.hidden:
            self._start()
        return GLib.SOURCE_REMOVE

    def _frame(self, texture):
        if self.closing or self.view.stopping or self.state not in ("starting", "running"):
            return
        first = self.texture is None
        self.texture = texture
        self.picture.set_paintable(mirrored(texture) if self.front and not isinstance(texture, Viewfinder)
                                   else texture)
        if self.frozen:
            self.frozen = False
            self._shade()
        if self.state == "starting":
            self._state_changed("running", "Ready")
        elif first:
            self._grid_changed()
        self.capture.set_sensitive(not self.saving and self.state == "running"
                                   and not self.stop_wanted or self._held_shutter())

    # --- shutter

    def _cancel_countdown(self):
        if self.countdown:
            GLib.source_remove(self.countdown)
            self.countdown = 0
        self.count_label.set_visible(False)
        self._mode_changed(self.mode, None)
        self._update_selector()
        if self.state == "running" and not self.closing:
            self.status.set_text("Ready")
            self.mode.set_sensitive(True)
            self.toggle.set_sensitive(True)

    def _start_countdown(self, seconds):
        deadline = time.monotonic() + seconds
        generation, mode = self.view.generation, self._selected_mode()
        said = [None]

        def tick():
            if not self.countdown:
                return GLib.SOURCE_REMOVE
            if (self.closing or self.state != "running" or self.view.generation != generation
                    or self._selected_mode() != mode or self.saving or self.video_path):
                self._cancel_countdown()
                return GLib.SOURCE_REMOVE
            remaining = math.ceil(deadline - time.monotonic())
            if remaining <= 0:
                self.countdown = 0
                self._cancel_countdown()
                self._capture(None, elapsed=True)
                return GLib.SOURCE_REMOVE
            if remaining != said[0]:
                said[0] = remaining
                if remaining <= 3:
                    self._sound(LAST_TICK_SOUND if remaining == 1 else TICK_SOUND)
            self.count_label.set_text(str(remaining))
            self.status.set_text(f"Taking photo in {remaining} s")
            return GLib.SOURCE_CONTINUE

        self.countdown = GLib.timeout_add(100, tick)
        self.mode.set_sensitive(False)
        self.toggle.set_sensitive(False)
        self.capture.set_label("Cancel")
        self.count_label.set_visible(True)
        self._update_selector()
        tick()

    def _refusal(self, mode):
        """Why a capture must not start now: heat, storage or memory."""
        video = mode in VIDEO_STRIPS
        self._check_heat()
        if video and self._too_hot():
            return "Device is too hot. Close Camera until device cools off."
        try:
            if free_space() < (VIDEO_SPACE if video else
                               SWEEP_SPACE if mode in SWEEPS else PHOTO_SPACE):
                return "Not enough free storage. Nothing was captured."
        except OSError:
            log.exception("Could not check free storage")
        busy = "Still saving the last photo. Try again in a moment."
        if self.background and (mode == "slowmo" or
                                mode in ("silent", "mic") and self._quality() != "1080p30"):
            return busy
        if mode in BURSTS or mode in SWEEPS:
            if mode == "portrait" and sum(job["mode"] == mode for job in self.background) >= PORTRAITS:
                return busy
            available = memory_available()
            # A new Night Sight looks itself whether there is room to keep its frames for the zoom.
            photos = self.background + [{"mode": mode, "zoom": 1 if mode == "night" else self.zoom, "night": mode == "night"}]
            if available is not None and (
                    available - memory_wanted(photos, "--ring" in self.shot_flags) < CAPTURE_SPARE):
                return busy if self.background else "Not enough free memory. Close other apps and try again."
        return None

    def _capture(self, _button, elapsed=False):
        now = time.monotonic_ns()
        down, up = self.finger, self.lifted
        self.lifted = 0  # they belong to one press
        if elapsed or not down <= up or now - up > 1e9:
            down = up = now
        if self.job and self.job.get("night") and self.shot is not None and not self.closing:
            self._finish_night()
            return
        if self.sweep:
            self._finish_sweep()
            return
        if self.closing or self.texture is None or self.saving or self.state != "running":
            return
        if self.video_path:
            self._stop_video()
            return
        if self.countdown:
            self._cancel_countdown()
            return
        mode = self._selected_mode()
        if self.mode is not None:
            if self.hint_reason:
                self.hint_reason = ""
                self._sync()
            if self.strip not in ("camera", "video") and self._unavailable(self.strip):
                self.saved.set_text(self._unavailable(self.strip))
                return
            refusal = self._refusal(mode)
            if refusal:
                diag.event("refused", why=refusal, behind=len(self.background))
                self.saved.set_text(refusal)
                return
            if not elapsed and mode in STILLS:
                delay = PHOTO_DELAYS[self.timer_choice.get_selected()]
                if delay:
                    self._start_countdown(delay)
                    return
            self.presses += 1
            if mode in SWEEPS:
                self._start_sweep(mode)
                return
        self.saving = True
        self.pressed = time.monotonic()
        # The picture is that of the press.
        self.flash_at_press = self.flash_choice.get_selected() if self.guides is not None else 0
        self.framed = self.zoom, self._photo_turn() + (MIRRORED if self.front and self.mirror and
                                                       self.mirror.get_active() else 0)
        self._update_selector()
        # A button that turns insensitive would lose the finger that holds it.
        self.capture.set_sensitive(self._held_shutter())
        if self.mode is None:
            self._capture_quick()
            return
        diag.event("shutter", mode=mode, zoom=self.zoom, focus=self.view.focus,
                   ev=round(self.view.ev_thirds / 3, 2), held=self.orientation)
        if mode in VIDEO_STRIPS:
            self._buzz()  # the stock camera does so here and not for a photo
            self._sound(START_SOUND)  # it is over long before the camera runs again
        if mode in STILLS:
            self._blink()
            self._sound(SHUTTER_SOUND)
        self.mode.set_sensitive(False)
        self._forget_topshot()
        if mode in VIDEO_STRIPS:
            self.video_pending, self.deaf = True, False
            self.toggle.set_sensitive(False)
            self.saved.set_text("Preparing video…")
            self.view.stop()
        elif self._flash_wanted(mode) and self.view.ring and not self.view.held:
            self._from_light(mode, up)
        elif count := self._ring_count(mode):
            self.handing = True
            # The stock camera waits for the frames under way at the press: one interval and
            # what they take from the sensor to here.
            self.motion_wait = GLib.timeout_add(
                round((self.view.source_step or Gst.SECOND // 30) / Gst.MSECOND) + 50,
                self._from_ring, mode, count, down, up)
        else:
            self._capture_anew(mode)

    def _ring_count(self, mode):
        """How many frames of the viewfinder to look at for a photo, 0 for a photo that has to
        take its own: Night Sight, the flash. As many as the stock camera, but for the dark."""
        if mode not in BURSTS or mode == "night" or not self.view.ring or self._flash_wanted(mode):
            return 0
        return 9 if self.zoom < 1.2 else 12 if self.zoom < 3 else 13

    def _flash_wanted(self, mode):
        choice = 0 if self.front or mode not in BURSTS or mode == "night" or "--flash" not in self.shot_flags else self.flash_choice.get_selected()
        if choice != 1:
            return choice == 2
        tell = self.view.sensor_value
        gain = (tell("analogue-gain") or 0) * (tell("digital-gain") or 0)
        scene = tell("debug-gcam-scene-brightness")
        if scene is None:  # the rule of the photo program: the sensor's gain of 8 is not enough
            return not 0 < gain < 7.9
        # The stock camera: long exposure x gain of the viewfinder, in ms, and a dark scene.
        return (tell("exposure-time") or 0) / 1000 * gain > 140 and scene < -2.86

    def _from_light(self, mode, up):
        """A photo with the flash, as the stock camera takes it (stock-flash-spec-20261223.md): the
        viewfinder goes on, the light goes on, focus, exposure and white balance settle in it, then
        come the frames. The photo program has the light, and puts it out when it has the frames or
        when our end of the socket closes, also with this program."""
        try:
            ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        except OSError as error:
            log.error("No socket for the light: %s", error)
            self._capture_anew(mode)
            return
        job = self._new_job(mode, None, up / 1e9) | {"ring": True, "flash": True, "motion": self._motion_on(mode),
                                                     "generation": self.view.generation}
        job["arguments"] = self._shot_arguments(job) + ["--flash", "on", "--ring", str(RING_FD), str(up), str(up)]
        job["light"] = ours
        self.background.append(job)
        self.lighting, self.handing = job, True
        self.saved.set_text("Flash · hold still…")
        view, tell = self.view, self.view.sensor_value
        first = seen = locked = burst = 0  # frame numbers
        still = {"ae": 0, "af": 0, "wb": 0}  # for how many frames
        searched, colour, level = False, 0, 0

        def look():
            nonlocal first, seen, locked, burst, searched, colour, level
            frame = view.source_times[0]
            if "lit" not in job or frame == seen:
                return GLib.SOURCE_CONTINUE
            seen = frame
            late = time.monotonic() - job["lit"]
            if not first:
                first = frame
                view.light(True)
                return GLib.SOURCE_CONTINUE
            lit = frame - first
            if burst:
                if frame < burst + FLASH_FRAMES:
                    return GLib.SOURCE_CONTINUE
                self._lit_frames(job, up)
                return GLib.SOURCE_REMOVE
            state, before, dimmer = tell("af-state"), colour, level
            colour = tell("colour-temperature") or 0
            level = math.prod(tell(name) or 1 for name in ("exposure-time", "analogue-gain", "digital-gain"))
            searched = searched or state == 1
            # The first reports are still those from before the light.
            settled = {"ae": lit > 8 and abs(level - dimmer) <= .02 * dimmer,
                       "af": state is None or state in (2, 3) and (searched or lit > 30),
                       "wb": abs(colour - before) <= .03 * before}
            for name, good in settled.items():
                still[name] = still[name] + 1 if good else 0
            # Ours: after .9 s the exposure stays as it is, the light is short.
            if not locked and (still["ae"] >= 4 or late > .9):
                locked = frame
                view.set_sensor("ae-enable", "false")
            ready = locked and frame - locked >= FLASH_UNDER_WAY and still["af"] >= 4 and still["wb"] >= 4
            # The stock camera takes what there is after 60 frames, the light allows about as much.
            if ready or late > FLASH_SETTLE:
                burst, job["shutter"] = frame, time.monotonic()
                try:
                    ours.send(b"b")
                except OSError:
                    pass  # the photo program is gone: _light_failed()
                diag.event("flash", ms=round(late * 1000), frames=lit, locked=locked - first, still=still, af=state,
                           lens=tell("lens-position"), colour=colour)
            return GLib.SOURCE_CONTINUE

        self.motion_wait = GLib.timeout_add(8, look)
        self._launch(job, theirs)

    def _lit_frames(self, job, up):
        self.lighting = None
        with job.pop("light") as light:
            try:
                if not self.view.take_raw(FLASH_FRAMES, light):
                    log.error("No frames in the light of the flash")
            except Exception:  # the photo program ends without them, and the viewfinder has to go on
                log.exception("Could not hand over the frames")
        self.view.light(False)
        self.motion_wait, self.handing = 0, False
        self._handed(job, up, up)

    def _light_failed(self, job):
        """The photo program ended before it had the frames."""
        if self.lighting is job:
            self._cancel_motion_wait()
            self._free_shutter()

    def _free_shutter(self):
        self._mode_changed(self.mode, None)
        self.mode.set_sensitive(True)
        self._update_selector()
        self.capture.set_sensitive(True)

    def _from_ring(self, mode, count, down, up):
        """A photo of the moment of the press, while the viewfinder goes on."""
        self.motion_wait, self.handing = 0, False
        frames = self.view.take_raw(count)
        if frames is None:
            if self.closing:
                log.error("Closed before a photo had its frames")
                self._shut()
            elif self.hidden:
                self.saving = False
                self.saved.set_text(UNSEEN)
                self._park()
            else:
                self._capture_anew(mode)
            return GLib.SOURCE_REMOVE
        job = self._new_job(mode, None, up / 1e9) | {"ring": True, "motion": self._motion_on(mode),
                                                     "generation": self.view.generation}
        job["arguments"] = self._shot_arguments(job) + ["--ring", str(RING_FD), str(down), str(up)]
        self.background.append(job)
        self._launch(job, frames)
        self._handed(job, down, up)
        return GLib.SOURCE_REMOVE

    def _handed(self, job, down, up):
        """The photo has its frames: the next one may come."""
        self.saving = False
        behind = self._behind(job)  # else the photo program did not start, which is said already
        if behind:
            self.saved.set_text("Saving the photo…")
        if behind and job["motion"]:
            def moments():
                if job["frames"] is None:  # else the camera was started anew meanwhile
                    job["frames"] = self._moments_around(job["shutter"])
                return GLib.SOURCE_REMOVE
            GLib.timeout_add(max(0, int((job["shutter"] + MOTION_AFTER - time.monotonic()) * 1000)), moments)
        self._free_shutter()
        diag.event("ready-again", ms=round((time.monotonic_ns() - up) / 1e6), finger_ms=round((up - down) / 1e6))
        if self.closing:
            self._shut()
        elif self.hidden:
            self._park()

    def _ring_failed(self, stage, job):
        """The frames of the viewfinder gave no photo: take a new one, the second time from then on
        always."""
        # Two captures can share a viewfinder generation. An older failure
        # must not take another picture under the newer press number.
        if job["press"] != self.presses:
            return False
        self.ring_failures += "flash" not in job  # that may be the light alone
        if "lit" in job:
            return False  # a second light would be too much
        if self.ring_failures > 1:
            self.has_ring, self.view.ring = False, 0
        # Only into the viewfinder the photo is from, and never into something else.
        if (self.closing or self.hidden or self.saving or self.state != "running" or self.video_path
                or self.video_pending or self.sweep or self.countdown
                or job["generation"] != self.view.generation or self._selected_mode() != job["mode"]):
            return False
        log.error("No photo from the viewfinder's frames, taking a new one")
        self._end_burst(stage, "Taking the photo again. Hold still…", job)
        self.saving = True
        self.pressed, self.framed = time.monotonic(), (job["zoom"], job["turn"])
        self.flash_at_press = job["flash_choice"]
        self.capture.set_sensitive(False)
        self.mode.set_sensitive(False)
        self._update_selector()
        self._capture_burst(job["mode"], job["frames"], job["shutter"])
        return True

    def _capture_anew(self, mode):
        if self._motion_on(mode):
            shutter, still = time.monotonic(), []
            self.view.grab(still.append)
            self.saved.set_text("Motion Photo · hold still…")
            self.toggle.set_sensitive(False)
            self.motion_wait = GLib.timeout_add(int(MOTION_WAIT * 1000), self._motion_ready,
                                                mode, shutter, still)
        elif mode in BURSTS:
            self._capture_burst(mode)
        else:
            self._capture_quick()

    def _moments_around(self, shutter):
        return [f for f in list(self.moments)
                if shutter - MOTION_BEFORE <= f[0] <= shutter + MOTION_AFTER]

    def _motion_ready(self, mode, shutter, still, frames=None):
        if frames is None:
            frames = self._moments_around(shutter)
        if (mode not in BURSTS and not still and
                time.monotonic() - shutter < MOTION_WAIT + STILL_LIMIT):
            # The picture itself is late.
            self.motion_wait = GLib.timeout_add(50, self._motion_ready, mode, shutter, still, frames)
            return GLib.SOURCE_REMOVE
        self.motion_wait = 0
        self.toggle.set_sensitive(True)
        if mode in BURSTS:
            self._capture_burst(mode, frames, shutter)
        else:
            self._capture_quick(frames, shutter, still[0] if still else None)
        return GLib.SOURCE_REMOVE

    def _cancel_motion_wait(self):
        if self.lighting is not None:
            self.lighting.pop("light").close()  # puts the light out
            self.lighting = None
            self.view.light(False)
        GLib.source_remove(self.motion_wait)
        self.motion_wait = 0
        self.saving = self.handing = False

    def _capture_quick(self, frames=None, shutter=0, pixels=None):
        self.saved.set_text("Saving photo…")
        turn = beyond_upright(self.framed[1])
        if frames is not None:
            self.assembling = True
            self._encode(self._save_motion_quick, pixels, frames, shutter, turn)
        elif self.view.live or turn:
            # The preview lives on the GPU; fetch one full-size frame.
            self.view.grab(lambda pixels: self._encode(self._save, pixels, turn))
        else:
            self._encode(self._save, self.texture)

    def _encode(self, target, *args):
        # GdkTexture is immutable and may be used from multiple threads.
        try:
            threading.Thread(target=target, args=args, name="camera-save").start()
        except RuntimeError:
            log.exception("Could not start photo encoding")
            self.assembling = False
            if self.snapping:  # the recording goes on
                self.snapping = False
                self._update_selector()
                self.saved.set_text("Couldn’t save the photo. Try again.")
                return
            self._save_finished("Couldn’t save the photo. Try again.")

    def _choices(self):
        """With any of these changed the photo before says nothing about the next one."""
        return (self._selected_mode(), self.front, self.zoom, self.view.ev_thirds, self.view.focus,
                self.orientation)

    def _forget_3a(self):
        self.held_3a = {}
        if self.stillness is not None:
            self.stillness.stop()
            self.stillness = None

    def _keep_3a(self, now):
        """For a press at once after this photo."""
        self._forget_3a()
        self.held_3a = now | {"choices": self._choices(), "found": self.pressed}
        if now["lens"] is None or self.closing:
            return
        try:
            self.stillness = Stillness()
        except OSError:
            return  # without a gyro the lens is not kept
        GLib.timeout_add_seconds(KEPT, lambda mine: self.stillness is mine and self._forget_3a(),
                                 self.stillness)

    def _viewfinder(self):
        """Where the lens (None if that is not known) and the exposure are, for the photo."""
        tell = self.view.sensor_value
        state, lens = None if self.front else tell("af-state"), tell("lens-position")
        exposure = tell("exposure-time") or 0
        gain = (tell("analogue-gain") or 0) * (tell("digital-gain") or 0)
        # 0 is a lens nobody has moved yet, or a library that does not tell. Then, or with a helper
        # that would not take it, there is nothing to wait for.
        useful = bool(lens) and "--lens" in self.shot_flags and state is not None
        now = {"state": state, "searching": useful and (state == 1 or self.seeking > 0),
               "lens": lens if useful and state in (2, 3) else None,
               "exposure": exposure, "gain": gain, "kept": False}
        if self.view.fixed is not None:
            return now | {"searching": False, "lens": self.view.fixed}
        before = self.held_3a
        if (before and state not in (2, 3) and before["choices"] == self._choices()
                and self.pressed - self.back < AT_ONCE and self.pressed - before["found"] < KEPT):
            now |= {"exposure": before["exposure"], "gain": before["gain"], "kept": True}
            if before["lens"] is not None and self.stillness is not None and self.stillness.still():
                now |= {"lens": before["lens"], "searching": False}
        return now

    def _capture_burst(self, mode, frames=None, shutter=0):
        """Takes the photo, once the lens has found its place or the time for that is over."""
        since, before = time.monotonic(), []

        def look():
            now = self._viewfinder()
            # Twice the same: the state runs ahead of the lens.
            settled = not now["searching"] and (now["lens"] is None or now["kept"]
                                                or before[-1:] == [now["lens"]])
            if not settled and time.monotonic() - since < SEARCH_LIMIT:
                before.append(now["lens"])
                return GLib.SOURCE_CONTINUE
            self.motion_wait = 0
            self._start_shot(mode, frames, shutter, now if settled else now | {"lens": None},
                             time.monotonic() - since)
            return GLib.SOURCE_REMOVE

        if look():
            self.toggle.set_sensitive(False)
            if self._viewfinder()["searching"]:
                self.saved.set_text("Focusing…")
            self.motion_wait = GLib.timeout_add(60, look)

    def _new_job(self, mode, frames, shutter):
        if self.guides is not None and (picture := self._thumbnail()):
            self.gallery_image.set_from_paintable(picture)  # until the file is there
        return {"mode": mode, "raw": mode == "raw", "night": mode == "night", "press": self.presses,
                "turn": self.framed[1], "front": self.front, "flash_choice": self.flash_at_press,
                "frames": frames, "shutter": shutter, "zoom": self.framed[0],
                "blur": self.blur.get_value() if mode == "portrait" else None}

    def _start_shot(self, mode, frames, shutter, now, waited):
        self.job = self._new_job(mode, frames, shutter)
        self.job["arguments"] = self._shot_arguments(self.job) + self._hand_over(now, waited)
        self.taken = self.pressed
        self.burst_pending = True
        self.toggle.set_sensitive(False)
        self.saved.set_text("Preparing burst…")
        self.view.stop()

    def _mode_changed(self, mode, _param):
        selected = self._selected_mode()
        video = selected in VIDEO_STRIPS
        self.timer_choice.set_sensitive(not video and selected not in SWEEPS)
        delay = PHOTO_DELAYS[self.timer_choice.get_selected()]
        label = {"silent": "Start Video", "mic": "Start Video", "slowmo": "Start Slow Motion",
                 "timelapse": "Start Time Lapse", "pano": "Start Panorama",
                 "sphere": "Start Photo Sphere"}.get(selected)
        if label is None:
            label = (f"Photo in {delay} s" if delay else
                     {"night": "Night Sight", "portrait": "Take Portrait"}.get(selected, "Take Photo"))
        self.capture.set_label(label)

    # --- video

    def _held_shutter(self):
        return self.quick is not None and self.quick["held"]

    def _quality(self):
        return "1080p30" if self.quick else self.quality

    def _quick_begin(self, gesture, x, _y):
        """The shutter is held in Camera: a video until it is let go. A finger moved onto the
        padlock beside the shutter lets go of it; one moved up zooms."""
        if (self.strip != "camera" or self.state != "running" or not self._idle()
                or not self.capture.get_sensitive() or self._unavailable("video")):
            return
        gesture.set_state(Gtk.EventSequenceState.CLAIMED)  # so letting go is not a tap
        found, middle = self.capture.compute_point(self, Graphene.Point().init(
            self.capture.get_width() / 2, self.capture.get_height() / 2))
        way = middle.y - self.get_height() / 2 if found else 0
        self.quick = {"mode": self.video_format if self.video_format in self.mode_keys else "silent",
                      "zoom": self.zoom, "held": True, "x": x, "way": max(80, way)}
        self._capture(None, elapsed=True)
        if not self.video_pending:
            self._quick_over()

    def _quick_drag(self, _gesture, dx, dy):
        if not self._held_shutter():
            return
        below = dy > self.capture.get_height()
        if below and not self.quick_out:
            self.quick_out = GLib.timeout_add(33, self._quick_zoom_out)
        elif not below and self.quick_out:
            GLib.source_remove(self.quick_out)
            self.quick_out = 0
        if dx < 0 and abs(dy) <= -dx * math.tan(math.radians(15)):
            if self.quick["x"] + dx < 0:
                self.quick["held"] = False
                diag.event("quick-video", locked=True)
                self.saved.set_text("Recording goes on. Tap the shutter to stop.")
                self._update_selector()
        elif dy < 0:
            start = self.quick["zoom"]
            self.zoom_scale.set_value(start + (max(start, self._zoom_most()) - start)
                                      * min(1, -dy / self.quick["way"]))

    def _quick_zoom_out(self):
        self.zoom_scale.set_value(self.zoom_scale.get_value() - QUICK_ZOOM_STEP)
        return GLib.SOURCE_CONTINUE

    def _quick_end(self, *_args):
        if self.quick_out:
            GLib.source_remove(self.quick_out)
            self.quick_out = 0
        if self._held_shutter():
            self.quick["held"] = False
            self._stop_video()

    def _quick_over(self):
        """Back to Camera, with the zoom from before."""
        if self.quick_out:
            GLib.source_remove(self.quick_out)
            self.quick_out = 0
        if self.quick:
            zoom, self.quick = self.quick["zoom"], None
            self._zoom_limits()
            self.zoom_scale.set_value(zoom)
        self.stop_wanted = False

    def _start_video(self):
        try:
            mode = self._selected_mode()
            kind = mode if mode in ("slowmo", "timelapse") else "video"
            quality = {"slowmo": SLOW_MOTION[self._slower()], "timelapse": "1080p30"}.get(mode, self._quality())
            speed = self.speed if kind == "timelapse" else 1
            stabiliser = (STABILISER.format(EIS_CALIBRATION, EIS_TUNING, *video_size(quality), STABILISED[quality])
                          if kind == "video" and self.guides is not None
                          and self.stabilise.get_active() and not self._stabiliser_reason()
                          else None)
            size, modes = None, self.video_modes[self._camera()]
            if quality != "1080p30" or kind == "video" and quality in modes:
                size = modes[quality]
            audio, front = self.audio if mode == "mic" and not self.deaf else None, self.front

            self.view.fit = video_size(quality)

            faces = self.face_ae and kind == "video" and quality == "1080p30"
            turn = self._photo_turn()
            self.view.rate = VIDEO_RATES[quality]

            def description(gpu):
                return video_description(audio, front, kind, quality, size, speed,
                                         stabiliser, gpu, faces, turn)
            prefix = {"slowmo": "Slow-", "timelapse": "Timelapse-"}.get(kind, "Video-")
            fd, name = tempfile.mkstemp(prefix=".Video-" + photo_name("-", prefix), suffix=".partial",
                                        dir=photo_directory())
            self.video_path, self.video_lock = Path(name), os.fdopen(fd)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)  # recovery leaves it alone
            self.video_complete = False
            self.video_kind, self.video_quality, self.video_speed = kind, quality, speed
            self.video_cancelled = False
            self.video_wide = not front and kind == "video" and quality == "1080p30" and size == (2400, 1352)
            self.video_note = ""
            self.paused = None
            self.rate_ok = False
            self.video_thumbnail = None
            if kind == "video":
                sound = "Microphone on" if audio else "Silent"
                self.saved.set_text("Can’t record audio. Microphone is off or in use." if self.deaf else
                                    "Hold for quick video" if self._held_shutter() else
                                    f"{quality} · {sound}")
            else:
                self.saved.set_text(f"{TITLES[kind]} · no sound")
            self.texture = None
            diag.event("recording-asked", path=self.video_path.name, kind=kind, quality=quality,
                       fps=VIDEO_RATES[quality], size=video_size(quality), sensor=size, speed=speed,
                       sound=audio is not None, stabilised=stabiliser is not None, turn=turn)
            self.view.start(description, self.video_path)
        except Exception:
            log.exception("Could not prepare recording")
            self.saved.set_text("Couldn’t start recording. Check your storage.")
            if self.video_path:
                self._publish_video()
            self._quick_over()
            self._start()

    def _thumbnail(self, height=160):
        """A still copy of the viewfinder that holds no camera buffer."""
        view = self.texture
        if not isinstance(view, Viewfinder):
            return view
        if view.get_height() <= 0 or self.get_renderer() is None:
            return None
        snapshot = Gtk.Snapshot()
        view.snapshot(snapshot, height * view.get_width() / view.get_height(), height)
        node = snapshot.to_node()
        return self.get_renderer().render_texture(node, None) if node else None

    def _short_of_rate(self):
        """True when a fast mode is delivering clearly fewer frames than it claims."""
        wanted = VIDEO_RATES[self.video_quality]
        rate = self.view.source_rate()
        return wanted > 30 and rate > 0 and rate < wanted * 0.83

    def _recording_time(self):
        if self.state != "running" or self.video_path is None:
            self.video_timer = 0
            return GLib.SOURCE_REMOVE
        if self.view.leadin is not None:
            if time.monotonic() - self.leadin_since < LEADIN_LIMIT:
                return GLib.SOURCE_CONTINUE
            log.error("The encoder gave no key frame")
            self.view.trouble = "The video encoder failed. Nothing was saved."
            self.video_timer = 0
            self._finish_video()
            return GLib.SOURCE_REMOVE
        if self.stop_wanted and self._long_enough():
            self.video_timer = 0
            self._finish_video()
            return GLib.SOURCE_REMOVE
        seconds = self._show_time()
        stop = ""
        try:
            if free_space() < VIDEO_RESERVE:
                stop = "Stopped: storage is almost full."
        except OSError:
            stop = "Stopped: the storage is unavailable."
        if stop:
            self.video_note = stop
        # The mode is judged once, at its start. A camera that slows down later, when it is
        # hot, must not cost the whole recording.
        slow = seconds >= 2 and not self.rate_ok and self._short_of_rate()
        self.rate_ok = self.rate_ok or seconds >= 2 and not slow
        if stop or slow:
            self.video_timer = 0
            self._finish_video()
            return GLib.SOURCE_REMOVE
        return GLib.SOURCE_CONTINUE

    def _show_time(self):
        seconds = int(self._recorded())
        clock = ((f"{seconds // 3600}:" if seconds >= 3600 else "") +
                 f"{seconds // 60 % 60:02}:{seconds % 60:02}")
        if self.video_kind == "timelapse":
            self.status.set_text(f"Time lapse {clock} · video {seconds / self.video_speed:.1f} s")
        else:
            self.status.set_text(("Recording " if self.paused is None else "PAUSED ") + clock)
        return seconds

    def _recorded(self):
        """Seconds in the file so far."""
        if self.view.leadin is not None:
            return 0
        self.recording_since = max(self.recording_since, self.view.opened)
        return (self.paused or time.monotonic()) - self.recording_since

    def _long_enough(self):
        """A second by the pictures too: an encoder that is slow to start holds up the camera."""
        _count, first, last = self.view.source_times
        return self._recorded() >= 1 and last - first >= Gst.SECOND

    def _pause(self, _button):
        if self.video_path is None or self.state != "running" or self.view.leadin is not None:
            return
        if self.paused is None:
            self.paused = time.monotonic()
            self.view.pause()
            self._sound(PAUSE_SOUND)
            diag.event("pause", at=round(self._recorded(), 1))
        elif not self.go_on_timer:
            self._sound(START_SOUND)
            self.go_on_timer = GLib.timeout_add(GO_ON_AFTER, self._go_on)
        self._show_pause()

    def _go_on(self):
        self.go_on_timer = 0
        if self.paused is not None and self.video_path is not None and self.state == "running":
            self.view.go_on()
            self.recording_since += time.monotonic() - self.paused
            self.paused = None
            self._show_pause()
        return GLib.SOURCE_REMOVE

    def _show_pause(self):
        paused = self.paused is not None
        self.pause_button.set_icon_name("media-record-symbolic" if paused
                                        else "media-playback-pause-symbolic")
        self.pause_button.set_tooltip_text("Go on recording" if paused else "Pause")
        self._show_time()

    def _snapshot(self, _button):
        """A photo while recording: the camera frame itself, one at a time."""
        if self.snapping or self.video_path is None or self.state != "running":
            return
        try:
            if free_space() < PHOTO_SPACE:
                self.saved.set_text("Not enough free storage. Nothing was captured.")
                return
        except OSError:
            log.exception("Could not check free storage")
        zoom = self.view.pipeline.get_by_name("zoom")
        # The still branch sees the sensor frame. The recording branch
        # can already be down to 1920x1080 by the time it reaches zoom.
        tee = self.view.pipeline.get_by_name("camera")
        caps = tee.get_static_pad("sink").get_current_caps()
        if caps is None:
            return  # no picture has got that far
        self.snapping = True
        self._update_selector()
        self._blink()
        crop = self.view.sides(zoom, caps)
        turn = self._photo_turn() + (MIRRORED if self.front and self.mirror.get_active() else 0)
        self.view.grab(lambda sample: self._encode(self._save_snapshot, sample, crop, turn))

    def _save_snapshot(self, sample, crop, turn):
        path = None
        message = "Couldn’t save the photo. Check your Pictures folder and free space."
        try:
            if sample is not None:
                path = photo_directory() / photo_name(".jpg")
                with unseen(path) as new:
                    save_jpeg(frame_pixels(sample, crop), new, turn)
                message = "Saved " + path.name
        except Exception:
            log.exception("Could not save the photo")
            path = None

        def done():
            self.snapping = False
            self.saved.set_text(message)
            if path is not None:
                self._saved_item(path)
            self._update_selector()
            return GLib.SOURCE_REMOVE

        GLib.idle_add(done)

    def _stop_video(self):
        """A clip lasts a second at least, as in the stock camera: stopped earlier, it goes on
        until then."""
        self.stop_wanted = True
        self.capture.set_sensitive(False)
        self._update_selector()
        if (self.state == "running" and
                (self.video_kind == "timelapse" or self.paused or self._long_enough())):
            self._finish_video()

    def _camera_lost(self):
        """The camera failed: keep what was recorded. False when there is nothing."""
        if self.video_path is None or self.state != "running":
            return False
        self.video_note = "The camera stopped."
        self._finish_video(lost=True)
        return True

    def _video_unseen(self, lost):
        self.state = "running"  # it was recording, unseen
        self.recording_since = self.since
        self.video_again = True
        self._finish_video(lost)

    def _end_recording(self):
        if self.state == "starting":
            if not self.view.source_times[0] and not self.view.written:
                self.view.stop()
                return
            # The encoder may run before the first preview paint. Drain it
            # just as for _video_unseen, without asking for another clip.
            self.state = "running"
            self.recording_since = self.since
        self._finish_video()

    def _finish_video(self, lost=False):
        if self.video_path is None or self.state != "running":
            return
        self.state = "finalizing"
        if self.go_on_timer:
            GLib.source_remove(self.go_on_timer)
            self.go_on_timer = 0
        if self.guides is not None:
            self.video_thumbnail = self._thumbnail()
        self.status.set_text("Finishing video…")
        self.capture.set_sensitive(False)
        if self.video_timer:
            GLib.source_remove(self.video_timer)
        self.video_timer = GLib.timeout_add_seconds(12, self.view._video_timeout,
                                                   self.view.generation)
        self.view.finish_video(lost)
        self._sound(STOP_SOUND)
        self._light()

    def _publish_video(self):
        if self.video_timer:
            GLib.source_remove(self.video_timer)
            self.video_timer = 0
        path, self.video_path = self.video_path, None
        view = self.view
        # A new file follows without the failed microphone, as in the stock camera, or without
        # the failed GPU, unless the shutter was let go before. A held shutter stays held.
        self.deaf = view.deaf
        rate = view.source_rate()
        try:
            size = path.stat().st_size
        except OSError:
            size = None
        can_retry = (self.state == "stopped" and not self.closing and not self.hidden
                     and not self.stop_wanted and not self.video_cancelled)
        # The release suffix is a hint. Mismatched modules can still reject the size.
        narrow = (can_retry and self.video_wide and not view.deaf and not self.video_complete
                  and not self.video_note and not view.source_times[0] and not view.written and size == 0)
        if narrow:
            self.video_modes["rear"].pop("1080p30", None)
            log.warning("Full-width 1080p30 did not start, retrying at 2016x1136")
        self.video_again = can_retry and (view.deaf or self.video_again or narrow)
        if not self.video_again:
            self._quick_over()
        diag.event("recording-end", path=path.name, complete=self.video_complete,
                   asked_fps=view.rate, sensor_fps=round(rate, 2), sensor_frames=view.source_times[0],
                   missing=view.missing, longest_gap_ms=round(view.longest / Gst.MSECOND, 1),
                   written=view.written, bytes=size,
                   leadin_open=view.leadin is None, leadin_lag_ms=round(view.lag * 1000), note=self.video_note, system=system_state)
        self._mode_changed(self.mode, None)
        if size is None:
            self.video_lock.close()
            log.error("The recording is gone")
            self.saved.set_text("The video is lost: the storage is unavailable.")
            return
        try:
            if size == 0:
                path.unlink()
                self.saved.set_text(view.trouble or "No video saved. Check the camera and encoder.")
                return
            wanted = VIDEO_RATES[self.video_quality]
            slow = self._short_of_rate() and not self.rate_ok
            if slow:
                # Not offered again: the sensor does not give what the mode is named after.
                self.unmeasured.add((self._camera(), self.video_quality))
                if self.video_kind == "slowmo":
                    self.strip = "camera"
                    self._format_changed()
            if not view.written:
                path.unlink()
                self.saved.set_text(f"This camera doesn’t deliver {wanted} fps. Nothing was saved."
                                    if slow else view.trouble or "Recording time too short")
                return
            if self._short_of_rate():
                self.video_note = " ".join(filter(None, (
                    self.video_note, f"This camera doesn’t deliver {wanted} fps." if slow else
                    f"The camera slowed to {rate:.0f} fps.")))
            if self.video_complete:
                self._store_video(path)
                return
        except OSError:
            log.exception("Could not publish recording")
        finally:
            if self.video_lock:
                self.video_lock.close()
        self._video_kept(path)

    def _video_kept(self, path):
        log.warning("Recording retained at %s", path)
        self.saved.set_text("Couldn’t finish the video. Kept " + path.name)

    def _store_video(self, path):
        """Behind the preview, or the next recording: the disk has up to half a minute of it to write."""
        destination = path.with_name(video_name(path))
        note, picture, job = self.video_note, self.video_thumbnail, {"press": self.presses}
        lock, self.video_lock = self.video_lock, None
        self.storing += 1
        self.saved.set_text("Saving the video…")

        def work():
            with lock:  # until then recovery leaves it alone
                try:
                    os.fsync(lock.fileno())  # open since the start, so it tells of every failed write
                    publish(path, destination)
                    path.unlink()
                    whole = True
                except OSError:
                    log.exception("Could not publish recording")
                    whole = False
            GLib.idle_add(done, whole)

        def done(whole):
            self.storing -= 1
            if whole:
                log.info("Video saved to %s", destination)
                self.saved.set_text(" ".join(filter(None, ("Saved " + destination.name, note))))
                self._saved_item(destination, job, picture)
            else:
                self._video_kept(path)
            if self.closing:
                self._leave()
            return GLib.SOURCE_REMOVE

        threading.Thread(target=work, name="camera-video").start()

    # --- stills through the helpers

    def _start_burst(self):
        # Only the successful preview shutdown callback can enter here.
        self.state = "capturing"
        job = self.job
        self.status.set_text(
            "Hold still" if job["night"] else
            "Taking an 8 MP photo…" if self.front else "Taking a 12 MP photo…")
        self.saved.set_text("Hold still for capture. Processing may take a few seconds.")
        self._launch(job)

    def _launch(self, job, frames=None):
        """Start the photo program. frames: the socket with those of the viewfinder, else it opens
        the camera itself."""
        stage = process = None
        launcher = Gio.SubprocessLauncher.new(
            Gio.SubprocessFlags.STDOUT_PIPE | Gio.SubprocessFlags.STDERR_MERGE)
        if frames is not None:
            launcher.take_fd(frames.detach(), RING_FD)
        try:
            directory = photo_directory()
            stage = staging(".burst-", directory)
            name = photo_name(".jpg")
            output = Path(stage.name) / name
            args = job["arguments"] + [str(output)]
            with for_computing():
                process = launcher.spawnv(args)
            if frames is None:
                self.shot = process
            diag.event("helper", command=[Path(args[0]).name] + args[1:-1])
            job["process"] = process
            job["alive"] = time.monotonic()
            GLib.timeout_add(1000, self._watch_shot, process, job)
            self._read_shot(process, Gio.DataInputStream.new(process.get_stdout_pipe()), job)
            if job["night"]:
                self.night_frames = 0
                self._hold_suspend()
                self._night_hint(job, 0)
            process.wait_check_async(None, self._burst_finished,
                                     (stage, output, directory / name, job["raw"]))
        except Exception:
            log.exception("Could not start burst capture")
            if process is not None:
                process.force_exit()
            self._light_failed(job)
            self._end_burst(stage, "Couldn’t start the burst. Check your camera and storage.", job)
        finally:
            launcher.close()

    def _watch_shot(self, process, job):
        """A photo program that says nothing for too long would keep the camera for ever."""
        limit = SILENT["tripod" if "--tripod" in job["arguments"] else
                       "released" if job.get("released") else "night" if job["night"] else "photo"]
        if process.get_identifier() is None:
            return GLib.SOURCE_REMOVE  # it has ended
        if time.monotonic() - job["alive"] < limit:
            return GLib.SOURCE_CONTINUE
        log.error("The photo program has been silent for %d s: ending it", limit)
        self._end_shot(process)
        return GLib.SOURCE_REMOVE

    @staticmethod
    def _end_shot(process):
        process.send_signal(signal.SIGTERM)  # it puts the flash out
        GLib.timeout_add_seconds(2, lambda: process.force_exit() and False)

    def _night_hint(self, job, number):
        """Every 12 s another hint for 4 s, for as long as frames are taken."""
        def show(text):
            if self.job is not job or job.get("captured") or job.get("finishing"):
                return GLib.SOURCE_REMOVE
            self.status.set_text(text)
            if text != "Hold still":
                GLib.timeout_add_seconds(NIGHT_SHOWN, show, "Hold still")
                self._night_hint(job, number + 1)
            return GLib.SOURCE_REMOVE

        GLib.timeout_add_seconds(NIGHT_EVERY, show, NIGHT_HINTS[number % len(NIGHT_HINTS)])

    def _shot_arguments(self, job):
        args = [BURST_PROGRAM]
        mode = job["mode"]
        if self.front:
            args.append("--front")
        if job["raw"]:
            args.append("--raw")
        if self.view.focus is not None and not self.front:
            x, y, side, _ = focus_window(self.view.focus, full=True)
            args.extend(["--focus-window", str(x), str(y), str(side)])
        if self.view.ev_thirds:
            args.extend(["--ev-thirds", str(self.view.ev_thirds)])
        if self.guides is None:
            return args
        shadows = round(self.shadows.get_value())
        if shadows and "--shadows" in self.shot_flags:
            args.extend(["--shadows", f"{shadows / 3:.2f}"])
        if self._is_wide():
            args.append("--wide")
        if job["zoom"] > 1:
            args.extend(["--zoom", f"{job['zoom']:.2f}"])
        elif "--spatial-merge" in self.shot_flags and mode in ("burst", "raw"):
            # As stock. Rear: a fifth less noise, a little less of the finest lines. Front in a room: more grain and more detail.
            args.append("--spatial-merge")
        if "--flash" in self.shot_flags and not self.front and not job.get("ring") and mode in ("burst", "raw", "portrait"):
            choice = job.get("flash_choice", self.flash_choice.get_selected())
            args.extend(["--flash", ("off", "auto", "on")[choice]])
        if job["night"]:
            args.append("--night")
            if self.tripod.get_active() and "--tripod" in self.shot_flags:
                args.append("--tripod")
        if "--face" in self.shot_flags and time.monotonic() - self.faces_at < FACE_AGE:
            for x, y, w, h in self.face_rects[:10]:
                if w > 0 and h > 0:
                    args.extend(["--face", str(max(0, x)), str(max(0, y)), str(w), str(h)])
        return args

    def _hand_over(self, now, waited):
        """So that the photo need not search anew what the viewfinder has found."""
        args = []
        lens, exposure, gain = now["lens"], now["exposure"], now["gain"]
        if "--lens" in self.shot_flags and lens is not None:
            args.extend(["--lens", f"{lens:.3f}"])
            if (self.view.held or self.view.fixed is not None) and "--focus-locked" in self.shot_flags:
                args.append("--focus-locked")  # else a flash photo looks for the focus in its own light
        if "--exposure" in self.shot_flags and 0 < exposure <= 1e6 and gain >= 1:
            args.extend(["--exposure", str(exposure), f"{min(gain, 256):.2f}"])
        if not now["kept"]:
            self._keep_3a(now) if self.front or lens is not None else self._forget_3a()
        diag.event("hand-over", lens=lens, af_state=now["state"], exposure=exposure,
                   gain=round(gain, 2), faces=len(self.face_rects), kept=now["kept"],
                   waited_ms=round(waited * 1000), arguments=args)
        return args

    def _read_shot(self, process, stream, job):
        def line_ready(stream, result):
            try:
                line, _length = stream.read_line_finish_utf8(result)
            except GLib.Error as error:
                if error.domain == "g_convert_error":
                    # Keep draining, or the helper would block on a full pipe.
                    stream.read_line_async(GLib.PRIORITY_DEFAULT, None, line_ready)
                return
            if line is None:
                return
            job["alive"] = time.monotonic()
            job["released"] = job.get("released") or line.startswith("Camera released")
            # Frame lines report merged frames: they start during the capture and go
            # on after "captured", when the user may move.
            frame = re.match(r"NIGHT frame (\d+)/(\d+) ", line)
            captured = re.match(r"NIGHT captured \d+", line)
            ours = process is self.shot and not self.closing
            if not (frame or captured):
                log.info("sunfish-shot: %s", line)
                # Its end may be noticed before its last lines are read.
                if (line.startswith("Camera released") and ours and EARLY_PREVIEW and
                        not self.assembling):
                    self._detach(job)
                elif line.startswith("Flash light on"):
                    job["lit"] = time.monotonic()
                elif line.startswith("Camera released") and job.get("ring"):
                    step_back(process)  # not before: the viewfinder waits for its buffers
            elif captured:
                job["captured"] = True
                diag.event("captured", text=line)
                if ours:
                    self.capture.set_sensitive(False)  # nothing left to finish early
                    self.capture.set_label("Night Sight")
                    self.status.set_text("Fine-tuning image")
                    self.saved.set_text("You can move now.")
            elif job.get("captured"):
                self._progress(job, f"Fine-tuning image {frame[1]}/{frame[2]}")
            elif ours and not job.get("finishing"):
                self.night_frames = int(frame[1])
                self.capture.set_label("Finish now")
                self.capture.set_sensitive(True)
            stream.read_line_async(GLib.PRIORITY_DEFAULT, None, line_ready)

        stream.read_line_async(GLib.PRIORITY_DEFAULT, None, line_ready)

    def _behind(self, job):
        """The preview, and perhaps the next photo, already runs in front of this job."""
        return any(other is job for other in self.background)

    def _progress(self, job, text):
        (self.saved if self._behind(job) else self.status).set_text(text)

    def _detach(self, job):
        """The helper has let the camera go and only computes from here on: preview again."""
        diag.event("camera-free", ms=round((time.monotonic() - self.pressed) * 1000))
        self.background.append(job)
        step_back(job["process"])
        self.shot = self.job = None
        self.saving = self.assembling = False  # if it is written already, that holds up nothing any more
        self.saved.set_text("Saving the photo…")
        self._mode_changed(self.mode, None)
        self._start()

    def _finish_night(self, frames=1):
        if self.night_frames >= frames and not (self.job.get("finishing") or self.job.get("captured")):
            self.job["finishing"] = True
            self.shot.send_signal(signal.SIGINT)
            self.capture.set_sensitive(False)
            self.status.set_text("Night Sight · saving…")

    def _burst_finished(self, process, result, paths):
        job = self.job if process is self.shot else next(
            (job for job in self.background if job.get("process") is process), None)
        if job is None:
            return
        stage, output, destination, raw = paths
        behind = self._behind(job)
        self._light_failed(job)
        if not behind:
            self.capture.set_sensitive(False)
        message = "Couldn’t take the photo. Check the camera and free space."
        try:
            try:
                process.wait_check_finish(result)
                good = output.stat().st_size > 0
            except GLib.Error as error:
                log.warning("The photo helper failed: %s", error.message)
                # A finished picture counts, whatever came after it: a failed RAW file, or Close.
                good = whole(output)
            if not good:
                if job.get("ring") and self._ring_failed(stage, job):
                    return
                raise OSError("Missing burst output")
            if job.get("ring"):
                self.ring_failures = 0
            sidecar = output.with_suffix(".dng")
            for picture in (output, sidecar) if raw and whole(sidecar) else (output,):
                # The portrait program sees people as they stand, and mirrors come after it.
                turn = job.get("turn", 90)
                set_orientation(picture, turn % 360 if job.get("mode") == "portrait" else turn)
            if job.get("mode") == "portrait":
                self._start_portrait(stage, output, destination, job)
                return
            self._publish_photo(stage, output, destination, raw, job)
            return
        except Exception:
            if behind or not self.closing:
                log.exception("Could not capture or publish burst")
                if job.get("mode") in SWEEPS:
                    message = job["stopped"] or "Couldn’t stitch the pictures. Try again with more overlap."
        self._end_burst(stage, message, job)

    def _start_portrait(self, stage, original, destination, job):
        self._progress(job, "Portrait · separating the subject…")
        output = original.with_name(destination.stem + "-PORTRAIT.jpg")
        args = [PORTRAIT_PROGRAM, str(original), "-o", str(output),
                "--strength", f"{job['blur']:.2f}"]
        try:
            with for_computing():
                job["process"] = Gio.Subprocess.new(args, Gio.SubprocessFlags.NONE)
            job["effect"] = True
        except GLib.Error:
            log.exception("Could not start the portrait effect")
            self._end_portrait(stage, original, output, destination, None, job)
            return
        if self._behind(job):
            step_back(job["process"])
        else:
            self.shot = job["process"]

        def done(process, result):
            if process is not job["process"]:
                return
            status = None
            try:
                process.wait_finish(result)
                if process.get_if_exited():
                    status = process.get_exit_status()
            except GLib.Error:
                log.warning("Portrait effect failed", exc_info=True)
            self._end_portrait(stage, original, output, destination, status, job)

        job["process"].wait_check_async(None, done)

    def _end_portrait(self, stage, original, output, destination, status, job):
        def work(saved):
            set_orientation(original, job["turn"])
            publish(original, destination)
            saved.append(destination)
            if status != 0 or not output.is_file() or not output.stat().st_size:
                return ("No person found. Saved the normal photo." if status == 2 else
                        "Portrait failed. Saved the normal photo.")
            portrait = destination.with_name(output.name)
            set_orientation(output, job["turn"])
            publish(output, portrait)
            saved.append(portrait)
            return "Saved portrait and original · " + destination.stem

        self._publish(stage, job, work, "Portrait failed. Saved the normal photo.")

    def _publish_photo(self, stage, output, destination, raw, job):
        frames = job.get("frames")
        if job.get("motion") and frames is None:  # the photo is ready before the moments after it are over
            GLib.timeout_add(50, lambda: self._publish_photo(stage, output, destination, raw, job) and False)
            return
        if frames is not None:
            self._progress(job, "Saving the Motion Photo…")
        turn = beyond_upright(job.get("turn", 90))

        def work(saved):
            moving = destination.with_name(destination.stem + ".MP.jpg")
            if frames is not None and save_motion(output, frames, job["shutter"], moving, stage.name, turn):
                saved.append(moving)
                message = "Saved Motion Photo " + moving.name
                output.unlink()  # it holds the same picture
            else:
                publish(output, destination)
                saved.append(destination)
                message = ("Saved, but the last part is missing · " if job.get("short") else
                           "Saved " if frames is None else "Saved without motion · ") + destination.name
            if raw:
                publish(output.with_suffix(".dng"), destination.with_suffix(".dng"))
                if frames is None:
                    message = "Saved JPEG and RAW · " + destination.stem
            return message

        def offer(saved):
            if (frames is not None and not self.closing and job["press"] == self.presses and
                    job["front"] == self.front):
                self._offer_topshot(saved, frames, turn)

        self._publish(stage, job, work, "JPEG saved. Couldn’t save the RAW file.", offer)

    def _publish(self, stage, job, work, partly, then=None):
        """work(saved) gives the files of a photo their names, lists them and returns the message.
        partly: the message when it fails after the first."""
        self.assembling = self.assembling or not self._behind(job)  # another may be in front
        saved = []

        def run():
            try:
                message = work(saved)
            except Exception:
                log.exception("Could not publish the photo")
                message = partly if saved else "Couldn’t save the photo. Check your free space."
            GLib.idle_add(done, message)

        def done(message):
            if not self._behind(job):
                self.assembling = False
            for path in saved:
                log.info("Photo saved to %s", path)
                self._saved_item(path, job)
            if saved and then:
                then(saved[-1])
            self._end_burst(stage, message, job)
            return GLib.SOURCE_REMOVE

        threading.Thread(target=run, name="camera-publish").start()

    def _end_burst(self, stage, message, job=None):
        if stage is not None:
            for picture in clear(stage):
                message = "Saved " + picture.name
                self._saved_item(picture, job)
        if job is not None and self._behind(job):
            self.background = [other for other in self.background if other is not job]
            self.saved.set_text(message)
            self._settle_thumbnail()
            if self.closing:
                self._leave()
            return
        self.shot = None
        self.job = None
        self.saving = False
        self._settle_thumbnail()
        if self.closing:
            self._release_inhibit()
            self._leave()
            return
        self.saved.set_text(message)
        self._mode_changed(self.mode, None)
        self._start()

    # --- panorama and photo sphere

    def _start_sweep(self, kind):
        try:
            stage = staging(".pano-", photo_directory())
            (Path(stage.name) / "frames").mkdir()
        except OSError:
            log.exception("Could not prepare the sweep")
            self.saved.set_text("Couldn’t start. Check your storage.")
            return
        self.sweep = {"mode": kind, "press": self.presses, "stage": stage, "count": 0, "writer": None, "error": False,
                      "last": None, "night": False, "raw": False, "frames": None, "stopped": None,
                      "guide": None, "total": 0, "view": None, "size": None, "heard": 0,
                      "film": None, "ending": None, "front": self.front}
        if kind == "pano":
            self.view.hold_3a(True)
        if self.has_guide and not self.front and (
                kind == "sphere" or ("--film" in self.pano_flags and film_available())):
            self._start_guide(self.sweep)
        if kind == "sphere" and self.sweep["guide"] is None:
            self.sweep = None
            stage.cleanup()
            self.saved.set_text("Couldn’t start the motion guide.")
            return
        self.sweep["timer"] = GLib.timeout_add(SWEEP_INTERVAL_MS, self._sweep_tick)
        self.tap_box.set_visible(False)
        self.mode.set_sensitive(False)
        self._update_selector()
        self.toggle.set_label("Cancel")
        self.saved.set_text("Turn on the spot. Tap Finish when done." if self.sweep["guide"]
                            else "Sweep now. Tap Finish when done.")
        self._sweep_tick()

    def _start_guide(self, sweep):
        arguments = [PANO_PROGRAM, "--guide", str(Path(sweep["stage"].name) / "frames")]
        if sweep["mode"] == "sphere":
            arguments.append("--sphere")
        if EIS_CALIBRATION.is_file():
            arguments += ["--calibration", str(EIS_CALIBRATION)]
        try:
            sweep["guide"] = SweepGuide(
                arguments, lambda message: self._guide_message(sweep, message))
        except OSError:
            log.exception("Could not start the panorama guide")
        sweep["heard"] = time.monotonic()
        if sweep["mode"] == "pano" and sweep["guide"] is not None:
            film = sweep["film"] = queue.SimpleQueue()

            def frame(jpeg, when, size):  # on the streaming thread
                if film.qsize() < 30:  # a second of frames that the disk has not taken
                    sweep["size"] = size
                    film.put((jpeg, when))

            sweep["writer"] = threading.Thread(target=self._write_film, name="camera-sweep",
                                               args=(sweep, film, sweep["guide"]))
            sweep["writer"].start()
            self.view.set_film(frame)

    def _write_film(self, sweep, film, guide):
        number = 0
        while (item := film.get()) is not None:
            name = f"f{number:05}.jpg"
            number += 1
            try:
                (guide.frames / name).write_bytes(item[0])
            except OSError:
                log.exception("Could not save a sweep frame")
                sweep["error"] = True
                return
            guide.reply({"frame": name, "t": str(item[1])})

    def _guide_message(self, sweep, message):
        if sweep is not self.sweep or sweep["guide"] is None:
            return GLib.SOURCE_REMOVE
        kind = message.get("type")
        if kind == "plan":
            sweep["total"] = len(message["targets"])
            sweep["view"] = message["hfov"], message["vfov"]
            return GLib.SOURCE_REMOVE
        if kind is None:
            log.warning("sunfish-pano: %s", message.get("error"))
            return GLib.SOURCE_REMOVE
        if kind == "aim":
            self.guides.set_aim({dot["id"]: (*aim_offset(dot["dx"], dot["dy"], *sweep["view"]), dot["off"])
                                 for dot in message["dots"]},
                                message["hint"], message["roll"], message["ring"])
            self._grid_changed()
            self.status.set_text(f"{TITLES[sweep['mode']]} · "
                                 f"{sweep['count']} of {sweep['total']}")
            self.hint.set_text(GUIDE_HINTS.get(message["hint"], ""))
        elif kind == "strip":
            sweep["count"] += 1
            self.guides.add_strip(message["angle"], message["pitch"], message["picture"])
            if sweep["count"] == 2:
                self.capture.set_label("Finish")
        elif kind == "sweep":
            self.guides.set_turning(message)
            self._grid_changed()
            self.status.set_text(f"{TITLES[sweep['mode']]} · {abs(message['angle']):.0f}°")
            self.hint.set_text(SWEEP_WAYS[message["vertical"]] if message["warn"] == "tilt" else
                               SWEEP_HINTS.get(message["warn"], ""))
        elif kind == "capture":
            target = int(message["target"])
            self.view.grab(lambda pixels: self._sweep_frame(sweep, pixels, target))
        elif kind == "done":
            self._finish_sweep(SWEEP_STOPS.get(message.get("reason")))
        return GLib.SOURCE_REMOVE

    def _end_guide(self, sweep, then):
        """Stop the writer and the helper off the main loop, then call then() on it."""
        writer, guide, film = sweep["writer"], sweep["guide"], sweep["film"]
        self.view.set_film(None)
        sweep["guide"] = sweep["film"] = None
        self.guides.set_aim(None)
        self.guides.set_turning(None)
        self._grid_changed()

        def work():
            if film is not None:
                film.put(None)
            if writer is not None:
                writer.join()
            sweep["short"] = guide is not None and not guide.stop() or sweep["error"]
            GLib.idle_add(done)

        def done():
            sweep["ending"] = None
            then()
            return GLib.SOURCE_REMOVE

        sweep["ending"] = threading.Thread(target=work, name="camera-sweep-end")
        sweep["ending"].start()

    def _sweep_tick(self):
        sweep = self.sweep
        if sweep is None:
            return GLib.SOURCE_REMOVE
        try:
            low = free_space() < PHOTO_SPACE
        except OSError:
            low = True
        if sweep["error"] or low:
            sweep["timer"] = 0
            self._finish_sweep(None, "Couldn’t save the frames. Check your free storage.")
            return GLib.SOURCE_REMOVE
        if sweep["ending"] is not None:
            return GLib.SOURCE_CONTINUE  # the guide is lost: timed frames follow
        exposure = self.view.sensor_value("exposure-time")
        if exposure and sweep["guide"] is not None:
            sweep["guide"].reply({"exposure": exposure / 1000, "readout": READOUT[self.view.ring > 0]})
        if sweep["guide"] is None:
            if sweep["writer"] is None or not sweep["writer"].is_alive():
                self.view.grab(lambda pixels: self._sweep_frame(sweep, pixels))
        elif time.monotonic() - (sweep["guide"].heard or sweep["heard"]) > (
                GUIDE_SILENCE if sweep["guide"].heard else GUIDE_TIMEOUT):
            return self._guide_lost(sweep)
        return GLib.SOURCE_CONTINUE

    def _guide_lost(self, sweep):
        if sweep["mode"] == "pano" and not sweep["count"]:
            def empty():  # its frames and their list would confuse the stitcher
                sweep["writer"] = None
                for path in (Path(sweep["stage"].name) / "frames").glob("*"):
                    path.unlink()

            self._end_guide(sweep, empty)
            self.saved.set_text("The motion sensor isn’t answering. Sweep slowly instead.")
            return GLib.SOURCE_CONTINUE
        sweep["timer"] = 0
        self._finish_sweep("The motion sensor isn’t answering.")
        return GLib.SOURCE_REMOVE

    def _sweep_frame(self, sweep, pixels, target=None):
        if sweep is not self.sweep:
            return
        guide = sweep["guide"] if target is not None else None
        if pixels is None or (guide is None and pixels is sweep["last"]):
            if guide:
                guide.reply({"failed": target})
            return
        if guide:
            when = {"t": str(self.view.still_when)} if self.view.still_when else {}
            exposure = self.view.sensor_value("exposure-time")  # the next speed limit is by this photo's
            when |= {"exposure": exposure / 1000} if exposure else {}
            guide.reply({"grabbed": target} | when)  # where the phone pointed then, not once it is saved
        name = f"frame-{sweep['count']:03}.jpg"
        path = Path(sweep["stage"].name) / "frames" / name

        def write():
            try:
                save_jpeg(pixels, path)
            except Exception:
                log.exception("Could not save a sweep frame")
                sweep["error"] = True
            else:
                if guide:
                    guide.reply({"captured": target, "file": name})

        sweep["last"], sweep["size"] = pixels, pixels[1:3]
        sweep["writer"] = threading.Thread(target=write, name="camera-sweep")
        sweep["writer"].start()
        sweep["count"] += 1
        self.capture.set_label(f"Finish ({sweep['count']})")
        if guide:
            return
        self.status.set_text(f"{TITLES[sweep['mode']]} · {sweep['count']} frames")
        if sweep["count"] >= SWEEP_FRAMES[sweep["mode"]]:
            self._finish_sweep()

    def _finish_sweep(self, stopped=None, refusal="Sweep further: at least two frames are needed."):
        """Only Cancel throws pictures away. The stitcher works behind the preview.
        stopped: why it ended by itself. refusal: what to say when that leaves too little."""
        sweep = self.sweep
        if stopped:
            sweep["stopped"] = refusal = stopped + " Nothing was saved."
        if sweep["guide"] is None and sweep["count"] < 2:
            self._cancel_sweep(refusal)
            return
        sweep["filmed"] = sweep["film"] is not None
        listing = Path(sweep["stage"].name) / "frames" / "frames.jsonl" if sweep["guide"] else None

        def ended():
            # What counts is what the guide has kept, and it is done with that only now.
            if listing and len(listing.read_bytes().splitlines()) < 2:
                self.job, self.saving = None, False
                sweep["stage"].cleanup()
                if self.closing:
                    self._leave()
                    return
                self._sweep_over()
                self.saved.set_text(refusal)
            else:
                self._stitch(sweep)

        self.job, self.saving = sweep, True  # Close waits for it
        self._leave_sweep(ended, stopped or "Stitching…")

    def _stitch(self, job):
        self.job, self.saving = None, False
        stage = job["stage"]
        name = photo_name(".jpg", "Pano-" if job["mode"] == "pano" else "Sphere-")
        output = Path(stage.name) / name
        args = [PANO_PROGRAM, str(Path(stage.name) / "frames"), "-o", str(output),
                "--focal-px", f"{max(job['size']) * PANO_FOCAL[job['front']]:.1f}"]
        if job["mode"] == "sphere":
            args.append("--sphere")
        elif job["filmed"]:
            args.append("--film")
        try:
            with for_computing():
                job["process"] = Gio.Subprocess.new(args, Gio.SubprocessFlags.NONE)
            diag.event("helper", command=[Path(args[0]).name] + args[1:])
            step_back(job["process"])
            self.background.append(job)
            job["process"].wait_check_async(None, self._burst_finished,
                                            (stage, output, Path(stage.name).parent / name, False))
        except GLib.Error:
            log.exception("Could not start the stitcher")
            stage.cleanup()
            self.saved.set_text("Couldn’t stitch the pictures.")
        if self.closing:
            self._leave()
            return
        self._sweep_over()

    def _cancel_sweep(self, message):
        if self.sweep is not None:
            self._leave_sweep(self.sweep["stage"].cleanup, message)

    def _leave_sweep(self, then, message):
        sweep, self.sweep = self.sweep, None
        if sweep["timer"]:
            GLib.source_remove(sweep["timer"])
        self._end_guide(sweep, then)
        self.view.hold_3a(False)
        self.saved.set_text(message)
        if not self.closing:
            self._sweep_over()

    def _sweep_over(self):
        running = self.state == "running" and not self.saving
        self._mode_changed(self.mode, None)
        self._sync()  # the hint and the arrows of before the start
        self.mode.set_sensitive(running)
        self.capture.set_sensitive(running and self.texture is not None)
        self.toggle.set_sensitive(self.state in ("running", "stopped") and not self.saving)
        self.toggle.set_label("Stop" if self.state == "running" else "Start")
        if self.state == "running":
            self.status.set_text("Ready")
        self._update_selector()
        if self.hidden:
            self._park()

    # --- saved items: thumbnail, gallery and Top Shot

    def _load_last(self):
        try:
            items = [p for p in photo_directory(create=False).iterdir()
                     if p.suffix in (".jpg", ".png", ".mp4") and not p.name.startswith(".")]
        except OSError:
            items = []
        # Thousands of photos: their names say when they were taken, without a look at each file.
        for path in sorted(items, key=taken_at, reverse=True):
            if path.is_file():
                self._remember(path)
                return
        self.last_item = None
        self.gallery.set_sensitive(False)
        self.gallery_image.set_from_icon_name("image-x-generic-symbolic")

    def _settle_thumbnail(self):
        """Nothing is on its way: show what was really saved last."""
        if self.guides is not None and self.job is None and not self.background:
            self._remember(self.last_item) if self.last_item else self._load_last()

    def _settle_recovered(self, name):
        self.last_item = None
        self._settle_thumbnail()
        self.saved.set_text("Recovered " + name)

    def _saved_item(self, path, job=None, picture=None):
        """job: that of a photo, which may be ready after a later one."""
        if self.guides is None:
            return
        press = job.get("press", self.presses) if job else self.presses
        if press < self.shown:
            return
        self.shown = press
        if len(self.background) > 1 or self.job is not None and self.background:
            self.last_item = path  # the thumbnail already shows a later photo
        else:
            self._remember(path, picture)

    def _remember(self, path, texture=None):
        """Point the thumbnail at the newest item; decode pictures off thread."""
        self.last_item = path
        self.gallery.set_sensitive(self.video_path is None and self.sweep is None)
        if texture is not None:
            self.gallery_image.set_from_paintable(texture)
            return
        video = path.suffix == ".mp4"
        self.gallery_image.set_from_icon_name(
            "video-x-generic-symbolic" if video else "image-x-generic-symbolic")
        if video:
            return

        def load():
            try:
                image = GdkPixbuf.Pixbuf.new_from_file_at_scale(str(path), 160, 160, True)
                image = image.apply_embedded_orientation()
                GLib.idle_add(show, Gdk.Texture.new_for_pixbuf(image))
            except GLib.Error:
                log.debug("No thumbnail for %s", path, exc_info=True)

        def show(thumbnail):
            if self.last_item == path:
                self.gallery_image.set_from_paintable(thumbnail)
            return GLib.SOURCE_REMOVE

        threading.Thread(target=load, name="camera-thumbnail", daemon=True).start()

    def _open_last(self, _button):
        try:
            if not self.last_item.is_file():
                raise OSError("The file is gone")
            Gio.AppInfo.launch_default_for_uri(self.last_item.as_uri(), None)
        except (OSError, GLib.Error):
            log.warning("Could not open the last item", exc_info=True)
            self.saved.set_text("Couldn’t open " + self.last_item.name)
            if not self.last_item.exists():
                self._load_last()  # deleted elsewhere

    def _forget_topshot(self):
        if self.guides is None:
            return
        self.topshot = []
        self.top_button.set_visible(False)
        while child := self.top_box.get_first_child():
            self.top_box.remove(child)

    def _offer_topshot(self, saved, frames, turn=0):
        self._forget_topshot()
        self.topshot_turn = turn
        picked = best_moments(frames)
        if len(picked) < 2:
            return
        self.topshot = sorted(picked, key=lambda f: f[0])
        best = picked[0]
        for number, frame in enumerate(self.topshot, 1):
            try:
                loader = GdkPixbuf.PixbufLoader()
                loader.write(turned_jpeg(frame[1], turn))
                loader.close()
                thumbnail = Gdk.Texture.new_for_pixbuf(loader.get_pixbuf())
            except GLib.Error:
                log.warning("Could not decode a Top Shot frame", exc_info=True)
                continue
            box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
            box.append(Gtk.Picture(paintable=thumbnail, can_shrink=True,
                                   content_fit=Gtk.ContentFit.CONTAIN,
                                   width_request=48, height_request=64))
            box.append(Gtk.Label(label="Best" if frame is best else str(number)))
            button = Gtk.Button(child=box)
            button.connect("clicked", self._save_moment, saved, frame, number)
            self.top_box.append(button)
        self.top_button.set_visible(True)

    def _save_moment(self, _button, saved, frame, number):
        stem = saved.name.split(".")[0]
        path, turn = saved.with_name(f"{stem}-TOP-{number}.jpg"), self.topshot_turn

        def work():
            message, new = "Saved " + path.name, path
            try:
                with unseen(path) as hidden:
                    hidden.write_bytes(turned_jpeg(frame[1], turn))
            except FileExistsError:
                message, new = "That moment is already saved.", None
            except (OSError, GLib.Error):
                log.exception("Could not save the chosen moment")
                message, new = "Couldn’t save it. Check your free storage.", None
            GLib.idle_add(done, message, new)

        def done(message, new):
            self.saved.set_text(message)
            if new:
                self._remember(new)
            return GLib.SOURCE_REMOVE

        threading.Thread(target=work, name="camera-topshot").start()
        self.top_button.popdown()

    # --- quick photos

    def _save(self, texture, turn=0):
        """texture: the preview's, or its pixels where the picture must be fetched or turned."""
        path = None
        try:
            path = photo_directory() / photo_name(".png")
            with unseen(path) as new:
                if isinstance(texture, tuple):
                    save_jpeg(texture, new, turn, "png", (["compression"], ["1"]))
                elif not texture.save_to_png(str(new)):
                    raise OSError("PNG encoding failed")
            log.info("Photo saved to %s", path)
            message = "Saved " + path.name
        except Exception:
            log.exception("Could not save the photo")
            path = None
            message = "Couldn’t save the photo. Check your Pictures folder and free space."
        GLib.idle_add(self._save_finished, message, path)

    def _save_motion_quick(self, pixels, frames, shutter, turn):
        path, message = None, "Couldn’t save the photo. Check your Pictures folder and free space."
        work = None
        try:
            directory = photo_directory()
            work = staging(".motion-", directory)
            stem = photo_name("")
            still = Path(work.name) / f"{stem}.jpg"
            save_jpeg(pixels, still, turn)
            if save_motion(still, frames, shutter, directory / f"{stem}.MP.jpg", work.name, turn):
                path = directory / f"{stem}.MP.jpg"
                message = "Saved Motion Photo " + path.name
                still.unlink()  # it holds the same picture
        except Exception:
            log.exception("Could not save the photo")
        for path in clear(work) if work else ():
            message = "Saved without motion · " + path.name
        if path is not None:
            log.info("Photo saved to %s", path)
        GLib.idle_add(self._save_finished, message, path, frames, turn)

    def _save_finished(self, message, path=None, frames=(), turn=0):
        self.saving = False
        self.assembling = False
        self._update_selector()
        if self.closing:
            return GLib.SOURCE_REMOVE
        if self.mode is not None:
            self.mode.set_sensitive(self.state == "running")
        self.saved.set_text(message)
        if path is not None:
            self._saved_item(path)
            if frames:
                self._offer_topshot(path, frames, turn)
        self.capture.set_sensitive(self.state == "running")
        if self.hidden:
            self._park()
        return GLib.SOURCE_REMOVE

    def _close(self, _window):
        if self.closing:
            return True
        self.closing = True
        self._light_face()
        self._claim_keys()
        diag.event("close", state=self.state, saving=len(self.background))
        self.close_timer = GLib.timeout_add_seconds(CLOSE_LIMIT, self._give_up)
        self._forget_3a()
        self._end_moving()
        if not self.handing or self.lighting is not None:  # else once the photo has its frames
            self._shut()
        return True

    def _shut(self):
        """Stop what still runs, to close."""
        if self.motion_wait:
            self._cancel_motion_wait()
        if self.sweep:
            self._finish_sweep(None, "Cancelled.")
        if self.guides is not None:
            self._stop_faces()
            self._aids(False)
        if self.video_path and self.state in ("starting", "running", "finalizing"):
            self._end_recording()
        elif self.shot is not None and any(map(self.job.get, ("captured", "finishing", "released"))):
            # It has its frames, or is about to end with those it has: only the wait for the file is left.
            self._detach(self.job)
            self._leave()
        elif self.shot is not None:
            self.status.set_text("Cancelling burst…")
            self._end_shot(self.shot)
        elif self.state == "failed":
            self._leave()
        else:
            self.view.stop()

    def _leave(self):
        """Quit, once the photos behind the preview are on the disk."""
        if self.background:
            self._progressed()
            self.set_visible(False)
            self._stop_close_timer()  # as long as one after the other gets ready
            self.close_timer = GLib.timeout_add_seconds(CLOSE_LIMIT, self._give_up)
        elif (self.state not in ("starting", "running", "stopping", "finalizing", "video-eos")
              and not self.storing and not (self.job and self.job.get("ending"))):
            self._stop_close_timer()
            self.get_application().quit()

    def _stop_close_timer(self):
        if self.close_timer:
            GLib.source_remove(self.close_timer)
            self.close_timer = 0

    def _progressed(self):
        """The jobs whose helper has computed nothing since the last look."""
        hung = []
        for job in self.background:
            before, job["ticks"] = job.get("ticks"), processor_time(job["process"])
            if job["ticks"] == before:
                hung.append(job)
        return hung

    def _give_up(self):
        """Something hangs. Stop the helpers that do nothing any more, which keeps what they
        had; without any, just leave."""
        log.error("Closing takes too long: %s, %d photos", self.state, len(self.background))
        if not self.background:
            diag.finish()
            os._exit(1)
        for job in self._progressed():
            job["process"].force_exit()
        return GLib.SOURCE_CONTINUE

    def reopen(self):
        """Started again while still saving."""
        self.closing = False
        self._claim_keys()
        self._stop_close_timer()
        self.set_visible(True)
        if self.state in ("stopped", "failed", "capturing"):
            self._start()
        else:
            self.resume = True


class CameraApplication(Gtk.Application):
    def __init__(self, sunfish=False, venus=False, front=False):
        super().__init__(application_id=APP_ID, flags=Gio.ApplicationFlags.DEFAULT_FLAGS)
        self.sunfish = sunfish
        self.front = sunfish and front
        self.venus = sunfish and venus and video_available()
        if sunfish and venus and not self.venus:
            log.warning("Video unavailable: the hardware encoder or a required GStreamer plugin is missing")

    def do_startup(self):
        Gtk.Application.do_startup(self)
        actions = [("quit", self._quit), ("photo", self._photo)]
        if self.sunfish:
            actions.append(("raw-photo", self._raw_photo))
        if self.front:
            actions.extend([("front", self._select_camera), ("rear", self._select_camera)])
        if self.venus:
            actions.extend([("video", self._video), ("video-stop", self._video_stop)])
        for name, callback in actions:
            action = Gio.SimpleAction.new(name, None)
            action.connect("activate", callback)
            self.add_action(action)

    def _quit(self, _action, _parameter):
        window = self.get_active_window()
        if window is not None:
            window.close()
        else:
            self.quit()

    def _photo(self, _action, _parameter):
        window = self.get_active_window()
        if window is not None:
            window._capture(None)

    def _raw_photo(self, _action, _parameter):
        window = self.get_active_window()
        if (window and window.mode.get_sensitive() and window.capture.get_sensitive()
                and "raw" in window.mode_keys):
            window._choose_format("raw")
            window._format_changed()
            window._capture(None)

    def _select_camera(self, action, _parameter):
        window = self.get_active_window()
        if window and window.selector.get_sensitive():
            window.selector.set_selected(int(action.get_name() == "front"))

    def _video(self, _action, _parameter):
        window = self.get_active_window()
        if window and window.mode.get_sensitive() and window.capture.get_sensitive():
            window._choose_format("silent")
            window._format_changed()
            window._capture(None)

    def _video_stop(self, _action, _parameter):
        window = self.get_active_window()
        if window and window.video_path:
            window._stop_video()

    def do_activate(self):
        window = self.get_active_window()
        if window is None:
            window = CameraWindow(self)
        elif window.closing:
            window.reopen()
        window.present()


def start_diagnostics():
    """On by default, at the owner's request. BENGALOS_CAMERA_LOG_DIR= (empty) turns it off.
    The camera library writes its focus and exposure trace into the same directory."""
    directory = os.environ.setdefault("BENGALOS_CAMERA_LOG_DIR",
                                      str(Path.home() / ".local/state/bengalos-camera"))
    if not directory:
        return
    try:
        diag.open(Path(directory))
    except OSError:
        log.warning("No diagnostic log", exc_info=True)
        return
    os.environ.setdefault("LIBCAMERA_CAMSS_TRACE", directory)
    logging.getLogger().addHandler(diag)

    def crashed(kind, value, trace, *_args):
        log.critical("Unhandled error", exc_info=(kind, value, trace))

    sys.excepthook = crashed
    threading.excepthook = lambda args: crashed(args.exc_type, args.exc_value, args.exc_traceback)
    sys.unraisablehook = lambda args: crashed(args.exc_type, args.exc_value, args.exc_traceback)


def main():
    logging.basicConfig(level=logging.INFO, format="%(name)s: %(message)s")
    sunfish = "--sunfish" in sys.argv[1:]
    venus = "--venus" in sys.argv[1:]
    front = "--front" in sys.argv[1:]
    if front:
        sys.argv.remove("--front")
    if venus:
        sys.argv.remove("--venus")
    if sunfish:
        sys.argv.remove("--sunfish")
        start_diagnostics()
    no_huge_pages()
    if any("720p240" in found for found in camera_modes().values()):
        os.environ["LIBCAMERA_CAMSS_HFR"] = "1"  # the library offers it only to those who ask
    Gst.init(None)
    if sunfish and face_control():
        os.environ["LIBCAMERA_CAMSS_FACE_AE"] = "1"  # the exposure code reads it at start
    if sunfish and gpu_available():
        # GTK's Vulkan renderer cannot take the sink's GL textures cheaply.
        os.environ.setdefault("GSK_RENDERER", "gl")
    application = CameraApplication(sunfish=sunfish, venus=venus, front=front)
    for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        # A logout or a stopped service still finishes the recording.
        GLib.unix_signal_add(GLib.PRIORITY_HIGH, number,
                             lambda: application.activate_action("quit", None) or True)
    # Held beyond the main loop: else the last pipeline, freed by its own thread after the
    # loop has ended, takes the viewfinder apart there, and the sink aborts the program.
    GLib.MainContext.default().acquire()
    result = application.run()
    diag.event("exit")
    diag.finish()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
