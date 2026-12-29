#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Render every mode at a phone's logical size, both ways, into OUTDIR.

Usage (the isolated test host, under video-test.sh): screens.py OUTDIR WIDTH HEIGHT"""
import os
from pathlib import Path
import sys
import tempfile

import camera
from camera import Gdk, GLib, Graphene, Gtk
from test_modes import App, pump, wait_long


def render(window, widget, path):
    """Draw a window or popover without a browser attached to Broadway."""
    width, height = widget.get_width(), widget.get_height()
    if widget is window:
        # No browser means no frame clock: run any pending layout now.
        window.allocate(width, height, -1, None)
    snapshot = Gtk.Snapshot()
    background = Gdk.RGBA()
    background.parse("#fafafb")
    snapshot.append_color(background, Graphene.Rect().init(0, 0, width, height))
    child = widget.get_first_child()
    while child:
        widget.snapshot_child(child, snapshot)
        child = child.get_next_sibling()
    node = snapshot.to_node()
    if not width or node is None:
        return None  # Broadway without a browser cannot always place a popover
    window.get_renderer().render_texture(
        node, Graphene.Rect().init(0, 0, width, height)).save_to_png(str(path))
    return width, height


def main(out, width, height):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    name = f"{width}x{height}"
    with tempfile.TemporaryDirectory() as home:
        os.environ["HOME"] = home
        modes = {"rear": {"1080p60": [1280, 720], "1080p120": [640, 360]}}
        bare = sys.argv[4:] == ["gates"]
        options = dict(flags=camera_old_flags(), helpers=()) if bare else dict(modes=modes)
        a = App(home, pattern="smpte", **options)
        w = a.w
        # Broadway without a browser has a 1024x768 screen; ask for the size outright.
        w.set_size_request(width, height)
        w.set_default_size(width, height)
        if width > height:
            w._held("left-up")
        pump(1.5)

        def shot(label):
            pump(1.0)
            w.queue_resize()
            pump(0.5)
            size = render(w, w, out / f"{name}-{label}.png")
            # What the content itself needs, ignoring the forced window size.
            body, bar = w.body, w.get_titlebar()
            need_w = max(body.measure(Gtk.Orientation.HORIZONTAL, -1)[0],
                         bar.measure(Gtk.Orientation.HORIZONTAL, -1)[0])
            need_h = (body.measure(Gtk.Orientation.VERTICAL, width)[0]
                      + bar.measure(Gtk.Orientation.VERTICAL, -1)[0])
            parts = []
            if hasattr(w, "controls"):
                child = w.controls.get_first_child()
                while child:
                    if child.get_visible():
                        parts.append(child.measure(Gtk.Orientation.HORIZONTAL, -1)[0])
                    child = child.get_next_sibling()
            print(label, size, "needs", need_w, need_h, "rows", parts,
                  "bar", bar.measure(Gtk.Orientation.HORIZONTAL, -1)[0], flush=True)
            assert size == (width, height), (label, size)

        def pick(mode):
            if mode in ("pano", "sphere", "slowmo", "timelapse"):
                a.mode("more")
            a.mode(mode)

        if bare:
            for mode in ("camera", "night", "video"):
                pick(mode)
                shot("gates-" + mode)
            a.mode("more")
            shot("gates-more")
            a.close()
            return
        shot("camera")
        picture_w, picture_h = w.picture.get_width(), w.picture.get_height()
        w._focus_tap(None, 1, picture_w / 2, picture_h / 2)
        shot("camera-tap")
        w._reset_tap()
        w.shape_choice.set_selected(1)
        w.grid_choice.set_selected(1)
        shot("camera-wide")
        w.shape_choice.set_selected(0)
        w.grid_choice.set_selected(0)
        w.zoom_scale.set_value(3)
        w._show_slider()
        shot("camera-zoom")
        w.motion.set_active(True)
        w.zoom_scale.set_value(2)
        pump(2)
        a.shoot()
        a.done()
        shot("camera-saved-motion")
        w.top_button.popup()
        pump(0.6)
        popover = w.top_button.get_popover()
        print("topshot popover", render(w, popover, out / f"{name}-topshot.png"))
        w.top_button.popdown()
        w.settings.popup()
        pump(0.6)
        popover = w.settings.get_popover()
        print("settings popover", render(w, popover, out / f"{name}-settings.png"))
        w.settings.popdown()
        for mode in ("night", "portrait", "video", "slowmo", "timelapse", "pano", "sphere"):
            pick(mode)
            shot(mode)
        pick("camera")
        a.mode("more")
        shot("more")
        w.flip.emit("clicked")
        wait_long(lambda: w.front and w.state == "running" and w.face_boxes, "front", 10)
        shot("front")
        w.light.set_active(True)
        shot("front-lit")
        w.light.set_active(False)
        w.flip.emit("clicked")
        wait_long(lambda: not w.front and w.state == "running", "rear", 10)
        pick("night")
        a.shoot()
        wait_long(lambda: w.night_frames >= 2, "night", 10)
        shot("night-capturing")
        a.done()
        pick("pano")
        (a.root / "guide-slow").touch()  # stays on the third target
        a.shoot()
        wait_long(lambda: w.sweep["count"] >= 2 and w.guides.turning, "pano", 10)
        shot("pano-sweeping")
        w.toggle.emit("clicked")
        pick("video")
        a.shoot()
        wait_long(lambda: w.video_path and w.state == "running", "video", 10)
        pump(1.5)
        w._focus_tap(None, 1, w.picture.get_width() / 2, w.picture.get_height() / 2)
        shot("video-recording")
        w.pause_button.emit("clicked")
        shot("video-paused")
        a.shoot()
        a.done()
        pick("camera")
        w._quick_begin(type("Hold", (), {"set_state": lambda self, state: None})(), 100, 30)
        wait_long(lambda: w.video_path and w.state == "running", "quick video", 10)
        shot("quick-video")
        w._quick_end()
        a.done()
        a.close()


def camera_old_flags():
    import fakes
    return fakes.OLD_FLAGS


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
