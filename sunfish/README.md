# Pixel 4a LTE camera sources

[The GTK 4 UI](camera-demo/camera.py) coordinates the GStreamer preview, still capture, night mode, panorama and video. [Video helpers](camera-video) include an IMU reader, motion estimation, stabilisation, frame capture and panorama stitching. [Portrait](portrait) contains face and depth processing. Models, ncnn and libjpeg-turbo are external dependencies for the portrait executable. [Synthetic scenes](camera-stage) exercise camera behaviour during development. Some scene and UI scripts expect an installed camera environment. RAW scene injection also needs a separate test harness, which is absent here. The optional portrait evaluation script can download external test images. The offline checks below use neither.

## Offline motion checks

From this directory on Linux with GNU Make, Linux userspace headers and a C++17 compiler, run the following without a phone.

```sh
make -C camera-video -j2 build/test_imu build/test_handheld
camera-video/build/test_imu
camera-video/build/test_handheld
```

Both passed natively on Linux. The motion check calibrated 12 of 12 ordinary synthetic clips. The ARM64 emulation run of `test_handheld` timed out at 140 seconds. The portrait unit checks also passed natively.

With [hdrplus](https://github.com/miromraz/hdrplus) next to this repository, `make -C camera-video -j2 all tests` builds the video programs, plugins and tests. Add pkg-config, libjpeg, GStreamer core, app, video, allocators and GL development packages, EGL, GLES and GBM. These targets cross-compiled for ARM64. The full graphics and GTK suites have not been run on this export.

Use a disposable Broadway session and set `CAMERA_TEST_SANDBOX=1` for guarded GTK tests. Avoid running the app or scene scripts in a personal desktop session. They can open real capture devices and write media and diagnostic logs. The [GStreamer V4L2 patch](gstreamer) adjusts output plane offsets. This release checks its patch syntax only.

## Optional Pixel experiments · 29 December 2026

[The patches](../experiments) are separate from v32. Apply each from the root of its own repository. The public checks verified that each patch applies to its stated base. Neither experiment was tested on a handset in this export.

* **Tap metering** separates still exposure selection from focus. Apply `experiments/tap-metering.patch` in each of `bengalos-camera`, `libcamera` and `hdrplus` together.
* **4K30 stabilisation** reduces viewfinder work and changes buffer allocation. Apply 0001 then 0002 here and 0003 in `libcamera`. The matching stabiliser still requires external calibration and tuning.

Use a fresh checkout for each experiment. Run `git apply experiments/PATCH_NAME.patch` for each file in the order above. Apply libcamera patches before running `prepare.py`. Rebuild the matching app, capture tools, plugin, IPA and library together. Treat an applied patch as source for review, with no assurance of smooth 4K capture or exposure accuracy.
