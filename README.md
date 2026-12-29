# BengalOS camera development

Start here to follow a photo from the camera app to a Linux driver on the **Google Pixel 4a LTE** or **Samsung Galaxy A52 4G**. For a first experiment without a phone, build [the burst processor](https://github.com/miromraz/hdrplus) and run its synthetic tests.

Already have the Android camera files? The [proprietary camera inputs guide](proprietary/README.md) lists the exact versions by SHA-256, checks a local copy and shows how to read sensor tuning offline. The binaries themselves stay on your machine.

## What you can run · 29 December 2026

| Device | Public source | Limits |
| --- | --- | --- |
| Pixel 4a LTE (sunfish) | [GTK 4 app](sunfish/camera-demo/camera.py), [video and panorama](sunfish/camera-video), [portrait](sunfish/portrait), [synthetic scenes](sunfish/camera-stage) | Based on v32. A live camera needs matching libcamera, kernel, firmware and external profiles. The public processor uses different tone curves and noise estimates. |
| Galaxy A52 4G (SM-A525F, a52q) | [Snapshot](a52q/snapshot), [PipeWire](a52q/pipewire), [3A service](a52q/cameras/3a-daemon), [multi-frame helpers](a52q/cameras/multiframe) | The phone uses proprietary camera libraries behind Unix sockets. Those libraries are absent. The public libcamera overlay disables lens writes. |

These are development sources. There is no flashable image or complete camera package here. The Pixel 4a 5G and Galaxy A52 5G use different hardware.

## Get the three repositories

Keep them side by side. The video and scene Makefiles use the neighbouring HDR+ sources.

```sh
git clone https://github.com/miromraz/bengalos-camera.git
git clone https://github.com/miromraz/libcamera.git
git clone https://github.com/miromraz/hdrplus.git
cmake -S hdrplus -B hdrplus/build -DHDRPLUS_WITH_LIBCAMERA=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build hdrplus/build -j2
(cd hdrplus/build && ctest --output-on-failure)
python3 -B bengalos-camera/a52q/tests/test_inputs.py
```

On Linux, use CMake 3.16 or newer, a C++17 compiler, POSIX threads and Python 3. The last command checks a synthetic camera profile and focus data. Neither test run opens a camera.

## Follow the code

**Pixel 4a.** The app uses GStreamer’s `libcamerasrc` for preview. The [GStreamer changes](https://github.com/miromraz/libcamera/tree/main/sunfish/src/gstreamer) pass RAW frames and metadata through a ring buffer. [sunfish-shot](https://github.com/miromraz/hdrplus/blob/main/src/sunfish_shot.cpp) selects a burst and drives alignment, merging and output. Start in [the Pixel image processing algorithms](https://github.com/miromraz/libcamera/tree/main/sunfish/src/ipa/camss) for exposure, white balance or focus. See [the Pixel port](https://github.com/miromraz/google-pixel-4a-linux) and [the published kernel branch](https://github.com/miromraz/linux/tree/sunfish/camera-20261223) for device work. The kernel branch predates v32.

**Galaxy A52.** GNOME Snapshot uses Aperture and GStreamer through PipeWire. WirePlumber selects the camera nodes. The [A52 libcamera client](https://github.com/miromraz/libcamera/blob/main/a52q/src/ipa/camss/stock3a_client.cpp) sends statistics to the camera service for automatic exposure, white balance and focus. See [the integration notes](a52q/README.md), the separate [A52 Photo](https://github.com/miromraz/bengalos-device-packaging/tree/78e6ffb41a9876c818a1736550aa89d330219c0d/a52q/photos) and [A52 Video](https://github.com/miromraz/bengalos-device-packaging/tree/78e6ffb41a9876c818a1736550aa89d330219c0d/a52q/recording) apps, [device guide](https://github.com/miromraz/samsung-galaxy-a52-linux), [kernel drivers](https://github.com/miromraz/linux/tree/a52q/cameras) and [kernel patches](https://github.com/miromraz/linux/tree/obs/a52q-camera-default/debian/camera-patches).

## Working on the code

See [the contributor guide](AGENTS.md) for a first task, [Pixel build notes](sunfish/README.md) for video checks, and [credits and licenses](CREDITS.md). The [optional experiments](experiments) are separate from the base sources. Implementation, testing and preparing this source release involved AI assistance.

The repositories start with source snapshots. They exclude personal history, captured media, logs, firmware, proprietary libraries, tuning data, device calibration and model weights. Keep device inputs outside the checkouts. Report synthetic results separately from measurements on a phone.
