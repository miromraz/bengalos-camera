# Camera contributor guide

Clone the three repositories as siblings using [the README](README.md). Work in a disposable Linux build environment. The ordinary offline tests need no phone, personal photos or camera service.

## Good first investigations

* **Pixel photo quality.** Trace one synthetic burst from `hdrplus/tests/synth.cpp` through `src/align.cpp` and `src/merge.cpp`. Measure registration error or residual noise before changing the algorithm. Keep the negative control in the test suite.
* **Camera controls.** Compare how the two `src/ipa/camss/camss.cpp` implementations choose settings. Check the per-frame delays against `test/camss/camss-fixed-controls.cpp`. The A52 service boundary is in `a52q/cameras/3a-daemon/daemon.py`.
* **Preview and video.** Start in `sunfish/camera-demo/camera.py` and `sunfish/camera-video/gstlive.cpp`. For the A52, apply the [two patch series](a52q/README.md) to their matching releases before tracing capture timing.

Keep a change on the device it targets and check whether an equivalent implementation exists in the other overlay. Capture the build command, exact revisions and synthetic result. State explicitly which device behaviour still needs verification.

Do not collect camera or microphone input, install services, change a live device or publish anything for an offline review. Use generated fixtures. Leave device files, serials, system logs, personal paths, credentials, calibration and vendor assets out of patches. Respect per-file licensing and retain contributor credit. Disclose AI assistance in plain language.
