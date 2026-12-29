# Camera contributor guide

Clone the three repositories as siblings using [the README](README.md). Work in a disposable Linux build environment. The ordinary offline tests need no phone, personal photos or camera service.

## Where to get proprietary camera files

For work that needs vendor files, start with [the download links and SHA-256 checksums](proprietary/README.md#where-to-get-the-camera-files). Prefer an authorized local copy. If the workspace provides `../inputs/sunfish` or `../inputs/a52q` alongside this checkout, check those first. They are optional and absent from a fresh clone.

* **Pixel 4a LTE (`sunfish`)** — Use [Google’s Pixel 4a driver page](https://developers.google.com/android/drivers#sunfish) for the Google vendor image and Qualcomm hardware package for Android 13 build `TQ3A.230805.001.S1`. Check both archives against the guide, then verify the individual files. The packages may cover only part of [the Pixel manifest](proprietary/sunfish.json).
* **Galaxy A52 4G (`a52q`, SM-A525F)** — The `firmware`, `3a` and `tuning` groups come from the vendor partition of `lineage-23.2-20260921-nightly-a52q-signed.zip`. [LineageOS](https://download.lineageos.org/devices/a52q/builds) no longer listed that build at the last check. For `multiframe`, use the separate Samsung `A525FXXSCFYF1` system files. Use an authorized local archive if available. Check each group against [the A52 manifest](proprietary/a52q.json).

Run the relevant checks from this repository root with Python 3.11 or newer. Replace the sample paths with the directories **containing** `vendor/` or `system/`. The two A52 paths can point to separate trees.

```sh
python3 proprietary/vendor.py sunfish ../inputs/sunfish
python3 proprietary/vendor.py a52q ../inputs/a52q --group firmware --group 3a --group tuning
python3 proprietary/vendor.py a52q ../inputs/a52q --group multiframe
```

Use `--list` instead of a directory to see the expected paths and hashes. If files are missing or differ, report the device, group and relative filenames, skip only the dependent checks and continue with synthetic tests. Keep the pinned hashes intact. Keep archives, binaries, decoded tables and calibration outside Git.

## Good first investigations

* **Pixel photo quality.** Trace one synthetic burst from `hdrplus/tests/synth.cpp` through `src/align.cpp` and `src/merge.cpp`. Measure registration error or residual noise before changing the algorithm. Keep the negative control in the test suite.
* **Camera controls.** Compare how the two `src/ipa/camss/camss.cpp` implementations choose settings. Check the per-frame delays against `test/camss/camss-fixed-controls.cpp`. The A52 service boundary is in `a52q/cameras/3a-daemon/daemon.py`.
* **Preview and video.** Start in `sunfish/camera-demo/camera.py` and `sunfish/camera-video/gstlive.cpp`. For the A52, apply the [two patch series](a52q/README.md) to their matching releases before tracing capture timing.

Keep a change on the device it targets and check whether an equivalent implementation exists in the other overlay. Capture the build command, exact revisions and synthetic result. State explicitly which device behaviour still needs verification.

Do not collect camera or microphone input, install services, change a live device or publish anything for an offline review. Use generated fixtures. Leave device files, serials, system logs, personal paths, credentials, calibration and vendor assets out of patches. Respect per-file licensing and retain contributor credit. Disclose AI assistance in plain language.
