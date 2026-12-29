# Galaxy A52 4G camera integration

The GNOME camera route on SM-A525F runs through Snapshot, Aperture, GStreamer, PipeWire and libcamera. [A52 Photo and Video](https://github.com/miromraz/bengalos-device-packaging/tree/78e6ffb41a9876c818a1736550aa89d330219c0d/a52q) are separate apps.

## Reconstruct the two source trees

Use clean GNOME Snapshot 50.0 and PipeWire 1.6.12 sources in sibling directories named `snapshot-50.0` and `pipewire-1.6.12` alongside `bengalos-camera`. From the directory containing all three checkouts, run the following in a POSIX shell. Each series modifies the target tree in place.

```sh
set -eu
export LC_ALL=C
for patch in "$PWD"/bengalos-camera/a52q/snapshot/*.patch
do
  git -C snapshot-50.0 apply "$patch"
done
for patch in "$PWD"/bengalos-camera/a52q/pipewire/*.patch
do
  git -C pipewire-1.6.12 apply "$patch"
done
```

On 29 December 2026 all 19 Snapshot and 14 PipeWire patches applied in order. The patched Snapshot camera sources and PipeWire libcamera source matched the retained 27 December build. This check covered source reconstruction. No new handset run or build of the patched desktop apps was performed.

Snapshot patches 1–12 cover camera controls, face indicators and a shutter during recording. Patches 13–15 handle frame duration, negotiation and A/V start timing. Patches 16–19 cover the 30 fps paths and preview feedback. PipeWire patches 1–8 handle controls, stream startup, metadata and buffer reuse. Patches 9–14 cover clock handling, buffer counts and camera selection. [Credits](../CREDITS.md) list the upstream contributions.

[WirePlumber rules](wireplumber) name camera nodes. The [service override](wireplumber.service.d) and [PipeWire example](pipewire.conf.d) describe the desktop configuration. These files are references for integrators. Changing a live WirePlumber or PipeWire instance can disrupt other media clients.

## Exposure, white balance and focus

The [daemon](cameras/3a-daemon/daemon.py) receives requests from the [CAMSS IPA](https://github.com/miromraz/libcamera/tree/main/a52q/src/ipa/camss). [Transport and statistics helpers](tools) communicate with external algorithms. [Multi-frame helpers](cameras/multiframe) describe a second socket service for image merging.

The service units expect a separately provisioned runtime. Vendor executables, libraries, tuning, profiles, model files and sensor calibration are absent. The public code requires an external JSON file named by `A52Q_SENSOR_PROFILES`. Its `profiles` keys are sensor mode names. Each value supplies the fields of [Profile](tools/camss_stock_profiles.py) except `gains`. GC5035 also needs an increasing `gc5035_gain_steps` array. The AF helper reads the current module’s calibration and rejects invalid data. The public libcamera overlay disables lens writes.

Run `python3 -B tests/test_inputs.py` from this directory for two synthetic checks of those input boundaries. No camera access or configuration is needed.
