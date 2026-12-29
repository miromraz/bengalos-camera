# Proprietary camera inputs

The [Pixel 4a LTE manifest](sunfish.json) and [Galaxy A52 4G manifest](a52q.json) identify the exact camera files used for the checks below. Each entry is an Android path and a SHA-256 digest. The repository includes the file lists and readers. Supply your own local copies where your license permits.

## Where to get the camera files

**Pixel 4a LTE (sunfish).** Google lists two [Android 13 driver packages](https://developers.google.com/android/drivers#sunfish) for build `TQ3A.230805.001.S1`. Review the terms on that page before downloading. These links go directly to Google.

| Archive | SHA-256 of the download |
| --- | --- |
| [Google vendor image](https://dl.google.com/dl/android/aosp/google_devices-sunfish-tq3a.230805.001.s1-2a7bf157.tgz) | `f82c4214524f0d1f85e9ad7b2a23ddaed0b402cabc5b01533a61dcd1adb7d80f` |
| [Qualcomm hardware package, including camera components](https://dl.google.com/dl/android/aosp/qcom-sunfish-tq3a.230805.001.s1-377dd9d9.tgz) | `ada7a75c8cd7d09897ed25426cf7f9a3f98255eaedc43ff72aefb7db35cd0cc4` |

Archive checksums identify the downloads. Use the checker below on an unpacked Android tree to see which of the 23 reference files match. Coverage of all 23 files in these two packages is unverified.

**Galaxy A52 4G (a52q).** The [LineageOS downloads page](https://download.lineageos.org/devices/a52q/builds) listed newer builds on 29 December 2026. The reference build `lineage-23.2-20260921-nightly-a52q-signed.zip` was no longer listed. The five multi-frame libraries came from Samsung build `A525FXXSCFYF1`. No matching public download for that group was verified. Check each group separately if you have local copies.

## Check a local Android tree

From the root of this repository, use Python 3.11 or newer on Linux. List the expected files without opening a device or downloading anything.

```sh
python3 proprietary/vendor.py sunfish --list
python3 proprietary/vendor.py a52q --list --group multiframe
```

Point the checker at the directory containing `vendor/` or `system/`. For example, the Pixel rear tuning file goes at `$HOME/android-pixel/vendor/lib64/camera/com.google.tuned.s5_imx363.bin`. The inputs must be regular files. Symlinks within the tree are rejected.

```sh
python3 proprietary/vendor.py sunfish "$HOME/android-pixel"
python3 proprietary/vendor.py a52q "$HOME/android-a52" --group 3a --group tuning
python3 proprietary/vendor.py a52q "$HOME/android-system" --group multiframe
```

The default is a read-only check of every group. Repeat `--group` to select a subset. A missing file or different digest produces a nonzero exit status. Check the build and file source before using another version. The A52 helpers depend on the precise layout of the matching camera libraries.

## Which files go together · 29 December 2026

| Device | Group | Files | Use |
| --- | --- | ---: | --- |
| Pixel 4a LTE (sunfish) | `firmware` | 1 | Image co-processor firmware |
| Pixel 4a LTE | `algorithms` | 9 | Reference libraries for exposure, white balance, focus and tone processing |
| Pixel 4a LTE | `rear` and `front` | 7 and 6 | IMX363 and IMX355 sensor modules and tuning |
| Galaxy A52 4G (SM-A525F, a52q) | `firmware` | 1 | Image co-processor firmware |
| Galaxy A52 4G | `3a` | 14 | Camera HAL, Qualcomm algorithms and supporting libraries |
| Galaxy A52 4G | `tuning` | 5 | Main, front, ultrawide, macro and depth tuning files |
| Galaxy A52 4G | `multiframe` | 5 | ArcSoft HDR and night libraries, registration and support |

Both firmware files are named `vendor/firmware/CAMERA_ICP.elf`. Their hashes differ. Never substitute one for the other.

The A52 firmware, 3A and tuning groups matched the vendor partition from the 21 September 2026 LineageOS 23.2 a52q build. The multi-frame files came from a separate A525FXXSCFYF1 system runtime. A second vendor image matched the firmware but differed on three 3A libraries and all five tuning files. A matching model name alone is insufficient.

## Stage a private copy and inspect tuning

Use a private working directory outside all Git checkouts. Each `--stage` destination must be new and its parent must exist. The tool copies only the checked files, preserves the Android layout, verifies the copies and sets directory access to 0700 and file access to 0600. It never installs or executes vendor software.

```sh
(
  set -eu
  umask 077
  work=$(mktemp -d)
  printf 'Private work directory is %s\n' "$work"
  python3 proprietary/vendor.py sunfish "$HOME/android-pixel" --group rear --group front --stage "$work/pixel"
  python3 proprietary/vendor.py a52q "$HOME/android-a52" --group tuning --stage "$work/a52"
  python3 proprietary/tuning.py imx363 "$work/pixel" --output "$work/rear.json"
  python3 proprietary/tuning.py imx355 "$work/pixel" --ipa-yaml --output "$work/front.yaml"
  python3 proprietary/tuning.py s5kgw1p "$work/a52" --output "$work/main.json"
)
```

[The tuning reader](tuning.py) decodes selected Qualcomm Chromatix records. Pixel sensors also support `--ipa-yaml` for partial libcamera IPA configuration blocks. Keep these outputs private. The reader needs no EEPROM or device identifiers.

## What was verified

All 48 files passed the local staging and digest checks. The readers reproduced 37 IMX363, 28 IMX355 and 16 S5KGW1P records from the earlier project tools, plus both Pixel YAML outputs. Run `python3 -B proprietary/test_vendor.py` for synthetic checks without vendor files.

Staging alone cannot turn these files into a working phone image. The [Pixel IPA](https://github.com/miromraz/libcamera/tree/main/sunfish/src/ipa/camss) runs native algorithms and still needs additional tables and per-module inputs. The [A52 services](../a52q/README.md) also require a compatible Android runtime, helpers, profiles and calibration. Public A52 lens writes remain disabled. No device was flashed or camera tested for this change.

Google describes the use and redistribution limits for its [Pixel driver binaries](https://developers.google.com/android/drivers). Check the applicable terms for each source. Never commit device files, calibration, decoded tables or captures. The readers are adapted from this project's MIT-licensed camera tools with AI assistance. Their license does not apply to vendor software.
