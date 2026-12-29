# Credits and licensing

The camera changes, tests and preparation of the public sources involved AI assistance. This export preserves source notices and keeps private Git history out of the distribution.

* [GNOME Snapshot](https://gitlab.gnome.org/GNOME/snapshot) and Aperture are GPL-3.0-or-later. The Snapshot series targets 50.0.
* [PipeWire](https://gitlab.freedesktop.org/pipewire/pipewire) provides the SPA and GStreamer components in the 1.6.12 series. See [the PipeWire MIT notice](LICENSES/PipeWire-MIT.txt). Patch 0001 follows PipeWire merge request 3271. Daniel Scally wrote the negotiation wait in 0004. Viorel Cernateanu wrote the caps reuse change in [0005](https://github.com/PipeWire/pipewire/commit/97699d707df374773fe5d6e32ea7362ef8dcf51b). Barnabás Pőcze wrote the upstream changes in [0009](https://github.com/PipeWire/pipewire/commit/04e612fffabe86518236cf921aafad4c396335aa) and [0010](https://github.com/PipeWire/pipewire/commit/1bfa3a9a4b6d288f241405b26f7b2231b4a3ece9).
* The V4L2 buffer pool change targets [GStreamer Good Plug-ins](https://gstreamer.freedesktop.org/). The IMU client documents the libssc and libqmi protocol references in [ssc.hpp](sunfish/camera-video/ssc.hpp).
* Pixel sources have per-file SPDX notices. [License texts](LICENSES) accompany the source. Some standalone integration and portrait files have no explicit license notice. No additional reuse permission is asserted for those files. Check the applicable terms before redistributing them.

The patch files contain source diffs. The public commit history represents the export and does not establish original authorship.
