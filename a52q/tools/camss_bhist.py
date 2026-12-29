#!/usr/bin/env python3
"""Native LP64 QCIS capture for the experimental Titan170 metadata node.

No image processing or automatic controls. Keep the raw bins so measurements
of their population and units can be checked independently of this reader.
"""
import errno
import fcntl
import hashlib
import mmap
import struct
import time

import camcap as mc

META_CAPTURE = 13
PAYLOAD_SIZE = 4112
BG_REGIONS = 64 * 48
BG_SIZE = 48 + BG_REGIONS * 48
COMBINED_SIZE = PAYLOAD_SIZE + BG_SIZE
HDR_HIST_SIZE = 24 + 256 * 3 * 4
STOCK_SIZE = PAYLOAD_SIZE + 2 * BG_SIZE + HDR_HIST_SIZE
# titan170_tlbg appends tintless BG: 32x24 regions of 144x144, thresholds 0x3fff.
TL_BG_SIZE = 48 + 32 * 24 * 48
STOCK_TL_SIZE = STOCK_SIZE + TL_BG_SIZE
PAYLOAD_SIZES = (PAYLOAD_SIZE, COMBINED_SIZE, STOCK_SIZE, STOCK_TL_SIZE)


def pack_bg(bg):
    """Reconstruct the exact block, including measurement-domain metadata."""
    verified = bg.get('scale_verified', False)
    roi = bg.get('roi', [40, 36, 1920, 1056])
    grid = bg.get('grid', [64, 48])
    cell = bg.get('region_size', [roi[2] // grid[0], roi[3] // grid[1]])
    header = struct.pack('<HHIII14HHBB', bg.get('kind', 0x8001), 0, 48 + 48 * len(bg['regions']),
                         0 if verified else 1, bg['mbus_code'],
                         *roi[:2], *grid, *cell, *bg.get('low', [0] * 4),
                         *bg.get('high', [16383] * 4), 65535, 0,
                         14 if verified else 0)
    return header + b''.join(struct.pack('<4I4H4I4H', *region, *([0] * 8))
                             for region in bg['regions'])


def parse_bg(payload, *, profile=None):
    """Decode a BG block; the QCIS container selects its explicit profile.

    Standalone blocks may use any supported profile. Geometry describes the
    sample population, never independent evidence of the numeric tap/scale.
    """
    if profile not in (None, 'generic', 'stock', 'tintless'):
        raise ValueError('unknown Bayer grid profile')
    if len(payload) not in (BG_SIZE, TL_BG_SIZE):
        raise ValueError('wrong experimental Bayer grid size')
    values = struct.unpack_from('<HHIII14HHBB', payload)
    kind, flags, size, config_flags, mbus_code, *geometry = values
    sample_bits = geometry[-1]
    verified = (config_flags, sample_bits, mbus_code) == (0, 14, 0x300a)
    if not verified and (config_flags, sample_bits) != (1, 0):
        raise ValueError('unsupported Bayer grid measurement domain')
    legacy = [40, 36, 64, 48, 30, 22] + [0] * 4 + [16383] * 4 + [65535, 0, sample_bits]
    stock = [0, 0, 64, 48, 72, 72] + [0] * 4 + [16285 if kind == 0x8002 else 15423] * 4 + [65535, 0, 0]
    old_mode = kind == 0x8001 and geometry == legacy
    left, top, cols, rows, width, height = geometry[:6]
    # Bounds of the Bayer-even geometry helper (input dimensions <= 8191).
    # A block does not contain the complete input size: validate its domain,
    # not a guessed sensor mode reconstructed from the region dimensions.
    generic_mode = (kind == 0x8001 and mbus_code in (0x300a, 0x300f, 0x3007, 0x300e)
                    and (cols, rows) == (64, 48)
                    and all(value % 2 == 0 for value in (left, top, width, height))
                    and 0 <= left <= 62 and 0 <= top <= 46
                    and width >= 2 and height >= 2
                    and cols * width + 2 * left <= 8190
                    and rows * height + 2 * top <= 8190
                    and geometry[6:] == legacy[6:]
                    and (not verified or old_mode))
    tintless = [0, 0, 32, 24, 144, 144] + [0] * 4 + [16383] * 4 + [65535, 0, 0]
    stock_mode = kind in (0x8001, 0x8002) and geometry == stock and mbus_code == 0x300a and not verified
    tl_mode = kind == 0x8005 and geometry == tintless and mbus_code == 0x300a and not verified
    accepted = ((profile in (None, 'generic') and generic_mode and size == BG_SIZE)
                or (profile in (None, 'stock') and stock_mode and size == BG_SIZE)
                or (profile in (None, 'tintless') and tl_mode and size == TL_BG_SIZE))
    if (flags, size) != (0, len(payload)) or not accepted:
        raise ValueError('unsupported experimental Bayer grid configuration')
    regions = []
    max_count = geometry[4] * geometry[5] // 4
    for region in struct.iter_unpack('<4I4H4I4H', payload[48:]):
        if any(value >= 1 << 30 for value in region[:4]) or any(region[8:]):
            raise ValueError('invalid BG sum or unexpected saturation fields')
        if any(value > max_count for value in region[4:8]):
            raise ValueError('Bayer grid count exceeds the region population')
        regions.append(region[:8])
    return {'kind': kind, 'mbus_code': mbus_code, 'scale_verified': verified,
            'sample_bits': sample_bits,
            'roi': [*geometry[:2], geometry[2] * geometry[4], geometry[3] * geometry[5]],
            'grid': geometry[2:4], 'region_size': geometry[4:6],
            'low': geometry[6:10], 'high': geometry[10:14],
            'regions': regions, 'sha256': hashlib.sha256(payload).hexdigest()}


def parse_hdr_hist(payload):
    if len(payload) != HDR_HIST_SIZE:
        raise ValueError('wrong HDR-BHIST size')
    header = struct.unpack_from('<HHIII4H', payload)
    if header != (0x8003, 0, HDR_HIST_SIZE, 0xf48, 0x300a, 0, 0, 4624, 3468):
        raise ValueError('unsupported HDR-BHIST configuration')
    bins = list(struct.iter_unpack('<3I', payload[24:]))
    if any(value >= 1 << 25 for row in bins for value in row):
        raise ValueError('invalid HDR-BHIST count')
    return {'stats_cfg': header[3], 'mbus_code': header[4], 'roi': list(header[5:]),
            'channel_order': ['r', 'g', 'b'], 'bins': bins,
            'population': [sum(row[c] for row in bins) for c in range(3)],
            'sha256': hashlib.sha256(payload).hexdigest()}


def parse(payload):
    if len(payload) not in PAYLOAD_SIZES:
        raise ValueError(f"wrong QCIS payload size: {len(payload)}")
    stock = len(payload) in (STOCK_SIZE, STOCK_TL_SIZE)
    version, size, kind, flags, block_size = struct.unpack_from("<IIHHI", payload)
    if (version, size, kind, flags, block_size) != (1, len(payload) - 8, 0x8004 if stock else 1, 0, 4104):
        raise ValueError("unsupported QCIS histogram header")
    bins = struct.unpack_from("<1024I", payload, 16)
    result = {"bins": bins, "population": sum(bins),
              "histogram_mode": "stock-nonuniform" if stock else "uniform-y",
              "nonzero_bins": sum(value != 0 for value in bins),
              "sha256": hashlib.sha256(payload).hexdigest()}
    if len(payload) != PAYLOAD_SIZE:
        result['awbbg'] = parse_bg(payload[PAYLOAD_SIZE:COMBINED_SIZE],
                                   profile='stock' if stock else 'generic')
        if result['awbbg']['kind'] != 0x8001:
            raise ValueError('mixed QCIS statistics profiles')
    if stock:
        result['hdrbe'] = parse_bg(payload[COMBINED_SIZE:COMBINED_SIZE + BG_SIZE],
                                   profile='stock')
        if result['hdrbe']['kind'] != 0x8002:
            raise ValueError('missing HDR-BE block')
        result['hdrbhist'] = parse_hdr_hist(payload[COMBINED_SIZE + BG_SIZE:STOCK_SIZE])
    if len(payload) == STOCK_TL_SIZE:
        result['tlbg'] = parse_bg(payload[STOCK_SIZE:], profile='tintless')
        if result['tlbg']['kind'] != 0x8005:
            raise ValueError('missing tintless BG block')
    return result


class HistogramCapture:
    def __init__(self, fd, resources, buffers=4, decode=True):
        self.fd = fd
        self.decode = decode
        self.frames = []
        fmt = bytearray(208)
        struct.pack_into("<I", fmt, 0, META_CAPTURE)
        fcntl.ioctl(fd, mc.VIDIOC_G_FMT, fmt, True)
        fourcc, self.payload_size = struct.unpack_from('<II', fmt, 8)
        if fourcc != int.from_bytes(b'QCIS', 'little') or self.payload_size not in PAYLOAD_SIZES:
            raise RuntimeError("metadata node does not advertise BHIST QCIS")
        req = bytearray(struct.pack("<5I", buffers, META_CAPTURE, 1, 0, 0))
        fcntl.ioctl(fd, mc.IOWR(mc.V, 8, len(req)), req, True)
        granted, = struct.unpack_from("<I", req)
        if not 1 <= granted <= 32:
            raise RuntimeError(f"invalid metadata allocation count {granted}")
        self.maps = []
        for index in range(granted):
            data = self.buffer(mc.VIDIOC_QUERYBUF, index)
            offset, = struct.unpack_from("<I", data, 64)
            length, = struct.unpack_from("<I", data, 72)
            if length < self.payload_size:
                raise RuntimeError("metadata allocation too small")
            mapping = mmap.mmap(fd, length, mmap.MAP_SHARED, mmap.PROT_READ,
                                offset=offset)
            resources.callback(mapping.close)
            self.maps.append(mapping)
            self.buffer(mc.VIDIOC_QBUF, index)
        fcntl.ioctl(fd, mc.VIDIOC_STREAMON, struct.pack("<I", META_CAPTURE))
        resources.callback(fcntl.ioctl, fd, mc.VIDIOC_STREAMOFF,
                           struct.pack("<I", META_CAPTURE))

    def buffer(self, command, index=0):
        data = bytearray(88)
        struct.pack_into("<II", data, 0, index, META_CAPTURE)
        struct.pack_into("<I", data, 60, 1)
        fcntl.ioctl(self.fd, command, data, True)
        return data

    def restart(self):
        """Exercise metadata STREAMOFF while the image producer keeps running."""
        self.drain()
        fcntl.ioctl(self.fd, mc.VIDIOC_STREAMOFF, struct.pack("<I", META_CAPTURE))
        time.sleep(0.2)
        for index in range(len(self.maps)):
            self.buffer(mc.VIDIOC_QBUF, index)
        fcntl.ioctl(self.fd, mc.VIDIOC_STREAMON, struct.pack("<I", META_CAPTURE))

    def drain(self, limit=4):
        # Keep the image/parameter event loop runnable even when metadata is
        # continuously ready. Full-mode grids cost much more to decode than
        # the original histogram, so "until EAGAIN" can starve image requeue.
        if type(limit) is not int or not 1 <= limit <= 32:
            raise ValueError('invalid statistics drain limit')
        for _ in range(limit):
            try:
                data = self.buffer(mc.VIDIOC_DQBUF)
            except OSError as error:
                if error.errno == errno.EAGAIN:
                    return
                raise
            index, _, used, flags = struct.unpack_from("<4I", data)
            sequence, = struct.unpack_from("<I", data, 56)
            seconds, useconds = struct.unpack_from("<qq", data, 24)
            if index >= len(self.maps) or flags & 0x40 or used != self.payload_size:
                raise RuntimeError("invalid/error metadata buffer")
            payload = self.maps[index][:used]
            frame = parse(payload) if getattr(self, 'decode', True) else {
                '_qcis': payload, 'sha256': hashlib.sha256(payload).hexdigest()}
            frame.update(sequence=sequence, timestamp_us=seconds * 1000000 + useconds)
            if not 0 <= useconds < 1000000 or frame["timestamp_us"] <= 0:
                raise RuntimeError("invalid metadata timestamp")
            if self.frames and (
                not 0 < (sequence - self.frames[-1]["sequence"]) % 2**32 < 2**31
                or frame["timestamp_us"] <= self.frames[-1]["timestamp_us"]
            ):
                raise RuntimeError("non-increasing metadata frame identity")
            self.frames.append(frame)
            self.buffer(mc.VIDIOC_QBUF, index)
