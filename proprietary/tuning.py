#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Decode selected local Chromatix records for offline analysis.

Adapted from the A52 S5KGW1P and Pixel 4a tuning readers. Only the pinned
sensor files are accepted. No device calibration is needed or read.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import struct

from vendor import manifest_for, private_path, regular_file

CHANNELS = ('r', 'gr', 'gb', 'b')
SENSORS = {
    'imx363': ('sunfish', 'rear', 'vendor/lib64/camera/com.google.tuned.s5_imx363.bin'),
    'imx355': ('sunfish', 'front', 'vendor/lib64/camera/com.google.tuned.s5_imx355.bin'),
    's5kgw1p': ('a52q', 'tuning', 'vendor/lib/camera/com.samsung.tuned.lsi_s5kgw1p.bin'),
}


class Invalid(ValueError):
    pass


def require(ok, message):
    if not ok:
        raise Invalid(message)


class Blob:
    """Read V1.3.2 and V1.4.0 references at known schema offsets.

    Never discovers references by interpreting arbitrary adjacent scalar values.
    Empty child symbols are legal but cannot satisfy a nonempty array reference.
    """
    def __init__(self, data, version):
        self.data = data
        require(len(data) >= 232, 'truncated header')
        require(data[:21] == b'QTI Chromatix Header\0', 'wrong magic')
        require(data[40:63] == b'Parameter Parser ' + version, 'unsupported parser version')
        declared, = struct.unpack_from('<I', data, 28)
        require(declared == len(data), 'declared file size mismatch')
        sections = [struct.unpack_from('<QQQ', data, 160 + 24*i) for i in range(3)]
        require([s[0] for s in sections] == [0, 1, 2], 'unexpected section types')
        end = 232
        for _, off, size in sections:
            require(off >= end and size <= len(data)-off, 'overlapping/out-of-file section')
            end = off + size
        require(end == len(data), 'unaccounted trailing bytes')
        _, symbols, length = sections[0]
        require(length % 72 == 0 and length//72 <= 100000, 'invalid symbol table size')
        _, self.pool, self.pool_size = sections[1]
        self.entries, self.tops = {}, {}
        for i in range(length//72):
            off = symbols + 72*i
            eid, = struct.unpack_from('<Q', data, off)
            rawname = data[off+8:off+48]
            require(b'\0' in rawname, 'unterminated symbol name')
            try:
                name = rawname.split(b'\0', 1)[0].decode('ascii')
            except UnicodeError as exc:
                raise Invalid('non-ASCII symbol name') from exc
            mode, reserved, rel, size = struct.unpack_from('<iIQQ', data, off+48)
            require(eid not in self.entries, 'duplicate symbol ID')
            require(reserved == 0 and mode >= -1, 'invalid symbol mode/reserved')
            require(rel <= self.pool_size and size <= self.pool_size-rel, 'symbol outside pool')
            self.entries[eid] = (name, mode, rel, size)
            if mode != -1:
                key = (name, mode)
                require(key not in self.tops, 'duplicate module/mode')
                self.tops[key] = eid
        _, tree_off, tree_size = sections[2]
        require(tree_size % 24 == 0, 'invalid tuning tree size')
        self.tree = {}
        for i in range(tree_size//24):
            eid, kind, value, parent = struct.unpack_from('<QIIQ', data, tree_off+24*i)
            require(eid not in self.tree, 'duplicate tuning node')
            self.tree[eid] = (kind, value, parent)
        for eid, (_, _, parent) in self.tree.items():
            require(parent in self.tree, 'missing tuning parent')
            self.mode_path(eid)
        for _, mode in self.tops:
            require(mode in self.tree, 'module has missing tuning mode')

    def mode_path(self, eid):
        seen, result = set(), []
        while True:
            require(eid in self.tree and eid not in seen, 'cyclic/missing tuning node')
            seen.add(eid)
            kind, value, parent = self.tree[eid]
            result.append(dict(node=eid, type_code=kind, value_code=value))
            if eid == parent:
                require(eid == 0, 'nonroot tuning self-cycle')
                return list(reversed(result))
            eid = parent
            require(len(seen) <= 64, 'tuning path too deep')

    def top(self, name, mode):
        require((name, mode) in self.tops, 'missing module '+name)
        _, _, off, size = self.entries[self.tops[name, mode]]
        return off, size

    def unpack(self, node, relative, fmt):
        off, size = node
        amount = struct.calcsize(fmt)
        require(relative >= 0 and relative+amount <= size, 'field outside record')
        return struct.unpack_from(fmt, self.data, self.pool+off+relative)

    def u(self, node, slot):
        return self.unpack(node, slot*8, '<Q')[0]

    def f(self, node, slot):
        value, pad = self.unpack(node, slot*8, '<fI')
        require(pad == 0 and math.isfinite(value), 'invalid float slot')
        return value

    def floats(self, node, relative, count):
        require(0 < count <= 1024, 'float array size limit')
        values = list(self.unpack(node, relative, '<%df' % count))
        require(all(math.isfinite(v) for v in values), 'nonfinite table value')
        return values

    def ref(self, node, slot, expected, expected_size=None):
        count, eid = self.unpack(node, slot*8, '<QQ')
        require(0 < count <= 1024 and eid in self.entries, 'invalid reference count/ID')
        name, mode, off, size = self.entries[eid]
        require(mode == -1 and name == expected, 'reference has wrong symbol type')
        require(size > 0 and size % count == 0, 'invalid reference array size')
        stride = size//count
        if expected_size is not None:
            require(stride == expected_size, 'unexpected '+expected+' record size')
        return [(off+i*stride, stride) for i in range(count)]


def interval(blob, node, start=0):
    lo, hi = blob.f(node, start), blob.f(node, start+1)
    require(lo <= hi, 'reversed trigger interval')
    return [lo, hi]


def mesh(blob, node):
    require(node[1] == 3568, 'wrong mesh record size')
    out = dict(cct=interval(blob, node), channels={})
    for i, channel in enumerate(CHANNELS):
        values = blob.floats(node, 16+888*i, 221)
        require(all(0 < v <= 65535 for v in values), 'invalid mesh gain')
        out['channels'][channel] = values
    return out


def regions(blob, module, mode, stem, top_slot, lens=False):
    """Extract all branches, retaining triggers; no assumed live selection."""
    root = blob.top(module, mode)
    require(root[1] == (160 if lens else 144 if stem.startswith('cc') else 136),
            'unexpected module record size')
    roots = [(root, {})]
    if lens:
        roots = [(n, dict(lens_position=interval(blob, n))) for n in
                 blob.ref(root, top_slot, 'mod_'+stem+'_lens_position_data', 32)]
        top_slot = 2
    out = []
    for start, context in roots:
        drc_name = ('mod_line-ization33_drc_gain_data' if stem == 'linearization33'
                    else 'mod_'+stem+'_drc_gain_data')
        for drc in blob.ref(start, top_slot, drc_name, 32):
            for hdr in blob.ref(drc, 2, 'mod_'+stem+'_hdr_aec_data', 64):
                for led in blob.ref(hdr, 6, 'mod_'+stem+'_led_idx_data', 24):
                    for aec in blob.ref(led, 1, 'mod_'+stem+'_aec_data', 48):
                        selection = dict(context, drc_gain=interval(blob, drc),
                                         hdr_triggers=[interval(blob, hdr, i) for i in (0,2,4)],
                                         led_index=blob.u(led, 0),
                                         lux_index=interval(blob, aec),
                                         aec_gain=interval(blob, aec, 2))
                        leaves = blob.ref(aec, 4, 'mod_'+stem+'_cct_data')
                        out.append((selection, leaves))
    return root, out


def extract_a52q(blob):
    output = {}
    for module, mode in sorted(blob.tops):
        if module not in ('lsc34_ife','lsc34_bps','cc12_ife','cc13_ife','cc13_ipe',
                          'gamma16_ife','gamma15_ipe','bls12_ife','linearization33_ife'):
            continue
        stem = module.rsplit('_', 1)[0]
        is_lsc = stem == 'lsc34'
        root, all_regions = regions(blob, module, mode, stem,
                                    16 if is_lsc or stem.startswith('cc') else 15,
                                    lens=is_lsc)
        data = dict(enable_raw=blob.u(root, 0), mode_path=blob.mode_path(mode),
                    control_slots_raw=[blob.u(root,i) for i in range(6,13)], regions=[])
        control_slot = 12 if is_lsc else 11
        exp_control = blob.u(root, control_slot)
        require(exp_control in (0, 1), "unknown AEC control")
        data["aec_exp_control"] = ("lux_index", "real_gain")[exp_control]
        data["hdr_control_raw"] = blob.u(root, control_slot+1)
        if stem.startswith("cc"):
            data["reserve_q_factor"] = blob.u(root,15)
        for selection, leaves in all_regions:
            tables = []
            for leaf in leaves:
                if is_lsc:
                    value = mesh(blob, leaf)
                elif stem.startswith('cc'):
                    require(leaf[1] == 72, 'unexpected CCM record size')
                    value = dict(cct=interval(blob,leaf),
                                 rgb_row_major=blob.floats(leaf,16,9),
                                 offsets_rgb=blob.floats(leaf,56,3))
                elif stem == 'bls12':
                    require(leaf[1] == 56, 'unexpected BLS record size')
                    value = dict(cct=interval(blob,leaf), offset=blob.f(leaf,2),
                                 thresholds_raw=[blob.f(leaf,i) for i in range(3,7)])
                elif stem == 'linearization33':
                    require(leaf[1] == 304, 'unexpected linearization record size')
                    value = dict(cct=interval(blob,leaf), channels={
                        channel: dict(knee=blob.floats(leaf,16+i*72,8),
                                      base=blob.floats(leaf,48+i*72,9))
                        for i, channel in enumerate(CHANNELS)})
                else:
                    require(leaf[1] == 32, 'unexpected gamma CCT record size')
                    value = dict(cct=interval(blob,leaf), channels=[])
                    count = 257 if stem == 'gamma15' else 65
                    stride = 1040 if stem == 'gamma15' else 272
                    for channel in blob.ref(leaf,2,'mod_'+stem+'_channel_data',stride):
                        table = blob.floats(channel,8,count)
                        code = blob.u(channel,0)
                        require(code in (0,1,2), "unknown gamma channel code")
                        item = dict(channel_code=code, channel=("g","b","r")[code])
                        item['table_'+str(count)] = table
                        if stem == 'gamma16':
                            item['packed_u32'] = pack_gamma(table)
                        value["channels"].append(item)
                tables.append(value)
            data['regions'].append(dict(selection=selection,tables=tables))
        if is_lsc:
            data['golden'] = [mesh(blob,n) for n in
                              blob.ref(root,18,'mod_lsc34_golden_cct_data',3568)]
        output[module+':'+str(mode)] = data
    # Historical 3.4 data is retained for comparison, not treated as the 3.3
    # Titan170 recipe. REA identifies IFELinearization33 in the pinned HAL;
    # its complete branches are extracted above. The slope formats differ.
    root = blob.top('linearization34_ife',2)
    drc = blob.ref(root,15,'mod_line-ization34_drc_gain_data',32)[0]
    hdr = blob.ref(drc,2,'mod_linearization34_hdr_aec_data',64)[0]
    led = blob.ref(hdr,6,'mod_linearization34_led_idx_data',24)[0]
    aec = blob.ref(led,1,'mod_linearization34_aec_data',48)[0]
    leaf, = blob.ref(aec,4,'mod_linearization34_cct_data',304)
    output['linearization34_ife:2'] = dict(enable_raw=blob.u(root,0),
        cct=interval(blob,leaf), planes_in_serialized_order=[
            dict(knee=blob.floats(leaf,16+i*72,8), base=blob.floats(leaf,48+i*72,9))
            for i in range(4)])
    return output


def pack_gamma(table):
    require(len(table) == 65 and all(math.isfinite(v) and 0 <= v <= 1024 for v in table),
            'invalid gamma table')
    rounded = [min(1023 if i<64 else 1024, int(math.floor(v+0.5))) for i,v in enumerate(table)]
    deltas = [b-a for a,b in zip(rounded,rounded[1:])]
    require(all(-512 <= d <= 511 for d in deltas), 'gamma delta overflow')
    return [a | ((d & 1023)<<10) for a,d in zip(rounded,deltas)]


# module: (root bytes, region reference slot, chain with LED/CCT levels)
IQ_MODULES = {'gamma16_ife': (136, 15, True), 'gamma15_ipe': (136, 15, True),
              'linearization33_ife': (136, 15, True), 'bls12_ife': (136, 15, True),
              'pedestal13_ife': (136, 15, True), 'demosaic36_ife': (104, 11, False),
              'demosaic37_ife': (104, 11, False), 'bpcbcc50_ife': (160, 18, False),
              'abf34_ife': (200, 23, False), 'gtm10_ife': (120, 13, False)}


def iq_leaf(blob, stem, node):
    """Decode one serialized table; layouts are checked by record size."""
    if stem in ('gamma16', 'gamma15'):
        count, stride = (65, 272) if stem == 'gamma16' else (257, 1040)
        require(node[1] == 32, 'unexpected gamma CCT record size')
        channels = []
        for ch in blob.ref(node, 2, 'mod_' + stem + '_channel_data', stride):
            code = blob.u(ch, 0)
            require(code <= 3, 'unknown gamma channel code')
            table = blob.floats(ch, 8, count)
            require(all(0 <= v <= 1024 for v in table), 'invalid gamma table')
            channels.append(dict(channel_code=code, table=table))
        return dict(cct=interval(blob, node), channels=channels)
    if stem == 'linearization33':
        require(node[1] == 304, 'unexpected linearization record size')
        curves = {}
        for i, channel in enumerate(CHANNELS):
            knee, base = blob.floats(node, 16+72*i, 8), blob.floats(node, 48+72*i, 9)
            require(all(0 <= v <= 16383 for v in knee + base), 'invalid linearization curve')
            require(knee == sorted(knee), 'decreasing linearization knees')
            curves[channel] = dict(knee=knee, base=base)
        return dict(cct=interval(blob, node), channels=curves)
    if stem == 'bls12':
        require(node[1] == 56, 'unexpected BLS record size')
        return dict(cct=interval(blob, node), offset=blob.f(node, 2),
                    thresholds_raw=[blob.f(node, i) for i in range(3, 7)])
    if stem == 'pedestal13':
        require(node[1] == 2096, 'unexpected pedestal record size')
        return dict(cct=interval(blob, node), values=blob.floats(node, 16, 520))
    if stem in ('demosaic36', 'demosaic37', 'bpcbcc50'):
        require(node[1] == 96, 'unexpected ' + stem + ' record size')
        return dict(values=[blob.f(node, i) for i in range(4, 12)])
    if stem == 'abf34':
        # The 99-float region in the A52 ABF34 reader order (same module version).
        require(node[1] == 472, 'unexpected ABF record size')
        f = lambda slot: blob.f(node, slot)
        region = ([f(i) for i in range(4, 11)] + blob.floats(node, 88, 65) +
                  blob.floats(node, 352, 6) + blob.floats(node, 376, 4) + [f(49), f(50)] +
                  blob.floats(node, 408, 2) + blob.floats(node, 416, 2) +
                  blob.floats(node, 424, 10) + [f(58)])
        return dict(region=region)
    require(stem == 'gtm10' and node[1] == 496, 'unexpected GTM record size')
    return dict(scalars=[blob.f(node, i) for i in range(4, 19)],
                curve=blob.floats(node, 152, 65),
                tail=[blob.f(node, i) for i in range(52, 62)])


def iq_regions(blob, module, mode):
    size, slot, cct = IQ_MODULES[module]
    root = blob.top(module, mode)
    require(root[1] == size, 'unexpected module record size')
    stem = module.rsplit('_', 1)[0]
    drc_name = ('mod_line-ization33_drc_gain_data' if stem == 'linearization33'
                else 'mod_' + stem + '_drc_gain_data')
    out = []
    for drc in blob.ref(root, slot, drc_name, 32):
        for hdr in blob.ref(drc, 2, 'mod_' + stem + '_hdr_aec_data', 64):
            branch = dict(drc_gain=interval(blob, drc),
                          hdr_triggers=[interval(blob, hdr, i) for i in (0, 2, 4)])
            if not cct:
                for aec in blob.ref(hdr, 6, 'mod_' + stem + '_aec_data'):
                    out.append(dict(selection=dict(branch, lux_index=interval(blob, aec),
                                                   aec_gain=interval(blob, aec, 2)),
                                    tables=[iq_leaf(blob, stem, aec)]))
                continue
            for led in blob.ref(hdr, 6, 'mod_' + stem + '_led_idx_data', 24):
                for aec in blob.ref(led, 1, 'mod_' + stem + '_aec_data', 48):
                    out.append(dict(selection=dict(branch, led_index=blob.u(led, 0),
                                                   lux_index=interval(blob, aec),
                                                   aec_gain=interval(blob, aec, 2)),
                                    tables=[iq_leaf(blob, stem, leaf) for leaf in
                                            blob.ref(aec, 4, 'mod_' + stem + '_cct_data')]))
    return root, out


def extract_iq(blob):
    output = {}
    for module, mode in sorted(blob.tops):
        if module not in IQ_MODULES:
            continue
        root, regions = iq_regions(blob, module, mode)
        size, slot, _ = IQ_MODULES[module]
        first = 5 if module == 'abf34_ife' else 4
        # Raw root slots up to the region reference; the enable is slot 0.
        data = dict(enable_raw=blob.u(root, 0), mode_path=blob.mode_path(mode),
                    control_slots_raw=[blob.u(root, i) for i in range(first + 2, slot)],
                    regions=regions)
        if module == 'abf34_ife':
            data['enable2_raw'] = blob.u(root, 1)
            data['radial_anchors'] = blob.floats(root, 160, 5)
        output[module + ':' + str(mode)] = data
    root = blob.top('demux13_ife', 2)
    require(root[1] == 80, 'unexpected demux record size')
    output['demux13_ife:2'] = dict(enable_raw=blob.u(root, 0),
                                   reserve_gains=[blob.f(root, i) for i in range(6, 10)])
    for module, mode in sorted(blob.tops):
        if module == 'Metering':
            root = blob.top(module, mode)
            require(root[1] == 2792 and blob.u(root, 8) == 2, 'unexpected metering layout')
            zones = [dict(lux_index=interval(blob, z), luma_target=blob.f(z, 2))
                     for z in blob.ref(root, 278, 'luxLumaTargetZone', 24)]
            require(all(0 < z['luma_target'] <= 255 for z in zones), 'invalid luma target')
            output[module + ':' + str(mode)] = dict(
                luma_weights_rgb=blob.floats(root, 72, 3), lux_luma_target_zones=zones,
                weight_tables_16x16=[blob.floats(root, off, 256) for off in (112, 1136)])
        elif module == 'refPtV1':
            root = blob.top(module, mode)
            require(root[1] == 288, 'unexpected AWB reference point layout')
            output[module + ':' + str(mode)] = dict(
                header_raw=[blob.u(root, i) for i in range(6)],
                points=[[blob.f(root, i), blob.f(root, i + 1)] for i in range(6, 26, 2)])
    return output


def rounded(value, high):
    return min(high, max(0, math.floor(value + .5)))


def non_flash(entry):
    """The one non-flash DRC/HDR branch; other topologies are rejected."""
    rows = [r for r in entry['regions'] if r['selection'].get('led_index', 0) == 0]
    topology = {(tuple(r['selection']['drc_gain']),
                 tuple(map(tuple, r['selection']['hdr_triggers']))) for r in rows}
    require(rows and len(topology) == 1, 'needs explicit DRC/HDR branch selection')
    return rows


def abf_fields(region, black):
    """A52 ABF34 register arithmetic (linux-a52q tools/camss_stock_abf.py),
    as camss_params_abf fields. Unity radial gains and the default radial
    anchors only; anything else is rejected."""
    r = region
    require(r[88:98] == [1.0] * 10, 'ABF radial gains are not unity')
    noise = [min(511, math.floor((8192. / (min(511., v) * r[98]) if v * r[98] else 8192.) + .5))
             for v in r[7:72]]
    low = rounded(r[82], 1023)
    high = r[82] + 1. if r[83] == r[82] else r[83]
    gap = rounded(high - r[82], 1023)
    preserve = rounded(r[84] * 256., 256)
    delta = rounded(r[86] * 256., 256) - preserve
    shift = next((s for s in range(10, -1, -1) if -256 <= int((delta << s) / gap) <= 256), 0)
    quotient = (delta << shift) / gap
    slope = max(-256, min(256, math.floor(quotient + .5) if quotient >= 0
                          else math.ceil(quotient - .5)))
    return dict(black=min(4095, black), bpcOffset=rounded(r[4], 4095), noiseAnchor=low,
                noiseGap=gap, lo=preserve, noiseSlope=[slope, slope], noiseShift=[shift, shift],
                fmax=rounded(r[0], 63), fmin=rounded(r[1], 63), maxShift=rounded(r[3], 14),
                minShift=rounded(r[2], 14), pixelMatch=[rounded(r[6], 4), rounded(r[5], 4)],
                distance=[int(min((4, 2, 1)[i % 3], max(1 if i % 3 == 0 else 0, r[72 + i])))
                          for i in range(6)],
                curveOffset=[rounded(v, 64) for v in r[78:82]], levels=noise)


def abf_radial(anchors):
    require([round(v, 6) for v in anchors] == [0, .4, .6, .8, 1], 'non-default ABF radial anchors')
    points = [int(struct.unpack('<f', struct.pack('<f', v * v))[0] * 4095.) for v in anchors]
    slopes, shifts = [], []
    for start, end in zip(points, points[1:]):
        gap = min(4095, max(1, end - start))
        shift = int((math.log(gap) + math.log(255.)) / math.log(2.))
        slopes.append(min(255, (1 << shift) // gap))
        shifts.append(min(15, shift))
    return points[:4], slopes * 2, shifts * 2


def ipa_yaml(result):
    """Derived libcamera camss IPA tuning blocks (numbers only, no tables of the blob)."""
    t, sensor = result['tuning'], result['sensor']
    lines = ['# %s settings derived from com.google.tuned.s5_%s.bin (sha256 %s).'
             % (sensor, sensor, result['input']['sha256'])]
    zones = t['Metering:5']['lux_luma_target_zones']
    lines += ['# Agc: Metering:5 luxLumaTargetZone %s (8-bit luma targets by lux index).'
              % ', '.join('%g-%g: %g' % (*z['lux_index'], z['luma_target']) for z in zones),
              '# The IPA has no lux index: the indoor zone, as the Ccm region (lux index 133-370).',
              '  relativeLuminanceTarget: %.4f  # %g/255'
              % (zones[1]['luma_target'] / 255, zones[1]['luma_target'])]
    bls = non_flash(t['bls12_ife:2'])
    offsets = {tb['offset'] for r in bls for tb in r['tables']}
    thresholds = {v for r in bls for tb in r['tables'] for v in tb['thresholds_raw']}
    require(len(offsets) == 1 and thresholds == {0.0}, 'BLS varies; needs gain regions')
    offset = rounded(offsets.pop(), 16383)
    scale = int(16384. / (16384 - offset) * 2048)
    lines += ['# Bls: bls12_ife:2, offset %d in every gain region, thresholds 0; CamX scale' % offset,
              '# trunc(2048 * 16384 / (16384 - offset)).',
              '  - Bls:', '      offset: %d' % offset, '      scale: %d' % scale]
    lin = non_flash(t['linearization33_ife:2'])
    require(all(len(r['tables']) == 1 for r in lin), 'linearization varies with CCT')
    reserve = t['demux13_ife:2']['reserve_gains']
    gains = set()
    lines += ['# Linearization: linearization33_ife:2, per channel R, Gr, Gb, B (8 knees + 9',
              '# bases each), one set per stock real-gain region; the IPA blends in the gaps.',
              '  - Linearization:', '      regions:']
    for r in lin:
        curves = r['tables'][0]['channels']
        flat = [v for c in CHANNELS for v in curves[c]['knee'] + curves[c]['base']]
        lines += ['        - gain: [ %g, %g ]' % tuple(r['selection']['aec_gain']),
                  '          values: [ %s ]' % ', '.join('%g' % v for v in flat)]
        for c, g in zip(CHANNELS, reserve):
            gains.add(rounded(1024 * 16383. / (16383 - curves[c]['knee'][0]) * g, 32767))
    require(len(gains) == 1, 'demux gains differ per channel or region')
    lines += ['# Demux: demux13_ife:2 reserve gains %s x the linearization stretch' % reserve,
              '# 16383 / (16383 - knee 0), Q10; black is the BLS offset.',
              '  - Demux:', '      gain: %d' % gains.pop(), '      black: %d' % offset]
    bpc = non_flash(t['bpcbcc50_ife:2'])
    lines += ['# Bpc: bpcbcc50_ife:2 by real gain: hot/cold/same-channel disables, fmax, fmin,',
              '# BPC and BCC offsets, threshold. Black is the BLS offset.',
              '  - Bpc:', '      black: %d' % offset, '      regions:']
    for r in bpc:
        v = r['tables'][0]['values']
        lines += ['        - gain: [ %g, %g ]' % tuple(r['selection']['aec_gain']),
                  '          values: [ %s ]' % ', '.join('%g' % x for x in v)]
    abf = t['abf34_ife:2']
    abf_rows = non_flash(abf)
    try:
        require(abf['enable2_raw'] == 0, 'ABF second enable set')
        anchor, slope, shift = abf_radial(abf['radial_anchors'])
        fields = [abf_fields(r['tables'][0]['region'], offset) for r in abf_rows]
    except Invalid as exc:
        lines += ['# Abf: not generated (%s).' % exc]
    else:
        per_region = ('lo', 'levels', 'noiseSlope', 'noiseShift', 'maxShift', 'minShift')
        common = {k: v for k, v in fields[0].items() if k not in per_region}
        require(all({k: f[k] for k in common} == common for f in fields),
                'ABF template fields vary between regions')
        lines += ['# Abf: abf34_ife:2, A52 ABF34 register arithmetic (same module version),',
                  '# unity radial gains, default radial anchors, one noise table per real-gain',
                  '# region start.', '  - Abf:',
                  '      radialAnchor: [ %s ]' % ', '.join(map(str, anchor)),
                  '      radialBase: [ %s ]' % ', '.join(['255'] * 8),
                  '      radialSlope: [ %s ]' % ', '.join(map(str, slope)),
                  '      radialShift: [ %s ]' % ', '.join(map(str, shift))]
        for key in ('black', 'bpcOffset', 'noiseAnchor', 'noiseGap', 'noiseSlope', 'noiseShift',
                    'curveOffset', 'pixelMatch', 'distance', 'fmax', 'fmin', 'maxShift', 'minShift'):
            value = fields[0][key]
            text = '[ %s ]' % ', '.join(map(str, value)) if isinstance(value, list) else str(value)
            lines.append('      %s: %s' % (key, text))
        lines += ['      crossPlane: 1', '      singleBpc: 0', '      noise:']
        for r, f in zip(abf_rows, fields):
            lines += ['        - gain: %g' % r['selection']['aec_gain'][0],
                      '          lo: %d' % f['lo'],
                      '          noiseSlope: [ %d, %d ]' % tuple(f['noiseSlope']),
                      '          noiseShift: [ %d, %d ]' % tuple(f['noiseShift']),
                      '          maxShift: %d' % f['maxShift'], '          minShift: %d' % f['minShift'],
                      '          levels: [ %s ]' % ', '.join(map(str, f['levels']))]
    gamma = non_flash(t['gamma15_ipe:3'])
    table = gamma[0]['tables'][0]['channels']
    require(len(table) == 1 and len(gamma[0]['tables']) == 1, 'gamma varies by channel or CCT')
    curve = [min(1023, rounded(v, 1024)) for v in table[0]['table'][::4]]
    lines += ['# Gamma: gamma15_ipe:3 region lux index %g-%g (one curve for all channels and CCTs),'
              % tuple(gamma[0]['selection']['lux_index']),
              '# every fourth of its 257 knots.', '  - Gamma:',
              '      curve: [ %s ]' % ', '.join(map(str, curve))]
    return '\n'.join(lines) + '\n'


def decode(sensor, root):
    device, group, name = SENSORS[sensor]
    expected = manifest_for(device)[group][name]
    with regular_file(root.resolve(strict=True), Path(name)).open('rb') as stream:
        data = stream.read(16 * 1024 * 1024 + 1)
    require(hashlib.sha256(data).hexdigest() == expected, 'Unexpected sensor file SHA-256')
    if device == 'a52q':
        modules = extract_a52q(Blob(data, b'V1.4.0'))
    else:
        modules = extract_iq(Blob(data, b'V1.3.2'))
    return dict(sensor=sensor, input=dict(bytes=len(data), sha256=expected),
                hardware_ready=False, calibration_applied=False, tuning=modules)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sensor', choices=SENSORS)
    parser.add_argument('root', type=Path, help='verified tree containing vendor/')
    parser.add_argument('--output', type=Path, required=True, help='new private file outside Git')
    parser.add_argument('--ipa-yaml', action='store_true', help='Pixel only, emit IPA blocks instead of JSON')
    args = parser.parse_args()
    if args.ipa_yaml and args.sensor == 's5kgw1p':
        parser.error('IPA blocks are only available for the Pixel sensors')
    try:
        path = private_path(args.output)
        result = decode(args.sensor, args.root)
        text = ipa_yaml(result) if args.ipa_yaml else json.dumps(result, allow_nan=False, indent=2) + '\n'
        fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        with os.fdopen(fd, 'w', encoding='utf-8') as output:
            output.write(text)
    except ValueError as error:
        parser.error(str(error))
    except OSError as error:
        parser.error(f'Cannot process the local files ({error.strerror})')
    print(f'Wrote private {args.sensor} tuning data')


if __name__ == '__main__':
    main()
