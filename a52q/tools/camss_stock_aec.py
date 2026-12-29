"""Resident original AEC transport and full-mode hardware statistics adapter.

Request/control history is explicit. The caller supplies the observed startup
and per-request SetParam records; this module invents no automatic policy and
writes no sensor controls. QCIS data are transferred without rescaling.
"""
import math
import re
import struct

from camss_stock_transport import StockAlgorithmSession


def record(kind, argument, payload=b''):
    return struct.pack('<3I', kind, argument, len(payload)) + payload


def encode_statistics(frame, request_id):
    if type(request_id) is not int or not 1 <= request_id <= 0xffffffffffffffff:
        raise ValueError('invalid AEC request identity')
    if frame is None:
        return record(2, 0, struct.pack('<Q3I', request_id, 1, 5, 0))
    if not isinstance(frame, dict):
        raise ValueError('invalid AEC statistics frame')
    bg = frame.get('hdrbe', {})
    hist = frame.get('hdrbhist', {})
    if not isinstance(bg, dict) or not isinstance(hist, dict):
        raise ValueError('missing AEC statistics blocks')
    # This exact profile is independently byte-exact against the stock
    # captures (20261030-stock-3a-stats). It retains the raw stock units;
    # the older photometric-domain scale marker is not a rescaling request.
    if (frame.get('histogram_mode') != 'stock-nonuniform'
            or bg.get('kind') != 0x8002 or bg.get('mbus_code') != 0x300a
            or bg.get('roi') != [0, 0, 4608, 3456] or bg.get('grid') != [64, 48]
            or bg.get('region_size') != [72, 72] or bg.get('low') != [0]*4
            or bg.get('high') != [16285]*4 or len(bg.get('regions', [])) != 3072
            or hist.get('stats_cfg') != 0xf48 or hist.get('mbus_code') != 0x300a
            or hist.get('roi') != [0, 0, 4624, 3468]
            or hist.get('channel_order') != ['r', 'g', 'b']):
        raise ValueError('AEC requires the measured full-mode stock statistics profile')
    cells = []
    for cell in bg['regions']:
        if len(cell) != 8:
            raise ValueError('invalid AEC cell')
        for total, count in zip(cell[:4], cell[4:]):
            if (type(count) is not int or not 0 <= count <= 1296
                    or type(total) is not int or not 0 <= total <= count*16383):
                raise ValueError('invalid AEC sum/count')
        cells.append(struct.pack('<4I4H', *cell))
    bins = frame.get('bins', [])
    rgb = hist.get('bins', [])
    if len(bins) != 1024 or len(rgb) != 256 or any(len(row) != 3 for row in rgb):
        raise ValueError('incomplete AEC histogram')
    values = list(bins) + [rgb[i][c] for c in range(3) for i in range(256)]
    if any(type(value) is not int or not 0 <= value < 1 << 25 for value in values):
        raise ValueError('invalid AEC histogram count')
    body = struct.pack('<Q3I', request_id, 0, 5, 1) + b''.join(cells)
    body += struct.pack('<1792I', *values)
    return record(2, 0, body)


def decode_reply(line, request_id):
    # Harnesses from 24 Dec on: cells of the 16x16 brightness grid above 120, and their average
    bright = re.search(r' bright=(\d+),(\d+)', line)
    if bright:
        line = line.replace(bright[0], '')
    match = re.fullmatch(r'AEC result request=(\d+) lux=(\S+) settled=(\d+) brightness=(\d+) '
                         r'iso=(\d+) time_ns=(\d+) gain=(\S+) sensitivity=(\S+)(?: predictive=(\S+))?'
                         r'(?: simulation=(\S+))? process_ns=(\d+)', line)
    if not match or int(match[1]) != request_id:
        raise ValueError('invalid or mismatched stock AEC response')
    def f32(text):
        try:
            value = struct.unpack('<f', struct.pack('<f', float(text)))[0]
        except (OverflowError, ValueError) as error:
            raise ValueError('invalid AEC floating-point output') from error
        if not math.isfinite(value):
            raise ValueError('nonfinite AEC output')
        return value
    result = dict(request_id=request_id, lux=f32(match[2]), settled=int(match[3]),
                  brightness_settled=int(match[4]), iso=int(match[5]), exposure_ns=int(match[6]),
                  total_gain=f32(match[7]), sensitivity=f32(match[8]), process_ns=int(match[11]))
    if bright:
        result['bright_cells'], result['bright_average'] = int(bright[1]), int(bright[2])
    # Older saved replies have no predictive value. Preserve that absence;
    # callers requiring WB12 must reject missing provenance, never assume 1.
    if match[9] is not None:
        result['predictive_gain'] = f32(match[9])
        if result['predictive_gain'] <= 0:
            raise ValueError('invalid AEC predictive gain')
    if match[10] is not None:
        result['simulation_gain'] = f32(match[10])
        if result['simulation_gain'] < 0:
            raise ValueError('invalid AEC simulation gain')
    if (result['settled'] not in (0, 1) or result['brightness_settled'] not in (0, 1)
            or not 0 < result['exposure_ns'] <= 0xffffffffffffffff
            or not 0 <= result['iso'] <= 0xffffffff or result['total_gain'] <= 0
            or result['sensitivity'] <= 0 or result['process_ns'] <= 0):
        raise ValueError('invalid AEC control output')
    return result


def decode_exposures(lines, request_id, result):
    """The three exposure records the harness prints before its result line.

    exposure[1].gain / exposure[0].gain is the LTM13 DRC trigger; exposure[0]
    must equal the result's own time/gain/sensitivity.
    """
    if len(lines) != 4 or not lines[0].startswith(f'AEC Process request={request_id} '):
        raise ValueError('missing AEC exposure records')
    def f32(text):
        value = struct.unpack('<f', struct.pack('<f', float(text)))[0]
        if not math.isfinite(value):
            raise ValueError('nonfinite AEC exposure output')
        return value
    exposures = []
    for i, line in enumerate(lines[1:]):
        match = re.fullmatch(rf'AEC exposure\[{i}\] type=(\d+) time_ns=(\d+) gain=(\S+) '
                             r'sensitivity=(\S+) deltaEV=(\S+) adrc=(\S+)', line)
        if not match:
            raise ValueError('invalid AEC exposure record')
        exposures.append(dict(type=int(match[1]), time_ns=int(match[2]), gain=f32(match[3]),
                              sensitivity=f32(match[4]), delta_ev=f32(match[5]), adrc=f32(match[6])))
    first = exposures[0]
    if (first['type'], first['time_ns'], first['gain'], first['sensitivity']) != (
            0, result['exposure_ns'], result['total_gain'], result['sensitivity']) or \
            any(e['gain'] <= 0 for e in exposures):
        raise ValueError('AEC exposure[0] differs from the result')
    return exposures


class StockAecSession(StockAlgorithmSession):
    def __init__(self, command, timeout=10):
        self.previous_request = 0
        super().__init__(command, 'AEC', 'AEC stream ready protocol=1 ', timeout)

    def update(self, request_id, records):
        """Submit one explicit AECR transaction ending in exactly one Process.

        The first transaction also includes startup metadata and GetStart.
        Partial exchanges terminate the session rather than retry mutated state.
        """
        if type(request_id) is not int or not self.previous_request < request_id <= 0xffffffffffffffff:
            raise ValueError('AEC request IDs must increase')
        if not isinstance(records, bytes) or not records or len(records) > 128*1024:
            raise ValueError('invalid AEC transaction')
        offset, calls = 0, 0
        while offset < len(records):
            if len(records) - offset < 12:
                raise ValueError('partial AEC record header')
            kind, argument, length = struct.unpack_from('<3I', records, offset)
            offset += 12
            end = offset + length
            if end > len(records) or kind not in (1, 2, 3, 4):
                raise ValueError('invalid AEC record length/type')
            if kind == 2:
                if length < 20 or struct.unpack_from('<Q', records, offset)[0] != request_id or end != len(records):
                    raise ValueError('AEC Process must end the transaction with the requested identity')
                calls += 1
            offset = end
        if calls != 1:
            raise ValueError('AEC transaction requires one Process')
        payload = (b'' if self.previous_request else struct.pack('<3I', 0x52434541, 1, 0xffffffff)) + records
        try:
            line = self._exchange(payload, lambda text: text.startswith('AEC result '))
            result = decode_reply(line, request_id)
            result['exposures'] = decode_exposures(list(self.diagnostics)[-5:-1], request_id, result)
        except BaseException:
            self.close()
            raise
        self.previous_request = request_id
        return result
