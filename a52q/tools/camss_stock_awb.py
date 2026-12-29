"""Measured mainline AWB-BG adapter for the standalone stock AWB transport.

No estimated AEC metadata or implicit request delay. The caller supplies those
inputs and owns the persistent algorithm process. This does not select stock
camera policy or write hardware controls.
"""
import math
import copy
import re
import struct
from collections import deque

from camss_stock_transport import StockAlgorithmSession


def _integer(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError('invalid '+name)
    return value


def encode_header(request_id, sequence, aec, width, height):
    request_id = _integer(request_id, 1, 0xffffffff, 'request ID')
    sequence = _integer(sequence, 1, request_id, 'statistics sequence')
    lux = aec['lux']
    if type(lux) not in (float, int) or not math.isfinite(lux) or not 0 <= lux <= 3.4028234663852886e38:
        raise ValueError('invalid explicit AEC lux')
    settled = _integer(aec['settled'], 0, 1, 'AEC settled flag')
    exposure = _integer(aec['exposure_ns'], 0, 0xffffffffffffffff, 'AEC exposure')
    return struct.pack('<IIfIQII', request_id, sequence, lux, settled, exposure, width, height)


def encode_frame(frame, request_id, aec):
    """Encode a measured legacy or stock full-mode grid without rescaling.

    Sequence zero is a startup frame and cannot enter this protocol. Request
    mapping must be explicit; sequence wrap requires a new algorithm session.
    """
    request_id = _integer(request_id, 1, 0xffffffff, 'request ID')
    sequence = _integer(frame['sequence'], 1, request_id, 'statistics sequence')
    bg = frame.get('awbbg')
    legacy = (bg and bg.get('scale_verified') is True and bg.get('sample_bits') == 14
              and bg.get('roi') == [40, 36, 1920, 1056])
    stock = (bg and frame.get('histogram_mode') == 'stock-nonuniform'
             and bg.get('kind') == 0x8001 and bg.get('roi') == [0, 0, 4608, 3456]
             and bg.get('region_size') == [72, 72] and bg.get('low') == [0]*4
             and bg.get('high') == [15423]*4)
    if (not (legacy or stock) or bg.get('mbus_code') != 0x300a or bg.get('grid') != [64, 48]):
        raise ValueError('stock AWB requires a measured mainline GRBG10 statistics profile')
    width, height = (72, 72) if stock else (30, 22)
    if len(bg['regions']) != 3072:
        raise ValueError('incomplete AWB grid')
    header = encode_header(request_id, sequence, aec, width, height)
    cells = []
    for region in bg['regions']:
        if len(region) != 8:
            raise ValueError('invalid AWB cell length')
        sums, counts = region[:4], region[4:]
        for total, count in zip(sums, counts):
            _integer(count, 0, width*height//4, 'region channel count')
            _integer(total, 0, count*16383, '14-bit region channel sum')
        cells.append(struct.pack('<4I4H', *sums, *counts))
    return header+b''.join(cells)


def decode_reply(line, request_id):
    """Return stock RGB/CCT plus the existing parameter-node WB update shape.

    Nine significant decimal digits round-trip each original f32 gain. Keep
    that value in rgb; parameters uses stock WB12 Q7 rounding with unity
    predictive gain, encoded exactly through QCIP's Q10 ABI. Non-unity gain must
    instead be supplied explicitly to camss_stock_wb.ife_parameters.
    """
    match = re.fullmatch(r'AWB exploratory statistics frame=(\d+) control=0: rc=0 gains '
                         r'(\S+) (\S+) (\S+) CCT (\d+) written 12/4', line.rstrip('\n'))
    if not match or int(match[1]) != request_id:
        raise ValueError('invalid or mismatched stock AWB response')
    try:
        gains = [struct.unpack('<f', struct.pack('<f', float(match[i])))[0] for i in (2, 3, 4)]
    except (ValueError, OverflowError) as error:
        raise ValueError('invalid stock AWB gain') from error
    if any(not math.isfinite(value) or not 0 < value <= 32763/1024 for value in gains):
        raise ValueError('stock AWB gain outside parameter-node domain')
    cct = _integer(int(match[5]), 1, 0xffffffff, 'stock CCT')
    from camss_stock_wb import ife_parameters
    return dict(request_id=request_id, rgb=gains, cct=cct, parameters=ife_parameters(gains, 1.))


class StockAwbSession(StockAlgorithmSession):
    """Resident original AWB; the caller supplies explicit AEC/frame history."""
    faces = None        # SetParam 1, 2 and 19 to send before the next statistics

    def __init__(self, command, timeout=10):
        self.previous_request = self.previous_sequence = 0
        super().__init__(command, 'AWB', 'AWB stream ready protocol=1 ', timeout)

    def update(self, frame, request_id, aec):
        payload = encode_frame(frame, request_id, aec)
        return self._update_encoded(payload, request_id, frame['sequence'])

    def _update_encoded(self, payload, request_id, sequence):
        """Internal path for an already validated full-mode QCIS encoder."""
        if request_id <= self.previous_request or sequence <= self.previous_sequence:
            raise ValueError('stock AWB identities must increase; reopen after sequence wrap')
        if self.faces is not None:
            payload = struct.pack('<I4s24x', 0, b'FACE') + self.faces + bytes(payload)
            self.faces = None
        try:
            line = self._exchange(payload, lambda text: text.startswith('AWB exploratory statistics frame='))
            result = decode_reply(line, request_id)
        except BaseException:
            # A partial exchange can have changed algorithm state. Do not retry
            # it on the same instance or consume another frame from that state.
            self.close()
            raise
        self.previous_request, self.previous_sequence = request_id, sequence
        return result



class StockAwbHistory:
    """Keep algorithm input history independent of ISP parameter backpressure.

    The capture owner calls observe for every admitted statistics frame with
    explicit request/AEC provenance, even while parameters.pending is nonempty.
    submit sends one FIFO decision once the previous update is acknowledged.
    It never coalesces decisions, estimates metadata, or chooses a frame delay.
    """
    def __init__(self, session, max_pending=32):
        _integer(max_pending, 1, 1024, 'stock AWB pending limit')
        self.session = session
        self.max_pending = max_pending
        self.waiting = deque()
        self.observations = []

    def observe(self, frame, request_id, aec):
        stats_sha = frame['sha256']
        if not isinstance(stats_sha, str) or not re.fullmatch('[0-9a-f]{64}', stats_sha):
            raise ValueError('invalid statistics source hash')
        if len(self.waiting) >= self.max_pending:
            # Fail before advancing the original algorithm, preserving the
            # history at the exact point where capture cannot keep up.
            raise BufferError('stock AWB ISP decision queue is full')
        result = self.session.update(frame, request_id, aec)
        entry = dict(stats_sequence=frame['sequence'], stats_sha256=stats_sha,
                     request_id=request_id, aec=copy.deepcopy(aec),
                     result=copy.deepcopy(result), parameter_request=None)
        self.observations.append(entry)
        self.waiting.append(entry)
        return copy.deepcopy(result)

    def submit(self, parameters):
        if parameters.pending or not self.waiting:
            return None
        entry = self.waiting[0]
        ordinal = len(parameters.record['updates'])
        # A failed queue operation retains this decision. Do not re-run AWB.
        parameters.queue(copy.deepcopy(entry['result']['parameters']))
        entry['parameter_request'] = ordinal
        self.waiting.popleft()
        return copy.deepcopy(entry)
