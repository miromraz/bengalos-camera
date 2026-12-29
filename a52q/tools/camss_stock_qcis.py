"""Single-pass, validated full-mode QCIS to stock algorithm wire formats.

Avoid constructing and revalidating thousands of Python cell tuples in live
capture. The generic dictionary encoders remain the independent reference.
"""
import hashlib
import ctypes
from functools import lru_cache
import os
from pathlib import Path
import struct
from typing import NamedTuple

from camss_bhist import BG_SIZE, PAYLOAD_SIZE, STOCK_SIZE, HDR_HIST_SIZE
from camss_stock_aec import record
from camss_stock_awb import encode_header
from camss_stock_profiles import PROFILES

_PROFILE = 's5kgw1p-4624x3468-stock-v1'
_MAIN = PROFILES[_PROFILE]


@lru_cache(maxsize=4)
def _backend(path):
    if not path:
        return None, {'name': 'python'}
    path = Path(path)
    if not path.is_absolute():
        raise ValueError('CAMSS_STOCK_QCIS_LIB must be an absolute path')
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    lib = ctypes.CDLL(str(path))
    lib.camss_stock_qcis_abi.argtypes = ()
    lib.camss_stock_qcis_abi.restype = ctypes.c_uint32
    if lib.camss_stock_qcis_abi() != 1:
        raise ValueError('unsupported native QCIS ABI')
    lib.camss_stock_qcis_v1.argtypes = (ctypes.c_void_p, ctypes.c_uint32,
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_void_p, ctypes.c_uint32)
    lib.camss_stock_qcis_v1.restype = ctypes.c_uint32
    return lib, dict(name='native-v1', path=str(path), sha256=digest)


def backend_info():
    return dict(_backend(os.environ.get('CAMSS_STOCK_QCIS_LIB'))[1])


def _grid(payload, offset, kind, threshold, profile):
    expected = struct.pack('<HHIII14HHBB', kind, 0, BG_SIZE, 1, profile.order,
        0, 0, 64, 48, *profile.cell, *([0]*4), *([threshold]*4), 65535, 0, 0)
    if payload[offset:offset+48] != expected:
        raise ValueError('unsupported full-mode QCIS grid header')
    body = memoryview(payload)[offset+48:offset+BG_SIZE]
    out, limit = bytearray(73728), profile.cell[0]*profile.cell[1] // 4
    for i, c in enumerate(struct.iter_unpack('<4I4H4I4H', body)):
        if (c[4] > limit or c[5] > limit or c[6] > limit or c[7] > limit
                or c[0] > c[4]*16383 or c[1] > c[5]*16383
                or c[2] > c[6]*16383 or c[3] > c[7]*16383 or any(c[8:])):
            raise ValueError('invalid full-mode QCIS sums/counts or saturation fields')
        out[i*24:i*24+24] = body[i*48:i*48+24]
    return out


def _validated_payload(frame):
    payload = frame['_qcis']
    if (len(payload) != STOCK_SIZE
            or payload[:16] != struct.pack('<IIHHI', 1, STOCK_SIZE-8, 0x8004, 0, 4104)
            or hashlib.sha256(payload).hexdigest() != frame['sha256']):
        raise ValueError('invalid full-mode QCIS identity/header')
    return payload


def _request_sequence(frame, request_id):
    if type(request_id) is not int or not 1 <= request_id <= 0xffffffff:
        raise ValueError('invalid 3A request identity')
    sequence = frame['sequence']
    if type(sequence) is not int or not 0 <= sequence < request_id:
        raise ValueError('invalid physical statistics sequence')
    return sequence


def _encode_bodies(payload, profile=_MAIN):
    # The native code reads the sensor from the histogram's header: it has to be the session's.
    at = PAYLOAD_SIZE+BG_SIZE*2
    if payload[at:at+24] != struct.pack('<HHIII4H', 0x8003, 0, HDR_HIST_SIZE,
                                       profile.histogram, profile.order, 0, 0, *profile.size):
        raise ValueError('unsupported full-mode QCIS HDR histogram')
    lib, _ = _backend(os.environ.get('CAMSS_STOCK_QCIS_LIB'))
    if lib:
        aec_data, awb_data = ctypes.create_string_buffer(80896), ctypes.create_string_buffer(73728)
        rc = lib.camss_stock_qcis_v1(payload, len(payload), aec_data, 80896, awb_data, 73728)
        if rc:
            raise ValueError(f'invalid full-mode QCIS native input: {rc}')
        return aec_data.raw, awb_data.raw
    bg = _grid(payload, PAYLOAD_SIZE, 0x8001, 15423, profile)
    be = _grid(payload, PAYLOAD_SIZE+BG_SIZE, 0x8002, profile.saturation, profile)
    rgb = struct.unpack_from('<768I', payload, at+24)
    y = struct.unpack_from('<1024I', payload, 16)
    if max(y) >= 1 << 25 or max(rgb) >= 1 << 25:
        raise ValueError('invalid full-mode QCIS histogram count')
    body = (be + payload[16:PAYLOAD_SIZE]
            + struct.pack('<768I', *rgb[0::3], *rgb[1::3], *rgb[2::3]))
    return bytes(body), bytes(bg)


def encode_qcis_bodies(frame):
    """Validate real QCIS and convert only state-independent statistics."""
    return _encode_bodies(_validated_payload(frame))


def _wire(request_id, sequence, aec, bodies):
    header = encode_header(request_id, sequence+1, aec, 72, 72)
    aec_data, awb_data = bodies
    return record(2, 0, struct.pack('<Q3I', request_id, 0, 5, 1)+aec_data), header+awb_data


_EMPTY_AEC_BODY = bytes(80896)
_EMPTY_AWB_GRID = bytes(73728)


def require_feedback_measurements(aec_data, awb_grid):
    """Reject empty AEC/AWB measurements after their numerical validation.

    Bodies exclude all request, geometry and metadata headers. Validated sums
    cannot be positive with zero counts, so this conjunction is exactly zero
    histogram populations and zero counts across both algorithm input grids.
    Zero sums with nonzero counts (black pixels), partially empty cells and
    bin-zero histogram populations remain valid. Tintless-only measurements
    are not AEC/AWB input and cannot make empty automatic feedback meaningful.
    Structural encoders intentionally remain usable for diagnostic inspection.
    """
    if len(aec_data) != 80896 or len(awb_grid) != 73728:
        raise ValueError('invalid feedback statistics body extent')
    if aec_data == _EMPTY_AEC_BODY and awb_grid == _EMPTY_AWB_GRID:
        raise ValueError('empty AEC/AWB statistics: no histogram or grid measurements')


def encode_qcis(frame, request_id, aec, *, require_measurements=False, profile=_MAIN):
    payload = _validated_payload(frame)
    sequence = _request_sequence(frame, request_id)
    # Validate explicit metadata before conversion, as in the original path.
    header = encode_header(request_id, sequence+1, aec, *profile.cell)
    aec_data, awb_data = _encode_bodies(payload, profile)
    if require_measurements:
        require_feedback_measurements(aec_data, awb_data)
    # Metadata originate from the validated AEC result. Keep the explicit
    # zero/previous-AEC policy, and one-based AWB statistics request identity.
    return record(2, 0, struct.pack('<Q3I', request_id, 0, 5, 1)+aec_data), header+awb_data


class EncodedStatistics(NamedTuple):
    version: int
    owner: tuple
    profile: str
    sequence: int
    request: int
    timestamp_us: int
    source_sha256: str
    codec: tuple
    aec_data: bytes
    awb_grid: bytes
    digest: bytes


def validate_binding(binding):
    if (type(binding) is not tuple or len(binding) != 2
            or type(binding[0]) is not int or not 0 < binding[0] < 1 << 64
            or type(binding[1]) is not bytes or len(binding[1]) != 32):
        raise ValueError('invalid private statistics worker binding')
    return binding


def _codec_identity(encoding):
    if encoding == {'name': 'python'}:
        return ('python', '', '')
    if (type(encoding) is not dict or set(encoding) != {'name', 'path', 'sha256'}
            or encoding['name'] != 'native-v1' or type(encoding['path']) is not str
            or not Path(encoding['path']).is_absolute()
            or type(encoding['sha256']) is not str or len(encoding['sha256']) != 64
            or any(c not in '0123456789abcdef' for c in encoding['sha256'])):
        raise ValueError('invalid private statistics codec identity')
    return encoding['name'], encoding['path'], encoding['sha256']


def _body_digest(token):
    digest = hashlib.sha256(b'a52q-qcis-statistics-handoff-v1\0')
    digest.update(struct.pack('<QIQQ', token.owner[0], token.sequence,
                              token.request, token.timestamp_us))
    digest.update(token.owner[1])
    digest.update(bytes.fromhex(token.source_sha256))
    for value in token.codec:
        raw = value.encode('utf-8')
        digest.update(struct.pack('<I', len(raw)))
        digest.update(raw)
    digest.update(token.aec_data)
    digest.update(token.awb_grid)
    return digest.digest()


def prepare_statistics(frame, request_id, binding, encoding):
    """Trusted admission producer; raw numerical validation occurs here.

    The private consumer checks ownership/integrity, not raw QCIS numerics.
    Never admit externally supplied encoded bodies through this function.
    """
    validate_binding(binding)
    if type(frame.get('_qcis')) is not bytes or '_encoded_statistics' in frame:
        raise ValueError('statistics producer requires owned raw QCIS only')
    sequence = _request_sequence(frame, request_id)
    if type(frame.get('timestamp_us')) is not int or not 0 <= frame['timestamp_us'] < 1 << 64:
        raise ValueError('invalid statistics source timestamp')
    codec = _codec_identity(encoding)
    if codec != _codec_identity(backend_info()):
        raise ValueError('statistics producer codec identity changed')
    aec_data, awb_grid = encode_qcis_bodies(frame)
    require_feedback_measurements(aec_data, awb_grid)
    token = EncodedStatistics(1, binding, _PROFILE, sequence, request_id,
        frame['timestamp_us'], frame['sha256'], codec, aec_data, awb_grid, b'')
    return token._replace(digest=_body_digest(token))


def validate_statistics(frame, request_id, binding, encoding, *, verify_digest=True):
    """Private, immutable admission-to-worker handoff, never an external API."""
    validate_binding(binding)
    sequence = _request_sequence(frame, request_id)
    token = frame.get('_encoded_statistics')
    if '_qcis' in frame or type(token) is not EncodedStatistics:
        raise ValueError('invalid or ambiguous encoded statistics representation')
    if (type(token.version) is not int or token.version != 1
            or type(token.owner) is not tuple or validate_binding(token.owner) != binding
            or type(token.profile) is not str or token.profile != _PROFILE
            or type(token.sequence) is not int or token.sequence != sequence
            or type(token.request) is not int or token.request != request_id
            or type(token.timestamp_us) is not int or not 0 <= token.timestamp_us < 1 << 64
            or type(frame.get('timestamp_us')) is not int or token.timestamp_us != frame['timestamp_us']
            or type(token.source_sha256) is not str or len(token.source_sha256) != 64
            or any(c not in '0123456789abcdef' for c in token.source_sha256)
            or type(frame.get('sha256')) is not str
            or token.source_sha256 != frame['sha256']
            or type(token.codec) is not tuple or any(type(v) is not str for v in token.codec)
            or token.codec != _codec_identity(encoding)
            or type(token.aec_data) is not bytes or len(token.aec_data) != 80896
            or type(token.awb_grid) is not bytes or len(token.awb_grid) != 73728
            or type(token.digest) is not bytes or len(token.digest) != 32):
        raise ValueError('encoded statistics ownership/source/codec mismatch')
    if verify_digest and token.digest != _body_digest(token):
        raise ValueError('encoded statistics body integrity mismatch')
    return token


def encode_prepared_statistics(frame, request_id, aec, binding, encoding):
    token = validate_statistics(frame, request_id, binding, encoding)
    require_feedback_measurements(token.aec_data, token.awb_grid)
    return _wire(request_id, token.sequence, aec, (token.aec_data, token.awb_grid))
