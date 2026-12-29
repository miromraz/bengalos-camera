"""Stock's face detection result in the form each of stock's 3A libraries takes it.

A result is camera.qcom.so's OEMFDResults, 496 bytes: u64 request, u32 count, 10 faces as found, 10 smoothed ones, each
{id, confidence, left, top, width, height} in pixels of the sensor mode. From CAECEngine::HandleCommand,
CAWBStatsProcessor::ExecuteProcessRequest and CAFStatsProcessor::ProcessSetParams of the 32-bit library.
"""
import struct

MAGIC = b'A3D3'         # on the 3A and the AF socket, a result follows: for every request from the next one on, no reply
SIZE = 496
_RESULT = struct.Struct('<QI120I4x')
NONE = bytes(SIZE)


def parse(result):
    """(faces as found, smoothed faces) of a checked result."""
    if len(result) != SIZE:
        raise ValueError('bad face result')
    _, count, *v = _RESULT.unpack(result)
    if count > 10:
        raise ValueError('too many faces')
    faces = [v[i:i + 6] for i in range(0, 120, 6)]
    found, stable = faces[:count], faces[10:10 + count]
    if any(x > 16384 for f in found + stable for x in f[2:]):
        raise ValueError('face outside any sensor')
    return found, stable


def _list(request, faces):
    """What exposure, white balance and focus all take: u64, count, {id, left, top, width, height, 0}."""
    return struct.pack('<QI', request, len(faces)) + b''.join(
        struct.pack('<6I', f[0], *f[2:], 0) for f in faces).ljust(388, b'\0')


def aec(result, size):
    """AECAlgoSetParam 29: the faces as found, those beyond the sensor's edge left out as stock does.
    Stock also sends the smoothed ones (type 10), which this library does not read."""
    return _list(0, [f for f in parse(result)[0] if f[2] + f[4] <= size[0] and f[3] + f[5] <= size[1]])


def awb(result, request, profile):
    """AWBAlgoSetParam 1 (sensor), 2 (the picture's part of it) and 19 (faces as found). Without 1 and 2 the library
    cannot place a face. Stock also sends the smoothed ones (type 11), which this library does not read."""
    return (profile.sensor_info + bytes(16) + profile.crop + _list(request, parse(result)[0]))


def af(result):
    """AFAlgoSetParam 19 (smoothed) and 24 (as found)."""
    found, stable = parse(result)
    ids = struct.pack('<11I', len(stable), *[f[0] for f in stable], *[0] * (10 - len(stable)))
    request, = struct.unpack_from('<Q', result)
    return ((ids + b''.join(struct.pack('<5I', *f[2:], 0) for f in stable)).ljust(244, b'\0')
            + _list(request if found else 0, found))


if __name__ == '__main__':
    one = struct.pack('<QI6I', 9, 1, 7, 800, 100, 200, 300, 400).ljust(252, b'\0') + struct.pack('<6I', 7, 800, 110, 210, 310, 410)
    one = one.ljust(SIZE, b'\0')
    assert parse(NONE) == ([], []) and len(aec(NONE, (4624, 3468))) == 400
    assert aec(one, (4624, 3468))[:36] == struct.pack('<QI6I', 0, 1, 7, 100, 200, 300, 400, 0)
    assert aec(one, (399, 3468)) == bytes(400)
    class profile:
        sensor_info, crop = bytes(72), struct.pack('<4I', 0, 0, 4624, 3468)
    a = awb(one, 5, profile)
    assert len(a) == 72 + 32 + 400 and a[88:104] == profile.crop and a[104:140] == struct.pack('<Q7I', 5, 1, 7, 100, 200, 300, 400, 0)
    f = af(one)
    assert len(f) == 244 + 400 and f[:8] == struct.pack('<2I', 1, 7) and f[44:64] == struct.pack('<5I', 110, 210, 310, 410, 0)
    assert f[244:280] == struct.pack('<Q7I', 9, 1, 7, 100, 200, 300, 400, 0)
    for bad in (one[:8] + b'\x0b' + one[9:], one[:-1]):
        try:
            parse(bad)
            raise SystemExit('accepted')
        except ValueError:
            pass
    print('faces pass')
