"""Convert a logical lens position to an AK7374 code using the module’s own AF words."""
import struct


def _f32(x):
    return struct.unpack('f', struct.pack('f', x))[0]


def table(mac, far, size=400):
    span = abs(mac - far)
    inf = max(0, far + int(_f32(_f32(-0.25) * span)))
    top = min(1023, mac + int(_f32(_f32(0.4) * span)))
    step, code, out = _f32((top - inf) / size), float(inf), [0] * size
    for k in range(size):
        out[size - 1 - k] = int(code)
        code = _f32(code + step)
    return out


def dac(logical, codes):
    return codes[max(0, min(len(codes) - 1, logical))]
