"""Recovered stock IFEWB12 register calculation, independent of its scheduler.

The automatic path multiplies AWB by explicit AEC predictive gain, rounds
binary32 products to Q7 with ties away from zero, then saturates at 4095.
The manual path ignores predictive gain and packs the low 12 bits without saturation.
This reproduces calculation only; it does not select gains or apply hardware.
"""
import math
import struct


def f32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def ife_wb12(rgb, predictive_gain, *, manual=False, previous=(0, 0, 0, 0)):
    if (len(rgb) != 3 or type(manual) is not bool
            or any(type(x) not in (float, int) or not math.isfinite(x) or not 0 <= x <= 256
                   for x in [*rgb, predictive_gain])
            or len(previous) != 4 or any(type(x) is not int or not 0 <= x <= 0xffffffff for x in previous)):
        raise ValueError('unsupported stock WB12 operands')
    gains = [f32(x) for x in rgb]
    if not manual:
        gains = [f32(x*f32(predictive_gain)) for x in gains]
    q = [math.floor(f32(x*128)+.5) for x in gains]
    r, g, b = [x & 4095 if manual else min(x, 4095) for x in q]
    return [(previous[0] & 0xf000f000) | g | (b << 16),
            (previous[1] & 0xfffff000) | r,
            previous[2] & 0x80008000, previous[3] & 0xffff8000]


def ife_parameters(rgb, predictive_gain):
    """Exact Q7 values through the existing Q10 parameter ABI, no double round."""
    registers = ife_wb12(rgb, predictive_gain)
    g, b, r = registers[0] & 4095, registers[0] >> 16, registers[1]
    return dict(wb_rgb=[r/128, g/128, b/128])


def sensor_registers(rgb):
    """S5KGW1P plugin 0x1b90: three ordered word writes, no group hold."""
    if (len(rgb) != 3 or any(type(x) not in (int, float) or not math.isfinite(x)
                            or not 0 <= x <= 65535/256 for x in rgb)):
        raise ValueError('unsupported stock sensor WB operands')
    return [(address, math.floor(f32(f32(gain)*256)))
            for address, gain in zip((0x0d82, 0x0d84, 0x0d86), rgb)]
