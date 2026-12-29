"""Sensor timing, gain limits and statistics geometry come from an external profile."""
import json
import os
import bisect
import math
import struct
from typing import Callable, NamedTuple

from camss_stock_sensor import exposure_controls, prepared_sensor_gain, sensor_gains


def _f32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def _imx616(gain):
    code = min(math.trunc(1024 - 1024 / min(gain, 64.)), 1008)
    real = _f32(1024 / (1024 - code))
    digital = math.trunc(min(gain / real, 15.) * 256)
    return code, digital, real * digital / 256


def _s5k3l6(gain):
    code = math.trunc(min(gain, 16.) * 32)
    digital = math.trunc(min(gain / (code / 32), 3.) * 256)
    return code, digital, code / 32 * digital / 256


def _gc5035(gain):
    step = _GC5035[bisect.bisect_right(_GC5035, gain * 256) - 1]
    digital = math.trunc(min(gain * 256 / step, 9.984375) * 64)
    # The kernel driver takes the whole gain in 1/256 and splits it the same way.
    return -(-digital * step // 64), 256, step / 256 * digital / 64


class Profile(NamedTuple):
    size: tuple
    order: int              # media bus code
    histogram: int          # register 0xaac
    saturation: int         # highest pixel value the exposure grid counts
    max_fps: int            # 1/256
    frame_lines: int
    max_lines: int
    max_gain: float
    clock: int
    line_length: int
    sum_factor: int
    f_number: float
    lowest_fps: float       # stock's viewfinder
    margin: int = 0         # lines between the exposure and the frame's end
    step: int = 1           # exposure lines come in multiples of this
    least: int = 1          # exposure lines
    gains: Callable = None  # gain -> analogue code, digital code, real gain
    active: tuple = None    # the sensor's whole picture if the mode is a part of it

    @property
    def cell(self):
        """Width and height of a cell of the 64x48 grids, as stock and the kernel driver round them."""
        return self.size[0] // 64 & ~1, self.size[1] // 48 & ~1

    @property
    def sensor_info(self):
        return struct.pack('<4I2f2IQ2IHHf4I', 7680, self.max_fps, self.frame_lines, self.max_lines, self.max_gain, 1.0,
                           self.clock, self.line_length, 0, *self.size, self.sum_factor, 0, self.f_number,
                           *(self.active or self.size), 0, 0)

    @property
    def crop(self):
        return struct.pack('<4I', 0, 0, *self.size)

    def controls(self, aec):
        """Sensor values of an exposure decision, and the gain that is left for the image processor."""
        ns, gain = aec['exposure_ns'], aec['total_gain']
        if not self.gains:
            line = self.line_length / self.clock * 1e9
            return dict(exposure_controls(aec, ae_mode=1, line_ns=line, frame_lines=self.frame_lines),
                        isp_gain=sensor_gains(prepared_sensor_gain(ns, gain, ae_mode=1, line_ns=line))['isp_gain'])
        exact = ns * self.clock / (self.line_length * 1e9)
        whole = math.floor(exact)
        if not 1 <= gain <= 511.875 or not 1 <= whole <= self.max_lines:
            raise ValueError(f'exposure {ns} ns, gain {gain} is outside the sensor')
        gain = _f32(exact / whole * _f32(gain))
        lines = max(self.least, whole - whole % self.step)
        analogue, digital, real = self.gains(gain)
        return dict(frame_lines=max(self.frame_lines, lines + self.margin), exposure_lines=lines,
                    analogue_gain_code=analogue, digital_gain_code=digital,
                    isp_gain=max(1., _f32(gain * whole / (real * lines))))


def _load():
    path = os.environ.get("A52Q_SENSOR_PROFILES")
    if not path:
        raise RuntimeError("Set A52Q_SENSOR_PROFILES to an external sensor profile JSON file")
    with open(path, encoding="utf-8") as file:
        data = json.load(file)
    steps = tuple(data.get("gc5035_gain_steps", ()))
    gain_functions = {"s5kgw1p": None, "imx616": _imx616, "s5k3l6": _s5k3l6, "gc5035": _gc5035}
    profiles = {}
    for key, values in data["profiles"].items():
        sensor = key.split("-", 1)[0]
        if sensor == "gc5035" and (not steps or steps[0] != 256 or
                                   not all(isinstance(n, int) for n in steps) or
                                   any(a >= b for a, b in zip(steps, steps[1:]))):
            raise ValueError("Invalid GC5035 gain steps")
        values["size"] = tuple(values["size"])
        if values.get("active"):
            values["active"] = tuple(values["active"])
        profiles[key] = Profile(**values, gains=gain_functions[sensor])
    return steps, profiles


_GC5035, PROFILES = _load()
