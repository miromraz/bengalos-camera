"""Stock-derived S5KGW1P non-HDR controls and exclusive capture transport.

The full binned mode uses 13672 pixel clocks per line, CamX timing clock
1441922401 Hz, a 3512-line minimum frame and four-line integration margin.
These are the stock conversion inputs, not mainline's rounded clock report.
"""
import math
import ctypes
import fcntl
import os
from pathlib import Path
import struct
import time

LINE_NS = 13672 / 1441922401 * 1e9


def prepared_sensor_gain(exposure_ns, total_gain, *, ae_mode, line_ns=LINE_NS):
    """CamX PrepareSensorUpdate gain before the sensor plugin, non-HDR mode.

    The original A52q binary compensates fractional exposure-line truncation
    when input ControlAEMode is nonzero. Require that policy explicitly: a
    manual sensor gain must not silently acquire the automatic adjustment.
    This bounded path excludes integration shifting and min/max clamping.
    Original arithmetic at 0x34d2fc uses a double ratio and multiplication,
    followed by one float conversion, including a float-converted line count.
    """
    if type(ae_mode) is not int or not 0 <= ae_mode <= 5:
        raise ValueError('explicit stock AE mode 0..5 required')
    if (type(exposure_ns) is not int or not 1 <= exposure_ns <= 0xffffffffffffffff
            or type(total_gain) not in (int, float) or not math.isfinite(total_gain)
            or not 1 <= total_gain <= 511.875):
        raise ValueError('invalid stock sensor exposure/gain')
    f32 = lambda v: struct.unpack('<f', struct.pack('<f', v))[0]
    fractional_lines = exposure_ns / line_ns
    lines = math.floor(fractional_lines)
    if not 4 <= lines <= 65531:
        raise ValueError('exposure requires an unimplemented integration-shift mode')
    gain = f32(total_gain)
    if ae_mode:
        gain = f32((fractional_lines / f32(lines)) * gain)
    if gain > 511.875:
        raise ValueError('compensated gain exceeds the implemented sensor domain')
    return gain


def sensor_gains(gain):
    """Original non-HDR full-mode gain calculation, including quantization.

    The sensor plugin compensates analog-code truncation with sensor digital
    gain even below 32x, then returns the remaining ISP gain separately.
    """
    if type(gain) not in (int, float) or not math.isfinite(gain) or not 1 <= gain <= 511.875:
        raise ValueError('invalid stock sensor gain')
    f32 = lambda v: struct.unpack('<f', struct.pack('<f', v))[0]
    gain = f32(gain)
    analog_gain = min(gain, 32.)
    analog = math.floor(analog_gain*32)
    coarse_digital = math.floor(f32(gain/32)*256) if gain >= 32 else 256
    digital = min(4095, math.floor(f32(analog_gain*coarse_digital)*32/analog))
    analog_real, digital_real = f32(analog/32), f32(digital/256)
    isp = max(1., f32(gain/f32(analog_real*digital_real)))
    return dict(analogue_gain_code=analog, digital_gain_code=digital,
                analogue_real_gain=analog_real, digital_real_gain=digital_real,
                isp_gain=isp)


def exposure_controls(aec, *, ae_mode=0, line_ns=LINE_NS, frame_lines=3512):
    """Sensor registers; manual callers retain unadjusted gain by default.

    The closed-loop stock AEC scheduler supplies ae_mode=1 explicitly. Older
    capture manifests without that policy retain the original manual path.
    The line time and the shortest frame are the full mode's unless given.
    """
    if 'manual_sensor' in aec:
        c = aec['manual_sensor']
        limits = dict(frame_lines=(3512, 65535), exposure_lines=(4, 65531),
                      analogue_gain_code=(32, 1024), digital_gain_code=(256, 4095))
        if (not isinstance(c, dict) or set(c) != set(limits)
                or any(type(c[k]) is not int or not low <= c[k] <= high
                       for k, (low, high) in limits.items())
                or c['frame_lines'] < c['exposure_lines']+4):
            raise ValueError('invalid manual grouped sensor controls')
        return dict(c)
    ns, gain = aec['exposure_ns'], aec['total_gain']
    if (type(ns) is not int or not 1 <= ns <= 0xffffffffffffffff
            or type(gain) not in (int, float) or not math.isfinite(gain)
            or not 1 <= gain <= 511.875):
        raise ValueError('invalid stock sensor exposure/gain')
    gains = sensor_gains(prepared_sensor_gain(ns, gain, ae_mode=ae_mode, line_ns=line_ns))
    lines = math.floor(ns / line_ns)
    if not 4 <= lines <= 65531:
        raise ValueError('exposure requires an unimplemented integration-shift mode')
    analog, digital = gains['analogue_gain_code'], gains['digital_gain_code']
    if not 256 <= digital <= 4095:
        raise ValueError('digital gain exceeds the sensor domain')
    frame = max(frame_lines, lines+4)
    return dict(frame_lines=frame, exposure_lines=lines,
                analogue_gain_code=analog, digital_gain_code=digital)


def exposure_registers(aec, *, ae_mode=0):
    """Exact stock byte-write order, including hold and paired HDR registers.

    A transport must release hold even after a failed write, and must
    not race V4L2 controls. Returning bytes does not establish latch timing.
    """
    c = exposure_controls(aec, ae_mode=ae_mode)
    out = [(0x0104, 1), (0x0702, 0), (0x0704, 0), (0x0705, 0)]
    for address, value in ((0x0340, c['frame_lines']), (0x0202, c['exposure_lines']),
                           (0x0226, c['exposure_lines']), (0x0204, c['analogue_gain_code']),
                           (0x020e, c['digital_gain_code']), (0x0230, c['digital_gain_code'])):
        out += [(address, value >> 8), (address+1, value & 255)]
    return out + [(0x0104, 0)]


class _Message(ctypes.Structure):
    _fields_ = [('address', ctypes.c_uint16), ('flags', ctypes.c_uint16),
                ('length', ctypes.c_uint16), ('buffer', ctypes.POINTER(ctypes.c_uint8))]


class _Transfer(ctypes.Structure):
    _fields_ = [('messages', ctypes.POINTER(_Message)), ('count', ctypes.c_uint32)]


class StockSensorTransport:
    """Exclusive capture-owner experiment; bypasses the V4L2 control cache.

    Only use while the caller owns the camera lock and has stopped other camera
    clients. Standard exposure/gain controls must not run concurrently. This
    transport reproduces measured stock byte writes; it is not a driver API.
    """
    def __init__(self):
        if Path('/sys/bus/i2c/devices/15-002d/name').read_text().strip() != 's5kgw1p':
            raise ValueError('unexpected sensor on the measured CCI adapter')
        self.fd = os.open('/dev/i2c-15', os.O_RDWR | os.O_CLOEXEC)
        try:
            if self.read(0, 2) != b'\xf9\x71':
                raise ValueError('S5KGW1P chip identity did not match')
        except BaseException:
            self.close()
            raise

    def _transfer(self, commands):
        buffers, messages = [], []
        for flags, payload in commands:
            buf = (ctypes.c_uint8*len(payload))(*payload)
            buffers.append(buf)
            messages.append(_Message(0x2d, flags, len(payload), buf))
        array = (_Message*len(messages))(*messages)
        result = fcntl.ioctl(self.fd, 0x0707, _Transfer(array, len(messages)))
        if result != len(messages):
            raise OSError(f'partial CCI transfer: {result}/{len(messages)}')
        return [bytes(b) for b in buffers]

    def read(self, address, length):
        return self._transfer([(0, struct.pack('>H', address)), (1, bytes(length))])[1]

    def read_wb(self):
        return list(struct.unpack('>3H', self.read(0x0d82, 6)))

    def apply_wb(self, rgb):
        from camss_stock_wb import sensor_registers
        registers = sensor_registers(rgb)
        started = time.monotonic_ns()
        self._transfer([(0, struct.pack('>HH', address, value)) for address, value in registers])
        finished = time.monotonic_ns()
        actual = self.read_wb()
        expected = [value for _, value in registers]
        if actual != expected:
            raise RuntimeError(f'sensor WB readback mismatch: {expected}, {actual}')
        return dict(rgb=list(rgb), registers=registers, readback=actual,
                    write_start_ns=started, write_end_ns=finished, readback_end_ns=time.monotonic_ns(),
                    scope='stock three-word WB command; sensor mode effect/latch unassigned')

    def apply(self, aec, *, ae_mode=0):
        registers = exposure_registers(aec, ae_mode=ae_mode)
        started = time.monotonic_ns()
        try:
            self._transfer([(0, struct.pack('>HB', address, value)) for address, value in registers])
        except BaseException:
            # A CCI failure may follow the hold write. Always attempt release;
            # propagate failure so capture stops instead of retrying a partial
            # exposure group with uncertain frame identity.
            self._transfer([(0, b'\x01\x04\x00')])
            raise
        finished = time.monotonic_ns()
        expected = exposure_controls(aec, ae_mode=ae_mode)
        actual = dict(frame_lines=int.from_bytes(self.read(0x0340, 2), 'big'),
                      exposure_lines=int.from_bytes(self.read(0x0202, 2), 'big'),
                      analogue_gain_code=int.from_bytes(self.read(0x0204, 2), 'big'),
                      digital_gain_code=int.from_bytes(self.read(0x020e, 2), 'big'))
        if (actual != expected or self.read(0x0104, 1) != b'\0'
                or int.from_bytes(self.read(0x0226, 2), 'big') != expected['exposure_lines']
                or int.from_bytes(self.read(0x0230, 2), 'big') != expected['digital_gain_code']):
            raise RuntimeError(f'stock sensor readback mismatch: {expected}, {actual}')
        return dict(aec=dict(aec), ae_mode=ae_mode, requested=expected, readback=actual,
                    write_start_ns=started, write_end_ns=finished, readback_end_ns=time.monotonic_ns(),
                    registers=registers, scope='grouped sensor write/readback; physical image latch unassigned')

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
