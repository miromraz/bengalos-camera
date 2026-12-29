#!/usr/bin/env python3
"""Phase-detect frame layouts of the S5KGW1P VC1 stream (mode 4624x3468).

stock:    IFE RDI_0, PLAIN16_10 (little endian, LSB aligned), 472x3456, stride
          944, then 2048 zero bytes: 3264512 B. What af3a.py/PDLib take.
mainline: camss RDI video node, V4L2 Y10P (MIPI RAW10: 4 MSB bytes, then one
          byte with the 4x2 low bits), stride = the node's bytesperline.

usage: pdbuf.py Y10P_FRAME OUT [BYTESPERLINE]    (default 592)
"""
import sys

WIDTH, HEIGHT, TAIL = 472, 3456, 2048
LINE = WIDTH * 5 // 4                   # 590 bytes of payload per line
STRIDE = 592                            # camss: 590 rounded up to 16
PD_BYTES = WIDTH * 2 * HEIGHT + TAIL    # 3264512

# byte-wide lookup tables, so the conversion stays in C (bytes.translate, int OR)
_LOW = [bytes(b >> 2 * k & 3 for b in range(256)) for k in range(4)]
_SHL2 = bytes(b << 2 & 255 for b in range(256))
_SHR6 = bytes(b >> 6 for b in range(256))


def _or(a, b):
    return (int.from_bytes(a, 'little') | int.from_bytes(b, 'little')).to_bytes(len(a), 'little')


def from_raw10p(frame, stride=STRIDE):
    """mainline Y10P -> stock layout"""
    if stride < LINE or len(frame) < stride * (HEIGHT - 1) + LINE:
        raise ValueError(f'PD frame of {len(frame)} B is too short for stride {stride}')
    packed = b''.join(frame[y * stride:y * stride + LINE] for y in range(HEIGHT))
    low_bits = packed[4::5]
    out = bytearray(PD_BYTES)
    end = PD_BYTES - TAIL
    for k in range(4):
        msb = packed[k::5]
        out[2 * k:end:8] = _or(msb.translate(_SHL2), low_bits.translate(_LOW[k]))
        out[2 * k + 1:end:8] = msb.translate(_SHR6)
    return bytes(out)


def from_stock(buf):
    """validate a stock RDI_0 buffer; it already is the layout PDLib takes"""
    if len(buf) != PD_BYTES or any(buf[PD_BYTES - TAIL:]) or max(buf[1:PD_BYTES - TAIL:2]) > 3:
        raise ValueError('not a 472x3456 PLAIN16_10 stock PD buffer')
    return bytes(buf)


if __name__ == '__main__':
    from pathlib import Path
    stride = int(sys.argv[3]) if len(sys.argv) > 3 else STRIDE
    Path(sys.argv[2]).write_bytes(from_raw10p(Path(sys.argv[1]).read_bytes(), stride))
