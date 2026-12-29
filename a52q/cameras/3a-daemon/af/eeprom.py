#!/usr/bin/env python3
"""Validate the main camera’s AF section and read its three calibration words."""
import struct
import sys
import zlib
from pathlib import Path


def af_words(data):
    """-> (mid, mac, far); raises ValueError on a bad or inconsistent dump"""
    if len(data) < 0x1d00 or zlib.crc32(data[0x1cc0:0x1cfc]) != struct.unpack_from('<I', data, 0x1cfc)[0]:
        raise ValueError('EEPROM AF section: short read or CRC mismatch')
    far, mid, mac = struct.unpack_from('<3i', data, 0x1cc0)
    if not 0 < far < mac <= 1023:
        raise ValueError(f'EEPROM AF words out of range: far {far} mac {mac}')
    header = struct.unpack_from('<I', data, 0x10c)[0], struct.unpack_from('<I', data, 0x110)[0]
    if header != (mac, far):
        raise ValueError(f'EEPROM AF section {(mac, far)} and header {header} disagree')
    return mid, mac, far


if __name__ == '__main__':
    print('mid {} mac {} far {}'.format(*af_words(Path(sys.argv[1]).read_bytes())))
