"""Offline checks for the external profile and the module-specific focus map."""
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch
import zlib

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root / 'tools'), str(root / 'cameras/3a-daemon/af')]
from eeprom import af_words
from lens import table, dac


class Inputs(unittest.TestCase):
    def test_af(self):
        image = bytearray(0x1d00)
        struct.pack_into('<3i', image, 0x1cc0, 100, -1, 500)
        struct.pack_into('<I', image, 0x1cfc, zlib.crc32(image[0x1cc0:0x1cfc]))
        struct.pack_into('<II', image, 0x10c, 500, 100)
        mid, macro, far = af_words(image)
        self.assertEqual((mid, macro, far), (-1, 500, 100))
        positions = table(macro, far)
        self.assertGreater(dac(0, positions), dac(399, positions))
        image[0x1cca] ^= 1
        with self.assertRaises(ValueError):
            af_words(image)

    def test_external_inputs(self):
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaisesRegex(RuntimeError, 'A52Q_SENSOR_PROFILES'):
                import camss_stock_profiles
        synthetic = dict(size=[640, 480], order=0, histogram=0, saturation=1023, max_fps=30*256,
                         frame_lines=500, max_lines=999, max_gain=2, clock=12000000,
                         line_length=800, sum_factor=1, f_number=2, lowest_fps=15)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'synthetic.json'
            path.write_text(json.dumps({'profiles': {'imx616-example': synthetic}}))
            with patch.dict(os.environ, {'A52Q_SENSOR_PROFILES': str(path)}):
                from camss_stock_profiles import PROFILES, _load
                self.assertEqual(PROFILES['imx616-example'].cell, (10, 10))
                path.write_text(json.dumps({'profiles': {'gc5035-example': synthetic}}))
                with self.assertRaisesRegex(ValueError, 'gain steps'):
                    _load()


if __name__ == '__main__':
    unittest.main()
