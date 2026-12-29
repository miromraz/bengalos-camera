# SPDX-License-Identifier: MIT
"""Offline tests. All camera input bytes here are synthetic."""

import contextlib
import hashlib
import io
from pathlib import Path
import stat
import tempfile
import unittest
from unittest.mock import patch

import tuning
import vendor


class VendorTests(unittest.TestCase):
    def setUp(self):
        private = tempfile.TemporaryDirectory()
        self.addCleanup(private.cleanup)
        self.root = Path(private.name)
        self.source = self.root / "source"
        self.output = self.root / "result"
        self.name = "vendor/firmware/CAMERA_ICP.elf"
        self.file = self.source / self.name
        self.file.parent.mkdir(parents=True)
        self.file.write_bytes(b"synthetic firmware")
        self.digest = hashlib.sha256(self.file.read_bytes()).hexdigest()

    def run_cli(self, *args):
        docs = {"firmware": {self.name: self.digest}, "extra": {"vendor/other.so": self.digest}}
        with patch.object(vendor, "manifest_for", return_value=docs), \
                contextlib.redirect_stderr(io.StringIO()), contextlib.redirect_stdout(io.StringIO()):
            return vendor.main(["a52q", str(self.source), "--group", "firmware", *map(str, args)])

    def test_device_manifests(self):
        for device, count in (("sunfish", 23), ("a52q", 25)):
            files = vendor.select(vendor.manifest_for(device), [])
            self.assertEqual(len(files), count)
            self.assertIn(Path(self.name), files)
            for path in files:
                self.assertIn(path.suffix, (".so", ".bin", ".elf"))
                self.assertNotRegex(str(path), r"(?i)eeprom|serial|calibration|otp|warm|nvmem")
        for device, group, name in tuning.SENSORS.values():
            self.assertIn(name, vendor.manifest_for(device)[group])

    def test_check_only_and_private_copy(self):
        (self.source / "vendor" / "unit.bin").write_bytes(b"excluded")
        self.assertEqual(self.run_cli(), 0)
        self.assertFalse(self.output.exists())
        self.assertEqual(self.run_cli("--stage", self.output), 0)
        target = self.output / self.name
        self.assertEqual([p for p in self.output.rglob("*") if p.is_file()], [target])
        self.assertEqual(target.read_bytes(), self.file.read_bytes())
        self.assertEqual(stat.S_IMODE(self.output.stat().st_mode), 0o700)
        for directory in self.output.rglob("*"):
            if directory.is_dir():
                self.assertEqual(stat.S_IMODE(directory.stat().st_mode), 0o700)
        self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o600)
        self.assertFalse(target.samefile(self.file))

    def test_missing_group_member_and_mismatch(self):
        self.assertEqual(self.run_cli("--group", "extra", "--stage", self.output), 1)
        self.file.write_bytes(b"different firmware")
        self.assertEqual(self.run_cli("--stage", self.output), 1)
        self.assertFalse(self.output.exists())

    def test_reject_links_and_traversal(self):
        other = self.root / "other"
        self.file.rename(other)
        self.file.symlink_to(other)
        self.assertEqual(self.run_cli("--stage", self.output), 1)
        self.assertFalse(self.output.exists())
        for path in ("/vendor/input", "vendor/../input", "vendor//input"):
            with self.assertRaises(ValueError):
                vendor.select({"test": {path: self.digest}}, [])

    def test_preserve_existing_output_and_reject_git(self):
        self.output.mkdir()
        existing = self.output / "keep"
        existing.write_bytes(b"existing")
        with self.assertRaises(SystemExit):
            self.run_cli("--stage", self.output)
        self.assertEqual(existing.read_bytes(), b"existing")
        (self.output / ".git").touch()
        with self.assertRaises(SystemExit):
            self.run_cli("--stage", self.output / "nested")
        self.assertFalse((self.output / "nested").exists())

    def test_failed_second_check_removes_incomplete_copy(self):
        with patch.object(vendor, "check", side_effect=[0, 1]), self.assertRaises(SystemExit):
            self.run_cli("--stage", self.output)
        self.assertFalse(self.output.exists())

    def test_sensor_mismatch(self):
        _, _, filename = tuning.SENSORS["imx355"]
        path = self.source / filename
        path.parent.mkdir(parents=True)
        path.write_bytes(b"wrong tuning")
        with self.assertRaisesRegex(tuning.Invalid, "SHA-256"):
            tuning.decode("imx355", self.source)


if __name__ == "__main__":
    unittest.main()
