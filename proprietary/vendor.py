#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Verify local Android camera files and optionally stage a private copy."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import sys


def manifest_for(device):
    return json.loads(Path(__file__).with_name(device + ".json").read_text())


def private_path(path):
    if path.is_symlink() or path.exists():
        raise ValueError("Choose a new path for the private output")
    dest = path.resolve()
    if any((parent / ".git").exists() or (parent / ".git").is_symlink()
           for parent in dest.parents):
        raise ValueError("Keep the private output outside Git checkouts")
    return dest


def select(manifest, groups):
    files = {}
    for group in groups or manifest:
        if group not in manifest:
            raise ValueError(f"Unknown group {group}. Choose from {', '.join(manifest)}")
        for name, digest in manifest[group].items():
            path = Path(name)
            if (not path.parts or path.parts[0] not in ("vendor", "system")
                    or ".." in path.parts or path.as_posix() != name
                    or not re.fullmatch(r"[a-f0-9]{64}", digest)):
                raise ValueError("Invalid vendor manifest entry")
            if path in files and files[path] != digest:
                raise ValueError(f"Conflicting digests for {name}")
            files[path] = digest
    if not files:
        raise ValueError("Empty file selection")
    return files


def regular_file(source, path):
    # Symlinks in Android images can point outside the mounted tree.
    if any((source / part).is_symlink() for part in (path, *path.parents)):
        raise ValueError("symlink")
    item = source / path
    if not stat.S_ISREG(item.stat().st_mode):
        raise ValueError("not a regular file")
    return item


def check(source, files):
    failures = 0
    for path, digest in files.items():
        try:
            with regular_file(source, path).open("rb") as stream:
                actual = hashlib.file_digest(stream, "sha256").hexdigest()
            if actual == digest:
                continue
            status = "wrong SHA-256"
        except ValueError as error:
            status = str(error)
        except FileNotFoundError:
            status = "missing"
        except OSError:
            status = "unreadable"
        print(f"{path}: {status}", file=sys.stderr)
        failures += 1
    return failures


def stage(source, files, destination):
    dest = private_path(destination)
    if dest.is_relative_to(source):
        raise ValueError("Keep the private copy outside the source")
    # Create the directory exclusively. Never merge with an existing user tree.
    dest.mkdir(mode=0o700)
    try:
        for path in files:
            target = dest / path
            for parent in reversed(path.parents):
                (dest / parent).mkdir(exist_ok=True, mode=0o700)
            with regular_file(source, path).open("rb") as src, target.open("xb") as dst:
                os.fchmod(dst.fileno(), 0o600)
                shutil.copyfileobj(src, dst)
        if check(dest, files):
            raise ValueError("Copied files failed verification")
    except BaseException:
        shutil.rmtree(dest)
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", choices=["sunfish", "a52q"])
    parser.add_argument("source", type=Path, nargs="?", help="local tree containing vendor/ or system/")
    parser.add_argument("--group", action="append", help="select one group, repeat to combine")
    parser.add_argument("--list", action="store_true", help="print a SHA-256 list without reading device files")
    parser.add_argument("--stage", type=Path, help="copy verified files into a new private directory")
    args = parser.parse_args(argv)
    if args.list and (args.source or args.stage):
        parser.error("--list takes no source or destination")
    if not args.list and args.source is None:
        parser.error("provide a source directory or use --list")
    try:
        files = select(manifest_for(args.device), args.group)
        if args.list:
            for path, digest in files.items():
                print(f"{digest}  {path}")
            return 0
        source = args.source.resolve(strict=True)
        if not source.is_dir():
            raise ValueError("Expected a source directory")
        failures = check(source, files)
        if failures:
            print(f"{failures} of {len(files)} files failed verification", file=sys.stderr)
            return 1
        if args.stage:
            stage(source, files, args.stage)
        action = "Verified and staged" if args.stage else "Verified"
        print(f"{action} {len(files)} {args.device} files")
        return 0
    except ValueError as error:
        parser.error(str(error))
    except OSError as error:
        parser.error(f"Cannot process the local files ({error.strerror})")


if __name__ == "__main__":
    sys.exit(main())
