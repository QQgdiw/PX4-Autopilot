#!/usr/bin/env python3
"""Offline provisioning only. Never contacts/reboots a flight controller.

Use an offline, physically mounted FC SD card. Do not reset/reuse a deployed
counter with the same key. The NX copy must stay in its privileged backend.
"""
import argparse
import os
from pathlib import Path
import secrets
import struct


def exclusive_write(path, data):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        with os.fdopen(fd, "wb", closefd=False) as stream:
            stream.write(data)
            stream.flush()
            os.fsync(fd)
    finally:
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sd-root", type=Path, required=True)
    parser.add_argument("--nx-key", type=Path, required=True)
    parser.add_argument("--confirm-offline-card", action="store_true", required=True)
    args = parser.parse_args()
    directory = args.sd_root.resolve(strict=True) / "maintenance"
    if not args.sd_root.is_mount():
        parser.error("sd-root must be a mounted filesystem, not an arbitrary work directory")
    directory.mkdir(mode=0o700, exist_ok=True)
    targets = [directory / "key", directory / "counter", args.nx_key]
    if any(p.exists() or p.is_symlink() for p in targets) or (directory / "locked").exists():
        parser.error("provisioning already exists; refusing to reset credentials/counter/lock")
    key = secrets.token_bytes(32)
    exclusive_write(args.nx_key, key)
    exclusive_write(directory / "key", key)
    exclusive_write(directory / "counter", struct.pack("<QQ", 0, 0xFFFFFFFFFFFFFFFF))
    os.sync()
    print("Provisioned. Keys not displayed. Unmount SD cleanly; never commit credentials.")


if __name__ == "__main__":
    main()
