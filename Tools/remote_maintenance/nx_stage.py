#!/usr/bin/env python3
"""Route A phase 1: Ethernet-only application staging and read-only RAM probe.

NO erase/program/reboot operation exists here. The original Bootloader is never
written. USB recovery commissioning is still required before a future installer.
The NX supervisor must fence all tasks and serialize this with log/export jobs.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct

from nx_client import Client, MaintenanceError
from nx_update import trusted_manifest, validate_package


def descriptor(desc, image):
    return (struct.pack("<4sIII", b"AP01", 5600, 0x08020000, len(image))
            + hashlib.sha256(image).digest() + desc["git_hash"].encode("ascii")
            + struct.pack("<II", 2, 0))


def stage(client, desc, image):
    info = client.info()
    if info.get("app_stage") != "1":
        raise MaintenanceError("firmware has no application staging capability")
    metadata = descriptor(desc, image)
    if len(metadata) != 96:
        raise MaintenanceError("bad application descriptor")
    try:
        client.request(9, metadata)
        for offset in range(0, len(image), 4088):
            client.request(10, struct.pack("<Q", offset) + image[offset:offset + 4088])
        result = client.request(11, timeout=max(60, len(image) / 32768 + 60))
        if len(result) != 104:
            raise MaintenanceError("bad stage verification response")
        state, received = struct.unpack_from("<II", result)
        if state != 2 or received != len(image) or result[8:] != metadata:
            raise MaintenanceError("flight controller did not verify this exact image")
    except BaseException:
        # Closing the connection also releases a partial upload. Never request
        # EXIT or any reboot on cancellation or failure.
        client.close()
        raise
    return {"stage": "STAGED_AND_VERIFIED_NOT_INSTALLED", "installed": False,
            "firmware_commit": desc["git_hash"], "image_sha256": metadata[16:48].hex(),
            "bytes": len(image), "maintenance_lock_retained": True}


def probe(client):
    if client.info().get("ram_probe") != "1":
        raise MaintenanceError("firmware has no read-only RAM diagnostic capability")
    raw = client.request(14, timeout=15)
    if len(raw) != 64:
        raise MaintenanceError("bad RAM diagnostic size")
    pc, crc, chip, kib, sp, reset, vtor, schema = struct.unpack_from("<8I", raw)
    if schema != 1:
        raise MaintenanceError("unknown RAM diagnostic schema")
    return {"schema": schema, "executed_pc": hex(pc), "boot_crc32": f"{crc:08x}",
            "boot_sha256": raw[32:].hex(), "mcu_idcode": hex(chip), "flash_kib": kib,
            "application_sp": hex(sp), "application_reset": hex(reset), "vtor": hex(vtor),
            "writes_flash": False, "proves_independent_sd_reader": False,
            "proves_usb_recovery": False}


def map_probe(client, desc, image):
    if client.info().get("map_probe") != "1":
        raise MaintenanceError("firmware has no read-only SD mapping probe")
    raw = client.request(15, timeout=max(120, len(image) / 16384 + 60))
    if len(raw) != 56:
        raise MaintenanceError("bad SD mapping response")
    schema, block_size, card_blocks, size, count, digest = struct.unpack("<IIQII32s", raw)
    if (schema != 1 or block_size != 512 or size != len(image)
            or count != (size + 511) // 512 or card_blocks < count
            or digest != hashlib.sha256(image).digest()):
        raise MaintenanceError("SD raw-block image does not match staged image")
    return {"raw_sd_hash_matches": True, "sector_size": block_size, "card_sectors": card_blocks,
            "image_sectors": count, "image_sha256": digest.hex(), "writes_flash": False,
            "independent_ram_sd_driver": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=["stage", "probe"])
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, default=15000)
    parser.add_argument("--key", required=True, type=Path)
    parser.add_argument("--receipt", required=True, type=Path)
    parser.add_argument("--package", type=Path)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--map-probe", action="store_true", help="after stage, verify the raw FAT32 sector mapping without writes")
    args = parser.parse_args()
    if args.map_probe and args.operation != "stage":
        parser.error("--map-probe requires stage in the same prepared connection")
    if args.operation == "stage":
        if args.package is None or args.manifest is None:
            parser.error("stage requires --package and a trusted --manifest")
        # Staging alone is safe before USB commissioning, NOT permission to
        # erase. All image, board, hash and DDS checks still apply.
        desc, image = validate_package(args.package, trusted_manifest(args.manifest), staging_only=True)
    with Client(args.host, args.key, port=args.port) as client:
        client.prepare(args.receipt.read_bytes())
        result = stage(client, desc, image) if args.operation == "stage" else probe(client)
        if args.map_probe:
            result["storage_probe"] = map_probe(client, desc, image)
        print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
