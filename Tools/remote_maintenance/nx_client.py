#!/usr/bin/env python3
"""Minimal NX adapter for RM01. No DDS publisher, MAVLink endpoint or shell commands.

The key belongs ONLY to the NX privileged supervisor, never to a Web browser.
prepare() requires a receipt produced AFTER the supervisor fences its task sources.
The transport is authenticated, not encrypted; deploy on the isolated FC/NX LAN.
"""
import argparse
import hashlib
import hmac
import json
import os
from pathlib import Path
import secrets
import socket
import struct
import time

HEADER = struct.Struct("<4sQIHHI")
BLOCK = 4096


class MaintenanceError(RuntimeError):
    pass


def digest_file(path):
    result = hashlib.sha256()
    with open(path, "rb") as stream:
        for data in iter(lambda: stream.read(128 * 1024), b""):
            result.update(data)
    return result.hexdigest()


def durable_json(path, data):
    path = Path(path)
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "w", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class Client:
    def __init__(self, host, key_path, port=15000):
        self.key = Path(key_path).read_bytes()
        if len(self.key) != 32:
            raise MaintenanceError("key must be exactly 32 bytes")
        self.sock = socket.create_connection((host, port), timeout=3)
        self.sock.settimeout(3)
        self.session = None
        self.sequence = 0
        hello = b"RM01" + secrets.token_bytes(32)
        try:
            self.sock.sendall(hello + hmac.digest(self.key, hello, "sha256"))
            reply = self._receive(0, 0)
            if not hmac.compare_digest(reply, hello[4:]):
                raise MaintenanceError("server challenge mismatch")
        except Exception:
            self.close()
            raise

    def _read(self, length):
        result = bytearray()
        while len(result) < length:
            part = self.sock.recv(length - len(result))
            if not part:
                raise MaintenanceError("connection closed; maintenance latch remains active")
            result.extend(part)
        return bytes(result)

    def _receive(self, operation, sequence):
        header = self._read(HEADER.size)
        magic, session, received_seq, op, status, length = HEADER.unpack(header)
        if (magic != b"RM01" or (self.session is not None and self.session != session)
                or received_seq != sequence or op != (operation | 0x8000) or length > BLOCK):
            raise MaintenanceError("invalid response envelope")
        payload, mac = self._read(length), self._read(32)
        if not hmac.compare_digest(mac, hmac.digest(self.key, header + payload, "sha256")):
            raise MaintenanceError("invalid response authentication")
        self.session = session
        if status:
            names = {1: "invalid", 2: "unsafe/stale", 3: "busy/active file", 4: "I/O or cancelled",
                     5: "file/image changed or integrity mismatch; restart transfer", 6: "prepare required"}
            raise MaintenanceError(names.get(status, f"status={status}"))
        return payload

    def request(self, operation, data=b"", timeout=3):
        if len(data) > BLOCK:
            raise ValueError("oversized request")
        self.sequence += 1
        header = HEADER.pack(b"RM01", self.session, self.sequence, operation, 0, len(data))
        self.sock.settimeout(timeout)
        self.sock.sendall(header + data + hmac.digest(self.key, header + data, "sha256"))
        return self._receive(operation, self.sequence)

    def info(self):
        return dict(line.split("=", 1) for line in self.request(1).decode("ascii").splitlines())

    def prepare(self, supervisor_receipt):
        if len(supervisor_receipt) != 32 or supervisor_receipt == bytes(32):
            raise MaintenanceError("missing 32-byte NX task-fence receipt")
        self.request(2, supervisor_receipt, timeout=15)

    def logs(self):
        cursor = 0
        while cursor != 0xFFFFFFFF:
            previous_cursor = cursor
            payload = self.request(3, struct.pack("<I", cursor), timeout=10)
            if len(payload) < 4:
                raise MaintenanceError("short list")
            cursor, = struct.unpack_from("<I", payload)
            if cursor != 0xFFFFFFFF and cursor <= previous_cursor:
                raise MaintenanceError("non-progressing list cursor")
            offset = 4
            while offset < len(payload):
                if offset + 42 > len(payload):
                    raise MaintenanceError("short log entry")
                token = payload[offset:offset + 32]
                size, state, length = struct.unpack_from("<QBB", payload, offset + 32)
                end = offset + 42 + length
                if end > len(payload):
                    raise MaintenanceError("short name")
                name = payload[offset + 42:end].decode("ascii")
                yield {"name": name, "size": size, "available": state == 0, "token": token.hex()}
                offset = end

    def download(self, entry, destination):
        """Resume only after matching full content hash, never by filename/size alone.

        OPEN scans the complete closed file at bounded speed. Cancellation is a
        socket close, not logger stop. No command pipelining during OPEN.
        """
        destination = Path(destination)
        part = destination.with_name(destination.name + ".part")
        metadata = destination.with_name(destination.name + ".resume.json")
        response = self.request(4, bytes.fromhex(entry["token"]) + entry["name"].encode("ascii"),
                                timeout=max(30, entry["size"] / 32768 + 60))
        if len(response) != 40:
            raise MaintenanceError("bad OPEN response")
        sha, size = response[:32].hex(), struct.unpack_from("<Q", response, 32)[0]
        identity = {"sha256": sha, "size": size}
        offset = 0
        if part.exists():
            if not metadata.exists() or json.loads(metadata.read_text()) != identity:
                raise MaintenanceError("partial file belongs to different content; preserve and choose another destination")
            offset = part.stat().st_size
            if offset > size:
                raise MaintenanceError("partial file too large")
        else:
            durable_json(metadata, identity)
        start = time.monotonic()
        with open(part, "ab") as stream:
            while offset < size:
                count = min(BLOCK, size - offset)
                data = self.request(5, struct.pack("<QI", offset, count))
                if len(data) != count:
                    raise MaintenanceError("short READ")
                stream.write(data)
                offset += count
            stream.flush()
            os.fsync(stream.fileno())
        self.request(6)
        if digest_file(part) != sha:
            raise MaintenanceError("SHA-256 mismatch: keep .part for investigation, do not publish")
        os.replace(part, destination)
        metadata.unlink()
        return {**identity, "seconds": time.monotonic() - start,
                "transport_consistent": True, "ulog_dropout_checked": False}

    def close(self):
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="confirmed FC IP, not a presumed historical IP")
    parser.add_argument("--port", type=int, default=15000)
    parser.add_argument("--key", type=Path, required=True)
    parser.add_argument("--receipt", type=Path, help="32-byte task-fence receipt from NX supervisor")
    parser.add_argument("operation", choices=["info", "list", "download"])
    parser.add_argument("--name")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    with Client(args.host, args.key, args.port) as client:
        if args.operation == "info":
            print(json.dumps(client.info(), ensure_ascii=False, indent=2))
            return
        if args.receipt is None:
            parser.error("NX supervisor must fence tasks and supply --receipt; no automatic fake receipt")
        client.prepare(args.receipt.read_bytes())
        if args.operation == "list":
            for entry in client.logs():
                print(json.dumps(entry, ensure_ascii=False))
        else:
            if args.name is None or args.out is None:
                parser.error("download requires --name and --out")
            for entry in client.logs():
                if entry["name"] == args.name:
                    print(json.dumps(client.download(entry, args.out), ensure_ascii=False))
                    break
            else:
                raise MaintenanceError("log not found")


if __name__ == "__main__":
    main()
