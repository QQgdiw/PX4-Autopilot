"""Host-only tests. No serial ports, network devices, PX4 reboot or flash writes."""
import base64
import hashlib
import hmac
import json
from pathlib import Path
import struct
import tempfile
import unittest
import zlib
from unittest.mock import patch

import nx_client
import nx_update


class PackageTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.path = Path(self.directory.name) / "application.px4"
        self.image = struct.pack("<II", 0x20020000, 0x08020009) + b"application" * 10
        self.desc = {"magic": "PX4FWv1", "board_id": 5600, "image_maxsize": nx_update.CAPACITY,
                     "git_identity": "testv2_hybird_zeroone-162-gffffffffff",
                     "git_hash": "f" * 40, "image_size": len(self.image),
                     "image": base64.b64encode(zlib.compress(self.image)).decode()}
        self.manifest = {"board_id": 5600, "application_base": nx_update.APP_BASE,
                         "application_capacity": nx_update.CAPACITY, "maintenance_api": 1,
                         "px4_msgs_tag": nx_update.DDS_TAG, "px4_msgs_commit": nx_update.DDS_COMMIT,
                         "bootloader_layout_verified": True,
                         "firmware_commit": "f" * 40}
        self.save()

    def tearDown(self):
        self.directory.cleanup()

    def save(self):
        self.path.write_text(json.dumps(self.desc))
        self.manifest["package_sha256"] = nx_client.digest_file(self.path)

    def reject(self):
        with self.assertRaises(nx_client.MaintenanceError):
            nx_update.validate_package(self.path, self.manifest)

    def test_valid_application(self):
        _, image = nx_update.validate_package(self.path, self.manifest)
        self.assertEqual(image, self.image)

    def test_uncommissioned_staging_is_not_flash_permission(self):
        self.manifest["bootloader_layout_verified"] = False
        _, image = nx_update.validate_package(self.path, self.manifest, staging_only=True)
        self.assertEqual(image, self.image)
        self.reject()  # default install/USB path still rejects

    def test_staging_still_checks_board(self):
        self.manifest["board_id"] = 1
        with self.assertRaises(nx_client.MaintenanceError):
            nx_update.validate_package(self.path, self.manifest, staging_only=True)

    def test_nuttx_750_byte_idle_stack_vector(self):
        image = struct.pack("<II", 0x24018C3A, 0x08020009) + self.image[8:]
        self.desc["image"] = base64.b64encode(zlib.compress(image)).decode()
        self.save()
        _, decoded = nx_update.validate_package(self.path, self.manifest)
        self.assertEqual(decoded, image)

    def test_stack_outside_sram(self):
        image = struct.pack("<II", 0x08020000, 0x08020009) + self.image[8:]
        self.desc["image"] = base64.b64encode(zlib.compress(image)).decode()
        self.save()
        self.reject()

    def test_wrong_board(self):
        self.desc["board_id"] = 1
        self.save()
        self.reject()

    def test_bootloader_vector(self):
        image = struct.pack("<II", 0x20020000, 0x08000009) + self.image[8:]
        self.desc["image"] = base64.b64encode(zlib.compress(image)).decode()
        self.save()
        self.reject()

    def test_wrong_capacity(self):
        self.manifest["application_capacity"] += 131072
        self.reject()

    def test_wrong_dds(self):
        self.manifest["px4_msgs_tag"] = "main"
        self.reject()

    def test_uncommissioned_bootloader(self):
        self.manifest["bootloader_layout_verified"] = False
        self.reject()

    def test_tampered_package(self):
        self.path.write_text(self.path.read_text() + " ")
        self.reject()

    def test_untrusted_commit(self):
        self.desc["git_hash"] = "a" * 40
        self.save()
        self.reject()

    def test_missing_full_commit(self):
        del self.desc["git_hash"]
        self.save()
        self.reject()

    def test_describe_is_not_commit(self):
        self.manifest["firmware_commit"] = self.desc["git_identity"]
        self.desc["git_hash"] = self.desc["git_identity"]
        self.save()
        self.reject()

    def test_size_mismatch(self):
        self.desc["image_size"] += 1
        self.save()
        self.reject()

    def test_decompression_bomb(self):
        image = b"a" * (nx_update.CAPACITY + 1)
        self.desc["image"] = base64.b64encode(zlib.compress(image)).decode()
        self.desc["image_size"] = len(image)
        self.save()
        self.reject()

    def test_trailing_compressed_data(self):
        self.desc["image"] = base64.b64encode(zlib.compress(self.image) + b"extra").decode()
        self.save()
        self.reject()

    def test_atomic_job_record(self):
        path = Path(self.directory.name) / "job.json"
        nx_client.durable_json(path, {"phase": "WRITING", "success": False})
        self.assertEqual(json.loads(path.read_text())["phase"], "WRITING")
        self.assertFalse(path.with_name("job.json.tmp").exists())


class FakeBootloader:
    def __init__(self):
        self.board_type = 5600
        self.board_rev = 0
        self.bl_rev = 5
        self.fw_maxsize = nx_update.CAPACITY
        self.calls = []

    def identify(self):
        self.calls.append("identify")

    def _uploader__getSN(self, offset):
        self.calls.append("SN")
        return bytes([offset]) * 4

    def _uploader__erase(self, _):
        assert self.force_erase is False
        self.calls.append("erase-app")

    def _uploader__program(self, _, fw):
        self.calls.append("program")

    def _uploader__verify_v3(self, _label, _fw):
        self.calls.append("crc")

    def _uploader__reboot(self):
        self.calls.append("reboot")


class BootloaderTests(unittest.TestCase):
    def setUp(self):
        self.up = FakeBootloader()
        self.manifest = {"board_revision": 0, "bootloader_protocol": 5,
                         "bootloader_sn": "000000000404040408080808"}

    def test_identity_before_erase(self):
        nx_update.verify_bootloader(self.up, self.manifest, 100)
        self.assertEqual(self.up.calls, ["identify", "SN", "SN", "SN"])

    def test_wrong_identity_no_erase(self):
        self.manifest["bootloader_sn"] = "0" * 24
        with self.assertRaises(nx_client.MaintenanceError):
            nx_update.verify_bootloader(self.up, self.manifest, 100)
        self.assertNotIn("erase-app", self.up.calls)

    def test_wrong_board_no_erase(self):
        self.up.board_type = 1
        with self.assertRaises(nx_client.MaintenanceError):
            nx_update.verify_bootloader(self.up, self.manifest, 100)
        self.assertEqual(self.up.calls, ["identify"])

    def test_wrong_capacity_no_erase(self):
        self.up.fw_maxsize += 131072
        with self.assertRaises(nx_client.MaintenanceError):
            nx_update.verify_bootloader(self.up, self.manifest, 100)

    def test_application_only_phases(self):
        stages = []
        nx_update.write_application(self.up, object(), stages.append)
        self.assertEqual(self.up.calls, ["erase-app", "program", "crc", "reboot"])
        self.assertEqual(stages[-1], "AWAITING_APPLICATION_AND_DDS_HEALTH")
        self.assertNotIn("SUCCESS", stages)

    def test_failed_crc_does_not_boot(self):
        with patch.object(self.up, "_uploader__verify_v3", side_effect=RuntimeError("CRC")):
            with self.assertRaises(RuntimeError):
                nx_update.write_application(self.up, object(), lambda _: None)
        self.assertNotIn("reboot", self.up.calls)

    def test_cancel_during_write_does_not_kill(self):
        nx_update.cancel_requested = False
        nx_update.cancellation_signal(None, None)
        nx_update.write_application(self.up, object(), lambda _: None)
        self.assertTrue(nx_update.cancel_requested)
        self.assertEqual(self.up.calls[-1], "reboot")

    def test_progress_disk_failure_after_erase_still_programs(self):
        def stage(name):
            if name != "ERASING_APPLICATION":
                raise OSError("disk full")
        with self.assertRaises(nx_client.MaintenanceError):
            nx_update.write_application(self.up, object(), stage)
        self.assertEqual(self.up.calls, ["erase-app", "program", "crc", "reboot"])

    def test_progress_disk_failure_before_erase_refuses(self):
        with self.assertRaises(OSError):
            nx_update.write_application(self.up, object(), lambda _: (_ for _ in ()).throw(OSError("disk full")))
        self.assertEqual(self.up.calls, [])


class PeerSocket:
    """In-memory authenticated peer; fragmented reads exercise TCP framing."""
    def __init__(self, key, fault=None):
        self.key, self.fault = key, fault
        self.incoming = bytearray()
        self.closed = False
        self.handshake = True
        self.body = b"ULog-original-bytes" * 400

    def settimeout(self, _timeout):
        pass

    def close(self):
        self.closed = True

    def recv(self, size):
        data = bytes(self.incoming[:min(size, 11)])
        del self.incoming[:len(data)]
        return data

    def sendall(self, data):
        if self.handshake:
            self.handshake = False
            assert hmac.compare_digest(hmac.digest(self.key, data[:36], "sha256"), data[36:])
            seq, op, payload = 0, 0, data[4:36]
        else:
            magic, session, seq, op, status, length = nx_client.HEADER.unpack(data[:24])
            assert magic == b"RM01" and session == 44 and status == 0
            assert hmac.compare_digest(hmac.digest(self.key, data[:-32], "sha256"), data[-32:])
            request = data[24:24 + length]
            if op == 1:
                payload = b"api=1\nboard=5600\n"
            elif op == 4:
                payload = hashlib.sha256(self.body).digest() + struct.pack("<Q", len(self.body))
            elif op == 5:
                offset, count = struct.unpack("<QI", request)
                payload = self.body[offset:offset + count]
            else:
                payload = b""
        header = nx_client.HEADER.pack(b"RM01", 44, seq + (1 if self.fault == "sequence" else 0),
                                       op | 0x8000, 2 if self.fault == "unsafe" else 0, len(payload))
        mac = hmac.digest(self.key, header + payload, "sha256")
        if self.fault == "mac":
            mac = bytes([mac[0] ^ 1]) + mac[1:]
        self.incoming.extend(header + payload + mac)


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.key = Path(self.directory.name) / "key"
        self.key.write_bytes(b"k" * 32)
        self.peer = PeerSocket(self.key.read_bytes())
        self.socket_mock = patch("nx_client.socket.create_connection", return_value=self.peer)
        self.socket_mock.start()

    def tearDown(self):
        self.socket_mock.stop()
        self.directory.cleanup()

    def test_authenticated_fragmented_info(self):
        with nx_client.Client("unused", self.key) as client:
            self.assertEqual(client.info()["board"], "5600")
        self.assertTrue(self.peer.closed)

    def test_wrong_mac_rejected(self):
        self.peer.fault = "mac"
        with self.assertRaises(nx_client.MaintenanceError):
            nx_client.Client("unused", self.key)

    def test_wrong_sequence_rejected(self):
        self.peer.fault = "sequence"
        with self.assertRaises(nx_client.MaintenanceError):
            nx_client.Client("unused", self.key)

    def test_unsafe_reported(self):
        with nx_client.Client("unused", self.key) as client:
            self.peer.fault = "unsafe"
            with self.assertRaises(nx_client.MaintenanceError):
                client.prepare(b"r" * 32)

    def test_missing_receipt_rejected(self):
        with nx_client.Client("unused", self.key) as client:
            with self.assertRaises(nx_client.MaintenanceError):
                client.prepare(bytes(32))

    def test_download_original_bytes(self):
        output = Path(self.directory.name) / "flight.ulg"
        with nx_client.Client("unused", self.key) as client:
            entry = {"token": "00" * 32, "name": "day/file.ulg", "size": len(self.peer.body)}
            result = client.download(entry, output)
        self.assertEqual(output.read_bytes(), self.peer.body)
        self.assertFalse(result["ulog_dropout_checked"])

    def test_resume_identical_content(self):
        output = Path(self.directory.name) / "flight.ulg"
        output.with_name("flight.ulg.part").write_bytes(self.peer.body[:1024])
        nx_client.durable_json(output.with_name("flight.ulg.resume.json"),
                               {"sha256": hashlib.sha256(self.peer.body).hexdigest(), "size": len(self.peer.body)})
        with nx_client.Client("unused", self.key) as client:
            client.download({"token": "00" * 32, "name": "day/file.ulg", "size": len(self.peer.body)}, output)
        self.assertEqual(output.read_bytes(), self.peer.body)

    def test_replacement_same_size_not_spliced(self):
        output = Path(self.directory.name) / "flight.ulg"
        output.with_name("flight.ulg.part").write_bytes(b"old")
        nx_client.durable_json(output.with_name("flight.ulg.resume.json"),
                               {"sha256": "00" * 32, "size": len(self.peer.body)})
        with nx_client.Client("unused", self.key) as client:
            with self.assertRaises(nx_client.MaintenanceError):
                client.download({"token": "00" * 32, "name": "day/file.ulg", "size": len(self.peer.body)}, output)
        self.assertEqual(output.with_name("flight.ulg.part").read_bytes(), b"old")
        self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()
