"""Read-only/staging tests; these never exercise a Flash programmer."""
import hashlib
import struct
import unittest
from unittest.mock import Mock

import nx_stage
from nx_client import MaintenanceError


class RouteA(unittest.TestCase):
    def setUp(self):
        self.desc = {"git_hash": "f" * 40}
        self.image = struct.pack("<II", 0x24018C3A, 0x08020009) + bytes(9000)
        self.meta = nx_stage.descriptor(self.desc, self.image)
        self.client = Mock()
        self.client.info.return_value = {"app_stage": "1", "ram_probe": "1", "map_probe": "1", "app_install": "0"}
        self.client.request.side_effect = self.reply

    def reply(self, op, *args, **kwargs):
        if op == 11:
            return struct.pack("<II", 2, len(self.image)) + self.meta
        return b""

    def test_wire_descriptor(self):
        self.assertEqual(len(self.meta), 96)
        self.assertEqual(self.meta[:16], struct.pack("<4sIII", b"AP01", 5600, 0x08020000, len(self.image)))
        self.assertEqual(self.meta[16:48], hashlib.sha256(self.image).digest())
        self.assertEqual(self.meta[88:], struct.pack("<II", 2, 0))

    def test_stage_cannot_install(self):
        result = nx_stage.stage(self.client, self.desc, self.image)
        self.assertFalse(result["installed"])
        self.assertTrue(result["maintenance_lock_retained"])
        calls = self.client.request.call_args_list
        self.assertEqual([x.args[0] for x in calls], [9, 10, 10, 10, 11])
        blocks = [x.args[1] for x in calls if x.args[0] == 10]
        self.assertEqual([struct.unpack_from("<Q", x)[0] for x in blocks], [0, 4088, 8176])
        self.assertEqual(b"".join(x[8:] for x in blocks), self.image)
        self.assertLessEqual(max(len(x) for x in blocks), 4096)

    def test_old_firmware_refused(self):
        self.client.info.return_value = {}
        with self.assertRaises(MaintenanceError):
            nx_stage.stage(self.client, self.desc, self.image)
        self.client.request.assert_not_called()

    def test_partial_or_wrong_commit_not_success(self):
        for response in (b"", struct.pack("<II", 1, len(self.image)) + self.meta,
                         struct.pack("<II", 2, len(self.image) - 1) + self.meta,
                         struct.pack("<II", 2, len(self.image)) + self.meta[:-1] + b"x"):
            self.client.request.side_effect = lambda op, *a, **kw: response if op == 11 else b""
            with self.assertRaises(MaintenanceError):
                nx_stage.stage(self.client, self.desc, self.image)
        self.assertEqual(self.client.close.call_count, 4)

    def test_disconnect_no_reboot_or_exit(self):
        self.client.request.side_effect = OSError("lost connection")
        with self.assertRaises(OSError):
            nx_stage.stage(self.client, self.desc, self.image)
        self.assertEqual([c.args[0] for c in self.client.request.call_args_list], [9])
        self.client.close.assert_called_once()

    def test_read_only_probe(self):
        self.client.request.side_effect = None
        self.client.request.return_value = struct.pack("<8I", 0x24010006, 123, 0x2003450, 2048,
                                                        0x24018C3A, 0x08020305, 0x08020000, 1) + bytes(32)
        result = nx_stage.probe(self.client)
        self.assertEqual(result["flash_kib"], 2048)
        self.assertFalse(result["writes_flash"])
        self.assertFalse(result["proves_independent_sd_reader"])
        self.assertFalse(result["proves_usb_recovery"])
        self.client.request.assert_called_once_with(14, timeout=15)

    def test_bad_probe(self):
        for raw in (b"", bytes(64)):
            self.client.request.side_effect = None
            self.client.request.return_value = raw
            with self.assertRaises(MaintenanceError):
                nx_stage.probe(self.client)

    def test_storage_probe(self):
        self.client.request.side_effect = None
        self.client.request.return_value = struct.pack("<IIQII32s", 1, 512, 100000, len(self.image),
                                                       (len(self.image) + 511) // 512, hashlib.sha256(self.image).digest())
        result = nx_stage.map_probe(self.client, self.desc, self.image)
        self.assertTrue(result["raw_sd_hash_matches"])
        self.assertFalse(result["independent_ram_sd_driver"])
        self.assertEqual(self.client.request.call_args.args, (15,))

    def test_storage_wrong_hash(self):
        self.client.request.side_effect = None
        self.client.request.return_value = struct.pack("<IIQII32s", 1, 512, 100000, len(self.image),
                                                       (len(self.image) + 511) // 512, bytes(32))
        with self.assertRaises(MaintenanceError):
            nx_stage.map_probe(self.client, self.desc, self.image)

    def test_storage_wrong_geometry(self):
        self.client.request.side_effect = None
        for raw in (b"", struct.pack("<IIQII32s", 1, 4096, 100000, len(self.image),
                                     (len(self.image) + 511) // 512, hashlib.sha256(self.image).digest())):
            self.client.request.return_value = raw
            with self.assertRaises(MaintenanceError):
                nx_stage.map_probe(self.client, self.desc, self.image)


if __name__ == "__main__":
    unittest.main()
