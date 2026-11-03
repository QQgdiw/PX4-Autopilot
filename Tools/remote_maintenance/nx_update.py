#!/usr/bin/env python3
"""NX-local application-only update executor (launch as a systemd job).

This is NOT a Web upload endpoint. The trusted manifest is provisioned by the
release/device administrator, separate from an untrusted uploaded .px4 file.
It never invokes the uploader CLI and never exposes --force/--force-erase.
Final DDS health acceptance belongs to the NX supervisor; writing != success.
"""
import argparse
import base64
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import stat
import struct
import termios
import time
import zlib

from nx_client import Client, MaintenanceError, digest_file, durable_json

BOARD = 5600
APP_BASE = 0x08020000
CAPACITY = 1966080
DDS_TAG = "hybrid-rover-v1.16.1-r2"
DDS_COMMIT = "3b569db54de24ff3e7311ccb407693975f5601f6"
cancel_requested = False


def cancellation_signal(_signum, _frame):
    global cancel_requested
    cancel_requested = True  # deliberately NOT an exception during erase/program


def validate_package(package, manifest, *, staging_only=False):
    package = Path(package)
    if package.suffix != ".px4":
        raise MaintenanceError("only bounded .px4 application packages are accepted")
    fd = os.open(package, os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(fd, "rb") as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise MaintenanceError("package is not a regular file")
        package_bytes = stream.read(4 * 1024 * 1024 + 1)
    if not 0 < len(package_bytes) <= 4 * 1024 * 1024:
        raise MaintenanceError("oversized package")
    # Authenticate exactly the bytes parsed below, not a separate earlier read.
    if hashlib.sha256(package_bytes).hexdigest() != manifest["package_sha256"]:
        raise MaintenanceError("package does not match the trusted release allowlist")
    if (manifest["board_id"] != BOARD or manifest["application_base"] != APP_BASE
            or manifest["application_capacity"] != CAPACITY or manifest["maintenance_api"] != 1
            or manifest["px4_msgs_tag"] != DDS_TAG or manifest["px4_msgs_commit"] != DDS_COMMIT):
        raise MaintenanceError("incompatible board/application/maintenance/DDS contract")
    if not staging_only and manifest.get("bootloader_layout_verified") is not True:
        raise MaintenanceError("actual bootloader application layout has not been commissioned")
    desc = json.loads(package_bytes)
    if (desc.get("magic") != "PX4FWv1" or desc.get("board_id") != BOARD
            or desc.get("image_maxsize") != CAPACITY or desc.get("git_hash") != manifest["firmware_commit"]
            or len(manifest["firmware_commit"]) != 40
            or any(c not in "0123456789abcdef" for c in manifest["firmware_commit"])):
        raise MaintenanceError("package metadata does not match approved hybrid application")
    decoder = zlib.decompressobj()
    image = decoder.decompress(base64.b64decode(desc["image"], validate=True), CAPACITY + 1)
    if (not decoder.eof or decoder.unconsumed_tail or decoder.unused_data or len(image) > CAPACITY
            or len(image) < 8 or len(image) != desc.get("image_size")):
        raise MaintenanceError("invalid or oversized compressed application")
    sp, reset = struct.unpack_from("<II", image)
    ram = ((0x20000000, 0x20020000), (0x24000000, 0x24080000),
           (0x30000000, 0x30048000), (0x38000000, 0x38010000))
    # NuttX arm_vectors.c emits _ebss + CONFIG_IDLETHREAD_STACKSIZE;
    # this board's 750-byte idle stack does not promise an aligned vector word.
    # Validate SRAM bounds, not an invented package alignment requirement.
    if not any(lo < sp <= hi for lo, hi in ram) or not reset & 1:
        raise MaintenanceError("invalid H7 application vector")
    if not APP_BASE <= (reset & ~1) < APP_BASE + len(image):
        raise MaintenanceError("vector points outside application; BOOT/bootloader images prohibited")
    return desc, image


def trusted_manifest(path):
    path = Path(path).resolve(strict=True)
    info = path.stat()
    # The upload service must not be able to replace the allowlist or parents.
    for node in (path, *path.parents):
        st = node.stat()
        if st.st_uid != 0 or st.st_mode & 0o022:
            raise MaintenanceError("manifest and ancestors must be root-owned and not group/world writable")
    if not stat.S_ISREG(info.st_mode) or info.st_size > 16384:
        raise MaintenanceError("invalid trusted manifest")
    return json.loads(path.read_text())


def load_uploader(path, expected_hash):
    path = Path(path).resolve(strict=True)
    for node in (path, *path.parents):
        st = node.stat()
        if st.st_uid != 0 or st.st_mode & 0o022:
            raise MaintenanceError("uploader and parents must be root-owned and not group/world writable")
    if digest_file(path) != expected_hash:
        raise MaintenanceError("uploader source differs from reviewed pinned helper")
    spec = importlib.util.spec_from_file_location("px4_pinned_uploader", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def find_bootloader(manifest):
    from serial.tools import list_ports
    matches = [p for p in list_ports.comports()
               if p.vid == manifest["usb_vid"] and p.pid == manifest["usb_pid"]
               and p.location == manifest["usb_location"]
               and p.serial_number == manifest["usb_serial"]]
    if len(matches) != 1:
        return None
    return matches[0].device


def application_usb_present(manifest):
    from serial.tools import list_ports
    return sum(p.vid == manifest["application_usb_vid"] and p.pid == manifest["application_usb_pid"]
               and p.location == manifest["usb_location"]
               and p.serial_number == manifest["application_usb_serial"]
               for p in list_ports.comports()) == 1


def verify_bootloader(up, manifest, image_size):
    up.identify()
    if (up.board_type != BOARD or up.board_rev != manifest["board_revision"]
            or up.bl_rev != manifest["bootloader_protocol"] or up.bl_rev not in (4, 5)
            or up.fw_maxsize != CAPACITY or image_size > up.fw_maxsize):
        raise MaintenanceError("bootloader board/revision/protocol/application capacity mismatch; no erase")
    # Read device identity, NOT OTP. No GET_OTP or OTP write operation is used.
    identity = b"".join(up._uploader__getSN(i)[::-1] for i in range(0, 12, 4)).hex()
    if identity != manifest["bootloader_sn"]:
        raise MaintenanceError("physical MCU identity mismatch; no erase")


def claim_usb_port(port):
    """Prevent new opens, then reject pre-existing users before any erase.

    Linux NX supervisor is privileged. No router is killed here; it must have
    released the specific physical USB port as part of its task/port fencing.
    """
    if os.geteuid() != 0:
        raise MaintenanceError("USB ownership verification requires privileged NX supervisor")
    fd = port.fileno()
    fcntl.ioctl(fd, termios.TIOCEXCL)
    device = os.fstat(fd).st_rdev
    for process in Path("/proc").iterdir():
        if not process.name.isdecimal() or int(process.name) == os.getpid():
            continue
        try:
            for candidate in (process / "fd").iterdir():
                try:
                    info = candidate.stat()
                    if stat.S_ISCHR(info.st_mode) and info.st_rdev == device:
                        raise MaintenanceError("USB still owned by another process; release via NX port manager")
                except FileNotFoundError:
                    pass  # process/FD exited during inspection
        except FileNotFoundError:
            pass


def write_application(up, fw, stage):
    # Deliberately bypass upload(), which includes generic force/OTP/boot-delay
    # facilities. The existing sequential application program/CRC primitives are
    # reused only AFTER verify_bootloader and package validation.
    up.force_erase = False
    stage("ERASING_APPLICATION")
    progress_errors = []

    def progress(name):
        try:
            stage(name)
        except OSError as exc:
            # Once erased, a job-record disk error must not leave an otherwise
            # writable device blank. Keep programming/CRC independent of storage.
            progress_errors.append(str(exc))

    up._uploader__erase("Erase application")  # protocol 0x23; never 0x40
    progress("WRITING_APPLICATION")
    up._uploader__program("Program", fw)
    progress("VERIFYING_APPLICATION_CRC")
    up._uploader__verify_v3("Verify", fw)
    progress("APPLICATION_WRITTEN_AND_VERIFIED")
    up._uploader__reboot()
    progress("AWAITING_APPLICATION_AND_DDS_HEALTH")
    if progress_errors:
        raise MaintenanceError("application verified; job persistence failed, manual reconciliation required")


def run(args):
    # Web must launch this via a supervised local job, not a request-bound child.
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, cancellation_signal)
    signal.signal(signal.SIGINT, cancellation_signal)
    job = Path(args.job).resolve()
    job.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    if job.exists():
        raise MaintenanceError("job already exists; inspect persisted phase, never automatically resume erase")
    lock = open(job.parent / "maintenance.lock", "a+b")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if job.exists():
        lock.close()
        raise MaintenanceError("job appeared while acquiring lock; do not overwrite prior evidence")
    state = {"job": job.name, "started_unix": time.time(), "success": False}

    def stage(name, **extra):
        state.update(phase=name, updated_unix=time.time(), **extra)
        durable_json(job, state)

    up = None
    erase_started = False
    try:
        stage("UPLOAD_STAGED_ON_NX")
        manifest = trusted_manifest(args.manifest)
        desc, image = validate_package(args.package, manifest)
        module = load_uploader(args.uploader, manifest["uploader_sha256"])
        # Use already bounded/validated bytes: no second path reopen/decompression
        # between admission and programming (TOCTOU prevention).
        fw = module.firmware.__new__(module.firmware)
        fw.desc = desc
        fw.image = bytearray(image + b"\xff" * (-len(image) % 4))
        stage("IMAGE_VALIDATED", firmware=manifest["firmware_commit"], package_sha256=manifest["package_sha256"])
        receipt = Path(args.receipt).read_bytes()
        if cancel_requested:
            raise MaintenanceError("cancelled before reboot")
        if not application_usb_present(manifest):
            raise MaintenanceError("commissioned application USB endpoint is absent; do not reboot")
        with Client(args.host, args.key, args.port) as client:
            info = client.info()
            if info.get("api") != "1" or info.get("board") != str(BOARD) or info.get("dds") != DDS_TAG:
                raise MaintenanceError("application capability/contract mismatch")
            client.prepare(receipt)
            stage("MAINTENANCE_LATCH_PERSISTED")
            if cancel_requested:
                raise MaintenanceError("cancelled; maintenance remains latched")
            if not application_usb_present(manifest):
                raise MaintenanceError("application USB disconnected; do not reboot")
            client.request(7, bytes.fromhex(manifest["package_sha256"]), timeout=10)
        stage("WAITING_FOR_USB_BOOTLOADER")
        deadline = time.monotonic() + 40
        device = None
        while time.monotonic() < deadline:
            if cancel_requested:
                raise MaintenanceError("cancelled before erase; inspect bootloader/application state")
            device = find_bootloader(manifest)
            if device:
                break
            time.sleep(0.25)
        if device is None:
            raise MaintenanceError("commissioned USB bootloader did not enumerate")
        up = module.uploader(device, 115200, [921600])
        up.port.write_timeout = 3
        claim_usb_port(up.port)
        verify_bootloader(up, manifest, len(fw.image))
        stage("BOOTLOADER_IDENTITY_VERIFIED")
        if cancel_requested:
            raise MaintenanceError("cancelled before erase")
        erase_started = True
        write_application(up, fw, stage)
        # Intentionally NOT success. NX must verify expected firmware revision,
        # matched px4_msgs, fresh DDS/timesync/Hybrid/actuator state, then explicitly
        # authorize Exit. No heartbeat-only or elapsed-time acceptance.
        stage("AWAITING_APPLICATION_AND_DDS_HEALTH", cancel_requested=cancel_requested)
    except Exception as exc:
        stage("RECOVERY_REQUIRED" if erase_started else "FAILED_BEFORE_ERASE", error=str(exc),
              automatic_rollback=False, maintenance_may_be_latched=True)
        raise
    finally:
        if up is not None:
            up.close()
        lock.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "manifest", "uploader", "job", "receipt", "key"):
        parser.add_argument("--" + name, required=True, type=Path)
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", default=15000, type=int)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
