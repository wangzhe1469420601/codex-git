"""Transactional application-only adapter called by the unified upgrade entry.

Plan is file-only. Hardware requires current preparation and acknowledgement.
Verify can only complete an already-written, source-bound, unreset application.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import sys
import time
import uuid
import zlib

SCHEMA = "arm-rebuild-upgrade/1"
FLASH_BYTES, APP_OFFSET, APP_BYTES = 16 * 1024 * 1024, 0x10000, 0x140000
MAC = "e0:8c:fe:26:5c:d8"
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from desktop.protocol import HOME_HASH, validate_home_identity
HOST_SOURCES = ("tools/rebuild_upgrade_adapter.py", "desktop/__init__.py", "desktop/protocol.py", "desktop/transport.py")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def redact(value):
    if isinstance(value, dict):
        return {key: redact(item) for key, item in value.items() if key not in {"session_id", "token", "session", "press_id"}}
    if isinstance(value, (tuple, list)):
        return [redact(item) for item in value]
    return value


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(redact(value), stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def child(root, relative):
    if not isinstance(relative, str) or Path(relative).is_absolute() or ".." in Path(relative).parts:
        raise ValueError("Invalid bound source path")
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError("Source path escapes project")
    return path


@contextmanager
def run_lock(folder):
    with (folder / "run.lock").open("a+b") as stream:
        if stream.tell() == 0:
            stream.write(b"0")
            stream.flush()
        stream.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            stream.seek(0)
            if os.name == "nt":
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


@dataclass(frozen=True)
class Plan:
    release_path: Path
    root: Path
    release: dict
    image: bytes
    partitions: bytes
    fingerprint: str

    @property
    def version(self): return self.release["version"]
    @property
    def erase_end(self): return APP_OFFSET + ((len(self.image) + 4095) // 4096) * 4096
    @property
    def covered(self): return self.erase_end - APP_OFFSET

    def summary(self):
        return {"schema": SCHEMA, "hardware_accessed": False, "firmware_version": self.version,
                "previous_version": self.release["previous"]["version"], "image_bytes": len(self.image),
                "image_sha256": digest(self.image), "application_offset": APP_OFFSET,
                "erase_end_exclusive": self.erase_end, "readback_bytes": self.covered,
                "fingerprint": self.fingerprint, "oled_expected_version": self.version,
                "oled_physical_verified": False, "real_motion_accepted": False}


def load_release(path):
    path = Path(path).resolve()
    release = read_json(path)
    if release.get("schema") != SCHEMA:
        raise ValueError("Unsupported rebuild upgrade release")
    root = Path(release["project_root"]).resolve()
    version = release["version"]
    previous = release["previous"]
    validate_home_identity(previous.get('home_identity'))
    if not re.fullmatch(r"2\.0\.0-rc\.[1-9][0-9]*(?:-dev\.[1-9][0-9]*)?", version) or previous["version"] == version:
        raise ValueError("Invalid or already installed target version")
    if not re.fullmatch(r"COM[1-9][0-9]*", release.get("port", "")):
        raise ValueError("A specific Windows COM port is required")
    for relative in HOST_SOURCES:
        if digest(child(root, relative).read_bytes()) != release["host_sources"].get(relative):
            raise ValueError("Host source hash mismatch: " + relative)
    manifest_path = root / "firmware/artifacts/manifest.json"
    if digest(manifest_path.read_bytes()) != release["artifact_manifest_sha256"]:
        raise ValueError("Artifact manifest hash mismatch")
    manifest = read_json(manifest_path)
    if (manifest.get("version") != version or manifest.get("protocol") != "arm-rebuild/1"
            or manifest.get("home_sha256") != HOME_HASH or manifest.get("built_application_offset") != "0x10000"
            or manifest.get("oled", {}).get("version_source") != "arm::VERSION"):
        raise ValueError("Firmware version, saved pose, layout or OLED declaration mismatch")
    for source in manifest["sources"]:
        if digest(child(root, source["path"]).read_bytes()) != source["sha256"]:
            raise ValueError("Firmware source hash mismatch: " + source["path"])
    image = (root / "firmware/artifacts/firmware.bin").read_bytes()
    item = next(entry for entry in manifest["files"] if entry["name"] == "firmware.bin")
    if (not image or image[0] != 0xE9 or len(image) > APP_BYTES or len(image) != release["image_bytes"]
            or item["bytes"] != len(image) or item["sha256"] != digest(image) or release["image_sha256"] != digest(image)):
        raise ValueError("Application image integrity mismatch")
    if (type(previous.get("image_bytes")) is not int or not 0 < previous["image_bytes"] <= APP_BYTES
            or not re.fullmatch(r"[0-9a-f]{64}", previous.get("image_sha256", ""))):
        raise ValueError("Missing previous application integrity binding")
    partitions = child(root, release["partitions"]["path"]).read_bytes()
    if not partitions or len(partitions) > 0x1000 or digest(partitions) != release["partitions"]["sha256"]:
        raise ValueError("Partition table hash mismatch")
    return Plan(path, root, release, image, partitions, digest(path.read_bytes()))


def validate_prefix(prefix, partitions):
    if len(prefix) != APP_OFFSET or prefix[0x8000:0x8000+len(partitions)] != partitions:
        raise ValueError("Partition table differs from bound image layout")
    sequences = []
    for offset in (0xE000, 0xF000):
        record = prefix[offset:offset+32]
        sequence = struct.unpack_from("<I", record)[0]
        crc = struct.unpack_from("<I", record, 28)[0]
        if sequence not in (0, 0xFFFFFFFF) and crc == zlib.crc32(record[:4], 0xFFFFFFFF):
            sequences.append(sequence)
    if not sequences or (max(sequences)-1) % 2 != 0:
        raise ValueError("Application slot 0 is not the selected OTA slot")


class RebuildDevice:
    def __init__(self, plan):
        self.plan, self.esp, self.transport = plan, None, None
        self.resume_baud = 115200

    def _transport(self, *, previous_home=False):
        if str(self.plan.root) not in sys.path:
            sys.path.insert(0, str(self.plan.root))
        from desktop.transport import SerialTransport
        return SerialTransport(self.plan.release["port"],read_only_home_identity=self.plan.release['previous']['home_identity']) if previous_home else SerialTransport(self.plan.release["port"])

    def preflight(self):
        from serial.tools import list_ports
        ports = [port for port in list_ports.comports() if port.device.upper() == self.plan.release["port"]]
        if len(ports) != 1 or ports[0].vid != 0x10C4 or ports[0].pid != 0xEA60:
            raise RuntimeError("Selected port is not the registered CP210x adapter")
        link = self._transport(previous_home=True)
        try:
            link.open()
            link.request("hello")
            status = link.request("status")
            if (status["firmware"] != self.plan.release["previous"]["version"] or status["board"] != "RoArm-M2"
                    or status["home_hash"] != self.plan.release['previous']['home_identity']['home_hash']):
                raise RuntimeError("Current board identity, version or saved HOME mismatch")
            if (status["powered"] or not 0 <= status["supply_mv"] < 1000 or status["lease"]
                    or status["state"] != "waiting_power"):
                raise RuntimeError("12V power present or active control lease; no reset")
            return redact(status)
        finally:
            link.close()

    def connect(self, resume=False):
        sys.path.insert(0, str(Path.home() / ".platformio/packages/tool-esptoolpy"))
        import esptool
        import esptool.loader
        from esptool.targets.esp32 import ESP32ROM
        if esptool.__version__ != "4.5.1":
            raise RuntimeError("This adapter requires the verified esptool 4.5.1")
        esptool.loader.WRITE_BLOCK_ATTEMPTS = 1
        self.transport = self._transport()
        self.transport.open()
        self.transport._serial.baudrate = self.resume_baud if resume else 115200
        rom = ESP32ROM(self.transport._serial, self.resume_baud if resume else 115200)
        rom.connect(mode="no_reset" if resume else "default_reset", attempts=1)
        if (":".join(f"{v:02x}" for v in rom.read_mac()) != MAC or rom.get_chip_description() != "ESP32-D0WD-V3 (revision v3.1)"
                or rom.get_chip_revision() != 301 or rom.get_flash_encryption_enabled() or rom.get_secure_boot_enabled()):
            raise RuntimeError("Unexpected chip identity or security configuration")
        if resume:
            if not rom.sync_stub_detected:
                raise RuntimeError("Verification resume requires the existing stub; no reset or upload attempted")
            self.esp = rom.STUB_CLASS(rom)
        else:
            self.esp = rom.run_stub()
        if (self.esp.flash_id() >> 16) & 255 != 0x18:
            raise RuntimeError("Physical flash is not 16 MB")
        self.esp.flash_set_parameters(FLASH_BYTES)

    @property
    def FLASH_WRITE_SIZE(self): return self.esp.FLASH_WRITE_SIZE
    def change_baud(self, baud): self.esp.change_baud(baud)
    def read_flash(self, offset, size): return self.esp.read_flash(offset, size)
    def flash_md5sum(self, offset, size): return self.esp.flash_md5sum(offset, size)
    def flash_defl_begin(self, size, compressed, offset): return self.esp.flash_defl_begin(size, compressed, offset)
    def flash_defl_block(self, data, index): self.esp.flash_defl_block(data, index)
    def hard_reset(self): self.esp.hard_reset()

    def verify_boot(self):
        self.close()
        time.sleep(1.5)
        link = self._transport()
        try:
            link.open()
            link._serial.reset_input_buffer()
            link.request("hello")
            status = link.request("status")
            if (status["firmware"] != self.plan.version or status["home_hash"] != HOME_HASH
                    or status["powered"] or status["supply_mv"] >= 1000 or status["lease"]
                    or status["state"] != "waiting_power" or status["target_writes"] != 0
                    or status["hold_writes"] != 0 or status["startup_attempts"] != 0):
                raise RuntimeError("Post-update USB version, saved HOME, no-power or zero-write verification failed")
            return redact(status)
        finally:
            link.close()

    def close(self):
        if self.transport is not None:
            self.transport.close()
            self.transport = None


def export_public(folder, state):
    public = folder / "public"
    public.mkdir(exist_ok=True)
    (public / "attempts").mkdir(exist_ok=True)
    for number in range(1, state["attempt_number"]+1):
        source = folder / "attempts" / f"{number:04d}.json"
        target = public / "attempts" / source.name
        content = (json.dumps(redact(read_json(source)), indent=2, ensure_ascii=False) + "\n").encode("utf-8")
        if target.exists() and target.read_bytes() != content:
            raise ValueError("Published attempt evidence changed")
        if not target.exists(): target.write_bytes(content)
    write_json(public / "deployment-report.json", state)
    write_json(public / "app-only-plan.json", read_json(folder / "app-only-plan.json"))


def execute(plan, folder, device, *, prepared=False, acknowledged=False, resume=False, full_backup_read=False):
    if not prepared or not acknowledged:
        raise ValueError("Current physical preparation and power-return acknowledgement are required")
    folder = Path(folder).resolve()
    if not resume:
        folder.mkdir(parents=True, exist_ok=False)
    elif not folder.is_dir():
        raise ValueError("Cannot resume an unknown run")
    with run_lock(folder):
        return _execute(plan, folder, device, resume, full_backup_read)


def _execute(plan, folder, device, resume, full_backup_read):
    state_path = folder / "state.json"
    if resume:
        state = read_json(state_path)
        if (state.get("schema") != SCHEMA or state.get("fingerprint") != plan.fingerprint
                or state.get("passed") or not state.get("write_completed") or state.get("reset_attempted")
                or state.get("phase") not in {"verify_app", "verify_outside"}):
            raise ValueError("Cannot resume: need a bound fully written image with unfinished verification and no reset")
        for name in ("prefix.bin", "overwritten-app.bin"):
            if digest((folder / "private-preupdate" / name).read_bytes()) != state["backup_hashes"][name]:
                raise ValueError("Original backup changed; cannot resume")
        if read_json(folder / "app-only-plan.json") != plan.summary():
            raise ValueError("Stored plan changed; cannot resume")
        prior_path = folder / "attempts" / f"{state['attempt_number']:04d}.json"
        if not prior_path.exists():
            write_json(prior_path, {**state, "passed": False, "error": "Interrupted process; last checkpoint only"})
        prior = read_json(prior_path)
        if prior.get("fingerprint") != plan.fingerprint or prior.get("reset_attempted"):
            raise ValueError("Prior attempt is not bound to this resumable run")
        state["initial_readback_error"] = state.get("initial_readback_error") or prior.get("error") or "Interrupted verification"
        state["attempt_number"] += 1
        state.update(readback_verified=False, outside_app_unchanged=False)
    else:
        (folder / "private-preupdate").mkdir()
        (folder / "attempts").mkdir()
        write_json(folder / "app-only-plan.json", plan.summary())
        state = {"schema": SCHEMA, "release_path": str(plan.release_path), "fingerprint": plan.fingerprint,
                 "version": plan.version, "image_sha256": digest(plan.image), "phase": "prepared", "passed": False,
                 "write_completed": False, "reset_attempted": False, "readback_verified": False,
                 "outside_app_unchanged": False, "usb_boot_verified": False, "attempt_number": 1,
                 "initial_readback_error": None, "flash_write_passes": 0, "completed_blocks": 0,
                 "host_servo_write_commands": 0, "oled_expected_version": plan.version, "oled_physical_verified": False,
                 "real_motion_accepted": False, "last_known_baud": 115200}
    state.update(error=None, passed=False, transport_closed=False, verification_only=resume)
    began = time.monotonic()
    state["attempt_started_utc"] = datetime.now(timezone.utc).isoformat()
    def checkpoint(phase=None, **values):
        if phase: state["phase"] = phase
        state.update(values)
        write_json(state_path, state)
    try:
        if not resume:
            checkpoint("preflight")
            checkpoint(pre_update_state=redact(device.preflight()))
        device.resume_baud = state["last_known_baud"]
        device.connect(resume=resume)
        if not resume:
            checkpoint("baseline")
            device.change_baud(921600)
            checkpoint(last_known_baud=921600)
            prefix = device.read_flash(0, APP_OFFSET)
            validate_prefix(prefix, plan.partitions)
            previous = device.read_flash(APP_OFFSET, plan.release["previous"]["image_bytes"])
            if digest(previous) != plan.release["previous"]["image_sha256"]:
                raise RuntimeError("Current application differs from the bound previous image; no write")
            originals = {"prefix.bin": prefix, "overwritten-app.bin": device.read_flash(APP_OFFSET, plan.covered)}
            if len(originals["overwritten-app.bin"]) != plan.covered:
                raise RuntimeError("Incomplete original application backup; no write")
            hashes = {}
            for name, data in originals.items():
                target = folder / "private-preupdate" / name
                with target.open("xb") as stream:
                    stream.write(data); stream.flush(); os.fsync(stream.fileno())
                hashes[name] = digest(data)
                if digest(target.read_bytes()) != hashes[name]: raise RuntimeError("Saved backup mismatch; no write")
            suffix = device.flash_md5sum(plan.erase_end, FLASH_BYTES-plan.erase_end).lower()
            if not re.fullmatch(r"[0-9a-f]{32}", suffix): raise RuntimeError("Invalid outside-application checksum")
            checkpoint(backup_hashes=hashes, suffix_md5=suffix, snapshot_completed=True)
            if full_backup_read:
                data = device.read_flash(0, FLASH_BYTES)
                if len(data) != FLASH_BYTES or data[:APP_OFFSET] != prefix:
                    raise RuntimeError("Full backup read was incomplete")
                (folder / "private-preupdate/full-flash.bin").write_bytes(data)
                checkpoint(full_backup_sha256=digest(data))
            compressed = zlib.compress(plan.image, 9)
            checkpoint("write", flash_may_have_been_modified=True, flash_write_passes=1)
            count = device.flash_defl_begin(len(plan.image), len(compressed), APP_OFFSET)
            expected_count = (len(compressed) + device.FLASH_WRITE_SIZE-1)//device.FLASH_WRITE_SIZE
            if type(count) is not int or count != expected_count:
                raise RuntimeError("Unexpected flash block count; no retry")
            for index in range(count):
                device.flash_defl_block(compressed[index*device.FLASH_WRITE_SIZE:(index+1)*device.FLASH_WRITE_SIZE], index)
                checkpoint(completed_blocks=index+1, expected_blocks=count)
            checkpoint("verify_app", write_completed=True)
        device.change_baud(115200)
        checkpoint("verify_app", last_known_baud=115200)
        expected = plan.image + b"\xff" * (plan.covered-len(plan.image))
        actual = device.read_flash(APP_OFFSET, plan.covered)
        if actual != expected: raise RuntimeError("Complete application readback mismatch; no reset")
        checkpoint("verify_outside", readback_verified=True, readback_sha256=digest(actual))
        if (digest(device.read_flash(0, APP_OFFSET)) != state["backup_hashes"]["prefix.bin"]
                or device.flash_md5sum(plan.erase_end, FLASH_BYTES-plan.erase_end).lower() != state["suffix_md5"]):
            raise RuntimeError("Outside-application data changed; no reset")
        checkpoint("reset", outside_app_unchanged=True, reset_attempted=True)
        device.hard_reset()
        checkpoint("usb_boot", rebooted=True)
        checkpoint(post_update_state=redact(device.verify_boot()), usb_boot_verified=True)
    except BaseException as exc:
        state["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        try:
            device.close()
            state["transport_closed"] = True
        except BaseException as exc:
            state["error"] = state["error"] or f"Close failure: {exc}"
        state["passed"] = not state["error"] and state["usb_boot_verified"] and state["transport_closed"]
        state["elapsed_seconds"] = round(time.monotonic()-began, 3)
        attempt = folder / "attempts" / f"{state['attempt_number']:04d}.json"
        if attempt.exists(): raise ValueError("Attempt evidence exists; refusing overwrite")
        write_json(attempt, state)
        write_json(state_path, state)
        write_json(folder / "deployment-report.json", state)
        try:
            export_public(folder, state)
        except BaseException as exc:
            state.update(passed=False, archive_error=str(exc))
            write_json(state_path, state)
            write_json(folder / "deployment-report.json", state)
            if (folder / "public/deployment-report.json").exists():
                write_json(folder / "public/deployment-report.json", state)
            raise
    return state


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("plan", "run", "verify", "status"))
    parser.add_argument("--release", type=Path, required=True)
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--runs-root", type=Path, required=True)
    parser.add_argument("--prepared-usb-only", action="store_true")
    parser.add_argument("--acknowledge-power-return-motion", action="store_true")
    parser.add_argument("--full-backup-read", action="store_true")
    args = parser.parse_args(argv)
    try:
        if args.action in {"run", "verify"} and not (args.prepared_usb_only and args.acknowledge_power_return_motion):
            raise ValueError("Current physical preparation flags required")
        folder = args.run_dir.resolve() if args.run_dir else None
        if folder and not folder.is_relative_to(args.runs_root.resolve()): raise ValueError("Run path escapes configured root")
        if args.action in {"verify", "status"} and folder is None: raise ValueError("Run directory required")
        if args.action == "status":
            print(json.dumps(read_json(folder / "state.json"), indent=2))
            return 0
        plan = load_release(args.release)
        if args.action == "plan":
            print(json.dumps(plan.summary(), indent=2))
            return 0
        folder = folder or args.runs_root / (plan.version + "-" + datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:6])
        result = execute(plan, folder, RebuildDevice(plan), prepared=args.prepared_usb_only,
                         acknowledged=args.acknowledge_power_return_motion, resume=args.action == "verify",
                         full_backup_read=args.full_backup_read)
        print(json.dumps({**result, "run_dir": str(folder)}, indent=2))
        return 0 if result["passed"] else 1
    except (Exception, KeyboardInterrupt) as exc:
        print(json.dumps({"passed": False, "error": f"{type(exc).__name__}: {exc}"}), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
