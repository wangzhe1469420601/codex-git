"""Durable, single-write application upgrades. This module never opens a port."""
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import time
import zlib

VERSION = '1.0.0'
SECRET_KEYS = {'token', 'session', 'session_id', 'req', 'press_id'}


class UpgradeError(RuntimeError):
    pass


def sha256(value):
    return hashlib.sha256(value).hexdigest()


def redact(value):
    if isinstance(value, dict):
        return {k: redact(v) for k, v in value.items() if k not in SECRET_KEYS}
    if isinstance(value, list):
        return [redact(v) for v in value]
    return value


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def write_json(path, value):
    """Flush the checkpoint before performing the side effect it describes."""
    path = Path(path)
    temporary = path.with_suffix(path.suffix+'.tmp')
    with temporary.open('w', encoding='utf-8', newline='\n') as stream:
        json.dump(redact(value), stream, ensure_ascii=False, indent=2)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


@contextmanager
def run_lock(folder):
    """OS releases this lock after a crash; the file itself may safely remain."""
    stream = (folder/'run.lock').open('a+b')
    locked = False
    try:
        if stream.tell() == 0:
            stream.write(b'0')
            stream.flush()
        stream.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            locked = True
        except OSError as exc:
            raise UpgradeError('This run is already active; no device access') from exc
        yield
    finally:
        if locked:
            stream.seek(0)
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream.fileno(), fcntl.LOCK_UN)
        stream.close()


@dataclass
class Bundle:
    current: bytes
    image: bytes
    layout: dict
    identity: dict
    version: str
    bindings: dict

    @property
    def build(self):
        return 'roarm-servo-console-'+self.version

    @property
    def fingerprint(self):
        value = dict(tool_version=VERSION, image_sha256=sha256(self.image),
                     baseline_sha256=sha256(self.current), layout=self.layout,
                     identity=self.identity, version=self.version, bindings=self.bindings)
        return sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode())

    def validate(self):
        offset = self.layout.get('write_offset')
        covered = self.layout.get('erase_covered_bytes')
        if (type(offset) is not int or type(covered) is not int or offset <= 0
                or offset % 4096 or covered % 4096 or not 0 < len(self.image) <= covered
                or offset+covered > len(self.current)):
            raise UpgradeError('Invalid application layout')


def export_public(folder, state):
    public = folder/'public'
    public.mkdir(exist_ok=True)
    for name in state['attempt_reports']:
        if not isinstance(name, str) or not re.fullmatch(r'attempts/[0-9]{4,}\.json', name):
            raise UpgradeError('Only numbered attempt JSON files may be archived')
        source = (folder/name).resolve()
        if not source.is_relative_to((folder/'attempts').resolve()):
            raise UpgradeError('Attempt path escapes its directory')
        target = public/name
        target.parent.mkdir(exist_ok=True)
        content = (json.dumps(redact(read_json(source)),ensure_ascii=False,indent=2)+'\n').encode('utf-8')
        if target.exists() and target.read_bytes() != content:
            raise UpgradeError('Archived attempt changed')
        if not target.exists():
            target.write_bytes(content)
    write_json(public/'app-only-plan.json', read_json(folder/'app-only-plan.json'))
    write_json(public/'deployment-report.json', state)
    outcome = 'USB_VERIFIED' if state['passed'] else 'STOPPED'
    lines = [f'# Firmware upgrade {outcome}', '', f"Build: {state['build']}",
             f"Image SHA256: {state['image_sha256']}", f"Phase: {state['phase']}",
             f"Error: {state['error']}", f"Attempts: {len(state['attempt_reports'])}",
             'Powered motion acceptance: pending; USB verification does not prove arrival.', '']
    (public/'summary.md').write_text('\n'.join(lines), encoding='utf-8')


def execute(bundle, folder, device, *, prepared=False, acknowledged=False,
            resume=False, full_backup_read=False, progress=None):
    if not prepared or not acknowledged:
        raise UpgradeError('Current operation requires supported arm, 12V off, USB retained and power-return acknowledgement')
    bundle.validate()
    folder = Path(folder)
    if resume:
        if not folder.is_dir():
            raise UpgradeError('Unknown run directory')
    else:
        folder.mkdir(parents=True, exist_ok=False)
    with run_lock(folder):
        return _execute_locked(bundle, folder, device, resume, full_backup_read, progress)


def _execute_locked(bundle, folder, device, resume, full_backup_read, progress):
    state_path = folder/'state.json'
    if resume:
        state = read_json(state_path)
        if (state.get('fingerprint') != bundle.fingerprint or state.get('passed')
                or state.get('write_completed') is not True or state.get('reset_attempted') is not False
                or state.get('phase') not in ('verify_app', 'verify_outside')
                or state.get('readback_verified') is True and state.get('outside_app_unchanged') is True):
            raise UpgradeError('Only a fully written, bound image with interrupted verification and no reset attempt can resume')
        backup = (folder/'private-preupdate/full-flash.bin').read_bytes()
        if backup != bundle.current or sha256(backup) != state.get('preupdate_backup_sha256'):
            raise UpgradeError('Original backup changed; no device access')
        if read_json(folder/'app-only-plan.json') != bundle.layout:
            raise UpgradeError('Stored plan changed; no device access')
        previous = folder/f"attempts/{state['attempt_number']:04d}.json"
        if not previous.exists():
            interrupted = dict(state, passed=False, error='Interrupted process; last checkpoint only')
            write_json(previous, interrupted)
        previous_report = read_json(previous)
        if (previous_report.get('fingerprint') != bundle.fingerprint
                or previous_report.get('attempt_number') != state['attempt_number']
                or previous_report.get('reset_attempted') is not False):
            raise UpgradeError('Previous attempt evidence does not match this resumable run')
        previous_name = previous.relative_to(folder).as_posix()
        if previous_name not in state['attempt_reports']:
            state['attempt_reports'].append(previous_name)
        # The attempt file may have reached disk before the final state update.
        state['initial_readback_error'] = (state.get('initial_readback_error')
            or previous_report.get('error') or state.get('error') or 'Interrupted verification')
        write_json(state_path, state)
        state['attempt_number'] += 1
        # Resume always repeats both reads and can never reach the writer branch.
        state.update(readback_verified=False, outside_app_unchanged=False)
    else:
        (folder/'attempts').mkdir()
        (folder/'private-preupdate').mkdir()
        write_json(folder/'app-only-plan.json', bundle.layout)
        state = dict(schema=1, tool_version=VERSION, created_utc=datetime.now(timezone.utc).isoformat(),
                     fingerprint=bundle.fingerprint, inputs=bundle.bindings,
                     build=bundle.build, image_sha256=sha256(bundle.image),
                     supply_mode='usb_only', site_confirmed=True, phase='prepared', passed=False,
                     flash_may_have_been_modified=False, write_completed=False, reset_attempted=False,
                     readback_verified=False, outside_app_unchanged=False, rebooted=False,
                     usb_boot_verified=False, transport_closed=False, host_servo_write_commands=0,
                     flash_write_passes=0, additional_flash_writes=0, completed_blocks=0,
                     attempt_number=1, attempt_reports=[], initial_readback_error=None,
                     power_return_verification='pending_user_power_return')
    state.update(error=None, close_error=None, transport_closed=False, verification_only=resume)
    state['attempt_started_utc'] = datetime.now(timezone.utc).isoformat()
    state['events'] = []
    began = time.monotonic()

    def checkpoint(phase=None, **updates):
        if phase:
            state['phase'] = phase
            state['events'].append(dict(phase=phase, elapsed_seconds=round(time.monotonic()-began, 3)))
        state.update(updates)
        write_json(state_path, state)
        if progress and phase:
            progress(phase)

    offset, covered = bundle.layout['write_offset'], bundle.layout['erase_covered_bytes']
    expected = bundle.image+b'\xff'*(covered-len(bundle.image))
    try:
        checkpoint('verify_app' if resume else 'preflight')
        before = device.open(resume)
        if before is not None:
            checkpoint(pre_update_state=redact(before))
        device.connect()
        if not resume:
            checkpoint('baseline')
            device.change_baud(921600)
            actual_md5 = device.flash_md5sum(0, len(bundle.current)).lower()
            expected_md5 = hashlib.md5(bundle.current).hexdigest()
            checkpoint(device_full_flash_md5=actual_md5, expected_full_flash_md5=expected_md5)
            if actual_md5 != expected_md5:
                raise UpgradeError('Device full-flash checksum differs from verified baseline; no write')
            if full_backup_read:
                actual = device.read_flash(0, len(bundle.current))
                if actual != bundle.current:
                    raise UpgradeError('Downloaded full-flash backup differs; no write')
                origin = 'fresh_full_flash_read'
            else:
                actual = bundle.current
                origin = 'verified_local_baseline_device_md5'
            with (folder/'private-preupdate/full-flash.bin').open('xb') as stream:
                stream.write(actual)
                stream.flush()
                os.fsync(stream.fileno())
            if (folder/'private-preupdate/full-flash.bin').read_bytes() != actual:
                raise UpgradeError('Saved baseline backup mismatch; no write')
            checkpoint(preupdate_backup_sha256=sha256(actual), backup_origin=origin)
            compressed = zlib.compress(bundle.image, 9)
            checkpoint('write', flash_may_have_been_modified=True, flash_write_passes=1)
            blocks = device.flash_defl_begin(len(bundle.image), len(compressed), offset)
            expected_blocks = (len(compressed)+device.FLASH_WRITE_SIZE-1)//device.FLASH_WRITE_SIZE
            if type(blocks) is not int or blocks != expected_blocks:
                raise UpgradeError('Invalid write block count; no retry')
            for index in range(blocks):
                device.flash_defl_block(compressed[index*device.FLASH_WRITE_SIZE:(index+1)*device.FLASH_WRITE_SIZE], index)
                checkpoint(completed_blocks=index+1, expected_blocks=blocks)
            checkpoint('verify_app', write_completed=True)
        device.change_baud(115200)
        actual = device.read_flash(offset, covered)
        if actual != expected:
            raise UpgradeError(f'Application readback mismatch: expected {covered} bytes, received {len(actual)}; no reset')
        checkpoint('verify_outside', readback_verified=True, readback_sha256=sha256(actual))
        for start, end in ((0, offset), (offset+covered, len(bundle.current))):
            if end > start and device.flash_md5sum(start, end-start).lower() != hashlib.md5(bundle.current[start:end]).hexdigest():
                raise UpgradeError('Outside-app checksum mismatch; no reset')
        checkpoint('reset', outside_app_unchanged=True, reset_attempted=True)
        device.hard_reset()
        checkpoint('usb_boot', rebooted=True)
        after = device.verify_boot()
        checkpoint(post_update_state=redact(after), usb_boot_verified=True)
    except BaseException as exc:
        state['error'] = type(exc).__name__+': '+str(exc)
    finally:
        try:
            device.close()
            state['transport_closed'] = True
        except BaseException as exc:
            state['close_error'] = type(exc).__name__+': '+str(exc)
            state['error'] = state['error'] or state['close_error']
        state['passed'] = (state['error'] is None and state['usb_boot_verified']
                           and state['readback_verified'] and state['outside_app_unchanged']
                           and state['transport_closed'])
        state['hardware_verified'] = state['passed']
        state['elapsed_seconds'] = round(time.monotonic()-began, 3)
        state['completed_utc'] = datetime.now(timezone.utc).isoformat()
        attempt = f"attempts/{state['attempt_number']:04d}.json"
        if (folder/attempt).exists():
            raise UpgradeError('Attempt evidence already exists; refusing overwrite')
        state['attempt_reports'].append(attempt)
        write_json(folder/attempt, state)
        write_json(state_path, state)
        write_json(folder/'deployment-report.json', state)
        try:
            export_public(folder, state)
        except BaseException as exc:
            state.update(passed=False, archive_error=type(exc).__name__+': '+str(exc))
            state['error'] = state['error'] or state['archive_error']
            write_json(state_path, state)
            write_json(folder/'deployment-report.json', state)
            public_report = folder/'public/deployment-report.json'
            if public_report.exists():
                write_json(public_report, state)
            raise
    return state
