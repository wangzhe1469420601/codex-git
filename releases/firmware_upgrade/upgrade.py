"""Reusable firmware upgrade CLI. With no action, perform file-only planning."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import uuid

from device import Device, inside, load_bundle
from pipeline import VERSION, UpgradeError, execute, read_json

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT/'work/robot_control/firmware-upgrades'
DEFAULT_RELEASE = ROOT/'releases/2026-11-28.json'


def report_summary(report, folder):
    keys = ('passed', 'build', 'phase', 'error', 'initial_readback_error',
            'write_completed', 'readback_verified', 'outside_app_unchanged',
            'rebooted', 'usb_boot_verified', 'transport_closed', 'elapsed_seconds',
            'backup_origin', 'attempt_number', 'power_return_verification')
    result = {key:report.get(key) for key in keys}
    result.update(run_dir=str(folder), public_evidence=str(folder/'public'))
    result['next_action'] = ('confirm_physical_conditions_before_power_return' if report.get('passed')
                             else 'inspect_recorded_failure; never_repeat_write_automatically')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', choices=('plan', 'run', 'verify', 'status'), default='plan')
    parser.add_argument('--release', type=Path, default=DEFAULT_RELEASE)
    parser.add_argument('--run-dir', type=Path)
    parser.add_argument('--prepared-usb-only', action='store_true')
    parser.add_argument('--acknowledge-power-return-motion', action='store_true')
    parser.add_argument('--full-backup-read', action='store_true')
    args = parser.parse_args(argv)
    try:
        folder = inside(RUNS, args.run_dir) if args.run_dir else None
        if args.action in ('verify', 'status') and folder is None:
            raise UpgradeError('--run-dir is required for '+args.action)
        if args.action == 'status':
            print(json.dumps(report_summary(read_json(folder/'state.json'), folder), indent=2))
            return 0
        if args.action in ('run', 'verify') and not (args.prepared_usb_only and args.acknowledge_power_return_motion):
            raise UpgradeError('Hardware execution requires both current preparation flags; plan is always offline')
        if args.action == 'verify':
            prior = read_json(folder/'state.json')
            release_path = ROOT/prior['inputs']['release_relative']
        else:
            release_path = args.release if args.release.is_absolute() else ROOT/args.release
        bundle, module, release = load_bundle(ROOT, release_path)
        already_installed = release['firmware'].get('currently_installed') == bundle.version
        if args.action == 'plan':
            print(json.dumps(dict(tool_version=VERSION, hardware_accessed=False,
                build=bundle.build, previous_build=bundle.layout.get('previous_build'),
                recorded_installed=release['firmware'].get('currently_installed'),
                already_installed=already_installed, run_allowed_by_release=not already_installed,
                image_sha256=bundle.layout['image_sha256'], image_bytes=len(bundle.image),
                baseline_bytes=len(bundle.current), app_readback_bytes=bundle.layout['erase_covered_bytes'],
                app_readback_baud=115200, backup_mode='fresh_full_flash_read' if args.full_backup_read
                    else 'verified_local_baseline_device_md5',
                fingerprint=bundle.fingerprint, runs_directory=str(RUNS)), indent=2))
            return 0
        if args.action == 'run' and already_installed:
            raise UpgradeError('Target is already recorded as installed; no repeat flash. Use a new reviewed release or verify an existing unfinished run')
        if folder is None:
            folder = RUNS/(bundle.version+'-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
        result = execute(bundle, folder, Device(module, bundle), prepared=args.prepared_usb_only,
                         acknowledged=args.acknowledge_power_return_motion, resume=args.action=='verify',
                         full_backup_read=args.full_backup_read,
                         progress=lambda phase: print('[upgrade] '+phase, flush=True))
        print(json.dumps(report_summary(result, folder), indent=2))
        return 0 if result['passed'] else 1
    except (Exception, KeyboardInterrupt) as exc:
        print(json.dumps(dict(passed=False, error=type(exc).__name__+': '+str(exc))), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
