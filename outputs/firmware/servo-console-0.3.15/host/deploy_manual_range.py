"""Offline by default. A confirmed USB-only app update preserves the OLED.

There are no servo target, torque, PID, deadband or home writes in this host.
After separately approved power return, firmware runs one complete saved-pose motion.
"""
import argparse
from datetime import datetime, timezone
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[2]
PREVIOUS = ROOT.parent/'servo-console-0.3.14'
APP = WORKSPACE/'outputs/robot_control/Arm-Studio-1.0'
# Never create bytecode caches in the immutable previous firmware trees.
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location('previous_continuous_deployment', PREVIOUS/'host/deploy_manual_range.py')
previous = importlib.util.module_from_spec(spec)
spec.loader.exec_module(previous)
helpers = previous.helpers
BUILD = 'roarm-servo-console-0.3.15'
EXPECTED_IMAGE = 'f68943b67da1aa56083a45ff18d5c54caa978ca2cab983df6495c952df6a4fa1'


def prepare():
    earlier, old_image, old_plan, _, identity = previous.prepare()
    report = json.loads((PREVIOUS/'evidence/deployment-usb-approved-20261129/deployment-report.json').read_text(encoding='utf-8'))
    if (report.get('image_sha256') != previous.EXPECTED_IMAGE or report.get('error') is not None
            or report.get('preupdate_backup_sha256') != helpers.sha256(earlier)
            or not all(report.get(k) is True for k in
                       ('readback_verified', 'outside_app_unchanged', 'rebooted', 'usb_boot_verified'))):
        raise RuntimeError('Verified installed 0.3.14 application and USB boot evidence required')
    post = report.get('post_update_state', {})
    if (post.get('build') != previous.BUILD or post.get('bus_writes') != 0
            or not exact_ints(post, {'protocol': 2, 'bus_writes': 0, 'continuous_watchdog_ms': 500,
                                    'continuous_max_speed_ticks_s': 100})
            or post.get('manual_continuous') is not True or post.get('continuous_active') is not False
            or post.get('readonly_servo_tuning') is not True
            or post.get('oled', {}).get('status') != 'ready'
            or post.get('oled', {}).get('error') != 'none'):
        raise RuntimeError('Installed 0.3.14 boot evidence is inconsistent')
    current = bytearray(earlier)
    offset, covered = old_plan['write_offset'], old_plan['erase_covered_bytes']
    current[offset:offset+covered] = old_image+b'\xff'*(covered-len(old_image))
    image = (ROOT/'artifacts/roarm-servo-console-0.3.15.bin').read_bytes()
    layout, rollback = helpers.plan(bytes(current), image, EXPECTED_IMAGE)
    layout.update(previous_build=previous.BUILD, candidate_build=BUILD,
                  supply_mode='usb_only', requires_supported_arm_and_12v_disconnected=True,
                  requires_wait_for_verified_update_before_reconnecting_12v=True,
                  after_reconnect_12v='single_full_saved_six_servo_target',
                  startup_target_ticks=[2044,2009,2087,2080,2562,2522],
                  startup_speed_ticks_s=80,startup_acceleration_raw=5,
                  startup_profile_storage='immutable_app_flash_no_nvs_writes',
                  startup_policy='voltage_cycle_full_target-v1',
                  startup_supply_policy='qualified_power_explicit_hold-v1',
                  requires_independent_physical_stop=True,
                  added_commands=[], startup_hold_arrival_tolerance_ticks=8,
                  manual_range_profile='roarm-gripper-a-factory-v1',
                  manual_range_defaults_enabled=False, manual_entry_policy='explicit_full_range-v1', legacy_motion_limits_changed=False,
                  manual_audit_policy='session_boundaries-v1',
                  manual_hold_recovery_policy='preserve_origins-v1',
                  wide_range_applies_only_to_explicit_continuous=True,
                  continuous_watchdog_ms=500, continuous_max_speed_ticks_s=100,
                  motion_limits_changed=False, pid_or_deadband_writes=False,
                  joint_limits_profile="roarm-observed-20261129-v1",
                  shoulder_elbow_limits={"12":[949,3071],"13":[1023,3151],"14":[512,3097]},
                  startup_bus_quiet_ms=20,startup_bus_quiet_timeout_ms=500,
                  startup_bus_drain_chunk_bytes=128,startup_bus_drain_limit_bytes=4096,
                  rom_handshake_config="host/settled-rom.cfg",
                  oled_preserved=True, deployed=False)
    return bytes(current), image, layout, rollback, identity


def require_preparation(execute, prepared, restart_acknowledged):
    if execute and not (prepared and restart_acknowledged):
        raise RuntimeError('Explicit support/12 V off/USB retained and automatic saved-pose motion acknowledgement required')


def workbench_idle():
    # Fail closed if a supposedly running application cannot report its state.
    for path in (APP/'data/runtime.json', APP/'dist/ArmStudio/data/runtime.json'):
        if not path.is_file():
            continue
        runtime = json.loads(path.read_text(encoding='utf-8'))
        if not runtime.get('running'):
            continue
        address = runtime.get('url', '')
        if not address.startswith('http://127.0.0.1:'):
            raise RuntimeError('Unexpected local workbench address')
        with urllib.request.urlopen(address+'/api/status', timeout=2) as response:
            state = json.load(response)['result']['control']
        if (state.get('connected') or state.get('session_id') or state.get('busy')
                or state.get('execution', {}).get('running')
                or state.get('continuous', {}).get('active') or state.get('continuous', {}).get('stopping')):
            raise RuntimeError('Workbench is active; no device was opened')


def exchange(link, command, request_id, session=None):
    if command not in (510, 520):
        raise RuntimeError('Deployment query allowlist violation')
    reply = link.exchange(dict(T=command, req=request_id), 5)
    if (not isinstance(reply, dict) or type(reply.get('req')) is not int
            or reply['req'] != request_id or type(reply.get('T')) is not int
            or reply['T'] != command*10+1 or type(reply.get('session')) is not int
            or not 0 <= reply['session'] <= 4294967295
            or session is not None and reply['session'] != session):
        raise RuntimeError('Deployment reply identity or session changed')
    return reply


def exact_ints(reply, expected):
    return all(type(reply.get(key)) is int and reply[key] == value for key, value in expected.items())


def verified_supply_off(reply):
    return (reply.get('state') == 'waiting_power' and reply.get('startup_home_phase') == 'waiting_power'
            and reply.get('startup_home_active') is False and reply.get('startup_power_off_verified') is True
            and reply.get('continuous_reason') == 'power_off'
            and type(reply.get('startup_power_mv')) is int and 0 <= reply['startup_power_mv'] <= 1000)


def preflight_usb(link):
    before = exchange(link, 510, 17100)
    if (before.get('ok') is not True or before.get('build') != previous.BUILD
            or before.get('home_active') is not False or before.get('state') == 'moving'
            or before.get('manual_continuous') is not True or before.get('continuous_active') is not False
            or not exact_ints(before, {'continuous_watchdog_ms': 500, 'continuous_max_speed_ticks_s': 100})
            or not exact_ints(before, {'protocol': 2, 'max_step_ticks': 10, 'max_from_start_ticks': 32})
            or before.get('startup_hold') is not True or before.get('homing') is not True or not verified_supply_off(before)
            or before.get('readonly_servo_tuning') is not True
            or type(before.get('bus_writes')) is not int or before['bus_writes'] < 0
            or before.get('oled', {}).get('status') != 'ready'
            or before.get('oled', {}).get('error') != 'none'):
        raise RuntimeError('Expected idle installed OLED firmware before update')
    absent = exchange(link, 520, 17101, before['session'])
    if not verified_supply_off(absent) or absent.get('ok') is not False or absent.get('feedback_valid') is not False:
        raise RuntimeError('Servo power is still present; no reset or write attempted')
    if not exact_ints(absent, {'bus_writes': before['bus_writes']}):
        raise RuntimeError('Servo writes changed during USB-only preflight; no reset attempted')
    return {key: value for key, value in before.items() if key not in {'req', 'session', 'token'}}


def verify_usb_boot(link):
    session = None
    for index in range(20):
        reply = exchange(link, 510, 17200+index, session)
        session = reply['session']
        if (reply.get('ok') is not True or reply.get('build') != BUILD
                or reply.get('state') != 'waiting_power'
                or reply.get('readonly_servo_tuning') is not True
                or reply.get('startup_hold') is not True or reply.get('homing') is not True
                or reply.get('home_active') is not False or reply.get('feedback_valid') is not False
                or reply.get('manual_continuous') is not True or reply.get('continuous_active') is not False
                or type(reply.get('startup_power_off_verified')) is not bool
                or reply.get('continuous_reason') != ('power_off' if reply['startup_power_off_verified'] else 'inactive')
                or reply.get('manual_entry_policy') != 'explicit_full_range-v1'
                or 'manual_fault' not in reply or reply['manual_fault'] is not None
                or reply.get('manual_range_control') is not True
                or reply.get('manual_range_profile') != 'roarm-gripper-a-factory-v1'
                or reply.get('joint_limits_profile') != 'roarm-observed-20261129-v1'
                or reply.get('saved_home_request_policy') != 'explicit_held_full_target-v1'
                or reply.get('startup_trigger') != 'power_cycle'
                or not exact_ints(reply,{'saved_home_request_id':0})
                or 'previous_startup_diagnostic' not in reply or reply['previous_startup_diagnostic'] is not None
                or reply.get('manual_audit_policy') != 'session_boundaries-v1'
                or reply.get('manual_hold_recovery') is not True
                or reply.get('manual_hold_recovery_policy') != 'preserve_origins-v1'
                or reply.get('manual_range_enabled') is not False
                or not exact_ints(reply, {'protocol': 2, 'bus_writes': 0, 'max_step_ticks': 10,
                                         'max_from_start_ticks': 32, 'continuous_watchdog_ms': 500,
                                         'continuous_max_speed_ticks_s': 100, 'continuous_axis': -1,
                                         'continuous_direction': 0})):
            raise RuntimeError('New firmware did not confirm USB-only state, capability and zero writes')
        if (reply.get('startup_supply_policy') != 'qualified_power_explicit_hold-v1'
                or reply.get('startup_power_qualified') is not False
                or reply.get('startup_supply_recovery_available') is not False):
            raise RuntimeError('Qualified supply recovery capability readback failed')
        if not exact_ints(reply.get('startup_diagnostic') or {}, {
                'fault_power_mv':-1,
                'bus_settle_ms':0,'bus_discarded_bytes':0,
                'fault_snapshot_version':1,'hold_tolerance_ticks':8,'group_near_ticks':24,'group_progress_ticks':4,
                'axis_stall_ms':2500,'near_stall_max_ms':8000}):
            raise RuntimeError('Startup group progress policy readback failed')
        diagnostic=reply['startup_diagnostic']
        if any(k not in diagnostic or diagnostic[k] is not None for k in ('health_check','fault_sample')):
            raise RuntimeError('USB boot must start with empty first-fault evidence')
        profile=reply.get('startup_home_profile',{})
        if (reply.get('startup_home') is not True
                or reply.get('startup_home_policy')!='voltage_cycle_full_target-v1'
                or reply.get('startup_home_active') is not False
                or reply.get('startup_home_phase') != 'waiting_power'
                or profile.get('valid') is not True
                or profile.get('storage')!='immutable_app_flash'
                or profile.get('command_policy')!='single_full_target'
                or profile.get('ids')!=[11,12,13,14,15,1]
                or profile.get('positions')!=[2044,2009,2087,2080,2562,2522]
                or profile.get('record_sha256')!='40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f'
                or profile.get('device_profile')!='8f22315e12d0d0786c645f5725acc77e2c7cb52af734808afddc6694b586f126'
                or not exact_ints(profile,{'speed_ticks_s':80,'acceleration_raw':5})
                or not exact_ints(reply,{'startup_target_writes':0,'startup_stop_writes':0})):
            raise RuntimeError('Startup profile or motion state readback failed')
        display = reply.get('oled', {})
        if display.get('status') == 'unavailable':
            raise RuntimeError('OLED verification failed; no automatic rollback or rewrite')
        if (display.get('status') == 'ready' and display.get('error') == 'none'
                and type(display.get('frames')) is int and display['frames'] >= 1
                and reply.get('startup_power_off_verified') is True
                and type(reply.get('startup_power_mv')) is int and 0<=reply['startup_power_mv']<=1000):
            return {key: value for key, value in reply.items() if key not in {'req', 'session', 'token'}}
        time.sleep(.2)
    raise RuntimeError('USB low-voltage/OLED verification deadline exceeded; no automatic reset')


def load_flash_dependencies():
    os.environ["ESPTOOL_CFGFILE"] = str(ROOT/"host/settled-rom.cfg")
    import importlib
    module_path=Path('C:/Users/admin/.platformio/packages/tool-esptoolpy')
    if module_path.is_dir() and str(module_path) not in sys.path:
        sys.path.insert(0,str(module_path))
    try:
        esptool=importlib.import_module('esptool')
        importlib.import_module('esptool.loader')
        importlib.import_module('esptool.targets.esp32')
        importlib.import_module('serial')
    except ImportError as exc:
        raise RuntimeError('Flash dependencies unavailable; no device access attempted') from exc
    if getattr(esptool,'__version__',None)!='4.5.1':
        raise RuntimeError('Reviewed esptool 4.5.1 required before device access')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--supported-12v-off-usb-only', action='store_true')
    parser.add_argument('--acknowledge-startup-home-on-power-return', action='store_true')
    args = parser.parse_args()
    require_preparation(args.execute, args.supported_12v_off_usb_only,
                        args.acknowledge_startup_home_on_power_return)
    if args.execute:
        load_flash_dependencies()  # Must precede workbench/serial/reset access.
    current, image, layout, rollback, identity = prepare()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'app-only-plan.json').write_text(json.dumps(layout, indent=2), encoding='utf-8')
    if not args.execute:
        print(json.dumps(layout, indent=2))
        return
    workbench_idle()
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(), image_sha256=EXPECTED_IMAGE,
                  supply_mode='usb_only', site_confirmed=True,
                  flash_may_have_been_modified=False, readback_verified=False,
                  outside_app_unchanged=False, rebooted=False, usb_boot_verified=False,
                  host_servo_write_commands=0, transport_closed=False, error=None)
    link = None
    try:
        link = helpers.SerialTransport()
        report['pre_update_state'] = preflight_usb(link)
        import esptool.loader
        from esptool.targets.esp32 import ESP32ROM
        esptool.loader.WRITE_BLOCK_ATTEMPTS = 1
        esp = ESP32ROM(link.link, baud=115200)
        esp.connect(mode='default_reset', attempts=1)
        if (esp.get_chip_description() != identity['chip'] or esp.get_chip_revision() != identity['revision']
                or esp.get_secure_boot_enabled() or esp.get_flash_encryption_enabled()):
            raise RuntimeError('Device identity or security configuration changed')
        esp = esp.run_stub()
        if hex(esp.flash_id()) != identity['flash_id_hex']:
            raise RuntimeError('Flash identity changed')
        esp.flash_set_parameters(len(current))
        esp.change_baud(921600)
        actual = esp.read_flash(0, len(current))
        if actual != current:
            raise RuntimeError('Current full flash differs from verified OLED deployment; no write')
        private = args.output/'private-preupdate'
        private.mkdir()
        (private/'full-flash.bin').write_bytes(actual)
        (args.output/'rollback-to-0.3.14-fragment.bin').write_bytes(rollback)
        report['preupdate_backup_sha256'] = helpers.sha256(actual)
        helpers.prior_deployment.execute(esp, current, image, layout, report)
        link.link.timeout = .1
        link.link.write_timeout = .5
        time.sleep(1)
        report['post_update_state'] = verify_usb_boot(link)
        report['usb_boot_verified'] = True
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        if link is not None:
            link.close()
            report['transport_closed'] = True
        (args.output/'deployment-report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        print(json.dumps({key: value for key, value in report.items()
                          if key not in {'pre_update_state', 'post_update_state'}}, indent=2))


if __name__ == '__main__':
    main()
