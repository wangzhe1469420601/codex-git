"""Offline by default. A confirmed USB-only app update preserves the OLED.

There are no servo target, torque, PID, deadband or home writes in this host.
Reconnecting servo power invokes the firmware's existing one-attempt hold.
"""
import argparse
from datetime import datetime, timezone
import importlib.util
import json
from pathlib import Path
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[2]
PREVIOUS = ROOT.parent/'servo-console-0.3.3'
APP = WORKSPACE/'outputs/robot_control/Arm-Studio-1.0'
spec = importlib.util.spec_from_file_location('previous_oled_deployment', PREVIOUS/'host/deploy_oled.py')
previous = importlib.util.module_from_spec(spec)
spec.loader.exec_module(previous)
BUILD = 'roarm-servo-console-0.3.4'
EXPECTED_IMAGE = '58354e324fa5ecf39500714d18de0252246dcf171e4f4c027d875c2142f2127f'


def prepare():
    earlier, old_image, old_plan, _, identity = previous.prepare()
    report = json.loads((PREVIOUS/'evidence/deployment-usb-20261127/deployment-report.json').read_text(encoding='utf-8'))
    # The previous flash was verified; only its USB-only boot expectation failed
    # when 12 V was reconnected. Require the recorded follow-up separately.
    allowed_boot_error = 'RuntimeError: USB-only boot did not confirm waiting state and zero servo writes'
    if (report.get('image_sha256') != previous.EXPECTED_IMAGE
            or report.get('error') not in (None, allowed_boot_error)
            or not all(report.get(k) is True for k in ('readback_verified', 'outside_app_unchanged', 'rebooted'))):
        raise RuntimeError('Verified previous OLED application write required')
    followup = json.loads((PREVIOUS/'evidence/boot-check-followup.json').read_text(encoding='utf-8'))
    if (followup.get('ok') is not True or followup.get('build') != previous.BUILD
            or followup.get('oled', {}).get('status') != 'ready'
            or followup['oled'].get('error') != 'none'):
        raise RuntimeError('Previous OLED boot follow-up is missing or inconsistent')
    current = bytearray(earlier)
    offset, covered = old_plan['write_offset'], old_plan['erase_covered_bytes']
    current[offset:offset+covered] = old_image+b'\xff'*(covered-len(old_image))
    image = (ROOT/'artifacts/roarm-servo-console-0.3.4.bin').read_bytes()
    layout, rollback = previous.plan(bytes(current), image, EXPECTED_IMAGE)
    layout.update(previous_build=previous.BUILD, candidate_build=BUILD,
                  supply_mode='usb_only', requires_supported_arm_and_12v_disconnected=True,
                  requires_wait_for_verified_update_before_reconnecting_12v=True,
                  after_reconnect_12v='original_one_attempt_current_position_hold',
                  added_command='T511_fixed_readonly_servo_parameters',
                  motion_limits_changed=False, pid_or_deadband_writes=False,
                  oled_preserved=True, deployed=False)
    return bytes(current), image, layout, rollback, identity


def require_preparation(execute, prepared, restart_acknowledged):
    if execute and not (prepared and restart_acknowledged):
        raise RuntimeError('Explicit support/12 V off/USB retained and restart/hold acknowledgement required')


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
                or state.get('execution', {}).get('running')):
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


def preflight_usb(link):
    before = exchange(link, 510, 17100)
    if (before.get('ok') is not True or before.get('build') != previous.BUILD
            or before.get('protocol') != 2 or before.get('home_active') is not False
            or before.get('state') == 'moving' or before.get('max_step_ticks') != 10
            or before.get('max_from_start_ticks') != 32):
        raise RuntimeError('Expected idle installed OLED firmware before update')
    absent = exchange(link, 520, 17101, before['session'])
    if absent.get('ok') is not False or absent.get('feedback_valid') is not False:
        raise RuntimeError('Servo power is still present; no reset or write attempted')
    return {key: value for key, value in before.items() if key not in {'req', 'session', 'token'}}


def verify_usb_boot(link):
    session = None
    for index in range(20):
        reply = exchange(link, 510, 17200+index, session)
        session = reply['session']
        if (reply.get('ok') is not True or reply.get('build') != BUILD or reply.get('protocol') != 2
                or reply.get('state') != 'waiting_power' or reply.get('bus_writes') != 0
                or reply.get('readonly_servo_tuning') is not True
                or reply.get('startup_hold') is not True or reply.get('homing') is not False
                or reply.get('max_step_ticks') != 10 or reply.get('max_from_start_ticks') != 32):
            raise RuntimeError('New firmware did not confirm USB-only state, capability and zero writes')
        display = reply.get('oled', {})
        if display.get('status') == 'unavailable':
            raise RuntimeError('OLED verification failed; no automatic rollback or rewrite')
        if display.get('status') == 'ready' and display.get('frames', 0) >= 1:
            return {key: value for key, value in reply.items() if key not in {'req', 'session', 'token'}}
        time.sleep(.2)
    raise RuntimeError('OLED frame deadline exceeded; no automatic reset')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--supported-12v-off-usb-only', action='store_true')
    parser.add_argument('--acknowledge-restart-and-hold-on-power-return', action='store_true')
    args = parser.parse_args()
    require_preparation(args.execute, args.supported_12v_off_usb_only,
                        args.acknowledge_restart_and_hold_on_power_return)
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
        link = previous.SerialTransport()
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
        (args.output/'rollback-to-0.3.3-fragment.bin').write_bytes(rollback)
        report['preupdate_backup_sha256'] = previous.sha256(actual)
        previous.prior_deployment.execute(esp, current, image, layout, report)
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
