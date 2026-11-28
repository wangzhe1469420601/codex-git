"""Plan offline by default. Write only after physical USB-only preparation.

This updater never sends servo target, hold, release, home or reset commands.
Flashing necessarily resets the ESP32. With 12 V disconnected, the unchanged
controller must remain waiting for servos with zero servo register writes.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[2]
PRIOR = WORKSPACE / 'references/calibration_project/outputs/servo-console-0.3.2'
APP = WORKSPACE / 'outputs/robot_control/Arm-Studio-1.0'
sys.path.insert(0, str(PRIOR / 'host'))
import deploy_control as prior_deployment
from flash_layout import plan, sha256
from readonly_client import SerialTransport

BUILD = 'roarm-servo-console-0.3.3'
EXPECTED_IMAGE = 'ce5ea2f5815729fb1199035036df9c37710456061f28f6bea718461816edeab3'


def prepare():
    old_flash, previous_image, previous_plan, _, identity = prior_deployment.prepare()
    report = json.loads((PRIOR / 'evidence/powered-deployment-20261127/deployment-report.json').read_text(encoding='utf-8'))
    if (report.get('image_sha256') != sha256(previous_image) or report.get('error')
            or not all(report.get(k) is True for k in ('readback_verified', 'outside_app_unchanged', 'rebooted'))):
        raise RuntimeError('Verified 0.3.2 deployment evidence required')
    current = bytearray(old_flash)
    offset, covered = previous_plan['write_offset'], previous_plan['erase_covered_bytes']
    current[offset:offset+covered] = previous_image + b'\xff' * (covered-len(previous_image))
    image = (ROOT / 'artifacts/roarm-servo-console-0.3.3.bin').read_bytes()
    layout, rollback = plan(bytes(current), image, EXPECTED_IMAGE)
    layout.update(previous_build='roarm-servo-console-0.3.2', candidate_build=BUILD,
                  requires_supported_arm_and_12v_disconnected=True,
                  supply_mode='usb_only', controller_restart_acknowledgement_required=True,
                  after_reconnect_12v='original_one_attempt_current_position_hold',
                  hardware_verified=False)
    return bytes(current), image, layout, rollback, identity


def require_preparation(execute, supported_usb_only, restart_acknowledged):
    if execute and not (supported_usb_only and restart_acknowledged):
        raise RuntimeError('Confirm physical support, 12 V disconnected, USB retained and controller restart first')


def workbench_idle():
    for path in (APP/'data/runtime.json', APP/'dist/ArmStudio/data/runtime.json'):
        if not path.is_file():
            continue
        runtime = json.loads(path.read_text(encoding='utf-8'))
        if not runtime.get('running'):
            continue
        url = runtime.get('url', '')
        if not url.startswith('http://127.0.0.1:'):
            raise RuntimeError('Unexpected local workbench URL')
        try:
            with urllib.request.urlopen(url+'/api/status', timeout=2) as response:
                state = json.load(response)['result']['control']
        except OSError:
            continue  # Exclusive serial open below still refuses another owner.
        if state.get('connected') or state.get('session_id') or state.get('busy') or state.get('execution', {}).get('running'):
            raise RuntimeError('End the active workbench operation before updating firmware')


def exchange(transport, command, request_id, session=None):
    request = {'T': command, 'req': request_id}
    reply = transport.exchange(request, 5)
    if (not isinstance(reply, dict) or type(reply.get('req')) is not int
            or reply['req'] != request_id or reply.get('T') != command*10+1
            or type(reply.get('session')) is not int
            or not 0 <= reply['session'] <= 4294967295
            or session is not None and reply['session'] != session):
        raise RuntimeError('Firmware response identity or boot session changed')
    return reply


def verify_usb_boot(transport):
    session = None
    result = None
    deadline = time.monotonic()+8
    while time.monotonic() < deadline:
        result = exchange(transport, 510, 16000+(0 if session is None else 1), session)
        session = result['session']
        if (result.get('ok') is not True or result.get('build') != BUILD
                or result.get('protocol') != 2 or result.get('state') != 'waiting_power'
                or result.get('bus_writes') != 0 or result.get('homing') is not False):
            raise RuntimeError('USB-only boot did not confirm waiting state and zero servo writes')
        oled = result.get('oled', {})
        if oled.get('status') == 'unavailable':
            raise RuntimeError('Firmware updated, but the OLED did not acknowledge I2C; no retry or rollback')
        if oled.get('status') == 'ready' and oled.get('frames', 0) >= 1:
            return result
        time.sleep(.2)
    raise RuntimeError('OLED did not finish a frame before the verification deadline')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--supported-12v-off-usb-only', action='store_true')
    parser.add_argument('--acknowledge-controller-restart', action='store_true')
    args = parser.parse_args()
    require_preparation(args.execute, args.supported_12v_off_usb_only, args.acknowledge_controller_restart)
    current, image, layout, rollback, identity = prepare()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'app-only-plan.json').write_text(json.dumps(layout, indent=2), encoding='utf-8')
    if not args.execute:
        print(json.dumps(layout, indent=2))
        return
    workbench_idle()
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(), image_sha256=EXPECTED_IMAGE,
                  supply_mode='usb_only', site_confirmed=True, controller_restart_acknowledged=True,
                  flash_may_have_been_modified=False, readback_verified=False, outside_app_unchanged=False,
                  rebooted=False, oled_i2c_frame_verified=False, oled_visually_verified=False,
                  host_servo_write_commands=0, transport_closed=False, error=None)
    transport = None
    try:
        transport = SerialTransport()
        before = exchange(transport, 510, 15900)
        if before.get('ok') is not True or before.get('build') != 'roarm-servo-console-0.3.2' or before.get('protocol') != 2:
            raise RuntimeError('Expected installed 0.3.2 firmware before update')
        report['pre_update_state'] = {k: v for k, v in before.items() if k not in {'session', 'token', 'req'}}
        absent = exchange(transport, 520, 15901, before['session'])
        if absent.get('ok') is not False or absent.get('feedback_valid') is not False:
            raise RuntimeError('Servos still responding; disconnect 12 V before any reset')
        import esptool.loader
        from esptool.targets.esp32 import ESP32ROM
        (args.output/'rollback-to-0.3.2-fragment.bin').write_bytes(rollback)
        esptool.loader.WRITE_BLOCK_ATTEMPTS = 1
        esp = ESP32ROM(transport.link, baud=115200)
        esp.connect(mode='default_reset', attempts=1)
        if (esp.get_chip_description() != identity['chip'] or esp.get_chip_revision() != identity['revision']
                or esp.get_secure_boot_enabled() or esp.get_flash_encryption_enabled()):
            raise RuntimeError('Device identity or security configuration changed')
        esp = esp.run_stub()
        if hex(esp.flash_id()) != identity['flash_id_hex']:
            raise RuntimeError('Flash identity changed')
        # Existing guarded writer verifies the complete old flash, writes only
        # the app, reads it back and verifies every byte outside that region.
        prior_deployment.execute(esp, current, image, layout, report)
        transport.link.timeout = .1
        transport.link.write_timeout = .5
        time.sleep(1)
        after = verify_usb_boot(transport)
        report['post_update_state'] = {k: v for k, v in after.items() if k not in {'session', 'token', 'req'}}
        report['oled_i2c_frame_verified'] = True
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        if transport is not None:
            transport.close()
            report['transport_closed'] = True
        (args.output/'deployment-report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        print(json.dumps({k:v for k,v in report.items() if k not in {'pre_update_state','post_update_state'}}, indent=2))


if __name__ == '__main__':
    main()
