"""One explicitly reviewed base move at 100 ticks/s. No hold, retry or return."""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT.parents[2]/'outputs/robot_control/Arm-Studio-1.0'
sys.path.insert(0, str(APP))
from backend.transport import DeviceError, FirmwareClient, SerialLink, assert_ready

PLAN = dict(id='base-speed-check-after-0.3.4', expected_build='roarm-servo-console-0.3.4',
            positions={11: 2053, 12: 2385, 13: 1699, 14: 2252, 15: 2502, 1: 3018},
            origins={11: 2053, 12: 2385, 13: 1699, 14: 2252, 15: 2503, 1: 3019},
            axis=0, delta_ticks=10, target_ticks=2043, speed_ticks_s=100,
            maximum_move_commands=1, hold_commands=0, return_after_probe=False)


def run_probe(client, report, wait=time.sleep):
    report.update(plan=PLAN, snapshots=[], motion_passed=False)
    first = None
    for index in range(3):
        if index:
            wait(.2)
        snapshot = client.refresh()
        report['snapshots'].append(snapshot)
        assert_ready(snapshot)
        for motor in snapshot['servos']:
            servo_id = motor['id']
            if (abs(motor['position_ticks']-PLAN['positions'][servo_id]) > 2
                    or motor['origin_ticks'] != PLAN['origins'][servo_id]
                    or motor['goal_ticks'] != PLAN['origins'][servo_id]
                    or first and abs(motor['position_ticks']-first[servo_id]) > 1):
                raise DeviceError('Pose no longer matches the reviewed speed probe')
        first = first or {m['id']: m['position_ticks'] for m in snapshot['servos']}
    base = next(m for m in snapshot['servos'] if m['id'] == 11)
    if base['position_ticks'] != PLAN['positions'][11]:
        raise DeviceError('Exact reviewed base start is required')
    result = client.move(0, 10, 100, base['position_ticks'], lambda: False,
                         lambda value: report['snapshots'].append(value))
    report['motion_passed'] = True
    report['final_snapshot'] = result
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-approved-check', action='store_true')
    parser.add_argument('--workspace-clear', action='store_true')
    parser.add_argument('--stop-ready', action='store_true')
    args = parser.parse_args()
    if not args.execute_approved_check:
        print(json.dumps(dict(dry_run=True, plan=PLAN), indent=2))
        return
    if not (args.workspace_clear and args.stop_ready):
        parser.error('Explicit workspace clear and physical-stop confirmation required')
    from deploy_diagnostics import workbench_idle
    workbench_idle()
    target = ROOT/'evidence/base-speed-approved-check.json'
    if target.exists():
        raise RuntimeError('This one-shot probe already has an attempt record; no repeat')
    report = dict(error=None, motion_passed=False, transport_closed=False)
    # Reserve the evidence path before serial access to prohibit accidental rerun.
    with target.open('x', encoding='utf-8') as output:
        json.dump(dict(attempt_reserved=True, plan=PLAN), output)
    client = None
    try:
        profile = json.loads((APP/'profiles/robot.json').read_text(encoding='utf-8'))
        client = FirmwareClient(SerialLink('COM3', profile))
        report['capability'] = client.handshake()
        if client.build != PLAN['expected_build']:
            raise DeviceError('Reviewed firmware required')
        run_probe(client, report)
    except Exception as exc:
        report['error'] = str(exc)
    finally:
        if client:
            report['final_snapshot'] = client.snapshot
            report['command_counts'] = client.command_counts
            client.close()
            report['transport_closed'] = client.closed
        target.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps({k: report.get(k) for k in ('motion_passed', 'error', 'command_counts', 'transport_closed')}))
    if report['error']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
