"""One bounded commissioning segment; default is a device-free plan.

This is a commissioning recorder, not the press-and-hold user interface.
There is no recovery, HOME, retry, flash, or EEPROM write entry point.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT.parent/'angle_control_20261211'
sys.path.insert(0, str(APP))
from app.drivers import HardwareDriver
from app.model import AXIS_INDEX, load_config, TOOL_RUNTIME
from app.measured_tool import load_measured_tool_model


def bounded_joint_target(axis, direction, start):
    logical = 'gripper' if axis == 'T' else axis
    index = AXIS_INDEX[logical]
    difference = -11*direction if axis == 'T' else 22*direction
    targets = start[:]
    targets[index] += difference
    if logical == 'shoulder':
        targets[2] = 4096-targets[1]
    if any(abs(a-b)>22 for a,b in zip(targets,start)):
        raise ValueError('joint_path_exceeds_field_joint_envelope')
    return logical, targets[index]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=APP/'config/tool-trajectory.json')
    parser.add_argument('--axis', required=True, choices=('base','shoulder','elbow','wrist','X','Y','Z','T'))
    parser.add_argument('--direction', type=int, choices=(-1,1), required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--site-ready', action='store_true')
    parser.add_argument('--port', default='COM3')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--stop-file', type=Path, default=ROOT/'STOP')
    args = parser.parse_args()
    config = load_config(args.config)
    if config.get('runtime_profile') != TOOL_RUNTIME:
        parser.error('The distinct dev14 trajectory runtime is required')
    plan = dict(axis=args.axis, direction=args.direction, speed_ticks_s=12, acceleration_raw=1,
                max_joint_displacement_ticks=22, tool_distance_mm=2 if args.axis in 'XYZ' else None,
                commanded_displacement_ticks=11 if args.axis=='T' else 22,
                timeout_s=10, automatic_recovery=False, automatic_home=False,
                automatic_retry=False, physical_accuracy_accepted=False)
    if not args.execute:
        print(json.dumps(dict(plan, device_access=False), indent=2))
        return 0
    if not args.site_ready or args.output is None:
        parser.error('Execution requires current --site-ready and a new --output record')
    if args.output.exists() or args.stop_file.exists():
        parser.error('Output already exists or stop file is present; nothing connected')
    model = load_measured_tool_model(config) if args.axis in 'XYZ' else None
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Reserve evidence before a lease or target write. A failed run stays recorded.
    with args.output.open('x', encoding='utf-8') as out:
        json.dump(dict(plan, phase='reserved', device_access=False), out)
    driver = HardwareDriver(config)
    report = dict(plan, started_at=datetime.now(timezone.utc).isoformat(),
                  device_access=True, completed=False, samples=[])
    pool = ThreadPoolExecutor(max_workers=1)
    try:
        driver.connect(args.port, workspace_clear=True, physical_stop_ready=True)
        start = driver.read_tool_feedback()['positions']
        report['start_ticks'] = start[:]
        if model:
            model.check_feedback(start)
            delta = [0.,0.,0.]
            delta['XYZ'.index(args.axis)] = 2*args.direction
            motion = model.plan(start, delta)
            if any(abs(value-start[i]) > 22 for row in motion['samples_ticks'] for i,value in enumerate(row)):
                raise ValueError('tool_path_exceeds_field_joint_envelope')
            report['tool_plan'] = motion
            future = pool.submit(driver.follow_tool_plan, motion, speed_ticks_s=12, acceleration_raw=1)
        else:
            axis, target = bounded_joint_target(args.axis, args.direction, start)
            report['target_tick'] = target
            future = pool.submit(driver.move_axis, axis, target, 12, 1)
        deadline = time.monotonic()+10
        while not future.done():
            snapshot = driver.snapshot()
            report['samples'].append(snapshot)
            positions = snapshot.get('positions', start)
            if (args.stop_file.exists() or time.monotonic() >= deadline
                    or any(abs(a-b)>22 for a,b in zip(positions,start))):
                driver.stop()
                raise RuntimeError('field_stop_condition')
            time.sleep(.025)
        report['result'] = future.result()
        report['stop'] = driver.stop()
        report['end_ticks'] = driver.snapshot().get('positions')
        if any(abs(a-b)>22 for a,b in zip(report['end_ticks'],start)):
            raise RuntimeError('field_feedback_outside_envelope')
        report['completed'] = report['result'].get('status') in ('completed','reached')
        if not report['completed']:
            raise RuntimeError('field_segment_not_completed')
    except BaseException as error:
        report['error'] = dict(type=type(error).__name__, message=str(error))
        if driver.snapshot().get('connected'):
            try:
                report['stop'] = driver.stop()
            except Exception as cleanup:
                report['stop_error'] = str(cleanup)
    finally:
        report['events'] = getattr(driver._service, 'events', [])
        try:
            driver.disconnect()
        except Exception as cleanup:
            report['disconnect_error'] = str(cleanup)
        pool.shutdown(wait=True, cancel_futures=True)
        report['serial_closed'] = not driver.snapshot().get('connected')
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({key:report.get(key) for key in ('completed','error','stop_error','serial_closed')},ensure_ascii=False))
    return 0 if (report['completed'] and report['serial_closed'] and not report.get('stop_error')
                 and not report.get('disconnect_error') and not report.get('error')) else 1


if __name__ == '__main__':
    raise SystemExit(main())
