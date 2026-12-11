"""Default file-only plan; never opens serial or camera without explicit execute."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import threading

sys.dont_write_bytecode = True

from .planning import build_plan, read_json, validate_plan, verify_sources


def plan_result(snapshot, actions, batch_id):
    state = snapshot.get('state')
    if not isinstance(state, dict):
        state = snapshot.get('status', snapshot)
    if state.get('fault_active') is True or state.get('state') == 'fault':
        return dict(status='blocked', device_access=False, executable=False,
                    reason='Fault snapshot cannot define a healthy batch origin',
                    observed_fault=dict(firmware=state.get('firmware'), reason=state.get('reason'),
                                        event_id=state.get('fault_event_id'), positions_ticks=state.get('positions')),
                    origin_ticks=None, actions=[],
                    missing=['Recovery and fresh healthy idle snapshot from the authorized hardware executor',
                             'Explicit batch actions and source-backed batch readiness',
                             'Current identity/HOME/capability/source matches and operator stop readiness'])
    try:
        return dict(status='planned', device_access=False, plan=build_plan(snapshot, actions, batch_id=batch_id))
    except (ValueError, KeyError, TypeError) as exc:
        return dict(status='blocked', device_access=False, executable=False,
                    origin_ticks=None, actions=[], reason=str(exc))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', nargs='?', choices=['plan', 'execute'], default='plan')
    parser.add_argument('--snapshot', type=Path)
    parser.add_argument('--actions', type=Path)
    parser.add_argument('--batch-id', default='first-pilot')
    parser.add_argument('--plan', type=Path)
    parser.add_argument('--action-index', type=int)
    parser.add_argument('--readiness', type=Path)
    parser.add_argument('--supervision', type=Path, help='Optional live vision record; strict validation when supplied')
    parser.add_argument('--stop-file', type=Path)
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args(argv)
    if args.command == 'plan':
        if not args.snapshot:
            parser.error('--snapshot is required; no hardware snapshot is acquired here')
        result = plan_result(read_json(args.snapshot), read_json(args.actions) if args.actions else [], args.batch_id)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result['status'] == 'planned' else 2
    if not args.execute or any(x is None for x in (args.plan, args.action_index, args.readiness, args.stop_file)):
        parser.error('execute requires --execute --plan --action-index --readiness --stop-file')
    plan = read_json(args.plan)
    if plan.get('status') == 'planned':
        plan = plan['plan']
    validate_plan(plan)
    if plan.get('synthetic') is not False:
        raise ValueError('Synthetic plan cannot access devices')
    from .device import build_device_service
    from .evidence import FileSupervisor, evidence_record
    from .runner import reserve_action, run_action
    readiness_path = args.readiness.resolve()
    supervisor = FileSupervisor(args.supervision.resolve() if args.supervision else None, args.stop_file.resolve(), plan)
    def readiness():
        return evidence_record(readiness_path, plan)
    readiness()
    supervisor()
    output, expected = reserve_action(plan, args.action_index)
    cancelled = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: cancelled.set())
    service = build_device_service(plan, plan['actions'][args.action_index], cancelled, supervisor)
    # Required by the unchanged acquisition.py camera subprocess module command.
    os.chdir(verify_sources()['handeye_root'])
    report = run_action(service, plan, args.action_index, output, expected,
                        readiness=readiness, supervisor=supervisor, cancelled=cancelled)
    print(json.dumps(dict(ok=report['ok'], result_file=str(output/'result.json'),
                          error=report.get('error'), cleanup_errors=report['cleanup_errors']), ensure_ascii=False))
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
