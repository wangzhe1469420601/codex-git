"""One attempted segment per call, one immutable batch ledger, stop before cleanup."""
import copy
import threading
from pathlib import Path

from .planning import (ROOT, bounded_target, check_envelope, client_modules, healthy,
                       read_json, validate_plan)
from .sampling import capture_stationary, write_json


def reserve_action(plan, index, *, runs_root=None):
    validate_plan(plan)
    if type(index) is not int or not 0 <= index < len(plan['actions']):
        raise ValueError('Action index outside batch')
    root = ROOT/'runs' if runs_root is None else Path(runs_root)
    if not root.resolve().is_relative_to(ROOT):
        raise ValueError('Run ledger must stay inside motion_pilot')
    batch = root/plan['batch_id']
    batch.mkdir(parents=True, exist_ok=True)
    frozen = batch/'frozen-plan.json'
    try:
        with frozen.open('x', encoding='utf-8', newline='\n') as stream:
            import json
            json.dump(plan, stream, ensure_ascii=False, indent=2)
            stream.write('\n')
    except FileExistsError:
        if read_json(frozen) != plan:
            raise ValueError('Batch already exists with another origin or plan')
    if index:
        prior = read_json(batch/f'action-{index-1:02d}'/'result.json')
        if prior.get('ok') is not True or prior.get('plan_sha256') != plan['plan_sha256']:
            raise ValueError('Previous action failed or has no complete evidence')
        expected_start = prior['after']['positions_ticks']
    else:
        expected_start = plan['origin_ticks']
    output = batch/f'action-{index:02d}'
    output.mkdir(exist_ok=False)  # An attempt is consumed even after crash/timeout.
    write_json(output/'attempt.json', dict(plan_sha256=plan['plan_sha256'], action_index=index,
                                         expected_start_ticks=expected_start))
    return output, expected_start


def check_start(state, plan, action, expected_start):
    healthy(state, no_lease=True, expected=plan['identity'])
    if any(abs(actual-expected) > 2 for actual, expected in zip(state['positions'], expected_start)):
        raise ValueError('Physical start changed; batch origin cannot be reset')
    return bounded_target(state, plan['scope'], action['axis'], action['target_ticks'])


def run_action(service, plan, index, output, expected_start, *, readiness,
               supervisor, cancelled=None, sampler=capture_stationary):
    """Injected service/sampler support offline replay; CLI alone builds real devices."""
    cancelled = cancelled if cancelled is not None else threading.Event()
    action = plan['actions'][index]
    report = dict(ok=False, plan_sha256=plan['plan_sha256'], action_index=index,
                  original_target_ticks=action['original_target_ticks'],
                  origin_ticks=plan['origin_ticks'], fk_verified=False, cleanup_errors=[])
    halt = threading.Event()
    watcher = None
    def watchdog():
        while not halt.wait(.02):
            try:
                service.transport.check_active()
            except BaseException as exc:
                cancelled.set()
                report['supervision_error'] = dict(type=type(exc).__name__, message=str(exc))
                try:
                    service.end()
                except BaseException as cleanup:
                    report['cleanup_errors'].append(dict(type=type(cleanup).__name__, message=str(cleanup)))
                return
    try:
        validate_plan(plan)
        record = readiness()
        if cancelled.is_set():
            raise ValueError('Cancelled before open')
        state = service.open()
        check_start(state, plan, action, expected_start)
        report['before'] = sampler(service, plan, Path(output)/'before', cancelled)
        if not report['before']['ok']:
            raise ValueError('Pre-motion stationary sample failed')
        state = service.status()
        check_start(state, plan, action, expected_start)
        record = readiness()  # Same batch evidence, automatically revalidated.
        supervisor()
        if cancelled.is_set():
            raise ValueError('Cancelled before begin')
        watcher = threading.Thread(target=watchdog, name='pilot-stop-watchdog')
        watcher.start()
        service.begin(workspace_clear=record['checks']['workspace_clear']['confirmed'],
                      physical_stop_ready=record['checks']['physical_stop_ready']['confirmed'])
        state = service.status()
        healthy(state, expected=plan['identity'])
        bounded_target(state, plan['scope'], action['axis'], action['target_ticks'])
        if any(abs(actual-expected) > 2 for actual, expected in zip(state['positions'], expected_start)):
            raise ValueError('Start shifted during begin')
        readiness()
        supervisor()
        if cancelled.is_set():
            raise ValueError('Cancelled before target')
        report['actual_start_ticks'] = list(state['positions'])
        report['motion'] = service.move_axis(action['axis'], action['target_ticks'],
                                             speed_ticks_s=12, acceleration_raw=1,
                                             maximum_displacement_ticks=22)
        if report['motion']['status'] != 'reached':
            raise ValueError('Single action did not reach target')
        report['stop'] = service.end()
        if report['stop']['status'] != 'stopped' or report['stop']['feedback']['lease']:
            raise ValueError('Stop or lease release unverified')
        halt.set()
        watcher.join(timeout=4)
        if watcher.is_alive() or cancelled.is_set():
            raise ValueError('Stop supervisor did not complete cleanly')
        final = report['stop']['feedback']
        healthy(final, no_lease=True, expected=plan['identity'])
        check_envelope(final['positions'], plan['origin_ticks'], plan['identity']['limits'])
        if any(abs(final['positions'][i]-action['original_target_ticks'][i]) > 8 for i in action['affected_indices']):
            raise ValueError('Final measured target residual exceeds 8 ticks')
        if any(abs(final['positions'][i]-report['actual_start_ticks'][i]) > 2
               for i in range(6) if i not in action['affected_indices']):
            raise ValueError('Inactive axis drift after stopping')
        report['after'] = sampler(service, plan, Path(output)/'after', cancelled)
        if not report['after']['ok'] or cancelled.is_set():
            raise ValueError('Post-motion stationary sample failed or cancelled')
        report['actual_end_ticks'] = report['after']['positions_ticks']
        report['actual_delta_ticks'] = [b-a for a, b in zip(report['before']['positions_ticks'], report['actual_end_ticks'])]
        report['ok'] = True
    except BaseException as exc:
        report['error'] = dict(type=type(exc).__name__, message=str(exc))
    finally:
        # end bypasses readiness/fault/cancellation gates; service never retries it.
        if service._opened and service._begin_attempted and not service._end_attempted:
            try:
                report['cleanup_stop'] = service.end()
            except BaseException as exc:
                report['cleanup_errors'].append(dict(type=type(exc).__name__, message=str(exc)))
        halt.set()
        if watcher is not None:
            watcher.join(timeout=4)
            if watcher.is_alive():
                report['cleanup_errors'].append(dict(type='RuntimeError', message='Watchdog still active'))
        try:
            service.close()
        except BaseException as exc:
            report['cleanup_errors'].append(dict(type=type(exc).__name__, message=str(exc)))
        transport = service.transport
        report.update(port_closed=not service._opened, stop_verified=service._stop_verified,
                      begin_attempts=transport.begin_count, target_attempts=transport.target_count,
                      protocol_observations=transport.protocol_observations, events=service.events)
        report['ok'] = report['ok'] and report['port_closed'] and report['stop_verified'] and not report['cleanup_errors']
        _, module = client_modules()
        report = module.redact(report)
        write_json(Path(output)/'result.json', report)
    return report
