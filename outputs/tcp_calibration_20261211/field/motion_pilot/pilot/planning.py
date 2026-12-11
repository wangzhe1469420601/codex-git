"""File-only planning; importing this module never creates a device transport."""
import copy
from functools import lru_cache
import hashlib
import importlib
import json
from pathlib import Path
import sys
import time

from .reused import AXES, validate_move, validate_state

ROOT = Path(__file__).resolve().parents[1]
SERVICE_SHA256 = '7e13672e872075561caa817ca2ef68ee77d44747d7e2cd2e98cf71a3199b92c6'
FIRMWARE = '2.0.0-rc.9-dev.12'
POLICY = dict(speed_ticks_s=12, acceleration_raw=1, max_step_ticks=22,
              batch_radius_ticks=22, max_actions=4, action_timeout_s=10, stop_initiation_s=8.5)


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                     ensure_ascii=False, allow_nan=False).encode()).hexdigest()


def file_hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_sources():
    manifest = read_json(ROOT / 'SOURCES.json')
    service = str(Path(manifest['client_root']) / 'control/service.py')
    if manifest['files'].get(service) != SERVICE_SHA256:
        raise ValueError('Service source binding differs')
    if file_hash(ROOT/'pilot/reused.py') != manifest['copied_file_sha256']:
        raise ValueError('Copied acquisition functions changed')
    for name, expected in manifest['files'].items():
        if file_hash(name) != expected:
            raise ValueError('Reviewed source changed: ' + name)
    return manifest


def source_module(name, root):
    root = Path(root).resolve()
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    module = importlib.import_module(name)
    if not Path(module.__file__).resolve().is_relative_to(root):
        raise ValueError('Imported module is not from the reviewed project: ' + name)
    return module


@lru_cache(maxsize=1)
def client_modules():
    manifest = verify_sources()
    root = manifest['client_root']
    return (source_module('arm_absolute_client.protocol', root),
            source_module('control.service', root))


def identity(state):
    p, _ = client_modules()
    board = state['board_compensation']
    return {**{k: copy.deepcopy(state[k]) for k in
               ('firmware', 'protocol', 'board', 'ids', 'home', 'home_hash', 'saved_at', 'limits')},
            'capabilities': sorted(p.supported_capabilities(state)),
            'tables': {k: board[k] for k in ('table_id', 'table_hash', 'home_table_id', 'home_table_hash')}}


def healthy(state, *, quiet=True, no_lease=False, expected=None):
    p, service = client_modules()
    p.validate_status(state)
    if state['firmware'] != FIRMWARE or state['board'].lower().replace('_', '-').replace(' ', '-') not in {'roarm-m2', 'waveshare-roarm-m2'}:
        raise ValueError('Robot identity mismatch')
    if (service.CAPABILITIES | {'verified_stop_position', 'board_measured_home_compensation'}) - p.supported_capabilities(state):
        raise ValueError('Required capabilities absent')
    validate_state(state, dict(firmware=FIRMWARE, absolute_bounds_ticks=state['limits']), quiet=quiet)
    if not state['profile_verified'] or not state['torque_on'] or state['state'] == 'fault':
        raise ValueError('Fault or unverified profile')
    if no_lease and (state['lease'] is not False or state['state'] not in {'ready', 'cancelled'}):
        raise ValueError('Healthy idle state with no lease required')
    for sample in state['samples']:
        raw = sample.get('raw')
        if (not isinstance(raw, list) or len(raw) != 15 or raw[9] != 0
                or type(sample.get('at_ms')) is not int):
            raise ValueError('Invalid raw encoder feedback')
    if expected is not None and identity(state) != expected:
        raise ValueError('Identity/HOME/capability/limit/table changed')


def check_envelope(positions, origin, limits):
    if len(positions) != 6 or any(type(p) is not int for p in positions):
        raise ValueError('Six integer positions required')
    for i, (value, start, (lo, hi)) in enumerate(zip(positions, origin, limits)):
        radius = 2 if i == 5 else 22
        if not lo <= value <= hi or abs(value-start) > radius:
            raise ValueError('Outside frozen batch envelope')


def bounded_target(state, scope, axis, target):
    check_envelope(state['positions'], scope['origin_ticks'], scope['absolute_bounds_ticks'])
    predicted, affected = validate_move(state, scope, axis, target)
    check_envelope(predicted, scope['origin_ticks'], scope['absolute_bounds_ticks'])
    if predicted[5] != state['positions'][5]:
        raise ValueError('T motion is forbidden')
    if not any(predicted[i] != state['positions'][i] for i in affected):
        raise ValueError('Zero-displacement action')
    return predicted, affected


def build_plan(snapshot, actions, *, batch_id, now_ns=None):
    """snapshot={recorded_at_unix_ns, source, state}; actions use absolute targets."""
    if type(snapshot.get('synthetic')) is not bool:
        raise ValueError('Snapshot synthetic must be an explicit boolean: true for tests, false for real evidence')
    now_ns = time.time_ns() if now_ns is None else now_ns
    stamp = snapshot.get('recorded_at_unix_ns')
    if type(stamp) is not int or not 0 <= now_ns-stamp <= 5_000_000_000:
        raise ValueError('Planning requires a fresh snapshot file (<=5 seconds)')
    if not isinstance(snapshot.get('source'), str) or not snapshot['source'].strip():
        raise ValueError('Snapshot source required')
    if not isinstance(batch_id, str) or not batch_id or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_' for c in batch_id):
        raise ValueError('Use a nonempty filesystem-safe batch ID')
    state = copy.deepcopy(snapshot['state'])
    healthy(state, no_lease=True)
    if not isinstance(actions, list) or not 1 <= len(actions) <= 4:
        raise ValueError('One to four explicit actions required')
    scope = dict(firmware=FIRMWARE, absolute_bounds_ticks=state['limits'],
                 max_step_ticks=22, origin_ticks=list(state['positions']))
    planned = []
    for index, action in enumerate(actions):
        if set(action) != {'axis', 'target_ticks'}:
            raise ValueError('Action requires only axis and target_ticks')
        predicted, affected = bounded_target(state, scope, action['axis'], action['target_ticks'])
        planned.append(dict(index=index, **action, nominal_start_ticks=list(state['positions']),
                            original_target_ticks=predicted, affected_indices=affected))
        state['positions'] = predicted
    manifest = verify_sources()
    plan = dict(schema='motion-pilot-plan/1', batch_id=batch_id, policy=POLICY,
                origin_ticks=scope['origin_ticks'], scope=scope, actions=planned,
                identity=identity(snapshot['state']), snapshot_source=snapshot['source'],
                snapshot_recorded_at_unix_ns=stamp, source_manifest_sha256=digest(manifest),
                synthetic=snapshot['synthetic'],
                fk_verified=False, physical_execution_authorized=False)
    plan['plan_sha256'] = digest(plan)
    return plan


def validate_plan(plan):
    content = {k: v for k, v in plan.items() if k != 'plan_sha256'}
    if plan['plan_sha256'] != digest(content) or plan['policy'] != POLICY:
        raise ValueError('Plan changed or unsupported policy')
    if plan['source_manifest_sha256'] != digest(verify_sources()):
        raise ValueError('Plan source manifest changed')
    if plan['origin_ticks'] != plan['scope']['origin_ticks'] or not 1 <= len(plan['actions']) <= 4:
        raise ValueError('Batch origin/action budget mismatch')
    if plan['scope']['max_step_ticks'] != 22 or plan['scope']['absolute_bounds_ticks'] != plan['identity']['limits']:
        raise ValueError('Plan bounds changed')
    return plan
