"""Synthetic in-memory states only; never exported as a healthy device snapshot."""
import copy
import threading
import time
from pilot.planning import build_plan, client_modules
from pilot.transport import BoundedTransport


def status():
    p, service = client_modules()
    pos = list(p.HOME)
    s = dict(protocol=p.PROTOCOL, firmware=service.FIRMWARE, board='RoArm-M2',
             state='ready', phase='ready', powered=True, supply_mv=12000, stationary=True,
             reached=False, torque_on=True, lease=False, recoverable=False, reason='',
             **p.active_home_identity(), positions=pos, speeds=[0]*6, moving=[False]*6,
             torques=[True]*6, limits=[list(x) for x in p.PROFILE_LIMITS],
             samples=[dict(id=sid, valid=True, error=0, raw=[0]*15, at_ms=100,
                           goal_position=pos[i]) for i, sid in enumerate(p.IDS)],
             fault=None, fault_active=False, fault_event_id=0, target_writes=0, hold_writes=0,
             startup_attempts=0, profile_verified=True, feedback_valid=True, feedback_age_ms=1,
             gripper_contact_pending=False, session_id='offline-test-session-0123456789',
             capabilities=sorted(service.CAPABILITIES | {'board_measured_home_compensation', 'verified_stop_position'}),
             terminal_feedback=None, stop_evidence={})
    s['board_compensation'] = dict(table_id='synthetic-ordinary', table_hash='a'*64,
        home_table_id='synthetic-home', home_table_hash='b'*64, source_mode='none',
        requested_mask=0, applied_offsets=[0]*6, matched_rule_ids=[None]*6,
        requested_targets=pos.copy(), command_targets=pos.copy())
    s['stop_evidence'] = stop_evidence(pos)
    return s


def stop_evidence(pos):
    p, _ = client_modules()
    return dict(policy_id=p.STOP_POLICY, active=False, verified=True,
                observation_available=True, observation_fresh=True, observation_healthy=True,
                requested_at=1, observed_frame=100, observed_at=100, verified_at=100,
                mask=63, stable_frames=3, goal=list(pos), reference_goal=list(pos),
                positions=list(pos), residual_ticks=[0]*6, source='synthetic-test', observation_error='')


def plan(actions=None, batch_id='test-batch'):
    now = time.time_ns()
    snapshot = dict(state=status(), source='synthetic in-memory unit test', synthetic=True,
                    recorded_at_unix_ns=now)
    return build_plan(snapshot, actions or [dict(axis='base', target_ticks=2050)], batch_id=batch_id, now_ns=now)


class FakeBoard:
    def __init__(self, state=None):
        self.s = state or status()
        self.ops = []
        self.opened = False
        self.on_request = None
        self.fail_target = self.fail_end = False

    def open(self): self.opened = True
    def close(self): self.opened = False

    def request(self, op, **fields):
        self.ops.append((op, copy.deepcopy(fields)))
        if self.on_request:
            self.on_request(op, fields)
        s = self.s
        if op == 'begin':
            s.update(lease=True, state='manual')
        if op == 'move_axis':
            if self.fail_target:
                raise OSError('Synthetic target transport failure')
            index = {'base':0, 'shoulder':1, 'elbow':3, 'wrist':4}[fields['axis']]
            affected = [1,2] if index == 1 else [index]
            s['positions'][index] = fields['target']
            if index == 1:
                s['positions'][2] = 4096-fields['target']
            s['target_writes'] += 1
            s['reached'] = True
            s['board_compensation'].update(requested_mask=sum(1 << i for i in affected),
                    requested_targets=s['positions'].copy(), command_targets=s['positions'].copy())
        if op == 'end':
            if self.fail_end:
                raise OSError('Synthetic cleanup failure')
            s.update(lease=False, state='ready')
            s['stop_evidence'] = stop_evidence(s['positions'])
        for i, sample in enumerate(s['samples']):
            sample['at_ms'] += 50
            sample['goal_position'] = s['positions'][i]
        return copy.deepcopy(s)


def service_for(plan_value, board=None, cancelled=None, supervisor=lambda: None):
    board = board or FakeBoard()
    cancelled = cancelled if cancelled is not None else threading.Event()
    bounded = BoundedTransport(board, plan_value, plan_value['actions'][0], cancelled, supervisor=supervisor)
    _, module = client_modules()
    service = module.UnifiedControlService(bounded, motion_timeout_s=10, start_heartbeat=False)
    return service, board, cancelled


def sample(service, plan_value, output, cancelled):
    if cancelled.is_set():
        return dict(ok=False)
    return dict(ok=True, positions_ticks=service.status()['positions'], fk_verified=False,
                stationary_verified=True, synthetic=True)


def readiness():
    return dict(checks={name:dict(confirmed=True) for name in ('workspace_clear','physical_stop_ready')}, synthetic=True)
