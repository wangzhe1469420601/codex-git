"""Exercise the shipped HOME service with dev9 wire-shaped feedback, no ports."""
import copy
from pathlib import Path
import sys
import threading

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'runtime'))
from arm_absolute_client import protocol as p
from control.service import CAPABILITIES, FIRMWARE, ServiceError, UnifiedControlService


class HomeBoard:
    """In-memory transport using the current_raw shape captured on 2026-12-11."""
    def __init__(self, *, full_samples=False):
        self.ops = []
        self.tick = 100
        self.home_active = False
        self.full_samples = full_samples
        self.diagnostic_count = 0
        self.edit_diagnostic = lambda value: None
        self.edit_status = lambda value: None
        self.s = dict(
            protocol=p.PROTOCOL, firmware=FIRMWARE, board='RoArm-M2',
            **p.active_home_identity(), session_id='offline-test-session-identity',
            state='ready', phase='ready', powered=True, supply_mv=12000,
            stationary=True, reached=False, torque_on=True, lease=False,
            recoverable=False, reason='', positions=list(p.HOME), speeds=[0]*6,
            moving=[False]*6, torques=[True]*6, limits=[list(v) for v in p.PROFILE_LIMITS],
            samples=[dict(id=id_, valid=True, error=0, at_ms=100, raw=[0]*15) for id_ in p.IDS],
            samples_format='current_raw', fault=None, fault_active=False, fault_event_id=0,
            target_writes=0, hold_writes=0, startup_attempts=0,
            capabilities=sorted(CAPABILITIES | {'board_measured_home_compensation'}),
            profile_verified=True, feedback_valid=True, feedback_age_ms=1,
            board_compensation=dict(
                table_id='offline-axis-table', table_hash='a'*64,
                home_table_id='offline-home-table', home_table_hash='b'*64,
                source_mode='none', requested_mask=0, applied_offsets=[0]*6,
                matched_rule_ids=[None]*6, requested_targets=list(p.HOME),
                command_targets=list(p.HOME)))

    def open(self):
        pass

    def close(self):
        pass

    def request(self, op, **fields):
        self.ops.append(op)
        self.tick = (self.tick + 10) & 0xFFFFFFFF
        if op == 'safety':
            self.diagnostic_count += 1
            diagnostic = dict(feedback_valid=True, arrival_tolerance_ticks=8,
                axes=[dict(id=id_, valid=True, sample_at_ms=self.tick, goal_register=goal)
                      for id_, goal in zip(p.IDS, self.s['board_compensation']['command_targets'])])
            self.edit_diagnostic(diagnostic)
            return dict(motion_precision=diagnostic)
        if op == 'home':
            self.home_active = True
            self.s.update(state='homing', phase='homing', reached=False,
                          stationary=False, moving=[True]*6)
            self.s['target_writes'] += 1
            offsets = [0, 0, 0, -24, 0, 0]
            self.s['board_compensation'].update(source_mode='home_auto', requested_mask=63,
                requested_targets=list(p.HOME), applied_offsets=offsets,
                command_targets=[a+b for a, b in zip(p.HOME, offsets)],
                matched_rule_ids=['offline-home-rule']*6)
        elif op == 'status' and self.home_active:
            self.s.update(state='ready', phase='ready', reached=True,
                          stationary=True, moving=[False]*6)
        elif op == 'cancel':
            self.home_active = False
            self.s.update(state='cancelled', phase='cancelled', reached=False,
                          stationary=True, moving=[False]*6)
        for i, sample in enumerate(self.s['samples']):
            sample['at_ms'] = self.tick
            if self.full_samples:
                sample['goal_position'] = self.s['board_compensation']['command_targets'][i]
        value = copy.deepcopy(self.s)
        if self.home_active:
            self.edit_status(value)
        return value


def service(board):
    clock = [0.0]
    def sleep(seconds):
        clock[0] += seconds
    result = UnifiedControlService(board, start_heartbeat=False,
        clock=lambda: clock[0], sleeper=sleep, motion_timeout_s=4,
        expected_home_table_id='offline-home-table', expected_home_table_hash='b'*64)
    result.open()
    return result


def run_home(svc):
    return svc.home(workspace_clear=True, physical_stop_ready=True)


def test_current_raw_home_uses_real_goal_diagnostics_and_keeps_arrival_checks():
    board = HomeBoard()
    svc = service(board)
    result = run_home(svc)
    assert result['status'] == 'reached'
    assert result['positions_ticks'] == list(p.HOME)
    assert result['drive_targets_ticks'] == [2040, 2040, 2049, 2116, 2567, 2514]
    assert result['hold_seconds'] >= 2
    assert result['independent_settled_samples'] >= 3
    assert board.ops.count('home') == 1
    assert board.ops.count('safety') == 2
    assert set(board.ops) <= {'hello', 'status', 'home', 'safety'}
    assert board.ops[-1] == 'status'
    assert svc.failure is None


def test_full_feedback_keeps_inline_goal_verification_without_diagnostics():
    board = HomeBoard(full_samples=True)
    assert run_home(service(board))['status'] == 'reached'
    assert 'safety' not in board.ops


@pytest.mark.parametrize('fault,code', [
    ('wrong_goal', 'home_goal_register_mismatch'),
    ('invalid_feedback', 'home_goal_diagnostics_invalid'),
    ('missing_axis', 'home_goal_diagnostics_invalid'),
    ('wrong_id', 'home_goal_diagnostics_invalid'),
    ('invalid_axis', 'home_goal_diagnostics_invalid'),
    ('missing_time', 'home_goal_diagnostics_invalid'),
    ('missing_goal', 'home_goal_diagnostics_invalid'),
    ('wrong_tolerance', 'home_goal_diagnostics_invalid'),
    ('old_time', 'home_goal_feedback_stale'),
])
def test_current_raw_diagnostics_must_be_complete_valid_fresh_and_match(fault, code):
    board = HomeBoard()
    def edit(value):
        if fault == 'wrong_goal': value['axes'][3]['goal_register'] = p.HOME[3]
        elif fault == 'invalid_feedback': value['feedback_valid'] = False
        elif fault == 'missing_axis': value['axes'].pop()
        elif fault == 'wrong_id': value['axes'][1]['id'] = 13
        elif fault == 'invalid_axis': value['axes'][1]['valid'] = False
        elif fault == 'missing_time': value['axes'][1].pop('sample_at_ms')
        elif fault == 'missing_goal': value['axes'][1].pop('goal_register')
        elif fault == 'wrong_tolerance': value['arrival_tolerance_ticks'] = 9
        elif fault == 'old_time': value['axes'][1]['sample_at_ms'] = 100
    board.edit_diagnostic = edit
    svc = service(board)
    with pytest.raises(ServiceError, match=f'^{code}$'):
        run_home(svc)
    assert svc.failure.code == code
    assert board.ops.count('home') == 1
    assert board.ops.count('cancel') == 1


def test_final_diagnostics_detect_changed_register_during_hold():
    board = HomeBoard()
    def edit(value):
        if board.diagnostic_count == 2:
            value['axes'][3]['goal_register'] += 1
    board.edit_diagnostic = edit
    with pytest.raises(ServiceError, match='^home_goal_register_mismatch$'):
        run_home(service(board))
    assert board.diagnostic_count == 2


@pytest.mark.parametrize('fault,code', [
    ('residual', 'arrival_target_error_exceeds_8'),
    ('never_arrives', 'home_timeout'),
    ('stale', 'unhealthy_feedback'),
    ('extra_write', 'unexpected_target_writes'),
    ('hold_write', 'unexpected_hold_writes'),
    ('session', 'session_changed'),
])
def test_current_raw_retains_existing_home_guards(fault, code):
    board = HomeBoard()
    def edit(value):
        if not value['reached']: return
        if fault == 'residual': value['positions'][0] += 9
        elif fault == 'never_arrives': value['reached'] = False
        elif fault == 'stale': value['feedback_age_ms'] = 251
        elif fault == 'extra_write': value['target_writes'] += 1
        elif fault == 'hold_write': value['hold_writes'] += 1
        elif fault == 'session': value['session_id'] = 'changed-offline-session'
    board.edit_status = edit
    with pytest.raises(ServiceError, match=f'^{code}$'):
        run_home(service(board))
    assert board.ops.count('home') == 1


def test_status_after_final_diagnostics_must_still_be_healthy():
    board = HomeBoard()
    def edit(value):
        if board.diagnostic_count == 2:
            value['positions'][0] += 9
    board.edit_status = edit
    with pytest.raises(ServiceError, match='^arrival_target_error_exceeds_8$'):
        run_home(service(board))


def test_timestamp_rollover_is_supported():
    board = HomeBoard()
    board.tick = 0xFFFFFFBE
    assert run_home(service(board))['status'] == 'reached'


def test_reached_flag_requires_both_terminal_state_and_phase():
    board = HomeBoard()
    def edit(value):
        if value['reached']:
            value['phase'] = 'moving'
    board.edit_status = edit
    with pytest.raises(ServiceError, match='^home_terminal_state_mismatch$'):
        run_home(service(board))


def test_final_status_past_deadline_cannot_report_success():
    board = HomeBoard()
    svc = service(board)
    def edit(value):
        if board.diagnostic_count == 2:
            svc._sleep(5)
    board.edit_status = edit
    with pytest.raises(ServiceError, match='^home_timeout$'):
        run_home(svc)


@pytest.mark.parametrize('stop_on_diagnostic', [1, 2])
def test_stop_during_goal_diagnostics_interrupts_without_retry(stop_on_diagnostic):
    board = HomeBoard()
    svc = service(board)
    entered, unblock = threading.Event(), threading.Event()
    results, stops, failures = [], [], []
    def edit(value):
        if board.diagnostic_count == stop_on_diagnostic:
            entered.set()
            assert unblock.wait(2), 'Test diagnostic was not released'
    board.edit_diagnostic = edit
    def call(callback, output):
        try:
            output.append(callback())
        except BaseException as exc:
            failures.append(exc)
    worker = threading.Thread(target=call, args=(lambda: run_home(svc), results))
    stopper = threading.Thread(target=call, args=(svc.stop, stops))
    worker.start()
    try:
        assert entered.wait(2)
        stopper.start()
        assert svc._interrupt.wait(2), 'Stop must signal before waiting for diagnostic I/O'
    finally:
        unblock.set()
        worker.join(2)
        if stopper.ident is not None:
            stopper.join(2)
    assert not worker.is_alive() and not stopper.is_alive()
    assert not failures
    assert results[0]['status'] == 'interrupted'
    assert stops[0]['status'] == 'stopped'
    assert board.ops.count('home') == 1
    assert board.ops.count('cancel') <= 1
