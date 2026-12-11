"""Offline regression for optional vision and existing real sampling latency."""
import copy
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from pilot.__main__ import main, plan_result
from pilot.evidence import FileSupervisor
from pilot.planning import ROOT, identity, read_json
from pilot.runner import reserve_action, run_action
from pilot.sampling import StationarySession, sampling_timing, verify_window, write_json
from support import plan, readiness, sample, service_for, status

REAL_SAMPLE = Path('D:/codex/机械臂/eye_to_hand_20261211/evidence/calibration-20261212/sample-001/stationary-sample.json')


def recorded_sample():
    value = read_json(REAL_SAMPLE)
    state = value['robot_rows'][0]['state']
    scope = dict(firmware=state['firmware'], absolute_bounds_ticks=state['limits'],
                 max_step_ticks=22, origin_ticks=state['positions'])
    return value, scope


class IntegrationFixTests(unittest.TestCase):
    def test_snapshot_requires_explicit_boolean_synthetic_provenance(self):
        snapshot = dict(state=status(), source='in-memory regression only', recorded_at_unix_ns=time.time_ns())
        actions = [dict(axis='base', target_ticks=2050)]
        for invalid in ('missing', None, 0, 1, 'false'):
            candidate = dict(snapshot)
            if invalid != 'missing':
                candidate['synthetic'] = invalid
            result = plan_result(candidate, actions, 'provenance-test')
            with self.subTest(value=invalid):
                self.assertEqual(result['status'], 'blocked')
                self.assertIsNone(result['origin_ticks'])
        for explicit in (True, False):
            # Input-shape test only: the False case is not saved or executed.
            result = plan_result({**snapshot, 'synthetic': explicit}, actions, 'provenance-test')
            self.assertEqual(result['status'], 'planned')
            self.assertIs(result['plan']['synthetic'], explicit)

    def test_no_vision_file_default_runs_with_existing_stop_checks(self):
        p = plan()
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            stop = Path(tmp)/'operator-stop.flag'
            supervisor = FileSupervisor(None, stop, p)
            supervisor()
            service, board, cancelled = service_for(p, supervisor=supervisor)
            result = run_action(service, p, 0, Path(tmp), p['origin_ticks'],
                                readiness=readiness, supervisor=supervisor,
                                cancelled=cancelled, sampler=sample)
            self.assertTrue(result['ok'], result)
            self.assertEqual([op for op, _ in board.ops].count('move_axis'), 1)
            stop.touch()
            with self.assertRaisesRegex(ValueError, 'Operator stop'):
                supervisor()

    def test_existing_real_sample_window_accepts_actual_host_latency(self):
        value, scope = recorded_sample()
        ticks, _ = verify_window(value['robot_rows'], value['camera'], scope,
                                 host_clock_id=value['camera']['host_clock_id'])
        self.assertEqual(ticks, value['positions_ticks'])
        measured = sampling_timing(value['robot_rows'])
        self.assertEqual(measured['max_request_latency_ns'], 463077100)
        self.assertEqual(measured['max_feedback_completion_gap_ns'], 528100900)

    def test_session_accepts_recorded_request_duration_and_inter_record_gap(self):
        value, scope = recorded_sample()
        rows = value['robot_rows'][:2]
        states = iter(row['state'] for row in rows)
        class ReplayService:
            def status(self): return next(states)
        view = StationarySession(ReplayService(), dict(identity=identity(rows[0]['state']),
                                  origin_ticks=scope['origin_ticks'], scope=scope), threading.Event())
        stamps = [t for row in rows for t in (row['request_start_ns'], row['request_end_ns'])]
        with patch('pilot.sampling.time.monotonic_ns', side_effect=stamps):
            self.assertEqual(view.status(), rows[0]['state'])
            self.assertEqual(view.status(), rows[1]['state'])

    def test_cli_does_not_require_vision_and_rejects_synthetic_plan_before_devices(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            path = Path(tmp)/'plan.json'
            write_json(path, plan())
            with self.assertRaisesRegex(ValueError, 'Synthetic plan cannot access devices'):
                main(['execute', '--execute', '--plan', str(path), '--action-index', '0',
                      '--readiness', str(Path(tmp)/'readiness.json'), '--stop-file', str(Path(tmp)/'stop.flag')])

    def test_explicit_vision_file_is_still_strict(self):
        p = plan()
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            stop = Path(tmp)/'stop.flag'
            with self.assertRaises(FileNotFoundError):
                FileSupervisor(Path(tmp)/'absent-vision.json', stop, p)()
            # An actual historical capture is not a current supervision record.
            with self.assertRaisesRegex(ValueError, 'Live supervision'):
                FileSupervisor(REAL_SAMPLE, stop, p)()

    def test_request_over_two_seconds_and_stale_board_feedback_still_fail(self):
        for change in ('request_latency', 'board_age'):
            value, scope = recorded_sample()
            rows = copy.deepcopy(value['robot_rows'])
            if change == 'request_latency':
                rows[0]['request_end_ns'] = rows[0]['request_start_ns']+2_000_000_001
            else:
                rows[0]['state']['feedback_age_ms'] = 251
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_window(rows, value['camera'], scope, host_clock_id=value['camera']['host_clock_id'])

    def test_board_loss_in_pre_or_post_sample_prevents_next_segment(self):
        for lost_at in ('before', 'after'):
            p = plan([dict(axis='base', target_ticks=x) for x in (2050,2040)])
            with self.subTest(lost_at=lost_at), tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
                out, expected = reserve_action(p, 0, runs_root=tmp)
                supervisor = FileSupervisor(None, Path(tmp)/'stop.flag', p)
                service, board, cancelled = service_for(p, supervisor=supervisor)
                def sampling(service, plan_value, output, cancelled):
                    if output.name == lost_at:
                        return dict(ok=False, error='Board visibility failed in stationary capture')
                    return sample(service, plan_value, output, cancelled)
                result = run_action(service, p, 0, out, expected, readiness=readiness,
                                    supervisor=supervisor, cancelled=cancelled, sampler=sampling)
                self.assertFalse(result['ok'])
                self.assertTrue(result['port_closed'])
                self.assertEqual([op for op, _ in board.ops].count('move_axis'), 0 if lost_at == 'before' else 1)
                with self.assertRaisesRegex(ValueError, 'Previous action failed'):
                    reserve_action(p, 1, runs_root=tmp)

    def test_json_writer_always_emits_lf(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            path = Path(tmp)/'report.json'
            write_json(path, dict(lines=['one','two']))
            self.assertNotIn(b'\r', path.read_bytes())
            self.assertTrue(path.read_bytes().endswith(b'\n'))


if __name__ == '__main__': unittest.main()
