"""Protocol failure injection with no hardware access."""
from copy import deepcopy
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('read_tuning', ROOT/'host/read_tuning.py')
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)


class FakeLink:
    def __init__(self, rewrite=None):
        self.closed = False
        self.calls = []
        self.rewrite = rewrite

    def exchange(self, request, timeout):
        self.calls.append(deepcopy(request))
        reply = dict(T=request['T']*10+1, req=request['req'], session=123,
                     token=456, ok=True, bus_writes=2)
        if request['T'] == 510:
            reply.update(build=reader.BUILD, protocol=2, readonly_servo_tuning=True,
                         max_step_ticks=10, max_from_start_ticks=32, startup_hold=True,
                         homing=False, home_active=False, state='fault', reason='arrival_timeout_no_retry')
        else:
            reply.update(id=request['id'], model_raw=777, readonly=True, p_raw=16, d_raw=2, i_raw=0,
                         deadband_cw_ticks=6, deadband_ccw_ticks=7,
                         registers_21_30=[16, 2, 0, 0, 0, 6, 7, 0, 0, 0],
                         acceleration_raw=5, goal_speed_ticks_s=20,
                         position_ticks=2058, goal_ticks=2048, torque_enabled_raw=1,
                         torque_limit_raw=1000, load_raw_signed=88, current_raw_signed=4,
                         status_error_bits=0, voltage_v=12.1, temperature_c=34,
                         mode_raw=0, speed_steps_s=0, moving_raw=0)
        if self.rewrite:
            self.rewrite(request, reply)
        return reply

    def close(self):
        self.closed = True


class TuningTests(unittest.TestCase):
    def test_collect_six_readonly_results_closes_and_redacts(self):
        link = FakeLink()
        result = reader.collect(link)
        self.assertTrue(link.closed)
        self.assertEqual(result['command_counts'], {'510': 2, '511': 6})
        self.assertEqual([m['id'] for m in result['servos']], list(reader.IDS))
        self.assertEqual(result['bus_writes_before'], result['bus_writes_after'])
        self.assertNotIn('token', str(result))
        self.assertNotIn('session', str(result))

    def test_unsupported_or_moving_firmware_sends_no_tuning_query(self):
        for changes in ({'build': 'roarm-servo-console-0.3.3'}, {'readonly_servo_tuning': False},
                        {'state': 'moving'}, {'home_active': True}, {'max_step_ticks': 32}):
            link = FakeLink(lambda request, reply: reply.update(changes))
            with self.assertRaises(RuntimeError):
                reader.collect(link)
            self.assertTrue(link.closed)
            self.assertEqual(len(link.calls), 1)

    def test_restarted_board_or_wrong_reply_is_rejected_without_retry(self):
        for changes in ({'session': 124}, {'T': 5201}, {'req': -1}, {'ok': False}):
            link = FakeLink(lambda request, reply: reply.update(changes) if request['T'] == 511 else None)
            with self.assertRaises(RuntimeError):
                reader.collect(link)
            self.assertTrue(link.closed)
            self.assertEqual(len(link.calls), 2)

    def test_servo_identity_bad_register_or_bus_write_is_rejected(self):
        for changes in ({'id': 99}, {'p_raw': True}, {'deadband_cw_ticks': 5},
                        {'registers_21_30': []}, {'model_raw': 0}, {'bus_writes': 3}):
            link = FakeLink(lambda request, reply: reply.update(changes) if request['T'] == 511 else None)
            with self.assertRaises(RuntimeError):
                reader.collect(link)
            self.assertTrue(link.closed)
            self.assertEqual(len(link.calls), 2)

    def test_link_failure_closes_without_retry(self):
        def broken(request, reply):
            raise OSError('Injected device disconnect')
        link = FakeLink(broken)
        with self.assertRaises(OSError):
            reader.collect(link)
        self.assertTrue(link.closed)
        self.assertEqual(len(link.calls), 1)


if __name__ == '__main__':
    unittest.main()
