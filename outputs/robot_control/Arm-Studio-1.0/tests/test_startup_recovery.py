"""Regression tests for a latched startup fault; hardware is always simulated."""
from copy import deepcopy
from pathlib import Path
import shutil
import tempfile
import unittest

from backend.control import ControlService
from backend.transport import DeviceError, FirmwareClient
from test_transport import FakeLink

ROOT = Path(__file__).resolve().parents[1]


class StartupLink(FakeLink):
    def __init__(self):
        super().__init__()
        self.value.update(state='fault', reason='servos_not_stationary', paused=True)
        for motor in self.value['servos']:
            motor.update(torque_enabled_raw=0, goal_ticks=0, origin_ticks=0)

    def exchange(self, request, timeout):
        if request['T'] == 521:
            self.value.update(paused=False, reason='current_position_hold_verified')
            for motor in self.value['servos']:
                motor['goal_ticks'] = motor['origin_ticks'] = motor['position_ticks']
        return super().exchange(request, timeout)


class StartupRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT / 'profiles', self.root / 'profiles')
        self.service = ControlService(self.root)
        self.link = StartupLink()
        self.service.client_factory = lambda port, profile: FirmwareClient(self.link)
        self.service.command('mode', {'mode': 'hardware'})
        self.request = dict(owner='manual', workspace_clear=True, stop_ready=True,
                            allow_hold=True, recover_startup_hold=True)

    def tearDown(self):
        self.service.shutdown()
        self.temp.cleanup()

    def test_explicit_recovery_establishes_manual_session_after_verified_hold(self):
        result = self.service.command('begin', self.request)
        self.assertTrue(result['connected'])
        self.assertTrue(result['torque_enabled'])
        self.assertEqual(result['owner'], 'manual')
        self.assertEqual(result['state'], 'ready')
        commands = [item['T'] for item in self.link.calls]
        self.assertEqual(commands.count(521), 1)
        self.assertGreaterEqual(commands.count(520), 4)
        self.assertNotIn(522, commands)
        self.assertFalse(self.link.closed)

    def test_begin_does_not_recover_without_distinct_recovery_request(self):
        request = dict(self.request, recover_startup_hold=False)
        with self.assertRaises(DeviceError):
            self.service.command('begin', request)
        self.assertEqual([item['T'] for item in self.link.calls], [510, 520])
        self.assertTrue(self.link.closed)

    def test_missing_confirmation_cannot_open_port_or_write(self):
        for field in ['allow_hold', 'workspace_clear', 'stop_ready']:
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.service.command('begin', dict(self.request, **{field: False}))
        self.assertEqual(self.link.calls, [])

    def test_status_explains_startup_fault_without_polling(self):
        self.service.command('diagnose', {})
        calls = len(self.link.calls)
        issue = self.service.status()['control_issue']
        self.assertTrue(issue['can_recover_startup_hold'])
        self.assertIn('上电', issue['title'])
        self.assertIn('关闭', issue['detail'])
        self.assertEqual(len(self.service.status()['servo_feedback']), 6)
        self.assertEqual(len(self.link.calls), calls)

    def test_diagnostic_reports_motion_flags_and_target(self):
        report = self.service.command('diagnose', {})
        motor = report['servos'][0]
        self.assertEqual(motor['moving_raw'], 0)
        self.assertEqual(motor['speed_steps_s'], 0)
        self.assertEqual(motor['goal_ticks'], 0)

    def test_no_recovery_for_initialized_origins_torque_or_other_faults(self):
        variants = [('origin_ticks', 2048), ('torque_enabled_raw', 1),
                    ('moving_raw', 1), ('speed_steps_s', 3),
                    ('voltage_v', 9), ('temperature_c', 65), ('status_error_bits', 1)]
        for key, value in variants:
            with self.subTest(key=key):
                self.link = StartupLink()
                self.link.value['servos'][0][key] = value
                with self.assertRaises(DeviceError):
                    self.service.command('begin', self.request)
                self.assertNotIn(521, [item['T'] for item in self.link.calls])
                self.assertTrue(self.link.closed)
        self.link = StartupLink()
        self.link.value['reason'] = 'arrival_timeout_no_retry'
        with self.assertRaises(DeviceError):
            self.service.command('begin', self.request)
        self.assertNotIn(521, [item['T'] for item in self.link.calls])

    def test_position_drift_across_readings_prevents_hold(self):
        def drift(request, reply):
            if request['T'] == 520:
                self.link.value['servos'][0]['position_ticks'] += 2
        self.link.rewrite = drift
        with self.assertRaises(DeviceError):
            self.service.command('begin', self.request)
        self.assertNotIn(521, [item['T'] for item in self.link.calls])
        self.assertTrue(self.link.closed)

    def test_stop_during_last_feedback_prevents_hold(self):
        def stop(request, reply):
            if len([item for item in self.link.calls if item['T'] == 520]) == 4:
                self.service.command('stop', {})
        self.link.rewrite = stop
        with self.assertRaises(DeviceError):
            self.service.command('begin', self.request)
        self.assertNotIn(521, [item['T'] for item in self.link.calls])
        self.assertTrue(self.link.closed)

    def test_failed_hold_verification_keeps_controls_locked_and_latest_feedback(self):
        def fail(request, reply):
            if request['T'] == 521:
                reply.update(state='fault', reason='hold_settling_timeout_no_retry', paused=True)
                reply['servos'][0]['torque_enabled_raw'] = 0
        self.link.rewrite = fail
        with self.assertRaises(DeviceError):
            self.service.command('begin', self.request)
        self.assertFalse(self.service.status()['connected'])
        self.assertFalse(self.service.status()['torque_enabled'])
        self.assertEqual(self.service.status()['control_issue']['code'], 'hold_settling_timeout_no_retry')
        self.assertEqual([item['T'] for item in self.link.calls].count(521), 1)
        self.assertTrue(self.link.closed)

    def test_ready_reply_with_wrong_hold_origin_does_not_start_session(self):
        def corrupt(request, reply):
            if request['T'] == 521:
                reply['servos'][0]['origin_ticks'] += 10
        self.link.rewrite = corrupt
        with self.assertRaises(DeviceError):
            self.service.command('begin', self.request)
        self.assertFalse(self.service.status()['connected'])
        self.assertTrue(self.link.closed)


if __name__ == '__main__':
    unittest.main()
