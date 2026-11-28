"""Regression tests for fault-state controls and precise arrival diagnostics."""
import unittest
from backend.control import control_issue
import test_control as control_tests
from test_transport import feedback


class ArrivalIssueTests(unittest.TestCase):
    def test_arrival_error_identifies_joint_target_and_actual(self):
        snapshot = feedback()
        snapshot.update(state='fault', reason='arrival_timeout_no_retry', paused=True)
        snapshot['servos'][0].update(position_ticks=2058, goal_ticks=2048)
        issue = control_issue(snapshot)
        self.assertEqual(issue['deviations'][0]['id'], 11)
        self.assertEqual(issue['deviations'][0]['error_ticks'], 10)
        self.assertIn('底盘', issue['detail'])
        self.assertIn('2058', issue['detail'])
        self.assertIn('2048', issue['detail'])


class ArrivalReadinessTests(unittest.TestCase):
    setUp = control_tests.ServiceTests.setUp
    tearDown = control_tests.ServiceTests.tearDown
    hardware = control_tests.ServiceTests.hardware
    begin = control_tests.ServiceTests.begin

    def test_connected_fault_is_not_motion_ready_but_can_refresh(self):
        self.hardware()
        session = self.begin()
        self.assertTrue(self.service.status()['motion_ready'])
        self.links[0].value.update(state='fault', reason='arrival_timeout_no_retry', paused=True)
        self.links[0].value['servos'][0]['goal_ticks'] -= 10
        state = self.service.command('refresh', {'session_id': session})
        self.assertTrue(state['connected'])
        self.assertFalse(state['motion_ready'])
        self.assertTrue(state['torque_enabled'])
