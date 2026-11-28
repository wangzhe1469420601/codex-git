"""Offline compatibility and holding-fault regression tests."""
import unittest
from backend.control import control_issue
from backend.transport import FirmwareClient, DeviceError
from tests.test_transport import FakeLink, feedback


class DiagnosticFirmwareTests(unittest.TestCase):
    def link_for(self, **changes):
        link = FakeLink()
        def rewrite(request, reply):
            if request['T'] == 510:
                reply.update(build='roarm-servo-console-0.3.4', readonly_servo_tuning=True)
                reply.update(changes)
        link.rewrite = rewrite
        return link

    def test_new_build_accepts_feedback_without_motion(self):
        link = self.link_for()
        client = FirmwareClient(link)
        client.handshake()
        self.assertEqual(client.refresh()['firmware'], 'roarm-servo-console-0.3.4')
        self.assertEqual([c['T'] for c in link.calls], [510, 520])

    def test_new_build_cannot_weaken_original_limits(self):
        for changes in ({'max_step_ticks': 32}, {'max_from_start_ticks': 64},
                        {'readonly_servo_tuning': False}, {'protocol': 3}):
            with self.assertRaisesRegex(DeviceError, 'Unsupported'):
                FirmwareClient(self.link_for(**changes)).handshake()

    def test_holding_fault_names_wrist_and_actual_deviation(self):
        snapshot = feedback()
        snapshot.update(state='fault', reason='position_changed_while_holding', paused=True)
        snapshot['servos'][4].update(position_ticks=2501, goal_ticks=2506)
        issue = control_issue(snapshot)
        self.assertIn('保持', issue['title'])
        self.assertIn('腕部', issue['detail'])
        self.assertIn('2501', issue['detail'])
        self.assertIn('2506', issue['detail'])
        self.assertFalse(issue['can_recover_startup_hold'])
