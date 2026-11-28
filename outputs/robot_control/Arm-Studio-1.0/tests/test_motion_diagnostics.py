"""Reproduce disconnected capability loss and motion-first hold handling."""
from copy import deepcopy
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

from backend.control import ControlService, control_issue
from backend.transport import FirmwareClient, DeviceError, assert_ready
from test_initial_transport import WideLink

ROOT = Path(__file__).resolve().parents[1]


class MotionDiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.guard = patch('serial.Serial', side_effect=AssertionError('Physical serial forbidden'))
        self.guard.start()
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT/'profiles', self.root/'profiles')
        self.service = ControlService(self.root)
        self.link = WideLink()
        self.service.client_factory = lambda *_: FirmwareClient(self.link)
        self.service.command('mode', {'mode': 'hardware'})

    def tearDown(self):
        self.service.shutdown()
        self.temp.cleanup()
        self.guard.stop()

    def test_diagnose_retains_capability_without_grant_or_serial_owner(self):
        self.service.command('diagnose', {})
        state = self.service.status()
        self.assertTrue(state['continuous_supported'])
        self.assertTrue(state['manual_range']['supported'])
        self.assertTrue(state['capabilities_known'])
        self.assertFalse(state['manual_range']['enabled'])
        self.assertFalse(state['motion_ready'])
        self.assertFalse(state['connected'])
        self.assertTrue(self.link.closed)
        before = len(self.link.calls)
        for _ in range(10): self.service.status()
        self.assertEqual(len(self.link.calls), before)

    def test_failed_begin_keeps_capability_but_fault_remains_locked(self):
        self.link.value.update(state='fault', reason='inactive_joint_moved')
        with self.assertRaises(DeviceError):
            self.service.command('begin', {'workspace_clear': True, 'stop_ready': True})
        state = self.service.status()
        self.assertTrue(state['continuous_supported'])
        self.assertTrue(state['manual_range']['supported'])
        self.assertFalse(state['motion_ready'])
        self.assertEqual(state['control_issue']['code'], 'inactive_joint_moved')
        self.assertEqual([r['T'] for r in self.link.calls], [510, 520])

    def test_port_change_invalidates_cached_capability(self):
        self.service.command('diagnose', {})
        self.service.command('mode', {'mode': 'hardware', 'port': 'COM4'})
        self.assertFalse(self.service.status()['capabilities_known'])
        self.assertFalse(self.service.status()['manual_range']['supported'])

    def test_inactive_fault_names_actual_joint_and_error(self):
        snapshot = deepcopy(self.link.value)
        snapshot.update(state='fault', reason='inactive_joint_moved')
        motor = next(m for m in snapshot['servos'] if m['id'] == 14)
        motor.update(goal_ticks=2257, position_ticks=2251)
        issue = control_issue(snapshot)
        self.assertIn('肘部 ID 14', issue['detail'])
        self.assertIn('6 tick', issue['detail'])
        self.assertNotIn('小步', issue['title'])
        self.assertFalse(issue['can_recover_startup_hold'])

    def test_manual_session_defers_whole_arm_position_audit_until_exit(self):
        snapshot = deepcopy(self.link.value)
        snapshot.update(firmware='roarm-servo-console-0.3.7',manual_range_enabled=True,
                        manual_audit_policy='session_boundaries-v1')
        motor = next(m for m in snapshot['servos'] if m['id'] == 14)
        motor['position_ticks'] = motor['goal_ticks']-6
        assert_ready(snapshot)
        motor['position_ticks'] = motor['goal_ticks']-25
        motor.update(moving_raw=1, speed_steps_s=5)
        assert_ready(snapshot)
        snapshot['manual_range_enabled'] = False
        with self.assertRaises(DeviceError): assert_ready(snapshot)

    def test_old_firmware_cannot_expand_tolerance(self):
        snapshot = deepcopy(self.link.value)
        snapshot.update(firmware='roarm-servo-console-0.3.6',hold_tolerance_ticks=16)
        snapshot['servos'][3]['position_ticks'] -= 6
        with self.assertRaises(DeviceError): assert_ready(snapshot)

    def motion_client(self):
        def rewrite(request, reply):
            reply['manual_audit_policy'] = 'session_boundaries-v1'
            if request['T'] == 510: reply['build'] = 'roarm-servo-console-0.3.7'
            if request['T'] == 541: reply['reason'] = 'manual_session_end_verified'
        self.link.rewrite = rewrite
        state = self.service.command('begin', {'workspace_clear': True, 'stop_ready': True})
        sid = state['session_id']
        self.service.command('manual_range_enable', {'session_id': sid, 'confirm_range': True,
                                                    'workspace_clear': True, 'stop_ready': True})
        return self.service._client, sid

    def test_selected_moving_joint_is_rejected_before_motion_command(self):
        client, _ = self.motion_client()
        self.link.value['servos'][0]['moving_raw'] = 1
        with self.assertRaisesRegex(DeviceError, 'Selected joint'):
            client.continuous_start(0,1,60,self.link.value['servos'][0]['position_ticks'])
        self.assertNotIn(530, [r['T'] for r in self.link.calls])

    def test_saving_pose_still_requires_all_joints_stationary(self):
        _, sid = self.motion_client()
        self.link.value['servos'][3]['moving_raw'] = 1
        with self.assertRaisesRegex(DeviceError, 'all joints stationary'):
            self.service.command('initial_save', {'session_id': sid,'confirm_save': True,'accept_actual': True})
        self.assertFalse((self.root/'data/initial-position-hardware.json').exists())


if __name__ == '__main__': unittest.main()
