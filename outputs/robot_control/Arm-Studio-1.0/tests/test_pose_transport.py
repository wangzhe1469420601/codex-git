"""Pose capability admission tests; no physical serial or guessed wire commands."""
from copy import deepcopy
import unittest

from backend.transport import DeviceError, FirmwareClient
from test_transport import FakeLink
from test_startup_home import StartupLink


class PoseTransportTests(unittest.TestCase):
    def test_default_has_no_pose_or_acceleration_capability(self):
        client = FirmwareClient(FakeLink())
        self.assertFalse(client.pose_control_supported)
        self.assertFalse(client.pose_acceleration_supported)

    def test_known_legacy_firmware_does_not_claim_sync_pose(self):
        link = FakeLink()
        client = FirmwareClient(link)
        result = client.handshake()
        self.assertFalse(result['pose_control_supported'])
        self.assertFalse(result['pose_acceleration_supported'])
        self.assertFalse(result['automatic_saved_home'])
        self.assertIn('synchronized', client.pose_control_reason)

    def test_legacy_advertisement_cannot_enable_unimplemented_protocol(self):
        link = FakeLink()
        link.rewrite = lambda request, reply: reply.update(
            pose_control_supported=True, pose_acceleration_supported=True,
            pose_control_policy='sync_absolute_targets-v1', automatic_saved_home=False)
        client = FirmwareClient(link)
        self.assertFalse(client.handshake()['pose_control_supported'])
        self.assertFalse(client.pose_control_supported)

    def test_startup_board_reports_actual_autohome_policy(self):
        link = StartupLink()
        client = FirmwareClient(link)
        result = client.handshake()
        self.assertTrue(result['automatic_saved_home'])
        self.assertEqual(result['startup_home_policy'], 'voltage_cycle_full_target-v1')
        self.assertFalse(result['pose_control_supported'])
        self.assertEqual([c['T'] for c in link.calls], [510])

    def test_pose_request_never_falls_back_to_discrete_or_continuous_motion(self):
        link = FakeLink()
        client = FirmwareClient(link)
        client.handshake()
        positions = {m['id']: m['position_ticks'] for m in link.value['servos']}
        before = deepcopy(link.value)
        progress = []
        with self.assertRaisesRegex(DeviceError, 'synchronized'):
            client.move_pose(positions, 40, 5, lambda: False, progress.append)
        self.assertEqual([c['T'] for c in link.calls], [510])
        self.assertEqual(link.value, before)
        self.assertEqual(progress, [])

    def test_pose_without_handshake_has_no_io(self):
        link = FakeLink()
        client = FirmwareClient(link)
        with self.assertRaises(DeviceError):
            client.move_pose({}, 40, 5, lambda: False, lambda _: None)
        self.assertEqual(link.calls, [])

    def test_closed_pose_has_no_io_or_torque_mutation(self):
        link = FakeLink()
        client = FirmwareClient(link)
        client.handshake()
        client.close()
        with self.assertRaises(DeviceError):
            client.move_pose({}, 40, 5, lambda: False, lambda _: None)
        self.assertEqual([c['T'] for c in link.calls], [510])
        self.assertTrue(all(m['torque_enabled_raw'] == 1 for m in link.value['servos']))

    def test_cancelled_pose_is_cancelled_without_serial_query(self):
        link = FakeLink()
        client = FirmwareClient(link)
        with self.assertRaisesRegex(DeviceError, 'cancelled'):
            client.move_pose({}, 40, 5, lambda: True, lambda _: None)
        self.assertEqual(link.calls, [])

    def test_unknown_new_build_does_not_become_supported_by_advertisement(self):
        link = FakeLink()
        link.rewrite = lambda request, reply: reply.update(
            build='roarm-servo-console-0.3.99', pose_control_supported=True)
        client = FirmwareClient(link)
        with self.assertRaisesRegex(DeviceError, 'Unsupported'):
            client.handshake()
        self.assertFalse(client.pose_control_supported)
        self.assertEqual([c['T'] for c in link.calls], [510])

    def test_failed_rehandshake_clears_all_pose_admission(self):
        link = FakeLink()
        client = FirmwareClient(link)
        client.handshake()
        client.pose_control_supported = True
        client.pose_acceleration_supported = True
        client.automatic_saved_home = True
        link.raise_on = 510
        with self.assertRaises(DeviceError):
            client.handshake()
        self.assertFalse(client.pose_control_supported)
        self.assertFalse(client.pose_acceleration_supported)
        self.assertIsNone(client.automatic_saved_home)


if __name__ == '__main__':
    unittest.main()
