"""Tests for the reviewed one-shot hardware diagnostic plan, using fake servos."""
import importlib.util
from pathlib import Path
import unittest
from backend.transport import FirmwareClient, DeviceError
from test_startup_recovery import StartupLink

spec = importlib.util.spec_from_file_location('arrival_probe', Path(r'D:\arms\work\robot_control\diagnose_arrival_fault.py'))
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


class ArrivalLink(StartupLink):
    def __init__(self):
        super().__init__()
        self.value.update(reason='arrival_timeout_no_retry')
        for motor in self.value['servos']:
            servo_id = motor['id']
            motor.update(torque_enabled_raw=1, position_ticks=probe.PLAN['expected_positions'][servo_id],
                         goal_ticks=probe.PLAN['original_origins'][servo_id], origin_ticks=probe.PLAN['original_origins'][servo_id])
        self.value['servos'][0]['goal_ticks'] = 2053


class ArrivalProbeTests(unittest.TestCase):
    def test_one_hold_one_move_no_return_or_release(self):
        link = ArrivalLink()
        client = FirmwareClient(link)
        client.handshake()
        report = {}
        probe.reviewed_probe(client, report, wait=lambda _: None)
        writes = [item for item in link.calls if item['T'] >= 521]
        self.assertEqual([item['T'] for item in writes], [521, 522])
        self.assertEqual(writes[-1]['axis'], 0)
        self.assertEqual(writes[-1]['delta'], 10)
        self.assertEqual(writes[-1]['speed'], 20)
        self.assertTrue(report['motion_passed'])

    def test_changed_pose_or_origin_prevents_all_writes(self):
        for key, delta in [('position_ticks', 4), ('origin_ticks', 1), ('goal_ticks', 1)]:
            with self.subTest(key=key):
                link = ArrivalLink()
                link.value['servos'][0][key] += delta
                client = FirmwareClient(link)
                client.handshake()
                with self.assertRaises(DeviceError):
                    probe.reviewed_probe(client, {}, wait=lambda _: None)
                self.assertFalse(any(item['T'] >= 521 for item in link.calls))

    def test_hold_failure_prevents_probe_and_no_retry(self):
        link = ArrivalLink()
        link.raise_on = 521
        client = FirmwareClient(link)
        client.handshake()
        with self.assertRaises(DeviceError):
            probe.reviewed_probe(client, {}, wait=lambda _: None)
        self.assertEqual([item['T'] for item in link.calls if item['T'] >= 521], [521])

    def test_probe_failure_does_not_retry_or_return(self):
        link = ArrivalLink()
        link.raise_on = 522
        client = FirmwareClient(link)
        client.handshake()
        with self.assertRaises(DeviceError):
            probe.reviewed_probe(client, {}, wait=lambda _: None)
        self.assertEqual([item['T'] for item in link.calls if item['T'] >= 521], [521, 522])
