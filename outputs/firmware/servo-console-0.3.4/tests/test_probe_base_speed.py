"""One-shot speed probe tests, using only in-memory feedback."""
import importlib.util
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('probe_base_speed', ROOT/'host/probe_base_speed.py')
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)
sys.path.insert(0, str(probe.APP/'tests'))
from test_transport import FakeLink
from backend.transport import FirmwareClient, DeviceError


class ProbeTests(unittest.TestCase):
    def setUp(self):
        self.link = FakeLink()
        for motor in self.link.value['servos']:
            key = motor['id']
            motor.update(position_ticks=probe.PLAN['positions'][key],
                         goal_ticks=probe.PLAN['origins'][key], origin_ticks=probe.PLAN['origins'][key])
        self.client = FirmwareClient(self.link)
        self.client.handshake()

    def test_one_move_and_no_hold_release_or_return(self):
        report = {}
        probe.run_probe(self.client, report, wait=lambda _: None)
        writes = [c for c in self.link.calls if c['T'] >= 521]
        self.assertEqual(len(writes), 1)
        self.assertEqual((writes[0]['T'], writes[0]['axis'], writes[0]['delta'], writes[0]['speed']), (522, 0, 10, 100))
        self.assertTrue(report['motion_passed'])
        self.assertEqual(report['final_snapshot']['servos'][0]['goal_ticks'], 2043)

    def test_fault_or_changed_origin_prevents_all_writes(self):
        self.link.value['state'] = 'fault'
        with self.assertRaises(DeviceError):
            probe.run_probe(self.client, {}, wait=lambda _: None)
        self.assertFalse(any(c['T'] >= 521 for c in self.link.calls))
        self.link.value['state'] = 'ready'
        self.link.value['servos'][0]['origin_ticks'] += 1
        with self.assertRaises(DeviceError):
            probe.run_probe(self.client, {}, wait=lambda _: None)
        self.assertFalse(any(c['T'] >= 521 for c in self.link.calls))

    def test_position_drift_prevents_motion(self):
        count = 0
        def drift(request, reply):
            nonlocal count
            if request['T'] == 520:
                count += 1
                if count == 2:
                    reply['servos'][0]['position_ticks'] += 2
        self.link.rewrite = drift
        with self.assertRaises(DeviceError):
            probe.run_probe(self.client, {}, wait=lambda _: None)
        self.assertFalse(any(c['T'] >= 521 for c in self.link.calls))

    def test_failed_move_never_retried(self):
        self.link.raise_on = 522
        report = {}
        with self.assertRaises(DeviceError):
            probe.run_probe(self.client, report, wait=lambda _: None)
        self.assertEqual([c['T'] for c in self.link.calls if c['T'] >= 521], [522])
        self.assertFalse(report['motion_passed'])


if __name__ == '__main__':
    unittest.main()
