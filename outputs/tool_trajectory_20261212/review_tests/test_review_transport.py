"""Independent production codec/service/native protocol review; no devices."""
from pathlib import Path
import copy
import json
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'client'), str(ROOT / 'client/tests')]
from test_trajectory_native import NativeSerial
from test_feedback_client import Clock
from test_trajectory_service import START
from arm_absolute_client.transport import SerialTransport
from arm_absolute_client.protocol import decode_trajectory_reply, ProtocolError
from control.service import UnifiedControlService, ServiceError


class ReviewTransport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix='review-native-', dir=ROOT/'review_tests')
        cls.binary = Path(cls.temp.name)/'protocol_cli.exe'
        command = ['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-pedantic', '-O2',
                   '-I'+str(ROOT/'firmware/include'),
                   '-ID:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src',
                   str(ROOT/'firmware/native/protocol_cli.cpp'), '-o', str(cls.binary)]
        subprocess.run(command, check=True, capture_output=True, text=True, timeout=90)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def connected(self):
        clock = Clock()
        device = NativeSerial(self.binary, clock)
        service = UnifiedControlService(
            SerialTransport('OFFLINE-REVIEW', serial_factory=lambda **kw: device),
            start_heartbeat=False, clock=clock, sleeper=clock.sleep, motion_timeout_s=25)
        def cleanup():
            try:
                service.close()
            except ServiceError:
                pass
        self.addCleanup(cleanup)
        service.open()
        service.begin(workspace_clear=True, physical_stop_ready=True)
        return service, device

    @staticmethod
    def path(interval, count=80):
        for i in range(1, count+1):
            yield {'t_ms': i*interval, 'targets_ticks': START.copy()}

    def test_stale_sample_cannot_be_accepted_as_live_delta(self):
        service, device = self.connected()
        capture = {}
        def inspect(command, envelope):
            if 'status_delta' in envelope and not capture:
                capture.update(envelope=copy.deepcopy(envelope),
                               baseline=copy.deepcopy(service.transport._status_baseline))
            return envelope
        device.mutate = inspect
        result = service.follow_trajectory(self.path(100), start_ticks=START)
        self.assertEqual(result['status'], 'completed')
        bad = capture['envelope']
        delta = bad['status_delta']
        delta['samples'][0]['at_ms'] = (delta['board_time_ms']-1000) % 2**32
        with self.assertRaises(ProtocolError):
            decode_trajectory_reply(json.dumps(bad).encode(), bad['seq'],
                                    capture['baseline'], compact_requested=True)

    def test_dense_valid_path_exposes_uart_underflow(self):
        service, device = self.connected()
        with self.assertRaisesRegex(ServiceError, 'trajectory_underflow'):
            service.follow_trajectory(self.path(20, 200), start_ticks=START)
        print('dense_path_underflow', json.dumps({
            'points_sent': service._latest['trajectory']['last_point_seq'],
            'elapsed_ms': service._latest['trajectory']['elapsed_ms'],
            'max_command_bytes': max(x['command_bytes'] for x in device.metrics),
            'max_reply_bytes': max(x['reply_bytes'] for x in device.metrics)}))
        self.assertFalse(service._latest['trajectory']['active'])
        self.assertTrue(service._latest['torque_on'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
