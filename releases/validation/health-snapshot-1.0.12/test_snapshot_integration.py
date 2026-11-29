"""Original fault evidence through the production client, service and serial parser."""
import copy
import json
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import patch

from native_link import Emulator

APP = Path('D:/arms/outputs/robot_control/Arm-Studio-1.0')
sys.path.insert(0, str(APP))
from backend import startup_home, transport
from backend.control import control_issue
from backend.transport import DeviceError, FirmwareClient, SerialLink


class TimedSerial:
    """115200 baud 8N1, 100 ms start / 40 ms other processing allowance, with a virtual clock."""
    def __init__(self, board):
        self.board = board
        self.now = 0.0
        self.write_timeout = .5
        self.pending = b''
        self.consumed = 0
        self.started = 0.0
        self.previous_start = 0.0
        self.drop_compact = False
        self.measurements = []

    def write(self, payload):
        request = json.loads(payload)
        if self.drop_compact:
            request.pop('servo_rows_v1', None)
        self.now += len(payload) * 10 / 115200
        processing = .1 if request['T']==530 else .04
        self.now += processing
        self.board.advance_ms += round((self.now - self.previous_start) * 1000)
        self.previous_start = self.now
        response = self.board.exchange(request, 3)
        self.pending = json.dumps(response, separators=(',', ':')).encode() + b'\r\n'
        self.consumed = 0
        self.started = self.now
        self.measurements.append(dict(command=request['T'], compact='servo_rows_v1' in request,
            response_bytes=len(self.pending), total_ms=processing*1000+(len(payload)+len(self.pending))*10000/115200))
        return len(payload)

    @property
    def in_waiting(self):
        arrived = min(len(self.pending), int((self.now - self.started) * 11520))
        return max(0, arrived - self.consumed)

    def read(self, count):
        if self.in_waiting < count:
            self.now = min(self.now + .08, self.started + (self.consumed + count) / 11520 + 1e-9)
        count = min(count, self.in_waiting)
        data = self.pending[self.consumed:self.consumed+count]
        self.consumed += count
        return data

    def close(self):
        pass


class SnapshotTests(unittest.TestCase):
    def setUp(self):
        self.guard = patch('serial.Serial', side_effect=AssertionError('Physical serial forbidden'))
        self.guard.start()
        self.board = Emulator()
        self.board.fields['health_pulse'] = True
        self.client = FirmwareClient(self.board.link())
        self.client.handshake()

    def tearDown(self):
        self.client.close()
        self.board.close()
        self.guard.stop()

    def test_original_voltage_survives_healthy_cleanup_and_recovery(self):
        fault = self.client.refresh()
        diag = fault['startup_diagnostic']
        self.assertEqual(diag['health_check'], 'voltage_low')
        self.assertEqual(diag['fault_sample']['voltage_decivolts'], 99)
        self.assertEqual(fault['servos'][2]['voltage_v'], 12)
        self.assertTrue(fault['startup_stop_verified'])
        message = control_issue(fault)
        self.assertIn('当时读数 99', message['detail'])
        self.assertIn('ID 13', message['detail'])
        self.assertTrue(message['can_recover_manual_hold'])
        current = self.client.recover_manual_hold()
        self.assertEqual(current['startup_diagnostic'], diag)
        self.assertEqual(current['startup_target_writes'], 1)
        self.assertEqual(current['startup_stop_writes'], 1)

    def test_malformed_diagnostic_fails_closed_without_keyerror(self):
        valid = self.client.refresh()
        for bad in (None, [], 'bad', {}, {'id': 13}, dict(valid['startup_diagnostic']['fault_sample'], sample_ms=True)):
            changed = copy.deepcopy(valid)
            changed['startup_diagnostic']['fault_sample'] = bad
            with self.subTest(sample=bad), self.assertRaises(ValueError):
                startup_home.metadata(changed)
            self.assertEqual(startup_home.health_message(changed['startup_diagnostic']), '')
        changed = copy.deepcopy(valid)
        changed['startup_diagnostic']['health_check'] = []
        with self.assertRaises(ValueError):
            startup_home.metadata(changed)

    def test_feedback_missing_has_no_borrowed_snapshot(self):
        self.board.close()
        self.board = Emulator()
        self.client = FirmwareClient(self.board.link())
        self.client.handshake()
        self.board.advance_ms = 2300
        self.client.refresh()
        self.board.fields['missing'] = 13
        self.board.advance_ms = 400
        with self.assertRaises(DeviceError):
            self.client.refresh()
        self.board.fields['missing'] = -1
        self.board.advance_ms = 500
        reply = self.client.refresh()
        self.assertIsNone(reply['startup_diagnostic']['fault_sample'])
        self.assertIsNone(reply['startup_diagnostic']['health_check'])

    def timed_client(self):
        serial = TimedSerial(self.board)
        link = SerialLink.__new__(SerialLink)
        link.serial = serial
        link.closed = False
        link._lock = threading.Lock()
        return serial, FirmwareClient(link)

    def test_full_legacy_response_exceeds_short_deadline(self):
        serial, client = self.timed_client()
        with patch.object(transport, 'time') as clock:
            clock.monotonic.side_effect = lambda: serial.now
            client.handshake()
            serial.drop_compact = True
            with self.assertRaisesRegex(DeviceError, 'timed out'):
                client.refresh(timeout=.3)
        client.close()

    def test_old_start_deadline_times_out_once_then_watchdog_stops(self):
        serial, client = self.timed_client()
        with patch.object(transport, 'time') as clock:
            clock.monotonic.side_effect = lambda: serial.now
            client.handshake()
            client.recover_manual_hold()
            current = client.manual_range_enable()
            before = current['bus_writes']
            with patch.object(transport, 'SNAPSHOT_START_ACK_TIMEOUT', .3):
                with self.assertRaisesRegex(DeviceError, 'timed out'):
                    client.continuous_start(1,1,20,current['servos'][1]['position_ticks'])
            self.assertEqual(self.board.commands.count(530), 1)
            serial.now += .7
            stopped = client.refresh()
            self.assertEqual(stopped['continuous_reason'], 'continuous_watchdog')
            self.assertEqual(stopped['bus_writes'], before+2)
        client.close()

    def test_wire_time_after_recovery_start_keepalive_stop_and_watchdog(self):
        serial, client = self.timed_client()
        with patch.object(transport, 'time') as clock:
            clock.monotonic.side_effect = lambda: serial.now
            client.handshake()
            original = client.refresh()['startup_diagnostic']
            current = client.recover_manual_hold()
            current = client.manual_range_enable()
            expected = current['servos'][1]['position_ticks']
            before = current['bus_writes']
            current = client.continuous_start(1, 1, 20, expected)
            for _ in range(6):
                serial.now += .06
                current = client.continuous_keepalive()
                self.assertTrue(current['continuous_active'])
                self.assertEqual(current['startup_diagnostic'], original)
                self.assertEqual(current['bus_writes'], before+1)
            current = client.continuous_stop()
            self.assertEqual(current['bus_writes'], before+2)
            self.assertEqual(current['startup_diagnostic'], original)
            serial.now += .25
            current = client.refresh()
            client.continuous_start(1, -1, 20, current['servos'][1]['position_ticks'])
            serial.now += .7
            current = client.refresh()
            self.assertFalse(current['continuous_active'])
            self.assertEqual(current['continuous_reason'], 'continuous_watchdog')
            self.assertEqual(current['bus_writes'], before+4)
            measurements = [m for m in serial.measurements if m['compact']]
            self.assertTrue(measurements)
            for m in measurements:
                self.assertLess(m['total_ms'], 400 if m['command']==530 else 300)
            print('WIRE_MODEL', json.dumps(measurements))
        client.close()


if __name__ == '__main__':
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(SnapshotTests))
    Path(__file__).with_suffix('.json').write_text(json.dumps(dict(passed=result.wasSuccessful(),
        tests=result.testsRun, failures=len(result.failures), errors=len(result.errors),
        hardware_access=False, wire_model_baud=115200, start_processing_allowance_ms=100, other_processing_allowance_ms=40), indent=2))
    sys.exit(0 if result.wasSuccessful() else 1)
