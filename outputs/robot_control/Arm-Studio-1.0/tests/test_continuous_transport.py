"""Continuous protocol tests using an in-memory board, never a serial device."""
from copy import deepcopy
import unittest
import threading
from unittest.mock import patch

from backend.transport import DeviceError, FirmwareClient, SerialLink
from backend.kinematics import LEADERS
from test_transport import FakeLink

BUILD = 'roarm-servo-console-0.3.5'


class ContinuousLink(FakeLink):
    def __init__(self):
        super().__init__()
        self.value.update(continuous_active=False, continuous_axis=-1,
                          continuous_direction=0, continuous_reason='')
        self.timeouts = []
        self.before = None

    def exchange(self, request, timeout):
        self.timeouts.append(timeout)
        if self.before:
            self.before(request)
        command = request['T']
        if command == 530:
            self.value.update(continuous_active=True, continuous_axis=request['axis'],
                              continuous_direction=request['direction'], state='moving')
        elif command == 532:
            self.value.update(continuous_active=False, continuous_axis=-1,
                              continuous_direction=0, continuous_reason='released', state='ready')
            for motor in self.value['servos']:
                motor['goal_ticks'] = motor['position_ticks']
        rewrite = self.rewrite
        self.rewrite = None
        try:
            result = super().exchange(request, timeout)
        finally:
            self.rewrite = rewrite
        if command == 510:
            result.update(build=BUILD, readonly_servo_tuning=True, manual_continuous=True,
                          continuous_watchdog_ms=500, continuous_max_speed_ticks_s=100)
        if rewrite:
            rewrite(request, result)
        return result


class ContinuousProtocolTests(unittest.TestCase):
    def setUp(self):
        self.link = ContinuousLink()
        self.client = FirmwareClient(self.link)

    def start(self, axis=0, cancelled=lambda: False):
        self.client.handshake()
        expected = next(m['position_ticks'] for m in self.link.value['servos'] if m['id'] == LEADERS[axis])
        return self.client.continuous_start(axis, 1, 40, expected, cancelled)

    def test_exact_capability_gate(self):
        self.assertTrue(self.client.handshake()['continuous_supported'])
        for field, value in [('manual_continuous', False), ('continuous_watchdog_ms', 501),
                             ('continuous_max_speed_ticks_s', 101), ('readonly_servo_tuning', False),
                             ('build', 'roarm-servo-console-0.3.6')]:
            with self.subTest(field=field):
                self.link.rewrite = lambda request, reply: reply.update({field: value})
                with self.assertRaises(DeviceError):
                    self.client.handshake()
                self.assertFalse(self.client.continuous_supported)

    def test_start_heartbeat_stop_preserve_origins_and_torque(self):
        original = deepcopy(self.link.value['servos'])
        self.assertTrue(self.start()['continuous_active'])
        self.assertTrue(self.client.continuous_keepalive()['continuous_active'])
        stopped = self.client.continuous_stop()
        self.assertFalse(stopped['continuous_active'])
        self.assertEqual(stopped['servos'], original)
        self.assertEqual([c['T'] for c in self.link.calls], [510, 520, 530, 531, 532])
        self.assertTrue(all(t <= .3 for t in self.link.timeouts[1:-1]))
        self.assertEqual(self.link.timeouts[-1], .8)
        tokens = [c['token'] for c in self.link.calls if c['T'] >= 530]
        self.assertEqual(len(set(tokens)), len(tokens))

    def test_cancel_during_feedback_prevents_start(self):
        cancelled = False
        def cancel(request, reply):
            nonlocal cancelled
            if request['T'] == 520:
                cancelled = True
        self.link.rewrite = cancel
        with self.assertRaises(DeviceError):
            self.start(cancelled=lambda: cancelled)
        self.assertNotIn(530, [c['T'] for c in self.link.calls])

    def test_old_firmware_rejects_continuous_without_writes(self):
        client = FirmwareClient(FakeLink())
        self.assertFalse(client.handshake()['continuous_supported'])
        with self.assertRaises(DeviceError):
            client.continuous_start(0, 1, 40, 2048, lambda: False)
        self.assertEqual([c['T'] for c in client.link.calls], [510])

    def test_legacy_versions_still_accept_discrete_moves(self):
        for build in ('0.3.2', '0.3.3', '0.3.4'):
            link = FakeLink()
            link.rewrite = lambda request, reply: reply.update(
                build='roarm-servo-console-' + build, readonly_servo_tuning=True)
            client = FirmwareClient(link)
            self.assertFalse(client.handshake()['continuous_supported'])
            client.move(0, 1, 40, 2048, lambda: False, lambda _: None)
            self.assertEqual([c['T'] for c in link.calls], [510, 520, 522])

    def test_all_axis_and_direction_fields_are_sent_without_sign_remapping(self):
        for axis in range(5):
            for direction in (-1, 1):
                self.link = ContinuousLink()
                self.client = FirmwareClient(self.link)
                self.client.handshake()
                expected = next(m['position_ticks'] for m in self.link.value['servos'] if m['id'] == LEADERS[axis])
                self.client.continuous_start(axis, direction, 20, expected)
                sent = self.link.calls[-1]
                self.assertEqual((sent['axis'], sent['direction'], sent['speed']), (axis, direction, 20))
                self.client.continuous_stop()

    def test_invalid_input_and_unknown_fields_cannot_send_mutation(self):
        self.client.handshake()
        for params in ((True, 1, 40, 2048), (5, 1, 40, 2048), (0, True, 40, 2048),
                       (0, 0, 40, 2048), (0, 1, 19, 2048), (0, 1, 101, 2048), (0, 1, 40, -1)):
            with self.assertRaises(DeviceError):
                self.client.continuous_start(*params)
        with self.assertRaises(DeviceError):
            self.client._request(531, extra=True)
        self.assertEqual([c['T'] for c in self.link.calls], [510])

    def test_fault_torque_health_and_changed_position_block_start(self):
        for change in ('fault', 'torque', 'health', 'position'):
            self.link = ContinuousLink()
            self.client = FirmwareClient(self.link)
            self.client.handshake()
            if change == 'fault':
                self.link.value['state'] = 'fault'
            else:
                key, value = {'torque': ('torque_enabled_raw', 0), 'health': ('temperature_c', 80),
                              'position': ('position_ticks', 2052)}[change]
                self.link.value['servos'][0][key] = value
            with self.assertRaises(DeviceError):
                self.client.continuous_start(0, 1, 40, 2048)
            self.assertNotIn(530, [c['T'] for c in self.link.calls])

    def test_malformed_continuous_feedback_invalidates_token(self):
        self.client.handshake()
        invalid = [('continuous_active', 1), ('continuous_axis', 0), ('continuous_direction', True),
                   ('continuous_reason', None)]
        for field, value in invalid:
            with self.subTest(field=field):
                self.link.rewrite = lambda request, reply: reply.update({field: value})
                with self.assertRaises(DeviceError):
                    self.client.refresh()
                self.assertIsNone(self.client.snapshot)
                self.assertIsNone(self.client._token)

    def test_active_feedback_rejects_wrong_axis_and_direction(self):
        self.start()
        for field, value in [('continuous_axis', 1), ('continuous_direction', -1)]:
            self.link.rewrite = lambda request, reply: reply.update({field: value})
            with self.assertRaises(DeviceError):
                self.client.continuous_keepalive()

    def test_replayed_token_is_rejected(self):
        self.start()
        self.link.rewrite = lambda request, reply: reply.update(token=request['token'])
        with self.assertRaisesRegex(DeviceError, 'token'):
            self.client.continuous_keepalive()
        self.assertIsNone(self.client._token)

    def test_origins_unrelated_targets_and_envelope_are_checked(self):
        for servo, field, delta in [(0, 'origin_ticks', 1), (-1, 'goal_ticks', 1), (0, 'goal_ticks', 33)]:
            self.link = ContinuousLink()
            self.client = FirmwareClient(self.link)
            self.start()
            self.link.value['servos'][servo][field] += delta
            with self.assertRaises(DeviceError):
                self.client.continuous_keepalive()

    def test_stop_captures_both_shoulder_positions_preserving_origins(self):
        self.start(axis=1)
        original = {m['id']: m['origin_ticks'] for m in self.link.value['servos']}
        for motor in self.link.value['servos']:
            if motor['id'] in (12, 13):
                motor['position_ticks'] += 7 if motor['id'] == 12 else -7
        result = self.client.continuous_stop()
        self.assertTrue(all(m['goal_ticks'] == m['position_ticks'] for m in result['servos']))
        self.assertTrue(all(m['origin_ticks'] == original[m['id']] for m in result['servos']))
        self.assertTrue(all(m['torque_enabled_raw'] == 1 for m in result['servos']))

    def test_inactive_stop_and_late_heartbeat_do_not_write(self):
        self.start()
        self.client.continuous_stop()
        before = len(self.link.calls)
        self.client.continuous_stop()
        with self.assertRaises(DeviceError):
            self.client.continuous_keepalive()
        self.assertEqual(len(self.link.calls), before)

    def test_lost_heartbeat_token_recovers_once_for_stop_only(self):
        self.start()
        self.link.raise_on = 531
        with self.assertRaises(DeviceError):
            self.client.continuous_keepalive()
        self.client.continuous_stop()
        self.assertEqual([c['T'] for c in self.link.calls], [510, 520, 530, 531, 520, 532])

    def test_restarted_board_cannot_receive_stop(self):
        self.start()
        self.link.board_session += 1
        with self.assertRaisesRegex(DeviceError, 'restarted'):
            self.client.continuous_keepalive()
        with self.assertRaisesRegex(DeviceError, 'restarted'):
            self.client.continuous_stop()
        self.assertNotIn(532, [c['T'] for c in self.link.calls])

    def test_duplicate_active_start_is_not_sent(self):
        self.start()
        with self.assertRaises(DeviceError):
            self.client.continuous_start(0, -1, 40, 2048)
        self.assertEqual(sum(c['T'] == 530 for c in self.link.calls), 1)

    def test_serial_timeout_bounds_write_and_read_without_retry(self):
        clock = [0.0]
        class ByteStream:
            write_timeout = .5
            in_waiting = 0
            writes = 0
            used_timeout = None
            def write(self, payload):
                self.writes += 1
                self.used_timeout = self.write_timeout
                clock[0] += .05
                return len(payload)
            def read(self, count):
                clock[0] += .08
                return b''
        link = object.__new__(SerialLink)
        link.serial = ByteStream()
        link._lock = threading.Lock()
        link.closed = False
        with patch('backend.transport.time.monotonic', side_effect=lambda: clock[0]):
            with self.assertRaisesRegex(DeviceError, 'timed out'):
                link.exchange({'T': 531, 'req': 1}, timeout=.3)
        self.assertEqual(link.serial.writes, 1)
        self.assertEqual(link.serial.used_timeout, .3)
        self.assertEqual(link.serial.write_timeout, .5)
        self.assertLessEqual(clock[0], .38)


if __name__ == '__main__':
    unittest.main()
