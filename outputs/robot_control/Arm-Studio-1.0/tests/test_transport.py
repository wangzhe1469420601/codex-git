"""Offline protocol tests; these fixtures never import serial or open devices."""
from copy import deepcopy
import unittest

from backend.transport import FirmwareClient, DeviceError, FIRMWARE, validate_hardware_target
from backend.kinematics import IDS


def feedback():
    # Gripper-A factory 150 degrees includes the original +1024 encoder offset.
    positions = {11: 2048, 12: 2304, 13: 1792, 14: 1764, 15: 1024, 1: 2731}
    return {'state': 'ready', 'reason': '', 'paused': False, 'feedback_valid': True,
            'token': 1, 'servos': [dict(id=i, position_ticks=p, goal_ticks=p,
                torque_enabled_raw=1, status_error_bits=0, temperature_c=30,
                mode_raw=0, moving_raw=0, speed_steps_s=0, min_ticks=0,
                max_ticks=4095, origin_ticks=p, torque_limit_raw=1000,
                sample_ms=100, voltage_v=12.0) for i,p in positions.items()]}


class FakeLink:
    def __init__(self):
        self.value = feedback()
        self.calls = []
        self.closed = False
        self.board_session = 1234
        self.rewrite = None
        self.raise_on = None

    def exchange(self, request, timeout):
        self.calls.append(deepcopy(request))
        if self.raise_on == request['T']:
            raise DeviceError('Injected transport failure')
        if request['T'] >= 521:
            self.value['token'] += 1
        if request['T'] == 521:
            self.value['state'] = 'ready'
            for m in self.value['servos']:
                m['torque_enabled_raw'] = 1
        if request['T'] == 522:
            ids = [11, 12, 14, 15, 1]
            motor = next(m for m in self.value['servos'] if m['id'] == ids[request['axis']])
            delta = -request['delta'] if request['axis'] == 0 else request['delta']
            motor['position_ticks'] += delta
            motor['goal_ticks'] = motor['position_ticks']
            if request['axis'] == 1:
                peer = next(m for m in self.value['servos'] if m['id'] == 13)
                peer['position_ticks'] -= delta
                peer['goal_ticks'] = peer['position_ticks']
        result = deepcopy(self.value)
        result.update(T=request['T']*10+1, req=request['req'], session=self.board_session, ok=True)
        if request['T'] == 510:
            result.update(build=FIRMWARE, protocol=2, startup_hold=True, homing=False,
                          max_step_ticks=10, max_from_start_ticks=32)
        if self.rewrite:
            self.rewrite(request, result)
        return result

    def close(self):
        self.closed = True


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.link = FakeLink()
        self.client = FirmwareClient(self.link)
        self.client.handshake()

    def test_disallows_release_home_and_legacy_commands(self):
        for command in [0, 210, 524, 528, 529, 999]:
            with self.assertRaises(DeviceError):
                self.client._request(command)
        self.assertEqual([c['T'] for c in self.link.calls], [510])

    def test_response_id_and_session_identity(self):
        self.link.rewrite = lambda req, reply: reply.update(req=req['req']+1)
        with self.assertRaisesRegex(DeviceError, 'identity'):
            self.client.refresh()
        self.link.rewrite = None
        self.link.board_session += 1
        with self.assertRaisesRegex(DeviceError, 'restarted'):
            self.client.refresh()

    def test_duplicate_servo_or_malformed_torque_rejected(self):
        self.link.value['servos'][0]['id'] = 12
        with self.assertRaises(DeviceError):
            self.client.refresh()
        self.link.value = feedback()
        self.link.value['servos'][0]['torque_enabled_raw'] = True
        with self.assertRaises(DeviceError):
            self.client.refresh()

    def test_public_snapshot_hides_board_tokens(self):
        result = self.client.refresh()
        self.assertNotIn('token', result)
        self.assertNotIn('session', result)
        self.assertNotIn('req', result)

    def test_cancel_after_refresh_prevents_write(self):
        count = 0
        def cancel():
            nonlocal count
            count += 1
            return count > 1
        with self.assertRaisesRegex(DeviceError, 'Cancelled'):
            self.client.move(0, 2, 40, 2048, cancel, lambda value: None)
        self.assertNotIn(522, [v['T'] for v in self.link.calls])

    def test_move_base_sign_and_token_not_replayed(self):
        result = self.client.move(0, 2, 40, 2048, lambda: False, lambda value: None)
        base = next(m for m in result['servos'] if m['id'] == 11)
        self.assertEqual(base['position_ticks'], 2046)
        sent = next(c for c in self.link.calls if c['T'] == 522)
        self.assertEqual(sent['token'], 1)
        self.assertEqual(sent['session'], 1234)
        self.assertTrue(all(m['torque_enabled_raw'] == 1 for m in result['servos']))

    def test_original_hold_envelope_and_peer_check(self):
        value = feedback()
        with self.assertRaises(DeviceError):
            validate_hardware_target(value, 0, 2081)
        peer = next(m for m in value['servos'] if m['id'] == 13)
        peer['origin_ticks'] += 31
        with self.assertRaises(DeviceError):
            validate_hardware_target(value, 1, 2306)

    def test_fault_cannot_be_held_implicitly(self):
        self.link.value['state'] = 'fault'
        with self.assertRaises(DeviceError):
            self.client.hold()
        self.assertNotIn(521, [v['T'] for v in self.link.calls])

    def test_stop_inside_hold_refresh_prevents_torque_command(self):
        self.link.value['state']='released'
        cancelled=False
        def cancel_at_reply(request, reply):
            nonlocal cancelled
            if request['T']==520:cancelled=True
        self.link.rewrite=cancel_at_reply
        with self.assertRaisesRegex(DeviceError,'cancelled'):
            self.client.hold(lambda:cancelled)
        self.assertNotIn(521,[v['T'] for v in self.link.calls])

    def test_ready_reply_with_torque_off_is_not_motion_success(self):
        def release_in_reply(request, reply):
            if request['T'] == 522:
                reply['servos'][-1]['torque_enabled_raw'] = 0
        self.link.rewrite=release_in_reply
        with self.assertRaisesRegex(DeviceError,'torque'):
            self.client.move(0,2,40,2048,lambda:False,lambda value:None)

    def test_unrelated_goal_change_rejected(self):
        def corrupt_goal(request, reply):
            if request['T'] == 522:
                reply['servos'][-1]['goal_ticks'] += 1
        self.link.rewrite=corrupt_goal
        with self.assertRaisesRegex(DeviceError,'target'):
            self.client.move(0,2,40,2048,lambda:False,lambda value:None)

    def test_malformed_motion_feedback_invalidates_prior_snapshot(self):
        def corrupt(request, reply):
            if request['T'] == 522:
                reply['servos'][0]['torque_enabled_raw'] = 'unknown'
        self.link.rewrite=corrupt
        with self.assertRaises(DeviceError):
            self.client.move(0,2,40,2048,lambda:False,lambda value:None)
        self.assertIsNone(self.client.snapshot)
        self.assertIsNone(self.client._token)

    def test_failed_command_invalidates_token_and_never_retries(self):
        self.link.raise_on = 522
        with self.assertRaises(DeviceError):
            self.client.move(0, 2, 40, 2048, lambda: False, lambda value: None)
        self.assertIsNone(self.client._token)
        self.assertEqual(sum(c['T'] == 522 for c in self.link.calls), 1)
        self.client.close()
        self.assertTrue(self.link.closed)
        self.assertNotIn(528, [v['T'] for v in self.link.calls])


if __name__ == '__main__':
    unittest.main()
