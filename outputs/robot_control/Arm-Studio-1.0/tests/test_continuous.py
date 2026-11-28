"""Lease/cancellation tests; fake clocks and captured workers avoid device access."""
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from backend.control import ControlService
from backend.transport import FirmwareClient
from test_continuous_transport import ContinuousLink

ROOT = Path(__file__).resolve().parents[1]


class ContinuousTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT / 'profiles', self.root / 'profiles')
        self.service = ControlService(self.root)
        self.link = ContinuousLink()
        self.service.client_factory = lambda *_: FirmwareClient(self.link)
        self.service.command('mode', {'mode': 'hardware'})
        self.session = self.service.command('begin', {
            'owner': 'manual', 'workspace_clear': True, 'stop_ready': True})['session_id']
        self.clock = 10.0
        self.service._clock = lambda: self.clock
        self.work = []
        self.service._launch_continuous = lambda press: self.work.append(press)

    def tearDown(self):
        self.service.command('stop', {})
        while self.work:
            self.service._run_continuous(self.work.pop(0))
        self.service.shutdown()
        self.temp.cleanup()

    def payload(self, press='test-press-a'):
        return dict(session_id=self.session, press_id=press, axis='base',
                    direction=1, speed_deg_s=3.515625)

    def start(self, press='test-press-a'):
        return self.service.command('jog_start', self.payload(press))

    def test_release_before_worker_never_starts_hardware(self):
        result = self.start()
        self.assertTrue(result['accepted'])
        self.assertNotIn('job_id', result)
        self.assertTrue(self.service.status()['busy'])
        self.service.command('jog_stop', self.payload())
        self.service._run_continuous(self.work.pop())
        self.assertNotIn(530, [c['T'] for c in self.link.calls])
        self.assertFalse(self.service.status()['busy'])

    def test_expired_keepalive_cannot_revive_pending_press(self):
        self.start()
        self.clock += .351
        result = self.service.command('jog_keepalive', self.payload())
        self.assertFalse(result['accepted'])
        self.service._run_continuous(self.work.pop())
        self.assertNotIn(530, [c['T'] for c in self.link.calls])
        self.assertEqual(self.service.status()['continuous']['reason'], 'lease_timeout')

    def test_release_arriving_before_start_tombstones_press(self):
        self.service.command('jog_stop', self.payload())
        with self.assertRaises(ValueError):
            self.start()
        self.assertEqual(self.work, [])

    def test_stale_stop_does_not_cancel_new_press(self):
        self.start()
        self.service.command('jog_stop', self.payload())
        self.service._run_continuous(self.work.pop())
        self.start('test-press-b')
        result = self.service.command('jog_stop', self.payload())
        self.assertFalse(result['accepted'])
        self.assertFalse(self.service.status()['continuous']['stopping'])

    def run_with_clock(self, on_wait=None):
        def wait(press, seconds):
            self.clock += max(0, seconds)
            if on_wait:
                on_wait()
        self.service._wait_continuous = wait
        self.service._run_continuous(self.work.pop())

    def test_hardware_lease_expiry_sends_one_stop_and_no_restart(self):
        self.start()
        self.run_with_clock()
        commands = [c['T'] for c in self.link.calls]
        self.assertEqual(commands.count(530), 1)
        self.assertEqual(commands.count(532), 1)
        self.assertEqual(commands.count(531), 3)
        self.assertEqual(self.service.status()['continuous']['reason'], 'lease_timeout')
        before = len(commands)
        self.assertFalse(self.service.command('jog_keepalive', self.payload())['accepted'])
        for _ in range(20):
            self.service.status()
        self.assertEqual(len(self.link.calls), before)

    def test_keepalive_renews_live_press_and_release_stops_once(self):
        self.start()
        waits = 0
        def renew():
            nonlocal waits
            waits += 1
            self.service.command('jog_keepalive' if waits <= 8 else 'jog_stop', self.payload())
        self.run_with_clock(renew)
        self.assertGreater(self.clock, 10.8)
        self.assertEqual(sum(c['T'] == 531 for c in self.link.calls), 8)
        self.assertEqual(sum(c['T'] == 532 for c in self.link.calls), 1)
        self.assertEqual(self.service.status()['continuous']['reason'], 'released')
        self.assertTrue(self.service.status()['torque_enabled'])

    def test_release_during_start_feedback_prevents_motion(self):
        self.start()
        self.link.before = lambda request: self.service.command('jog_stop', self.payload()) if request['T'] == 520 else None
        self.run_with_clock()
        self.assertNotIn(530, [c['T'] for c in self.link.calls])
        self.assertEqual(self.service.status()['state'], 'ready')

    def test_start_response_after_release_is_followed_only_by_stop(self):
        self.start()
        self.link.before = lambda request: self.service.command('jog_stop', self.payload()) if request['T'] == 530 else None
        self.run_with_clock()
        self.assertEqual([c['T'] for c in self.link.calls][-2:], [530, 532])
        self.assertNotIn(531, [c['T'] for c in self.link.calls])

    def test_start_response_after_lease_expiry_does_not_send_heartbeat(self):
        self.start()
        def delay(request):
            if request['T'] == 530:
                self.clock += .351
        self.link.before = delay
        self.run_with_clock()
        self.assertNotIn(531, [c['T'] for c in self.link.calls])
        self.assertEqual(sum(c['T'] == 532 for c in self.link.calls), 1)

    def test_duplicate_and_competing_press_are_rejected(self):
        self.start()
        for identifier in ('test-press-a', 'test-press-b'):
            with self.assertRaises(ValueError):
                self.start(identifier)
        self.assertEqual(len(self.work), 1)

    def test_wrong_session_cannot_stop_or_renew(self):
        self.start()
        before = self.service._press['deadline']
        for action in ('jog_stop', 'jog_keepalive', 'jog_start'):
            with self.assertRaises(ValueError):
                self.service.command(action, dict(self.payload(), session_id='invalid-session'))
        self.assertFalse(self.service.status()['continuous']['stopping'])
        self.assertEqual(self.service._press['deadline'], before)

    def test_old_keepalive_cannot_renew_new_press(self):
        self.start()
        self.service.command('jog_stop', self.payload())
        self.run_with_clock()
        self.start('test-press-b')
        self.clock += .2
        self.assertFalse(self.service.command('jog_keepalive', self.payload())['accepted'])
        self.clock += .151
        self.run_with_clock()
        self.assertNotIn(530, [c['T'] for c in self.link.calls])

    def test_global_stop_blocks_reserved_press_and_queued_legacy_motion(self):
        epoch = self.service.capture_epoch()
        self.start()
        self.service.command('stop', {})
        self.run_with_clock()
        with self.assertRaises(ValueError):
            self.service.command('refresh', self.payload(), expected_epoch=epoch)
        self.assertNotIn(530, [c['T'] for c in self.link.calls])
        self.assertNotIn(522, [c['T'] for c in self.link.calls])

    def test_other_controls_cannot_compete_with_reserved_press(self):
        self.start()
        for action in ('refresh', 'plan', 'execute'):
            with self.assertRaises(ValueError):
                self.service.command(action, self.payload())

    def test_heartbeat_failure_does_not_retry_and_attempts_bounded_stop(self):
        self.start()
        self.link.raise_on = 531
        self.run_with_clock()
        commands = [c['T'] for c in self.link.calls]
        self.assertEqual(commands.count(530), 1)
        self.assertEqual(commands.count(531), 1)
        self.assertEqual(commands.count(532), 1)
        self.assertFalse(self.service.status()['connected'])
        self.assertIsNone(self.service.status()['session_id'])
        self.assertTrue(self.link.closed)
        with self.assertRaises(ValueError):
            self.start('test-press-b')

    def test_lost_stop_reply_is_not_retried_and_final_read_verifies_torque(self):
        self.start()
        self.link.raise_on = 532
        self.run_with_clock(lambda: self.service.command('jog_stop', self.payload()))
        self.assertEqual(sum(c['T'] == 532 for c in self.link.calls), 1)
        self.assertTrue(self.service.status()['torque_verified'])
        self.assertFalse(self.service.status()['connected'])
        self.assertIsNone(self.service.status()['session_id'])
        self.assertTrue(self.link.closed)

    def test_end_arrival_cancels_before_cleanup_worker(self):
        self.start()
        self.service.request_end({'session_id': self.session})
        self.run_with_clock()
        with self.assertRaises(ValueError):
            self.start('test-press-b')
        self.service.command('end', {'session_id': self.session})
        self.assertTrue(self.link.closed)
        self.assertNotIn(530, [c['T'] for c in self.link.calls])

    def test_close_waits_for_stop_and_keeps_torque(self):
        self.service._launch_continuous = lambda press: ControlService._launch_continuous(self.service, press)
        self.service._clock = time.monotonic
        self.start()
        self.service.shutdown()
        self.assertTrue(self.link.closed)
        self.assertFalse(self.service.status()['connected'])
        self.assertFalse(self.service.status()['continuous']['active'])
        self.assertTrue(self.service.status()['torque_enabled'])
        self.assertFalse(any(c['T'] in (0, 210, 521, 524, 528) for c in self.link.calls))

    def test_inflight_reply_does_not_block_fast_stop_or_overlap_serial_calls(self):
        entered, release = threading.Event(), threading.Event()
        active = 0
        highest = 0
        original = self.link.exchange
        def slow(request, timeout):
            nonlocal active, highest
            active += 1
            highest = max(highest, active)
            try:
                if request['T'] == 530:
                    entered.set()
                    if not release.wait(2):
                        raise RuntimeError('Test release was not signalled')
                return original(request, timeout)
            finally:
                active -= 1
        self.link.exchange = slow
        self.start()
        worker = threading.Thread(target=self.service._run_continuous, args=(self.work.pop(),))
        worker.start()
        try:
            self.assertTrue(entered.wait(1))
            started = time.monotonic()
            self.assertTrue(self.service.command('jog_stop', self.payload())['accepted'])
            self.assertLess(time.monotonic() - started, .1)
            self.assertTrue(self.service.status()['continuous']['stopping'])
        finally:
            release.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(highest, 1)
        self.assertEqual([c['T'] for c in self.link.calls][-2:], [530, 532])

    def test_public_continuous_status_and_events_never_expose_press_identity(self):
        self.start()
        self.run_with_clock()
        value = repr(self.service.status()['continuous']) + repr(self.service.status()['events'])
        self.assertNotIn(self.session, value)
        self.assertNotIn(self.payload()['press_id'], value)

    def simulation(self):
        self.service.command('end', {'session_id': self.session})
        self.service.command('mode', {'mode': 'simulation'})
        self.session = self.service.command('begin', {'owner': 'manual'})['session_id']
        self.link.calls.clear()

    def test_simulation_all_axes_reach_original_boundary_and_preserve_torque(self):
        self.simulation()
        origins = self.service._simulation_origins
        for index, axis in enumerate(('base', 'shoulder', 'elbow', 'wrist', 'gripper')):
            payload = dict(self.payload('simulation-' + axis), axis=axis, speed_deg_s=8.7890625)
            self.service.command('jog_start', payload)
            self.run_with_clock(lambda: self.service.command('jog_keepalive', payload))
            status = self.service.status()
            self.assertAlmostEqual(status['axes'][index]['angle_deg'], origins[index] + 2.8125, places=4)
            self.assertEqual(status['continuous']['reason'], 'boundary')
            self.assertTrue(status['torque_enabled'])
        self.assertEqual(self.link.calls, [])

    def test_simulation_release_then_reverse_keeps_same_origin(self):
        self.simulation()
        self.start()
        count = 0
        def release():
            nonlocal count
            count += 1
            if count == 5:
                self.service.command('jog_stop', self.payload())
        self.run_with_clock(release)
        position = self.service._angles[0]
        self.assertGreater(position, 0)
        origins = self.service._simulation_origins
        self.service.command('end', {'session_id': self.session})
        self.session = self.service.command('begin', {'owner': 'manual'})['session_id']
        self.assertEqual(self.service._simulation_origins, origins)
        payload = dict(self.payload('reverse-press'), direction=-1)
        self.service.command('jog_start', payload)
        self.run_with_clock(lambda: self.service.command('jog_keepalive', payload))
        self.assertAlmostEqual(self.service._angles[0], origins[0] - 2.8125)
        self.assertEqual(self.link.calls, [])

    def test_simulation_cannot_jump_back_into_envelope_after_large_discrete_move(self):
        self.simulation()
        self.service._angles = (5.0,) + self.service._angles[1:]
        before = self.service._angles
        with self.assertRaises(ValueError):
            self.start()
        self.assertEqual(self.service._angles, before)

    def test_invalid_press_inputs_do_not_reserve_a_worker(self):
        for field, value in [('press_id', ''), ('press_id', 'x' * 129), ('press_id', 'with space'),
                             ('axis', 'missing'), ('direction', True), ('direction', 0),
                             ('speed_deg_s', float('nan')), ('speed_deg_s', 9)]:
            with self.subTest(field=field, value=repr(value)):
                payload = self.payload('invalid-' + field + repr(value))
                payload[field] = value
                with self.assertRaises(ValueError):
                    self.service.command('jog_start', payload)
        self.assertEqual(self.work, [])
        self.assertFalse(self.service.status()['busy'])

    def test_press_history_is_bounded_without_evicting_old_releases(self):
        self.service._used_presses.update(range(4096))
        with self.assertRaises(ValueError):
            self.start()
        self.assertEqual(self.work, [])
        self.service.command('jog_stop', self.payload())
        self.assertEqual(len(self.service._used_presses), 4096)

    def test_lost_start_reply_attempts_stop_without_resending_start(self):
        self.start()
        self.link.raise_on = 530
        self.run_with_clock()
        commands = [c['T'] for c in self.link.calls]
        self.assertEqual(commands.count(530), 1)
        self.assertEqual(commands.count(532), 1)
        self.assertNotIn(531, commands)
        self.assertFalse(self.service.status()['connected'])
        self.assertIsNone(self.service.status()['session_id'])
        self.assertTrue(self.link.closed)

    def test_unavailable_stop_feedback_cannot_guess_token_or_retry(self):
        self.start()
        def fail_heartbeat(request, reply):
            if request['T'] == 531:
                self.link.raise_on = 520
                reply['feedback_valid'] = False
        self.link.rewrite = fail_heartbeat
        self.run_with_clock()
        commands = [c['T'] for c in self.link.calls]
        self.assertEqual(commands.count(530), 1)
        self.assertEqual(commands.count(531), 1)
        self.assertEqual(commands.count(520), 4)  # Begin, start, one stop read, final bounded ownership cleanup.
        self.assertNotIn(532, commands)
        self.assertFalse(self.service.status()['torque_verified'])

    def test_end_does_not_report_verified_stop_while_board_still_active(self):
        self.start()
        # A stop that never reaches the board leaves the previous motion live.
        original = self.link.exchange
        def drop_stop(request, timeout):
            if request['T'] == 532:
                raise RuntimeError('Injected stop delivery failure')
            return original(request, timeout)
        self.link.exchange = drop_stop
        self.run_with_clock(lambda: self.service.command('jog_stop', self.payload()))
        result = self.service.status()
        self.assertFalse(result['torque_verified'])
        self.assertFalse(result['connected'])
        self.assertIsNone(result['session_id'])
        self.assertTrue(self.service._snapshot['continuous_active'])
        self.assertTrue(self.link.closed)


if __name__ == '__main__':
    unittest.main()
