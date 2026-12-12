"""Timed service behavior, cancellation and production wire validation offline."""
import copy
import json
import threading
import time
import unittest

from test_feedback_client import Clock, FakeBoard, status
from arm_absolute_client import protocol as p
from control.service import UnifiedControlService, ServiceError

START = [2040, 2040, 2056, 2140, 2567, 2514]


def trajectory():
    return dict(id=0, active=False, state="idle", outcome="none", started_ms=0,
                elapsed_ms=0, duration_ms=0, last_point_seq=0, queued=0, capacity=32,
                buffered_until_ms=0, buffer_remaining_ms=0, final_received=False,
                initial_targets=START.copy(), update_interval_ms=20,
                max_update_gap_ms=200, speed=0, acceleration=0)


def points(count):
    for i in range(1, count+1):
        targets = START.copy()
        targets[0] += min(i, 20)
        yield {"t_ms": i*100, "targets_ticks": targets}


class TrajectoryBoard(FakeBoard):
    def __init__(self):
        super().__init__()
        self.s["positions"] = START.copy()
        self.s["trajectory"] = trajectory()
        self.s["capabilities"].append(p.TRAJECTORY_CAPABILITY)
        self.s.update(board_time_ms=self.now, feedback_number=1, last_trajectory_id=0)
        self.queue = []
        self.max_queued = 0
        self.after_append = None
        self.inject = None

    def request(self, op, **fields):
        super().request(op, **fields)
        s, t = self.s, self.s["trajectory"]
        s.update(board_time_ms=self.now, feedback_number=self.now)
        if op == "trajectory_begin":
            self.queue = []
            s["last_trajectory_id"] = fields["trajectory_id"]
            t.update(id=fields["trajectory_id"], active=True, state="buffering", outcome="buffering",
                     started_ms=self.now+fields["start_delay_ms"], duration_ms=fields["duration_ms"],
                     last_point_seq=0, queued=0, buffered_until_ms=0, buffer_remaining_ms=0,
                     final_received=False, initial_targets=START.copy())
        elif op == "trajectory_append":
            self.queue.extend(copy.deepcopy(fields["points"]))
            if fields["points"]:
                t.update(last_point_seq=fields["points"][-1]["point_seq"],
                         buffered_until_ms=fields["points"][-1]["t_ms"])
            t["final_received"] = fields["final"]
            if self.after_append:
                self.after_append()
        elif op in {"release", "end", "stop", "cancel"}:
            t.update(active=False, state="stopped", outcome="stopped", queued=0)
            self.queue.clear()
        if t["active"]:
            t["elapsed_ms"] = max(0, self.now-t["started_ms"])
            if self.now >= t["started_ms"]:
                t.update(state="running", outcome="running")
                s.update(stationary=False)
                while self.queue and self.queue[0]["t_ms"] <= t["elapsed_ms"]:
                    s["positions"] = self.queue.pop(0)["targets"]
                if not self.queue:
                    if t["final_received"]:
                        t.update(active=False, state="completed", outcome="completed")
                        s.update(stationary=True, reached=True)
                    else:
                        t.update(active=False, state="fault", outcome="fault")
                        s.update(state="fault", fault_active=True, lease=False, reason="trajectory_underflow")
            t["queued"] = len(self.queue)
            t["buffer_remaining_ms"] = max(0, t["started_ms"]+t["buffered_until_ms"]-self.now) if t["last_point_seq"] else 0
            self.max_queued = max(self.max_queued, t["queued"])
        if self.inject:
            self.inject(op, s)
        return copy.deepcopy(s)


class TrajectoryServiceTests(unittest.TestCase):
    def connected(self, **kwargs):
        board, clock = TrajectoryBoard(), Clock()
        svc = UnifiedControlService(board, start_heartbeat=False, clock=clock,
                                    sleeper=clock.sleep, motion_timeout_s=20, **kwargs)
        svc.open()
        svc.begin(workspace_clear=True, physical_stop_ready=True)
        self.addCleanup(self.cleanup, svc)
        return svc, board

    @staticmethod
    def cleanup(svc):
        try:
            svc.close()
        except ServiceError:
            pass

    def test_lazy_rolling_buffer_exceeds_capacity_and_never_uses_pose_loop(self):
        svc, board = self.connected()
        result = svc.follow_trajectory(points(80), start_ticks=START)
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["points_sent"], 80)
        self.assertLessEqual(board.max_queued, 32)
        appends = [f for op, f in board.ops if op == "trajectory_append"]
        self.assertGreater(len(appends), 4)
        self.assertTrue(all(len(f["points"]) <= 8 for f in appends))
        self.assertTrue(appends[-1]["final"])
        self.assertNotIn("move_pose", [op for op, _ in board.ops])
        self.assertNotIn("release", [op for op, _ in board.ops])
        self.assertTrue(all(f["compact_trajectory"] for op,f in board.ops if op.startswith("trajectory_")))

    def test_stale_start_rejected_before_board_begin(self):
        svc, board = self.connected()
        start = START.copy()
        start[0] += 3
        with self.assertRaisesRegex(ServiceError, "trajectory_stale_start"):
            svc.follow_trajectory(points(1), start_ticks=start)
        self.assertNotIn("trajectory_begin", [op for op, _ in board.ops])

    def test_start_delay_matches_firmware_wire_boundaries(self):
        fields = dict(session_id='0'*32, trajectory_id=1, speed=12, acceleration=1,
                      duration_ms=1000, start_ticks=START)
        for delay in (300, 1000, 2000):
            self.assertTrue(p.encode_command(1, 'trajectory_begin', dict(fields,start_delay_ms=delay)))
        for delay in (299, 2001):
            with self.assertRaises(p.ProtocolError):
                p.encode_command(1, 'trajectory_begin', dict(fields,start_delay_ms=delay))

    def test_iterator_failure_after_begin_stops_once(self):
        svc, board = self.connected()
        event = threading.Event()
        board.after_append = event.set
        def broken():
            yield from points(8)
            event.wait(1)
            raise ValueError("producer failed")
        with self.assertRaisesRegex(ValueError, "producer failed"):
            svc.follow_trajectory(broken(), start_ticks=START)
        self.assertEqual(sum(op == "release" for op,_ in board.ops), 1)
        self.assertTrue(board.s["torque_on"])

    def test_eof_discovered_after_batch_sends_empty_final_seal(self):
        svc, board = self.connected()
        event = threading.Event()
        board.after_append = event.set
        def delayed_eof():
            yield from points(8)
            event.wait(1)
        result = svc.follow_trajectory(delayed_eof(), start_ticks=START)
        self.assertEqual(result["status"], "completed")
        seals = [f for op,f in board.ops if op == "trajectory_append" and f["final"]]
        self.assertEqual(len(seals), 1)
        self.assertEqual(seals[0]["points"], [])

    def test_first_batch_rate_revalidated_against_ack_actual_start(self):
        svc, board = self.connected()
        def drift(op, s):
            if op == "trajectory_begin":
                s["trajectory"]["initial_targets"][0] -= 2
                s["positions"][0] -= 2
        board.inject = drift
        target = START.copy()
        target[0] += 1
        with self.assertRaisesRegex(ValueError, "speed_ticks_s"):
            svc.follow_trajectory([{"t_ms":25,"targets_ticks":target}], start_ticks=START)
        self.assertIn("trajectory_begin", [op for op,_ in board.ops])
        self.assertNotIn("trajectory_append", [op for op,_ in board.ops])
        self.assertEqual(sum(op == "release" for op,_ in board.ops), 1)

    def test_calibrated_feedback_validator_runs_before_begin_and_on_ack_anchor(self):
        for phase in ("before", "ack"):
            with self.subTest(phase=phase):
                svc, board = self.connected()
                def validate(ticks):
                    if sum(ticks[1:3]) != 4096:
                        raise ValueError("calibrated_shoulder_feedback_rejected")
                if phase == "before":
                    board.s["positions"][1] += 2
                    board.s["positions"][2] += 2
                else:
                    def drift(op, s):
                        if op == "trajectory_begin":
                            s["trajectory"]["initial_targets"][1] += 2
                            s["trajectory"]["initial_targets"][2] += 2
                    board.inject = drift
                with self.assertRaisesRegex(ValueError, "calibrated_shoulder_feedback_rejected"):
                    svc.follow_trajectory(points(20), start_ticks=START, feedback_validator=validate)
                self.assertNotIn("trajectory_append", [op for op,_ in board.ops])
                self.assertEqual(sum(op == "release" for op,_ in board.ops), phase == "ack")

    def test_calibrated_feedback_rejection_during_run_still_allows_stop(self):
        svc, board = self.connected()
        checked = []
        def validate(ticks):
            checked.append(ticks)
            if sum(ticks[1:3]) != 4096:
                raise ValueError("calibrated_shoulder_feedback_rejected")
        def drift(op, s):
            if op == "heartbeat" and s["trajectory"]["last_point_seq"]:
                s["positions"][1] = START[1]+2
                s["positions"][2] = START[2]+2
        board.inject = drift
        with self.assertRaisesRegex(ValueError, "calibrated_shoulder_feedback_rejected"):
            svc.follow_trajectory(points(20), start_ticks=START, feedback_validator=validate)
        self.assertGreaterEqual(len(checked), 4)
        self.assertEqual(sum(op == "release" for op,_ in board.ops), 1)
        self.assertIsNone(svc._trajectory_feedback_validator)

    def test_bounded_input_wait_and_motion_timeout(self):
        svc, board = self.connected(acquire_timeout_s=.05)
        gate = threading.Event()
        def stalled_input():
            gate.wait(2)
            yield next(points(1))
        try:
            with self.assertRaisesRegex(ServiceError, "trajectory_input_timeout"):
                svc.follow_trajectory(stalled_input(), start_ticks=START)
            self.assertNotIn("trajectory_begin", [op for op,_ in board.ops])
        finally:
            gate.set()
        svc, board = self.connected()
        svc.motion_timeout_s = .1
        with self.assertRaisesRegex(ServiceError, "trajectory_timeout"):
            svc.follow_trajectory(points(100), start_ticks=START)
        self.assertEqual(sum(op == "release" for op,_ in board.ops), 1)

    def test_late_invalid_point_stops_after_buffer_started(self):
        svc, board = self.connected()
        event = threading.Event()
        board.after_append = event.set
        def invalid():
            yield from points(8)
            event.wait(1)
            yield {"t_ms": 801, "targets_ticks": [4095, *START[1:]]}
        with self.assertRaisesRegex(ValueError, "speed_ticks_s"):
            svc.follow_trajectory(invalid(), start_ticks=START)
        self.assertEqual(sum(op == "release" for op,_ in board.ops), 1)

    def test_cancellation_truncated_generator_never_completes_or_seals(self):
        svc, board = self.connected()
        cancelled = threading.Event()
        board.after_append = cancelled.set
        def cut_short():
            for point in points(200):
                if cancelled.is_set():
                    return
                yield point
        result = svc.follow_trajectory(cut_short(), start_ticks=START, cancelled=cancelled.is_set)
        self.assertEqual(result["status"], "interrupted")
        self.assertEqual(sum(op == "release" for op,_ in board.ops), 1)
        self.assertFalse(any(f["final"] for op,f in board.ops if op == "trajectory_append"))

    def test_priority_stop_during_blocked_input(self):
        board = TrajectoryBoard()
        svc = UnifiedControlService(board, heartbeat_interval_s=.05, motion_timeout_s=6)
        svc.open()
        svc.begin(workspace_clear=True, physical_stop_ready=True)
        gate = threading.Event()
        produced = threading.Event()
        answer = []
        def blocked():
            yield from points(8)
            produced.set()
            gate.wait(3)
        def run():
            try:
                answer.append(svc.follow_trajectory(blocked(), start_ticks=START))
            except BaseException as error:
                answer.append(error)
        worker = threading.Thread(target=run)
        worker.start()
        try:
            self.assertTrue(produced.wait(1))
            deadline = time.monotonic()+1
            while not any(op == "trajectory_append" for op,_ in board.ops) and time.monotonic() < deadline:
                time.sleep(.01)
            before = sum(op == "heartbeat" for op,_ in board.ops)
            time.sleep(.12)
            self.assertGreater(sum(op == "heartbeat" for op,_ in board.ops), before)
            svc.stop()
            worker.join(1)
            self.assertFalse(worker.is_alive())
            self.assertEqual(answer[0]["status"], "interrupted")
            operations = [op for op,_ in board.ops]
            self.assertNotIn("trajectory_append", operations[operations.index("release")+1:])
        finally:
            gate.set()
            worker.join(1)
            self.cleanup(svc)

    def test_buffer_underflow_and_ack_mismatch_are_errors_and_stop(self):
        for reason in ("underflow", "ack"):
            with self.subTest(reason=reason):
                svc, board = self.connected()
                def inject(op, s):
                    if op == "trajectory_append":
                        if reason == "ack":
                            s["trajectory"]["last_point_seq"] += 1
                        else:
                            s.update(fault_active=True, state="fault", lease=False, reason="trajectory_underflow")
                board.inject = inject
                with self.assertRaises(ServiceError):
                    svc.follow_trajectory(points(12), start_ticks=START)
                self.assertTrue(any(op in {"release", "end"} for op,_ in board.ops))


class TrajectoryProtocolTests(unittest.TestCase):
    def test_real_encoding_bounds_and_session_operations(self):
        self.assertIn("trajectory_begin", p.SESSION_OPERATIONS)
        self.assertIn("trajectory_append", p.SESSION_OPERATIONS)
        fields = dict(session_id="f"*32, trajectory_id=1, compact_trajectory=True,
                      points=[dict(point_seq=i, t_ms=i*100, targets=START) for i in range(1,9)], final=False)
        self.assertLessEqual(len(p.encode_command(100, "trajectory_append", fields)), 1024)
        for mutation in ({"points": fields["points"]*2}, {"final": 1}, {"session_id": ""},
                         {"points": []}, {"op": "release"}):
            with self.subTest(mutation=mutation), self.assertRaises(p.ProtocolError):
                p.encode_command(1, "trajectory_append", {**fields, **mutation})
        self.assertIn(b'"final":true', p.encode_command(1, "trajectory_append", {**fields,"points":[],"final":True}))

    def test_status_validator_rejects_malformed_live_buffer(self):
        value = trajectory()
        for change in ({"queued":33}, {"capacity":64}, {"active":1}, {"state":"completed"},
                       {"started_ms":True}, {"duration_ms":120001}):
            with self.subTest(change=change), self.assertRaises(p.ProtocolError):
                p.validate_trajectory({**value, **change})

    def test_sample_age_is_wrap_aware_and_does_not_trust_age_summary(self):
        board = TrajectoryBoard()
        s = board.s
        s.update(lease=True, board_time_ms=5, feedback_age_ms=0, feedback_valid=True)
        for sample in s["samples"]:
            sample["at_ms"] = 0xFFFFFFFF
        p.validate_status(s)
        for at in ((5-1000) % 2**32, 6):
            with self.subTest(at=at):
                bad = copy.deepcopy(s)
                bad["samples"][0]["at_ms"] = at
                with self.assertRaisesRegex(p.ProtocolError, "stale or from the future"):
                    p.validate_status(bad)


if __name__ == "__main__":
    unittest.main(verbosity=2)
