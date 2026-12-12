"""HOME identity and stopping regressions, using no real device."""
import contextlib
import copy
import io
from pathlib import Path
import sys
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from arm_absolute_client import protocol as p
from control.service import UnifiedControlService, ServiceError, FIRMWARE
import feedback_control as cli
from test_feedback_client import FakeBoard, Clock

LEGACY_TARGETS = [2044, 2009, 2087, 2080, 2562, 2522]
LEGACY_RECORD_HASH = "40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f"


class HomeGateTests(unittest.TestCase):
    def service(self):
        board, clock = FakeBoard(), Clock()
        board.s["firmware"] = FIRMWARE
        service = UnifiedControlService(board, start_heartbeat=False, clock=clock,
            sleeper=clock.sleep, motion_timeout_s=.3, cleanup_timeout_s=.3)
        service.open()
        self.addCleanup(board.close)
        return service, board

    def test_wrong_home_identity_and_missing_site_gate_send_no_home(self):
        service, board = self.service()
        for fields in [dict(workspace_clear=True, physical_stop_ready=True, expected_home_hash=LEGACY_RECORD_HASH),
                       dict(workspace_clear=False, physical_stop_ready=True, expected_home_hash=p.HOME_HASH),
                       dict(workspace_clear=True, physical_stop_ready=False, expected_home_hash=p.HOME_HASH)]:
            with self.subTest(fields=fields):
                with self.assertRaises(ValueError):
                    service.home_feedback(**fields)
        self.assertFalse(any(op in ("home", "home_feedback", "begin", "recover") for op, _ in board.ops))

    def test_home_cli_requires_explicit_current_home_hash_even_for_plan(self):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                cli.main(["--home-feedback"])
            with self.assertRaises(SystemExit):
                cli.main(["--home-feedback", "--home-hash", LEGACY_RECORD_HASH])
        args = cli.parser().parse_args(["--home-feedback", "--home-hash", p.HOME_HASH])
        plan = cli.make_plan(args)
        self.assertFalse(plan["device_access"])
        self.assertEqual(plan["command"]["op"], "home_feedback")
        self.assertEqual(plan["requested_targets_ticks"], list(p.HOME))
        self.assertEqual(plan["home_hash"], p.HOME_HASH)
        self.assertEqual(plan["protected_legacy_home"]["targets_ticks"], LEGACY_TARGETS)
        self.assertNotEqual(plan["requested_targets_ticks"], plan["protected_legacy_home"]["targets_ticks"])

    def test_home_execute_requires_explicit_empty_gripper_before_execute_function(self):
        args = ["--home-feedback", "--home-hash", p.HOME_HASH, "--execute", "--port", "FAKE",
                "--workspace-clear", "--physical-stop-ready", "--output", "should-not-create.json"]
        with mock.patch.object(cli, "execute") as execute:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit): cli.main(args)
            execute.assert_not_called()

    def test_stationary_but_outside_new_stop_goal_is_not_verified(self):
        service, board = self.service()
        board.s.update(state="ready", lease=False, stationary=True)
        board.s["stop_evidence"] = dict(active=False, verified=True, observation_available=True,
            observation_fresh=True, observation_healthy=True, mask=8, requested_at=50,
            observed_frame=2, observed_at=100, verified_at=150, stable_frames=3,
            goal=list(board.s["positions"]), reference_goal=list(board.s["positions"]), positions=list(board.s["positions"]),
            residual_ticks=[0]*6, source="fresh_observation", observation_error="", policy_id=p.STOP_POLICY)
        board.s["stop_evidence"]["reference_goal"][3] -= 9
        board.s["stop_evidence"]["residual_ticks"][3] = 9
        with self.assertRaises(ServiceError):
            service._wait_stopped(copy.deepcopy(board.s), keep_lease=False)

    def test_compensated_drive_and_position_reference_are_distinct(self):
        service, board = self.service()
        positions = list(board.s["positions"])
        goals = positions.copy()
        goals[3] -= 24
        board.s["samples"][3]["goal_position"] = goals[3]
        board.s["stop_evidence"] = dict(policy_id=p.STOP_POLICY, active=False, verified=True,
            observation_available=True, observation_fresh=True, observation_healthy=True,
            mask=8, requested_at=50, observed_frame=3, observed_at=150, verified_at=150,
            stable_frames=3, goal=goals, reference_goal=positions.copy(), positions=positions,
            residual_ticks=[0]*6, source="completed_target", observation_error="")
        evidence = service._stop_position_evidence(board.s)
        self.assertTrue(evidence["verified"])
        self.assertEqual(evidence["goal"][3], positions[3]-24)
        self.assertEqual(evidence["reference_goal"][3], positions[3])

    def test_stop_evidence_replaces_only_unused_terminal_schema(self):
        service, board = self.service()
        status = copy.deepcopy(board.s)
        status["capabilities"].append("verified_stop_position")
        status["stop_evidence"] = dict(policy_id=p.STOP_POLICY, active=False, verified=True,
            observation_available=True, observation_fresh=True, observation_healthy=True, mask=8,
            requested_at=50, observed_frame=3, observed_at=150, verified_at=150, stable_frames=3,
            goal=list(status["positions"]), reference_goal=list(status["positions"]),
            positions=list(status["positions"]), residual_ticks=[0]*6,
            source="pre_stop_observation", observation_error="")
        status.pop("terminal_feedback")
        p.validate_status(status)
        status["board_compensation"]["source_mode"] = "terminal_feedback"
        with self.assertRaises(p.ProtocolError): p.validate_status(status)


def home_state():
    return dict(policy_id="bounded-home-feedback-40-2-v1", active=True, waiting_acceptance=False,
        quiet_tracking=False, allow_empty_gripper_free_motion=False, startup=False, trim_count=0,
        quiet_frames=0, eligible_mask=63, last_trim_mask=0, original_motion_since=1000,
        original_deadline_ms=10000, last_drive_write_ms=1000, last_drive_frame=5,
        last_observed_frame=0, quiet_since=0, offsets_ticks=[0]*6,
        directions=[-1, -1, 1, -1, 1, -1], quiet_low=[0]*6, quiet_high=[0]*6, outcome="tracking")


class HomeBoard(FakeBoard):
    def __init__(self, scenario="ok", trims=2):
        super().__init__()
        self.s["firmware"] = FIRMWARE
        self.s["capabilities"] += ["bounded_home_feedback_correction", "verified_stop_position"]
        self.s.update(home_feedback=None, stop_evidence=None)
        self.scenario, self.trims = scenario, trims
        self.home_active, self.home_frames = False, 0
        self.s["positions"] = [a+b for a,b in zip(p.HOME, [80, 90, -90, 100, -100, 50])]
        for sample, pos in zip(self.s["samples"], self.s["positions"]): sample["goal_position"] = pos

    def request(self, op, **fields):
        if op not in {"home_feedback", "cancel"} and not (op in {"status", "heartbeat"} and self.home_active):
            return super().request(op, **fields)
        self.ops.append((op, copy.deepcopy(fields)))
        self.now += 50
        s = self.s
        if op == "home_feedback":
            self.home_active = True
            self.home_frames = 0
            s.update(state="homing", phase="moving", stationary=False, reached=False, lease=False)
            s["target_writes"] += 1
            self.writes_before = s["target_writes"]-1
            s["home_feedback"] = home_state()
            s["home_feedback"]["allow_empty_gripper_free_motion"] = fields.get("empty_gripper_free_motion", False)
            s["board_compensation"].update(source_mode="home_feedback", requested_mask=63,
                requested_targets=list(p.HOME), command_targets=list(p.HOME),
                applied_offsets=[0]*6, matched_rule_ids=[None]*6)
            s.pop("terminal_feedback", None)  # Real HOME compact representation.
        elif op == "cancel":
            self.home_active = False
            s.update(state="cancelled", phase="cancelled", stationary=True, reached=False, lease=False)
            if s["home_feedback"]:
                s["home_feedback"].update(active=False, waiting_acceptance=False, outcome="stopped")
        else:
            self.home_frames += 1
            h = s["home_feedback"]
            count = min(self.home_frames, self.trims)
            offsets = [-12*count, -12*count, 10*count, -16*count, 12*count, -12*count]
            h.update(trim_count=count, offsets_ticks=offsets, last_trim_mask=63 if count else 0,
                     last_drive_write_ms=1000+count*50, last_drive_frame=5+count,
                     last_observed_frame=self.now)
            s["board_compensation"]["command_targets"] = [target+offset for target, offset in zip(p.HOME, offsets)]
            s["target_writes"] = self.writes_before+1+count
            if self.home_frames <= self.trims:
                s["positions"] = [target-sign*20 for target,sign in zip(p.HOME,h["directions"])]
            else:
                s["positions"] = [target+1 for target in p.HOME]
                s.update(state="ready", phase="ready", stationary=True, reached=True)
                h.update(active=False, outcome="reached")
            if self.scenario == "deadline": h["original_deadline_ms"] += 1
            if self.scenario == "count": s["target_writes"] += 1
            if self.scenario == "offset": h["offsets_ticks"][0] -= 1
            if self.scenario == "direction": h["directions"][1] = 1
            if self.scenario == "table": s["board_compensation"]["home_table_hash"] = "c"*64
            if self.scenario == "false_arrival" and s["reached"]: s["positions"][2] += 9
            if self.scenario == "fault":
                s.update(state="fault", fault_active=True, reason="stalled", reached=False)
            if self.scenario == "stop" and self.home_frames == 1:
                self.home_active = False
                self.service.stop()
        for sample, goal in zip(s["samples"], s["board_compensation"]["command_targets"]):
            sample["at_ms"] = 100 if self.scenario == "repeat" and self.home_active else self.now
            sample["goal_position"] = goal
        return copy.deepcopy(s)


class HomeFeedbackTests(unittest.TestCase):
    def connect(self, scenario="ok", trims=2):
        board, clock = HomeBoard(scenario, trims), Clock()
        service = UnifiedControlService(board, start_heartbeat=False, clock=clock,
            sleeper=clock.sleep, motion_timeout_s=3, cleanup_timeout_s=.3)
        board.service = service
        service.open()
        self.addCleanup(board.close)
        return service, board

    def home(self, service, **extra):
        return service.home_feedback(workspace_clear=True, physical_stop_ready=True,
            expected_home_hash=p.HOME_HASH, **extra)

    def test_six_independent_original_home_targets_zero_one_two_trims(self):
        for count in (0, 1, 2):
            with self.subTest(count=count):
                service, board = self.connect(trims=count)
                result = self.home(service)
                self.assertEqual(result["status"], "reached")
                self.assertEqual(result["requested_targets_ticks"], list(p.HOME))
                self.assertNotEqual(sum(result["drive_targets_ticks"][1:3]), 4096)
                self.assertEqual(result["home_feedback"]["trim_count"], count)
                self.assertEqual(result["feedback"]["target_writes"], 1+count)
                self.assertGreaterEqual(result["independent_settled_samples"], 3)
                self.assertGreaterEqual(result["hold_seconds"], 2)
                self.assertFalse(result["stop_verified"])
                wire = next(f for op,f in board.ops if op == "home_feedback")
                self.assertEqual(wire["expected_home_hash"], p.HOME_HASH)
                self.assertNotIn("compensation_ticks", wire)
                self.assertNotIn("empty_gripper_free_motion", wire)

    def test_explicit_free_permission_on_wire(self):
        service, board = self.connect()
        self.home(service, empty_gripper_free_motion=True)
        wire = next(f for op,f in board.ops if op == "home_feedback")
        self.assertTrue(wire["empty_gripper_free_motion"])

    def test_home_tampering_fault_repeat_and_cleanup_never_retry(self):
        for scenario in ("deadline", "count", "offset", "direction", "table", "false_arrival", "fault", "repeat"):
            with self.subTest(scenario=scenario):
                service, board = self.connect(scenario)
                with self.assertRaises((ServiceError,p.ProtocolError)):
                    self.home(service)
                self.assertEqual(sum(op == "home_feedback" for op,_ in board.ops), 1)
                self.assertLessEqual(sum(op == "cancel" for op,_ in board.ops), 1)
                self.assertFalse(any(op in ("home", "recover", "begin") for op,_ in board.ops))

    def test_home_stop_is_priority_and_returns_interrupted(self):
        service, board = self.connect("stop")
        result = self.home(service)
        self.assertEqual(result["status"], "interrupted")
        self.assertEqual(sum(op == "home_feedback" for op,_ in board.ops), 1)
        self.assertEqual(sum(op == "cancel" for op,_ in board.ops), 1)

    def test_home_protocol_budget_schema_and_terminal_omission_are_strict(self):
        service, board = self.connect()
        self.home(service)
        good = copy.deepcopy(board.s)
        self.assertNotIn("terminal_feedback", good)
        p.validate_status(good)
        for key, value in (("trim_count", 3), ("offsets_ticks", [-33, -24, 20, -32, 24, -24]),
                           ("directions", [0]*6), ("last_trim_mask", 64),
                           ("allow_empty_gripper_free_motion", 1)):
            with self.subTest(key=key):
                bad = copy.deepcopy(good)
                bad["home_feedback"][key] = value
                with self.assertRaises(p.ProtocolError): p.validate_status(bad)
        bad = copy.deepcopy(good)
        bad["home_feedback"] = None
        with self.assertRaises(p.ProtocolError): p.validate_status(bad)
        bad = copy.deepcopy(good)
        bad["board_compensation"]["source_mode"] = "terminal_feedback"
        with self.assertRaises(p.ProtocolError): p.validate_status(bad)


if __name__ == "__main__": unittest.main(verbosity=2)
