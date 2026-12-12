"""Deterministic controller-protocol replay; no serial dependencies or hardware."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from arm_absolute_client import protocol as p
from arm_absolute_client.transport import SerialTransport
from control.service import UnifiedControlService, ServiceError, FIRMWARE


def terminal():
    return dict(policy_id="bounded-terminal-feedback-40-2-v1", active=False, trim_enabled=False,
                axis=-1, index=-1, sign=0, trim_count=0, offset_ticks=0, waiting_acceptance=False,
                original_motion_since=0, original_deadline_ms=0, last_drive_write_ms=0,
                last_drive_frame=0, last_observed_frame=0, quiet_tracking=False, quiet_since=0,
                quiet_frames=0, quiet_low=[0]*6, quiet_high=[0]*6, outcome="none",
                empty_gripper_closing=False)


def status():
    pos = list(p.HOME)
    s = dict(protocol=p.PROTOCOL, firmware=FIRMWARE, board="RoArm-M2",
             state="ready", phase="ready", powered=True, supply_mv=12000, stationary=True,
             reached=False, torque_on=True, lease=False, recoverable=False, reason="",
             **p.active_home_identity(), positions=pos, speeds=[0]*6, moving=[False]*6,
             torques=[True]*6, limits=[list(x) for x in p.PROFILE_LIMITS],
             samples=[dict(id=sid, valid=True, error=0, raw=[0]*15, at_ms=100,
                           goal_position=pos[i]) for i, sid in enumerate(p.IDS)],
             fault=None, fault_active=False, fault_event_id=0, target_writes=0, hold_writes=0,
             startup_attempts=0, profile_verified=True, feedback_valid=True, feedback_age_ms=1,
             gripper_contact_pending=False, session_id="offline-session-0123456789",
             capabilities=sorted(p.REQUIRED_CAPABILITIES | {"absolute_axis_motion", "absolute_pose_motion",
                 "board_measured_compensation", "board_measured_home_compensation",
                 "bounded_terminal_feedback_correction"}), terminal_feedback=terminal())
    s["board_compensation"] = dict(table_id="ordinary-frozen", table_hash="a"*64,
        home_table_id="home-frozen", home_table_hash="b"*64, source_mode="none",
        requested_mask=0, applied_offsets=[0]*6, matched_rule_ids=[None]*6,
        requested_targets=pos.copy(), command_targets=pos.copy())
    return s


class Clock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t
    def sleep(self, seconds): self.t += seconds


class FakeBoard:
    def __init__(self, trims=0, scenario="ok"):
        self.s = status()
        self.trims, self.scenario = trims, scenario
        self.ops, self.closed = [], False
        self.motion, self.frames, self.now = False, 0, 100
        self.service = None

    def open(self): pass
    def close(self): self.closed = True

    def request(self, op, **fields):
        self.ops.append((op, copy.deepcopy(fields)))
        self.now += 50
        s = self.s
        if op == "begin": s.update(state="manual", lease=True)
        elif op == "move_axis_feedback":
            self.motion = True
            self.frames = 0
            self.axis = fields["axis"]
            self.index = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4, "gripper": 5}[self.axis]
            self.sign = (fields["target"] > s["positions"][self.index]) - (fields["target"] < s["positions"][self.index])
            self.requested = s["positions"].copy()
            self.requested[self.index] = fields["target"]
            self.affected = {self.index}
            if self.axis == "shoulder":
                self.requested[2] = 4096 - fields["target"]
                self.affected.add(2)
            self.initial = s["positions"].copy()
            self.writes_before = s["target_writes"]
            s["target_writes"] += 1
            s.update(reached=False, stationary=False)
            s["board_compensation"].update(source_mode="terminal_feedback",
                requested_mask=sum(1 << i for i in self.affected),
                requested_targets=self.requested.copy(), command_targets=self.requested.copy())
            closing = self.index == 5 and self.sign > 0
            s["terminal_feedback"] = terminal()
            s["terminal_feedback"].update(active=True, trim_enabled=not closing or fields.get("empty_gripper_free_motion", False),
                axis=p.AXES.index(self.axis), index=self.index, sign=self.sign,
                original_motion_since=self.now, original_deadline_ms=9000,
                last_drive_write_ms=self.now, last_drive_frame=self.now-50,
                outcome="tracking", empty_gripper_closing=closing and fields.get("empty_gripper_free_motion", False))
        elif op == "heartbeat" and self.motion:
            self.frames += 1
            count = min(self.frames, self.trims)
            tf = s["terminal_feedback"]
            offset = self.sign * count * 12
            if self.scenario == "same_offset_second_trim" and self.frames >= 2:
                count, offset = 2, self.sign*12
            if self.scenario == "two_trims_one_tick":
                count, offset = 2, self.sign
            if self.scenario == "two_trims_in_one_update":
                count, offset = 2, self.sign*24
            tf.update(trim_count=count, offset_ticks=offset, last_observed_frame=self.now,
                      last_drive_write_ms=tf["original_motion_since"]+count*50,
                      last_drive_frame=tf["original_motion_since"]+count*50-1)
            drive = self.requested.copy()
            drive[self.index] += offset
            if self.axis == "shoulder": drive[2] -= offset
            s["board_compensation"]["command_targets"] = drive
            s["target_writes"] = self.writes_before+1+count
            s["positions"] = self.requested.copy()
            if self.frames <= self.trims:
                s["positions"][self.index] -= self.sign * 20
                if self.axis == "shoulder": s["positions"][2] += self.sign * 20
            else:
                s.update(stationary=True, reached=True)
                tf.update(active=False, outcome="reached")
            if self.scenario == "counter": s["target_writes"] += 1
            if self.scenario == "deadline": tf["original_deadline_ms"] += 1
            if self.scenario == "time": tf["original_motion_since"] += 1
            if self.scenario == "table": s["board_compensation"]["table_hash"] = "c"*64
            if self.scenario == "unrelated_drive": drive[4] += 1
            if self.scenario == "paired" and self.axis == "shoulder": drive[2] += 1
            if self.scenario == "limits": s["limits"][self.index] = [self.requested[self.index], self.requested[self.index]+5]
            if self.scenario == "bad_arrival": s["positions"][self.index] += 9
            if self.scenario == "fault": s.update(state="fault", fault_active=True, lease=False, reason="stalled")
            if self.scenario == "stop" and self.frames == 1:
                self.motion = False
                self.service.stop()
            if self.scenario == "rollback" and self.frames == 2:
                tf.update(trim_count=0, offset_ticks=0)
                s["board_compensation"]["command_targets"] = self.requested.copy()
                s["target_writes"] = self.writes_before+1
        elif op in ("release", "end"):
            self.motion = False
            s.update(state="manual" if op == "release" else "ready", lease=op == "release",
                     stationary=True, reached=False)
            s["terminal_feedback"].update(active=False, waiting_acceptance=False, outcome="stopped")
        for i, sample in enumerate(s["samples"]):
            sample["at_ms"] = 100 if self.scenario == "repeat" and self.motion else self.now
            sample["goal_position"] = s["board_compensation"]["command_targets"][i]
            if self.scenario == "goal" and self.motion and self.frames and i == self.index:
                sample["goal_position"] += 1
        return copy.deepcopy(s)


class ClientTests(unittest.TestCase):
    def connected(self, trims=0, scenario="ok"):
        b, clock = FakeBoard(trims, scenario), Clock()
        svc = UnifiedControlService(b, start_heartbeat=False, clock=clock, sleeper=clock.sleep,
                                    motion_timeout_s=.3, cleanup_timeout_s=.3)
        b.service = svc
        svc.open()
        svc.begin(workspace_clear=True, physical_stop_ready=True)
        self.addCleanup(self.cleanup, svc, b)
        return svc, b

    def cleanup(self, svc, board):
        try: svc.close()
        except (ServiceError, p.ProtocolError): pass
        self.assertTrue(board.closed)

    def test_zero_one_two_trims_and_original_request(self):
        for count in (0, 1, 2):
            with self.subTest(count=count):
                svc, b = self.connected(count)
                result = svc.move_axis_feedback("elbow", 2040)
                self.assertEqual(result["status"], "reached")
                self.assertEqual(result["requested_targets_ticks"][3], 2040)
                self.assertEqual(result["drive_targets_ticks"][3], 2040-12*count)
                self.assertEqual(result["terminal_feedback"]["trim_count"], count)
                self.assertGreaterEqual(len(result["trim_sequence"]), 3)
                fields = next(f for op, f in b.ops if op == "move_axis_feedback")
                self.assertNotIn("compensation_ticks", fields)
                self.assertEqual(fields["target"], 2040)

    def test_paired_shoulder_drive(self):
        svc, b = self.connected(2)
        r = svc.move_axis_feedback("shoulder", 1900)
        self.assertEqual(r["drive_targets_ticks"][1:3], [1876, 2220])
        self.assertEqual(sum(r["drive_targets_ticks"][1:3]), 4096)

    def test_tampering_and_repeated_frames_fail(self):
        for scenario in ("counter", "deadline", "time", "table", "unrelated_drive", "bad_arrival", "fault", "repeat", "rollback", "limits", "goal"):
            with self.subTest(scenario=scenario):
                svc, b = self.connected(2, scenario)
                with self.assertRaises(ServiceError): svc.move_axis_feedback("elbow", 2040)
                self.assertEqual(sum(op == "move_axis_feedback" for op, _ in b.ops), 1)
                self.assertFalse(any(op in ("recover", "home") for op, _ in b.ops))

    def test_pair_tampering_and_limits_fail(self):
        svc, _ = self.connected(1, "paired")
        with self.assertRaises(ServiceError): svc.move_axis_feedback("shoulder", 1900)
        svc2, b = self.connected()
        with self.assertRaises(ValueError): svc2.move_axis_feedback("base", 4096)
        self.assertFalse(any(op == "move_axis_feedback" for op, _ in b.ops))

    def test_count_increase_requires_positive_offset_per_trim(self):
        for scenario in ("same_offset_second_trim", "two_trims_one_tick"):
            with self.subTest(scenario=scenario):
                svc, b = self.connected(2, scenario)
                with self.assertRaises(ServiceError):
                    svc.move_axis_feedback("elbow", 2040)
                self.assertEqual(sum(op == "move_axis_feedback" for op, _ in b.ops), 1)

    def test_two_legal_trims_may_arrive_in_one_telemetry_update(self):
        svc, _ = self.connected(2, "two_trims_in_one_update")
        result = svc.move_axis_feedback("elbow", 2040)
        self.assertEqual(result["status"], "reached")
        self.assertEqual(result["terminal_feedback"]["trim_count"], 2)
        self.assertEqual(result["terminal_feedback"]["offset_ticks"], -24)

    def test_priority_stop_interrupts_without_retry(self):
        svc, b = self.connected(1, "stop")
        result = svc.move_axis_feedback("elbow", 2040)
        self.assertEqual(result["status"], "interrupted")
        self.assertEqual(sum(op == "move_axis_feedback" for op, _ in b.ops), 1)
        self.assertIn("release", [op for op, _ in b.ops])

    def test_gripper_permission_is_explicit(self):
        svc, b = self.connected()
        svc.move_axis_feedback("gripper", 2600)
        f = next(fields for op, fields in b.ops if op == "move_axis_feedback")
        self.assertNotIn("empty_gripper_free_motion", f)
        svc2, b2 = self.connected()
        svc2.move_axis_feedback("gripper", 2600, empty_gripper_free_motion=True)
        f = next(fields for op, fields in b2.ops if op == "move_axis_feedback")
        self.assertTrue(f["empty_gripper_free_motion"])

    def test_protocol_accepts_terminal_source_without_fake_rule(self):
        s = status()
        p.validate_status(s)
        s["terminal_feedback"]["trim_count"] = 3
        with self.assertRaises(p.ProtocolError): p.validate_status(s)

    def test_terminal_schema_policy_and_type_tampering(self):
        for key, value in (("policy_id", "unbound"), ("active", 1), ("trim_count", True),
                           ("offset_ticks", 33), ("sign", 2), ("index", 3),
                           ("original_motion_since", -1), ("quiet_low", [0]*5)):
            with self.subTest(key=key):
                s = status()
                s["terminal_feedback"][key] = value
                with self.assertRaises(p.ProtocolError): p.validate_status(s)
        s = status()
        del s["terminal_feedback"]["outcome"]
        with self.assertRaises(p.ProtocolError): p.validate_status(s)

    def test_new_operation_injects_session_on_wire(self):
        class Serial:
            def __init__(self): self.written = b""
            def write(self, data):
                self.written = data
                seq = json.loads(data)["seq"]
                self.response = bytearray((json.dumps(dict(seq=seq, ok=True, error=None, status=status()))+"\n").encode())
                return len(data)
            def read(self, _):
                if not self.response: return b""
                value = bytes(self.response[:1]); del self.response[:1]; return value
        t = SerialTransport("FAKE")
        t._serial = Serial()
        t._session_id = "offline-session-0123456789"
        t.request("move_axis_feedback", axis="base", target=2000, speed=40, acceleration=2)
        self.assertEqual(json.loads(t._serial.written)["session_id"], t._session_id)

    def test_cli_plan_ticks_and_angle_json_and_gripper_flags(self):
        cmd = [sys.executable, str(ROOT/"feedback_control.py")]
        r = subprocess.run(cmd+["--axis", "elbow", "--target-ticks", "2040"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        data = json.loads(r.stdout)
        self.assertFalse(data["device_access"])
        self.assertEqual(data["command"]["target"], 2040)
        self.assertEqual(data["displacement_limit_scope"], "original_task_target_leader_only")
        self.assertEqual(data["dynamic_drive_extra_ticks"], 32)
        self.assertFalse(data["actual_motion_limit_guaranteed"])
        r = subprocess.run(cmd+["--angle-json", '{"axis":"elbow","home_deg":0}'], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout)["command"]["target"], 2140)
        r = subprocess.run(cmd+["--axis", "gripper", "--target-ticks", "2600", "--allow-empty-gripper-close"], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)
        r = subprocess.run(cmd+["--axis", "base", "--target-ticks", "4095", "--execute"], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)
        r = subprocess.run(cmd+["--axis", "shoulder", "--target-ticks", "949"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout)["shoulder_follower_target_ticks"], 3147)
        r = subprocess.run(cmd+["--axis", "gripper", "--target-ticks", "2600", "--allow-empty-gripper-close", "--empty-gripper"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(json.loads(r.stdout)["command"]["empty_gripper_free_motion"])


if __name__ == "__main__": unittest.main(verbosity=2)
