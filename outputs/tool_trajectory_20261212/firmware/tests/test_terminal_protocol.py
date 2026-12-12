"""Compile and exercise the real JSON protocol locally; never opens hardware."""
from __future__ import annotations

import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SOURCE = Path("D:/arms/outputs/home_compensation_20261210_dev9")
HOME = [2040, 2040, 2049, 2140, 2567, 2514]
MAX_STATUS_BYTES = 5700


class ProtocolTest(unittest.TestCase):
    max_reply = 0

    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("g++")
        if not compiler:
            raise RuntimeError("Existing g++ is required; this test never installs tools")
        cls.temp = tempfile.TemporaryDirectory(prefix="terminal-protocol-", dir=ROOT)
        cls.binary = Path(cls.temp.name) / "protocol-cli.exe"
        command = [compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2",
                   f"-I{ROOT / 'firmware/include'}",
                   f"-I{SOURCE / 'firmware/.pio/libdeps/roarm_original/ArduinoJson/src'}",
                   str(ROOT / "firmware/native/protocol_cli.cpp"), "-o", str(cls.binary)]
        subprocess.run(command, check=True, capture_output=True, text=True, timeout=90)

    @classmethod
    def tearDownClass(cls):
        print(f"Maximum tested JSON reply including newline: {cls.max_reply} bytes")
        cls.temp.cleanup()

    def setUp(self):
        self.process = subprocess.Popen([str(self.binary)], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, encoding="utf-8")
        self.seq = 0
        self.session = None

    def tearDown(self):
        self.process.stdin.close()
        self.process.wait(timeout=3)
        self.process.stdout.close()
        self.process.stderr.close()

    def request(self, op, *, session=True, **fields):
        self.seq += 1
        value = {"seq": self.seq, "op": op, **fields}
        if session and self.session:
            value["session_id"] = self.session
        self.process.stdin.write(json.dumps(value, separators=(",", ":")) + "\n")
        self.process.stdin.flush()
        raw = self.process.stdout.readline()
        self.assertTrue(raw, self.process.stderr.read() if self.process.poll() is not None else "No reply")
        size = len(raw.encode("utf-8"))
        type(self).max_reply = max(type(self).max_reply, size)
        self.assertLessEqual(size, MAX_STATUS_BYTES, f"UART budget exceeded: {size}")
        return json.loads(raw)

    def connect(self):
        reply = self.request("hello")
        self.assertTrue(reply["ok"])
        self.session = reply["status"]["session_id"]
        self.assertIn("bounded_terminal_feedback_correction", reply["status"]["capabilities"])
        return reply

    def acquire(self):
        self.connect()
        reply = self.request("begin", confirm=True, workspace_clear=True,
                             physical_stop_ready=True, full_range=True)
        self.assertTrue(reply["ok"], reply.get("error"))
        self.sim(samples=5)

    def sim(self, **fields):
        return self.request("sim", _sim=fields)["status"]

    def move(self, **fields):
        return self.request("move_axis_feedback", axis="elbow", target=2040,
                            speed=40, acceleration=2, **fields)

    def test_requires_fresh_session_and_lease(self):
        self.assertEqual(self.move()["error"], "session_mismatch")
        self.connect()
        self.assertEqual(self.move()["error"], "no_lease")
        self.acquire()
        self.assertEqual(self.request("move_axis_feedback", session=False, axis="base",
                                     target=1900, speed=40, acceleration=2)["error"], "session_mismatch")

    def test_new_operation_schema_and_trim_counters(self):
        self.acquire()
        reply = self.move()
        self.assertTrue(reply["ok"], reply.get("error"))
        initial = reply["status"]
        state = initial["terminal_feedback"]
        expected = {"policy_id", "active", "trim_enabled", "axis", "index", "sign",
                    "trim_count", "offset_ticks", "waiting_acceptance", "original_motion_since",
                    "original_deadline_ms", "last_drive_write_ms", "last_drive_frame",
                    "last_observed_frame", "quiet_tracking", "quiet_since", "quiet_frames",
                    "quiet_low", "quiet_high", "outcome", "empty_gripper_closing"}
        self.assertEqual(set(state), expected)
        self.assertEqual(state["policy_id"], "bounded-terminal-feedback-40-2-v1")
        self.assertEqual((state["axis"], state["index"], state["sign"]), (2, 3, -1))
        self.assertEqual(initial["board_compensation"]["source_mode"], "terminal_feedback")
        self.assertEqual(initial["board_compensation"]["matched_rule_ids"], [None] * 6)
        plateau = HOME.copy()
        plateau[3] = 2065
        status = self.sim(positions=plateau, samples=13)
        self.assertGreaterEqual(status["terminal_feedback"]["trim_count"], 1)
        self.assertEqual(status["target_writes"], initial["target_writes"] + status["terminal_feedback"]["trim_count"])
        self.assertEqual(status["board_compensation"]["requested_targets"][3], 2040)
        self.assertLess(status["board_compensation"]["command_targets"][3], 2040)
        self.request("heartbeat")
        arrived = HOME.copy()
        arrived[3] = 2042
        status = self.sim(positions=arrived, samples=6)
        self.assertTrue(status["reached"])
        self.assertEqual(status["terminal_feedback"]["outcome"], "reached")
        self.assertFalse(status["terminal_feedback"]["active"])
        self.assertEqual(status["terminal_feedback"]["original_motion_since"], state["original_motion_since"])
        self.assertEqual(status["terminal_feedback"]["original_deadline_ms"], state["original_deadline_ms"])

    def test_strict_motion_parameters_and_no_host_offset(self):
        self.acquire()
        for fields, expected in [({"axis": "missing", "target": 1900, "speed": 40, "acceleration": 2}, "invalid_motion"),
                                 ({"axis": "base", "target": True, "speed": 40, "acceleration": 2}, "invalid_motion"),
                                 ({"axis": "base", "target": 1900, "speed": 20, "acceleration": 2}, "terminal_profile_requires_40_2"),
                                 ({"axis": "base", "target": 1900, "speed": 40, "acceleration": 2, "compensation_ticks": 0}, "terminal_host_compensation_forbidden"),
                                 ({"axis": "base", "target": 1900, "speed": 40, "acceleration": 2, "empty_gripper_free_motion": 1}, "invalid_empty_gripper_free_motion"),
                                 ({"axis": "base", "target": 1900, "speed": 40, "acceleration": 2, "empty_gripper_free_motion": None}, "invalid_empty_gripper_free_motion")]:
            reply = self.request("move_axis_feedback", **fields)
            self.assertFalse(reply["ok"])
            self.assertEqual(reply["error"], expected)
            self.assertEqual(reply["status"]["target_writes"], 0)

    def test_default_gripper_closing_does_not_enable_trim(self):
        self.acquire()
        reply = self.request("move_axis_feedback", axis="gripper", target=2600, speed=40, acceleration=2)
        self.assertTrue(reply["ok"])
        self.assertFalse(reply["status"]["terminal_feedback"]["trim_enabled"])
        self.assertFalse(reply["status"]["terminal_feedback"]["empty_gripper_closing"])

    def test_explicit_empty_gripper_closing_enables_trim(self):
        self.acquire()
        reply = self.request("move_axis_feedback", axis="gripper", target=2600, speed=40,
                             acceleration=2, empty_gripper_free_motion=True)
        self.assertTrue(reply["ok"])
        self.assertTrue(reply["status"]["terminal_feedback"]["trim_enabled"])
        self.assertTrue(reply["status"]["terminal_feedback"]["empty_gripper_closing"])

    def test_fault_snapshot_is_frozen_and_status_is_bounded(self):
        self.acquire()
        self.assertTrue(self.move()["ok"])
        plateau = HOME.copy()
        plateau[3] = 2065
        self.sim(positions=plateau, samples=13)
        status = self.sim(errors=[0, 0, 0, 1, 0, 0])
        self.assertTrue(status["fault_active"])
        captured = status["fault"]["terminal_feedback"]
        self.assertGreaterEqual(captured["trim_count"], 1)
        event = self.request("fault_event", event_id=status["fault_event_id"])
        self.assertEqual(event["evidence"]["terminal_feedback"], captured)
        self.request("stop")
        later = self.request("status")["status"]
        self.assertEqual(later["fault"]["terminal_feedback"], captured)

    def test_axis_pose_press_safety_dispatch_and_only_new_home_executes(self):
        self.acquire()
        self.assertTrue(self.request("safety")["ok"])
        for op, fields in [("move_axis", dict(axis="base", target=2030, speed=40, acceleration=2)),
                           ("move_pose", dict(targets=[2040, 2040, 2056, 2140, 2567, 2514], speed=40, acceleration=2)),
                           ("press", dict(axis="base", direction=1, speed=40, acceleration=2))]:
            reply = self.request(op, **fields)
            self.assertTrue(reply["ok"], (op, reply.get("error")))
            self.assertFalse(reply["status"]["terminal_feedback"]["active"])
            self.assertTrue(self.request("release")["ok"])
            self.sim(samples=5)
        self.assertTrue(self.request("end")["ok"])
        self.sim(samples=5)
        reply = self.request("home", confirm=True, workspace_clear=True,
                             physical_stop_ready=True, full_range=True)
        self.assertFalse(reply["ok"])
        self.assertEqual(reply["error"], "unknown_operation")
        reply = self.request("home_feedback", confirm=True, workspace_clear=True, physical_stop_ready=True,
                             expected_home_hash="636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b")
        self.assertTrue(reply["ok"], reply.get("error"))
        self.assertEqual(reply["status"]["board_compensation"]["source_mode"], "home_feedback")
        self.assertTrue(self.request("cancel")["ok"])

    def test_oversized_terminal_reply_fails_as_uncertain_ack(self):
        self.acquire()
        self.assertTrue(self.move()["ok"])
        reply = self.request("sim", _sim={"samples": 1, "reply_padding": 6000})
        self.assertFalse(reply["ok"])
        self.assertEqual(reply["error"], "terminal_reply_too_large")
        self.assertTrue(reply["command_may_have_executed"])
        self.assertNotIn("status", reply)
        self.assertTrue(self.request("stop")["ok"])

    def test_duplicate_sequence_does_not_send_second_motion(self):
        self.acquire()
        accepted = self.move()
        self.assertTrue(accepted["ok"])
        self.seq -= 1
        replay = self.move()
        self.assertEqual(replay["error"], "sequence_replayed")
        self.assertEqual(replay["status"]["target_writes"], accepted["status"]["target_writes"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
