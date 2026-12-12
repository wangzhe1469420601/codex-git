"""Real candidate controller JSON protocol through the matched Python service."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from arm_absolute_client.protocol import decode_reply, decode_safety, HOME, HOME_HASH
from control.service import UnifiedControlService, ServiceError


class NativeTransport:
    def __init__(self, binary):
        self.binary, self.seq, self.session = binary, 0, None
        self.latest, self.ops = None, []

    def open(self):
        self.process = subprocess.Popen([str(self.binary)], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, encoding="utf-8")

    def line(self, payload):
        self.seq += 1
        payload = {"seq": self.seq, **payload}
        self.process.stdin.write(json.dumps(payload, separators=(",", ":"))+"\n")
        self.process.stdin.flush()
        raw = self.process.stdout.readline()
        if not raw: raise ConnectionError("Native protocol process ended")
        return raw

    def request(self, op, **fields):
        self.ops.append(op)
        if self.latest is not None:
            sim = {"samples": 1, "step_ms": 50}
            if self.latest.get("terminal_feedback", {}).get("active"):
                # Fixed physical undershoot, independent of controller logic:
                # actual encoder = commanded drive +25 ticks for elbow negative.
                pos = list(self.latest["positions"])
                pos[3] = self.latest["board_compensation"]["command_targets"][3]+25
                sim["positions"] = pos
            self.line({"_sim": sim})
        payload = dict(op=op, **fields)
        if self.session: payload["session_id"] = self.session
        raw = self.line(payload)
        if op == "safety": return decode_safety(raw.encode("utf-8"), self.seq)
        status = decode_reply(raw.encode("utf-8"), self.seq)
        self.latest = status
        if op == "hello": self.session = status["session_id"]
        return status

    def close(self):
        self.process.stdin.close()
        self.process.wait(timeout=3)
        self.process.stdout.close()
        self.process.stderr.close()


class NativeRoundtripTest(unittest.TestCase):
    def test_real_json_undershoot_trim_and_three_frame_arrival(self):
        candidate = ROOT.parent
        arduino = Path("D:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src")
        with tempfile.TemporaryDirectory(prefix="native-roundtrip-", dir=ROOT) as directory:
            binary = Path(directory)/"native-cli.exe"
            command = [shutil.which("g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2",
                       f"-I{candidate/'firmware/include'}", f"-I{arduino}",
                       str(candidate/"firmware/native/protocol_cli.cpp"), "-o", str(binary)]
            subprocess.run(command, check=True, capture_output=True, text=True, timeout=90)
            transport = NativeTransport(binary)
            service = UnifiedControlService(transport, start_heartbeat=False, motion_timeout_s=3)
            try:
                service.open()
                service.begin(workspace_clear=True, physical_stop_ready=True)
                result = service.move_axis_feedback("elbow", 2040)
                self.assertEqual(result["status"], "reached")
                self.assertEqual(result["requested_targets_ticks"][3], 2040)
                self.assertEqual(result["terminal_feedback"]["trim_count"], 2)
                self.assertEqual(result["feedback"]["target_writes"], 3)
                self.assertLessEqual(abs(result["positions_ticks"][3]-2040), 8)
                self.assertEqual(transport.ops.count("move_axis_feedback"), 1)
                self.assertNotIn("recover", transport.ops)
                self.assertNotIn("home", transport.ops)
            finally:
                service.close()


class HomeNativeTransport(NativeTransport):
    def request(self, op, **fields):
        self.ops.append(op)
        if self.latest is not None:
            sim = {"samples": 1, "step_ms": 50}
            home = self.latest.get("home_feedback")
            if home and home["active"]:
                # Independent, constant physical undershoot in each original direction.
                bias = [9, 11, 11, 25, 13, 9]
                drive = self.latest["board_compensation"]["command_targets"]
                sim["positions"] = [d-sign*b for d,sign,b in zip(drive,home["directions"],bias)]
            self.line({"_sim": sim})
        payload = dict(op=op, **fields)
        if self.session: payload["session_id"] = self.session
        raw = self.line(payload)
        if op == "safety": return decode_safety(raw.encode("utf-8"), self.seq)
        self.latest = decode_reply(raw.encode("utf-8"), self.seq)
        if op == "hello": self.session = self.latest["session_id"]
        return self.latest


class NativeHomeStopTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="native-home-", dir=ROOT)
        cls.binary = Path(cls.temp.name)/"native-cli.exe"
        candidate = ROOT.parent
        arduino = Path("D:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src")
        harness = (candidate/"firmware/native/protocol_cli.cpp").read_text(encoding="utf-8")
        # Supply complete deterministic servo identity in this test fixture.
        # Controller/protocol production headers are compiled unchanged.
        harness = harness.replace("sample.temperature=28;", "sample.temperature=28;sample.model=777;sample.firmware_bytes={3,9,0};", 1)
        test_source = Path(cls.temp.name)/"home_protocol_cli.cpp"
        test_source.write_text(harness, encoding="utf-8")
        subprocess.run([shutil.which("g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2",
            f"-I{candidate/'firmware/include'}", f"-I{arduino}", str(test_source),
            "-o", str(cls.binary)], check=True, capture_output=True, text=True, timeout=90)

    @classmethod
    def tearDownClass(cls): cls.temp.cleanup()

    def test_actual_home_json_independent_targets_and_dynamic_trim(self):
        transport = HomeNativeTransport(self.binary)
        service = UnifiedControlService(transport, start_heartbeat=False, motion_timeout_s=5)
        try:
            service.open()
            transport.line({"_sim": {"positions": [2080, 2130, 1959, 2240, 2467, 2564], "samples": 6}})
            result = service.home_feedback(workspace_clear=True, physical_stop_ready=True,
                expected_home_hash=HOME_HASH)
            self.assertEqual(result["status"], "reached")
            self.assertEqual(result["requested_targets_ticks"], list(HOME))
            self.assertEqual(result["home_feedback"]["trim_count"], 2)
            self.assertEqual(result["feedback"]["target_writes"], 3)
            self.assertTrue(all(abs(p-t) <= 8 for p,t in zip(result["positions_ticks"], HOME)))
            self.assertNotEqual(sum(result["drive_targets_ticks"][1:3]), 4096)
            self.assertEqual(transport.ops.count("home_feedback"), 1)
            self.assertNotIn("home", transport.ops)
            self.assertNotIn("recover", transport.ops)
        finally: service.close()

    def test_actual_stop_evidence_strict_reference(self):
        transport = NativeTransport(self.binary)
        service = UnifiedControlService(transport, start_heartbeat=False, cleanup_timeout_s=.4)
        try:
            service.open()
            service.begin(workspace_clear=True, physical_stop_ready=True)
            service.press("base", 1)
            result = service.stop()
            self.assertEqual(result["status"], "stopped")
            evidence = result["stop_evidence"]
            self.assertTrue(evidence["verified"])
            self.assertGreaterEqual(evidence["stable_frames"], 3)
            corrupted = dict(service._latest)
            corrupted["positions"] = list(corrupted["positions"])
            index = next(i for i in range(6) if evidence["mask"] & (1 << i))
            corrupted["positions"][index] += 9
            with self.assertRaises(ServiceError): service._stop_position_evidence(corrupted)
        finally:
            if service.failure is not None:
                with self.assertRaises(ServiceError): service.close()
            else: service.close()

    def test_legacy_home_op_is_rejected_without_starting_home(self):
        transport = NativeTransport(self.binary)
        transport.open()
        try:
            transport.request("hello")
            from arm_absolute_client.protocol import BoardRejected
            with self.assertRaises(BoardRejected):
                transport.request("home", confirm=True, workspace_clear=True, physical_stop_ready=True)
            self.assertNotIn("home_feedback", transport.ops)
        finally: transport.close()

    def test_actual_failed_stop_retains_failure_status_and_reference(self):
        transport = NativeTransport(self.binary)
        transport.open()
        try:
            transport.request("hello")
            transport.request("begin", confirm=True, workspace_clear=True,
                              physical_stop_ready=True, full_range=True)
            # begin may be pending its existing three-frame hold verification;
            # it does not promise an immediately acquired lease in the ACK.
            for _ in range(6): state = transport.request("status")
            self.assertTrue(state["lease"])
            transport.request("press", axis="base", direction=1, speed=40, acceleration=2)
            status = transport.request("release")
            reference = status["stop_evidence"]["reference_goal"]
            positions = list(status["positions"])
            positions[0] = reference[0]+12
            raw = transport.line({"_sim": {"positions": positions, "samples": 60, "step_ms": 50}})
            status = decode_reply(raw.encode("utf-8"), transport.seq)
            self.assertTrue(status["fault_active"])
            self.assertEqual(status["reason"], "stop_unverified")
            self.assertFalse(status["stop_evidence"]["verified"])
            self.assertEqual(status["stop_evidence"]["reference_goal"], reference)
            self.assertEqual(status["stop_evidence"]["residual_ticks"][0], 12)
        finally: transport.close()


if __name__ == "__main__": unittest.main(verbosity=2)
