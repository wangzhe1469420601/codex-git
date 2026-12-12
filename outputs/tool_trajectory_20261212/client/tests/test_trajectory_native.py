"""Production SerialTransport/encoder/decoder against real native firmware JSON.

Only the serial device is replaced with subprocess pipes. Servo feedback is an
explicit ideal plant; UART timing advances the board clock in 20 ms ticks.
"""
import json
import math
from pathlib import Path
import queue
import shutil
import subprocess
import tempfile
import threading
import unittest

from test_feedback_client import Clock
from test_trajectory_service import START, points
from arm_absolute_client.transport import SerialTransport
from arm_absolute_client.protocol import ProtocolError
from control.service import UnifiedControlService, ServiceError

ROOT = Path(__file__).resolve().parents[1]


class NativeSerial:
    def __init__(self, binary, clock, *, initial=START, **kwargs):
        self.binary, self.clock = binary, clock
        self.buffer = bytearray()
        self.lines = queue.Queue()
        self.commands, self.metrics = [], []
        self.last_clock, self.previous_reply_bytes = clock(), 0
        self.mutate = None
        self.closed = False
        self.track_goals = True
        self.initial = list(initial)

    def open(self):
        self.process = subprocess.Popen([str(self.binary)], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        def read_lines():
            for line in self.process.stdout:
                self.lines.put(line)
            self.lines.put(None)
        self.reader = threading.Thread(target=read_lines, daemon=True)
        self.reader.start()
        self.simulate(positions=self.initial, goals=self.initial, track_goals=True, samples=6, step_ms=20)

    def exchange(self, data):
        self.process.stdin.write(data)
        self.process.stdin.flush()
        try:
            line = self.lines.get(timeout=3)
        except queue.Empty as error:
            raise TimeoutError("Native subprocess reply timed out") from error
        if line is None:
            raise ConnectionError("Native subprocess closed")
        return line

    def simulate(self, **fields):
        return json.loads(self.exchange((json.dumps({"_sim":fields})+"\n").encode()))

    def write(self, data):
        command = json.loads(data)
        self.commands.append(command)
        # Account for previous response and this command at 115200 8N1. The
        # board scheduler continues during UART transfer in this explicit model.
        elapsed_ms = (self.clock()-self.last_clock)*1000
        elapsed_ms += (self.previous_reply_bytes+len(data))*10000/115200
        ticks = max(1, math.ceil(elapsed_ms/20))
        self.simulate(track_goals=self.track_goals, samples=ticks, step_ms=20)
        self.last_clock = self.clock()
        raw = self.exchange(data)
        envelope = json.loads(raw)
        self.previous_reply_bytes = len(raw)
        self.metrics.append({"op":command["op"], "command_bytes":len(data),
                             "reply_bytes":len(raw), "compact":"status_delta" in envelope})
        if self.mutate is not None:
            envelope = self.mutate(command, envelope)
            raw = (json.dumps(envelope,separators=(",", ":"))+"\n").encode()
        self.buffer.extend(raw)
        return len(data)

    def read(self, count):
        data = bytes(self.buffer[:count])
        del self.buffer[:count]
        return data

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.process.stdin.close()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=3)
            raise
        finally:
            self.reader.join(timeout=1)
            self.process.stdout.close()
            self.process.stderr.close()


class NativeTrajectoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="trajectory-native-", dir=ROOT)
        cls.binary = Path(cls.temp.name)/"protocol_cli.exe"
        firmware = ROOT.parent/"firmware"
        arduino = Path("D:/arms/outputs/home_compensation_20261210_dev9/firmware/.pio/libdeps/roarm_original/ArduinoJson/src")
        subprocess.run([shutil.which("g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2",
                        f"-I{firmware/'include'}", f"-I{arduino}",
                        str(firmware/"native/protocol_cli.cpp"), "-o", str(cls.binary)],
                       check=True, capture_output=True, text=True, timeout=90)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def connected(self, *, initial=START):
        clock = Clock()
        device = NativeSerial(self.binary, clock, initial=initial)
        transport = SerialTransport("OFFLINE-NATIVE", serial_factory=lambda **kw:device)
        svc = UnifiedControlService(transport, start_heartbeat=False, clock=clock,
                                    sleeper=clock.sleep, motion_timeout_s=25)
        self.addCleanup(self.cleanup, svc)
        svc.open()
        svc.begin(workspace_clear=True, physical_stop_ready=True)
        return svc, device

    @staticmethod
    def cleanup(svc):
        try:
            svc.close()
        except ServiceError:
            pass

    def test_actual_production_transport_rolling_path_and_uart_size(self):
        svc, device = self.connected()
        result = svc.follow_trajectory(points(80), start_ticks=START)
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["points_sent"], 80)
        self.assertEqual(result["positions_ticks"], list(points(80))[-1]["targets_ticks"])
        self.assertTrue(any(item["compact"] for item in device.metrics))
        self.assertTrue(all(item["command_bytes"] <= 1024 for item in device.metrics))
        self.assertTrue(all(command.get("session_id") for command in device.commands if command["op"].startswith("trajectory_")))
        self.assertNotIn("move_pose", [c["op"] for c in device.commands])
        measured = {"max_command_bytes":max(x["command_bytes"] for x in device.metrics),
                    "max_compact_reply_bytes":max(x["reply_bytes"] for x in device.metrics if x["compact"]),
                    "max_full_reply_bytes":max(x["reply_bytes"] for x in device.metrics if not x["compact"]),
                    "points":80, "serial_baud_model":115200, "hardware_access":False}
        (ROOT/"native-trajectory-metrics.json").write_text(json.dumps(measured, indent=2)+"\n", encoding="utf-8")

    def test_asymmetric_measured_start_only_future_shoulders_are_complementary(self):
        initial = [2138,2059,2029,2195,2663,2510]
        svc, device = self.connected(initial=initial)
        self.assertIsNone(svc._latest["trajectory"])
        target = initial.copy()
        target[2] = 4096-target[1]
        result = svc.follow_trajectory([{"t_ms":700,"targets_ticks":target}],
                                       start_ticks=initial, speed_ticks_s=12)
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["trajectory"]["initial_targets"], initial)
        self.assertEqual(result["positions_ticks"], target)
        begin = next(c for c in device.commands if c["op"] == "trajectory_begin")
        self.assertEqual(begin["start_ticks"], initial)

    def test_next_trajectory_retains_monotonic_id_after_other_motion(self):
        svc, device = self.connected()
        target = START.copy()
        target[0] += 1
        first = svc.follow_trajectory([{"t_ms":1000,"targets_ticks":target}], start_ticks=START)
        svc.move_pose(target)
        self.assertIsNone(svc._latest["trajectory"])
        following = target.copy()
        following[0] += 1
        result = svc.follow_trajectory([{"t_ms":1000,"targets_ticks":following}], start_ticks=target)
        self.assertEqual(result["status"], "completed")
        self.assertGreater(result["trajectory_id"], first["trajectory_id"])

    def test_tampered_live_buffer_rejected_by_actual_decoder_then_release(self):
        svc, device = self.connected()
        def mutate(command, envelope):
            if command["op"] == "trajectory_append" and "status_delta" in envelope:
                envelope["status_delta"]["trajectory"]["queued"] = 33
            return envelope
        device.mutate = mutate
        with self.assertRaisesRegex(ServiceError, "protocol_error"):
            svc.follow_trajectory(points(20), start_ticks=START)
        self.assertEqual(sum(c["op"] == "release" for c in device.commands), 1)

    def test_cancel_uses_existing_release_and_retains_torque(self):
        svc, device = self.connected()
        def cancelled():
            return any(c["op"] == "trajectory_append" for c in device.commands)
        result = svc.follow_trajectory(points(100), start_ticks=START, cancelled=cancelled)
        self.assertEqual(result["status"], "interrupted")
        self.assertTrue(result["feedback"]["torque_on"])
        self.assertTrue(result["feedback"]["lease"])
        self.assertEqual(result["feedback"]["trajectory"]["state"], "stopped")
        self.assertEqual(sum(c["op"] == "release" for c in device.commands), 1)

    def test_actual_tracking_error_preserves_fault_and_stops(self):
        svc, device = self.connected()
        device.track_goals = False
        def long_path():
            for i in range(1,41):
                target = START.copy()
                target[0] += i*4
                yield {"t_ms":i*100, "targets_ticks":target}
        with self.assertRaisesRegex(ServiceError, "trajectory_tracking_error"):
            svc.follow_trajectory(long_path(), start_ticks=START)
        self.assertTrue(svc._latest["fault_active"])
        self.assertTrue(svc._latest["torque_on"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
