import io
import json
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import MagicMock, patch

from arm2 import Arm, cli


class FakeArm:
    def __init__(self, port):
        self.port = port
        self.calls = []
        self.now = 0.
        self.delay = .025

    def status(self):
        self.calls.append(("status",))
        return {"epoch": "e", "q": [0, 0, 0, 0], "pose": [1, 2, 3, 4]}

    def sleep(self, seconds):
        self.now += seconds

    def call(self, cmd, **fields):
        self.calls.append((cmd, fields, self.now))
        self.now += self.delay
        return {"event": "accepted", "state": {"epoch": "e"}}


class TestCli(unittest.TestCase):
    def test_explicit_rearm_after_automatic_release(self):
        arm = Arm()
        arm.epoch = "old"
        idle = dict(mode="manual", fault=None, epoch="new", verified=True,
                    lease=True, feedback_valid=True, owner=None, active=False)
        with patch.object(arm, "status", return_value=idle):
            self.assertEqual(arm.rearm()["event"], "armed")
            self.assertEqual(arm.epoch, "new")
            idle["owner"] = "other"
            with self.assertRaisesRegex(ValueError, "not_idle"):
                arm.rearm()

    def test_standby_only_when_requested(self):
        with patch.object(sys, "argv", ["arm", "serve", "--backend", "manual",
                                       "--manual", "COM7", "--standby"]), \
             patch("arm2.service.serve") as serve:
            cli.main()
        self.assertTrue(serve.call_args.kwargs["standby"])

    def test_serve_accepts_port_after_subcommand(self):
        with patch.object(cli, "Arm"), \
             patch.object(cli, "time"), \
             patch.object(sys, "argv", ["arm", "serve", "--backend", "observe", "--observe", "COM7", "--port", "18765"]), \
             patch("arm2.service.serve") as serve:
            cli.main()
        serve.assert_called_once_with(
            port=18765, observe="COM7", manual=None, unified=False,
            confirm=False, workspace_clear=False, physical_stop_ready=False,
            full_range=False,
        )

    def test_manual_backend_passes_explicit_confirmations(self):
        with patch.object(cli, "Arm"), \
             patch.object(cli, "time"), \
             patch.object(sys, "argv", [
                 "arm", "serve", "--backend", "manual", "--manual", "COM7",
                 "--confirm", "--workspace-clear", "--physical-stop-ready",
                 "--full-range",
             ]), \
             patch("arm2.service.serve") as serve:
            cli.main()
        serve.assert_called_once_with(
            port=8765, observe=None, manual="COM7", unified=True,
            confirm=True, workspace_clear=True, physical_stop_ready=True,
            full_range=True,
        )

    def test_duration_jog_counts_round_trip_and_releases(self):
        fake = FakeArm(8765)
        output = io.StringIO()
        with patch.object(cli, "Arm", return_value=fake), \
             patch.object(cli.time, "sleep", side_effect=fake.sleep), \
             patch.object(cli.time, "monotonic", side_effect=lambda: fake.now), \
             patch.object(sys, "argv", ["arm", "jog", "1", "0", "0", "0", "--duration", "0.11"]), \
             redirect_stdout(output):
            cli.main()
        self.assertEqual([x[0] for x in fake.calls], ["status", "jog", "jog", "jog", "release"])
        for call, expected in zip(fake.calls[1:], (0, .04, .08, .11)):
            self.assertAlmostEqual(call[2], expected)
            self.assertEqual(call[1]["epoch"], "e")
        self.assertIn('"sent": 3', output.getvalue())
        self.assertEqual(json.loads(output.getvalue())["duration_s"], .11)

    def test_interrupt_releases_on_independent_connection(self):
        with patch("arm2.HTTPConnection") as create:
            primary, secondary = MagicMock(), MagicMock()
            primary.port = 8765
            create.side_effect = [primary, secondary]
            primary.getresponse.return_value.read.side_effect = [
                b'{"ok":true,"state":{"epoch":"e"}}', KeyboardInterrupt()
            ]
            secondary.getresponse.return_value.read.return_value = b'{"ok":true}'
            with self.assertRaises(KeyboardInterrupt):
                cli._hold(Arm(), "jog", {"v": [1, 0, 0, 0]}, 1., .04)
            primary.close.assert_called_once()
            request = json.loads(secondary.request.call_args.args[2])
            self.assertEqual((request["cmd"], request["epoch"]), ("release", "e"))

    def test_tcp_duration_cannot_adopt_replacement_epoch(self):
        fake = FakeArm(8765)
        with patch.object(cli, "Arm", return_value=fake), \
             patch.object(fake, "call", side_effect=[
                 {"state": {"epoch": "e"}}, {"state": {"epoch": "other"}}, {}
             ]) as call, \
             patch.object(cli.time, "sleep", side_effect=fake.sleep), \
             patch.object(cli.time, "monotonic", side_effect=lambda: fake.now), \
             patch.object(sys, "argv", ["arm", "jog-tcp", "-12", "0", "0", "--duration", "1"]), \
             redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit):
            cli.main()
        self.assertIn("stale_control", err.getvalue())
        self.assertEqual([c.args[0] for c in call.call_args_list], ["tcp", "tcp", "release"])
        self.assertTrue(all(c.kwargs["epoch"] == "e" for c in call.call_args_list))
        self.assertEqual(call.call_args_list[0].kwargs["frame"], "B")

    def test_request_error_still_releases_without_retry(self):
        fake = FakeArm(8765)
        with patch.object(cli, "Arm", return_value=fake), \
             patch.object(fake, "call", side_effect=[TimeoutError("request_timeout"), {}]) as call, \
             patch.object(sys, "argv", ["arm", "jog", "1", "0", "0", "0", "--duration", "1"]), \
             redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit):
            cli.main()
        self.assertEqual([c.args[0] for c in call.call_args_list], ["jog", "release"])
        self.assertIn("request_timeout", err.getvalue())

    def test_invalid_duration_and_interval_never_send_motion(self):
        for args in (["--duration", "nan"], ["--duration", "-1"],
                     ["--duration", ".1", "--interval", ".11"]):
            fake = FakeArm(8765)
            with patch.object(cli, "Arm", return_value=fake), \
                 patch.object(sys, "argv", ["arm", "jog-tcp", "1", "0", "0", *args]), \
                 redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                cli.main()
            self.assertFalse(fake.calls)

    def test_single_tcp_uses_shared_backend_command(self):
        fake = FakeArm(8765)
        output = io.StringIO()
        with patch.object(cli, "Arm", return_value=fake), \
             patch.object(sys, "argv", ["arm", "jog-tcp", "1", "2", "3", "--frame", "G"]), \
             redirect_stdout(output):
            cli.main()
        self.assertEqual(fake.calls[0][0], "tcp")
        self.assertEqual(fake.calls[0][1], {"v": [1.0, 2.0, 3.0], "frame": "G"})

    def test_arm_tracks_epoch_returned_by_control_response(self):
        class Response:
            def __init__(self, payload):
                self.payload = payload

            def read(self):
                return json.dumps(self.payload).encode()

        class Connection:
            def __init__(self, host, port, timeout):
                self.port = port
                self.requests = []
                self.responses = [
                    {"ok": True, "state": {"epoch": "e1", "mode": "manual"}},
                    {"ok": True, "state": {"epoch": "e2", "mode": "manual"}},
                    {"ok": True, "state": {"epoch": "e3", "mode": "manual"}},
                ]

            def request(self, method, path, body, headers):
                self.requests.append(json.loads(body))

            def getresponse(self):
                return Response(self.responses.pop(0))

            def close(self):
                pass

        with patch("arm2.HTTPConnection", Connection):
            arm = Arm()
            arm.jog(1, 0, 0, 0)
            arm.jog(1, 0, 0, 0)
            self.assertEqual(arm.conn.requests[0]["cmd"], "status")
            self.assertEqual(arm.conn.requests[1]["epoch"], "e1")
            self.assertEqual(arm.conn.requests[2]["epoch"], "e2")

    def test_stop_and_status_cannot_rearm_and_rearm_has_separate_timeout(self):
        with patch("arm2.HTTPConnection") as conn:
            arm = Arm()
            endpoint = conn.return_value
            endpoint.port = 8765
            endpoint.getresponse.return_value.read.side_effect = [
                json.dumps(dict(ok=True, state={"epoch": e, "mode": m, "fault": None})).encode()
                for e, m in (("e1", "stopping"), ("e2", "ready"),
                             ("e2", "ready"), ("e3", "manual"))
            ]
            arm.stop()
            arm.status()
            with self.assertRaisesRegex(ValueError, "stale_control"):
                arm.jog(1)
            arm.rearm()
            self.assertEqual(arm.epoch, "e3")
            self.assertGreater(conn.call_args.kwargs["timeout"], 6)
            payloads = [json.loads(c.args[2]) for c in endpoint.request.call_args_list]
            self.assertEqual([p["cmd"] for p in payloads], ["stop", "status", "status", "rearm"])
            self.assertEqual(payloads[-1]["epoch"], "e2")


if __name__ == "__main__":
    unittest.main()
