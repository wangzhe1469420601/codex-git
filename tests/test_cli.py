import io
import sys
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from arm2 import cli


class FakeArm:
    def __init__(self, port):
        self.port = port
        self.calls = []

    def status(self):
        self.calls.append(("status",))
        return {"epoch": "e", "q": [0, 0, 0, 0], "pose": [1, 2, 3, 4]}

    def jog(self, *v):
        self.calls.append(("jog", v))
        return {"event": "accepted"}

    def stop(self):
        self.calls.append(("stop",))
        return {"event": "stopped"}

    def call(self, cmd, **fields):
        self.calls.append((cmd, fields))
        return {"event": "accepted"}


class TestCli(unittest.TestCase):
    def test_serve_accepts_port_after_subcommand(self):
        with patch.object(cli, "Arm"), \
             patch.object(cli, "time"), \
             patch.object(sys, "argv", ["arm", "serve", "--backend", "sim", "--port", "18765"]), \
             patch("arm2.service.serve") as serve:
            cli.main()
        serve.assert_called_once_with(
            port=18765, native=False, observe=None, manual=None, unified=False,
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
            port=8765, native=False, observe=None, manual="COM7", unified=True,
            confirm=True, workspace_clear=True, physical_stop_ready=True,
            full_range=True,
        )

    def test_duration_jog_renews_and_stops(self):
        fake = FakeArm(8765)
        output = io.StringIO()
        with patch.object(cli, "Arm", return_value=fake), \
             patch.object(cli.time, "sleep", return_value=None), \
             patch.object(cli.time, "monotonic", side_effect=[0, 0, 0.1, 0.2, 0.3, 0.4]), \
             patch.object(sys, "argv", ["arm", "jog", "1", "0", "0", "0", "--duration", "0.25"]), \
             redirect_stdout(output):
            cli.main()
        self.assertEqual([x[0] for x in fake.calls], ["jog", "jog", "jog", "stop"])
        self.assertIn('"sent": 3', output.getvalue())

    def test_single_tcp_uses_shared_backend_command(self):
        fake = FakeArm(8765)
        output = io.StringIO()
        with patch.object(cli, "Arm", return_value=fake), \
             patch.object(sys, "argv", ["arm", "jog-tcp", "1", "2", "3", "--frame", "G"]), \
             redirect_stdout(output):
            cli.main()
        self.assertEqual(fake.calls[0][0], "tcp")
        self.assertEqual(fake.calls[0][1], {"v": [1.0, 2.0, 3.0], "frame": "G"})


if __name__ == "__main__":
    unittest.main()
