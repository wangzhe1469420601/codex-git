import threading
from http.client import HTTPConnection
import unittest
from arm2 import Arm
from arm2.control import Simulator
from arm2.service import ControlServer


class TestStop(unittest.TestCase):
    def test_stale_session(self):
        with ControlServer(0,Simulator()) as server:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            a,b = Arm(server.server_port),Arm(server.server_port)
            try:
                a.jog(1)
                b.stop()
                with self.assertRaisesRegex(ValueError, "stale"):
                    a.jog(2)
                self.assertEqual(b.status()["mode"], "idle")
                b.stop()
                b.stop()
                with self.assertRaisesRegex(ValueError, "stale"):
                    b.jog(1)
                b.rearm()
                self.assertEqual(b.jog(1)["event"], "accepted")
            finally:
                a.conn.close()
                b.conn.close()
                server.shutdown()


class FakeManualController:
    manual_control = True

    def __init__(self):
        self.calls = []

    def command(self, request):
        self.calls.append(request)
        return {"event": "accepted", "state": {"mode": "manual", "epoch": None}}

    def step(self):
        pass


class TestManualEpoch(unittest.TestCase):
    def test_same_origin_loopback_aliases_only(self):
        with ControlServer(0, FakeManualController()) as server:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            port = server.server_port
            try:
                for host, origin, expected in (
                    ("127.0.0.1", "127.0.0.1", 200), ("localhost", "localhost", 200),
                    ("localhost", "example.com", 403), ("example.com", "example.com", 403),
                    ("127.0.0.1", "localhost", 403),
                ):
                    conn = HTTPConnection("127.0.0.1", port, timeout=2)
                    try:
                        conn.request("POST", "/cmd", '{"cmd":"status_fast"}', {
                            "Content-Type": "application/json", "Host": f"{host}:{port}",
                            "Origin": f"http://{origin}:{port}"})
                        response = conn.getresponse()
                        response.read()
                        self.assertEqual(response.status, expected)
                    finally:
                        conn.close()
            finally:
                server.shutdown()

    def test_jog_response_keeps_epoch_for_hold_repeat(self):
        controller = FakeManualController()
        with ControlServer(0, controller) as server:
            first = server.dispatch({"cmd": "jog", "owner": "ui", "epoch": server.epoch,
                                      "v": [2, 0, 0, 0]})
            self.assertEqual(first["state"]["epoch"], server.epoch)
            second = server.dispatch({"cmd": "jog", "owner": "ui", "epoch": first["state"]["epoch"],
                                       "v": [2, 0, 0, 0]})
            self.assertEqual(second["state"]["epoch"], server.epoch)
            self.assertEqual(len(controller.calls), 2)

    def test_release_rotates_epoch_and_returns_new_value(self):
        controller = FakeManualController()
        with ControlServer(0, controller) as server:
            old = server.epoch
            result = server.dispatch({"cmd": "release", "owner": "ui", "epoch": old})
            self.assertNotEqual(server.epoch, old)
            self.assertEqual(result["state"]["epoch"], server.epoch)

