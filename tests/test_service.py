import threading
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

