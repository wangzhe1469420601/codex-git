import unittest
from pathlib import Path
from arm2.native import NativeController
from arm2.control import HOME


@unittest.skipUnless(Path("firmware/dev50test.exe").is_file(), "build native harness")
class TestController(unittest.TestCase):
    def setUp(self):
        self.c = NativeController()
        self.addCleanup(self.c.close)

    def send(self, key, cmd, owner="a", **data):
        return self.c.command(dict(id=key, cmd=cmd, owner=owner, **data))

    def spin(self, n):
        for _ in range(n):
            self.c.step()

    def finish(self, key, event="completed"):
        for _ in range(1200):
            self.c.step()
            if self.c.mode == "idle":
                break
        self.assertEqual(self.c.mode, "idle", self.c.state())
        self.assertEqual(self.c.results[key]["event"], event, self.c.results[key])

    def test_sequence_with_refill(self):
        before = self.c.state()["outputs"]
        self.send("1","movej",q=[8,0,0,45])
        self.finish("1")
        state = self.c.state()
        self.assertGreater(state["outputs"], before)
        self.assertLess(self.c.results["1"]["first_sent_ms"], self.c.results["1"]["first_output_ms"])
        self.assertAlmostEqual(state["q"][0], 8, delta=.05)
        pose = state["pose"]
        pose[0] += 5
        self.send("2","movel",pose=pose[:3])
        self.finish("2")
        self.assertAlmostEqual(self.c.state()["pose"][0],pose[0],delta=.6)
        self.send("3","grip",tick=2480)
        self.finish("3")
        self.assertEqual(self.c.state()["ticks"][-1],2480)
        self.send("4","home")
        self.finish("4")
        self.assertEqual(self.c.state()["ticks"],HOME)

    def test_output_is_not_ack(self):
        before = self.c.state()["outputs"]
        self.send("1","jog",v=[2,0,0,0])
        self.spin(1)
        self.assertEqual(self.c.state()["outputs"],before)
        self.assertIsNotNone(self.c.results["1"]["first_sent_ms"])
        self.assertIsNone(self.c.results["1"]["first_output_ms"])
        self.spin(6)
        self.assertEqual(self.c.state()["outputs"],before+1)
        self.assertIsNotNone(self.c.results["1"]["first_output_ms"])

    def test_owner_timeout_reacquire(self):
        self.send("1","jog",v=[2,2,1,1])
        self.spin(9)
        with self.assertRaisesRegex(ValueError,"busy"):
            self.send("2","grip","other",tick=2500)
        self.assertNotEqual(self.c.state()["ticks"],HOME)
        self.send("3","stop","other")
        self.assertEqual(self.c.state()["board_state"],"stopping")
        self.finish("1","stopped")
        self.assertTrue(self.c.state()["verified"])
        self.send("4","tcp",frame="G",v=[0,0,10])
        self.finish("4","expired")
        self.assertTrue(self.c.state()["verified"])

    def test_preflight_fault(self):
        self.send("1","movel",pose=[900,0,0])
        self.finish("1","fault")
        self.assertEqual(self.c.state()["ticks"], HOME)
        self.assertIsNone(self.c.results["1"]["first_output_ms"])
        self.send("2","stop")
        self.spin(20)
        self.assertIsNone(self.c.fault)
        self.send("3","home")
        self.finish("3")

    def test_dropped_process(self):
        self.send("1","jog",v=[1,1,0,0])
        self.spin(2)
        self.c.proc.kill()
        self.c.proc.wait(timeout=1)
        self.c.step()
        self.assertEqual(self.c.state()["mode"],"disconnected")
        with self.assertRaises(ValueError):
            self.send("2","stop")

