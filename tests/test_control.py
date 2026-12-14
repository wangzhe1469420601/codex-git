import unittest
from arm2.control import Simulator, HOME
from arm2.kinematics import fk


class TestControl(unittest.TestCase):
    def setUp(self):
        self.s = Simulator()

    def send(self, cmd, id="1", owner="a", **kw):
        return self.s.command(dict(cmd=cmd,id=id,owner=owner,**kw))

    def run_steps(self,n=300):
        for _ in range(n):
            self.s.step()
        self.assertIsNone(self.s.fault)

    def test_owner_and_expiry(self):
        self.send("jog",v=[1,2,3,4])
        with self.assertRaises(ValueError):
            self.send("jog","2","b",v=[0]*4)
        self.s.deadline = 0
        self.s.step()
        self.assertEqual(self.s.results["1"]["event"],"expired")

    def test_jog_release(self):
        self.send("jog",v=[3,3,0,0])
        self.run_steps(10)
        self.send("jog","2",v=[0,3,0,0])
        self.run_steps(5)
        q = self.s.q.copy()
        self.run_steps(10)
        self.assertEqual(self.s.q[0],q[0])
        self.assertGreater(self.s.q[1],q[1])
        self.send("stop","3","b")
        self.assertIsNone(self.s.active)

    def test_line(self):
        pose = fk(self.s.q)
        pose[0] += 3
        self.send("movel",pose=pose[:3])
        self.run_steps()
        for a,b in zip(fk(self.s.q),pose):
            self.assertAlmostEqual(a,b)

    def test_home(self):
        self.send("movej",q=[1,2,3,44])
        self.run_steps()
        self.send("home","2")
        self.run_steps()
        self.assertEqual(self.s.ticks,HOME)

    def test_invalid(self):
        for tick in (1, None, True, 3151):
            with self.assertRaises(ValueError):
                self.send("grip",tick=tick)
        self.assertFalse(self.s.active)

