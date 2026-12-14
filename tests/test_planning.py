import unittest
from arm2.control import HOME
from arm2.kinematics import from_ticks, fk
from arm2.planning import plan


class TestPlanning(unittest.TestCase):
    def test_nonideal_home(self):
        initial = [2041,2067,2038,2072,2558,2510]
        q = from_ticks(initial)
        q[0] += 4
        line = plan(initial, "movej", dict(q=q), drive=HOME)
        prev = initial
        for i,p in enumerate(line, 1):
            self.assertEqual((i, 80*i), (p["point_seq"],p["t_ms"]))
            self.assertEqual(p["targets"][1:], initial[1:])
            self.assertLessEqual(max(abs(a-b) for a,b in zip(prev,p["targets"])), 3)
            prev = p["targets"]
        self.assertNotEqual(prev, initial)
        with self.assertRaisesRegex(ValueError,"drive_pair"):
            plan(initial,"movej",dict(q=q),drive=initial)

    def test_margin_and_unreachable(self):
        with self.assertRaisesRegex(ValueError,"drive_limit"):
            plan(HOME,"movej",dict(q=[1,0,0,45]),drive=[17,*HOME[1:]])
        with self.assertRaisesRegex(ValueError,"target_limit"):
            plan(HOME,"movej",dict(q=[179,0,0,45]))
        with self.assertRaisesRegex(ValueError,"unreachable"):
            plan(HOME,"movel",dict(pose=[900,0,0]))

    def test_pitch_modes(self):
        pose = fk(from_ticks(HOME))
        pose[0] += 4
        for mode in ("hold","free","target"):
            goal = pose if mode=="target" else pose[:3]
            line = plan(HOME,"movel",dict(pose=goal,pitch=mode))
            pos = fk(from_ticks(line[-1]["targets"]))
            self.assertAlmostEqual(pos[0], pose[0], delta=.6)
            self.assertAlmostEqual(pos[3], pose[3], delta=.15)

