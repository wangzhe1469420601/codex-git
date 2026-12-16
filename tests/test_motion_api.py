import json
import tempfile
import unittest
from pathlib import Path

from arm2.motion_api import TeachingStore, parse_natural_language, plan_cartesian
from arm2.kinematics import fk


class TestMotionApi(unittest.TestCase):
    def test_parse_base_relative(self):
        result = parse_natural_language("沿基座 Z 正方向抬高 30 毫米")
        self.assertEqual(result["actions"][0]["delta_mm"], [0.0, 0.0, 30.0])

    def test_parse_joint(self):
        result = parse_natural_language("肩部抬高 3 度")
        self.assertEqual(result["actions"][0], {"type": "joint_relative", "joint": "shoulder", "delta_deg": 3.0})

    def test_plan_keeps_pitch(self):
        q = [0.0, 10.0, -20.0, 10.0]
        target = [fk(q)[0] + 10, fk(q)[1], fk(q)[2] + 5]
        plan = plan_cartesian(q, target, 0.0, spacing_mm=4)
        self.assertGreater(len(plan.points_q), 1)
        self.assertAlmostEqual(sum(plan.points_q[-1][1:]), 0.0, places=6)

    def test_teaching_store_keeps_raw_state(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "teach.jsonl"
            state = {"ticks": [2047, 2068, 2038, 2069, 2559, 2510],
                     "q": [0, 10, -20, 10], "pose": [360, 0, 220, 0],
                     "mode": "ready"}
            item = TeachingStore(path).append("A", state)
            self.assertEqual(TeachingStore(path).load()[0]["raw_state"], state)
            self.assertEqual(item["position_b_mm"], [360.0, 0.0, 220.0])


if __name__ == "__main__":
    unittest.main()
