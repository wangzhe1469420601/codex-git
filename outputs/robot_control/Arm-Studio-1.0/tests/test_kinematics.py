"""Numerical model tests. These do not claim real tool calibration."""
import json
import math
from pathlib import Path
import unittest
from backend.kinematics import Geometry, cartesian_plan, validate_angles, to_ticks, from_ticks, segment_distance

ROOT = Path(__file__).resolve().parents[1]


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.model = Geometry.from_profile(json.loads((ROOT/'profiles/example-geometry.json').read_text(encoding='utf-8')))
        self.current = validate_angles((0,25,65,90,150))

    def test_forward_inverse_roundtrip_across_multiple_poses(self):
        for values in [(0,25,65,90,150), (20,20,80,70,150), (-30,35,50,90,160)]:
            pose=validate_angles(values)
            xyz,pitch=self.model.forward(pose)
            solved=self.model.inverse(xyz,pitch,pose)
            self.assertLess(math.dist(self.model.forward(solved)[0],xyz), 1.5)
            self.assertLess(max(abs(a-b) for a,b in zip(solved,pose)), 0.1)

    def test_50mm_rectangle_plans_whole_route(self):
        x,y,z=self.model.forward(self.current)[0]
        path=[[x,y,z],[x-50,y,z],[x-50,y+50,z],[x,y+50,z],[x,y,z]]
        plan=cartesian_plan(self.model,self.current,path,90)
        self.assertEqual(len(plan['samples']),101)
        self.assertAlmostEqual(plan['length_mm'],200)
        self.assertLess(plan['max_quantization_error_mm'],1.5)
        self.assertFalse(plan['collision_checked'])
        self.assertEqual(plan['samples'][-1][4],self.current[4])

    def test_invalid_depth_targets_and_nonfinite_values_fail(self):
        for xyz in [[1000,0,100],[1,1,100],[200,0,-50],[float('nan'),0,100]]:
            with self.assertRaises(ValueError):
                self.model.inverse(xyz,90,self.current)

    def test_missing_tool_never_uses_example_geometry(self):
        profile=json.loads((ROOT/'profiles/robot.json').read_text(encoding='utf-8'))
        with self.assertRaises(ValueError):
            Geometry.from_profile(profile)

    def test_bounds_and_encoder_conventions(self):
        self.assertEqual(to_ticks(0,0),2048)
        self.assertEqual(to_ticks(1,0),2048)
        self.assertEqual(to_ticks(2,90),2048)
        self.assertEqual(from_ticks(0,2038),10*360/4096)
        for axis,angle in [(0,200),(1,91),(2,-46),(3,360)]:
            with self.assertRaises(ValueError):
                to_ticks(axis,angle)
        with self.assertRaises(ValueError):
            to_ticks(0,True)

    def test_segment_distance_checks_segment_not_infinite_line(self):
        self.assertEqual(segment_distance([2,0,0],[0,0,0],[1,0,0]),1)

    def test_invalid_last_point_does_not_return_partial_plan(self):
        xyz,pitch=self.model.forward(self.current)
        with self.assertRaises(ValueError):
            cartesian_plan(self.model,self.current,[xyz,[999,999,999]],pitch)


if __name__ == '__main__':
    unittest.main()
