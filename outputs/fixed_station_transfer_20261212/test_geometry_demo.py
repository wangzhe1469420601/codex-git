"""Nominal route and clearance regressions for round two."""

import json
import unittest

from geometry_demo import ROOT, audit, load_model


class GeometryDemoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_model()

    def setUp(self):
        scene_path = ROOT / "design/round2-scene.example.json"
        self.scene = json.loads(scene_path.read_text(encoding="utf-8"))

    def test_nominal_two_way_path_and_open_departure(self):
        report = audit(self.model, self.scene)
        self.assertEqual(len(report["paths"]["A_to_B"]), 9)
        self.assertEqual(len(report["paths"]["B_to_A"]), 9)
        for paths in report["paths"].values():
            self.assertEqual(sum(leg["samples"] for leg in paths), 121)
            self.assertLess(max(leg["contact_error_max_mm"] for leg in paths), 1e-6)
        self.assertTrue(report["synthetic_clearance_positive"])
        self.assertFalse(report["physical_verified"])
        self.assertEqual(report["open_approach_height_mm"], 73)
        self.assertEqual(report["retry_lift_height_mm"], 10)

    def test_oversized_bottle_does_not_pass_open_jaw_budget(self):
        self.scene["max_diameter_in_jaw_sweep_mm"] = 70
        report = audit(self.model, self.scene)
        self.assertFalse(report["synthetic_clearance_positive"])
        self.assertLess(report["synthetic_clearance_mm"]["open_jaw_side"], 0)

    def test_overhead_and_corridor_obstructions_reject_synthetic_case(self):
        self.scene["corridor_obstacle_top_above_support_mm"] = 55
        self.scene["corridor_overhead_above_support_mm"] = 130
        report = audit(self.model, self.scene)
        self.assertFalse(report["synthetic_clearance_positive"])
        margins = report["synthetic_clearance_mm"]
        self.assertLess(margins["loaded_above_obstacles"], 0)
        self.assertLess(margins["loaded_below_overhead"], 0)
        self.assertLess(margins["empty_below_overhead"], 0)

    def test_contact_transform_preserves_nonzero_lateral_and_vertical_offsets(self):
        self.scene["tcp_to_bottle_contact_mm"] = [12, 5, 3]
        report = audit(self.model, self.scene)
        for legs in report["paths"].values():
            self.assertLess(max(leg["contact_error_max_mm"] for leg in legs), 1e-6)


if __name__ == "__main__":
    unittest.main()
