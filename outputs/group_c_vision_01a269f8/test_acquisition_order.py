import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from acquisition_order import (CONTRACT, ROOT, Reviewer, optimize, parse_source,
                               route_score, write, apply_b_conflicts)


class Order(unittest.TestCase):
    def test_role_blocks_and_improvement(self):
        fit, held = ["a", "b", "c"], ["d", "e"]
        q = {name: np.array([x, 0., 0., 0.]) for name, x in
             zip(fit+held, [0., 9., 3., 12., 6.])}
        result = optimize(fit, held, q)
        self.assertEqual(set(result[:3]), set(fit))
        self.assertEqual(set(result[3:]), set(held))
        self.assertLessEqual(route_score(result, q), route_score(fit+held, q))
        self.assertEqual(result, optimize(fit, held, q))

    def test_source_identity_and_spares(self):
        path = Path(__file__).with_name("layout-r3-delivery.json")
        source, layout, roles, q = parse_source(path)
        self.assertEqual(len(q), 26)
        self.assertEqual([len(v) for v in roles.values()], [15, 5, 4, 2])
        self.assertIsNone(CONTRACT["T_base_cam_calibrated"])
        self.assertEqual(CONTRACT["translation_unit"], "mm")

    def test_nominal_limit_failure_is_reported(self):
        _, layout, _, _ = parse_source(Path(__file__).with_name("layout-r3-delivery.json"))
        q = {"a": np.zeros(4), "b": np.array([1000., 0., 0., 0.])}
        r = Reviewer(layout, q, np.eye(3), None, 1000.)
        result = r.edge("a", "b")
        self.assertEqual(result["certificate"], "flag")
        self.assertIn("joint_limit", result["certificate_reason"])
        self.assertTrue(result["sample_errors"])
        self.assertEqual(result["samples"], 2)
        self.assertEqual(result["actual_collision"], "unknown")

    def test_outputs_are_review_rows_not_targets(self):
        data = dict(after=dict(order=["001"], edges=[]),
                    roles={"拟合": ["001"], "备拟合": ["019"], "备留出": ["030"]},
                    source_conflicts=["001"],
                    contract=CONTRACT, command_payloads_generated=False)
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as folder:
            path = Path(folder)/"review.json"
            write(data, path)
            loaded = json.loads(path.read_text(encoding="utf8"))
            self.assertFalse(loaded["command_payloads_generated"])
            header = path.with_suffix(".csv").read_text(encoding="utf8").splitlines()[0]
            self.assertNotIn("ticks", header)
            self.assertNotIn("q_deg", header)
            self.assertNotIn("speed", header)
            self.assertIn("B_CONFLICT", path.with_suffix(".csv").read_text(encoding="utf8"))
            with self.assertRaises(FileExistsError):
                write(data, path)

    def test_b_conflicts_mark_adjacent_segments(self):
        edges = [dict(start="008", end="001"), dict(start="001", end="004"),
                 dict(start="004", end="014")]
        result = dict(roles={"fit": ["008", "001", "004", "014"]},
                      before=dict(edges=[]), after=dict(edges=edges), substitutes=[])
        apply_b_conflicts(result, ["001"])
        self.assertEqual(len(result["b_conflict_affected_segments"]), 2)
        self.assertNotIn("b_conflict_ids", edges[2])
        self.assertIn("requires_B", result["status"])


if __name__ == "__main__":
    unittest.main()
