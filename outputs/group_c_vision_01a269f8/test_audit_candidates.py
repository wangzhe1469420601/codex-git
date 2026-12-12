import sys
import unittest
from pathlib import Path

import cv2
import numpy as np
from audit_candidates import cad_check, candidates, pose, project, screen


class Audit(unittest.TestCase):
    def test_perspective(self):
        row = dict(id="test", role="fit", xyz_mm=[0, 0, 500],
                   angles_deg=[0, 0], prior_margin=0)
        K = np.array([[500., 0, 640], [0, 500, 360], [0, 0, 1]])
        R, t = pose(row)
        uv = project([[0, 0, 0], [175, 125, 0]], R, t, K, None)
        np.testing.assert_allclose(uv, [[552.5, 297.5], [727.5, 422.5]])
        self.assertEqual(screen(row, K, None)["image_status"], "usable")
        row["xyz_mm"] = [1000, 0, 500]
        self.assertEqual(screen(row, K, None)["image_status"], "replace")

    def test_missing_transforms(self):
        self.assertEqual(cad_check({}, None)["status"], "pending")
        with self.assertRaises(ValueError):
            cad_check({}, None, np.zeros((4, 4)), np.eye(4))

    def test_real_cad_adapter(self):
        root = Path(__file__).resolve().parents[2]
        sys.path.insert(0, str(root / "outputs/angle_control_20261211"))
        from app.cad_tool import load_cad_tool_model
        from app.model import default_config
        model = load_cad_tool_model(default_config())
        nominal = model.forward_geometric([0., 10., -20., 5.])
        row = dict(xyz_mm=[6, -20, 285], angles_deg=[0, 32])
        R, t = pose(row)
        C_M = np.eye(4)
        C_M[:3, :3], C_M[:3, 3] = R, t
        G_M = np.eye(4)
        G_M[:3, 3] = [.0, 20., 30.]
        B_G = np.array(nominal["T_base_ee"])
        X = B_G @ G_M @ np.linalg.inv(C_M)
        got = cad_check(row, model, X, G_M)
        self.assertEqual(got["status"], "nominal_endpoint_only")
        check = model.forward_geometric(got["joint_deltas_deg"])
        np.testing.assert_allclose(check["T_base_ee"], B_G, atol=1e-7)
        X[0, 3] += 2000
        self.assertEqual(cad_check(row, model, X, G_M)["status"], "rejected_under_assumptions")

    def test_plan_roles(self):
        root = Path(__file__).resolve().parents[2]
        rows = candidates(root / "vision/c_review/sampling.md")
        self.assertEqual(sum(r["role"] == "拟合" for r in rows), 15)
        self.assertEqual(sum(r["role"] == "留出" for r in rows), 5)
        self.assertTrue(all((int(r["id"]) % 5 == 0) == ("留出" in r["role"]) for r in rows))


if __name__ == "__main__":
    unittest.main()
