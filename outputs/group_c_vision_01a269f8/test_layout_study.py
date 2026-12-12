import unittest
import numpy as np

from layout_study import (ROOT, layouts, segment_distance, target_for, inverse,
                          link_segments, transform, load_cad_tool_model, default_config,
                          CadTcpModel, occlusion, image_check)


class Layout(unittest.TestCase):
    def test_frames(self):
        for layout in layouts():
            for key in ("T_G_tag", "T_B_cam"):
                T = layout[key]
                np.testing.assert_allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-14)
                self.assertAlmostEqual(np.linalg.det(T[:3, :3]), 1.)
            got = layout["T_G_tag"] @ [87.5, 62.5, 0, 1]
            np.testing.assert_allclose(got[:3], layout["board_center_G_mm"])

    def test_segment_distances(self):
        self.assertAlmostEqual(segment_distance([0,0,0], [2,0,0], [1,-1,0], [1,1,0]), 0)
        self.assertAlmostEqual(segment_distance([0,0,0], [2,0,0], [0,2,0], [2,2,0]), 2)
        self.assertAlmostEqual(segment_distance([0,0,0], [0,0,0], [0,0,3], [0,0,4]), 3)
        self.assertAlmostEqual(segment_distance([0,0,0], [1,0,0], [2,1,0], [2,2,0]), np.sqrt(2))

    def test_chain_and_four_dof(self):
        model = load_cad_tool_model(default_config())
        row = dict(xyz_mm=[76, -30, 310], angles_deg=[-10, 20])
        C_M, G = target_for(layouts()[0], row)
        np.testing.assert_allclose(layouts()[0]["T_B_cam"] @ C_M,
                                   G @ layouts()[0]["T_G_tag"], atol=1e-10)
        self.assertEqual(inverse(model, G)["status"], "reject")
        relaxed = inverse(model, G, full=False)
        self.assertEqual(relaxed["status"], "pass")
        corrected = np.array(model.forward_geometric(relaxed["q_deg"])["T_base_ee"])
        self.assertEqual(inverse(model, corrected)["status"], "pass")

    def test_joint_positions(self):
        model = load_cad_tool_model(default_config())
        cad = CadTcpModel.load()
        q = [10., 20., -10., 15.]
        G = np.array(model.forward_geometric(q)["T_base_ee"])
        links = link_segments(q, G, cad)
        self.assertLess(np.linalg.norm(links[1][2]-G[:3,3]), 2)
        np.testing.assert_allclose(links[0][2], links[1][1])

    def test_injected_occluder(self):
        model = load_cad_tool_model(default_config())
        cad = CadTcpModel.load()
        G = np.array(model.forward_geometric([0.]*4)["T_base_ee"])
        # Put board on the gripper axis so rays to corners must cross a proxy.
        M = transform(np.eye(3), G[:3,3]-[87.5, 62.5, 0])
        C = transform(np.eye(3), G[:3,3]-[0, 0, 200])
        check = occlusion([0.]*4, G, M, C, cad)
        self.assertGreater(check["35"]["count"], 0)
        self.assertGreaterEqual(check["35"]["count"], check["15"]["count"])


if __name__ == "__main__":
    unittest.main()
