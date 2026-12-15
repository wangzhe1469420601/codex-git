import unittest

import numpy as np

from arm2.kinematics import T_BS, T_SG, fk, from_ticks, to_ticks


class TestMapping(unittest.TestCase):
    def test_cad_pivot_and_wrist_phase(self):
        ticks = [2048, 2048, 2048, 2048, 2560, 2514]
        origin_c = np.array([21.983438001, -38.359754821, 53.458969637])
        pivot_c = np.array([333.907754555, -39.139759641, 280.066531328])
        expected = np.eye(4)
        expected[:3, 3] = pivot_c + [42.6, 0, 0] - origin_c
        np.testing.assert_allclose(T_BS(from_ticks(ticks)) @ T_SG,
                                   expected, atol=1e-8, rtol=0)
        self.assertEqual(to_ticks([0]*4, 2514), ticks)

    def test_feedback_signs_and_gripper_invariance(self):
        ticks = [2047, 2049, 2060, 2049, 2048, 2514]
        q = from_ticks(ticks)
        self.assertEqual(q, [360/4096]*3 + [-45])
        self.assertEqual(fk(q), fk(from_ticks(ticks[:-1] + [3000])))

    def test_raw_wrist_range_roundtrip(self):
        for wrist in (700, 2048, 2559, 2560, 3396):
            ticks = [2048, 2048, 2048, 2048, wrist, 2514]
            self.assertEqual(to_ticks(from_ticks(ticks), 2514), ticks)

    def test_prior_cad_model_references(self):
        # Rounded values from the independent 2026-12-13 B-group model.
        cases = [
            ((2007, 2088, 2165), (335.904, .251, 189.040, 7.383)),
            ((2039, 2057, 2133), (347.575, .286, 188.014, 7.383)),
            ((2039, 2057, 2145), (346.615, .283, 182.117, 8.438)),
        ]
        for axes, expected in cases:
            q = from_ticks([2046, *axes, 2568, 2512])
            np.testing.assert_allclose(fk(q), expected, rtol=0, atol=.000501)
