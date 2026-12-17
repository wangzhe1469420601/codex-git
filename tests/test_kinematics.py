import unittest

import numpy as np

from arm2 import kinematics as k
from arm2.kinematics import T_BS, T_SG, fk, free_ik, from_ticks, ik, jacobian, rotation, to_ticks, velocity


class KinematicsTest(unittest.TestCase):
    def test_saved_pose(self):
        np.testing.assert_allclose(fk([0]*4), [354.524316553, -.780004820, 226.607561692, 0], atol=1e-8)
        np.testing.assert_allclose(fk([90, 0, 0, 0]), [.780004820, 354.524316553, 226.607561692, 0])

    def test_ticks(self):
        q = [90, -45, 45, -90]
        ticks = [1024, 1536, 2560, 2560, 1536, 2514]
        self.assertEqual(to_ticks(q, 2514), ticks)
        self.assertEqual(from_ticks(ticks), q)
        self.assertEqual(from_ticks(ticks[:-1] + [1800]), q)

    def test_ik(self):
        for q in np.random.default_rng(123).uniform(-150, 150, (300, 4)):
            target = fk(q)
            np.testing.assert_allclose(ik(target, q), q, atol=1e-7)
            np.testing.assert_allclose(fk(ik(target, q+5)), target, atol=1e-8)

    def test_jacobian(self):
        q = np.array([34, 10, 12, -40])
        h = 1e-4
        numeric = np.array([(np.array(fk(q+d)) - fk(q-d))/(2*h) for d in h*np.eye(4)])
        np.testing.assert_allclose(jacobian(q), numeric.T, atol=1e-8)

    def test_local_velocity(self):
        q = [90, 0, 0, 90]
        for frame, expected in (("B", [1, 0, 0]), ("S", [0, 0, -1]), ("G", [0, 0, -1])):
            np.testing.assert_allclose(rotation(q, frame)[:, 0], expected, atol=1e-12)
            v = velocity(q, [1, 0, 0], frame)
            np.testing.assert_allclose(jacobian(q) @ v, [*expected, 0], atol=.001)

    def test_base_jog_six_directions_at_reported_pose(self):
        q = from_ticks([2123, 2109, 1998, 2064, 2566, 2509])
        raw = velocity(q, [-12, 0, 0], "B")
        self.assertGreater(raw[2] / k.DEG_PER_TICK, 40)
        for speed in (12, 12 * 100 / 35):
            for direction in np.vstack((np.eye(3), -np.eye(3))):
                requested = direction * speed
                raw = np.array(velocity(q, requested, "B"))
                scale = max(1, max(abs(raw)) / (40 * k.DEG_PER_TICK))
                rates = k.jog_rates(q, requested)
                ticks = np.array(rates) / k.DEG_PER_TICK
                np.testing.assert_array_equal(ticks, np.rint(ticks))
                self.assertLessEqual(max(abs(ticks)), 40)
                self.assertEqual(sum(ticks[1:]), 0)
                np.testing.assert_allclose(jacobian(q) @ rates,
                                           [*(requested / scale), 0], atol=.3)

    def test_jog_rotates_local_translation_and_preserves_pitch(self):
        q = [90, 0, 0, 90]
        rates = k.jog_rates(q, [12, 0, 0], "G")
        np.testing.assert_allclose(jacobian(q) @ rates, [0, 0, -12, 0], atol=.3)

    def test_negative_x_consecutive_jog_steps_in_cad_model(self):
        q = np.array(from_ticks([2123, 2109, 1998, 2064, 2566, 2509]))
        initial = previous = fk(q)
        for _ in range(100):
            q += .05 * np.array(k.jog_rates(q, [-12, 0, 0]))
            current = fk(q)
            self.assertLess(current[0], previous[0])
            np.testing.assert_allclose(current[1:3], initial[1:3], atol=.3)
            self.assertAlmostEqual(current[3], initial[3])
            previous = current
        self.assertAlmostEqual(current[0] - initial[0], -60, delta=1)

    def test_jog_avoids_unreachable_and_unrepresentable_motion(self):
        q = [0, 0, -np.degrees(np.angle(k.UPPER)), 0]
        with self.assertRaisesRegex(ValueError, "unreachable_direction"):
            k.jog_rates(q, [0, 0, 12])
        for speed in (0, .001):
            with self.assertRaisesRegex(ValueError, "below_resolution"):
                k.jog_rates([0] * 4, [speed, 0, 0])
        for v in ([True, 0, 0], [np.inf, 0, 0], [1, 2], [1, 0, 0, 0]):
            with self.assertRaises(ValueError):
                k.jog_rates([0] * 4, v)

    def test_h49(self):
        ticks = [2047, 2047, 2049, 2047, 2559, 2514]
        q = from_ticks(ticks)
        np.testing.assert_allclose(q, [.087890625, -.087890625, -.087890625, -.087890625])
        pose = fk(q)
        np.testing.assert_allclose(pose, [354.206600044, -.236659192, 227.815523959, -.263671875])
        self.assertEqual(to_ticks(ik(pose, q), ticks[-1]), ticks)
        np.testing.assert_allclose(free_ik(pose[:3], q), q)

    def test_transforms(self):
        np.testing.assert_allclose(T_SG[:3, 3], [108.535744459, 0, -10.207566461])
        for q in np.random.default_rng(24).uniform(-120, 120, (100, 4)):
            t = T_BS(q) @ T_SG
            np.testing.assert_allclose(t[:, 3], [*fk(q)[:3], 1], atol=1e-9)
            np.testing.assert_allclose(t[:3, :3], rotation(q, "G"))
            np.testing.assert_allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-12)

    def test_free_pitch(self):
        xyz = [100, 0, 500]
        self.assertRaises(ValueError, ik, [*xyz, 0], [0]*4)
        np.testing.assert_allclose(fk(free_ik(xyz, [0]*4))[:3], xyz, atol=1e-8)
        self.assertRaises(ValueError, free_ik, [800, 0, 0], [0]*4)

    def test_singular(self):
        q = [0, 0, -np.degrees(np.arctan2(236.815132922, 30.002399517)), 0]
        rates = velocity(q, [1, 1, 1], "B")
        self.assertTrue(np.isfinite(rates).all())
        self.assertAlmostEqual(sum(rates[1:]), 0)

    def test_invalid(self):
        self.assertRaises(ValueError, fk, [0]*3)
        self.assertRaises(ValueError, fk, [float("nan")]*4)
        self.assertRaises(ValueError, ik, [999, 0, 0, 0], [0]*4)
        self.assertRaises(ValueError, ik, [0]*4, [0]*4)
        self.assertRaises(ValueError, velocity, [0]*4, [1]*3, "bad")
        self.assertRaises(ValueError, to_ticks, [0]*4, 4096)
        self.assertRaises(ValueError, from_ticks, [True]*6)
