"""Offline FK checks with independent geometry and recorded encoder observations."""

import copy
import hashlib
import json
import math
from pathlib import Path
import unittest

import numpy as np

from handeye.legacy_robot_kinematics import (
    T_base_ee_from_ticks, load_model, model_sha256, pose_from_ticks,
)


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "config/robot_kinematics.json"
# Observed in all three frames of evidence/20261212-robot-preflight.json.
# This is an encoder observation, not measured Cartesian ground truth.
RECORDED_TICKS = [2066, 2058, 2029, 2153, 2573, 2510]


class RobotKinematicsTests(unittest.TestCase):
    def setUp(self):
        self.model = load_model(MODEL_PATH)

    def test_straight_vertical_links_and_identity_orientation(self):
        # b=s=e=0, w=pi/2: both long link components vertical, 30 mm to +X.
        T = T_base_ee_from_ticks([2048, 2048, 2048, 1024, 1024, 2510], self.model)
        np.testing.assert_allclose(T[:3, :3], np.eye(3), atol=1e-15)
        np.testing.assert_allclose(T[:3, 3], [.03, 0, .45281], atol=1e-15)

    def test_right_angle_elbow(self):
        # Upper vertical, forearm horizontal, wrist output has zero pitch.
        T = T_base_ee_from_ticks([2048, 2048, 2048, 2048, 0, 2510], self.model)
        np.testing.assert_allclose(T[:3, 3], [.24599, 0, .23682], atol=1e-15)
        np.testing.assert_allclose(T[:3, :3], np.eye(3), atol=1e-15)

    def test_independent_length_elevation_triangle(self):
        # Calculate physical link-vector length/elevation, independently of FK.
        for ticks in (RECORDED_TICKS, [1750, 2200, 1890, 1890, 2300, 2490],
                      [2300, 1900, 2200, 2300, 2650, 2500]):
            with self.subTest(ticks=ticks):
                b = (2048-ticks[0])*math.pi/2048
                s = (ticks[1]-2048)*math.pi/2048
                e = (ticks[3]-1024)*math.pi/2048
                upper_length = math.hypot(.23682, .03)
                elevation = math.pi/2-s-math.atan2(.03, .23682)
                fore_elevation = math.pi/2-s-e
                radius = upper_length*math.cos(elevation)+.21599*math.cos(fore_elevation)
                z = upper_length*math.sin(elevation)+.21599*math.sin(fore_elevation)
                expected = [radius*math.cos(b), radius*math.sin(b), z]
                T = T_base_ee_from_ticks(ticks, self.model)
                np.testing.assert_allclose(T[:3, 3], expected, atol=1e-14)

    def test_recorded_ticks_numeric_regression_and_units(self):
        result = pose_from_ticks(RECORDED_TICKS, self.model, servo_ids=[11, 12, 13, 14, 15, 1])
        T = np.asarray(result["T_base_ee"])
        np.testing.assert_allclose(T[:3, 3],
                                   [.2461731633604089, -.006798976197705698,
                                    .1984269575486001], atol=1e-14)
        expected = [-.02761165418194154, .015339807878856412,
                    1.731864309522889, 3.9469325672297546]
        np.testing.assert_allclose(list(result["joint_angles_rad"].values()), expected, atol=1e-14)
        self.assertEqual(result["units"], "m_rad")
        self.assertFalse(result["fk_verified"])
        self.assertEqual(result["model_status"], "provisional")
        json.dumps(result, allow_nan=False)

    def test_each_encoder_direction_including_both_signs(self):
        baseline = [2048, 2048, 2048, 2048, 1024, 2510]
        original = T_base_ee_from_ticks(baseline, self.model)
        for index, direction in ((0, -1), (1, 1), (3, 1), (4, 1)):
            for step in (-128, 128):
                with self.subTest(index=index, step=step):
                    ticks = baseline.copy()
                    ticks[index] += step
                    T = T_base_ee_from_ticks(ticks, self.model)
                    relative = T[:3, :3] @ original[:3, :3].T
                    angle = direction*step*math.pi/2048
                    if index == 0:
                        self.assertAlmostEqual(math.atan2(relative[1, 0], relative[0, 0]), angle)
                        self.assertEqual(math.copysign(1, T[1, 3]), math.copysign(1, angle))
                    else:
                        self.assertAlmostEqual(math.atan2(relative[0, 2], relative[0, 0]), angle)
                        if index in (1, 3):
                            self.assertEqual(math.copysign(1, T[2, 3]-original[2, 3]),
                                             -math.copysign(1, angle))
                        else:
                            np.testing.assert_array_equal(T[:3, 3], original[:3, 3])

    def test_right_handed_axes_at_positive_yaw_and_pitch(self):
        # b=pi/2, s=e=0, w=pi -> p=pi/2.
        T = T_base_ee_from_ticks([1024, 2048, 2048, 1024, 2048, 2510], self.model)
        np.testing.assert_allclose(T[:3, 0], [0, 0, -1], atol=1e-15)
        np.testing.assert_allclose(T[:3, 1], [-1, 0, 0], atol=1e-15)
        np.testing.assert_allclose(T[:3, 2], [0, 1, 0], atol=1e-15)
        np.testing.assert_allclose(T[:3, 3], [0, .03, .45281], atol=1e-15)

    def test_homogeneous_transform_and_column_vector_direction(self):
        rng = np.random.default_rng(12012)
        for ticks in rng.integers(0, 4096, size=(32, 6)):
            T = T_base_ee_from_ticks(ticks, self.model)
            self.assertEqual(T.shape, (4, 4))
            self.assertEqual(T.dtype, np.float64)
            np.testing.assert_array_equal(T[3], [0, 0, 0, 1])
            np.testing.assert_allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-14)
            self.assertAlmostEqual(np.linalg.det(T[:3, :3]), 1.)
            np.testing.assert_allclose(T @ [0, 0, 0, 1], np.r_[T[:3, 3], 1])
            np.testing.assert_allclose(np.linalg.inv(T) @ T, np.eye(4), atol=1e-14)

    def test_follower_is_preserved_and_does_not_override_shoulder(self):
        ticks = RECORDED_TICKS.copy()
        original = pose_from_ticks(ticks, self.model)
        self.assertEqual(original["shoulder_pair"]["sum_residual_ticks"], -9)
        ticks[2] = 1900
        changed = pose_from_ticks(ticks, self.model)
        self.assertEqual(changed["raw_ticks"][2], 1900)
        self.assertEqual(changed["shoulder_pair"]["follower_tick"], 1900)
        self.assertEqual(changed["shoulder_pair"]["sum_residual_ticks"], -138)
        self.assertEqual(changed["T_base_ee"], original["T_base_ee"])
        self.assertEqual(ticks, [2066, 2058, 1900, 2153, 2573, 2510])
        changed["raw_ticks"][2] = 0
        self.assertEqual(ticks[2], 1900)

    def test_saved_home_follower_is_not_reconstructed(self):
        result = pose_from_ticks([2040, 2040, 2049, 2140, 2567, 2514], self.model)
        self.assertEqual(result["raw_ticks"][2], 2049)
        self.assertEqual(result["shoulder_pair"]["sum_residual_ticks"], -7)

    def test_gripper_is_not_an_ee_pose_joint(self):
        first = T_base_ee_from_ticks(RECORDED_TICKS, self.model)
        ticks = RECORDED_TICKS.copy()
        ticks[5] = 3100
        np.testing.assert_array_equal(T_base_ee_from_ticks(ticks, self.model), first)

    def test_model_mapping_is_used_and_not_mutated(self):
        original = copy.deepcopy(self.model)
        first = pose_from_ticks(RECORDED_TICKS, self.model)
        self.assertEqual(self.model, original)
        self.model["joint_mapping"]["base"]["direction"] = 1
        changed = pose_from_ticks(RECORDED_TICKS, self.model)
        self.assertAlmostEqual(changed["joint_angles_rad"]["base"],
                               -first["joint_angles_rad"]["base"])
        self.assertNotEqual(changed["fk_model_sha256"], first["fk_model_sha256"])

    def test_nonzero_forearm_offset(self):
        self.model["geometry_m"]["forearm_b"] = .006
        T = T_base_ee_from_ticks([2048, 2048, 2048, 2048, 0, 2510], self.model)
        np.testing.assert_allclose(T[:3, 3], [.24599, 0, .23082], atol=1e-15)

    def test_model_hash_is_canonical_and_parameter_sensitive(self):
        encoded = json.dumps(self.model, sort_keys=True, separators=(",", ":"),
                             ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.assertEqual(model_sha256(self.model), hashlib.sha256(encoded).hexdigest())
        shuffled = dict(reversed(list(self.model.items())))
        self.assertEqual(model_sha256(shuffled), model_sha256(self.model))
        shuffled["geometry_m"] = dict(self.model["geometry_m"], upper_a=.237)
        self.assertNotEqual(model_sha256(shuffled), model_sha256(self.model))

    def test_invalid_ticks_and_wrong_servo_order(self):
        for ticks in ([1]*5, [1]*7, [1, 2, 3, 4, 5, True], [1.]*6,
                      [1, 2, 3, 4, 5, -1], [4096]*6, [math.nan]*6,
                      [[1, 2, 3, 4, 5, 6]], "123456"):
            with self.subTest(ticks=ticks), self.assertRaises(ValueError):
                T_base_ee_from_ticks(ticks, self.model)
        with self.assertRaises(ValueError):
            pose_from_ticks(RECORDED_TICKS, self.model, servo_ids=[11, 13, 12, 14, 15, 1])

    def test_invalid_model_does_not_silently_use_default_geometry(self):
        for section, field, value in ((None, "units", "mm_deg"),
                                      (None, "algorithm", "wrist-roll"),
                                      (None, "ticks_per_revolution", 0),
                                      ("geometry_m", "upper_a", -1),
                                      ("geometry_m", "forearm_b", math.nan)):
            model = copy.deepcopy(self.model)
            (model if section is None else model[section])[field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                T_base_ee_from_ticks(RECORDED_TICKS, model)
        del self.model["joint_mapping"]["wrist"]
        with self.assertRaises(ValueError):
            T_base_ee_from_ticks(RECORDED_TICKS, self.model)


if __name__ == "__main__":
    unittest.main()
