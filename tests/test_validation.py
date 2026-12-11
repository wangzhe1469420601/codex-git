"""Known-transform and independent sensor simulations; no hardware or I/O."""

import copy
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from handeye.solver import solve_samples
from handeye.validation import evaluate_depth_consistency, evaluate_samples


K = np.array([[620., 0, 320], [0, 610., 240], [0, 0, 1]])
D = np.array([.18, -.07, .004, -.003, .02, .03, -.01, .005])
OBJECTS = np.array([[x, y, 0.] for y in (-.06, 0, .06)
                    for x in (-.09, -.03, .03, .09)])


def pose(rvec, translation):
    result = np.eye(4)
    result[:3, :3] = cv2.Rodrigues(np.asarray(rvec, dtype=float))[0]
    result[:3, 3] = translation
    return result


def project(points, transform, distortion=D):
    return cv2.projectPoints(points, cv2.Rodrigues(transform[:3, :3])[0],
                             transform[:3, 3], K, distortion)[0].reshape(-1, 2)


def dataset(n=25, noise=False):
    rng = np.random.default_rng(20261212)
    X = pose([.43, -.62, .27], [.32, -.18, .24])
    Y = pose([-.24, .33, -.17], [.04, -.02, .11])
    samples = []
    for _ in range(n):
        B = pose(rng.uniform(-.6, .6, 3),
                 [rng.uniform(-.12, .12), rng.uniform(-.08, .08), rng.uniform(.55, .85)])
        A = X @ B @ np.linalg.inv(Y)
        pixels = project(OBJECTS, B)
        if noise:
            A = A @ pose(rng.normal(0, .0005, 3), rng.normal(0, .0001, 3))
            B = B @ pose(rng.normal(0, .001, 3), rng.normal(0, .0003, 3))
            pixels += rng.normal(0, .08, pixels.shape)
        samples.append({"T_base_ee": A, "T_cam_target": B,
                        "object_points_m": OBJECTS.copy(), "image_points_px": pixels,
                        "camera": {"intrinsics": K.copy(), "distortion": D.copy()},
                        "reprojection_error_px": .1})
    return samples, X, Y


def depth_scene():
    # Off-axis points with substantial Brown distortion and a tilted physical board.
    B = pose([.22, -.35, .17], [.13, .04, .65])
    points = OBJECTS @ B[:3, :3].T + B[:3, 3]
    pixels = project(OBJECTS, B)
    depth = np.zeros((480, 640), dtype=float)
    for uv, point in zip(pixels, points):
        u, v = np.floor(uv + .5).astype(int)
        depth[v, u] = point[2] * 1000
    detection = {"T_cam_target": B, "object_points_m": OBJECTS.copy(),
                 "image_points_px": pixels}
    return detection, depth, points


class HeldoutTests(unittest.TestCase):
    def test_exact_nontrivial_transforms_and_distorted_reprojection(self):
        samples, X, Y = dataset(5)
        before = copy.deepcopy(samples)
        result = evaluate_samples(iter(samples), X, Y)
        self.assertTrue(result["passed"])
        self.assertEqual(result["sample_count"], 5)
        self.assertEqual(result["failed_indices"], [])
        self.assertLess(result["residuals"]["translation_mm"]["max"], 1e-9)
        self.assertLess(result["residuals"]["rotation_deg"]["max"], 1e-5)
        self.assertLess(result["robot_reprojection_error_px"]["max"], 1e-8)
        self.assertEqual(result["robot_reprojection_error_px"]["count"], 60)
        self.assertEqual(result["reprojection_sample_count"], 5)
        self.assertFalse(result["physical_verified"])
        json.dumps(result, allow_nan=False)
        for original, sample, row in zip(before, samples, result["sample_residuals"]):
            np.testing.assert_array_equal(sample["T_base_ee"], original["T_base_ee"])
            np.testing.assert_array_equal(sample["image_points_px"], original["image_points_px"])
            np.testing.assert_allclose(row["T_cam_target_predicted"], sample["T_cam_target"], atol=1e-12)

    def test_twenty_train_five_heldout_and_no_refit(self):
        samples, _, _ = dataset(noise=True)
        fitted = solve_samples(samples[:20])
        frozen = copy.deepcopy(fitted)
        heldout = copy.deepcopy(samples[20:])
        with patch("cv2.calibrateHandEye", side_effect=AssertionError("No refit")), \
                patch("cv2.solvePnP", side_effect=AssertionError("No PnP refit")):
            good = evaluate_samples(heldout, fitted["T_base_cam"], fitted["T_ee_target"])
            self.assertTrue(good["passed"])
            self.assertGreater(good["residuals"]["translation_mm"]["rms"], .1)
            heldout[2]["T_cam_target"][:3, 3] += [.04, 0, 0]
            heldout[2]["reprojection_error_px"] = 1000
            bad = evaluate_samples(heldout, fitted["T_base_cam"], fitted["T_ee_target"])
        self.assertFalse(bad["passed"])
        self.assertEqual(bad["failed_indices"], [2])
        self.assertEqual(bad["residuals"]["translation_mm"]["count"], 5)
        self.assertEqual(fitted, frozen)

    def test_wrong_directions_and_units_fail(self):
        samples, X, Y = dataset(5)
        for wrong_X, wrong_Y in ((np.linalg.inv(X), Y), (X, np.linalg.inv(Y))):
            with self.subTest(direction=(wrong_X, wrong_Y)):
                # Omit image data so closure is also tested for behind-camera predictions.
                poses = [{k: s[k] for k in ("T_base_ee", "T_cam_target")} for s in samples]
                self.assertFalse(evaluate_samples(poses, wrong_X, wrong_Y)["passed"])
        for key in ("T_base_ee", "T_cam_target"):
            for mode in ("inverse", "millimetres"):
                wrong = copy.deepcopy(samples)
                for s in wrong:
                    s.pop("object_points_m")
                    s.pop("image_points_px")
                    if mode == "inverse":
                        s[key] = np.linalg.inv(s[key])
                    else:
                        s[key][:3, 3] *= 1000
                with self.subTest(key=key, mode=mode):
                    self.assertFalse(evaluate_samples(wrong, X, Y)["passed"])

    def test_known_statistics_and_thresholds(self):
        samples = []
        for mm, deg in ((0, 0), (3, .4), (6, 1.2)):
            samples.append({"T_base_ee": np.eye(4),
                            "T_cam_target": pose([0, 0, np.radians(deg)], [mm/1000, 0, 0])})
        result = evaluate_samples(samples, np.eye(4), np.eye(4))
        stats = result["residuals"]["translation_mm"]
        self.assertEqual(stats["count"], 3)
        self.assertAlmostEqual(stats["mean"], 3)
        self.assertAlmostEqual(stats["median"], 3)
        self.assertAlmostEqual(stats["rms"], np.sqrt(15))
        self.assertAlmostEqual(stats["p95"], 5.7)
        self.assertAlmostEqual(stats["max"], 6)
        self.assertAlmostEqual(result["residuals"]["rotation_deg"]["max"], 1.2)
        self.assertEqual(result["failed_indices"], [2])
        self.assertTrue(evaluate_samples(samples, np.eye(4), np.eye(4),
                                        translation_threshold_mm=7, rotation_threshold_deg=2)["passed"])
        boundary = [{"T_base_ee": np.eye(4), "T_cam_target": pose([0., 0, 0], [.005, 0, 0])}]
        self.assertTrue(evaluate_samples(boundary, np.eye(4), np.eye(4))["passed"])

    def test_predicted_reprojection_does_not_use_pnp_pose(self):
        samples, X, Y = dataset(5)
        wrong_X = X.copy()
        wrong_X[:3, 3] += [.025, -.012, 0]
        result = evaluate_samples(samples, wrong_X, Y)
        self.assertGreater(result["robot_reprojection_error_px"]["rms"], 10)
        self.assertFalse(result["passed"])
        for sample in samples:
            np.testing.assert_allclose(project(OBJECTS, sample["T_cam_target"]),
                                       sample["image_points_px"], atol=1e-10)

    def test_camera_parameters_and_opencv_shapes(self):
        samples, X, Y = dataset(2)
        for sample in samples:
            del sample["camera"]
            sample["object_points_m"] = sample["object_points_m"][:, None, :]
            sample["image_points_px"] = sample["image_points_px"][:, None, :]
        intrinsics = {"fx": 620, "fy": 610, "cx": 320, "cy": 240}
        distortion = dict(zip(("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"), D))
        result = evaluate_samples(samples, X, Y, intrinsics=intrinsics, distortion=distortion)
        self.assertLess(result["robot_reprojection_error_px"]["max"], 1e-8)

    def test_missing_and_partial_reprojection_data(self):
        samples, X, Y = dataset(3)
        for sample in samples:
            del sample["object_points_m"], sample["image_points_px"]
        result = evaluate_samples(samples, X, Y)
        self.assertIsNone(result["robot_reprojection_error_px"])
        self.assertEqual(result["reprojection_sample_count"], 0)
        samples[0] = dataset(1)[0][0]
        result = evaluate_samples(samples, X, Y)
        self.assertEqual(result["reprojection_sample_count"], 1)
        self.assertEqual(result["robot_reprojection_error_px"]["count"], 12)

    def test_coverage_distinguishes_coaxial_and_two_axes(self):
        samples, X, Y = dataset(5)
        varied = evaluate_samples(samples, X, Y)["rotation_coverage"]["robot"]
        self.assertGreater(varied["second_to_first_axis_ratio"], .1)
        for i, sample in enumerate(samples):
            sample.clear()
            A = pose([0, 0, i*.1], [0, 0, 0])
            sample.update(T_base_ee=A, T_cam_target=np.linalg.solve(X, A @ Y))
        result = evaluate_samples(samples, X, Y)
        self.assertLess(result["rotation_coverage"]["robot"]["second_to_first_axis_ratio"], 1e-10)
        self.assertTrue(result["passed"])
        self.assertIsNone(evaluate_samples(samples[:1], X, Y)["rotation_coverage"]["robot"]["max_relative_rotation_deg"])

    def test_invalid_inputs_and_options(self):
        samples, X, Y = dataset(1)
        for value in (None, [], {}, [None], [{}]):
            with self.subTest(value=value), self.assertRaises(ValueError):
                evaluate_samples(value, X, Y)
        bad_matrices = [np.eye(3), np.diag([-1., 1, 1, 1]), np.diag([2., 1, 1, 1]),
                        np.full((4, 4), np.nan)]
        bottom = np.eye(4)
        bottom[3, 0] = .1
        bad_matrices.append(bottom)
        for bad in bad_matrices:
            for key in ("X", "Y", "T_base_ee", "T_cam_target"):
                data = copy.deepcopy(samples)
                if key.startswith("T_"):
                    data[0][key] = bad
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    evaluate_samples(data, bad if key == "X" else X, bad if key == "Y" else Y)
        for options in ({"translation_threshold_mm": 0}, {"rotation_threshold_deg": -1},
                        {"rotation_threshold_deg": 181}, {"translation_threshold_mm": np.nan},
                        {"translation_threshold_mm": True}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                evaluate_samples(samples, X, Y, **options)

    def test_invalid_projection_inputs(self):
        samples, X, Y = dataset(1)
        for key, value in (("object_points_m", []), ("image_points_px", [[1, 2]]),
                           ("image_points_px", [[np.nan, 2]]*12), ("camera", {}),
                           ("camera", {"intrinsics": np.zeros((3, 3))}),
                           ("camera", {"intrinsics": K, "distortion": [0]*6})):
            bad = copy.deepcopy(samples)
            bad[0][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                evaluate_samples(bad, X, Y)
        bad = copy.deepcopy(samples)
        del bad[0]["image_points_px"]
        with self.assertRaises(ValueError):
            evaluate_samples(bad, X, Y)
        bad[0]["image_points_px"] = samples[0]["image_points_px"]
        bad[0]["T_base_ee"][:3, 3] = [0, 0, -10]
        with self.assertRaisesRegex(ValueError, "behind"):
            evaluate_samples(bad, X, Y)


class DepthConsistencyTests(unittest.TestCase):
    def test_distorted_z_depth_physical_corner_and_quantization(self):
        detection, depth, physical = depth_scene()
        original = depth.copy()
        result = evaluate_depth_consistency(detection, depth, K, D)
        self.assertEqual(result["valid_count"], 12)
        self.assertLess(result["residuals"]["corner_error_mm"]["max"], 1)
        self.assertLess(result["residuals"]["depth_error_mm"]["max"], 1e-10)
        self.assertFalse(result["physical_verified"])
        self.assertEqual(result["reference_frame"], "camera")
        self.assertFalse(result["independent_mechanical_reference"])
        for row, expected in zip(result["point_residuals"], physical):
            np.testing.assert_allclose(row["p_board_cam_m"], expected)
            self.assertAlmostEqual(row["p_cam_m"][2], expected[2])
            # Range must exceed optical-axis Z for this off-axis scene.
            self.assertGreater(np.linalg.norm(row["p_cam_m"]), expected[2] + .001)
        np.testing.assert_array_equal(depth, original)
        json.dumps(result, allow_nan=False)

    def test_depth_bias_and_metre_millimetre_conversion(self):
        detection, depth, _ = depth_scene()
        result_mm = evaluate_depth_consistency(detection, depth, K, D)
        result_m = evaluate_depth_consistency(detection, depth*.001, K, D, depth_scale_m=1)
        self.assertAlmostEqual(result_mm["residuals"]["corner_error_mm"]["rms"],
                               result_m["residuals"]["corner_error_mm"]["rms"])
        biased = depth.copy()
        biased[biased > 0] += 20
        result = evaluate_depth_consistency(detection, biased, K, D)
        self.assertAlmostEqual(result["depth_bias_mm"], 20)
        self.assertAlmostEqual(result["residuals"]["depth_error_mm"]["rms"], 20)
        wrong = evaluate_depth_consistency(detection, depth*.001, K, D)
        self.assertGreater(wrong["residuals"]["depth_error_mm"]["mean"], 500)

    def test_ignoring_distortion_and_wrong_board_pose_are_detected(self):
        detection, depth, _ = depth_scene()
        good = evaluate_depth_consistency(detection, depth, K, D)
        wrong_distortion = evaluate_depth_consistency(detection, depth, K)
        self.assertGreater(wrong_distortion["residuals"]["corner_error_mm"]["rms"],
                           good["residuals"]["corner_error_mm"]["rms"] + 1)
        detection["T_cam_target"][0, 3] += .03
        wrong_board = evaluate_depth_consistency(detection, depth, K, D)
        self.assertGreater(wrong_board["residuals"]["corner_error_mm"]["mean"], 29)

    def test_invalid_depth_retains_indices_and_all_invalid_raises(self):
        detection, depth, _ = depth_scene()
        for i, value in enumerate((0, -1, np.nan, np.inf)):
            u, v = np.floor(detection["image_points_px"][i]+.5).astype(int)
            depth[v, u] = value
        detection["image_points_px"][4] = [-1, 20]
        detection["image_points_px"][5] = [640, 20]
        result = evaluate_depth_consistency(detection, depth, K, D)
        self.assertEqual(result["valid_count"], 6)
        self.assertEqual(result["invalid_count"], 6)
        self.assertEqual(result["corner_count"], 12)
        self.assertEqual([row["index"] for row in result["point_residuals"] if not row["valid"]], list(range(6)))
        self.assertEqual(result["point_residuals"][4]["reason"], "outside_depth_image")
        json.dumps(result, allow_nan=False)
        with self.assertRaisesRegex(ValueError, "usable depth"):
            evaluate_depth_consistency(detection, np.zeros_like(depth), K, D)

    def test_invalid_depth_inputs(self):
        detection, depth, _ = depth_scene()
        for value in (None, {}, [], {**detection, "object_points_m": []},
                      {**detection, "T_cam_target": np.eye(3)}):
            with self.subTest(detection=value), self.assertRaises(ValueError):
                evaluate_depth_consistency(value, depth, K, D)
        for value in ([], [1, 2, 3], np.ones((3, 3, 1)), [["bad"]]):
            with self.subTest(depth=value), self.assertRaises(ValueError):
                evaluate_depth_consistency(detection, value, K, D)
        for scale in (0, -1, np.nan, True):
            with self.subTest(scale=scale), self.assertRaises(ValueError):
                evaluate_depth_consistency(detection, depth, K, D, depth_scale_m=scale)
        for intrinsics, distortion in ((np.eye(4), D), (K, [0]*6),
                                      (K, [0, 0, np.nan, 0]), ({"fx": 600}, D)):
            with self.subTest(intrinsics=intrinsics, distortion=distortion), self.assertRaises(ValueError):
                evaluate_depth_consistency(detection, depth, intrinsics, distortion)


if __name__ == "__main__":
    unittest.main()
