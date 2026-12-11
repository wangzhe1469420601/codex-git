"""Offline geometry tests; no cameras, serial ports or fixture files."""

import unittest

import cv2
import numpy as np

from handeye.geometry import (convert_target, invert_transform, pixel_to_camera,
                              rotation_to_quaternion_xyzw, transform_point,
                              validate_transform)


def make_transform(rvec, translation):
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.asarray(rvec, dtype=float))[0]
    T[:3, 3] = translation
    return T


class GeometryTests(unittest.TestCase):
    def test_inverse_and_point_direction(self):
        T = make_transform([0.3, -0.6, 0.8], [0.25, -0.17, 0.93])
        p = np.array([0.12, 0.45, 0.7])
        np.testing.assert_allclose(invert_transform(T), np.linalg.inv(T), atol=1e-14)
        np.testing.assert_allclose(transform_point(T, p), (T @ np.r_[p, 1])[:3])
        np.testing.assert_allclose(transform_point(invert_transform(T),
                                                  transform_point(T, p)), p)

    def test_validate_returns_copy(self):
        T = np.eye(4)
        copied = validate_transform(T)
        copied[0, 3] = 1
        self.assertEqual(T[0, 3], 0)
        self.assertEqual(copied.dtype, np.float64)

    def test_invalid_transforms(self):
        reflected = np.diag([-1., 1, 1, 1])
        scaled = np.diag([2., 1, 1, 1])
        nonfinite = np.eye(4)
        nonfinite[0, 3] = np.nan
        bottom = np.eye(4)
        bottom[3, 0] = .01
        for T in (reflected, scaled, nonfinite, bottom, np.eye(3)):
            with self.subTest(T=T), self.assertRaises(ValueError):
                validate_transform(T)

    def test_nonfinite_or_wrong_shape_point(self):
        for p in ([0, 1, np.inf], [1, 2], [[1, 2, 3]]):
            with self.subTest(p=p), self.assertRaises(ValueError):
                transform_point(np.eye(4), p)

    def test_pixel_optical_depth_and_mapping(self):
        K = {"fx": 600, "fy": 500, "cx": 320, "cy": 240}
        p = pixel_to_camera(620, 340, 2, K, None)
        np.testing.assert_allclose(p, [1, .4, 2])
        self.assertGreater(np.linalg.norm(p), 2)

    def test_brown_rational_roundtrip(self):
        K = np.array([[615., 0, 319.5], [0, 608., 239.5], [0, 0, 1]])
        points = np.array([[.42, -.28, .8], [-.38, .30, .7], [.03, .02, 1.8]])
        for distortion in ([.18, -.08, .004, -.003],
                           [.18, -.08, .004, -.003, .02],
                           [.18, -.08, .004, -.003, .02, .06, -.02, .01]):
            pixels, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), K,
                                           np.array(distortion))
            for p, uv in zip(points, pixels.reshape(-1, 2)):
                with self.subTest(distortion=distortion, point=p):
                    actual = pixel_to_camera(*uv, p[2], K, distortion)
                    np.testing.assert_allclose(actual, p, atol=1e-10)

    def test_invalid_camera_input(self):
        K = np.array([[600., 0, 320], [0, 600., 240], [0, 0, 1]])
        for depth in (0, -1, np.nan, np.inf):
            with self.subTest(depth=depth), self.assertRaises(ValueError):
                pixel_to_camera(300, 200, depth, K, None)
        for distortion in ([0] * 6, [0, 0, np.nan, 0], np.eye(2)):
            with self.subTest(distortion=distortion), self.assertRaises(ValueError):
                pixel_to_camera(300, 200, 1, K, distortion)
        for intrinsics in ({"fx": 600}, np.zeros((3, 3)), np.eye(4)):
            with self.subTest(intrinsics=intrinsics), self.assertRaises(ValueError):
                pixel_to_camera(300, 200, 1, intrinsics, None)
        skewed = K.copy()
        skewed[0, 1] = .5
        with self.assertRaises(ValueError):
            pixel_to_camera(300, 200, 1, skewed, None)

    def test_point_conversion_rotated_tcp_has_no_pose(self):
        X = make_transform([.2, -.6, .7], [.3, -.2, .8])
        A = make_transform([-.5, .2, .4], [.2, .3, .1])
        tcp = make_transform([.5, -.3, .2], [.04, -.03, .18])
        p = [.07, -.04, .9]
        result = convert_target(X, A, point_cam=p, T_ee_tcp=tcp)
        base = X @ np.r_[p, 1]
        ee = np.linalg.solve(A, base)
        target_tcp = np.linalg.solve(tcp, ee)
        for frame, expected in (("base", base), ("ee", ee), ("tcp", target_tcp)):
            np.testing.assert_allclose(result[f"point_{frame}"], expected[:3], atol=1e-14)
            self.assertIsNone(result[f"pose_{frame}"])

    def test_pose_conversion_rotated_tcp(self):
        X = make_transform([.2, -.6, .7], [.3, -.2, .8])
        A = make_transform([-.5, .2, .4], [.2, .3, .1])
        tcp = make_transform([.5, -.3, .2], [.04, -.03, .18])
        pose = make_transform([-.7, .4, .1], [.1, -.1, .6])
        result = convert_target(X, A, pose_cam=pose, T_ee_tcp=tcp)
        expected = np.linalg.solve(A @ tcp, X @ pose)
        np.testing.assert_allclose(result["pose_tcp"], expected, atol=1e-14)
        np.testing.assert_allclose(result["point_tcp"], expected[:3, 3])

    def test_tcp_unknown_and_exclusive_input(self):
        result = convert_target(np.eye(4), np.eye(4), point_cam=[1, 2, 3])
        self.assertIsNone(result["point_tcp"])
        self.assertIsNone(result["pose_tcp"])
        with self.assertRaises(ValueError):
            convert_target(np.eye(4), np.eye(4))
        with self.assertRaises(ValueError):
            convert_target(np.eye(4), np.eye(4), [1, 2, 3], np.eye(4))

    def test_quaternion_xyzw_identity_general_and_pi(self):
        for rvec in ([0., 0, 0], [.4, -.8, .2], [np.pi, 0, 0],
                     np.array([1., 2, -3]) / np.sqrt(14) * (np.pi - 1e-8)):
            R = cv2.Rodrigues(np.array(rvec))[0]
            q = rotation_to_quaternion_xyzw(R)
            self.assertAlmostEqual(float(q @ q), 1)
            self.assertGreaterEqual(q[3], 0)
            x, y, z, w = q
            reconstructed = np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            np.testing.assert_allclose(reconstructed, R, atol=3e-8)


if __name__ == "__main__":
    unittest.main()
