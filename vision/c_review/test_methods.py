import json
import unittest

import cv2 as cv
import numpy as np

from methods import HAND, WORLD, compare, pose, project, solve


def fixture():
    rng = np.random.default_rng(42)
    K = np.array([[688., 0., 643.], [0., 688., 359.], [0., 0., 1.]])
    D = np.array([.1, -.02, .001, .002, .01, .01, -.01, .01])
    X = pose(cv.Rodrigues(np.array([.8, -.6, .3]))[0], [.16, -.24, .36])
    Y = pose(cv.Rodrigues(np.array([.1, .2, -.3]))[0], [.09, .04, .01])
    C = np.array([pose(cv.Rodrigues(rng.uniform(-.6, .6, 3))[0],
                       rng.uniform([-.12, -.09, .4], [.03, .02, .55])) for _ in range(10)])
    B = X @ C @ np.linalg.inv(Y)
    p = np.array([[.025 * i, .025 * j, 0.] for i in range(1, 7) for j in range(1, 5)])
    return X, Y, B, C, [p] * len(B), [project(c, p, K, D) for c in C], K, D


def noisy_trial(span):
    rng = np.random.default_rng(43)
    X, Y, _, _, obj, _, K, D = fixture()
    C = np.array([pose(cv.Rodrigues(rng.uniform(-span, span, 3))[0],
                       rng.uniform([-.12, -.09, .4], [.03, .02, .55])) for _ in range(20)])
    B = X @ C @ np.linalg.inv(Y)
    obj = obj * 2
    img = [project(c, p, K, D) + rng.normal(0, .25, (len(p), 2)) for p, c in zip(obj, C)]
    for i, (p, u) in enumerate(zip(obj, img)):
        ok, r, t = cv.solvePnP(p, u, K, D)
        if not ok:
            raise ValueError("synthetic PnP failed")
        C[i] = pose(cv.Rodrigues(r)[0], t.ravel())
    return compare(B, C, obj, img, K, D, list(range(15, 20)))


class MethodsTest(unittest.TestCase):
    def test_noisy_rotation_span(self):
        narrow, wide = noisy_trial(.06), noisy_trial(.48)
        self.assertIn("rejected", narrow["TSAI"])
        self.assertIn("hold", wide["TSAI"])
        self.assertGreater(narrow["PARK"]["loo_max_mm"], 10 * wide["PARK"]["loo_max_mm"])

    def test_direction(self):
        X, Y, B, C, *_ = fixture()
        for name in (*HAND, *WORLD):
            with self.subTest(method=name):
                x, y = solve(name, B, C)
                np.testing.assert_allclose(x, X, atol=1e-8)
                np.testing.assert_allclose(y, Y, atol=1e-8)

    def test_tsai_small_rotations(self):
        _, _, B, C, *_ = fixture()
        B[:, :3, :3] = np.eye(3)
        with self.assertRaisesRegex(ValueError, "insufficient Tsai"):
            solve("TSAI", B, C)

    def test_holdout_not_fitted(self):
        _, _, B, C, obj, img, K, D = fixture()
        for i in [3, 7]:
            img[i] = img[i] + [6., 8.]
        scores = compare(B, C, obj, img, K, D, [3, 7])
        json.dumps(scores, allow_nan=False)
        for name, row in scores.items():
            with self.subTest(method=name):
                self.assertLess(row["fit"]["rms_px"], 1e-5)
                self.assertAlmostEqual(row["hold"]["rms_px"], 10., places=5)
                self.assertEqual(row["loo_successes"], 8)

    def test_joint_corrects_pnp_noise(self):
        _, _, B, C, obj, img, K, D = fixture()
        C[0, 0, 3] += .002
        scores = compare(B, C, obj, img, K, D)
        self.assertGreater(scores["PARK"]["hold"]["rms_px"], .01)
        self.assertLess(scores["JOINT"]["hold"]["rms_px"], 1e-5)


if __name__ == "__main__":
    unittest.main()
