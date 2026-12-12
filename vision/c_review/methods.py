"""Offline eye-to-hand diagnostics. Distances in metres, pixels in colour space."""
from itertools import combinations

import cv2 as cv
import numpy as np
from numpy.linalg import inv, norm

HAND = {name: getattr(cv, "CALIB_HAND_EYE_" + name)
        for name in ("TSAI", "PARK", "HORAUD", "DANIILIDIS")}
WORLD = {name: getattr(cv, "CALIB_ROBOT_WORLD_HAND_EYE_" + name)
         for name in ("SHAH", "LI")}


def pose(r, t):
    a = np.eye(4)
    a[:3, :3] = r
    a[:3, 3] = np.ravel(t)
    if not np.isfinite(a).all() or not np.allclose(r.T @ r, np.eye(3), atol=1e-6) or np.linalg.det(r) < 0:
        raise ValueError("invalid rigid transform")
    return a


def delta(a, b):
    r = a[:3, :3].T @ b[:3, :3]
    angle = np.arccos(np.clip((np.trace(r) - 1) / 2, -1., 1.))
    return float(1000 * norm(a[:3, 3] - b[:3, 3])), float(np.degrees(angle))


def parts(poses):
    return [a[:3, :3].copy() for a in poses], [a[:3, 3:].copy() for a in poses]


def solve(name, B, C):
    # B Y = X C; X is base <- camera, Y is ee <- board.
    if name in WORLD:
        ry, ty, rx, tx = cv.calibrateRobotWorldHandEye(*parts(B), *parts(C), method=WORLD[name])
        return pose(rx, tx), pose(ry, ty)
    if name == "TSAI":
        def usable(a, b):
            return 0.3 <= norm(a[:3, :3] - b[:3, :3]) / np.sqrt(2) <= 1.7
        if sum(usable(B[i], B[j]) and usable(C[i], C[j])
               for i, j in combinations(range(len(B)), 2)) < 2:
            raise ValueError("insufficient Tsai rotation pairs")
    x = pose(*cv.calibrateHandEye(*parts(inv(B)), *parts(C), method=HAND[name]))
    mounts = inv(B) @ x @ C
    u, _, v = np.linalg.svd(mounts[:, :3, :3].mean(axis=0))
    u[:, -1] *= np.linalg.det(u @ v)
    return x, pose(u @ v, mounts[:, :3, 3].mean(axis=0))


def project(c, points, K, D):
    if np.min(points @ c[2, :3] + c[2, 3]) <= 0:
        raise ValueError("non-positive corner depth")
    return cv.projectPoints(points, cv.Rodrigues(c[:3, :3])[0], c[:3, 3], K, D)[0].reshape(-1, 2)


def refine(initial, residual):
    # Damped least squares over two local rotation vectors and translations.
    damping = 1e-4
    pair = initial
    for _ in range(50):
        def step(dp):
            return tuple(pose(cv.Rodrigues(d[:3])[0], d[3:]) @ a
                         for a, d in zip(pair, dp.reshape(2, 6)))
        r = residual(*pair)
        J = np.column_stack([(residual(*step(d)) - r) / 1e-7 for d in np.eye(12) * 1e-7])
        H = J.T @ J
        update = np.linalg.solve(H + damping * np.diag(H.diagonal()), -J.T @ r)
        if norm(update) < 1e-10:
            return pair
        candidate = step(update)
        if norm(residual(*candidate)) < norm(r):
            pair = candidate
            damping = max(damping / 3, 1e-12)
        else:
            damping *= 10
    raise ValueError("joint fit iteration limit")


def compare(B, C, obj, img, K, D, hold=3):
    """Fit without held indices. Return scalar diagnostics only, never calibration."""
    B, C, K, D = [np.asarray(a, dtype=float) for a in (B, C, K, D)]
    obj = [np.asarray(p, dtype=float).reshape(-1, 3) for p in obj]
    img = [np.asarray(p, dtype=float).reshape(-1, 2) for p in img]
    held = np.atleast_1d(hold).tolist()
    train = [i for i in range(len(B)) if i not in held]
    if not held or len(train) < 4 or len(train) + len(held) != len(B):
        raise ValueError("require a disjoint holdout and >=4 fit poses")

    def errors(x, y, idx):
        return np.concatenate([(project(inv(x) @ B[i] @ y, obj[i], K, D) - img[i]).ravel()
                               for i in idx])

    def fit(name, idx):
        initial = solve("PARK" if name == "JOINT" else name, B[idx], C[idx])
        if name == "JOINT":
            return refine(initial, lambda x, y: errors(x, y, idx))
        return initial

    def metrics(x, y, idx):
        d = np.array([delta(B[i] @ y, x @ C[i]) for i in idx])
        r = errors(x, y, idx).reshape(-1, 2)
        return dict(mean_mm=float(d[:, 0].mean()), max_mm=float(d[:, 0].max()),
                    mean_deg=float(d[:, 1].mean()), max_deg=float(d[:, 1].max()),
                    rms_px=float(np.sqrt(np.mean(np.sum(r**2, axis=1)))))

    results = {}
    for name in (*HAND, *WORLD, "JOINT"):
        try:
            x, y = fit(name, train)
            score = dict(fit=metrics(x, y, train), hold=metrics(x, y, held))
        except (ValueError, cv.error, np.linalg.LinAlgError) as exc:
            results[name] = {"rejected": str(exc).splitlines()[0]}
            continue
        shifts = []
        for omit in train:
            try:
                xo, _ = fit(name, [i for i in train if i != omit])
                shifts.append(delta(x, xo))
            except (ValueError, cv.error, np.linalg.LinAlgError):
                continue
        score["loo_successes"] = len(shifts)
        if shifts:
            score["loo_max_mm"], score["loo_max_deg"] = np.max(shifts, axis=0).tolist()
        results[name] = score
    return results
