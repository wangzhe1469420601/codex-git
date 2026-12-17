"""Nominal CAD model. Angles in degrees, distances in mm; no device I/O."""

from cmath import exp, phase
from itertools import product
from math import acos, ceil, cos, degrees, floor, pi, radians, sin, sqrt

import numpy as np


# Complex numbers encode X + i Z in the rotating arm plane.
UPPER = complex(30.002399517, 236.815132922)
FORE = 215.986170645
TIP = complex(108.535746391, -10.207571231)
SIDE = -0.780004820
T_SG = np.eye(4)
T_SG[:3, 3] = [108.535744459, 0.0, -10.207566461]
T_SG.setflags(write=False)
DEG_PER_TICK = 360 / 4096
# Nominal CAD deltas include the wrist's -45 degree mounting phase.
ZERO_TICKS = (2048, 2048, 2048, 2560)
SIGNS = (-1, 1, 1, 1)


def _vector(values, n):
    a = np.asarray(values, dtype=object)
    if a.shape != (n,) or any(
        isinstance(v, (bool, np.bool_)) or not isinstance(v, (int, float, np.integer, np.floating))
        for v in a
    ):
        raise ValueError(f"expected {n} real numbers")
    try:
        a = a.astype(float)
    except OverflowError as e:
        raise ValueError("numeric overflow") from e
    if not np.isfinite(a).all():
        raise ValueError("non-finite value")
    return a


def from_ticks(ticks6):
    t = _vector(ticks6, 6)
    if np.any((t < 0) | (t > 4095) | (t != np.floor(t))):
        raise ValueError("expected single-turn integer ticks")
    return ((t[[0, 1, 3, 4]] - ZERO_TICKS) * SIGNS * DEG_PER_TICK).tolist()


def to_ticks(q4, grip):
    q = _vector(q4, 4)
    if np.any(abs(q) > 180):
        raise ValueError("outside single-turn range")
    b, s, e, w = np.rint(ZERO_TICKS + q * SIGNS / DEG_PER_TICK).astype(int)
    ticks = [b, s, 4096 - s, e, w, grip]
    from_ticks(ticks)
    return list(map(int, ticks))


def _links(q):
    s, se, pitch = np.deg2rad(np.cumsum(q[1:]))
    return UPPER * exp(-1j*s), FORE * exp(-1j*se), TIP * exp(-1j*pitch)


def fk(q4):
    q = _vector(q4, 4)
    end = sum(_links(q))
    xy = complex(end.real, SIDE) * exp(1j*radians(q[0]))
    return [xy.real, xy.imag, end.imag, float(sum(q[1:]))]


def T_BS(q4):
    """Map homogeneous points from the gripper body S to the fixed base B."""
    q = _vector(q4, 4)
    upper, fore, _ = _links(q)
    wrist = upper + fore
    xy = complex(wrist.real, 0) * exp(1j*radians(q[0]))
    t = np.eye(4)
    t[:3, :3] = rotation(q, "S")
    body = np.array([TIP.real, SIDE, TIP.imag]) - T_SG[:3, 3]
    t[:3, 3] = np.array([xy.real, xy.imag, wrist.imag]) + t[:3, :3] @ body
    return t


def free_ik(xyz, seed):
    """Prefer the current pitch; otherwise solve at the reachable annulus boundary."""
    x, y, z = _vector(xyz, 3)
    q = _vector(seed, 4)
    preferred = sum(q[1:])
    try:
        return ik([x, y, z, preferred], q)
    except ValueError:
        pass
    rho2 = x*x + y*y - SIDE**2
    if rho2 < -1e-10:
        raise ValueError("inside lateral offset")
    radius = sqrt(max(0, rho2))
    d = abs(complex(radius, z))
    candidates = []
    # At each tangency, solve the triangle formed by shoulder, wrist and TCP.
    for reach in (abs(UPPER) + FORE, abs(abs(UPPER) - FORE)):
        if d == 0 or d > reach + abs(TIP) + 1e-9:
            continue
        cosine = (d*d + abs(TIP)**2 - reach**2) / (2*d*abs(TIP))
        if abs(cosine) > 1 + 1e-12:
            continue
        alpha = acos(max(-1, min(1, cosine)))
        for r in (radius, -radius):
            for offset in (alpha, -alpha):
                angle = degrees(phase(TIP) - phase(complex(r, z)) + offset)
                pitch = preferred + (angle - preferred + 180) % 360 - 180
                candidates.append(ik([x, y, z, pitch], q))
    if not candidates:
        raise ValueError("unreachable position")
    return min(candidates, key=lambda a: np.linalg.norm(a - q))


def ik(pose4, seed4):
    """Return the closest geometric branch; no limit clipping or rounding."""
    x, y, z, pitch = _vector(pose4, 4)
    seed = _vector(seed4, 4)
    rho2 = x*x + y*y - SIDE**2
    if rho2 < -1e-10:
        raise ValueError("inside lateral offset")
    radius = sqrt(max(0, rho2))
    candidates = []
    for r in (radius, -radius):
        yaw = phase(complex(x, y)) - phase(complex(r, SIDE))
        wrist = complex(r, z) - TIP * exp(-1j*radians(pitch))
        length = abs(UPPER)
        if abs(wrist) > length + FORE + 1e-9:
            continue
        cosine = (abs(wrist)**2 - length**2 - FORE**2) / (2*length*FORE)
        if abs(cosine) > 1 + 1e-12:
            continue
        angle = acos(max(-1, min(1, cosine)))
        for delta in (angle, -angle):
            shoulder = phase(UPPER) + phase(length + FORE*exp(1j*delta)) - phase(wrist)
            elbow = -delta - phase(UPPER)
            raw = np.rad2deg([yaw, shoulder, elbow])
            b, s, e = seed[:3] + (raw - seed[:3] + 180) % 360 - 180
            candidates.append(np.array([b, s, e, pitch - s - e]))
    if not candidates:
        raise ValueError("unreachable pose")
    return min(candidates, key=lambda q: np.linalg.norm(q - seed)).tolist()


def jacobian(q4):
    """d(x,y,z,pitch) / d(base,shoulder,elbow,wrist) in mm/deg and deg/deg."""
    q = _vector(q4, 4)
    b = radians(q[0])
    upper, fore, tip = _links(q)
    end = upper + fore + tip
    xy = complex(end.real, SIDE) * exp(1j*b)
    j = np.zeros((4, 4))
    j[:2, 0] = [-xy.imag, xy.real]
    for i, arm in enumerate((end, fore + tip, tip), 1):
        j[:3, i] = [cos(b)*arm.imag, sin(b)*arm.imag, -arm.real]
    j[:3] *= pi / 180
    j[3, 1:] = 1
    return j


def rotation(q4, frame):
    """Rotation from the requested local frame to B."""
    q = _vector(q4, 4)
    if frame in ("B", "base"):
        return np.eye(3)
    b = radians(q[0])
    yaw = np.array([[cos(b), -sin(b), 0], [sin(b), cos(b), 0], [0, 0, 1]])
    if frame not in ("S", "G", "tool", "TCP"):
        raise ValueError("unknown frame")
    p = radians(sum(q[1:]))
    return yaw @ [[cos(p), 0, sin(p)], [0, 1, 0], [-sin(p), 0, cos(p)]]


def velocity(q4, xyz3, frame):
    """Damped least squares for translation with exactly constant pitch."""
    target = rotation(q4, frame) @ _vector(xyz3, 3)
    # Eliminate wrist speed before solving, so damping cannot alter pitch.
    basis = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, -1, -1]])
    j = jacobian(q4)[:3] @ basis
    damping = 0.01  # mm/deg
    rates = np.linalg.solve(j.T @ j + damping**2 * (basis.T @ basis), j.T @ target)
    return (basis @ rates).tolist()


def jog_rates(q, rates, frame="B"):
    """Pitch-preserving TCP jog in degrees/s, quantized for dev54-arm2."""
    v = _vector(rates, 3)
    magnitude = max(abs(v))
    if not magnitude:
        raise ValueError("below_resolution")
    direction = rotation(q, frame) @ (v / magnitude)
    joint = np.array(velocity(q, direction, "B"))
    j = jacobian(q)[:3]
    # Near a singularity the damped solution may discard the requested axis.
    # Check the continuous solution before scaling or rounding can mask this.
    if np.linalg.norm(j @ joint - direction) > .05 * np.linalg.norm(direction):
        raise ValueError("unreachable_direction")
    scale = min(magnitude, 40 * DEG_PER_TICK / max(abs(joint)))
    target = direction * scale
    ticks = joint * scale / DEG_PER_TICK

    # Check at most eight adjacent integer combinations. Derive the wrist
    # from the other two pitch axes to prevent a one-tick/s pitch drift.
    candidates = []
    for b, s, e in product(*[(floor(t), ceil(t)) for t in ticks[:3]]):
        candidate = np.array([b, s, e, -s-e])
        if max(abs(candidate)) <= 40:
            angular = candidate * DEG_PER_TICK
            candidates.append((np.linalg.norm(j @ angular - target), angular))
    error, best = min(candidates, key=lambda item: item[0])
    # A slow translation may quantize to a diagonal or zero. The velocity
    # error bound limits the angular error to at most asin(0.2) (~11.5 deg).
    if error >= .2 * np.linalg.norm(target):
        raise ValueError("below_resolution")
    return best.tolist()


def track_base_jog(origin, q, velocity_b, nominal_ticks):
    """Reduce only axes contributing to cross-track error, in wire tick/s.

    Use the measured position, never elapsed time or accumulated missed steps.
    The thresholds are provisional for manual teaching, not accuracy claims.
    """
    direction = _vector(velocity_b, 3)
    direction /= max(abs(direction))
    direction /= np.linalg.norm(direction)
    delta = np.array(fk(q)) - origin
    along = float(direction @ delta[:3])
    error = delta[:3] - along * direction
    lateral = float(np.linalg.norm(error))
    pitch = float(delta[3])
    info = dict(along_mm=along, lateral_mm=lateral, pitch_deg=pitch,
                delta_mm=delta[:3].tolist(), reduced=False)
    if lateral >= 2.5 or abs(pitch) >= .6 or along <= -1.5:
        return None, info
    if lateral <= 1.:
        return nominal_ticks, info
    # Leave a dead band for encoder quantization. Start each calculation
    # from the nominal solution, not from a previously reduced command.
    jac = jacobian(q)[:3] * (np.array(SIGNS) * DEG_PER_TICK)
    worsening = (error @ jac) * nominal_ticks > 0
    factor = 1. - .75 * (lateral - 1.) / 1.5
    adjusted = np.array(nominal_ticks)
    adjusted[worsening] = np.trunc(adjusted[worsening] * factor).astype(int)
    if direction @ jac @ adjusted <= 0:
        return None, info
    info["reduced"] = bool(np.any(worsening))
    return adjusted.tolist(), info
