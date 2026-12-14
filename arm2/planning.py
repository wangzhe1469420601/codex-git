"""Plan complete dev50 trajectories before transmitting the first point."""
from math import ceil
import numpy as np
from . import kinematics as k
from .control import LIMITS, checked, vector

POINT_MS = 80
MAX_STEP = 40 * POINT_MS // 1000
MARGIN = 8 + 8  # POSITION_TOLERANCE plus the 200 ms firmware gap guard


def plan(ticks, cmd, request, *, drive=None):
    start = np.array(k.from_ticks(ticks))
    if drive is not None:
        k.from_ticks(drive)
        if abs(sum(drive[1:3]) - 4096) > 8:
            raise ValueError("trajectory_drive_pair")
    origin_pair = sum(ticks[1:3])

    def target(q):
        t = checked(q, ticks[5])
        t[2] = origin_pair - t[1]
        for i, (low, high) in enumerate(LIMITS):
            margin = MARGIN if i < 5 else 0
            if not low + margin <= t[i] <= high - margin:
                raise ValueError("trajectory_target_limit")
            if drive is not None and not low + margin <= drive[i]+t[i]-ticks[i] <= high - margin:
                raise ValueError("trajectory_drive_limit")
        return t

    target(start)
    if cmd == "movej":
        end = vector(request["q"], 4, 180)
        def waypoint(s, seed):
            return start + (end - start)*s
    elif cmd == "movel":
        pose = request["pose"]
        if not isinstance(pose, (list, tuple)) or len(pose) not in (3, 4):
            raise ValueError("invalid_pose")
        a = np.array(k.fk(start))
        b = vector(pose, len(pose), 1500)
        pitch = request.get("pitch", "hold" if len(pose) == 3 else "target")
        if pitch == "hold" and len(b) == 3:
            b = np.append(b, a[3])
        elif pitch == "free" and len(b) == 3:
            a = a[:3]
        elif pitch != "target" or len(b) != 4:
            raise ValueError("invalid_pitch_mode")
        solve = k.free_ik if pitch == "free" else k.ik
        def waypoint(s, seed):
            return solve(a + (b-a)*s, seed)
        end = waypoint(1, start)
    else:
        raise ValueError("unknown_trajectory")
    final = target(end)
    distance = max(abs(x-y) for x, y in zip(final, ticks))
    # The maximum derivative of smoothstep is 1.5. Refine nonlinear IK
    # segments until every rounded (not just ideal) interval fits dev50.
    n = max(3, ceil(1.5 * distance / MAX_STEP))
    while n * POINT_MS <= 120000:
        points = []
        prev, seed = ticks, start
        for i in range(1, n+1):
            u = i/n
            seed = waypoint(u*u*(3-2*u), seed)
            t = target(seed)
            if max(abs(x-y) for x, y in zip(t, prev)) > MAX_STEP:
                break
            points.append(dict(point_seq=i, t_ms=i*POINT_MS, targets=t))
            prev = t
        else:
            return points
        n = ceil(n * 1.3)
    raise ValueError("trajectory_rate_or_duration_limit")

