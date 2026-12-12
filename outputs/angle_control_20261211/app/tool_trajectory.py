"""Convert checked CAD joint paths to a lazy stream of board-time waypoints."""
from __future__ import annotations

import math


def timed_points(plan, *, speed_ticks_s, continuation=None, cancelled=lambda: False,
                 check_target=None, check_segment=None, check_plan=None):
    """Yield absolute times; continuous replanning starts at the queued endpoint.

    The firmware enforces feedback tracking, lease, buffer and execution time.
    This generator schedules joint targets; it does not predict servo dynamics.
    """
    if type(speed_ticks_s) is not int or not 1 <= speed_ticks_s <= 200:
        raise ValueError('trajectory_speed_invalid')
    elapsed_ms = 0
    previous = list(plan['start_ticks'])
    gripper = previous[5]
    while not cancelled():
        if check_plan:
            check_plan(plan)
        if list(plan['start_ticks']) != previous:
            raise ValueError('trajectory_plan_discontinuity')
        points = plan.get('samples_ticks')
        if not isinstance(points, list) or not points or points[0] != previous:
            raise ValueError('trajectory_samples_invalid')
        if points[-1] != plan['targets_ticks']:
            raise ValueError('trajectory_endpoint_mismatch')
        validated = []
        prior = previous
        for target in points[1:]:
            if (not isinstance(target, list) or len(target) != 6
                    or any(type(value) is not int for value in target)):
                raise ValueError('trajectory_integer_ticks_required')
            if target[1] + target[2] != 4096 or target[5] != gripper:
                raise ValueError('trajectory_pair_or_gripper_changed')
            if check_target:
                for index, value in enumerate(target):
                    check_target(index, value)
            if check_segment:
                check_segment(prior, target)
            validated.append(target[:])
            prior = target
        if not validated or validated[-1] == previous:
            raise ValueError('trajectory_empty_motion')
        for target in validated:
            if cancelled():
                return
            displacement = max(abs(a-b) for a, b in zip(target, previous))
            if displacement == 0:
                continue
            # A minimum segment length provides useful rolling lookahead at
            # 115200 baud. It is not the firmware interpolation update period.
            elapsed_ms += max(100, math.ceil(displacement * 1000 / speed_ticks_s))
            if elapsed_ms > 120000:
                raise ValueError('trajectory_duration_limit_release_required')
            yield {'t_ms': elapsed_ms, 'targets_ticks': target[:]}
            previous = target
        if continuation is None or cancelled():
            return
        plan = continuation(previous[:])
