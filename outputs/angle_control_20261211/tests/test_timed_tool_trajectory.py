import itertools

import pytest

from app.tool_trajectory import timed_points
from app.model import default_config, validate_config, TOOL_RUNTIME, TOOL_IDENTITY


def path(start=None):
    start = start or [2048, 2048, 2048, 2140, 2567, 2514]
    end = [start[0]+3, start[1]+1, start[2]-1, *start[3:]]
    return dict(start_ticks=start, samples_ticks=[start, end], targets_ticks=end)


def test_absolute_timing_and_continuous_endpoints():
    calls = []
    def more(ticks):
        calls.append(ticks[:])
        return path(ticks)
    points = list(itertools.islice(timed_points(path(), speed_ticks_s=12, continuation=more), 30))
    assert [p['t_ms'] for p in points] == list(range(250, 7501, 250))
    assert calls[0] == points[0]['targets_ticks']
    assert all(p['targets_ticks'][5] == 2514 for p in points)
    assert all(sum(p['targets_ticks'][1:3]) == 4096 for p in points)


def test_cancellation_does_not_generate_another_horizon():
    stopped = False
    def more(_):
        pytest.fail('No new plan after release')
    iterator = timed_points(path(), speed_ticks_s=40, continuation=more, cancelled=lambda: stopped)
    assert next(iterator)['t_ms'] == 100
    stopped = True
    assert list(iterator) == []


@pytest.mark.parametrize('index,change', [(5, 1), (2, 1)])
def test_gripper_and_pair_rejected_before_first_yield(index, change):
    plan = path()
    plan['targets_ticks'][index] += change
    with pytest.raises(ValueError, match='pair_or_gripper'):
        next(timed_points(plan, speed_ticks_s=40))


def test_all_horizon_targets_checked_before_exposure():
    plan = path()
    second = plan['targets_ticks'][:]
    second[0] = 9999
    plan['samples_ticks'].append(second)
    plan['targets_ticks'] = second
    def check(_, value):
        if value > 4095:
            raise ValueError('joint_limit')
    with pytest.raises(ValueError, match='joint_limit'):
        next(timed_points(plan, speed_ticks_s=40, check_target=check))


def test_runtime_identity_is_explicit_and_legacy_is_preserved():
    legacy = default_config()
    assert validate_config(legacy) == legacy
    candidate = dict(legacy, runtime_profile=TOOL_RUNTIME, identity=TOOL_IDENTITY, encoder_mapping=None)
    assert validate_config(candidate) == candidate
    with pytest.raises(ValueError, match='identity mismatch'):
        validate_config(dict(legacy, identity=TOOL_IDENTITY))
