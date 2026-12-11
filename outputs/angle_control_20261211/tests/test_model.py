import copy
import json
import math

import pytest

from app.model import (AXES, AXIS_INDEX, HOME_HASH, HOME_TICKS, PROFILE_LIMITS,
                       TICKS_PER_DEGREE, ConfigError, angle_to_tick, default_config,
                       load_config, save_config, speed_to_ticks, tick_to_angle,
                       validate_acceleration, validate_config, validate_pose,
                       validate_safe_pose)


def test_defaults_are_detached_and_angle_units_are_encoder_ticks():
    config = default_config()
    assert validate_config(config) == config
    assert config["motion"]["speed_deg_s"] == 3.515625
    for axis in AXES:
        assert angle_to_tick(config, axis, 0) == HOME_TICKS[AXIS_INDEX[axis]]
        assert tick_to_angle(config, axis, HOME_TICKS[AXIS_INDEX[axis]]) == 0
    config["axes"]["base"]["max_deg"] = 1
    assert default_config()["axes"]["base"]["max_deg"] > 1


def test_ordinary_pose_and_board_home_are_distinct():
    config = default_config()
    ordinary = validate_pose(config, dict.fromkeys(AXES, 0))
    assert ordinary == [2040, 2040, 2056, 2140, 2567, 2514]
    assert ordinary[1] + ordinary[2] == 4096
    assert config["safe_pose"]["targets_ticks"] == list(HOME_TICKS)
    assert sum(config["safe_pose"]["targets_ticks"][1:3]) == 4089
    assert config["identity"]["home_hash"] == HOME_HASH


@pytest.mark.parametrize("axis", AXES)
def test_roundtrip_and_exact_profile_boundaries(axis):
    config = default_config()
    index = AXIS_INDEX[axis]
    low, high = PROFILE_LIMITS[index]
    if axis == "shoulder":
        low = max(low, 4096 - PROFILE_LIMITS[2][1])
        high = min(high, 4096 - PROFILE_LIMITS[2][0])
    for tick in [low, HOME_TICKS[index], high]:
        assert angle_to_tick(config, axis, tick_to_angle(config, axis, tick)) == tick
    for angle in [config["axes"][axis]["min_deg"] - 1e-7, config["axes"][axis]["max_deg"] + 1e-7]:
        with pytest.raises(ConfigError):
            angle_to_tick(config, axis, angle)


@pytest.mark.parametrize("value", [True, False, float("nan"), float("inf"), -float("inf"), "1", None])
def test_illegal_angle_and_speed_rejected(value):
    config = default_config()
    with pytest.raises(ConfigError):
        angle_to_tick(config, "base", value)
    with pytest.raises(ConfigError):
        speed_to_ticks(config, value)


def test_soft_limits_can_narrow_but_no_rounding_escape():
    config = default_config()
    config["axes"]["base"].update(min_deg=-1, max_deg=1)
    assert angle_to_tick(config, "base", 1) == round(2040 + TICKS_PER_DEGREE)
    with pytest.raises(ConfigError):
        angle_to_tick(config, "base", 1 + 1e-8)
    config["axes"]["base"]["max_deg"] = default_config()["axes"]["base"]["max_deg"] + 1e-8
    with pytest.raises(ConfigError):
        validate_config(config)


def test_profile_follower_intersection_and_no_widening():
    config = default_config()
    config["servo_limits"][2] = [1900, 2100]
    low, high = 4096 - 2100, 4096 - 1900
    config["axes"]["shoulder"] = {"min_deg": (low - 2040) / TICKS_PER_DEGREE,
                                   "max_deg": (high - 2040) / TICKS_PER_DEGREE}
    assert validate_pose(config, dict.fromkeys(AXES, 0))[2] == 2056
    with pytest.raises(ConfigError):
        angle_to_tick(config, "shoulder", config["axes"]["shoulder"]["max_deg"] + .001)
    config = default_config()
    config["servo_limits"][0][1] = 4096
    with pytest.raises(ConfigError):
        validate_config(config)


@pytest.mark.parametrize("bad", [{}, {"base": 1}, {**dict.fromkeys(AXES, 0), "extra": 0}])
def test_pose_requires_all_five_axes(bad):
    with pytest.raises(ConfigError):
        validate_pose(default_config(), bad)


def test_board_home_limits_and_fixed_firmware_motion_parameters():
    config = default_config()
    for key, value in [("speed_ticks_s", 20), ("acceleration_raw", 1), ("targets_ticks", validate_pose(config, dict.fromkeys(AXES, 0)))]:
        safe = copy.deepcopy(config["safe_pose"])
        safe[key] = value
        with pytest.raises(ConfigError):
            validate_safe_pose(config, safe)
    custom = {"type": "custom", "targets_ticks": validate_pose(config, dict.fromkeys(AXES, 0)), "speed_ticks_s": 10, "acceleration_raw": 1}
    assert validate_safe_pose(config, custom) == custom
    custom["targets_ticks"][2] = 2049
    with pytest.raises(ConfigError):
        validate_safe_pose(config, custom)


@pytest.mark.parametrize("raw", [True, 0, 21, 1.5, float("nan")])
def test_acceleration_is_raw_integer_only(raw):
    with pytest.raises(ConfigError):
        validate_acceleration(raw)


def test_speed_conversion_rejects_outside_bounds_before_round():
    config = default_config()
    assert speed_to_ticks(config, 3.515625) == 40
    assert speed_to_ticks(config, 200 / TICKS_PER_DEGREE) == 200
    assert speed_to_ticks(config, 1 / TICKS_PER_DEGREE) == 1
    for value in [0, .99 / TICKS_PER_DEGREE, 200.01 / TICKS_PER_DEGREE]:
        with pytest.raises(ConfigError):
            speed_to_ticks(config, value)


def test_config_identity_bool_and_nonfinite_limits_fail():
    for path, value in [(('identity', 'home_hash'), '0' * 64), (('axes', 'base', 'min_deg'), True),
                        (('axes', 'base', 'max_deg'), float('inf')), (('servo_limits', 0, 0), False)]:
        config = default_config()
        location = config
        for key in path[:-1]:
            location = location[key]
        location[path[-1]] = value
        with pytest.raises(ConfigError):
            validate_config(config)


def test_atomic_save_and_invalid_config_preserves_existing(tmp_path):
    path = tmp_path / 'settings.json'
    expected = save_config(path, default_config())
    assert load_config(path) == expected
    before = path.read_bytes()
    bad = default_config()
    bad['safe_pose']['speed_ticks_s'] = 20
    with pytest.raises(ConfigError):
        save_config(path, bad)
    assert path.read_bytes() == before
    assert sorted(p.name for p in tmp_path.iterdir()) == ['settings.json']


def test_atomic_replace_failure_does_not_damage_previous_file(tmp_path, monkeypatch):
    path = tmp_path / 'settings.json'
    save_config(path, default_config())
    before = path.read_bytes()
    def fail_replace(*args):
        raise OSError('simulated replace failure')
    monkeypatch.setattr('app.model.os.replace', fail_replace)
    with pytest.raises(OSError):
        save_config(path, default_config())
    assert path.read_bytes() == before
    assert len(list(tmp_path.iterdir())) == 1


def test_custom_reset_cannot_exceed_board_home_low_speed():
    config = default_config()
    custom = {"type": "custom", "targets_ticks": validate_pose(config, dict.fromkeys(AXES, 0)),
              "speed_ticks_s": 41, "acceleration_raw": 2}
    with pytest.raises(ConfigError, match="40"):
        validate_safe_pose(config, custom)
    assert speed_to_ticks(config, 200 / TICKS_PER_DEGREE) == 200
