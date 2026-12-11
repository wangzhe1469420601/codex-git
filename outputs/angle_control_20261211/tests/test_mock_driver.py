import threading
import time

import pytest

from app.mock_driver import MockDriver, MockError
from app.model import AXES, HOME_TICKS, ConfigError, default_config, validate_pose


def wait_moving(driver):
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        if driver.snapshot()['moving']:
            return
        time.sleep(.002)
    pytest.fail('mock motion did not start')


def test_disconnected_default_connect_never_commands_home():
    driver = MockDriver()
    assert not driver.snapshot()['connected']
    status = driver.connect()
    assert status['positions'] == list(HOME_TICKS)
    assert status['torque_on'] and status['stationary']
    assert driver.motion_log == []
    assert not driver.disconnect()['connected']
    assert driver.motion_log == []


def test_axis_pose_and_board_home_preserve_distinct_shoulder_rules():
    config = default_config()
    driver = MockDriver(config, motion_duration_s=0)
    driver.connect()
    single = driver.move_axis('shoulder', 2100, 40, 2)
    assert single['positions'][1:3] == [2100, 1996]
    pose = validate_pose(config, dict.fromkeys(AXES, 0))
    assert driver.move_pose(pose, 40, 2)['positions'][1:3] == [2040, 2056]
    with pytest.raises(ConfigError):
        driver.reset(config['safe_pose'])
    assert driver.reset(config['safe_pose'], confirmed=True)['positions'] == list(HOME_TICKS)
    assert driver.motion_log[-1] == {'op': 'home', 'targets_ticks': list(HOME_TICKS), 'speed_ticks_s': 40, 'acceleration_raw': 2}


def test_low_speed_custom_reset_uses_pose_and_validation_happens_before_write():
    config = default_config()
    driver = MockDriver(config, motion_duration_s=0)
    driver.connect()
    safe = {'type': 'custom', 'targets_ticks': validate_pose(config, dict.fromkeys(AXES, 0)), 'speed_ticks_s': 10, 'acceleration_raw': 1}
    assert driver.reset(safe, confirmed=True)['reached']
    assert driver.motion_log[-1]['speed_ticks_s'] == 10
    count = len(driver.motion_log)
    with pytest.raises(ConfigError):
        driver.move_pose(list(HOME_TICKS), 40, 2)
    with pytest.raises(ConfigError):
        driver.move_axis('base', True, 40, 2)
    with pytest.raises(ConfigError):
        driver.move_axis('base', 2100, 201, 2)
    assert len(driver.motion_log) == count


def test_stop_from_another_thread_interrupts_interpolation_and_holds_torque():
    driver = MockDriver(motion_duration_s=.5)
    driver.connect()
    results = []
    thread = threading.Thread(target=lambda: results.append(driver.move_axis('base', 3000, 40, 2)))
    thread.start()
    wait_moving(driver)
    time.sleep(.03)
    middle = driver.snapshot()['positions'][0]
    assert HOME_TICKS[0] < middle < 3000
    stopped = driver.stop()
    thread.join(timeout=.3)
    assert not thread.is_alive()
    assert results[0]['interrupted'] and results[0]['torque_on']
    assert stopped['stop_verified'] and stopped['stationary']
    actual = driver.snapshot()['positions']
    time.sleep(.02)
    assert driver.snapshot()['positions'] == actual
    assert actual[0] != 3000
    assert [entry['op'] for entry in driver.motion_log] == ['move_axis', 'stop']
    assert driver.snapshot()['fault'] is None


def test_stop_invalidates_queued_token_without_resetting_stop_signal():
    driver = MockDriver(motion_duration_s=0)
    driver.connect()
    token = driver.prepare_motion()
    driver.signal_stop()
    driver.stop()
    before = len(driver.motion_log)
    result = driver.move_axis('base', 2200, 40, 2, token=token)
    assert result['interrupted'] and result['reason'] == 'cancelled_before_dispatch'
    assert len(driver.motion_log) == before
    assert result['fault'] is None
    new_token = driver.prepare_motion()
    assert driver.move_axis('base', 2100, 40, 2, token=new_token)['reached']


def test_cancel_callback_before_write_and_during_motion_is_nonfault():
    driver = MockDriver(motion_duration_s=.3)
    driver.connect()
    cancelled = threading.Event()
    cancelled.set()
    result = driver.move_axis('base', 2200, 40, 2, cancelled=cancelled.is_set)
    assert result['interrupted'] and driver.motion_log == []
    cancelled.clear()
    results = []
    thread = threading.Thread(target=lambda: results.append(driver.move_axis('base', 3000, 40, 2, cancelled=cancelled.is_set)))
    thread.start()
    wait_moving(driver)
    cancelled.set()
    thread.join(timeout=.3)
    assert not thread.is_alive()
    assert results[0]['interrupted'] and results[0]['fault'] is None
    assert results[0]['positions'][0] != 3000


@pytest.mark.parametrize('kind', ['timeout', 'disconnect', 'servo_error', 'arrival_timeout', 'stale'])
def test_injected_failures_latch_and_never_auto_retry(kind):
    driver = MockDriver(motion_duration_s=.005)
    driver.connect()
    driver.inject_error(kind)
    with pytest.raises(MockError) as failure:
        driver.move_axis('base', 2200, 40, 2)
    assert failure.value.code == kind
    assert driver.snapshot()['fault']['reason'] == kind
    assert not driver.snapshot()['reached']
    count = len(driver.motion_log)
    with pytest.raises(MockError, match='fault_latched'):
        driver.move_axis('base', 2300, 40, 2)
    assert len(driver.motion_log) == count
    target_before_stop = driver.snapshot()['targets']
    stopped = driver.stop()
    assert stopped['torque_on']
    if kind in ('timeout', 'disconnect', 'stale'):
        assert not stopped['stop_verified']
        assert not stopped['stationary']
        assert stopped['targets'] == target_before_stop
    with pytest.raises(MockError, match='fault_latched'):
        driver.connect()
    assert driver.disconnect()['fault']['reason'] == kind


def test_no_motion_when_not_connected_or_invalid_parameters():
    driver = MockDriver(motion_duration_s=0)
    with pytest.raises(MockError, match='not_connected'):
        driver.move_axis('base', 2100, 40, 2)
    assert driver.motion_log == []
    driver.connect()
    with pytest.raises(ConfigError):
        driver.move_axis('base', 2100, 0, 2)
    with pytest.raises(ConfigError):
        driver.move_axis('base', 2100, 40, True)
    assert driver.motion_log == []
