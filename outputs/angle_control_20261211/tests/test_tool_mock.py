import pytest

from app.mock_driver import MockDriver
from app.model import HOME_TICKS


def test_nonzero_tool_plan_final_pair_must_be_exact_before_dispatch():
    driver=MockDriver();driver.connect()
    target=list(HOME_TICKS);target[0]+=1
    plan=dict(start_ticks=list(HOME_TICKS),targets_ticks=target,samples_ticks=[list(HOME_TICKS),target])
    with pytest.raises(ValueError,match='4096'):
        driver.follow_tool_plan(plan,speed_ticks_s=40,acceleration_raw=2)
    assert not driver.motion_log
    assert driver.snapshot()['stationary']
