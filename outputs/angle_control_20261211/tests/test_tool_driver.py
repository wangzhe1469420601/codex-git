"""Tool T adapter contract uses fake services, never opens a physical port."""
import threading
from concurrent.futures import ThreadPoolExecutor

import pytest

from app.drivers import DriverError
from test_hardware_driver import FakeService, driver, connect


class GripperService(FakeService):
    def __init__(self):
        super().__init__()
        self.block_status = False

    def status(self):
        self.ops.append(('status', {}))
        if self.block_status:
            self.entered.set()
            assert self.unblock.wait(2)
        return dict(self.current, positions=list(self.current['positions']))

    def open_gripper(self, target_tick, **fields):
        self.ops.append(('open_gripper', {'target_tick': target_tick, **fields}))
        return self.motion()

    def close_gripper(self, target_tick, **fields):
        self.ops.append(('close_gripper', {'target_tick': target_tick, **fields}))
        return self.motion()


@pytest.mark.parametrize('delta,operation', [(-20, 'open_gripper'), (20, 'close_gripper')])
def test_t_uses_existing_contact_aware_service(delta, operation):
    d,s,_,_ = driver(GripperService()); connect(d)
    start=s.current['positions'][5]
    d.move_gripper_tool(start+delta, expected_tick=start)
    calls=[op for op,_ in s.ops]
    assert calls.count(operation)==1
    assert 'move_pose' not in calls and 'home' not in calls
    d.disconnect()


def test_new_feedback_change_rejects_gripper_before_target_write():
    d,s,_,_ = driver(GripperService()); connect(d)
    with pytest.raises(DriverError, match='tool_start_pose_changed'):
        d.move_gripper_tool(2400, expected_tick=2500)
    assert not any(op in ('open_gripper','close_gripper','move_axis') for op,_ in s.ops)
    d.disconnect()


def test_stop_while_fresh_status_in_flight_wins_before_gripper_dispatch():
    d,s,_,_ = driver(GripperService()); connect(d)
    start=s.current['positions'][5]; s.block_status=True
    with ThreadPoolExecutor(1) as pool:
        pending=pool.submit(d.move_gripper_tool,start-20,expected_tick=start)
        assert s.entered.wait(2)
        d.signal_stop();s.unblock.set()
        assert pending.result(2)['interrupted'] is True
    assert not any(op in ('open_gripper','close_gripper') for op,_ in s.ops)
    d.disconnect()


def test_xyz_refusal_does_not_construct_service_or_enumerate_ports():
    d,s,factories,scans=driver(GripperService())
    with pytest.raises(DriverError,match='tool_trajectory_unsupported'):
        d.follow_tool_plan({})
    assert not factories and not scans and not s.ops
