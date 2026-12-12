"""Offline XYZ adapter contract: no physical transport or camera is constructed."""
from pathlib import Path
import sys

import pytest


APP_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP_ROOT))
sys.path.insert(0, str(APP_ROOT / 'tests'))

from app.drivers import DriverError
from app.model import DEFAULT_IDENTITY
from test_hardware_driver import FakeService, connect, driver


def plan():
    return {
        'start_ticks': [2035, 2042, 2054, 2180, 2573, 2507],
        'targets_ticks': [2045, 2043, 2053, 2182, 2571, 2507],
        'waypoints_ticks': [[2040, 2042, 2054, 2181, 2572, 2507]],
    }


def refusal(d, **kwargs):
    with pytest.raises(DriverError) as caught:
        d.follow_tool_plan(plan(), **kwargs)
    assert caught.value.code == 'tool_trajectory_unsupported'
    return caught.value.status['tool_capabilities']


def test_refusal_explains_actual_protocol_and_encoder_gaps_without_device_access():
    d, service, factories, scans = driver()
    capability = refusal(d)
    assert capability['continuous_synchronized_xyz'] is False
    assert capability['service'] == 'runtime/control/service.py'
    assert capability['blockers'] == [
        'synchronized_trajectory_unavailable', 'encoder_joint_mapping_unverified',
    ]
    assert capability['encoder_mapping_required'] == [
        'joint_servo_assignment', 'cad_reference_encoder_ticks',
        'joint_positive_directions', 'ticks_per_radian',
        'installation_frame_transform', 'physical_mapping_validation',
    ]
    assert 'geometry_unverified' not in str(capability)
    assert not factories and not scans and not service.ops
    assert d._failure is None


@pytest.mark.parametrize('lease', [False, True])
def test_connected_refusal_does_not_acquire_lease_dispatch_or_stop(lease):
    d, service, factories, scans = driver()
    connect(d)
    service.current['lease'] = lease
    service.current['torque'] = [True] * 6
    before = d.snapshot()
    service.ops.clear()
    refusal(d)
    assert service.ops == []
    assert d.snapshot() == before
    assert len(factories) == len(scans) == 1
    assert d._failure is None
    d.disconnect()


def test_continuation_is_not_called_and_pose_is_not_used_as_a_trajectory():
    d, service, _, _ = driver()
    connect(d)
    service.ops.clear()

    def continuation(ticks):
        pytest.fail('Unsupported hardware must not request another waypoint')

    refusal(d, continuation=continuation)
    assert not service.ops
    d.disconnect()


@pytest.mark.parametrize('cancel_kind', ['stale_token', 'callback', 'disconnecting'])
def test_cancelled_plan_returns_cancellation_without_dispatch(cancel_kind):
    d, service, factories, scans = driver()
    token = d.prepare_motion()
    if cancel_kind == 'stale_token':
        d.signal_stop()
    elif cancel_kind == 'disconnecting':
        d._disconnecting = True
    result = d.follow_tool_plan(plan(), token=token,
                                cancelled=lambda: cancel_kind == 'callback')
    assert result['status'] == 'cancelled_before_dispatch'
    assert result['interrupted'] is True
    assert not factories and not scans and not service.ops
    assert d._failure is None


def test_refusal_does_not_change_existing_single_stop_and_torque_semantics():
    d, service, _, _ = driver()
    connect(d)
    service.current['torque'] = [True] * 6
    refusal(d)
    first = d.stop()
    second = d.stop()
    assert first == second
    assert first['stop_verified'] is True
    assert [op for op, _ in service.ops].count('stop') == 1
    assert service.current['torque'] == [True] * 6
    assert not any(op in ('move_pose', 'move_axis', 'home') for op, _ in service.ops)
    d.disconnect()


def test_geometry_flags_cannot_unlock_unsupported_execution():
    d, service, factories, scans = driver()
    supplied = dict(plan(), verified=True, hardware_xyz_ready=True,
                    cad_tcp_confirmed=True, encoder_mapping_verified=True)
    with pytest.raises(DriverError) as caught:
        d.follow_tool_plan(supplied)
    assert caught.value.code == 'tool_trajectory_unsupported'
    assert not factories and not scans and not service.ops


def test_capability_diagnostic_is_independent_for_each_request():
    d, _, _, _ = driver()
    first = refusal(d)
    first['blockers'].clear()
    first['encoder_mapping_required'].clear()
    second = refusal(d)
    assert len(second['blockers']) == 2
    assert len(second['encoder_mapping_required']) == 6


def test_default_identity_still_rejects_dev12_candidate():
    service = FakeService()
    service.current['firmware'] = '2.0.0-rc.9-dev.12'
    d, service, _, _ = driver(service)
    assert d.config['identity'] == DEFAULT_IDENTITY
    assert DEFAULT_IDENTITY['firmware'] == '2.0.0-rc.9-dev.9'
    with pytest.raises(DriverError, match='hardware_identity_mismatch'):
        connect(d)
    assert not any(op in ('begin', 'move_pose', 'move_axis', 'home') for op, _ in service.ops)
