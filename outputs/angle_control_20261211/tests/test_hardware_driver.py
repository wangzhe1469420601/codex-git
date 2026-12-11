"""Hardware driver checks use injected services and ports, never a real device."""
from __future__ import annotations

import copy
import threading
from types import SimpleNamespace

import pytest

from app.drivers import HardwareDriver, DriverError
from app.model import DEFAULT_IDENTITY, default_config


HOME = [2040, 2040, 2049, 2140, 2567, 2514]
HOME_ID = DEFAULT_IDENTITY["home_table_id"]
HOME_HASH = DEFAULT_IDENTITY["home_table_hash"]


def configuration():
    return default_config()


class OriginalServiceError(RuntimeError):
    code = "synthetic_servo_fault"


class FakeService:
    def __init__(self):
        self.ops = []
        self.failure = None
        self.cleanup_error = None
        self.current = dict(ids=[11, 12, 13, 14, 15, 1], home=list(HOME),
                            positions=[2035, 2042, 2052, 2180, 2573, 2507],
                            lease=False, state="ready", stationary=True, moving=[False] * 6, fault_active=False,
                            target_writes=0, firmware=DEFAULT_IDENTITY["firmware"], home_hash=DEFAULT_IDENTITY["home_hash"],
                            board_compensation={"table_id": DEFAULT_IDENTITY["ordinary_table_id"],
                                                "table_hash": DEFAULT_IDENTITY["ordinary_table_hash"],
                                                "home_table_id": HOME_ID, "home_table_hash": HOME_HASH})
        self.entered = threading.Event()
        self.unblock = threading.Event()
        self.block_move = False
        self.block_begin = False
        self.original_failure = None

    def open(self):
        self.ops.append(("open", {})); return copy.deepcopy(self.current)

    def snapshot(self):
        self.ops.append(("snapshot", {})); return copy.deepcopy(self.current)

    def begin(self, **fields):
        self.ops.append(("begin", fields))
        if self.block_begin:
            self.entered.set(); assert self.unblock.wait(2)
        self.current.update(lease=True, state="manual")
        return copy.deepcopy(self.current)

    def move_axis(self, axis, target_ticks, **fields):
        self.ops.append(("move_axis", {"axis": axis, "target_ticks": target_ticks, **fields}))
        return self.motion()

    def move_pose(self, targets_ticks, **fields):
        self.ops.append(("move_pose", {"targets_ticks": list(targets_ticks), **fields}))
        return self.motion()

    def motion(self):
        if self.original_failure is not None:
            raise self.original_failure
        if self.block_move:
            self.entered.set(); assert self.unblock.wait(2)
            return {"status": "interrupted", "feedback": copy.deepcopy(self.current)}
        self.current["target_writes"] += 1
        return {"status": "reached", "feedback": copy.deepcopy(self.current)}

    def home(self, **fields):
        self.ops.append(("home", fields)); self.current.update(lease=False, state="ready")
        return {"status": "reached", "feedback": copy.deepcopy(self.current)}

    def stop(self):
        self.ops.append(("stop", {})); self.unblock.set()
        return {"status": "stopped", "feedback": copy.deepcopy(self.current)}

    def close(self):
        self.ops.append(("close", {})); self.current["lease"] = False


def driver(service=None, *, ports=None):
    service = service or FakeService()
    factories, scans = [], []
    def factory(port, **fields):
        factories.append((port, fields)); return service
    def provider():
        scans.append(True)
        return ports if ports is not None else [SimpleNamespace(device="COM_FAKE", vid=0x10C4, pid=0xEA60)]
    return HardwareDriver(configuration(), service_factory=factory, port_provider=provider), service, factories, scans


def connect(d):
    return d.connect(workspace_clear=True, physical_stop_ready=True)


def test_constructor_and_snapshot_do_not_enumerate_or_open_ports():
    d, s, factories, scans = driver()
    value = d.snapshot()
    assert value is None or value.get("connected") is False
    assert not factories and not scans and not s.ops


def test_connect_opens_one_service_binds_home_and_only_holds_current_position():
    d, s, factories, scans = driver()
    result = connect(d)
    assert result["connected"] is True
    assert factories == [("COM_FAKE", dict(expected_home_table_id=HOME_ID, expected_home_table_hash=HOME_HASH))]
    assert len(scans) == 1
    assert [op for op, _ in s.ops if op != "snapshot"] == ["open", "begin"]
    d.disconnect()


def test_connect_requires_preparation_and_expected_cp210x_identity():
    d, _, factories, scans = driver()
    with pytest.raises((ValueError, DriverError)): d.connect()
    assert not factories and not scans
    d, _, factories, _ = driver(ports=[SimpleNamespace(device="COM_FAKE", vid=1, pid=2)])
    with pytest.raises((ValueError, DriverError)): connect(d)
    assert not factories


def test_snapshot_is_local_deep_copy_and_keeps_raw_board_fields():
    d, s, _, scans = driver(); connect(d)
    before = len(scans)
    value = d.snapshot(); value["positions"][0] = -1
    assert d.snapshot()["positions"][0] != -1 and len(scans) == before
    assert "board_compensation" in value and "target_writes" in value
    assert value["motion_active"] is False and value["moving"] == [False] * 6
    assert not any(op in {"status", "heartbeat"} for op, _ in s.ops)
    d.disconnect()


def test_target_calls_only_forward_original_ticks_and_parameters():
    d, s, _, _ = driver(); connect(d)
    d.move_axis("base", 1907, 40, 2)
    pose = [1907, 2040, 2056, 2140, 2567, 2514]
    d.move_pose(pose, 20, 1)
    assert next(fields for op, fields in s.ops if op == "move_axis") == dict(
        axis="base", target_ticks=1907, speed_ticks_s=40, acceleration_raw=2)
    assert next(fields for op, fields in s.ops if op == "move_pose") == dict(
        targets_ticks=pose, speed_ticks_s=20, acceleration_raw=1)
    assert not any("compensation_ticks" in fields for _, fields in s.ops)
    d.disconnect()


@pytest.mark.parametrize("speed,acceleration", [(0, 2), (201, 2), (40, 0), (40, 21), (True, 2)])
def test_invalid_motion_parameters_do_not_reach_service(speed, acceleration):
    d, s, _, _ = driver(); connect(d)
    with pytest.raises((ValueError, DriverError)): d.move_axis("base", 1907, speed, acceleration)
    assert not any(op == "move_axis" for op, _ in s.ops)
    d.disconnect()


def test_board_home_requires_confirmation_and_next_move_reuses_same_service():
    d, s, factories, _ = driver(); connect(d)
    safe = dict(type="board_home", targets_ticks=list(HOME), speed_ticks_s=40, acceleration_raw=2)
    with pytest.raises((ValueError, DriverError)): d.reset(safe)
    assert not any(op == "home" for op, _ in s.ops)
    result = d.reset(safe, confirmed=True)
    assert result["status"] == "reached" and d.snapshot()["connected"] is True
    assert d.snapshot()["lease"] is False
    d.move_axis("base", 1907, 40, 2)
    assert len(factories) == 1
    assert [op for op, _ in s.ops].count("begin") == 2
    d.disconnect()


def test_board_home_cannot_claim_a_different_reset_speed():
    d, s, _, _ = driver(); connect(d)
    with pytest.raises((ValueError, DriverError)):
        d.reset(dict(type="board_home", targets_ticks=list(HOME), speed_ticks_s=20, acceleration_raw=2), confirmed=True)
    assert not any(op == "home" for op, _ in s.ops)
    d.disconnect()


def test_custom_reset_uses_confirmed_low_speed_paired_pose():
    d, s, _, _ = driver(); connect(d)
    pose = [1907, 2040, 2056, 2140, 2567, 2514]
    d.reset(dict(type="custom", targets_ticks=pose, speed_ticks_s=20, acceleration_raw=1), confirmed=True)
    assert next(fields for op, fields in s.ops if op == "move_pose")["targets_ticks"] == pose
    assert not any(op == "home" for op, _ in s.ops)
    d.disconnect()


def test_service_failure_is_preserved_and_never_recovered_or_retried():
    d, s, _, _ = driver(); connect(d)
    error = OriginalServiceError("exact original service error")
    s.original_failure = error
    with pytest.raises(OriginalServiceError) as caught: d.move_axis("base", 1907, 40, 2)
    assert caught.value is error and caught.value.code == "synthetic_servo_fault"
    assert [op for op, _ in s.ops].count("move_axis") == 1
    assert not any(op in {"recover", "home", "stop"} for op, _ in s.ops)
    d.disconnect()


def test_stop_interrupts_active_move_without_waiting_for_driver_operation_lock():
    d, s, _, _ = driver(); connect(d); s.block_move = True
    results = []
    worker = threading.Thread(target=lambda: results.append(d.move_axis("base", 1907, 40, 2)))
    worker.start(); assert s.entered.wait(.5)
    stopped = d.stop(); worker.join(.75)
    assert not worker.is_alive() and stopped["status"] == "stopped"
    assert results[0]["status"] == "interrupted"
    d.disconnect()


def test_stop_during_new_lease_acquisition_prevents_stale_target_dispatch():
    d, s, _, _ = driver(); connect(d)
    d.reset(dict(type="board_home", targets_ticks=list(HOME), speed_ticks_s=40, acceleration_raw=2), confirmed=True)
    s.block_begin = True
    results = []
    worker = threading.Thread(target=lambda: results.append(d.move_axis("base", 1907, 40, 2)))
    worker.start(); assert s.entered.wait(.5)
    d.stop(); worker.join(.75)
    assert not worker.is_alive()
    assert results[0]["status"] in {"interrupted", "cancelled_before_dispatch"}
    assert not any(op == "move_axis" for op, _ in s.ops)
    d.disconnect()


def test_disconnect_stops_active_worker_then_closes_same_service():
    d, s, factories, _ = driver(); connect(d); s.block_move = True
    result = []
    worker = threading.Thread(target=lambda: result.append(d.move_axis("base", 1907, 40, 2)))
    worker.start(); assert s.entered.wait(.5)
    closed = d.disconnect(); worker.join(.75)
    assert not worker.is_alive() and closed["port_closed"] is True
    assert len(factories) == 1 and d.snapshot()["connected"] is False
    ops = [op for op, _ in s.ops]
    assert ops.index("stop") < ops.index("close")


def test_failed_close_does_not_claim_port_released():
    d, s, _, _ = driver(); connect(d)
    error = OriginalServiceError("close failed")
    def close(): raise error
    s.close = close
    with pytest.raises(OriginalServiceError) as caught: d.disconnect()
    assert caught.value is error and d.snapshot()["connected"] is True
    assert d.snapshot()["error"] == error.code


def test_connect_rejects_wrong_board_table_before_begin():
    service = FakeService()
    service.current["board_compensation"]["home_table_hash"] = "c" * 64
    d, s, _, _ = driver(service)
    with pytest.raises(DriverError) as caught: connect(d)
    assert caught.value.code == "hardware_identity_mismatch"
    assert [op for op, _ in s.ops if op != "snapshot"] == ["open", "close"]


def test_old_queued_token_cannot_move_after_stop():
    d, s, _, _ = driver(); connect(d)
    token = d.prepare_motion()
    d.signal_stop()
    result = d.move_axis("base", 1907, 40, 2, token=token)
    assert result["interrupted"] is True and result["error"] is None
    assert not any(op == "move_axis" for op, _ in s.ops)
    d.disconnect()


def test_callback_cancelled_before_entry_is_not_a_fault():
    d, s, _, _ = driver(); connect(d)
    result = d.move_pose([1907, 2040, 2056, 2140, 2567, 2514], 40, 2, cancelled=lambda: True)
    assert result["interrupted"] is True and result["error"] is None
    assert not any(op == "move_pose" for op, _ in s.ops)
    d.disconnect()


def test_callback_checked_inside_actual_service_dispatch_boundary():
    cancelled = [False]
    class DispatchService(FakeService):
        def __init__(self):
            super().__init__()
            self._control_state = threading.RLock()
        def _dispatch(self, generation, op, **fields):
            self.ops.append(("actual_target_write", fields))
            return {"status": "reached"}
        def move_axis(self, axis, target_ticks, **fields):
            cancelled[0] = True  # Controller stop arrives after the public driver precheck.
            result = self._dispatch(0, "move_axis", axis=axis, target=target_ticks, **fields)
            return result if result is not None else {"status": "cancelled_before_dispatch"}
    d, s, _, _ = driver(DispatchService()); connect(d)
    result = d.move_axis("base", 1907, 40, 2, cancelled=lambda: cancelled[0])
    assert result["interrupted"] is True and result["error"] is None
    assert not any(op == "actual_target_write" for op, _ in s.ops)
    d.disconnect()


def test_stop_failure_is_original_and_disconnect_still_attempts_close():
    d, s, _, _ = driver(); connect(d)
    error = OriginalServiceError("stop feedback unavailable")
    def stop(): raise error
    s.stop = stop
    with pytest.raises(OriginalServiceError) as caught: d.disconnect()
    assert caught.value is error
    assert any(op == "close" for op, _ in s.ops)
    assert d.snapshot()["connected"] is False
    assert d.snapshot()["stop_verified"] is False


def test_frozen_service_sticky_error_after_actual_close_keeps_port_closed_fact():
    d, s, _, _ = driver(); connect(d)
    error = OriginalServiceError("previous sticky fault")
    s._opened = True
    def close():
        s._opened = False
        raise error
    s.close = close
    result = d.disconnect()
    assert result["port_closed"] is True and result["stop_verified"] is False
    assert result["cleanup_error"]["code"] == error.code
    assert d.snapshot()["connected"] is False
    assert d.snapshot()["error"] == error.code


def test_fault_latches_new_moves_without_automatic_stop_or_retry():
    d, s, _, _ = driver(); connect(d)
    error = OriginalServiceError("first")
    s.original_failure = error
    with pytest.raises(OriginalServiceError): d.move_axis("base", 1907, 40, 2)
    s.original_failure = None
    with pytest.raises(OriginalServiceError) as caught: d.move_axis("base", 1908, 40, 2)
    assert caught.value is error
    assert [op for op, _ in s.ops].count("move_axis") == 1
    assert not any(op in {"recover", "home", "stop"} for op, _ in s.ops)
    d.disconnect()


def test_snapshot_exposes_independent_heartbeat_failure_without_serial_polling():
    d, s, _, scans = driver(); connect(d)
    s.failure = OriginalServiceError("independent heartbeat fault")
    count = len(scans)
    value = d.snapshot()
    assert value["error"] == s.failure.code
    assert value["driver_error"] == s.failure.code and value["fault_active"] is True
    assert value["stop_verified"] is False and len(scans) == count
    assert not any(op in {"status", "heartbeat"} for op, _ in s.ops)
    d.disconnect()


def test_controller_stop_then_disconnect_attempts_underlying_stop_only_once():
    d, s, _, _ = driver(); connect(d)
    d.move_axis("base", 1907, 40, 2)
    d.stop(); d.disconnect()
    assert [op for op, _ in s.ops].count("stop") == 1


def test_failed_stop_is_not_retried_by_disconnect():
    d, s, _, _ = driver(); connect(d)
    attempts = []
    error = OriginalServiceError("stop timed out")
    def stop():
        attempts.append(True)
        raise error
    s.stop = stop
    with pytest.raises(OriginalServiceError): d.stop()
    with pytest.raises(OriginalServiceError): d.disconnect()
    assert len(attempts) == 1
    assert d.snapshot()["connected"] is False


def test_new_explicit_motion_allows_its_own_single_stop():
    d, s, _, _ = driver(); connect(d)
    d.move_axis("base", 1907, 40, 2); d.stop()
    d.move_axis("base", 1908, 40, 2); d.stop(); d.disconnect()
    assert [op for op, _ in s.ops].count("stop") == 2


def test_signal_stop_does_not_wait_for_frozen_service_dispatch_io_lock():
    d, s, _, _ = driver(); connect(d)
    s._interrupt = threading.Event()
    held, release = threading.Event(), threading.Event()
    io = threading.Lock()
    def in_flight_reply():
        with io:
            held.set(); assert release.wait(2)
    def signal():
        with io: s._interrupt.set()
    s._signal_stop = signal
    reply = threading.Thread(target=in_flight_reply); reply.start(); assert held.wait(.5)
    completed = threading.Event()
    stopper = threading.Thread(target=lambda: (d.signal_stop(), completed.set()))
    stopper.start()
    try:
        assert completed.wait(.25)
        assert s._interrupt.is_set()
    finally:
        release.set(); reply.join(.5); stopper.join(.5)
        d.disconnect()
