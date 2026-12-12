"""Real hardware adapter. Construction and snapshots never open or scan ports."""
from __future__ import annotations

import copy
from pathlib import Path
import sys
import threading

from .model import AXIS_INDEX, HOME_TICKS, TICKS_PER_DEGREE, TOOL_RUNTIME, validate_config, validate_safe_pose


class DriverError(RuntimeError):
    def __init__(self, code, status=None):
        self.code = code
        self.status = copy.deepcopy(status)
        super().__init__(code)


def _runtime(profile="legacy-dev9"):
    root = Path(__file__).resolve().parents[1]
    folder = (root.parent / "tool_trajectory_20261212/client"
              if profile == TOOL_RUNTIME else root / "runtime")
    for name in ("control", "arm_absolute_client"):
        module = sys.modules.get(name)
        if module is not None and not Path(module.__file__).resolve().is_relative_to(folder.resolve()):
            raise DriverError("runtime_already_loaded_restart_required")
    path = str(folder)
    if path in sys.path:
        sys.path.remove(path)
    sys.path.insert(0, path)


def _ports():
    from serial.tools import list_ports
    return list_ports.comports()


def _service(port, *, expected_home_table_id, expected_home_table_hash):
    _runtime()
    from arm_absolute_client.transport import SerialTransport
    from control.service import UnifiedControlService
    return UnifiedControlService(
        SerialTransport(port), expected_home_table_id=expected_home_table_id,
        expected_home_table_hash=expected_home_table_hash)


def _trajectory_service(port, *, expected_home_table_id, expected_home_table_hash):
    _runtime(TOOL_RUNTIME)
    from arm_absolute_client.transport import SerialTransport
    from control.service import UnifiedControlService
    # Device table identity is compared by _identity before lease acquisition.
    return UnifiedControlService(SerialTransport(port))


class HardwareDriver:
    """One service and transport; stop runs outside the motion operation lock.

    The controller owns fault reporting and its one stop attempt. Original
    service exceptions pass through unchanged, without recovery or retries.
    """

    def __init__(self, config, *, service_factory=None, port_provider=None):
        self.config = validate_config(config)
        self._factory = service_factory or (
            _trajectory_service if self.config.get("runtime_profile") == TOOL_RUNTIME else _service)
        self._ports = port_provider or _ports
        self._state = threading.RLock()
        self._operation = threading.Lock()
        self._stop_lock = threading.Lock()
        self._service = None
        self._connected = False
        self._disconnecting = False
        self._generation = 0
        self._active_token = None
        self._active_cancelled = None
        self._failure = None
        self._latest = None
        self._stop_verified = False
        self._outcome = None
        self._stop_attempted = False
        self._stop_result = None
        self._stop_error = None

    def _refresh(self):
        service = self._service
        value = service.snapshot() if service is not None else self._latest
        if value is not None:
            value = copy.deepcopy(value)
            b = value.get("board_compensation") or {}
            value["targets"] = list(b.get("requested_targets", value.get("positions", [])))
            self._latest = value
        return self.snapshot()

    def snapshot(self):
        """Local copy of the frozen service snapshot; no serial transaction."""
        service = self._service
        value = service.snapshot() if service is not None else self._latest
        failure = self._failure or getattr(service, "failure", None) or getattr(service, "cleanup_error", None)
        with self._state:
            result = copy.deepcopy(value) if value is not None else {}
            b = result.get("board_compensation") or {}
            result.setdefault("targets", list(b.get("requested_targets", result.get("positions", []))))
            moving = result.get("moving", [])
            result["motion_active"] = any(moving) if isinstance(moving, (list, tuple)) else bool(moving)
            result.update(connected=self._connected, stop_verified=self._connected and self._stop_verified,
                          interrupted=self._outcome in {"interrupted", "cancelled_before_dispatch", "stopped"})
            result.setdefault("error", None)
            if not self._connected:
                result["feedback_valid"] = False
            if failure is not None:
                result["driver_error"] = getattr(failure, "code", type(failure).__name__)
                result["error"] = result["driver_error"]
                result["fault_active"] = True
                result["stop_verified"] = False
            return result

    def _result(self, result):
        self._outcome = result.get("status")
        value = self.snapshot()
        value.update(copy.deepcopy(result))
        value["interrupted"] = self._outcome in {"interrupted", "cancelled_before_dispatch", "stopped"}
        if value["interrupted"]:
            value["reason"] = self._outcome
        return value

    def _cancelled_result(self):
        return self._result({"status": "cancelled_before_dispatch", "feedback": self.snapshot()})

    def prepare_motion(self):
        """Capture an action token when the controller submits an operation."""
        with self._state:
            return self._generation

    def _cancelled(self, token, callback=None):
        with self._state:
            stale = token != self._generation or self._disconnecting
        return stale or (callback is not None and bool(callback()))

    def signal_stop(self):
        """Synchronously invalidate queued work, with no serial transaction."""
        with self._state:
            self._generation += 1
        service = self._service
        interrupt = getattr(service, "_interrupt", None)
        if interrupt is not None:
            # Frozen _signal_stop takes a lock held through dispatch I/O.
            # The priority stop() performs that generation update off the UI.
            interrupt.set()

    def _guard_dispatch(self, service):
        original = getattr(service, "_dispatch", None)
        state_lock = getattr(service, "_control_state", None)
        if original is None or state_lock is None:
            return  # Injected fake services can expose only the public contract.
        def guarded(generation, op, **fields):
            with state_lock:
                token, callback = self._active_token, self._active_cancelled
                if token is not None and self._cancelled(token, callback):
                    return None
                return original(generation, op, **fields)
        service._dispatch = guarded

    def _identity(self, status):
        expected = self.config["identity"]
        b = status.get("board_compensation") or {}
        actual = {"firmware": status.get("firmware"), "home_hash": status.get("home_hash"),
                  "ordinary_table_id": b.get("table_id"), "ordinary_table_hash": b.get("table_hash"),
                  "home_table_id": b.get("home_table_id"), "home_table_hash": b.get("home_table_hash")}
        if actual != expected or status.get("home") != list(HOME_TICKS):
            raise DriverError("hardware_identity_mismatch", status)

    def connect(self, port=None, workspace_clear=False, physical_stop_ready=False):
        if workspace_clear is not True or physical_stop_ready is not True:
            raise DriverError("physical_preparation_required")
        if not self._operation.acquire(blocking=False):
            raise DriverError("motion_busy")
        try:
            with self._state:
                if self._connected:
                    raise DriverError("already_connected")
                token = self._generation
                self._disconnecting = False
            devices = list(self._ports())
            matches = [device for device in devices
                       if getattr(device, "vid", None) == 0x10C4 and getattr(device, "pid", None) == 0xEA60
                       and (port is None or str(device.device).casefold() == str(port).casefold())]
            if len(matches) != 1:
                raise DriverError("expected_cp210x_port_required")
            selected = str(matches[0].device)
            if self._cancelled(token):
                return {"status": "cancelled_before_dispatch", "connected": False}
            identity = self.config["identity"]
            service = self._factory(selected, expected_home_table_id=identity["home_table_id"],
                                    expected_home_table_hash=identity["home_table_hash"])
            self._service = service
            self._guard_dispatch(service)
            self._active_token = token
            status = service.open()
            self._identity(status)
            if self._cancelled(token):
                service.close()
                self._service = None
                return {"status": "cancelled_before_dispatch", "connected": False}
            service.begin(workspace_clear=True, physical_stop_ready=True)
            self._failure = None
            self._connected = True
            self._stop_verified = False
            self._stop_attempted = False
            self._stop_result = self._stop_error = None
            return self._refresh()
        except BaseException as error:
            service = self._service
            if service is not None:
                try:
                    service.close()
                except BaseException:
                    self._connected = getattr(service, "_opened", None) is not False
                else:
                    self._connected = False
                    self._latest = service.snapshot()
                    self._service = None
            self._failure = error
            raise
        finally:
            self._active_token = None
            self._operation.release()

    @staticmethod
    def _parameters(speed, acceleration):
        if type(speed) is not int or not 1 <= speed <= 200:
            raise ValueError("speed_ticks_s must be an integer from 1 to 200")
        if type(acceleration) is not int or not 1 <= acceleration <= 20:
            raise ValueError("acceleration_raw must be an integer from 1 to 20")

    def _target(self, index, value):
        if type(value) is not int:
            raise ValueError("Target ticks must be integers")
        low, high = self.config["servo_limits"][index]
        if not low <= value <= high:
            raise ValueError("Target exceeds configured servo limits")
        if index != 2:
            axis = next(name for name, i in AXIS_INDEX.items() if i == index)
            angle = (value - HOME_TICKS[index]) / TICKS_PER_DEGREE
            bounds = self.config["axes"][axis]
            if not bounds["min_deg"] <= angle <= bounds["max_deg"]:
                raise ValueError("Target exceeds configured angle limits")

    def _run(self, invoke, *, token=None, cancelled=None, need_lease=True):
        token = self.prepare_motion() if token is None else token
        if self._cancelled(token, cancelled):
            return self._cancelled_result()
        if not self._operation.acquire(blocking=False):
            raise DriverError("motion_busy")
        try:
            if not self._connected or self._service is None:
                raise DriverError("not_connected")
            if self._failure is not None:
                raise self._failure
            self._active_token, self._active_cancelled = token, cancelled
            if self._cancelled(token, cancelled):
                return self._cancelled_result()
            service = self._service
            if need_lease and not service.snapshot().get("lease"):
                service.begin(workspace_clear=True, physical_stop_ready=True)
            if self._cancelled(token, cancelled):
                return self._cancelled_result()
            with self._stop_lock:
                if self._cancelled(token, cancelled):
                    return self._cancelled_result()
                self._stop_verified = False
                self._stop_attempted = False
                self._stop_result = self._stop_error = None
            result = invoke(service)
            self._refresh()
            if self._cancelled(token, cancelled):
                result = {**result, "status": "interrupted"}
            return self._result(result)
        except BaseException as error:
            self._failure = error
            raise
        finally:
            self._active_token = self._active_cancelled = None
            self._operation.release()

    def move_axis(self, axis, target_tick, speed_ticks_s=40, acceleration_raw=2, *, token=None, cancelled=None):
        self._parameters(speed_ticks_s, acceleration_raw)
        if axis not in AXIS_INDEX:
            raise ValueError("Unknown logical axis")
        index = AXIS_INDEX[axis]
        self._target(index, target_tick)
        if axis == "shoulder":
            self._target(2, 4096 - target_tick)
        return self._run(lambda service: service.move_axis(axis, target_tick, speed_ticks_s=speed_ticks_s,
                         acceleration_raw=acceleration_raw), token=token, cancelled=cancelled)

    def move_pose(self, targets_ticks, speed_ticks_s=40, acceleration_raw=2, *, token=None, cancelled=None):
        self._parameters(speed_ticks_s, acceleration_raw)
        targets = list(targets_ticks)
        if len(targets) != 6:
            raise ValueError("Six target ticks required")
        for index, value in enumerate(targets):
            self._target(index, value)
        if targets[1] + targets[2] != 4096:
            raise ValueError("Custom pose shoulder targets must sum to 4096")
        return self._run(lambda service: service.move_pose(targets, speed_ticks_s=speed_ticks_s,
                         acceleration_raw=acceleration_raw), token=token, cancelled=cancelled)

    def read_tool_feedback(self, *, token=None, cancelled=None):
        result=self._run(lambda service: {'status':'feedback','feedback':service.status()},
                         token=token,cancelled=cancelled)
        return result.get('feedback',self.snapshot())

    def move_gripper_tool(self, target_tick, *, expected_tick, speed_ticks_s=40,
                          acceleration_raw=2, token=None, cancelled=None):
        self._parameters(speed_ticks_s, acceleration_raw)
        self._target(5, target_tick)
        def invoke(service):
            fresh = service.status()
            if self._cancelled(self._active_token, self._active_cancelled):
                return {'status': 'cancelled_before_dispatch'}
            if fresh['positions'][5] != expected_tick:
                raise DriverError('tool_start_pose_changed', fresh)
            method = service.open_gripper if target_tick < expected_tick else service.close_gripper
            return method(target_tick, speed_ticks_s=speed_ticks_s, acceleration_raw=acceleration_raw)
        return self._run(invoke, token=token, cancelled=cancelled)

    def follow_tool_plan(self, plan, *, continuation=None, speed_ticks_s=40,
                         acceleration_raw=2, token=None, cancelled=None):
        """Use the selected native timed runtime and measured encoder mapping."""
        token = self.prepare_motion() if token is None else token
        if self._cancelled(token, cancelled):
            return self._cancelled_result()
        if self.config.get('runtime_profile') == TOOL_RUNTIME:
            from itertools import chain
            from .measured_tool import load_measured_tool_model
            from .tool_trajectory import timed_points
            self._parameters(speed_ticks_s, acceleration_raw)
            model = load_measured_tool_model(self.config)
            def check_plan(value):
                if (value.get('angle_mapping_status') != 'measured_absolute_mapping'
                        or value.get('encoder_mapping_sha256') != model.mapping_sha256):
                    raise ValueError('tool_plan_encoder_mapping_mismatch')
            check_plan(plan)
            model.check_feedback(plan['start_ticks'])
            _, branch = model._check_path_pose(plan['start_ticks'])
            points = timed_points(
                plan, speed_ticks_s=speed_ticks_s, continuation=continuation,
                cancelled=lambda: self._cancelled(token, cancelled),
                check_target=self._target, check_plan=check_plan,
                check_segment=lambda a, b: model._check_segment(a, b, branch))
            # Validate the initial horizon before taking a lease.
            first = next(points, None)
            if first is None:
                return self._cancelled_result()
            def invoke(service):
                model.check_feedback(service.snapshot()['positions'])
                return service.follow_trajectory(
                    chain((first,), points), start_ticks=list(plan['start_ticks']),
                    speed_ticks_s=speed_ticks_s, acceleration_raw=acceleration_raw,
                    cancelled=lambda: self._cancelled(token, cancelled),
                    feedback_validator=model.check_feedback)
            return self._run(invoke, token=token, cancelled=cancelled)
        # Do not enter _run: even a rejected operation could acquire a lease
        # there. Plan flags and injected service methods cannot add a native
        # trajectory contract to the production service.
        raise DriverError('tool_trajectory_unsupported', {
            'tool_capabilities': {
                'service': 'runtime/control/service.py',
                'continuous_synchronized_xyz': False,
                'blockers': ['synchronized_trajectory_unavailable',
                             'encoder_joint_mapping_unverified'],
                'encoder_mapping_required': [
                    'joint_servo_assignment', 'cad_reference_encoder_ticks',
                    'joint_positive_directions', 'ticks_per_radian',
                    'installation_frame_transform', 'physical_mapping_validation',
                ],
            },
        })

    def reset(self, safe_pose_config, confirmed=False, *, token=None, cancelled=None):
        if confirmed is not True:
            raise DriverError("reset_confirmation_required")
        safe = validate_safe_pose(self.config, safe_pose_config)
        if safe["type"] == "board_home":
            return self._run(lambda service: service.home(workspace_clear=True, physical_stop_ready=True),
                             token=token, cancelled=cancelled, need_lease=False)
        return self.move_pose(safe["targets_ticks"], safe["speed_ticks_s"], safe["acceleration_raw"],
                              token=token, cancelled=cancelled)

    def stop(self):
        self.signal_stop()
        service = self._service
        if service is None or not self._connected:
            self._stop_verified = False
            return {"status": "not_connected", "stop_verified": False}
        with self._stop_lock:
            if self._stop_attempted:
                if self._stop_error is not None:
                    raise self._stop_error
                return copy.deepcopy(self._stop_result)
            self._stop_attempted = True
            try:
                result = service.stop()
                self._stop_verified = result.get("status") == "stopped"
                self._refresh()
                self._stop_result = self._result(result)
                return copy.deepcopy(self._stop_result)
            except BaseException as error:
                self._stop_verified = False
                self._failure = self._stop_error = error
                raise

    def disconnect(self):
        with self._state:
            self._disconnecting = True
        self.signal_stop()
        service = self._service
        if service is None:
            self._connected = False
            self._stop_verified = False
            return {"status": "disconnected", "port_closed": True}
        stop_error = None
        try:
            self.stop()
        except BaseException as error:
            stop_error = error
        if not self._operation.acquire(timeout=5):
            raise DriverError("motion_shutdown_timeout", self.snapshot())
        try:
            self._latest = service.snapshot()
            try:
                service.close()
            except BaseException as error:
                self._failure = error
                if getattr(service, "_opened", None) is False:
                    self._connected = False
                    self._service = None
                    self._stop_verified = False
                    return {"status": "disconnected", "port_closed": True, "stop_verified": False,
                            "cleanup_error": {"code": getattr(error, "code", type(error).__name__),
                                              "type": type(error).__name__, "reason": str(error)}}
                raise
            self._connected = False
            self._service = None
            if stop_error is not None:
                raise stop_error
            return {"status": "disconnected", "port_closed": True,
                    "stop_verified": self._stop_verified}
        finally:
            self._operation.release()
