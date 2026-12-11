"""Interruptible position interpolation for UI/tests, not physical arm dynamics.

This module never opens a port, simulates calibration accuracy or sends HOME on
connect. A returned mock arrival is only the interpolation reaching its goal.
"""
from __future__ import annotations

import copy
import math
import threading
import time

from .model import (AXES, AXIS_INDEX, HOME_TICKS, SERVO_IDS, ConfigError,
                    angle_to_tick, default_config, tick_to_angle,
                    validate_acceleration, validate_config, validate_safe_pose)


class MockError(RuntimeError):
    def __init__(self, code, status=None):
        self.code = code
        self.status = copy.deepcopy(status)
        super().__init__(code)


class MockDriver:
    """One synchronous motion at a time; stop is callable from another thread."""

    def __init__(self, config=None, *, motion_duration_s=0.2, initial_positions=None):
        self.config = validate_config(default_config() if config is None else config)
        if isinstance(motion_duration_s, bool) or not isinstance(motion_duration_s, (int, float)) or not math.isfinite(motion_duration_s) or motion_duration_s < 0:
            raise ConfigError("motion_duration_s must be a finite nonnegative number")
        self.motion_duration_s = float(motion_duration_s)
        self._lock = threading.RLock()
        self._connected = False
        self._positions = list(HOME_TICKS if initial_positions is None else initial_positions)
        self._check_ticks(self._positions, paired=False, axes=())
        self._targets = self._positions.copy()
        self._active = None
        self._epoch = 0
        self._motion_id = 0
        self._fault = None
        self._feedback_valid = False
        self._transport_available = True
        self._stationary = True
        self._reached = False
        self._interrupted = False
        self._reason = "not_connected"
        self._stop_verified = False
        self._pending_error = None
        self.motion_log = []
        self._feedback_number = 0

    def _check_ticks(self, targets, *, paired, axes):
        if not isinstance(targets, (list, tuple)) or len(targets) != 6:
            raise ConfigError("targets_ticks must contain six integers")
        for i, value in enumerate(targets):
            if isinstance(value, bool) or not isinstance(value, int):
                raise ConfigError("Servo targets must be integers, not bool")
            low, high = self.config["servo_limits"][i]
            if not low <= value <= high:
                raise ConfigError(f"Servo {SERVO_IDS[i]} target outside configured profile")
        if paired and targets[1] + targets[2] != 4096:
            raise ConfigError("Ordinary pose shoulder targets must sum to 4096")
        for axis in axes:
            tick = targets[AXIS_INDEX[axis]]
            angle_to_tick(self.config, axis, tick_to_angle(self.config, axis, tick))

    @staticmethod
    def _motion_parameters(speed_ticks_s, acceleration_raw):
        if isinstance(speed_ticks_s, bool) or not isinstance(speed_ticks_s, int) or not 1 <= speed_ticks_s <= 200:
            raise ConfigError("speed_ticks_s must be an integer in 1..200")
        validate_acceleration(acceleration_raw)

    def _advance(self):
        if self._active is None:
            return
        active = self._active
        duration = active["duration"]
        fraction = 1.0 if duration == 0 else min(1.0, max(0.0, (time.monotonic() - active["started"]) / duration))
        self._positions = [int(round(a + (b - a) * fraction)) for a, b in zip(active["initial"], active["targets"])]

    def _snapshot(self):
        self._feedback_number += 1
        return {
            "mode": "mock", "mock": True, "connected": self._connected,
            "firmware": self.config["identity"]["firmware"], "ids": list(SERVO_IDS),
            "home": list(HOME_TICKS), "home_hash": self.config["identity"]["home_hash"],
            "positions": self._positions.copy(), "targets": self._targets.copy(),
            "stationary": self._stationary, "moving": self._active is not None,
            "torque_on": True, "torques": [True] * 6,
            "fault": copy.deepcopy(self._fault), "error": self._fault["reason"] if self._fault else None,
            "feedback_valid": self._connected and self._feedback_valid,
            "stop_verified": self._stop_verified, "interrupted": self._interrupted,
            "reason": self._reason, "reached": self._reached,
            "state": "fault" if self._fault else ("manual" if self._active else ("ready" if self._connected else "disconnected")),
            "limits": copy.deepcopy(self.config["servo_limits"]),
            "tool_stream_active": self._active is not None and self._active.get('tool_stream', False),
            "feedback_number": self._feedback_number,
        }

    def snapshot(self):
        with self._lock:
            self._advance()
            return self._snapshot()

    def connect(self, port=None, workspace_clear=False, physical_stop_ready=False):
        # Physical readiness gates belong to the real driver. Mock performs no I/O.
        del port, workspace_clear, physical_stop_ready
        with self._lock:
            if self._fault is not None:
                raise MockError("fault_latched", self._snapshot())
            self._connected = True
            self._feedback_valid = True
            self._transport_available = True
            self._reason = "mock_connected"
            return self._snapshot()

    def prepare_motion(self):
        with self._lock:
            return self._epoch

    def _freeze(self, reason):
        self._advance()
        if self._active:
            self._active["wake"].set()
        self._active = None
        # Losing transport/feedback prevents verification of a new hold target.
        if self._connected and self._feedback_valid and self._transport_available:
            self._targets = self._positions.copy()
            self._stationary = True
        else:
            self._stationary = False
        self._reached = False
        self._interrupted = True
        self._reason = reason

    def signal_stop(self):
        with self._lock:
            self._epoch += 1
            self._freeze("interrupted")

    def _cancelled(self, token, cancelled):
        return token != self._epoch or (cancelled is not None and bool(cancelled()))

    def _latch_error(self, code):
        self._advance()
        if code == "disconnect":
            self._connected = False
        if code in ("timeout", "disconnect", "stale"):
            self._feedback_valid = False
            self._transport_available = False
            self._stationary = False
        self._fault = {"reason": code, "mode": "mock"}
        self._reason = code
        self._reached = False
        self._stop_verified = False
        if self._active:
            self._active["wake"].set()
        self._active = None
        raise MockError(code, self._snapshot())

    def inject_error(self, kind):
        """Inject on the next submitted motion; a latched failure cannot be cleared."""
        if kind not in ("timeout", "disconnect", "servo_error", "arrival_timeout", "stale"):
            raise ValueError("Unsupported mock error injection")
        with self._lock:
            self._pending_error = kind

    def _move(self, targets, speed, acceleration, op, *, token=None, cancelled=None):
        with self._lock:
            if token is None:
                token = self._epoch
            if self._cancelled(token, cancelled):
                status = self._snapshot()
                status.update(interrupted=True, reason="cancelled_before_dispatch")
                return status
            if self._fault:
                raise MockError("fault_latched", self._snapshot())
            if not self._connected:
                raise MockError("not_connected", self._snapshot())
            if self._active:
                raise MockError("busy", self._snapshot())
            # Check cancellation at the actual mock target-write boundary.
            if self._cancelled(token, cancelled):
                status = self._snapshot()
                status.update(interrupted=True, reason="cancelled_before_dispatch")
                return status
            self._motion_id += 1
            active_id = self._motion_id
            wake = threading.Event()
            self._active = {"id": active_id, "initial": self._positions.copy(),
                            "targets": list(targets), "started": time.monotonic(),
                            "duration": self.motion_duration_s, "wake": wake}
            self._targets = list(targets)
            self._stationary = False
            self._reached = False
            self._interrupted = False
            self._stop_verified = False
            self._reason = "moving"
            self.motion_log.append({"op": op, "targets_ticks": list(targets),
                                    "speed_ticks_s": speed, "acceleration_raw": acceleration})
            failure = self._pending_error
            self._pending_error = None
            if failure in ("timeout", "disconnect", "servo_error", "stale"):
                self._latch_error(failure)
        while True:
            with self._lock:
                if self._active is None or self._active["id"] != active_id:
                    status = self._snapshot()
                    status.update(interrupted=True)
                    return status
                if self._cancelled(token, cancelled):
                    self._freeze("interrupted")
                    return self._snapshot()
                self._advance()
                if time.monotonic() - self._active["started"] >= self.motion_duration_s:
                    if self._cancelled(token, cancelled):
                        self._freeze("interrupted")
                        return self._snapshot()
                    if failure == "arrival_timeout":
                        self._latch_error(failure)
                    self._positions = list(targets)
                    self._active = None
                    self._stationary = True
                    self._reached = True
                    self._feedback_valid = True
                    self._reason = "mock_arrived"
                    return self._snapshot()
            wake.wait(0.01)

    def move_axis(self, axis, target_tick, speed_ticks_s, acceleration_raw, *, token=None, cancelled=None):
        self._motion_parameters(speed_ticks_s, acceleration_raw)
        if axis not in AXIS_INDEX:
            raise ConfigError("Unknown logical axis")
        with self._lock:
            self._advance()
            targets = self._positions.copy()
        targets[AXIS_INDEX[axis]] = target_tick
        if axis == "shoulder":
            if isinstance(target_tick, bool) or not isinstance(target_tick, int):
                raise ConfigError("Shoulder tick must be integer")
            targets[2] = 4096 - target_tick
        self._check_ticks(targets, paired=axis == "shoulder", axes=(axis,))
        return self._move(targets, speed_ticks_s, acceleration_raw, "move_axis", token=token, cancelled=cancelled)

    def move_pose(self, targets_ticks, speed_ticks_s, acceleration_raw, *, token=None, cancelled=None):
        self._motion_parameters(speed_ticks_s, acceleration_raw)
        self._check_ticks(targets_ticks, paired=True, axes=AXES)
        return self._move(targets_ticks, speed_ticks_s, acceleration_raw, "move_pose", token=token, cancelled=cancelled)

    def move_gripper_tool(self, target_tick, *, expected_tick, speed_ticks_s, acceleration_raw,
                          token=None, cancelled=None):
        with self._lock:
            if self._positions[5] != expected_tick:
                raise ConfigError('tool_start_pose_changed')
        return self.move_axis('gripper', target_tick, speed_ticks_s, acceleration_raw,
                              token=token, cancelled=cancelled)

    def follow_tool_plan(self, plan, *, speed_ticks_s, acceleration_raw,
                         token=None, cancelled=None, continuation=None):
        """Continuous mock interpolation through validated waypoints, no hardware.

        One active operation and stop generation span the entire hold. Duration
        respects the largest joint displacement/speed; dynamics and acceleration
        are not physically simulated. A planner rejection ends the operation.
        """
        self._motion_parameters(speed_ticks_s, acceleration_raw)
        samples = list(plan['samples_ticks'][1:])
        for sample in samples:
            self._check_ticks(sample, paired=False, axes=AXES)
        if samples:
            self._check_ticks(samples[-1], paired=True, axes=AXES)
        with self._lock:
            token = self._epoch if token is None else token
            if self._cancelled(token, cancelled):
                return dict(self._snapshot(), status='cancelled_before_dispatch')
            if not self._connected or not self._feedback_valid or self._fault or self._active:
                raise MockError('tool_stream_not_ready', self._snapshot())
            if self._positions != list(plan['start_ticks']):
                raise ConfigError('tool_start_pose_changed')
            if not samples:
                return dict(self._snapshot(), status='reached', samples_reached=[])
            self._motion_id += 1
            active_id = self._motion_id
            self._stationary = False; self._reached = False; self._interrupted = False
            self._stop_verified = False
            wake = threading.Event()
            self._active = dict(id=active_id, initial=self._positions.copy(),
                                targets=self._positions.copy(), started=time.monotonic(), duration=0.,
                                wake=wake, tool_stream=True)
            self.motion_log.append(dict(op='tool_stream', speed_ticks_s=speed_ticks_s,
                                        acceleration_raw=acceleration_raw, targets_ticks=list(plan['targets_ticks'])))
            failure = self._pending_error; self._pending_error = None
            if failure in ('timeout', 'disconnect', 'servo_error', 'stale'):
                self._latch_error(failure)
        visited = []
        while True:
            for target in samples:
                with self._lock:
                    if self._cancelled(token, cancelled) or self._active is None or self._active['id'] != active_id:
                        return dict(self._snapshot(), status='interrupted', samples_reached=visited)
                    self._targets = list(target)
                    duration = max(.02, max(abs(a-b) for a,b in zip(target, self._positions))/speed_ticks_s)
                    self._active.update(initial=self._positions.copy(), targets=list(target),
                                        started=time.monotonic(), duration=duration)
                while True:
                    with self._lock:
                        if self._cancelled(token, cancelled) or self._active is None or self._active['id'] != active_id:
                            return dict(self._snapshot(), status='interrupted', samples_reached=visited)
                        self._advance()
                        if time.monotonic() - self._active['started'] >= duration:
                            if failure == 'arrival_timeout':
                                self._latch_error(failure)
                            self._positions = list(target)
                            visited.append(list(target))
                            break
                    wake.wait(.01)
            with self._lock:
                if self._cancelled(token, cancelled) or self._active is None:
                    return dict(self._snapshot(), status='interrupted', samples_reached=visited)
                if continuation is None:
                    self._active = None; self._stationary = True; self._reached = True
                    self._reason = 'mock_tool_arrived'
                    return dict(self._snapshot(), status='reached', samples_reached=visited)
                current = self._positions.copy()
            # All of the next horizon is checked before exposing any new target.
            try:
                plan = continuation(current)
            except Exception:
                with self._lock:
                    if self._cancelled(token, cancelled):
                        return dict(self._snapshot(), status='interrupted', samples_reached=visited)
                    if self._active is not None and self._active['id'] == active_id:
                        self._freeze('tool_plan_rejected')
                raise
            samples = list(plan['samples_ticks'][1:])
            if not samples or samples[-1] == current:
                raise ConfigError('tool_stream_below_resolution')
            for sample in samples:
                self._check_ticks(sample, paired=False, axes=AXES)
            self._check_ticks(samples[-1], paired=True, axes=AXES)
            # Keep held-mode memory bounded; the live snapshots show current position.
            if len(visited) > 256:
                visited = visited[-256:]

    def reset(self, safe_pose_config, confirmed=False, *, token=None, cancelled=None):
        if confirmed is not True:
            raise ConfigError("Safe reset requires explicit confirmation")
        safe = validate_safe_pose(self.config, safe_pose_config)
        return self._move(safe["targets_ticks"], safe["speed_ticks_s"], safe["acceleration_raw"],
                          "home" if safe["type"] == "board_home" else "move_pose",
                          token=token, cancelled=cancelled)

    def stop(self):
        with self._lock:
            self.signal_stop()
            verified = self._connected and self._feedback_valid and self._transport_available
            self._stop_verified = bool(verified)
            if not verified:
                self._stationary = False
                self._reason = "stop_unverified"
            else:
                self._reason = "stopped"
            self.motion_log.append({"op": "stop", "stop_verified": self._stop_verified})
            return self._snapshot()

    def disconnect(self):
        with self._lock:
            was_moving = self._active is not None
            self._epoch += 1
            self._advance()
            if self._active:
                self._active["wake"].set()
            self._active = None
            self._connected = False
            self._feedback_valid = False
            if was_moving:
                self._fault = {"reason": "disconnect", "mode": "mock"}
                self._stationary = False
                self._stop_verified = False
            self._reason = "disconnected"
            return self._snapshot()
