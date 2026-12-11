"""One serial owner, explicit motion results, and independent lease keepalive."""
from __future__ import annotations

import copy
import re
import threading
import time

from arm_absolute_client.protocol import (
    AXES, CONFIRMATIONS, HOME, IDS, PROFILE_LIMITS, REQUIRED_CAPABILITIES,
    BoardRejected, ProtocolError, supported_capabilities, validate_status,
)

FIRMWARE = "2.0.0-rc.9-dev.9"
AXIS_INDEX = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4, "gripper": 5}
CAPABILITIES = REQUIRED_CAPABILITIES | {"absolute_axis_motion", "absolute_pose_motion", "board_measured_compensation"}


def redact(value):
    if isinstance(value, dict):
        return {key: redact(item) for key, item in value.items()
                if key not in {"session_id", "token", "access_token", "secret"}}
    if isinstance(value, (tuple, list)):
        return [redact(item) for item in value]
    return copy.deepcopy(value)


class ServiceError(RuntimeError):
    def __init__(self, code, status=None):
        self.code = code
        self.status = redact(status) if status is not None else None
        super().__init__(code)


class UnifiedControlService:
    """Use one instance per device; computation can run outside this object.

    ``press`` sends a single board endpoint command. ``release`` may be called
    from another thread while an absolute move is waiting for feedback.
    Motion failures are sticky: close this session and inspect its evidence.
    """

    def __init__(self, transport, *, clock=time.monotonic, sleeper=time.sleep,
                 heartbeat_interval_s=0.15, start_heartbeat=True,
                 motion_timeout_s=130.0, acquire_timeout_s=5.0,
                 cleanup_timeout_s=3.0, expected_home_table_id=None,
                 expected_home_table_hash=None):
        if not 0 < heartbeat_interval_s <= 0.2:
            raise ValueError("heartbeat_interval_s must be in (0, 0.2]")
        for value, maximum in ((motion_timeout_s, 130), (acquire_timeout_s, 5),
                               (cleanup_timeout_s, 5)):
            if not 0 < value <= maximum:
                raise ValueError("Timeout exceeds the bounded observation interval")
        self.transport = transport
        self._clock, self._sleep = clock, sleeper
        self.heartbeat_interval_s = heartbeat_interval_s
        self._use_thread = start_heartbeat
        self.motion_timeout_s = motion_timeout_s
        self.acquire_timeout_s = acquire_timeout_s
        self.cleanup_timeout_s = cleanup_timeout_s
        self.expected_home_table_id = expected_home_table_id
        self.expected_home_table_hash = expected_home_table_hash
        self.events = []
        self.failure = None
        self.cleanup_error = None
        self._io = threading.RLock()
        self._operation = threading.Lock()
        self._control_state = threading.RLock()
        self._halt = threading.Event()
        self._interrupt = threading.Event()
        self._thread = None
        self._opened = False
        self._identity = None
        self._latest = None
        self._lease = False
        self._begin_attempted = False
        self._end_attempted = False
        self._held = False
        self._stop_verified = False
        self._stop_generation = 0
        self._sequence = None
        self._home_active = False
        self._home_cancel_attempted = False
        self._board_table = None
        self._started = clock()

    def _record(self, kind, value):
        self.events.append({"elapsed_s": self._clock() - self._started,
                            "kind": kind, "value": redact(value)})

    def _error(self, code, status=None):
        error = ServiceError(code, status if status is not None else self._latest)
        if self.failure is None:
            self.failure = error
        return error

    def _check_failure(self):
        if self.failure is not None:
            raise self.failure

    def _request(self, op, *, _acquiring=False, _recovering_event=None, **fields):
        with self._io:
            self._record("request", {"op": op, "fields": fields})
            try:
                status = self.transport.request(op, **fields)
                if op == "safety":
                    # This reply is diagnostics, not a status frame. Keep the
                    # current status/session snapshot for the next status check.
                    self._record("diagnostics", status)
                    return status
                validate_status(status)
                if self._identity is not None and status.get("session_id") != self._identity:
                    raise ServiceError("session_changed", status)
                self._latest = copy.deepcopy(status)
                self._record("feedback", status)
                return status
            except BoardRejected as error:
                self._latest = copy.deepcopy(error.status)
                self._record("rejected", {"op": op, "reason": str(error), "status": error.status})
                if (_acquiring and op == "heartbeat" and str(error) == "no_lease"
                        and error.status.get("session_id") == self._identity
                        and error.status.get("state") == "stopping"
                        and error.status.get("lease") is False
                        and (error.status.get("fault_active") is False
                             or (_recovering_event is not None
                                 and error.status.get("fault_event_id") == _recovering_event))):
                    validate_status(error.status)
                    self._health(error.status, allow_fault=_recovering_event is not None)
                    return error.status
                raise self._error(str(error), error.status) from error
            except ServiceError as error:
                if self.failure is None:
                    self.failure = error
                raise
            except (ConnectionError, OSError, TimeoutError, ProtocolError) as error:
                code = "transport_timeout" if isinstance(error, TimeoutError) else (
                    "protocol_error" if isinstance(error, ProtocolError) else "disconnected")
                self._record("failure", {"op": op, "code": code, "type": type(error).__name__})
                raise self._error(code) from error

    @staticmethod
    def _quiet(status):
        return (status["stationary"] and not any(status["moving"])
                and all(abs(value) <= 3 for value in status["speeds"]))

    def _health(self, status, *, require_lease=False, allow_fault=False):
        if status["firmware"] != FIRMWARE:
            raise self._error("firmware_mismatch", status)
        if status["board"].lower().replace("_", "-").replace(" ", "-") not in {"roarm-m2", "waveshare-roarm-m2"}:
            raise self._error("board_mismatch", status)
        if CAPABILITIES - supported_capabilities(status):
            raise self._error("missing_capability", status)
        table = status["board_compensation"]
        identity = (table["table_id"], table["table_hash"], table.get("home_table_id"), table.get("home_table_hash"))
        if self._board_table is not None and identity != self._board_table:
            raise self._error("board_table_identity_changed", status)
        self._board_table = identity
        if not allow_fault and (status.get("fault_active") is not False or status["state"] == "fault"):
            raise self._error(status.get("reason") or "board_fault", status)
        if require_lease and not status["lease"]:
            raise self._error("lease_lost", status)
        if (not status["powered"] or not status["feedback_valid"] or status["feedback_age_ms"] > 250
                or not status["profile_verified"] or not status["torque_on"] or not all(status["torques"])
                or not 9500 <= status["supply_mv"] <= 12600):
            raise self._error("unhealthy_feedback", status)
        for i, sample in enumerate(status["samples"]):
            raw = sample.get("raw")
            if (sample.get("id") != IDS[i] or sample.get("valid") is not True or sample.get("error") != 0
                    or not isinstance(raw, list) or len(raw) != 15 or raw[9] != 0
                    or type(sample.get("at_ms")) is not int or not 0 <= sample["at_ms"] <= 0xFFFFFFFF):
                raise self._error("invalid_servo_feedback", status)
            lo, hi = status["limits"][i]
            if not PROFILE_LIMITS[i][0] <= lo <= status["positions"][i] <= hi <= PROFILE_LIMITS[i][1]:
                raise self._error("feedback_outside_limits", status)

    def open(self):
        """Handshake and read current status without acquiring a motion lease."""
        if self._opened:
            raise ServiceError("already_open")
        self.transport.open()
        self._opened = True
        try:
            status = self._request("hello")
            identity = status.get("session_id")
            if not isinstance(identity, str) or len(identity) < 16:
                raise self._error("missing_session", status)
            self._identity = identity
            return self._request("status")
        except BaseException:
            self.transport.close()
            self._opened = False
            raise

    def status(self):
        self._check_failure()
        status = self._request("heartbeat" if self._lease else "status")
        self._health(status, require_lease=self._lease)
        return status

    def snapshot(self):
        """Return the latest redacted copy without a serial request or I/O wait."""
        return redact(self._latest)

    def _signal_stop(self):
        with self._control_state:
            self._stop_generation += 1
            self._interrupt.set()

    def _dispatch(self, generation, op, **fields):
        # Caller owns I/O. A stop during preflight wins before any target write.
        with self._control_state:
            if generation != self._stop_generation:
                return None
            self._interrupt.clear()
            if op == "home":
                self._home_active = True
                self._home_cancel_attempted = False
            return self._request(op, **fields)

    def _cancelled_dispatch(self):
        return {"status": "cancelled_before_dispatch", "feedback": self.snapshot()}

    def begin(self, *, workspace_clear, physical_stop_ready):
        return self._acquire("begin", workspace_clear=workspace_clear,
                             physical_stop_ready=physical_stop_ready)

    def recover(self, *, workspace_clear, physical_stop_ready, expected_fault_event_id):
        """Explicit one-shot recovery of one inspected event; never used by begin."""
        if type(expected_fault_event_id) is not int or not 1 <= expected_fault_event_id <= 0xFFFFFFFF:
            raise ValueError("A positive inspected fault event is required")
        return self._acquire("recover", workspace_clear=workspace_clear,
                             physical_stop_ready=physical_stop_ready,
                             expected_fault_event_id=expected_fault_event_id)

    def _acquire(self, op, *, workspace_clear, physical_stop_ready, expected_fault_event_id=None):
        if workspace_clear is not True or physical_stop_ready is not True:
            raise ValueError("Clear workspace and physical-stop readiness must be explicitly confirmed")
        self._check_failure()
        recovering = op == "recover"
        status = self._request("status")
        self._health(status, allow_fault=recovering)
        if recovering and (status["fault_event_id"] != expected_fault_event_id
                           or status.get("fault_active") is not True or not status["recoverable"]):
            raise self._error("fault_recovery_precondition_changed", status)
        allowed_states = {"fault"} if recovering else {"ready", "cancelled"}
        if status["lease"] or status["state"] not in allowed_states or not self._quiet(status):
            raise self._error("device_not_idle", status)
        if recovering:
            with self._io:
                self._record("request", {"op": "fault_event", "fields": {"event_id": expected_fault_event_id}})
                evidence = self.transport.request("fault_event", event_id=expected_fault_event_id)
                if (evidence.get("event_id") != expected_fault_event_id
                        or not isinstance(evidence.get("evidence"), dict)):
                    raise self._error("fault_evidence_mismatch", status)
                self._record("fault_evidence", evidence)
                status = self._request("status")
                self._health(status, allow_fault=True)
                if (status["fault_event_id"] != expected_fault_event_id
                        or not status.get("fault_active") or not status["recoverable"]
                        or status["lease"] or not self._quiet(status)):
                    raise self._error("fault_recovery_precondition_changed", status)
            self._record("explicit_recovery", {"expected_fault_event_id": expected_fault_event_id})
        self._begin_attempted = True
        self._end_attempted = False
        self._stop_verified = False
        status = self._request(op, **CONFIRMATIONS, full_range=True)
        deadline = self._clock() + self.acquire_timeout_s
        while not status["lease"]:
            self._health(status, allow_fault=recovering)
            if recovering and status["fault_event_id"] != expected_fault_event_id:
                raise self._error("fault_changed_during_recovery", status)
            if self._clock() >= deadline:
                raise self._error("acquire_timeout", status)
            self._sleep(0.025)
            status = self._request("heartbeat", _acquiring=True,
                                   _recovering_event=expected_fault_event_id)
        if recovering and status["fault_event_id"] != expected_fault_event_id:
            raise self._error("fault_changed_during_recovery", status)
        self._health(status, require_lease=True)
        if status["state"] != "manual" or not self._quiet(status):
            raise self._error("takeover_unverified", status)
        self._lease = True
        if self._use_thread:
            self._halt.clear()
            self._thread = threading.Thread(target=self._keepalive, name="arm-lease-heartbeat", daemon=True)
            self._thread.start()
        return status

    def _keepalive(self):
        while not self._halt.wait(self.heartbeat_interval_s):
            try:
                with self._io:
                    if not self._lease or self._halt.is_set():
                        return
                    status = self._request("heartbeat")
                    self._health(status, require_lease=True)
            except BaseException as error:
                if self.failure is None:
                    self.failure = error if isinstance(error, ServiceError) else ServiceError("heartbeat_failed", self._latest)
                self._interrupt.set()
                return

    @staticmethod
    def _parameters(speed_ticks_s, acceleration_raw):
        if type(speed_ticks_s) is not int or not 1 <= speed_ticks_s <= 200:
            raise ValueError("speed_ticks_s must be an integer from 1 to 200")
        if type(acceleration_raw) is not int or not 1 <= acceleration_raw <= 20:
            raise ValueError("acceleration_raw must be an integer from 1 to 20")

    def _target_limits(self, targets, status):
        if len(targets) != 6 or any(type(value) is not int for value in targets):
            raise ValueError("Six integer targets_ticks are required")
        if any(not lo <= value <= hi for value, (lo, hi) in zip(targets, status["limits"])):
            raise ValueError("Requested target is outside the current board limits")

    def _ready(self):
        self._check_failure()
        if not self._lease or self._end_attempted:
            raise ServiceError("no_session")
        status = self._request("heartbeat")
        self._health(status, require_lease=True)
        if self._held or status["state"] != "manual" or not self._quiet(status):
            raise ServiceError("motion_busy", status)
        return status

    @staticmethod
    def _sample_times(status):
        return tuple(sample["at_ms"] for sample in status["samples"])

    @staticmethod
    def _newer(current, previous):
        return all(0 < (now - old) % (2 ** 32) < 2 ** 31 for now, old in zip(current, previous))

    def _result(self, outcome, started, requested, drive, status):
        result = {"status": outcome, "requested_targets_ticks": list(requested),
                  "drive_targets_ticks": list(drive), "positions_ticks": list(status["positions"]),
                  "error_ticks": [p - t for p, t in zip(status["positions"], requested)],
                  "elapsed_s": self._clock() - started, "feedback": redact(status),
                  "board_compensation": redact(status.get("board_compensation"))}
        self._record("motion_result", result)
        return result

    def _selection(self, status, requested, affected, *, home=False):
        b = status["board_compensation"]
        if b["requested_mask"] != sum(1 << i for i in affected):
            raise self._error("board_requested_mask_mismatch", status)
        if any(b["requested_targets"][i] != requested[i] for i in affected):
            raise self._error("board_requested_target_mismatch", status)
        modes = {"home_auto"} if home else {"none", "board_auto", "multi_axis_exempt"}
        if b["source_mode"] not in modes:
            raise self._error("home_rule_not_selected" if home else "board_selection_not_automatic", status)
        if home and (any(value is None for value in b["matched_rule_ids"])
                     or len(set(b["matched_rule_ids"])) != 1):
            raise self._error("home_rule_not_selected", status)
        for i in range(6):
            if i not in affected and (b["applied_offsets"][i] or b["matched_rule_ids"][i] is not None):
                raise self._error("board_compensated_inactive_axis", status)
        self._target_limits(b["command_targets"], status)
        return copy.deepcopy(b)

    def _wait_motion(self, before, ack, requested, drive, affected, *, contact_allowed=False):
        started = self._clock()
        deadline = started + self.motion_timeout_s
        previous = self._sample_times(before)
        stable = 0
        status = ack
        selection = self._selection(ack, requested, affected)
        drive = list(selection["command_targets"])
        while True:
            self._check_failure()
            if self._interrupt.is_set():
                return self._result("interrupted", started, requested, drive, self._latest)
            self._health(status, require_lease=True)
            if self._selection(status, requested, affected) != selection:
                raise self._error("board_selection_changed", status)
            if status["target_writes"] != before["target_writes"] + 1:
                raise self._error("unexpected_target_writes", status)
            if (status["hold_writes"] != before["hold_writes"]
                    and not (contact_allowed and status.get("gripper_contact_pending")
                             and status["hold_writes"] == before["hold_writes"] + 1)):
                raise self._error("unexpected_hold_writes", status)
            if any(abs(status["positions"][i] - before["positions"][i]) > 20
                   for i in range(6) if i not in affected):
                raise self._error("inactive_axis_drift", status)
            times = self._sample_times(status)
            if self._newer(times, previous):
                previous = times
                quiet = self._quiet(status)
                completed = status["reached"] or (contact_allowed and status.get("gripper_contact_pending"))
                if quiet and status["reached"] and any(abs(status["positions"][i] - requested[i]) > 8 for i in affected):
                    raise self._error("arrival_target_error_exceeds_8", status)
                stable = stable + 1 if quiet and completed and status["state"] == "manual" else 0
                if stable >= 3 and status["state"] == "manual":
                    if contact_allowed and status.get("gripper_contact_pending"):
                        return self._result("contact", started, requested, drive, status)
                    if status["reached"]:
                        if any(abs(status["positions"][i] - requested[i]) > 8 for i in affected):
                            raise self._error("arrival_target_error_exceeds_8", status)
                        return self._result("reached", started, requested, drive, status)
            if self._clock() >= deadline:
                raise self._error("motion_timeout", status)
            self._sleep(0.025)
            status = self._request("heartbeat")

    def move_axis(self, axis, target_ticks, *, speed_ticks_s=40, acceleration_raw=2, compensation_ticks=None,
                  maximum_displacement_ticks=None):
        if axis not in AXES or type(target_ticks) is not int:
            raise ValueError("A named logical axis and integer target_ticks are required")
        self._parameters(speed_ticks_s, acceleration_raw)
        if (maximum_displacement_ticks is not None
                and (type(maximum_displacement_ticks) is not int or not 1 <= maximum_displacement_ticks <= 4095)):
            raise ValueError("maximum_displacement_ticks must be a positive integer up to 4095")
        if compensation_ticks is not None:
            raise ValueError("Host compensation is forbidden; send the original target")
        generation = self._stop_generation
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        try:
            # Preflight and dispatch share the I/O lock: release cannot interleave.
            with self._io:
                before = self._ready()
                index = AXIS_INDEX[axis]
                if (maximum_displacement_ticks is not None
                        and abs(target_ticks - before["positions"][index]) > maximum_displacement_ticks):
                    raise ServiceError("motion_exceeds_authorized_displacement", before)
                requested = list(before["positions"])
                requested[index] = target_ticks
                affected = {index}
                if axis == "shoulder":
                    requested[2] = 4096 - target_ticks
                    affected.add(2)
                self._target_limits(requested, before)
                if index == 5 and before.get("gripper_contact_pending") and target_ticks > before["positions"][5]:
                    raise ServiceError("gripper_contact_pending", before)
                drive = list(requested)
                fields = dict(axis=axis, target=target_ticks, speed=speed_ticks_s, acceleration=acceleration_raw)
                ack = self._dispatch(generation, "move_axis", **fields)
                if ack is None:
                    return self._cancelled_dispatch()
            return self._wait_motion(before, ack, requested, drive, affected,
                                     contact_allowed=axis == "gripper" and target_ticks > before["positions"][5])
        finally:
            self._operation.release()

    def move_pose(self, targets_ticks, *, speed_ticks_s=40, acceleration_raw=2, keep_gripper=False):
        self._parameters(speed_ticks_s, acceleration_raw)
        generation = self._stop_generation
        targets = list(targets_ticks)
        if len(targets) != 6 or any(type(value) is not int for value in targets):
            raise ValueError("Six integer targets_ticks are required")
        if targets[2] != 4096 - targets[1]:
            raise ValueError("Shoulder targets must sum to 4096; HOME is a separate operation")
        if type(keep_gripper) is not bool:
            raise ValueError("keep_gripper must be boolean")
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        try:
            with self._io:
                before = self._ready()
                if (self._sequence is not None and self._sequence[0] == threading.get_ident()
                        and self._sequence[1] != self._stop_generation):
                    raise ServiceError("sequence_interrupted", before)
                if keep_gripper:
                    targets[5] = before["positions"][5]
                self._target_limits(targets, before)
                if before.get("gripper_contact_pending") and targets[5] > before["positions"][5]:
                    raise ServiceError("gripper_contact_pending", before)
                ack = self._dispatch(generation, "move_pose", targets=targets, speed=speed_ticks_s, acceleration=acceleration_raw)
                if ack is None:
                    return self._cancelled_dispatch()
            return self._wait_motion(before, ack, targets, targets, set(range(6)))
        finally:
            self._operation.release()

    def move_sequence(self, poses_ticks, *, speed_ticks_s=40, acceleration_raw=2, keep_gripper=False):
        results = []
        if self._sequence is not None:
            raise ServiceError("sequence_busy")
        self._sequence = (threading.get_ident(), self._stop_generation)
        try:
            for pose in poses_ticks:
                if self._sequence[1] != self._stop_generation:
                    results.append({"status": "interrupted", "feedback": redact(self._latest)})
                    break
                try:
                    result = self.move_pose(pose, speed_ticks_s=speed_ticks_s,
                                            acceleration_raw=acceleration_raw, keep_gripper=keep_gripper)
                except ServiceError as error:
                    if error.code != "sequence_interrupted":
                        raise
                    results.append({"status": "interrupted", "feedback": redact(self._latest)})
                    break
                results.append(result)
                if result["status"] != "reached":
                    break
        finally:
            self._sequence = None
        return results

    def open_gripper(self, target_ticks, *, speed_ticks_s=40, acceleration_raw=2):
        status = self.status()
        if type(target_ticks) is not int or target_ticks >= status["positions"][5]:
            raise ValueError("Opening requires a lower gripper target_ticks")
        if status.get("gripper_contact_pending") and status["positions"][5] - target_ticks <= 8:
            raise ValueError("Unlocking requires a separate opening displacement above 8 ticks")
        initial = status["positions"][5]
        result = self.move_axis("gripper", target_ticks, speed_ticks_s=speed_ticks_s, acceleration_raw=acceleration_raw)
        if result["status"] == "reached" and status.get("gripper_contact_pending"):
            if result["feedback"].get("gripper_contact_pending") or initial - result["positions_ticks"][5] <= 8:
                raise self._error("gripper_unlock_unverified")
        return result

    def close_gripper(self, target_ticks, *, speed_ticks_s=40, acceleration_raw=2):
        status = self.status()
        if type(target_ticks) is not int or target_ticks <= status["positions"][5]:
            raise ValueError("Closing requires a higher gripper target_ticks")
        return self.move_axis("gripper", target_ticks, speed_ticks_s=speed_ticks_s, acceleration_raw=acceleration_raw)

    def press(self, axis, direction, *, speed_ticks_s=40, acceleration_raw=2):
        if axis not in AXES or type(direction) is not int or direction not in {-1, 1}:
            raise ValueError("press requires a logical axis and direction -1 or 1")
        self._parameters(speed_ticks_s, acceleration_raw)
        generation = self._stop_generation
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        try:
            with self._io:
                before = self._ready()
                if axis == "gripper" and direction > 0 and before.get("gripper_contact_pending"):
                    raise ServiceError("gripper_contact_pending", before)
                status = self._dispatch(generation, "press", axis=axis, direction=direction,
                                        speed=speed_ticks_s, acceleration=acceleration_raw)
                if status is None:
                    return self._cancelled_dispatch()
                self._health(status, require_lease=True)
                if status["target_writes"] != before["target_writes"] + 1:
                    raise self._error("unexpected_target_writes", status)
                self._held = True
                return {"status": "accepted", "feedback": redact(status)}
        finally:
            self._operation.release()

    def _stop_heartbeat(self):
        self._halt.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1)
            if thread.is_alive():
                raise self._error("heartbeat_thread_did_not_stop")
        self._thread = None

    def _home_goal_feedback(self, status, drive, baseline):
        """Verify actual registers, including dev9's separate diagnostic reply."""
        samples = status["samples"]
        if all("goal_position" in sample for sample in samples):
            goals = [sample["goal_position"] for sample in samples]
            times = self._sample_times(status)
            source = "status"
        else:
            # current_raw contains present position and movement feedback, not
            # the goal register. Use the same read-only endpoint as execute_home.
            reply = self._request("safety")
            diagnostic = reply.get("motion_precision") if isinstance(reply, dict) else None
            if (not isinstance(diagnostic, dict) or diagnostic.get("feedback_valid") is not True
                    or diagnostic.get("arrival_tolerance_ticks") != 8):
                raise self._error("home_goal_diagnostics_invalid", status)
            axes = diagnostic.get("axes")
            if (not isinstance(axes, list) or len(axes) != 6
                    or any(not isinstance(axis, dict) or axis.get("id") != IDS[i]
                           or axis.get("valid") is not True for i, axis in enumerate(axes))):
                raise self._error("home_goal_diagnostics_invalid", status)
            goals = [axis.get("goal_register") for axis in axes]
            times = tuple(axis.get("sample_at_ms") for axis in axes)
            source = "safety.motion_precision"
        if (any(type(value) is not int or not 0 <= value <= 4095 for value in goals)
                or any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF for value in times)):
            raise self._error("home_goal_diagnostics_invalid", status)
        current = self._sample_times(status)
        if (not self._newer(times, baseline)
                or any((value - at_ms) % (2 ** 32) >= 2 ** 31 for value, at_ms in zip(times, current))):
            raise self._error("home_goal_feedback_stale", status)
        if goals != drive:
            raise self._error("home_goal_register_mismatch", status)
        evidence = {"source": source, "goals": goals, "sample_times_ms": list(times)}
        self._record("home_goal_acceptance", evidence)
        return evidence

    def home(self, *, workspace_clear, physical_stop_ready):
        """One original saved HOME on this transport, interruptible by stop()."""
        if workspace_clear is not True or physical_stop_ready is not True:
            raise ValueError("Clear workspace and physical-stop readiness must be explicitly confirmed")
        if (not isinstance(self.expected_home_table_id, str) or not self.expected_home_table_id
                or not isinstance(self.expected_home_table_hash, str)
                or not re.fullmatch(r"[0-9a-f]{64}", self.expected_home_table_hash)):
            raise ValueError("Frozen HOME table identity must be configured")
        generation = self._stop_generation
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        sent = False
        try:
            self._check_failure()
            # End the current manual lease without creating our own stop epoch.
            self._halt.set()
            with self._io:
                if generation != self._stop_generation:
                    return self._cancelled_dispatch()
                if self._lease or (self._begin_attempted and not self._end_attempted):
                    self._end_attempted = True
                    status = self._request("end")
                    self._lease = False
                    self._held = False
                else:
                    status = self._request("status")
            self._stop_heartbeat()
            self._wait_stopped(status, keep_lease=False)
            with self._io:
                if generation != self._stop_generation:
                    return self._cancelled_dispatch()
                before = self._request("status")
                self._health(before)
                if (before["lease"] or before["state"] not in {"ready", "cancelled"}
                        or not self._quiet(before)):
                    raise ServiceError("device_not_idle", before)
                b = before["board_compensation"]
                if "board_measured_home_compensation" not in supported_capabilities(before):
                    raise self._error("missing_home_compensation_capability", before)
                if (b["home_table_id"], b["home_table_hash"]) != (self.expected_home_table_id, self.expected_home_table_hash):
                    raise self._error("home_table_identity_mismatch", before)
                self._target_limits(HOME, before)
                status = self._dispatch(generation, "home", **CONFIRMATIONS)
                if status is None:
                    return self._cancelled_dispatch()
                sent = True
            selection = self._selection(status, HOME, set(range(6)), home=True)
            drive = list(selection["command_targets"])
            started = self._clock()
            deadline = started + self.motion_timeout_s
            previous = self._sample_times(before)
            goal_acceptance = None
            final_goal_acceptance = None
            stable = 0
            hold_started = None
            while True:
                if self._interrupt.is_set():
                    return self._result("interrupted", started, HOME, drive, self._latest)
                if self._clock() >= deadline:
                    raise self._error("home_timeout", status)
                self._check_failure()
                self._health(status)
                if self._selection(status, HOME, set(range(6)), home=True) != selection:
                    raise self._error("board_selection_changed", status)
                if status["lease"] or status["target_writes"] != before["target_writes"] + 1:
                    raise self._error("unexpected_target_writes", status)
                if status["hold_writes"] != before["hold_writes"]:
                    raise self._error("unexpected_hold_writes", status)
                times = self._sample_times(status)
                if self._newer(times, previous):
                    baseline = previous
                    previous = times
                    if goal_acceptance is None:
                        goal_acceptance = self._home_goal_feedback(status, drive, baseline)
                    elif any("goal_position" in sample and sample["goal_position"] != drive[i]
                             for i, sample in enumerate(status["samples"])):
                        raise self._error("home_goal_register_mismatch", status)
                    if self._interrupt.is_set():
                        return self._result("interrupted", started, HOME, drive, self._latest)
                    arrived = status["reached"] and self._quiet(status)
                    if arrived:
                        if status["state"] != "ready" or status["phase"] != "ready":
                            raise self._error("home_terminal_state_mismatch", status)
                        if any(abs(position - target) > 8 for position, target in zip(status["positions"], HOME)):
                            raise self._error("arrival_target_error_exceeds_8", status)
                        stable += 1
                        if stable == 3:
                            hold_started = self._clock()
                        elif (hold_started is not None and self._clock() - hold_started >= 2
                              and final_goal_acceptance is None):
                            final_goal_acceptance = self._home_goal_feedback(status, drive, baseline)
                        elif (final_goal_acceptance is not None
                              and self._newer(times, final_goal_acceptance["sample_times_ms"])):
                            result = self._result("reached", started, HOME, drive, status)
                            result.update(hold_seconds=self._clock() - hold_started,
                                          independent_settled_samples=stable,
                                          goal_acceptance=goal_acceptance,
                                          final_goal_acceptance=final_goal_acceptance)
                            self._stop_verified = True
                            return result
                    elif hold_started is not None:
                        raise self._error("home_hold_not_stationary", status)
                    else:
                        stable = 0
                if self._clock() >= deadline:
                    raise self._error("home_timeout", status)
                self._sleep(.025)
                status = self._request("status")
        except BaseException:
            if (sent or self._home_active) and not self._interrupt.is_set():
                try:
                    self.stop()
                except BaseException as error:
                    self.cleanup_error = error
            raise
        finally:
            self._home_active = False
            self._operation.release()

    def stop(self):
        """Priority stop: never queue behind the operation lock or HOME loop."""
        self._signal_stop()
        with self._io:
            status = self._latest
            if not self._opened or status is None:
                return {"status": "not_connected"}
            if status.get("session_id") != self._identity:
                raise self._error("session_changed", status)
            if self._home_active or status["state"] == "homing":
                if not self._home_cancel_attempted:
                    self._home_cancel_attempted = True
                    status = self._request("cancel")
                else:
                    status = self._request("status")
                self._lease = False
                self._held = False
                keep_lease = False
            elif self._lease or status["lease"]:
                status = self._request("release")
                self._lease = True
                self._held = False
                keep_lease = True
            else:
                status = self._request("status")
                keep_lease = False
        result = self._wait_stopped(status, keep_lease=keep_lease)
        self._stop_verified = True
        return result

    def _wait_stopped(self, status, *, keep_lease):
        deadline = self._clock() + self.cleanup_timeout_s
        previous = self._sample_times(status)
        stable = 0
        anchor = list(status["positions"])
        while True:
            self._health(status, allow_fault=True)
            if any(abs(position - origin) > 8 for position, origin in zip(status["positions"], anchor)):
                raise self._error("stop_hold_drift_exceeds_8", status)
            times = self._sample_times(status)
            if self._newer(times, previous):
                previous = times
                stable = stable + 1 if self._quiet(status) else 0
                if stable >= 3 and status["lease"] is keep_lease and status["state"] != "stopping":
                    return {"status": "stopped", "feedback": redact(status),
                            "positions_ticks": list(status["positions"]),
                            "fault_active": status.get("fault_active"),
                            "reason": status.get("reason")}
            if self._clock() >= deadline:
                raise self._error("stop_unverified", status)
            self._sleep(0.025)
            status = self._request("heartbeat" if keep_lease else "status")

    def release(self):
        """Stop and hold once; retain the control lease for the next press."""
        self._signal_stop()
        with self._io:
            if not self._lease:
                raise ServiceError("no_session")
            status = self._request("release")
            self._held = False
        return self._wait_stopped(status, keep_lease=True)

    def end(self):
        """One end command, then verify stopped feedback and released lease."""
        self._signal_stop()
        self._halt.set()
        try:
            with self._io:
                if not self._begin_attempted or self._end_attempted:
                    if self.cleanup_error is not None:
                        raise self.cleanup_error
                    return {"status": "not_started" if not self._begin_attempted else "already_ended"}
                self._end_attempted = True
                status = self._request("end")
                self._lease = False
                self._held = False
            result = self._wait_stopped(status, keep_lease=False)
            self._stop_verified = True
            if result["fault_active"]:
                raise self._error(result["reason"] or "board_fault", status)
            return result
        except BaseException as error:
            self.cleanup_error = error
            raise

    def close(self):
        error = None
        try:
            if self._opened and self._home_active:
                self.stop()
            if self._opened and self._begin_attempted and not self._end_attempted:
                self.end()
        except BaseException as failure:
            self.cleanup_error = failure
            error = failure
        finally:
            self._halt.set()
            thread = self._thread
            heartbeat_alive = False
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=1)
                heartbeat_alive = thread.is_alive()
                if heartbeat_alive:
                    error = self.cleanup_error = ServiceError("heartbeat_thread_did_not_stop")
            if self._opened and not heartbeat_alive:
                with self._io:
                    self.transport.close()
                    self._opened = False
            self._record("close_failed" if self._opened else "closed", {"port_closed": not self._opened,
                                    "heartbeat_alive": heartbeat_alive,
                                    "stop_verified": self._stop_verified})
        if error is None:
            error = self.cleanup_error or self.failure
        if error is not None:
            raise error

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()
