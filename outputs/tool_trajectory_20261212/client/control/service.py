"""One serial owner, explicit motion results, and independent lease keepalive."""
from __future__ import annotations

import copy
import threading
import time

from arm_absolute_client.protocol import (
    AXES, CONFIRMATIONS, HOME, IDS, PROFILE_LIMITS, REQUIRED_CAPABILITIES,
    BoardRejected, ProtocolError, supported_capabilities, validate_status, HOME_HASH, validate_home_feedback, validate_stop_evidence,
    TRAJECTORY_CAPABILITY,
)
from .trajectory import TrajectoryInput, validate_point

FIRMWARE = "2.0.0-rc.9-dev.14"
AXIS_INDEX = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4, "gripper": 5}
CAPABILITIES = REQUIRED_CAPABILITIES | {"absolute_axis_motion", "absolute_pose_motion", "board_measured_compensation", "bounded_terminal_feedback_correction"}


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
                 cleanup_timeout_s=3.0):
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
        self._trajectory_active = False
        self._trajectory_feedback_validator = None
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
            if self._trajectory_active and op in {"trajectory_begin", "trajectory_append", "heartbeat", "status"}:
                fields["compact_trajectory"] = True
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
                if (self._trajectory_active and self._trajectory_feedback_validator is not None
                        and op in {"trajectory_begin", "trajectory_append", "heartbeat", "status"}
                        and not self._interrupt.is_set()):
                    self._trajectory_feedback_validator(list(status["positions"]))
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
                reason = (error.status.get("reason") if self._trajectory_active
                          and error.status.get("fault_active") else None)
                raise self._error(reason or str(error), error.status) from error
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
            if op in {"home_feedback", "move_axis", "move_axis_feedback", "move_pose", "press", "trajectory_begin"}:
                self._stop_verified = False
            if op == "home_feedback":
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

    def _selection(self, status, requested, affected):
        b = status["board_compensation"]
        if b["requested_mask"] != sum(1 << i for i in affected):
            raise self._error("board_requested_mask_mismatch", status)
        if any(b["requested_targets"][i] != requested[i] for i in affected):
            raise self._error("board_requested_target_mismatch", status)
        modes = {"none", "board_auto", "multi_axis_exempt"}
        if b["source_mode"] not in modes:
            raise self._error("board_selection_not_automatic", status)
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

    def _wait_feedback_motion(self, before, ack, requested, affected, axis, empty_permission):
        """Observe one board-owned action; dynamic drive updates never resend move."""
        started = self._clock()
        deadline = started + self.motion_timeout_s
        ack_times = self._sample_times(ack)
        original = copy.deepcopy(ack["terminal_feedback"])
        immutable = (original["original_motion_since"], original["original_deadline_ms"])
        index, sign = AXIS_INDEX[axis], (requested[AXIS_INDEX[axis]] > before["positions"][AXIS_INDEX[axis]]) - (requested[AXIS_INDEX[axis]] < before["positions"][AXIS_INDEX[axis]])
        closing = index == 5 and sign > 0
        expected_trim = not closing or empty_permission
        previous_times = self._sample_times(before)
        previous_count, previous_offset = 0, 0
        previous_write = None
        stable = 0
        trace = []
        status = ack
        drive = list(requested)

        def result(outcome, current):
            value = self._result(outcome, started, requested, drive, current)
            value["terminal_feedback"] = redact(current["terminal_feedback"])
            value["trim_sequence"] = copy.deepcopy(trace)
            return value

        while True:
            self._check_failure()
            if self._interrupt.is_set():
                return result("interrupted", self._latest)
            self._health(status, require_lease=True)
            terminal = status["terminal_feedback"]
            board = status["board_compensation"]
            if (terminal["axis"] != AXES.index(axis) or terminal["index"] != index or terminal["sign"] != sign
                    or terminal["trim_enabled"] is not expected_trim
                    or terminal["empty_gripper_closing"] is not (closing and empty_permission)):
                raise self._error("terminal_action_identity_changed", status)
            if (terminal["original_motion_since"], terminal["original_deadline_ms"]) != immutable:
                raise self._error("terminal_original_deadline_changed", status)
            if (board["source_mode"] != "terminal_feedback" or board["requested_mask"] != sum(1 << i for i in affected)
                    or board["requested_targets"] != requested):
                raise self._error("terminal_requested_target_changed", status)
            count, offset = terminal["trim_count"], terminal["offset_ticks"]
            if count < previous_count or abs(offset) < abs(previous_offset):
                raise self._error("terminal_budget_rolled_back", status)
            if count == previous_count and offset != previous_offset:
                raise self._error("terminal_offset_changed_without_write", status)
            count_delta = count-previous_count
            magnitude_delta = abs(offset)-abs(previous_offset)
            if not count_delta <= magnitude_delta <= 16*count_delta:
                raise self._error("terminal_increment_exceeds_budget", status)
            if previous_write is not None:
                if count == previous_count and terminal["last_drive_write_ms"] != previous_write:
                    raise self._error("terminal_write_time_changed_without_write", status)
                if count > previous_count and not 0 < (terminal["last_drive_write_ms"]-previous_write) % 2**32 < 2**31:
                    raise self._error("terminal_write_time_not_forward", status)
            previous_count, previous_offset, previous_write = count, offset, terminal["last_drive_write_ms"]
            if status["target_writes"] != before["target_writes"] + 1 + count:
                raise self._error("terminal_target_write_count_mismatch", status)
            contact = closing and not empty_permission and status.get("gripper_contact_pending") is True
            allowed_holds = before["hold_writes"] + (1 if contact else 0)
            if status["hold_writes"] != allowed_holds:
                raise self._error("unexpected_hold_writes", status)
            drive = list(board["command_targets"])
            self._target_limits(requested, status)
            self._target_limits(drive, status)
            for i in range(6):
                if i not in affected and abs(status["positions"][i]-before["positions"][i]) > 20:
                    raise self._error("inactive_axis_drift", status)
                if not min(before["positions"][i], requested[i])-32 <= status["positions"][i] <= max(before["positions"][i], requested[i])+32:
                    raise self._error("pose_tracking_envelope", status)
                goal = status["samples"][i].get("goal_position")
                if i in affected and self._newer(self._sample_times(status), ack_times) and not terminal["waiting_acceptance"] and not contact and goal is not None and (type(goal) is not int or goal != drive[i]):
                    raise self._error("terminal_goal_register_mismatch", status)
            trace.append({"elapsed_s": self._clock()-started, "requested_targets_ticks": list(requested),
                          "drive_targets_ticks": drive, "positions_ticks": list(status["positions"]),
                          "sample_times_ms": list(self._sample_times(status)),
                          "target_writes": status["target_writes"], "terminal_feedback": redact(terminal)})
            self._record("terminal_feedback", trace[-1])
            times = self._sample_times(status)
            if self._newer(times, previous_times):
                previous_times = times
                good = (self._quiet(status) and status["state"] == "manual" and not terminal["waiting_acceptance"])
                if good and status["reached"] and any(abs(status["positions"][i]-requested[i]) > 8 for i in affected):
                    raise self._error("arrival_target_error_exceeds_8", status)
                arrived = good and status["reached"] and not terminal["active"] and terminal["outcome"] == "reached"
                stable = stable+1 if arrived or (good and contact) else 0
                if stable >= 3:
                    return result("contact" if contact else "reached", status)
            if self._clock() >= deadline:
                raise self._error("motion_timeout", status)
            self._sleep(0.025)
            status = self._request("heartbeat")

    def move_axis_feedback(self, axis, target_ticks, *, speed_ticks_s=40, acceleration_raw=2,
                           empty_gripper_free_motion=False, maximum_displacement_ticks=None):
        """One explicit dev13 feedback action with board-owned bounded drive trims.

        maximum_displacement_ticks limits only the leader's original task target
        relative to its initial feedback. The drive may extend 32 ticks farther;
        shoulder follower displacement and physical clearance need separate checks.
        """
        if axis not in AXES or type(target_ticks) is not int:
            raise ValueError("A named logical axis and integer target_ticks are required")
        self._parameters(speed_ticks_s, acceleration_raw)
        if speed_ticks_s != 40 or acceleration_raw != 2:
            raise ValueError("Terminal feedback requires 40 ticks/s and raw acceleration 2")
        if type(empty_gripper_free_motion) is not bool or (empty_gripper_free_motion and axis != "gripper"):
            raise ValueError("Empty-gripper permission must be explicit bool and only applies to gripper")
        if maximum_displacement_ticks is not None and (type(maximum_displacement_ticks) is not int or not 1 <= maximum_displacement_ticks <= 4095):
            raise ValueError("maximum_displacement_ticks must be in 1..4095")
        generation = self._stop_generation
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        try:
            with self._io:
                before = self._ready()
                if "bounded_terminal_feedback_correction" not in supported_capabilities(before):
                    raise self._error("missing_terminal_feedback_capability", before)
                index = AXIS_INDEX[axis]
                if maximum_displacement_ticks is not None and abs(target_ticks-before["positions"][index]) > maximum_displacement_ticks:
                    raise ServiceError("motion_exceeds_authorized_displacement", before)
                requested = list(before["positions"])
                requested[index] = target_ticks
                affected = {index}
                if axis == "shoulder":
                    requested[2] = 4096-target_ticks
                    affected.add(2)
                self._target_limits(requested, before)
                if index == 5 and before.get("gripper_contact_pending") and target_ticks > before["positions"][5]:
                    raise ServiceError("gripper_contact_pending", before)
                fields = dict(axis=axis, target=target_ticks, speed=speed_ticks_s, acceleration=acceleration_raw)
                if empty_gripper_free_motion and index == 5 and target_ticks > before["positions"][5]:
                    fields["empty_gripper_free_motion"] = True
                permission = fields.get("empty_gripper_free_motion", False)
                ack = self._dispatch(generation, "move_axis_feedback", **fields)
                if ack is None:
                    return self._cancelled_dispatch()
            return self._wait_feedback_motion(before, ack, requested, affected, axis, permission)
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

    def follow_trajectory(self, points, *, start_ticks, speed_ticks_s=40,
                          acceleration_raw=2, cancelled=None, feedback_validator=None):
        """Follow a lazy timed path using the board's rolling interpolation buffer.

        Points are {t_ms, targets_ticks}; t_ms is absolute elapsed milliseconds
        from the board start epoch. Only initial preflight requires a quiet arm.
        The cancellation callback must be quick and stay true after cancellation.
        EOF seals a finite path; EOF plus cancellation always returns interrupted.
        feedback_validator receives six measured ticks and raises on rejected
        calibrated feedback; it must return promptly and must not perform I/O.
        """
        self._parameters(speed_ticks_s, acceleration_raw)
        start = list(start_ticks)
        if len(start) != 6 or any(type(value) is not int for value in start):
            raise ValueError("start_ticks requires six integer encoder targets")
        if cancelled is not None and not callable(cancelled):
            raise ValueError("cancelled must be a callable")
        if feedback_validator is not None and not callable(feedback_validator):
            raise ValueError("feedback_validator must be a callable")
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        generation = self._stop_generation
        source = None
        attempted = False
        started = self._clock()
        deadline = started + self.motion_timeout_s
        sent_seq, last_time, last_targets = 0, 0, start
        trajectory_id = None
        stable = 0
        previous_samples = None

        def interrupted():
            if generation != self._stop_generation:
                return True
            if cancelled is not None and cancelled():
                if attempted:
                    self.stop()
                return True
            return False

        def interruption_result():
            return {"status": "interrupted", "trajectory_id": trajectory_id,
                    "points_sent": sent_seq, "feedback": self.snapshot()}

        def batch_points(raw, status):
            at, targets = last_time, last_targets
            batch = []
            for index, point in enumerate(raw, sent_seq+1):
                at, targets = validate_point(point, at, targets, start, status["limits"], speed_ticks_s)
                batch.append({"point_seq": index, "t_ms": at, "targets": targets})
            return batch

        try:
            self._check_failure()
            if interrupted():
                return interruption_result()
            source = TrajectoryInput(points)
            # Obtain an initial batch before starting the board clock. Iterator
            # work never owns _io or blocks the independent heartbeat thread.
            prefill = []
            prefill_deadline = min(deadline, started+self.acquire_timeout_s)
            while not prefill:
                if interrupted():
                    return interruption_result()
                self._check_failure()
                prefill = source.batch(8)
                if source.done and not prefill:
                    if interrupted():
                        return interruption_result()
                    raise ValueError("Trajectory requires at least one point")
                if self._clock() >= prefill_deadline:
                    raise self._error("trajectory_input_timeout")
                if not prefill:
                    self._sleep(.025)
            with self._io:
                before = self._ready()
                if feedback_validator is not None:
                    feedback_validator(list(before["positions"]))
                if TRAJECTORY_CAPABILITY not in supported_capabilities(before):
                    raise self._error("missing_trajectory_capability", before)
                self._target_limits(start, before)
                if any(abs(actual-planned) > 2 for actual, planned in zip(before["positions"], start)):
                    raise ServiceError("trajectory_stale_start", before)
                if start[5] != before["positions"][5]:
                    raise ServiceError("trajectory_gripper_start_changed", before)
                batch = batch_points(prefill, before)
                if interrupted():
                    return interruption_result()
                trajectory_id = before["last_trajectory_id"]+1
                self._trajectory_active = True
                self._trajectory_feedback_validator = feedback_validator
                attempted = True  # An ambiguous begin response must still stop.
                status = self._dispatch(generation, "trajectory_begin", trajectory_id=trajectory_id,
                    speed=speed_ticks_s, acceleration=acceleration_raw, start_delay_ms=2000,
                    duration_ms=120000, start_ticks=start)
                if status is None:
                    return interruption_result()
                initial = status["trajectory"]["initial_targets"]
                if any(abs(a-b) > 2 for a, b in zip(initial, start)) or initial[5] != start[5]:
                    raise self._error("trajectory_start_changed", status)
                # Actual fresh t0 may have the permitted shoulder residual or
                # differ by up to two ticks from the planned start. Every future
                # point is complementary, with its rate checked from actual t0.
                self._target_limits(initial, status)
                if feedback_validator is not None:
                    feedback_validator(list(initial))
                last_targets = list(initial)
                batch = batch_points(prefill, status)
            sealed = False
            start_epoch = status["trajectory"]["started_ms"]
            # Append/begin do not renew the existing lease. Explicit heartbeat
            # transactions also prevent rapid refills from starving the lease
            # thread while each 115200-baud response owns the I/O lock.
            status = self._request("heartbeat")
            while True:
                if interrupted():
                    return interruption_result()
                self._check_failure()
                self._health(status, require_lease=True)
                trajectory = status["trajectory"]
                if (trajectory["id"] != trajectory_id or trajectory["started_ms"] != start_epoch
                        or trajectory["last_point_seq"] != sent_seq
                        or trajectory["final_received"] is not sealed
                        or trajectory["duration_ms"] != 120000
                        or trajectory["buffered_until_ms"] != last_time
                        or trajectory["initial_targets"] != initial):
                    raise self._error("trajectory_ack_mismatch", status)
                if trajectory["state"] in {"stopped", "fault", "idle"}:
                    raise self._error("trajectory_"+trajectory["state"], status)
                if self._clock() >= deadline:
                    raise self._error("trajectory_timeout", status)
                if trajectory["state"] == "completed":
                    if not sealed or not source.done or trajectory["outcome"] != "completed":
                        raise self._error("trajectory_incomplete_result", status)
                    if (not status["reached"] or not self._quiet(status)
                            or any(abs(a-b) > 8 for a,b in zip(status["positions"], last_targets))):
                        raise self._error("trajectory_endpoint_unverified", status)
                    times = self._sample_times(status)
                    if previous_samples is None or self._newer(times, previous_samples):
                        previous_samples = times
                        stable += 1
                    if stable >= 3:
                        if interrupted():
                            return interruption_result()
                        result = self._result("completed", started, last_targets, last_targets, status)
                        result.update(trajectory=redact(trajectory), trajectory_id=trajectory_id,
                                      points_sent=sent_seq, duration_ms=last_time,
                                      independent_settled_samples=stable)
                        return result
                free = trajectory["capacity"]-trajectory["queued"]
                if not sealed and free and (trajectory["buffer_remaining_ms"] < 2000
                                            or trajectory["state"] == "buffering"):
                    if not batch:
                        raw = source.batch(min(8, free))
                        batch = batch_points(raw, status)
                    if interrupted():
                        return interruption_result()
                    if batch or source.done:
                        if len(batch) > free:
                            raise self._error("trajectory_buffer_capacity_changed", status)
                        with self._io:
                            if interrupted():
                                return interruption_result()
                            ack = self._dispatch(generation, "trajectory_append", trajectory_id=trajectory_id,
                                points=batch, final=source.done)
                        if ack is None:
                            return interruption_result()
                        if batch:
                            sent_seq = batch[-1]["point_seq"]
                            last_time, last_targets = batch[-1]["t_ms"], batch[-1]["targets"]
                        sealed = source.done
                        batch = []
                        status = ack
                        if interrupted():
                            return interruption_result()
                        self._health(status, require_lease=True)
                        observed = status["trajectory"]
                        if (observed["id"] != trajectory_id or observed["started_ms"] != start_epoch
                                or observed["last_point_seq"] != sent_seq
                                or observed["final_received"] is not sealed
                                or observed["duration_ms"] != 120000
                                or observed["buffered_until_ms"] != last_time
                                or observed["initial_targets"] != initial):
                            raise self._error("trajectory_ack_mismatch", status)
                        status = self._request("heartbeat")
                        continue
                self._sleep(.05)
                if interrupted():
                    return interruption_result()
                status = self._request("heartbeat")
        except BaseException:
            # Iterator and validation exceptions are not board faults, but an
            # already accepted buffer must not continue behind a failed caller.
            if attempted and generation == self._stop_generation:
                try:
                    self.stop()
                except BaseException as cleanup:
                    self.cleanup_error = cleanup
                    self._record("trajectory_stop_failed", {"code": getattr(cleanup, "code", type(cleanup).__name__)})
            raise
        finally:
            self._trajectory_active = False
            self._trajectory_feedback_validator = None
            if source is not None:
                source.close()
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

    def home_feedback(self, *, workspace_clear, physical_stop_ready, expected_home_hash,
                      empty_gripper_free_motion=False):
        """Explicit independent HOME; no static-table stacking or automatic retry."""
        if workspace_clear is not True or physical_stop_ready is not True:
            raise ValueError("Clear workspace and physical-stop readiness must be explicitly confirmed")
        if expected_home_hash != HOME_HASH:
            raise ValueError("Explicit current frozen HOME identity is required; legacy records are not migrated")
        if type(empty_gripper_free_motion) is not bool:
            raise ValueError("Empty-gripper free-motion permission must be explicit bool")
        generation = self._stop_generation
        if not self._operation.acquire(blocking=False):
            raise ServiceError("motion_busy")
        sent = False
        try:
            self._check_failure()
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
                if (before["lease"] or before["state"] not in {"ready", "cancelled"} or not self._quiet(before)):
                    raise self._error("device_not_idle", before)
                if {"bounded_home_feedback_correction", "verified_stop_position"} - supported_capabilities(before):
                    raise self._error("missing_home_feedback_or_stop_capability", before)
                if before["home_hash"] != expected_home_hash or before["home"] != list(HOME):
                    raise self._error("home_identity_mismatch", before)
                self._target_limits(HOME, before)
                if before.get("gripper_contact_pending") and HOME[5] > before["positions"][5]:
                    raise self._error("gripper_contact_pending", before)
                fields = dict(CONFIRMATIONS, expected_home_hash=expected_home_hash)
                if empty_gripper_free_motion:
                    fields["empty_gripper_free_motion"] = True
                status = self._dispatch(generation, "home_feedback", **fields)
                if status is None:
                    return self._cancelled_dispatch()
                sent = True
            return self._wait_home_feedback(before, status, empty_gripper_free_motion)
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

    def _wait_home_feedback(self, before, ack, empty_permission):
        started = self._clock()
        deadline = started+self.motion_timeout_s
        ack_times = self._sample_times(ack)
        previous_times = ack_times
        first = ack.get("home_feedback")
        validate_home_feedback(first, ack)
        if first is None:
            raise self._error("home_feedback_missing_ack", ack)
        immutable = (first["original_motion_since"], first["original_deadline_ms"])
        original_positions = list(ack["positions"])
        directions = [(goal > pos)-(goal < pos) for goal, pos in zip(HOME, original_positions)]
        eligible = sum(1 << i for i, sign in enumerate(directions)
                       if sign and not (i == 5 and sign > 0 and not empty_permission))
        previous_count, previous_offsets = 0, [0]*6
        previous_write = None
        previous_mask = first["last_trim_mask"]
        previous_drive_frame = first["last_drive_frame"]
        stable, hold_started = 0, None
        trace = []
        status = ack
        last_goal_selection = None
        drive = list(HOME)
        while True:
            if self._interrupt.is_set():
                result = self._result("interrupted", started, HOME, drive, self._latest)
                result.update(home_feedback=redact(self._latest.get("home_feedback")), trim_sequence=trace)
                return result
            self._check_failure()
            self._health(status)
            h = validate_home_feedback(status.get("home_feedback"), status)
            if h is None:
                raise self._error("home_feedback_evidence_missing", status)
            if (h["directions"] != directions or h["eligible_mask"] != eligible or h["startup"]
                    or h["allow_empty_gripper_free_motion"] is not empty_permission):
                raise self._error("home_feedback_action_identity_changed", status)
            if (h["original_motion_since"], h["original_deadline_ms"]) != immutable:
                raise self._error("home_feedback_original_deadline_changed", status)
            board = status["board_compensation"]
            if board["source_mode"] != "home_feedback" or board["requested_mask"] != 63 or board["requested_targets"] != list(HOME):
                raise self._error("home_feedback_original_target_changed", status)
            count, offsets = h["trim_count"], h["offsets_ticks"]
            delta = count-previous_count
            if delta < 0:
                raise self._error("home_feedback_budget_rolled_back", status)
            changed = 0
            total_growth = 0
            for i, (offset, old) in enumerate(zip(offsets, previous_offsets)):
                growth = abs(offset)-abs(old)
                if not 0 <= growth <= 16*delta or (offset != old and growth == 0):
                    raise self._error("home_feedback_increment_exceeds_budget", status)
                if growth:
                    changed |= 1 << i
                    total_growth += growth
            if total_growth < delta or (delta == 0 and h["last_trim_mask"] != previous_mask):
                raise self._error("home_feedback_write_without_increment", status)
            if delta == 1 and h["last_trim_mask"] != changed:
                raise self._error("home_feedback_trim_mask_mismatch", status)
            if delta > 1 and (not h["last_trim_mask"] or h["last_trim_mask"] & ~changed):
                raise self._error("home_feedback_trim_mask_mismatch", status)
            if previous_write is not None:
                if delta == 0 and h["last_drive_write_ms"] != previous_write:
                    raise self._error("home_feedback_write_time_changed", status)
                if delta > 0 and not 0 < (h["last_drive_write_ms"]-previous_write) % 2**32 < 2**31:
                    raise self._error("home_feedback_write_time_not_forward", status)
            if delta == 0 and h["last_drive_frame"] != previous_drive_frame:
                raise self._error("home_feedback_drive_frame_changed", status)
            if delta > 0 and not 0 < (h["last_drive_frame"]-previous_drive_frame) % 2**32 < 2**31:
                raise self._error("home_feedback_drive_frame_not_forward", status)
            previous_drive_frame = h["last_drive_frame"]
            previous_count, previous_offsets, previous_write = count, list(offsets), h["last_drive_write_ms"]
            previous_mask = h["last_trim_mask"]
            if status["lease"] or status["target_writes"] != before["target_writes"]+1+count:
                raise self._error("home_feedback_target_write_count_mismatch", status)
            if status["hold_writes"] != before["hold_writes"]:
                raise self._error("unexpected_hold_writes", status)
            drive = list(board["command_targets"])
            self._target_limits(HOME, status)
            self._target_limits(drive, status)
            for i in range(6):
                if drive[i] != HOME[i]+offsets[i]:
                    raise self._error("home_feedback_drive_mismatch", status)
                if not min(original_positions[i], HOME[i])-32 <= status["positions"][i] <= max(original_positions[i], HOME[i])+32:
                    raise self._error("pose_tracking_envelope", status)
            trace.append(dict(elapsed_s=self._clock()-started, requested_targets_ticks=list(HOME),
                drive_targets_ticks=drive, positions_ticks=list(status["positions"]),
                sample_times_ms=list(self._sample_times(status)), target_writes=status["target_writes"],
                home_feedback=redact(h)))
            self._record("home_feedback", trace[-1])
            times = self._sample_times(status)
            if self._newer(times, previous_times):
                baseline = previous_times
                previous_times = times
                if not h["waiting_acceptance"]:
                    selection = (count, tuple(drive))
                    full_goals = all("goal_position" in sample for sample in status["samples"])
                    # Compact current_raw does not promise explicit goal fields.
                    # While trims are active, the board owns register acceptance;
                    # do not compare a later safety reply to an obsolete drive.
                    can_read_stable_goals = not h["active"] and status["reached"] and self._quiet(status)
                    if selection != last_goal_selection and (full_goals or can_read_stable_goals):
                        self._home_goal_feedback(status, drive, baseline)
                        last_goal_selection = selection
                    elif any("goal_position" in sample and sample["goal_position"] != drive[i]
                             for i, sample in enumerate(status["samples"])):
                        raise self._error("home_goal_register_mismatch", status)
                arrived = (status["reached"] and self._quiet(status) and not h["active"]
                           and not h["waiting_acceptance"] and h["outcome"] == "reached")
                if arrived:
                    if status["state"] != "ready" or any(abs(pos-goal) > 8 for pos, goal in zip(status["positions"], HOME)):
                        raise self._error("home_feedback_arrival_error", status)
                    stable += 1
                    if stable == 3:
                        hold_started = self._clock()
                    if stable >= 3 and hold_started is not None and self._clock()-hold_started >= 2:
                        self._home_goal_feedback(status, drive, baseline)
                        result = self._result("reached", started, HOME, drive, status)
                        result.update(home_feedback=redact(h), trim_sequence=trace,
                                      independent_settled_samples=stable, hold_seconds=self._clock()-hold_started,
                                      stop_verified=False, stop_evidence=redact(status.get("stop_evidence")))
                        return result
                elif hold_started is not None:
                    raise self._error("home_feedback_hold_lost", status)
                else:
                    stable = 0
                if status.get("gripper_contact_pending") and not arrived and not h["active"]:
                    raise self._error("home_feedback_gripper_contact", status)
            if self._clock() >= deadline:
                raise self._error("home_feedback_timeout", status)
            self._sleep(.025)
            status = self._request("status")

    def stop(self):
        """Priority stop: never queue behind the operation lock or HOME loop."""
        self._signal_stop()
        self._stop_verified = False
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

    def _stop_position_evidence(self, status, *, verify_registers=False):
        evidence = status.get("stop_evidence")
        try:
            validate_stop_evidence(evidence)
        except ProtocolError as error:
            raise self._error("invalid_stop_evidence", status) from error
        if evidence is None:
            return None
        if not isinstance(evidence, dict):
            raise self._error("invalid_stop_evidence", status)
        mask = evidence.get("mask")
        goals = evidence.get("goal")
        if (type(mask) is not int or not 0 <= mask <= 63 or not isinstance(goals, list)
                or len(goals) != 6 or any(type(v) is not int or not 0 <= v <= 4095 for v in goals)):
            raise self._error("invalid_stop_evidence", status)
        if not mask:
            return None
        for i, goal in enumerate(goals):
            if mask & (1 << i):
                low, high = status["limits"][i]
                reference = evidence["reference_goal"][i]
                if not low <= goal <= high or not low <= reference <= high:
                    raise self._error("stop_goal_outside_limits", status)
                position = status["positions"][i]
                if evidence.get("verified") is True and abs(position-reference) > 8:
                    raise self._error("stop_goal_residual_exceeds_8", status)
                actual_goal = status["samples"][i].get("goal_position")
                if ((verify_registers or evidence.get("verified") is True)
                        and actual_goal is not None and actual_goal != goal):
                    raise self._error("stop_goal_register_mismatch", status)
        return evidence

    def _wait_stopped(self, status, *, keep_lease):
        deadline = self._clock() + self.cleanup_timeout_s
        previous = self._sample_times(status)
        stable = 0
        anchor = list(status["positions"])
        initial_stop_times = self._sample_times(status)
        stop_identity = None
        while True:
            self._health(status, allow_fault=True)
            evidence = self._stop_position_evidence(status,
                verify_registers=self._newer(self._sample_times(status), initial_stop_times))
            if evidence is not None:
                current_stop_identity = (evidence["requested_at"], evidence["mask"], tuple(evidence["goal"]), tuple(evidence["reference_goal"]))
                if stop_identity is not None and current_stop_identity != stop_identity:
                    raise self._error("stop_reference_changed", status)
                stop_identity = current_stop_identity
            stop_goal_valid = evidence is None or (evidence["verified"] is True and evidence["stable_frames"] >= 3
                and all(abs(status["positions"][i]-evidence["reference_goal"][i]) <= 8 for i in range(6) if evidence["mask"] & (1 << i)))
            if any(abs(position - origin) > 8 for position, origin in zip(status["positions"], anchor)):
                raise self._error("stop_hold_drift_exceeds_8", status)
            times = self._sample_times(status)
            if self._newer(times, previous):
                previous = times
                stable = stable + 1 if self._quiet(status) and stop_goal_valid else 0
                if stable >= 3 and status["lease"] is keep_lease and status["state"] != "stopping":
                    return {"status": "stopped", "feedback": redact(status),
                            "positions_ticks": list(status["positions"]),
                            "fault_active": status.get("fault_active"),
                            "reason": status.get("reason"), "stop_evidence": redact(evidence)}
            if self._clock() >= deadline:
                raise self._error("stop_unverified", status)
            self._sleep(0.025)
            status = self._request("heartbeat" if keep_lease else "status")

    def release(self):
        """Stop and hold once; retain the control lease for the next press."""
        self._signal_stop()
        self._stop_verified = False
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
                self._stop_verified = False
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
