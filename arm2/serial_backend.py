"""Explicit serial connections for read-only observation and approved manual control."""
from time import monotonic, sleep

from .control import HOME
from .kinematics import fk, from_ticks
from .wire import DEV53, UNIFIED, WireSession, WireError, _ints
from . import kinematics
from .planning import plan

HOME_HASH = "3fc8a9083d6c37e651913ce77e956618355bc97fdb3b34265ee23fa42b2267cf"
# A browser renewal only extends the operator's intent. The worker owns
# the independent board cadence. Never try to catch up after a stall.
JOG_PERIOD = .045
JOG_SEND_LIMIT = .110
HTTP_JOG_GRACE = .140


def inspect_status(s):
    if not isinstance(s, dict):
        raise WireError("invalid_status")
    version = s.get("firmware")
    caps = s.get("capabilities")
    required = {"timed_trajectory_v1","experiment_l0","paired_shoulder"}
    if version == UNIFIED:
        required.update(("jog","poll","home","grip","fast_snapshot"))
    if (version not in (DEV53, UNIFIED) or s.get("protocol") != "arm-rebuild/1"
            or s.get("board") != "RoArm-M2" or s.get("ids") != [11,12,13,14,15,1]
            or s.get("home") != HOME or s.get("home_hash") != HOME_HASH
            or not isinstance(caps,list) or not all(isinstance(c,str) for c in caps)
            or not required.issubset(caps)):
        raise WireError("unexpected_board_profile")
    if (not all(type(s.get(k)) is bool for k in
                ("fault_active","lease","stationary","torque_on","feedback_valid","powered"))
            or not isinstance(s.get("state"),str) or type(s.get("supply_mv")) is not int):
        raise WireError("invalid_status")
    valid = s["feedback_valid"]
    if valid and not _ints(s.get("positions"),6,0,4095):
        raise WireError("invalid_positions")
    ticks = s["positions"] if valid else None
    q = from_ticks(ticks) if valid else None
    trajectory = s.get("trajectory") or {}
    if not isinstance(trajectory,dict):
        raise WireError("invalid_trajectory")
    home = s.get("home_feedback")
    startup_home = (s["state"] == "homing" and not s["lease"] and isinstance(home, dict)
                    and home.get("startup") is True and home.get("active") is True)
    return dict(backend="serial",simulation=False,read_only=True,firmware=version,
                capabilities=caps,voltage=s["supply_mv"],mode=s["state"],owner=None,
                ticks=ticks,q=q,pose=fk(q) if valid else None,nominal=True,
                fault=(s.get("reason") or "board_fault") if s["fault_active"] else None,
                frame=s.get("feedback_number"),board_time_ms=s.get("board_time_ms"),
                response_wait=trajectory.get("response_wait"),
                active=s.get("phase") == "moving", trajectory=trajectory, startup_home=startup_home,
                verified=bool((s.get("stop_evidence") or {}).get("verified")),
                last_trajectory_id=s.get("last_trajectory_id", 0),
                **{k:s.get(k) for k in ("stationary","lease","feedback_valid","feedback_age_ms",
                                        "torque_on","powered","fault_event_id","last_auto_home")})


class SerialLink:
    """One transaction at a time. A failed exchange closes the link."""
    def __init__(self, port, firmware=DEV53, factory=None, *, allow_disconnected=False):
        if factory is None:
            from serial import Serial
            factory = Serial
        self.port, self.firmware, self.factory = port, firmware, factory
        self.device = None
        self.state = {}
        self.open_error = None
        try:
            self.reopen()
        except (OSError, WireError) as exc:
            if not allow_disconnected:
                raise
            self.open_error = str(exc)

    def reopen(self):
        """Replace a stale USB handle on the configured port, without taking control."""
        if self.device is not None:
            self.close()
        self.wire = WireSession(self, self.firmware)
        self.device = self.factory(port=None,baudrate=115200,timeout=.025,write_timeout=.25)
        try:
            self.device.dtr = self.device.rts = False
            self.device.port = self.port
            self.device.open()
            self.device.reset_input_buffer()
            state = self.read_status()
            self.open_error = None
            return state
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.device is not None and getattr(self.device, "is_open", True):
            self.device.close()

    def write(self, data):
        self.deadline = monotonic()+1.
        return self.device.write(data)

    def readline(self, limit):
        buf = bytearray()
        while len(buf)<limit and monotonic()<self.deadline:
            size = min(limit-len(buf), max(1, self.device.in_waiting))
            buf.extend(self.device.read(size))
            if b"\n" in buf[:-1]:
                raise WireError("unexpected_multiple_frames")
            if buf.endswith(b"\n"):
                return bytes(buf)
        raise WireError("serial_oversize" if len(buf)>=limit else "serial_timeout")

    def read_status(self):
        try:
            try:
                reply = self.wire.status()
            except WireError as exc:
                if str(exc) != "sequence_replayed":
                    raise
                prior = exc.status or {}
                if (prior.get("firmware") != self.wire.firmware
                        or prior.get("lease") is True
                        or prior.get("state") not in ("ready", "waiting_power", "fault")):
                    raise
                # Only idle hello can reset the board sequence. Never replay a write.
                self.wire.hello()
                reply = self.wire.status()
            self.state = inspect_status(reply["status"])
            self.frame_seen = monotonic()
            return self.state
        except (OSError, WireError):
            self.close()
            raise

    def apply_fast_snapshot(self, snapshot):
        """Merge the small unified-firmware poll snapshot into cached state.

        A full status frame contains raw servo diagnostics and takes roughly
        half a second at 115200 baud. The firmware's ``poll`` response is
        designed for the lease and Jog loop, so it must be used between full
        status reads.
        """
        if not isinstance(snapshot, dict) or not _ints(snapshot.get("p"), 6, 0, 4095):
            raise WireError("invalid_snapshot")
        prior = self.state.copy()
        ticks = list(snapshot["p"])
        q = from_ticks(ticks)
        trajectory = {
            "id": snapshot["id"],
            "active": snapshot["active"],
            "state": snapshot["traj"],
            "queued": snapshot["count"],
            "outcome": "fault" if snapshot["fault"] else snapshot["traj"],
        }
        # dev54 short replies carry the frame number and stop evidence,
        # but no feedback age, board clock or general stationary flag.
        if prior.get("frame") != snapshot["frame"]:
            self.frame_seen = monotonic()
        fresh = monotonic() - getattr(self, "frame_seen", 0.) < .25
        verified = snapshot["verified"] and not snapshot["active"]
        valid = fresh and snapshot["state"] in ("manual", "ready", "stopping", "homing")
        prior.update(
            ticks=ticks,
            goal_ticks=list(snapshot["goal"]),
            target_ticks=list(snapshot["target"]),
            q=q,
            pose=fk(q),
            mode=snapshot["state"],
            fault=(snapshot["reason"] or "board_fault") if snapshot["fault"] else None,
            lease=snapshot["lease"],
            trajectory=trajectory,
            active=snapshot["active"], verified=verified,
            last_trajectory_id=snapshot["id"], frame=snapshot["frame"],
            stationary=False if snapshot["active"] else (True if verified and valid else None),
            board_time_ms=None, feedback_age_ms=None, response_wait=None,
            feedback_number=snapshot["frame"],
            voltage=snapshot["voltage"],
            feedback_valid=valid,
        )
        self.state = prior
        return self.state

    def acquire(self, *, confirm, workspace_clear, physical_stop_ready, full_range,
                stop_requested=None):
        """Low-level SDK only. No automatic reconnect, lease or motion."""
        if not all(v is True for v in (confirm, workspace_clear, physical_stop_ready)):
            raise ValueError("confirmation_required")

        def check_stop():
            if stop_requested is not None and stop_requested.is_set():
                raise ValueError("stop_requested")

        # Wait for the startup hold to settle before taking the begin snapshot.
        # The board may report stationary while its verified hold is still
        # correcting a few encoder ticks after power-up.
        previous = None
        stable = 0
        deadline = monotonic() + 3.0
        while monotonic() < deadline:
            check_stop()
            current = self.read_status()
            check_stop()
            positions = tuple(current["ticks"] or ())
            if current["mode"] != "ready" or current["fault"]:
                raise WireError("not_ready")
            if positions and positions == previous:
                stable += 1
                if stable >= 3:
                    break
            else:
                previous = positions
                stable = 0
            sleep(0.05)
        if stable < 3:
            raise WireError("startup_hold_unstable")
        # Use the hello snapshot as the hold reference for begin. Reading a
        # separate status frame first can observe servo settling between
        # frames, which dev54-arm2 correctly rejects as trajectory_hold_changed.
        check_stop()
        hello = self.wire.hello()
        check_stop()
        s = inspect_status(hello["status"])
        if (s["mode"]!="ready" or s["fault"] or s["lease"] or not s["powered"]
                or not s["feedback_valid"] or not s["stationary"] or not s["torque_on"]):
            raise WireError("not_ready")
        reply = self.wire.begin(confirm=confirm, workspace_clear=workspace_clear,
                                physical_stop_ready=physical_stop_ready, full_range=full_range)
        # ``begin`` already carries a complete post-takeover status frame.
        # Re-reading status before the service worker starts can consume most
        # of the 900 ms firmware lease on a 115200 baud link and cause an
        # immediate lease_timeout during startup.
        status = reply.get("status") if isinstance(reply, dict) else None
        if isinstance(status, dict):
            self.state = inspect_status(status)
        return reply


class Observer:
    def __init__(self, link):
        self.link = link
        self.next_poll = monotonic()+.25
        self.failure = None

    def step(self):
        if self.failure or monotonic()<self.next_poll:
            return
        try:
            self.link.read_status()
        except (OSError,WireError):
            self.failure = "serial_disconnected"
        self.next_poll = monotonic()+.25

    def command(self, request):
        if request.get("cmd") not in ("status", "status_fast"):
            raise ValueError("read_only")
        if self.failure:
            raise ValueError(self.failure)
        return dict(state=self.link.state.copy())

    def _state(self):
        return self.link.state

    def close(self):
        self.link.close()


class ManualController:
    """One serial transaction at a time, driven by ControlServer.tick()."""

    manual_control = True

    def __init__(self, link, *, confirm, workspace_clear, physical_stop_ready, full_range,
                 standby=False):
        if link.wire.firmware != UNIFIED:
            raise WireError("manual_control_requires_unified")
        if not all(v is True for v in (confirm, workspace_clear, physical_stop_ready)):
            raise ValueError("confirmation_required")
        self.confirmations = dict(confirm=confirm, workspace_clear=workspace_clear,
                                  physical_stop_ready=physical_stop_ready, full_range=full_range)
        self.link = link
        self.failure = self.last_error = None
        self.stop_requested = None
        self.tcp_tracking = None
        self._clear_motion()
        self.last_jog_gap_ms = self.peak_jog_gap_ms = 0
        self._last_poll = 0.
        self._last_jog = None
        self._trajectory_id = 0
        self._owns_lease = False
        if getattr(link, "open_error", None):
            self.failure = "serial_disconnected:" + link.open_error
        elif link.state["lease"]:
            link.close()
            raise WireError("busy")
        elif not standby and link.state["mode"] == "ready" and not link.state["fault"]:
            self._acquire()

    def _acquire(self):
        self.link.acquire(**self.confirmations, stop_requested=self.stop_requested)
        self._owns_lease = True
        # begin already supplied a full status. Start the heartbeat immediately.
        self.link.frame_seen = monotonic()
        self._last_poll = 0.
        self.last_error = None

    def _clear_motion(self):
        self.owner = None
        self._jog = None
        self._line_start = None
        self._next_jog = None
        self._pending = []
        self._moving_to_target = False
        self._last_jog = None

    @property
    def jogging(self):
        return self._jog is not None

    def _state(self):
        state = dict(self.link.state, read_only=False, owner=self.owner,
                     serial_port=getattr(self.link, "port", None), can_reconnect=bool(self.failure),
                     tcp_tracking=self.tcp_tracking,
                     last_error=self.last_error, last_jog_gap_ms=self.last_jog_gap_ms,
                     peak_jog_gap_ms=self.peak_jog_gap_ms)
        if self.failure:
            state = dict(mode="disconnected", fault=self.failure, feedback_valid=False,
                         stationary=None, verified=False, lease=None, active=None,
                         ticks=None, q=None, pose=None, owner=None, read_only=False,
                         backend="serial", serial_port=state["serial_port"],
                         can_reconnect=True, last_error=self.last_error)
        return state

    def _check_standby(self):
        state = self.link.state
        # The board starts HOME itself after power returns. Keep observing
        # that unleased phase without acquiring control or renewing a lease.
        auto_home = state["mode"] == "homing" and state.get("startup_home")
        if state["lease"] or state["mode"] == "manual" or (state.get("active") and not auto_home):
            self.link.close()
            raise WireError("busy")

    def _reconnect(self):
        if not self.failure:
            raise ValueError("already_connected")
        self._clear_motion()
        self._owns_lease = False
        self.tcp_tracking = None
        try:
            self.link.reopen()
            self._check_standby()
        except (OSError, WireError) as exc:
            self.last_error = str(exc)
            if not self.failure.startswith("stop_unconfirmed:"):
                self.failure = "serial_disconnected:" + str(exc)
            raise
        self.failure = self.last_error = None
        self.last_jog_gap_ms = self.peak_jog_gap_ms = 0
        self._last_poll = monotonic()
        self._trajectory_id = 0
        return dict(event="reconnected", state=self._state())

    def _fast(self, op, **fields):
        started = monotonic()
        reply = self.link.wire.fast(op, **fields)
        self.link.apply_fast_snapshot(reply)
        if not reply["lease"]:
            self._owns_lease = False
        if op == "poll":
            self._last_poll = started
        return reply

    def _end(self, hard=False):
        # Clear before touching the wire, including when the brake reply fails.
        self._clear_motion()
        self._last_poll = 0.
        try:
            if hard:
                # Stop is accepted without a session. Preserve the session
                # for read-only stop verification, never for automatic rearming.
                self._fast("stop")
            elif self.link.state["lease"] and not self.link.state["fault"]:
                self._fast("release")
        except (OSError, WireError) as exc:
            self.failure = "stop_unconfirmed:" + str(exc)
            raise

    def _fail(self, exc):
        if self.failure:
            return
        self.last_error = str(exc)
        was_moving = self.owner is not None or self.link.state.get("active")
        self._clear_motion()
        if isinstance(exc, OSError) or (isinstance(exc, WireError) and
                (not exc.rejected or not self.link.wire.session_id)):
            self.failure = "serial_disconnected:" + str(exc)
        elif was_moving and not self.link.state.get("fault"):
            try:
                self._end()
            except (OSError, WireError):
                # _end recorded the failed brake. Never retry it implicitly.
                return

    def expire(self):
        self.last_error = "jog_input_expired"
        try:
            self._end()
        except (OSError, WireError) as exc:
            self._fail(exc)

    @staticmethod
    def _rates_to_ticks(rates):
        values = kinematics._vector(rates, 4)
        if max(abs(values)) > 40 * kinematics.DEG_PER_TICK:
            raise ValueError("firmware_rate_limit")
        ticks = [round(float(v) * sign / kinematics.DEG_PER_TICK)
                 for v, sign in zip(values, kinematics.SIGNS)]
        if not any(ticks):
            raise ValueError("below_resolution")
        return ticks

    def _vector(self, intent):
        cmd, rates, frame = intent
        if cmd == "tcp":
            rates = kinematics.jog_rates(self.link.state["q"], rates, frame)
        return self._rates_to_ticks(rates)

    def _send_jog(self, vector):
        now = monotonic()
        if self._last_jog is not None:
            gap = now - self._last_jog
            self.last_jog_gap_ms = round(gap * 1000, 1)
            self.peak_jog_gap_ms = max(self.peak_jog_gap_ms, self.last_jog_gap_ms)
            if gap >= JOG_SEND_LIMIT:
                self.expire()
                self.last_error = "jog_dispatch_late"
                return
        self._last_jog = now
        snapshot = self._fast("jog", v=vector)
        if snapshot["fault"] or not snapshot["lease"] or not snapshot["active"]:
            raise ValueError(snapshot["reason"] or "unexpected_stop")
        return snapshot

    def _prepare_next_jog(self):
        state = self.link.state
        if not state["feedback_valid"]:
            raise ValueError("feedback_lost")
        self._next_jog = self._vector(self._jog)
        if self._line_start is not None:
            self._next_jog, self.tcp_tracking = kinematics.track_base_jog(
                self._line_start, state["q"], self._jog[1], self._next_jog)
            if self._next_jog is None:
                raise ValueError("tcp_tracking_error")

    def _begin_move(self, cmd, request):
        ticks = self.link.state["ticks"]
        if cmd in ("joint_move", "movej"):
            points = plan(ticks, "movej", {"q": request.get("q")})
        else:
            pose = request.get("target_mm", request.get("pose"))
            if not isinstance(pose, (list, tuple)) or len(pose) not in (3, 4):
                raise ValueError("invalid_cartesian_target")
            if len(pose) == 3:
                pose = [*pose, request.get("pitch_deg", 0.)]
            points = plan(ticks, "movel", {"pose": pose})
        # Jog also consumes trajectory IDs on the board. Use a fresh frame
        # after planning and reject drift before transmitting the first point.
        snap = self._fast("poll")
        if snap["fault"] or not snap["lease"] or snap["active"]:
            raise ValueError(snap["reason"] or "not_ready")
        if snap["p"] != ticks or not self.link.state["feedback_valid"]:
            raise ValueError("start_changed")
        if self.stop_requested is not None and self.stop_requested.is_set():
            raise ValueError("stop_requested")
        self._trajectory_id = max(snap["id"], self._trajectory_id) + 1
        result = self._fast("trajectory_begin", trajectory_id=self._trajectory_id,
                            start_ticks=ticks, speed=40, acceleration=2,
                            duration_ms=min(120000, points[-1]["t_ms"] + 300),
                            start_delay_ms=500)
        self._moving_to_target = True
        self._pending = points
        return result

    def _step(self):
        now = monotonic()
        state = self.link.state
        if self.jogging:
            if now - self._last_jog >= JOG_PERIOD:
                self._send_jog(self._next_jog)
                if self.jogging:
                    # Evaluate the reply immediately so a divergent line is
                    # released without waiting for another browser request.
                    self._prepare_next_jog()
            return
        # No lease is renewed in fault or after a hard stop. Use the full
        # idle status to see a power cycle, without taking control on startup.
        if not self._owns_lease:
            if now - self._last_poll >= 1.0:
                self.link.read_status()
                self._check_standby()
                self._last_poll = now
            return
        queued = (state.get("trajectory") or {}).get("queued", 0)
        if self._pending and queued <= 24 and now - self._last_poll < .22:
            batch = self._pending[:8]
            snap = self._fast("trajectory_append", trajectory_id=self._trajectory_id,
                              points=batch, final=len(self._pending) <= 8)
            del self._pending[:len(batch)]
        else:
            if now - self._last_poll < (.05 if self.owner or state["mode"] == "stopping" else .1):
                return
            snap = self._fast("poll")
        if snap["fault"] or not snap["lease"]:
            self._clear_motion()
        elif self.owner and not self.link.state["feedback_valid"]:
            raise ValueError("feedback_lost")
        elif self._moving_to_target and snap["id"] != self._trajectory_id:
            raise ValueError("trajectory_changed")
        elif not snap["active"]:
            if self._moving_to_target and snap["traj"] != "completed":
                self.last_error = snap["reason"] or "unexpected_stop"
            self._clear_motion()

    def step(self):
        if not self.failure:
            try:
                self._step()
            except (WireError, OSError, ValueError, ArithmeticError) as exc:
                self._fail(exc)

    def command(self, request):
        cmd = request.get("cmd")
        if cmd in ("status", "status_fast"):
            return dict(state=self._state())
        if cmd == "reconnect":
            return self._reconnect()
        if self.failure and cmd != "stop":
            raise ValueError(self.failure)
        try:
            return self._command(cmd, request)
        except (OSError, WireError) as exc:
            self._fail(exc)
            raise
        except ValueError as exc:
            if self.jogging and request.get("owner") == self.owner and cmd == self._jog[0]:
                self._fail(exc)
            raise

    def _command(self, cmd, request):
        state = self.link.state
        owner = request.get("owner")
        if cmd == "stop":
            self._end(hard=True)
            return dict(event="stop_requested", state=self._state())
        if self.owner and owner != self.owner:
            raise ValueError("busy")
        if cmd == "release":
            if self.owner:
                self._end()
            return dict(event="released", state=self._state())
        if state["fault"]:
            raise ValueError(state["fault"])
        if cmd == "rearm":
            if state["mode"] != "ready" or state["lease"] or state.get("active"):
                raise ValueError("not_ready")
            self._acquire()
            return dict(event="armed", state=self._state())
        if state["mode"] != "manual" or not state["lease"] or not self._owns_lease:
            raise ValueError("busy" if state["mode"] == "stopping" else "no_lease")
        if not state["feedback_valid"]:
            raise ValueError("feedback_lost")
        if not isinstance(owner, str) or not owner:
            raise ValueError("owner_required")
        if self.owner or state.get("active"):
            if not self.jogging or cmd != self._jog[0]:
                raise ValueError("busy")
        if cmd in ("jog", "tcp"):
            frame = request.get("frame", "B")
            if frame not in ("B", "G"):
                raise ValueError("invalid_frame")
            rates = kinematics._vector(request.get("v"), 4 if cmd == "jog" else 3)
            intent = (cmd, rates.tolist(), frame)
            if self.jogging:
                # A renewal must not re-anchor the line or reset its error.
                if intent != self._jog:
                    if cmd == "tcp" and frame == "B":
                        previous = self._jog[1]
                        scale = max(abs(rates))
                        old_scale = max(map(abs, previous))
                        if not scale:
                            raise ValueError("below_resolution")
                        if self._line_start is None or any(
                                abs(a/scale - b/old_scale) > 1e-8 for a, b in zip(rates, previous)):
                            self._line_start = state["pose"]
                    else:
                        self._line_start = None
                        self.tcp_tracking = None
                    self._jog = intent
                    self._prepare_next_jog()
                return dict(event="renewed", state=self._state())
            vector = self._vector(intent)
            self.last_jog_gap_ms = self.peak_jog_gap_ms = 0
            self.tcp_tracking = None
            result = self._send_jog(vector)
            self._jog = intent
            self._line_start = state["pose"] if cmd == "tcp" and frame == "B" else None
            self.owner = owner
            self._prepare_next_jog()
        elif cmd == "grip":
            tick = request.get("tick")
            if type(tick) is not int or not 2047 <= tick <= 3150:
                raise ValueError("invalid_grip")
            result = self._fast("grip", tick=tick)
        elif cmd == "home":
            result = self._fast("home")
        elif cmd in ("joint_move", "movej", "cartesian_move", "movel"):
            result = self._begin_move(cmd, request)
        else:
            raise ValueError("serial_manual_command_unavailable")
        if cmd != "tcp":
            self.tcp_tracking = None
        self.owner = owner if result["active"] else None
        if self.owner and not self.link.state["feedback_valid"]:
            self._fail(ValueError("feedback_lost"))
            raise ValueError("feedback_lost")
        self.last_error = None
        return dict(event="accepted", board=result, state=self._state())

    def close(self):
        try:
            if self._owns_lease and self.link.state.get("lease") and not self.failure:
                self._end(hard=True)
        finally:
            self.link.close()
