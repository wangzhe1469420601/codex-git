"""Explicit serial connections for read-only observation and approved manual control."""
from time import monotonic

from .control import HOME
from .kinematics import fk, from_ticks
from .wire import DEV53, UNIFIED, WireSession, WireError, _ints
from . import kinematics

HOME_HASH = "3fc8a9083d6c37e651913ce77e956618355bc97fdb3b34265ee23fa42b2267cf"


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
    return dict(backend="serial",simulation=False,read_only=True,firmware=version,
                capabilities=caps,voltage=s["supply_mv"],mode=s["state"],owner=None,
                ticks=ticks,q=q,pose=fk(q) if valid else None,nominal=True,
                fault=(s.get("reason") or "board_fault") if s["fault_active"] else None,
                frame=s.get("feedback_number"),board_time_ms=s.get("board_time_ms"),
                response_wait=trajectory.get("response_wait"),
                **{k:s.get(k) for k in ("stationary","lease","feedback_valid","feedback_age_ms",
                                        "torque_on","powered","fault_event_id","last_auto_home")})


def _control_state(status, owner=None):
    """Convert a board status to the service state shape used by the web UI."""
    state = inspect_status(status)
    state["read_only"] = False
    state["owner"] = owner
    state["epoch"] = None
    return state


class SerialLink:
    """One transaction at a time. A failed exchange closes the link."""
    def __init__(self, port, firmware=DEV53, factory=None):
        if factory is None:
            from serial import Serial
            factory = Serial
        self.wire = WireSession(self,firmware)
        self.device = factory(port=None,baudrate=115200,timeout=.025,write_timeout=.25)
        try:
            self.device.dtr = self.device.rts = False
            self.device.port = port
            self.device.open()
            self.device.reset_input_buffer()
            self.read_status()
        except BaseException:
            self.close()
            raise

    def close(self):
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
                prior = inspect_status(exc.status)
                if (prior["firmware"] != self.wire.firmware or prior["lease"]
                        or prior["mode"] not in ("ready","waiting_power","fault")):
                    raise
                # Only idle hello can reset the board sequence. Never replay a write.
                self.wire.hello()
                reply = self.wire.status()
            self.state = inspect_status(reply["status"])
            return self.state
        except (OSError, WireError):
            self.close()
            raise

    def acquire(self, *, confirm, workspace_clear, physical_stop_ready, full_range):
        """Low-level SDK only. No automatic reconnect, lease or motion."""
        if not all(v is True for v in (confirm, workspace_clear, physical_stop_ready, full_range)):
            raise ValueError("confirmation_required")
        s = self.read_status()
        if (s["mode"]!="ready" or s["fault"] or s["lease"] or not s["powered"]
                or not s["feedback_valid"] or not s["stationary"] or not s["torque_on"]):
            raise WireError("not_ready")
        hello = self.wire.hello()
        inspect_status(hello["status"])
        return self.wire.begin(confirm=confirm, workspace_clear=workspace_clear,
                               physical_stop_ready=physical_stop_ready, full_range=full_range)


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
        if request.get("cmd") != "status":
            raise ValueError("read_only")
        if self.failure:
            raise ValueError(self.failure)
        return dict(state=self.link.state.copy())

    def close(self):
        self.link.close()


class ManualController:
    """Unified-firmware manual controller with an explicit startup lease.

    This controller is intentionally separate from ``Observer``. The caller must
    pass all four physical-safety confirmations before the serial lease is
    acquired. It supports the low-level manual actions that the board exposes
    directly. MoveJ and MoveL remain unavailable until a timed trajectory layer
    is added.
    """
    def __init__(self, link, *, confirm, workspace_clear, physical_stop_ready, full_range):
        if link.wire.firmware != UNIFIED:
            raise WireError("manual_control_requires_unified")
        link.acquire(confirm=confirm, workspace_clear=workspace_clear,
                     physical_stop_ready=physical_stop_ready, full_range=full_range)
        self.link = link
        self.manual_control = True
        self.owner = None
        self.failure = None
        self.state()

    def state(self):
        if self.failure:
            raise ValueError(self.failure)
        try:
            return self.link.read_status()
        except (OSError, WireError):
            self.failure = "serial_disconnected"
            raise ValueError(self.failure)

    def step(self):
        if not self.failure:
            try:
                self.link.read_status()
            except (OSError, WireError):
                self.failure = "serial_disconnected"

    def expire(self):
        """Stop an expired browser/CLI lease before accepting a new owner."""
        if self.failure:
            return
        try:
            self.link.wire.stop()
            self.owner = None
            self.link.read_status()
        except (OSError, WireError):
            self.failure = "serial_disconnected"

    def command(self, request):
        if self.failure:
            raise ValueError(self.failure)
        cmd = request.get("cmd")
        if cmd == "status":
            return dict(state=self._state())
        if cmd == "stop":
            self.link.wire.stop()
            self.owner = None
            return dict(event="stopped", state=self._state())
        if cmd not in ("jog", "tcp", "grip", "home"):
            raise ValueError("serial_manual_command_unavailable")
        owner = request.get("owner")
        if self.owner and owner != self.owner:
            raise ValueError("busy")
        self.owner = owner
        if cmd == "jog":
            result = self.link.wire.jog_degrees(request.get("v"))
        elif cmd == "tcp":
            rates = request.get("v")
            frame = request.get("frame", "B")
            if frame not in ("B", "G"):
                raise ValueError("invalid_frame")
            q = self.link.state["q"]
            result = self.link.wire.jog_degrees(kinematics.velocity(q, rates, frame))
        elif cmd == "grip":
            result = self.link.wire.grip(request.get("tick"))
        else:
            result = self.link.wire.home()
        return dict(event="accepted", board=result, state=self._state())

    def _state(self):
        state = self.link.state.copy()
        state["read_only"] = False
        state["owner"] = self.owner
        state["epoch"] = None
        return state

    def close(self):
        try:
            if self.link.wire.session_id:
                self.link.wire.stop()
        finally:
            self.link.close()
