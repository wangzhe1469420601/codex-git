"""Synchronous dev50 JSON lines over an injected, bounded byte stream."""
import json


class WireError(RuntimeError):
    pass


def encode_line(message):
    return json.dumps(message, separators=(",", ":"), allow_nan=False).encode() + b"\n"


def decode_line(line):
    if not line.endswith(b"\n") or len(line) > 16384:
        raise WireError("incomplete_or_oversized_reply")
    try:
        obj = json.loads(line.decode("utf-8"))
    except ValueError as exc:
        raise WireError("invalid_json") from exc
    if not isinstance(obj, dict):
        raise WireError("invalid_reply")
    return obj


def _ints(values, size, low, high):
    return (isinstance(values, (list, tuple)) and len(values) == size
            and all(type(x) is int and low <= x <= high for x in values))


class WireSession:
    """Single caller only. No retries, implicit confirmations or timer threads."""

    def __init__(self, stream):
        self.stream = stream
        self.seq = 0
        self.session_id = None

    def _call(self, op, **fields):
        if op not in ("hello", "status", "stop", "sim"):
            if not self.session_id:
                raise WireError("hello_required")
            fields["session_id"] = self.session_id
        self.seq += 1
        raw = encode_line(dict(op=op, seq=self.seq, **fields))
        try:
            if self.stream.write(raw) != len(raw):
                raise WireError("short_write")
            reply = decode_line(self.stream.readline(16385))
            if type(reply.get("seq")) is not int or reply["seq"] != self.seq:
                raise WireError("sequence_mismatch")
            if reply.get("ok") is not True:
                raise WireError(reply.get("error") or "rejected")
            if fields.get("fast") or op == "poll":
                if (not all(_ints(reply.get(k), 6, 0, 4095) for k in ("p","goal","target"))
                        or not all(type(reply.get(k)) is bool for k in ("lease","active","fault","verified"))
                        or not all(type(reply.get(k)) is int for k in ("frame","voltage","id","count"))
                        or not all(isinstance(reply.get(k),str) for k in ("traj","state","reason"))):
                    raise WireError("invalid_snapshot")
                return reply
            if op == "jog":
                if not _ints(reply.get("p"), 6, 0, 4095):
                    raise WireError("invalid_positions")
                return reply
            status = reply.get("status")
            if not isinstance(status, dict) or status.get("protocol") != "arm-rebuild/1" or (
                    status.get("firmware") != "2.0.0-rc.9-dev.50"):
                raise WireError("identity_mismatch")
            sid = status.get("session_id")
            if op == "hello":
                if not isinstance(sid, str) or not sid or status.get("lease") is not False:
                    raise WireError("no_idle_session")
                self.session_id = sid
            elif self.session_id and op != "stop" and sid != self.session_id:
                raise WireError("session_mismatch")
            return reply
        except (WireError, OSError):
            self.session_id = None
            raise

    def hello(self):
        return self._call("hello")

    def fast(self, op, **fields):
        return self._call(op, fast=True, **fields)

    def status(self):
        return self._call("status")

    def begin(self, *, confirm, workspace_clear, physical_stop_ready, full_range):
        if not all(v is True for v in (confirm, workspace_clear, physical_stop_ready, full_range)):
            raise ValueError("confirmation_required")
        return self._call("begin", confirm=confirm, workspace_clear=workspace_clear,
                          physical_stop_ready=physical_stop_ready, full_range=full_range)

    def jog(self, v):
        if not _ints(v, 4, -40, 40):
            raise ValueError("invalid_jog")
        return self._call("jog", v=v) if any(v) else self.stop()

    def jog_degrees(self, rates):
        from .kinematics import DEG_PER_TICK, _vector
        rates = _vector(rates, 4)
        if max(abs(rates)) > 40 * DEG_PER_TICK:
            raise ValueError("firmware_rate_limit")
        ticks = [round(float(v)*sign/DEG_PER_TICK)
                 for v, sign in zip(rates, (-1, 1, 1, 1))]
        if any(rates) and not any(ticks):
            raise ValueError("below_resolution")
        return self.jog(ticks)

    def heartbeat(self):
        return self._call("heartbeat")

    def stop(self):
        self.session_id = None
        return self._call("stop")

    def trajectory_begin(self, trajectory_id, start_ticks, speed, acceleration,
                         duration_ms, start_delay_ms=1000):
        if not _ints(start_ticks, 6, 0, 4095) or not _ints(
                [trajectory_id, duration_ms, start_delay_ms], 3, 0, 0xffffffff
        ) or not _ints([speed, acceleration], 2, 0, 0x7fffffff):
            raise ValueError("invalid_trajectory")
        return self._call("trajectory_begin", trajectory_id=trajectory_id,
                          start_ticks=start_ticks, speed=speed, acceleration=acceleration,
                          duration_ms=duration_ms, start_delay_ms=start_delay_ms)

    def trajectory_append(self, trajectory_id, points, final):
        if type(final) is not bool or not 1 <= len(points) <= 8 or any(
                not _ints([trajectory_id, p.get("point_seq"), p.get("t_ms")], 3, 0, 0xffffffff)
                or not _ints(p.get("targets"), 6, 0, 4095) for p in points):
            raise ValueError("invalid_points")
        return self._call("trajectory_append", trajectory_id=trajectory_id, points=points, final=final)
