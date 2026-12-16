"""Read-only diagnostics after a temperature interlock. Never authorize motion."""

AXES = (12, 13, 14)
LIMITS = {12: 65, 13: 65, 14: 47}  # Existing experiment review limits, in Celsius.
RECHECKS = 6


def reading(sample):
    if isinstance(sample, dict):
        axis, valid, error, stamp, raw = (sample[k] for k in
                                          ("id", "valid", "error", "at_ms", "raw"))
    else:
        axis, valid, error, stamp, packed = sample
        raw = bytes.fromhex(packed)
    if (valid is not True or error != 0 or type(stamp) is not int or stamp < 0
            or len(raw) != 15 or any(type(b) is not int or not 0 <= b <= 255 for b in raw)
            or raw[7] == 0):
        raise ValueError("invalid sample")
    return axis, stamp, raw[7], int.from_bytes(bytes(raw[13:15]), "little")


def snapshot(status):
    try:
        rows = [reading(status["samples"][axis-11]) for axis in AXES]
        if tuple(r[0] for r in rows) == AXES:
            return rows
    except (KeyError, IndexError, TypeError, ValueError):
        pass
    return None


class TemperatureReview:
    def __init__(self):
        self.trigger = None
        self.previous = None
        self.hot = 0
        self.invalid = False
        self.frames = 0
        self.reference = None
        self.hold = None
        self.changed_axes = set()

    def observe(self, status):
        rows = snapshot(status)
        high = [r[0] for r in rows or () if r[2] >= LIMITS[r[0]]]
        stale = rows and self.previous and any(
            r[1] <= p[1] for r, p in zip(rows, self.previous))
        if self.trigger is None and (not rows or high or stale):
            self.trigger = {"samples": rows, "previous": self.previous}
        if self.trigger is not None:
            if not rows or stale:
                self.invalid = True
            if high:
                self.hot += 1
                self.changed_axes.update(high)
        self.previous = rows

    def recheck(self, status):
        self.observe(status)
        self.frames += 1
        stop = status.get("stop_evidence")
        voltage = status.get("supply_mv")
        writes = status.get("target_writes")
        positions = status.get("positions")
        hold = (tuple(positions), writes) if isinstance(positions, list) else None
        if self.frames == 1:
            self.reference = self.previous
            self.hold = hold
        if self.previous and self.reference:
            for row, ref in zip(self.previous, self.reference):
                if abs(row[2]-ref[2]) > 2 or abs(row[3]-ref[3]) > 10:
                    self.changed_axes.add(row[0])
                    self.invalid = True
        safe = (status.get("state") == "ready" and status.get("lease") is False
                and status.get("stationary") and status.get("feedback_valid")
                and status.get("fault_active") is False and not status.get("experiment_block")
                and status.get("powered") and type(voltage) is int and 11000 < voltage < 12600
                and isinstance(stop, dict) and stop.get("verified") and stop.get("mask") == 63
                and type(writes) is int and hold is not None and hold == self.hold
                and len(positions) == 6 and positions == stop.get("positions"))
        if not safe:
            result = "hold_unverified"
        elif self.hot > 1:
            result = "repeated_high"
        elif self.invalid:
            result = "invalid_feedback"
        elif self.frames < RECHECKS:
            result = "sampling"
        else:
            result = "isolated_reading"
        return dict(result=result, frames=self.frames, hot_frames=self.hot,
                    flagged_axes=sorted(self.changed_axes),
                    trigger=self.trigger, latest=self.previous, paused=True)
