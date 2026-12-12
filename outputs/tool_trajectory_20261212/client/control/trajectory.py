"""Bounded lazy input for timed trajectories; never owns a transport."""
from __future__ import annotations

import queue
import threading


class TrajectoryInput:
    """Read at most eight points ahead without blocking stop or lease keepalive.

    Python cannot interrupt arbitrary user iterator code. A blocked iterator is
    isolated in a daemon producer; after close it cannot enqueue or touch I/O.
    Iterators should return promptly and must not own the board transport.
    """

    def __init__(self, points):
        self._points = points
        self._queue = queue.Queue(maxsize=8)
        self._closed = threading.Event()
        self.done = False
        self._thread = threading.Thread(target=self._produce, name="arm-trajectory-input", daemon=True)
        self._thread.start()

    def _put(self, item):
        while not self._closed.is_set():
            try:
                self._queue.put(item, timeout=.025)
                return
            except queue.Full:
                pass

    def _produce(self):
        iterator = None
        try:
            iterator = iter(self._points)
            while not self._closed.is_set():
                try:
                    point = next(iterator)
                except StopIteration:
                    self._put(("done", None))
                    return
                self._put(("point", point))
        except BaseException as error:
            self._put(("error", error))
        finally:
            if iterator is not None and hasattr(iterator, "close"):
                iterator.close()

    def batch(self, maximum):
        result = []
        while len(result) < maximum and not self.done:
            try:
                kind, value = self._queue.get(timeout=.001 if not result else 0)
            except queue.Empty:
                break
            if kind == "error":
                raise value
            if kind == "done":
                self.done = True
            else:
                result.append(value)
        return result

    def close(self):
        self._closed.set()


def validate_point(point, previous_time, previous_targets, start_ticks, limits, speed):
    if not isinstance(point, dict) or set(point) != {"t_ms", "targets_ticks"}:
        raise ValueError("Each trajectory point requires t_ms and targets_ticks")
    at = point["t_ms"]
    targets = list(point["targets_ticks"])
    if type(at) is not int or not previous_time < at <= 120000:
        raise ValueError("t_ms must increase strictly within 120000 elapsed milliseconds")
    if len(targets) != 6 or any(type(value) is not int for value in targets):
        raise ValueError("Six integer trajectory targets are required")
    if any(not lo <= target <= hi for target, (lo, hi) in zip(targets, limits)):
        raise ValueError("Trajectory target exceeds current board limits")
    if targets[1]+targets[2] != 4096:
        raise ValueError("Trajectory shoulders must sum to 4096")
    if targets[5] != start_ticks[5]:
        raise ValueError("Trajectory gripper target must stay fixed")
    if any(abs(target-old)*1000 > speed*(at-previous_time)
           for target, old in zip(targets, previous_targets)):
        raise ValueError("Trajectory segment exceeds speed_ticks_s")
    return at, targets
