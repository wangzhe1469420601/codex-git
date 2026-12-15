"""Closed-loop unified firmware runner. Only the local C++ harness is used."""
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from pathlib import Path
from queue import Empty, Queue
import subprocess
from threading import Thread
from time import perf_counter

import numpy as np

from . import kinematics as k
from .control import vector, LIMITS
from .planning import plan
from .wire import WireError, WireSession, UNIFIED


class NativeController:
    def __init__(self):
        exe = Path(__file__).resolve().parents[1] / "firmware" / "unified.exe"
        self.proc = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        self.lines = Queue()
        self.reader = Thread(target=self._receive, daemon=True)
        self.reader.start()
        self.wire = WireSession(self)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.mode = "idle"
        self.owner = self.fault = self.active = self.future = None
        self.results = OrderedDict()
        self.clock = 0
        try:
            self.wire.hello()
            self.snap = self.wire.fast("poll")
        except Exception:
            self.close()
            raise

    def write(self, data):
        n = self.proc.stdin.write(data)
        self.proc.stdin.flush()
        return n

    def _receive(self):
        try:
            while line := self.proc.stdout.readline(16385):
                self.lines.put(line)
        finally:
            self.lines.put(b"")

    def readline(self, limit):
        try:
            return self.lines.get(timeout=.1)
        except Empty as exc:
            self.proc.kill()
            raise WireError("native_timeout") from exc

    def close(self):
        self.pool.shutdown(cancel_futures=True)
        with suppress(OSError):
            self.proc.stdin.close()
        try:
            self.proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.reader.join()
        self.proc.stdout.close()

    def state(self):
        s = self.snap
        q = k.from_ticks(s["p"])
        return dict(mode=self.mode, owner=self.owner, active=self.active,
                    simulation=True, backend="native", firmware=UNIFIED, outputs=s["writes"],
                    q=q, ticks=s["p"], pose=k.fk(q), q_command=k.from_ticks(s["goal"]),
                    q_target=k.from_ticks(s["target"]), fault=self.fault,
                    frame=s["frame"], voltage=s["voltage"], verified=s["verified"],
                    board_state=s["state"], trajectory=s["traj"])

    def _finish(self, event):
        if self.active:
            self.results[self.active]["event"] = event
        if self.future:
            self.future.cancel()
        self.active = self.owner = self.future = None
        self.mode = "idle"

    def _stop(self, reason):
        self.snap = self.wire.fast("stop")
        self.mode = "stopping"
        self.reason = reason

    def command(self, request):
        cmd, key, owner = (request.get(x) for x in ("cmd", "id", "owner"))
        if not all(isinstance(x,str) and 0 < len(x) <= 64 for x in (cmd,key,owner)):
            raise ValueError("invalid_envelope")
        if cmd == "status":
            return dict(state=self.state())
        if cmd == "result":
            return dict(self.results[request["request_id"]])
        if self.mode == "disconnected":
            raise ValueError("native_disconnected")
        if cmd == "stop":
            if self.mode != "stopping":
                self._stop("stopped")
            return dict(event=self.mode)
        if key in self.results:
            raise ValueError("duplicate_id")
        if self.fault:
            raise ValueError(self.fault)
        continuous = cmd in ("jog", "tcp")
        if self.mode != "idle" and not (continuous and self.owner == owner and cmd == self.mode):
            raise ValueError("busy")
        if continuous:
            v = vector(request["v"], 4 if cmd == "jog" else 3, 30 if cmd == "jog" else 100)
            frame = request.get("frame", "B")
            if frame not in ("B","G"):
                raise ValueError("invalid_frame")
            if not any(v):
                self._stop("stopped")
                return dict(event="stopping")
            if self.active:
                self.results[self.active]["event"] = "updated"
            self.v, self.frame = v, frame
            self.deadline = perf_counter() + .15
            self.expire = self.clock + 150
        elif cmd in ("movej","movel"):
            self.start_ticks = self.snap["p"]
            self.future = self.pool.submit(plan, self.start_ticks, cmd, request, drive=self.snap["goal"])
        elif cmd == "grip":
            tick = request["tick"]
            if type(tick) is not int or not LIMITS[5][0] <= tick <= LIMITS[5][1]:
                raise ValueError("gripper_limit")
            self.tick = tick
        elif cmd != "home":
            raise ValueError("unknown_command")
        self.mode, self.owner, self.active = cmd, owner, key
        self.started = perf_counter()
        self.results[key] = dict(event="accepted", first_sent_ms=None, first_output_ms=None)
        if len(self.results) > 512:
            self.results.popitem(last=False)
        return dict(event="accepted")

    def _jog(self):
        v = self.v if self.mode == "jog" else np.array(
            k.velocity(k.from_ticks(self.snap["p"]), self.v, self.frame))
        rates = v * [-1,1,1,1] / k.DEG_PER_TICK
        rates /= max(1., max(abs(rates))/40)
        ticks = np.rint(rates).astype(int).tolist()
        if not any(ticks):
            raise ValueError("below_resolution")
        self.snap = self.wire.fast("jog", v=ticks)

    def _start(self):
        if self.future:
            self.points = self.future.result()
            self.future = None
            if self.start_ticks != self.snap["p"]:
                raise ValueError("start_changed")
        if not self.snap["lease"]:
            self.wire.hello()
            # These acknowledgements are exclusive to the synthetic workspace.
            self.snap = self.wire.fast("begin", confirm=True, workspace_clear=True,
                                       physical_stop_ready=True, full_range=True)
        if self.mode in ("jog","tcp"):
            self._jog()
        elif self.mode == "home":
            self.snap = self.wire.fast("home")
        elif self.mode == "grip":
            self.snap = self.wire.fast("grip", tick=self.tick)
        else:
            self.trajectory = self.snap["id"] + 1
            self.snap = self.wire.fast("trajectory_begin", trajectory_id=self.trajectory,
                                       start_ticks=self.start_ticks, speed=40, acceleration=2,
                                       duration_ms=self.points[-1]["t_ms"], start_delay_ms=300)
            self._feed()

    def _feed(self):
        if self.snap["count"] <= 24 and self.points:
            self.snap = self.wire.fast("trajectory_append", trajectory_id=self.trajectory,
                                       points=self.points[:8], final=len(self.points)<=8)
            del self.points[:8]

    def step(self):
        if self.mode == "disconnected":
            return
        try:
            self._step()
        except (WireError, OSError, ValueError, ArithmeticError, KeyError, TypeError) as e:
            self.fault = str(e)
            if self.active:
                self.results[self.active]["error"] = self.fault
            self._finish("fault")
            try:
                self._stop("fault")
            except (WireError, OSError):
                self.mode = "disconnected"

    def _step(self):
        self.clock += 10
        self.snap = self.wire.fast("sim", _sim={"step_ms":10})
        if self.mode == "stopping":
            if self.snap["verified"] and not self.snap["lease"]:
                if not self.snap["fault"] and self.reason != "fault":
                    self.fault = None
                self._finish(self.reason)
            return
        if self.snap["fault"]:
            raise ValueError(self.snap["reason"] or "board_fault")
        if self.snap["lease"] and self.clock % 200 == 0:
            self.snap = self.wire.fast("poll")
        if not self.active or (self.future and not self.future.done()):
            return
        jog = self.mode in ("jog", "tcp")
        if jog and (perf_counter() >= self.deadline or self.clock >= self.expire):
            self._stop("expired")
            return
        result = self.results[self.active]
        if result["event"] == "accepted":
            self.initial_writes = self.snap["writes"]
            self._start()
            result.update(event="running", first_sent_ms=(perf_counter()-self.started)*1000)
        elif not self.snap["active"]:
            if jog or (self.mode in ("movej","movel") and self.snap["traj"] != "completed"):
                raise ValueError(self.snap["reason"] or "unexpected_stop")
            if (self.snap["state"] != "manual" or not self.snap["lease"]
                    or self.snap["fault"] or self.wire.status()["status"]["gripper_contact_pending"]):
                raise ValueError(self.snap["reason"] or "unverified_end_state")
            self._finish("completed")
        elif jog and self.clock % 60 == 0:
            self._jog()
        elif self.mode in ("movej","movel"):
            self._feed()
        if result["first_output_ms"] is None and self.snap["writes"] > self.initial_writes:
            result["first_output_ms"] = (perf_counter() - self.started)*1000

