"""Deterministic offline controller. No serial device access."""
from collections import OrderedDict
from math import ceil
from time import perf_counter
import numpy as np
from . import kinematics as k

HOME = [2047, 2047, 2049, 2047, 2559, 2514]
LIMITS = [(0,4095), (949,3071), (1023,3151), (512,3097), (700,3396), (2047,3150)]
DT = .01


def checked(q, grip):
    ticks = k.to_ticks(q, grip)
    if any(not lo <= t <= hi for t, (lo, hi) in zip(ticks, LIMITS)):
        raise ValueError("joint_limit")
    return ticks


def vector(data, n, limit):
    v = k._vector(data, n)
    if max(abs(v)) > limit:
        raise ValueError("out_of_range")
    return v


class Simulator:
    def __init__(self):
        self.ticks = HOME.copy()
        self.q = np.array(k.from_ticks(HOME))
        self.target = self.q.copy()
        self.grip = HOME[-1]
        self.mode = "idle"
        self.owner = self.fault = self.active = None
        self.speed = np.zeros(4)
        self.results = OrderedDict()
        self.outputs = 0

    def state(self):
        q = k.from_ticks(self.ticks)
        return dict(mode=self.mode, owner=self.owner, fault=self.fault,
                    q=q, ticks=self.ticks, pose=k.fk(q), simulation=True,
                    q_target=self.target.tolist(), q_command=self.q.tolist(),
                    active=self.active, outputs=self.outputs)

    def finish(self, event):
        if self.active:
            self.results[self.active]["event"] = event
        self.mode = "idle"
        self.active = self.owner = None
        self.speed.fill(0)
        self.target = self.q.copy()

    def command(self, request):
        cmd, key, owner = (request.get(x) for x in ("cmd","id","owner"))
        if not all(isinstance(x,str) and 0 < len(x) <= 64 for x in (cmd,key,owner)):
            raise ValueError("invalid_envelope")
        if cmd == "status":
            return dict(state=self.state())
        if cmd == "result":
            return dict(self.results[request["request_id"]])
        if cmd == "stop":
            self.finish("stopped")
            self.fault = None
            return dict(event="stopped")
        if key in self.results:
            raise ValueError("duplicate_id")
        if self.fault:
            raise ValueError("stop_to_reset")
        continuous = cmd in ("jog", "tcp")
        if self.active and not (continuous and self.owner == owner and cmd == self.mode):
            raise ValueError("busy")
        now = perf_counter()
        if continuous:
            v = vector(request["v"], 4 if cmd == "jog" else 3, 30 if cmd == "jog" else 100)
            frame = request.get("frame", "B")
            if frame not in ("B","G"):
                raise ValueError("invalid_frame")
            if self.active:
                self.results[self.active]["event"] = "updated"
            self.v, self.frame, self.deadline = v, frame, now + .15
        else:
            self.plan(cmd, request)
        self.mode, self.owner, self.active = cmd, owner, key
        self.started = now
        self.results[key] = dict(event="accepted", first_output_ms=None)
        if len(self.results) > 512:
            self.results.popitem(last=False)
        return dict(event="accepted")

    def plan(self, cmd, r):
        start = self.q.copy()
        goal, grip = start, self.grip
        duration = .2
        if cmd == "home":
            goal, grip = np.array(k.from_ticks(HOME)), HOME[-1]
        elif cmd == "grip":
            grip = r["tick"]
            if type(grip) is not int:
                raise ValueError("integer_tick_required")
        elif cmd == "movej":
            goal = vector(r["q"], 4, 180)
        elif cmd == "movel":
            a = np.array(k.fk(start))
            pose = r["pose"]
            b = vector(pose, len(pose), 1500)
            if len(b) == 3:
                b = np.append(b, a[3])
            if len(b) != 4:
                raise ValueError("invalid_pose")
            goal = np.array(k.ik(b, start))
            duration = max(duration, np.linalg.norm(b[:3]-a[:3])/30)
            self.line = a, b
        else:
            raise ValueError("unknown_command")
        checked(goal, grip)
        self.origin, self.target = start, goal
        self.g0, self.g1 = self.grip, grip
        self.steps = ceil(max(duration, max(abs(goal-start))/15, abs(grip-self.grip)/200)/DT)
        self.index = 0

    def step(self):
        if not self.active:
            return
        try:
            self._step()
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            self.fault = str(exc)
            self.finish("fault")

    def _step(self):
        done = False
        grip = self.grip
        if self.mode in ("jog", "tcp"):
            if perf_counter() >= self.deadline:
                self.finish("expired")
                return
            v = self.v if self.mode=="jog" else np.array(k.velocity(self.q, self.v, self.frame))
            v = v / max(1., max(abs(v))/30)
            self.speed += np.clip(v-self.speed, -120*DT, 120*DT)
            q = self.q + self.speed*DT
            self.target = q
        else:
            self.index += 1
            u = min(1., self.index / self.steps)
            s = u*u*(3-2*u)
            if self.mode == "movel":
                a,b = self.line
                q = np.array(k.ik(a+(b-a)*s, self.q))
                if max(abs(q-self.q)) > 30*DT:
                    raise ValueError("path_rate_limit")
            else:
                q = self.origin + (self.target-self.origin)*s
            grip = round(self.g0+(self.g1-self.g0)*s)
            done = u == 1
        self.ticks = checked(q, grip)
        self.q, self.grip = q, grip
        self.outputs += 1
        result = self.results[self.active]
        if result["first_output_ms"] is None:
            result.update(event="running", first_output_ms=(perf_counter()-self.started)*1000)
        if done:
            self.finish("completed")

