"""Offline only. Drive protocol_cli with synthetic board time."""
import json
import subprocess
import sys
from collections import Counter


def check(stop):
    with subprocess.Popen([sys.argv[1]], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as proc:
        seq = 0
        session = ""

        def call(op, **args):
            nonlocal seq
            seq += 1
            print(json.dumps(dict(seq=seq, op=op, session_id=session, **args)),
                  file=proc.stdin, flush=True)
            reply = json.loads(proc.stdout.readline())
            assert reply["ok"], reply.get("error")
            return reply.get("status", reply)

        hello = call("hello")
        assert hello["state"] == "ready"
        session = hello["session_id"]
        call("begin", confirm=True, workspace_clear=True,
             physical_stop_ready=True, full_range=True)

        if stop in ("single", "reverse", "paired", "multi", "delayed"):
            # Use a 1 ms loop so writes between the normal 20 ms ramp
            # updates can be observed. Refresh the host command every 60 ms.
            start = call("poll", fast=True)
            goal, writes = start["goal"], start["writes"]
            events = []
            v = {"paired": [0, -23, 0, 0], "multi": [23, 0, -17, 0],
                 "delayed": [40, 0, 0, 0]}.get(stop, [23, 0, 0, 0])
            for ms in range(1, 2001):
                if stop == "reverse" and ms == 1001:
                    v = [-23, 0, 0, 0]
                if (ms - 1) % 60 == 0 or ms == 1001:
                    call("jog", v=v)
                snap = call("sim", fast=True, _sim=dict(step_ms=1))
                assert not snap["fault"], snap
                new = snap["goal"]
                assert new[1] + new[2] == 4096, new
                if new != goal:
                    assert snap["writes"] == writes + 1
                    assert max(abs(x-y) for x, y in zip(new, goal)) == 1
                    events.append(ms)
                    goal, writes = new, snap["writes"]
                else:
                    assert snap["writes"] == writes
                if ms % 20 == 0 and stop != "reverse":
                    # Compare every 20 ms boundary against the old discrete
                    # acceleration and fractional integration law.
                    for index, speed in zip((0,1,3,4), v):
                        delta = sum(min(abs(speed), 10*k) for k in range(1, ms//20+1)) // 50
                        assert goal[index] - start["goal"][index] == (delta if speed >= 0 else -delta)
            intervals = Counter(b - a for a, b in zip(events, events[1:]))
            print(stop, len(events), sorted(intervals.items()))
            assert min(intervals) >= 20
            if stop in ("single", "paired"):
                # The first target is still on the acceleration boundary.
                assert events[:2] == [60, 101], events
                assert intervals == {41: 1, 43: 22, 44: 21}, intervals
            elif stop == "multi":
                assert intervals == {20: 28, 40: 28, 60: 4}, intervals
            elif stop == "reverse":
                assert goal[0] - start["goal"][0] == 1, goal
                assert len(events) == 43
                assert intervals == {41: 2, 43: 20, 44: 19, 140: 1}, intervals
            elif stop == "delayed":
                assert set(intervals) == {20, 25}, intervals
                call("jog", v=v)
                gap = call("sim", fast=True, _sim=dict(step_ms=100))
                # A single delayed update integrates at most 40 ms.
                assert gap["goal"][0] - goal[0] == 2
                after = call("sim", fast=True, _sim=dict(step_ms=1, samples=19))
                assert after["writes"] == gap["writes"]
            call("release", fast=True)
            proc.stdin.close()
            return

        if stop in ("resume", "stall", "change", "single_resume"):
            # Six ticks of feedback on a 32-tick move must pause both axes.
            v = [0 if stop == "single_resume" else 10, 0, -40, 0]
            for i in range(60):
                if i % 4 == 0:
                    call("jog", v=v)
                snap = call("sim", fast=True, _sim=dict(
                    step_ms=20, track_goals=False, positions=[2047,2047,2049,2047-min(6,i//3)]))
                assert not snap["fault"], snap
                if call("status")["trajectory"].get("response_wait", {}).get("active"):
                    break
            else:
                raise AssertionError("no partial response wait")
            assert snap["goal"][3] == 2015, snap
            if stop == "change":
                try:
                    call("jog", v=[10,0,0,0])
                except AssertionError as exc:
                    assert str(exc) == "jog_changed_during_wait", exc
                else:
                    raise AssertionError("changed direction was accepted")
                assert call("status")["state"] == "stopping"
            else:
                for _ in range(7):
                    call("jog", v=v)
                    frozen = call("sim", fast=True, _sim=dict(samples=2, step_ms=20))
                    assert frozen["writes"] == snap["writes"] and frozen["goal"] == snap["goal"]
                last = 2041 if stop == "stall" else 2039
                final = call("sim", fast=True, _sim=dict(step_ms=20, positions=[2047,2047,2049,last]))
                if stop == "stall":
                    assert final["reason"] == "stalled", final
                else:
                    assert final["goal"][3] == 2014 and final["writes"] == snap["writes"]+1, final
                    # The 300 ms frozen interval cannot feed the next step.
                    after = call("sim", fast=True, _sim=dict(samples=19, step_ms=1))
                    assert after["writes"] == final["writes"] and not after["fault"]
            proc.stdin.close()
            return

        def advance(n):
            return call("sim", _sim=dict(samples=n, step_ms=20))

        def wait_idle():
            for _ in range(15):
                advance(5)
                snap = call("poll")
                if not snap["active"]:
                    assert snap["state"] == "manual" and snap["lease"], snap
                    assert not snap["fault"]
                    return snap
            raise AssertionError("still moving")

        assert call("grip", tick=2480, fast=True)["active"]
        assert wait_idle()["p"][5] == 2480
        assert call("home", fast=True)["active"]
        assert wait_idle()["p"][5] == 2514
        assert advance(4)["state"] == "manual"
        assert len(call("jog", v=[40, 40, 20, 0])["p"]) == 6
        first = advance(5)["board_compensation"]["requested_targets"]
        assert first == [2049, 2049, 2047, 2048, 2559, 2514], first
        call("jog", v=[0, 40, 10, 0])
        second = advance(5)["board_compensation"]["requested_targets"]
        assert second == [2050, 2053, 2043, 2049, 2559, 2514], second
        if stop:
            assert call("stop")["state"] == "stopping"
            assert advance(15)["stop_evidence"]["verified"]
            snap = call("poll")
            assert snap["verified"] and snap["state"] == "ready"
            session = call("hello")["session_id"]
            assert call("begin", confirm=True, workspace_clear=True, fast=True,
                        physical_stop_ready=True, full_range=True)["lease"]
            base = snap["p"][0]
            trace = []
            baseline = call("poll", fast=True)["writes"]
            for i in range(50):
                if i % 4 == 0:
                    call("jog", v=[40,0,0,0])
                update = call("sim", fast=True, _sim=dict(step_ms=20))
                assert update["frame"] == snap["frame"] + i + 1
                trace.append(update["goal"][0] - base)
                assert update["writes"] - baseline == trace[-1]
            expected = [sum(min(40,10*k) for k in range(1,i+2))//50 for i in range(50)]
            assert trace == expected, trace
            assert call("stop", fast=True)["state"] == "stopping"
        else:
            assert advance(3)["reason"] == "jog_timeout"
        proc.stdin.close()
        assert proc.wait(timeout=3) == 0


if __name__ == "__main__":
    check(False)
    check(True)
    for case in ("resume","stall","change","single_resume","single","paired","multi","reverse","delayed"):
        check(case)
    print("Jog checks passed")
