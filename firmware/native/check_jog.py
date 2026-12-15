"""Offline only. Drive protocol_cli with synthetic board time."""
import json
import subprocess
import sys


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

        if stop in ("resume", "stall", "change"):
            # Six ticks of feedback on a 32-tick move must pause both axes.
            v = [10, 0, -40, 0]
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
                last = 2039 if stop == "resume" else 2041
                final = call("sim", fast=True, _sim=dict(step_ms=20, positions=[2047,2047,2049,last]))
                if stop == "stall":
                    assert final["reason"] == "stalled", final
                else:
                    assert final["goal"][3] == 2014 and final["writes"] == snap["writes"]+1, final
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
    for case in ("resume","stall","change"):
        check(case)
    print("Jog checks passed")
