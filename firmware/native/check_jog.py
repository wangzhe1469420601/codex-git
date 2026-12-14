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

        def advance(n):
            return call("sim", _sim=dict(samples=n, step_ms=20))

        assert len(call("jog", v=[40, 40, 20, 0])["p"]) == 6
        first = advance(5)["board_compensation"]["requested_targets"]
        assert first == [2051, 2051, 2045, 2049, 2559, 2514]
        call("jog", v=[0, 40, 10, 0])
        second = advance(5)["board_compensation"]["requested_targets"]
        assert second == [2051, 2055, 2041, 2050, 2559, 2514]
        if stop:
            assert call("stop")["state"] == "stopping"
            assert advance(15)["stop_evidence"]["verified"]
        else:
            assert advance(3)["reason"] == "jog_timeout"
        proc.stdin.close()
        assert proc.wait(timeout=3) == 0


if __name__ == "__main__":
    check(False)
    check(True)
    print("Jog checks passed")
