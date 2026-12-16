"""One bounded direction observation from a verified stop, no return motion."""
import json
import sys
from time import monotonic, sleep
from tools.j1_trial import require, RUN, SerialLink, UNIFIED

SIGNS = {"J2":[0,1,-1,0,0,0], "J3":[0,0,0,-1,0,0], "J4":[0,0,0,0,1,0]}


def trial(w, axis, log, advance=sleep, *, short_shoulder=False):
    if short_shoulder:
        require(axis == "J2" and SIGNS[axis][1] == 1, "positive_shoulder_only")
    signs = SIGNS[axis]
    velocity = [16*signs[i] for i in (0,1,3,4)]

    def call(op, **fields):
        t = monotonic()
        s = w.status()["status"] if op=="status" else w.fast(op, **fields)
        clean = {k:v for k,v in s.items() if k not in ("session_id","token")}
        log.write(json.dumps(dict(op=op,start=t,end=monotonic(),data=clean))+"\n")
        log.flush()
        return s

    def stable():
        s = call("status")
        stop = s["stop_evidence"]
        require(s["state"]=="ready" and s["stationary"] and s["feedback_valid"]
                and s["torque_on"] and all(s["torques"]) and not s["lease"]
                and not s["fault_active"] and not s["gripper_contact_pending"]
                and 11000<s["supply_mv"]<12600 and not s["experiment_block"]
                and stop and stop["verified"] and stop["mask"]==63
                and max(abs(a-b) for a,b in zip(s["positions"],stop["positions"]))<=2,
                "unverified_hold")
        return s

    start = stable()
    base = start["positions"]
    drive = start["stop_evidence"]["goal"]
    require(max(abs(a-b) for a,b in zip(base,[2066,2067,2038,2067,2559,2510]))<=40,
            "unexpected_start")
    for _ in range(3):
        require(max(abs(a-b) for a,b in zip(base,stable()["positions"]))<=2,"unstable")
    w.hello()
    failure = None
    try:
        for i in range(5):
            s = call("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,
                     full_range=True) if i==0 else call("poll")
            require(s["lease"] and s["state"]=="manual" and not s["fault"] and not s["active"]
                    and max(abs(x-y) for x,y in zip(base,s["p"]))<=2,"takeover")
            advance(.04)
        started = changed = monotonic()
        frame = s["frame"]
        for _ in range(8 if short_shoulder else 30):
            now = monotonic()
            if now-started >= (.48 if short_shoulder else 1.78):
                break
            s = call("jog",v=velocity)
            if frame != s["frame"]:
                frame,changed = s["frame"],monotonic()
            require(s["active"] and s["lease"] and not s["fault"] and 11000<s["voltage"]<12600
                    and monotonic()-changed<.12 and monotonic()-now<.10,"feedback_guard")
            progress = []
            for i,sign in enumerate(signs):
                delta, change = s["p"][i]-base[i], s["goal"][i]-drive[i]
                if sign:
                    require(-2<=sign*delta<=32 and 0<=sign*change<=30,"axis_guard")
                    progress.append(sign*delta)
                else:
                    require(abs(delta)<=3 and change==0,"inactive_axis")
            require(max(progress)-min(progress)<=5,"pair_drift")
            if min(progress)>=12:
                break
            advance(max(0,.06-(monotonic()-now)))
    except Exception as exc:
        failure = exc
    finally:
        call("stop")
    for _ in range(30):
        advance(.04)
        s = call("poll")
        if s["verified"] and not s["lease"]:
            break
    require(s["verified"] and not s["lease"] and not s["fault"],"stop_unverified")
    for _ in range(10 if short_shoulder else 4):
        s = stable()
    print(axis,base,s["positions"],s["stop_evidence"]["verified"])
    if failure:
        raise failure


if __name__=="__main__":
    if len(sys.argv)==3 and sys.argv[1]=="--prepared" and sys.argv[2] in SIGNS:
        axis = sys.argv[2]
        with (RUN/("direction-"+axis+".jsonl")).open("x") as out:
            link = SerialLink("COM3",UNIFIED)
            try:
                link.device.write_timeout=.08
                trial(link.wire,axis,out)
            finally:
                link.close()
    elif len(sys.argv)==1:
        from arm2.native import NativeController
        from io import StringIO
        c = NativeController()
        try:
            def advance(t):
                c.wire.fast("sim",_sim={"step_ms":20,"samples":max(1,round(t/.02))})
            c.wire.fast("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
            c.wire.fast("jog",v=[16,0,0,0])
            advance(.10)
            c.wire.fast("stop")
            advance(.8)
            for axis in SIGNS:
                trial(c.wire,axis,StringIO(),advance)
        finally:
            c.close()
    else:
        raise SystemExit("invalid args")
