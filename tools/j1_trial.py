"""One short J1 jog, no retries. Only for the prepared P9 pose."""
import json
import sys
from time import monotonic, sleep
from tools.p9_capture import RUN, SerialLink, UNIFIED, settled


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def trial(w, log, advance=sleep, *, longer=False, direction=1):
    require(direction in (-1,1) and (longer or direction==1),"direction")
    def sample(op, **fields):
        t = monotonic()
        s = w.status()["status"] if op=="status" else w.fast(op,**fields)
        row = {k:v for k,v in s.items() if k not in ("session_id","token")}
        log.write(json.dumps(dict(op=op,start=t,end=monotonic(),data=row))+"\n")
        log.flush()
        return s

    for i in range(4):
        status = sample("status")
        if longer:
            stop = status["stop_evidence"]
            require(status["state"]=="ready" and status["stationary"] and status["feedback_valid"]
                    and status["torque_on"] and all(status["torques"]) and not status["lease"]
                    and not status["fault_active"] and not status["gripper_contact_pending"]
                    and stop and stop["verified"] and stop["mask"]==63
                    and max(abs(x-y) for x,y in zip(status["positions"],stop["positions"]))<=2,
                    "unverified_hold")
        else:
            require(settled(status),"not_ready")
        require(11000<status["supply_mv"]<12600,"voltage")
        if not i:
            base = status["positions"]
            goal = status["board_compensation"]["command_targets"]
            drive = stop["goal"] if longer else goal
        require(max(abs(x-y) for x,y in zip(base,status["positions"]))<=2,"unstable")
    w.hello()
    try:
        for i in range(6):
            s = sample("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,
                       full_range=True) if i==0 else sample("poll")
            require(s["lease"] and s["state"]=="manual" and not s["fault"] and not s["active"]
                    and s["goal"]==goal and max(abs(x-y) for x,y in zip(base,s["p"]))<=2,"takeover")
            advance(.06)
        started = monotonic()
        frame = s["frame"]
        changed = started
        for _ in range(30 if longer else 16):
            now = monotonic()
            if now-started >= (1.78 if longer else .95):
                break
            s = sample("jog",v=[16*direction,0,0,0])
            if s["frame"]!=frame:
                frame,changed = s["frame"],monotonic()
            require(s["active"] and s["lease"] and not s["fault"] and 11000<s["voltage"]<12600
                    and s["goal"][1:]==drive[1:] and 0<=direction*(s["goal"][0]-drive[0])<=(30 if longer else 17)
                    and -3<=direction*(s["p"][0]-base[0])<=(36 if longer else 25) and monotonic()-changed<.12
                    and max(abs(x-y) for x,y in zip(s["p"][1:],base[1:]))<=3,"jog_guard")
            require(monotonic()-now<.10,"late_response")
            advance(max(0,.06-(monotonic()-now)))
    finally:
        sample("stop")
    for _ in range(30):
        advance(.04)
        s = sample("poll")
        if s["verified"] and not s["lease"]:
            break
    require(s["verified"] and not s["lease"] and not s["fault"],"stop_unverified")
    for _ in range(4):
        s = sample("status")
        require(s["state"]=="ready" and s["stationary"] and not s["lease"]
                and not s["fault_active"] and s["stop_evidence"]["verified"],"post_stop")
    print("Stopped",base,s["positions"])


if __name__=="__main__":
    if sys.argv[1:] in (["--prepared-j1-once"],["--prepared-j1-longer"]):
        longer = sys.argv[1]=="--prepared-j1-longer"
        with (RUN/("j1-longer.jsonl" if longer else "j1-once.jsonl")).open("x") as f:
            link = SerialLink("COM3",UNIFIED)
            try:
                link.device.write_timeout=.08
                trial(link.wire,f,longer=longer)
            finally:
                link.close()
    elif not sys.argv[1:]:
        from io import StringIO
        from arm2.native import NativeController
        c = NativeController()
        try:
            def advance(t):
                c.wire.fast("sim",_sim={"step_ms":20,"samples":max(1,round(t/.02))})
            trial(c.wire,StringIO(),advance)
            trial(c.wire,StringIO(),advance,longer=True)
        finally:
            c.close()
    else:
        raise SystemExit("invalid args")
