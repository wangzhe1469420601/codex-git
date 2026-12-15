"""One bounded shoulder/elbow/wrist MoveJ from the verified hold."""
from io import StringIO
from time import monotonic, sleep
import sys
import json
from arm2.planning import plan
from arm2.kinematics import from_ticks
from tools.j1_trial import RUN, SerialLink, UNIFIED, require

DELTA = [0,16,-16,-24,12,0]


def guard(s, drive):
    if s["fault"]:
        raise RuntimeError(s.get("reason") or "board_fault")
    require(s["lease"] and not s["fault"] and 11000<s["voltage"]<12600,"health")
    # Check command scope only. Measured tracking errors stay in the log.
    for i,d in enumerate(DELTA):
        x = s["goal"][i]-drive[i]
        require(min(0,d)<=x<=max(0,d),"drive_range")


def trial(w, log, advance=sleep):
    def call(op,**fields):
        t = monotonic()
        s = w.status()["status"] if op=="status" else w.fast(op,**fields)
        row = {k:v for k,v in s.items() if k not in ("session_id","token")}
        log.write(json.dumps(dict(op=op,start=t,end=monotonic(),data=row))+"\n")
        log.flush()
        return s

    def check():
        s = call("status")
        require(s["state"]=="ready" and s["stationary"] and s["feedback_valid"]
                and s["torque_on"] and all(s["torques"]) and not s["lease"]
                and not s["fault_active"] and not s["gripper_contact_pending"]
                and 11000<s["supply_mv"]<12600 and not s["experiment_block"]
                and s["stop_evidence"]["verified"] and s["stop_evidence"]["mask"]==63,
                "hold_unverified")
        return s

    ref = check()
    base = ref["positions"]
    drive = ref["stop_evidence"]["goal"]
    require(max(abs(x-y) for x,y in zip(base,[2065,2068,2038,2054,2572,2510]))<=28,"start_pose")
    for _ in range(3):
        s = check()
        require(s["positions"]==base and s["stop_evidence"]["goal"]==drive,"unstable")
    end = [x+d for x,d in zip(base,DELTA)]
    points = plan(base,"movej",dict(q=from_ticks(end)),drive=drive)
    require(points[-1]["targets"]==end and len(points)<=16,"plan")
    for p in points:
        p["t_ms"] *= 2
    ident = ref["last_trajectory_id"]+1
    w.hello()
    failure = None
    try:
        call("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
        s = call("status")
        require(s["verified_drive"]==drive and s["positions"]==base and s["stationary"]
                and s["lease"] and not s["fault_active"],"takeover")
        started = monotonic()
        s = call("trajectory_begin",trajectory_id=ident,start_ticks=base,speed=40,
                 # Allow one scheduling interval to consume the final point.
                 acceleration=2,duration_ms=points[-1]["t_ms"]+20,start_delay_ms=600)
        guard(s,drive)
        for i in range(0,len(points),8):
            s = call("trajectory_append",trajectory_id=ident,points=points[i:i+8],final=i+8>=len(points))
            guard(s,drive)
        frame = s["frame"]
        changed = monotonic()
        for _ in range(140):
            advance(.015)
            s = call("poll")
            guard(s,drive)
            if s["frame"]!=frame:
                frame,changed = s["frame"],monotonic()
            require(monotonic()-changed<.18 and monotonic()-started<5.5,"timeout")
            if not s["active"]:
                break
        require(s["traj"]=="completed" and s["target"]==end,"incomplete")
    except Exception as exc:
        failure = exc
        print("trial interrupted",repr(exc))
    finally:
        call("stop")
    for _ in range(35):
        advance(.04)
        if w.session_id is None:
            s = call("status")
            s["verified"] = (s["stop_evidence"] or {}).get("verified",False)
        else:
            s = call("poll")
        if s["verified"] and not s["lease"]:
            break
    require(s["verified"] and not s["lease"],"stop_unverified")
    if failure and s.get("state")=="fault":
        call("status")
        raise failure
    for _ in range(4):
        s = check()
    print("verified",base,end,s["positions"])
    if failure:
        raise failure


if __name__=="__main__":
    if sys.argv[1:]==["--prepared-once"]:
        with (RUN/"coordinated-02.jsonl").open("x") as out:
            link = SerialLink("COM3",UNIFIED)
            try:
                link.device.write_timeout=.08
                trial(link.wire,out)
            finally:
                link.close()
    elif len(sys.argv)==1:
        from arm2.native import NativeController
        c = NativeController()
        try:
            def advance(t):
                c.wire.fast("sim",_sim={"step_ms":20,"samples":max(2,round(t/.02))})
            c.wire.fast("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
            c.wire.fast("jog",v=[16,0,0,0])
            advance(.1)
            c.wire.fast("stop")
            advance(.8)
            trial(c.wire,StringIO(),advance)
        finally:
            c.close()
    else:
        raise SystemExit("invalid arguments")
