"""Single B +X 100 mm after startup. Default is the native simulator."""
import json
import sys
from io import StringIO
from time import monotonic, sleep
from arm2.kinematics import fk, from_ticks
from arm2.planning import plan
from tools.j1_trial import RUN, SerialLink, UNIFIED, require


def trial(w, out, advance=sleep):
    def call(op, **fields):
        start = monotonic()
        s = w.status()["status"] if op=="status" else w.fast(op,**fields)
        clean = {k:v for k,v in s.items() if k not in ("session_id","token")}
        out.write(json.dumps(dict(op=op,start=start,end=monotonic(),data=clean))+"\n")
        out.flush()
        return s

    for i in range(3):
        s = call("status")
        require(s["state"]=="ready" and not s["fault_active"] and not s["lease"]
                and s["feedback_valid"] and s["stationary"] and s["torque_on"]
                and all(s["torques"]) and not s["gripper_contact_pending"]
                and not s["experiment_block"] and 11000<s["supply_mv"]<12600
                and s["home_feedback"]["outcome"]=="home_observed","preflight")
        if not i:
            base = s["positions"]
            drive = s["board_compensation"]["command_targets"]
        require(s["positions"]==base and s["board_compensation"]["command_targets"]==drive,"unstable")
    require(max(abs(a-b) for a,b in zip(base,s["last_auto_home"]["positions"]))<=4,"home_changed")
    ident = s["last_trajectory_id"]+1
    goal = fk(from_ticks(base))
    goal[0] += 100
    pts = plan(base,"movel",dict(pose=goal),drive=drive)
    last = pts[-1]
    require(0<last["t_ms"]<30000 and all(p["targets"][5]==base[5] for p in pts),"plan")
    print("planned",base,goal,last,flush=True)
    w.hello()
    failure = None
    try:
        call("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
        s = call("status")
        require(s["lease"] and not s["fault_active"] and s["stationary"]
                and s["positions"]==base and s["verified_drive"]==drive,"takeover")
        start = changed = monotonic()
        s = call("trajectory_begin",trajectory_id=ident,start_ticks=base,speed=40,
                 acceleration=2,duration_ms=last["t_ms"]+200,start_delay_ms=1000)
        frame = s["frame"]
        sent = 0
        while True:
            require(not s["fault"] and s["lease"] and s["id"]==ident
                    and 11000<s["voltage"]<12600,s["reason"] or "health")
            if not s["active"]:
                break
            if frame!=s["frame"]:
                frame,changed = s["frame"],monotonic()
            require(monotonic()-changed<.45 and monotonic()-start<last["t_ms"]/1000+10,"timeout")
            if sent<len(pts) and s["count"]<=24:
                batch = pts[sent:sent+8]
                s = call("trajectory_append",trajectory_id=ident,points=batch,
                         final=sent+len(batch)==len(pts))
                sent += len(batch)
                require(not s["fault"] and s["lease"],s["reason"] or "append_failed")
            advance(.015)
            s = call("poll")
        require(sent==len(pts) and s["traj"]=="completed" and s["target"]==last["targets"],"incomplete")
    except Exception as exc:
        failure = exc
        print("interrupted",repr(exc))
    finally:
        call("stop")
    for _ in range(35):
        advance(.04)
        if w.session_id is None:
            s = call("status")
            if not s["lease"] and (s["stop_evidence"] or {}).get("verified"):
                break
        else:
            s = call("poll")
            if not s["lease"] and s["verified"]:
                break
    for _ in range(3):
        s = call("status")
        require(s["stationary"] and not s["lease"] and s["stop_evidence"]["verified"],"stop_unverified")
    print("stopped",s["state"],s["reason"],s["positions"],fk(from_ticks(s["positions"])))
    if failure:
        raise failure
    require(s["state"]=="ready" and not s["fault_active"],"not_ready")


if __name__=="__main__":
    if sys.argv[1:]==["--prepared-once"]:
        with (RUN/"forward-100-01.jsonl").open("x") as out:
            link = SerialLink("COM3",UNIFIED)
            try:
                link.device.write_timeout=.15
                trial(link.wire,out)
            finally:
                link.close()
    elif len(sys.argv)==1:
        from arm2.native import NativeController
        c = NativeController()
        try:
            trial(c.wire,StringIO(),lambda _:c.wire.fast("sim",_sim={"step_ms":17,"samples":4}))
        finally:
            c.close()
    else:
        raise SystemExit("invalid args")
