"""Single B +X 100 mm after startup. Default is the native simulator."""
import json
import sys
from io import StringIO
from time import monotonic, sleep
from arm2.kinematics import fk, from_ticks
from arm2.planning import plan
from tools.j1_trial import RUN, SerialLink, UNIFIED, require
from tools.temperature_review import RECHECKS, TemperatureReview


def check_shoulder_temperature(status):
    """P6 observation threshold for complete frames, not a servo rating."""
    for i in (1, 2):
        sample = status["samples"][i]
        require(sample["id"] == 11+i and sample["valid"]
                and 0 < sample["raw"][7] < 65, "shoulder_temperature")


def trial(w, out, advance=sleep, *, increment=None):
    review = TemperatureReview()

    def call(op, *, recheck=False, **fields):
        start = monotonic()
        s = w.status()["status"] if op=="status" else w.fast(op,**fields)
        clean = {k:v for k,v in s.items() if k not in ("session_id","token")}
        if increment is not None and op == "status":
            if recheck:
                clean["temperature_review"] = review.recheck(s)
            else:
                review.observe(s)
        out.write(json.dumps(dict(op=op,start=start,end=monotonic(),data=clean))+"\n")
        out.flush()
        return clean if recheck else s

    def pause_if_triggered():
        if review.trigger is None:
            return
        for _ in range(RECHECKS):
            advance(.2)
            report = call("status", recheck=True)["temperature_review"]
            if report["result"] != "sampling":
                break
        raise RuntimeError("shoulder_temperature: " + report["result"])

    for i in range(3):
        s = call("status")
        pause_if_triggered()
        require(s["state"]=="ready" and not s["fault_active"] and not s["lease"]
                and s["feedback_valid"] and s["stationary"] and s["torque_on"]
                and all(s["torques"]) and not s["gripper_contact_pending"]
                and not s["experiment_block"] and 11000<s["supply_mv"]<12600
                and ((s["home_feedback"] or {}).get("outcome")=="home_observed"
                     if increment is None else (s["last_auto_home"] or {}).get("frame",0)>0),
                "preflight")
        if increment is not None:
            stop = s["stop_evidence"]
            require(stop and stop["verified"] and stop["mask"]==63,"unverified_hold")
            current = stop["goal"]
        else:
            current = s["board_compensation"]["command_targets"]
        if not i:
            base = s["positions"]
            drive = current
        require(s["positions"]==base and current==drive,"unstable")
    ident = s["last_trajectory_id"]+1
    if increment is None:
        require(max(abs(a-b) for a,b in zip(base,s["last_auto_home"]["positions"]))<=4,"home_changed")
        goal = fk(from_ticks(base))
        goal[0] += 100
        pts = plan(base,"movel",dict(pose=goal),drive=drive)
    else:
        goal = increment(base,drive)
        pts = plan(base,"movej",dict(q=from_ticks(goal)),drive=drive)
        require(pts[-1]["targets"]==goal,"endpoint")
    last = pts[-1]
    require(0<last["t_ms"]<30000 and all(p["targets"][5]==base[5] for p in pts),"plan")
    print("planned",base,goal,last,flush=True)
    w.hello()
    failure = None
    try:
        call("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
        s = call("status")
        require(review.trigger is None, "shoulder_temperature")
        require(s["lease"] and not s["fault_active"] and s["stationary"]
                and s["positions"]==base and s["verified_drive"]==drive,"takeover")
        start = changed = monotonic()
        s = call("trajectory_begin",trajectory_id=ident,start_ticks=base,speed=40,
                 acceleration=2,duration_ms=last["t_ms"]+200,start_delay_ms=1000)
        if increment is not None:
            require(s["p"]==s["target"]==base and s["goal"]==drive,"anchor_changed")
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
        terminal_drive = s["goal"]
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
    stable_since = None
    previous = None
    for _ in range(24 if increment is not None else 3):
        s = call("status")
        require(not s["lease"] and s["feedback_valid"] and s["stop_evidence"]
                and s["stop_evidence"]["verified"] and s["stop_evidence"]["mask"]==63,"stop_unverified")
        if increment is None:
            require(s["stationary"],"stop_unverified")
            continue
        require(s["state"]=="ready" and not s["fault_active"],"not_ready")
        if not s["stationary"] or previous != s["positions"]:
            stable_since = None
        previous = s["positions"]
        if s["stationary"]:
            sample = s["samples"][0]
            now = sample["at_ms"] if isinstance(sample,dict) else sample[3]
            if stable_since is None:
                stable_since = now
            if now-stable_since >= 3000:
                break
    else:
        require(increment is None,"stationary_timeout")
    print("stopped",s["state"],s["reason"],s["positions"],fk(from_ticks(s["positions"])))
    try:
        pause_if_triggered()
    except Exception as diagnostic:
        if failure and str(failure) != "shoulder_temperature":
            raise failure from diagnostic
        raise
    if failure:
        raise failure
    if increment is not None:
        requested = [y-x for y,x in zip(goal,base)]
        observed = [y-x for y,x in zip(terminal_drive,drive)]
        actual = [y-x for y,x in zip(s["positions"],base)]
        print("requested", requested, "hold_delta", observed, "actual", actual)
        require(all(0 <= u <= d if d>=0 else d <= u <= 0
                    for d,u in zip(requested,observed)), "outside_command_scope")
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
