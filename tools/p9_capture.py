"""Single power-return observation, without acquisition or motion commands."""
import json
from time import monotonic, sleep, time
from tools.p9 import RUN, UNIFIED, SerialLink, inspect_status, usb


def settled(s):
    h = s.get("home_feedback") or {}
    record = s.get("last_auto_home") or {}
    return (s["state"]=="ready" and s["stationary"] and s["feedback_valid"]
            and s["torque_on"] and all(s["torques"]) and len(s["torques"])==6
            and not s["gripper_contact_pending"] and s["speeds"]==[0]*6
            and s["moving"]==[False]*6 and s["startup_attempts"]==s["target_writes"]==1
            and s["hold_writes"]==s["fault_event_id"]==0
            and not s["lease"] and not s["fault_active"]
            and h.get("startup") and h.get("outcome")=="home_observed"
            and h.get("trim_count")==0 and record.get("frame",0)>0
            and record["error_ticks"]==[v-t for v,t in zip(record["positions"],s["home"])])


def capture():
    start = monotonic()
    powered = None
    ready = 0
    prior = None
    with (RUN/"home.jsonl").open("x",encoding="utf8") as out:
        link = SerialLink("COM3",UNIFIED)
        try:
            while monotonic()-start<900:
                s = link.wire.status()["status"]
                inspect_status(s)
                s.pop("session_id",None)
                out.write(json.dumps(dict(at=time(),status=s))+"\n")
                out.flush()
                if prior != s["state"]:
                    print(s["state"],s["supply_mv"],s["startup_attempts"],s["reason"],flush=True)
                    prior = s["state"]
                if s["fault_active"] or s["lease"] or s["startup_attempts"]>1 or s["target_writes"]>1:
                    raise RuntimeError("abnormal_state")
                if s["powered"] or s["startup_attempts"]:
                    if powered is None:
                        powered = monotonic()
                if powered is None:
                    usb(s,UNIFIED)
                elif not s["powered"] or monotonic()-powered>45:
                    raise RuntimeError("power_lost_or_timeout")
                ready = ready+1 if settled(s) else 0
                if ready==6:
                    print("settled",s["positions"],s["last_auto_home"])
                    return
                sleep(.1 if powered else .35)
            raise TimeoutError("no_power")
        finally:
            link.close()


if __name__=="__main__":
    capture()
