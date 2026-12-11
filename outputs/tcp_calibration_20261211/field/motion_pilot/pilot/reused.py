"""Verbatim selected functions from user-owned handeye/acquisition.py; see SOURCES.json."""
import json
import subprocess
import sys
import numpy as np
AXES = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4}
IDS = [11, 12, 13, 14, 15, 1]

def validate_state(state, scope, *, quiet=True):
    if state.get("firmware") != scope["firmware"] or state.get("ids") != IDS:
        raise ValueError("Robot identity changed")
    if (state.get("fault_active") is not False or state.get("powered") is not True
            or state.get("feedback_valid") is not True or state.get("feedback_age_ms",9999) > 250
            or not all(state.get("torques",[])) or len(state.get("torques",[])) != 6
            or not 9500 <= state.get("supply_mv",0) <= 12600):
        raise ValueError("Robot feedback is unhealthy")
    if quiet and (state.get("stationary") is not True or any(state["moving"]) or any(abs(v)>3 for v in state["speeds"])):
        raise ValueError("Robot is not stationary")
    positions = state["positions"]
    if len(positions) != 6 or any(not lo <= p <= hi for p,(lo,hi) in zip(positions,scope["absolute_bounds_ticks"])):
        raise ValueError("Position outside approved sampling envelope")
    if len(state.get("samples",[])) != 6 or any(s.get("id")!=i or s.get("valid") is not True or s.get("error")!=0 for s,i in zip(state["samples"],IDS)):
        raise ValueError("Invalid individual servo feedback")


def validate_move(state, scope, axis, target):
    validate_state(state, scope)
    if axis not in AXES or type(target) is not int:
        raise ValueError("Only a named pose joint and integer target are allowed")
    predicted = list(state["positions"])
    predicted[AXES[axis]] = target
    affected = [1,2] if axis == "shoulder" else [AXES[axis]]
    if axis == "shoulder":
        predicted[2] = 4096-target
    for i in affected:
        lo,hi = scope["absolute_bounds_ticks"][i]
        if not lo <= predicted[i] <= hi or abs(predicted[i]-state["positions"][i]) > scope["max_step_ticks"]:
            raise ValueError("Target exceeds approved range or single-step displacement")
        if not state["limits"][i][0] <= predicted[i] <= state["limits"][i][1]:
            raise ValueError("Target exceeds device limits")
    return predicted, affected


def stable_feedback(rows, scope, max_drift=2):
    if len(rows) < 4:
        raise ValueError("Need at least four stationary feedback records")
    for row in rows:
        validate_state(row["state"],scope)
        if row["state"]["lease"]:
            raise ValueError("Stationary capture must not own a motion lease")
    positions=np.array([r["state"]["positions"] for r in rows])
    if np.any(np.ptp(positions,axis=0)>max_drift):
        raise ValueError("Encoder drift during camera capture")
    counters=[tuple(r["state"][k] for k in ("target_writes","hold_writes","startup_attempts")) for r in rows]
    if len(set(counters)) != 1:
        raise ValueError("Robot writes occurred during stationary capture")
    stamps=np.array([[s["at_ms"] for s in r["state"]["samples"]] for r in rows],dtype=np.int64)
    if np.any((np.diff(stamps,axis=0) % 2**32)==0):
        raise ValueError("Repeated servo samples do not prove fresh feedback")
    if max(r["request_end_ns"]-r["request_start_ns"] for r in rows)>2_000_000_000:
        raise ValueError("Unbounded robot observation latency")
    return np.median(positions,axis=0).tolist()


def transient_begin_reply(op, error, raw):
    """Identify dev12's unverified stopping ACK, never treat it as a valid pose."""
    if op!="begin" or str(error)!="Stop residual disagrees with captured reference":return False
    state=raw.get("status",{})
    evidence=state.get("stop_evidence",{})
    return (raw.get("ok") is True and state.get("firmware")=="2.0.0-rc.9-dev.12"
            and state.get("state")=="stopping" and state.get("fault_active") is False
            and evidence.get("active") is True and evidence.get("verified") is False
            and evidence.get("stable_frames")==0)


def run_camera_process(output, count, serial):
    """Isolate native SDK startup from the serial observer's Python GIL."""
    command=[sys.executable,"-B","-X","utf8","-m","handeye","camera",str(output),"--frames",str(count),"--serial",serial]
    with (output.parent/"camera-process.log").open("w",encoding="utf-8") as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=45,check=False)
    if result.returncode:
        raise RuntimeError(f"Camera subprocess failed with exit {result.returncode}; see camera-process.log")
    cam=json.loads((output/"camera.json").read_text(encoding="utf-8"))
    if cam.get("status")!="stream_verified" or cam.get("frame_count")!=count:
        raise RuntimeError("Camera subprocess returned incomplete evidence")
    return cam
