"""Bounded single-joint motion and measured stationary RGB-D/encoder sampling."""

import argparse
import copy
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
import subprocess
import threading
import time
import urllib.request

import numpy as np

from .board import detect
from .camera import write_json
from .first_motion import redact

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


def build_service(scope, axis=None, target=None):
    source=Path(scope["service_source"])
    if hashlib.sha256(source.read_bytes()).hexdigest()!=scope["service_source_sha256"]:
        raise ValueError("Reviewed control source changed")
    sys.path.insert(0,str(source.parent.parent))
    from control.service import FIRMWARE,UnifiedControlService
    from arm_absolute_client.transport import SerialTransport
    from arm_absolute_client.protocol import ProtocolError
    import serial
    from serial.tools import list_ports
    if FIRMWARE!=scope["firmware"]:raise ValueError("Client firmware binding differs")
    with urllib.request.urlopen(scope["application_status_url"],timeout=5) as f:
        app=json.load(f)["result"]["control"]
    if app.get("connected") is not False or app.get("busy") is not False:
        raise ValueError("Existing application is connected or busy")
    devices=[p for p in list_ports.comports() if p.device==scope["port"] and
             (p.vid,p.pid,p.serial_number)==(0x10C4,0xEA60,scope["usb_serial"])]
    if len(devices)!=1:raise ValueError("Robot USB identity mismatch")

    class RecordedSerial(serial.Serial):
        def read(self,size=1):
            data=super().read(size)
            self.received.extend(data)
            return data
    def factory(**kwargs):
        device=RecordedSerial(**kwargs);device.received=bytearray();return device

    class BoundedTransport(SerialTransport):
        latest=None
        sent=False
        rejected_ack=None
        protocol_observations=None
        def request(self,op,**fields):
            allowed={"hello","status"} if axis is None else {"hello","status","begin","heartbeat","move_axis","release","end"}
            if op not in allowed:raise ValueError("Operation outside approved acquisition")
            if op=="move_axis":
                if self.sent or fields!={"axis":axis,"target":target,"speed":22,"acceleration":1}:
                    raise ValueError("Only one bounded ordinary target may be sent")
                expected,affected=validate_move(self.latest,scope,axis,target)
                self.sent=True
            self._serial.received.clear()
            try:
                value=super().request(op,**fields)
            except ProtocolError as exc:
                try:raw=json.loads(bytes(self._serial.received).strip().split(b"\n")[-1])
                except (ValueError,IndexError):raw={}
                record={"op":op,"error":str(exc),"raw_reply":redact(raw)}
                self.protocol_observations=(self.protocol_observations or [])+[record]
                if not transient_begin_reply(op,exc,raw):raise
                # Do not repair or accept malformed evidence, or resend begin.
                # One fresh status must pass the original strict parser.
                value=super().request("status")
            self.latest=value
            if op=="move_axis":
                b=value["board_compensation"]
                if (b["requested_mask"]!=sum(1<<i for i in affected)
                    or any(b["requested_targets"][i]!=expected[i] or b["command_targets"][i]!=expected[i]
                           or b["applied_offsets"][i]!=0 for i in affected)):
                    self.rejected_ack=redact(value)
                    raise ValueError("Unexpected compensation/drive; close session")
            return value
    return UnifiedControlService(BoundedTransport(scope["port"],timeout=1.2,serial_factory=factory),motion_timeout_s=12)


def move_once(service,scope,axis,target):
    report={"ok":False,"axis":axis,"target":target,"motion_attempts":0}
    try:
        before=service.open();validate_move(before,scope,axis,target)
        if before["lease"]:raise ValueError("Another lease is active")
        service.begin(workspace_clear=True,physical_stop_ready=True)
        current=service.status();expected,affected=validate_move(current,scope,axis,target)
        report["before"]=redact(current);report["motion_attempts"]=1
        motion=service.move_axis(axis,target,speed_ticks_s=22,acceleration_raw=1,maximum_displacement_ticks=scope["max_step_ticks"])
        report["motion"]=redact(motion)
        if motion["status"]!="reached":raise ValueError("Motion did not reach target")
        stopped=service.end();state=stopped["feedback"]
        report["final"]=redact(state);validate_state(state,scope)
        if stopped["status"]!="stopped" or state["lease"]:raise ValueError("Stop/lease verification failed")
        if any(abs(state["positions"][i]-expected[i])>8 for i in affected):raise ValueError("Final target residual exceeds tolerance")
        if any(abs(state["positions"][i]-current["positions"][i])>8 for i in range(6) if i not in affected):raise ValueError("Inactive joint drift")
        report["ok"]=True
    except BaseException as exc:
        report["error"]={"type":type(exc).__name__,"message":str(exc)}
    finally:
        try:service.close()
        except BaseException as exc:
            report["cleanup_error"]={"type":type(exc).__name__,"message":str(exc)};report["ok"]=False
        report.update(events=redact(service.events),port_closed=not service._opened,stop_verified=service._stop_verified,
                      rejected_ack=redact(getattr(service.transport,"rejected_ack",None)),
                      protocol_observations=redact(getattr(service.transport,"protocol_observations",None)))
        report["ok"]=report["ok"] and report["port_closed"] and report["stop_verified"]
    return report


def capture_stationary(service,scope,output,count=3):
    rows=[];errors=[];halt=threading.Event();thread=None
    def observe():
        start=time.monotonic_ns();state=service.status();end=time.monotonic_ns()
        validate_state(state,scope)
        rows.append({"request_start_ns":start,"request_end_ns":end,"state":redact(state)})
    def monitor():
        while not halt.is_set():
            try:observe()
            except BaseException as exc:
                errors.append(f"{type(exc).__name__}: {exc}");halt.set();break
            halt.wait(.05)
    report={"ok":False,"robot_rows":rows,"fk_verified":False}
    try:
        service.open();observe();observe();observe()
        thread=threading.Thread(target=monitor,name="bounded-stationary-capture");thread.start()
        cam=run_camera_process(output/"camera",count=count,serial=scope["camera_serial"])
        halt.set();thread.join(timeout=3)
        if thread.is_alive():raise RuntimeError("Stationary monitor did not stop")
        if errors:raise RuntimeError(errors[0])
        observe();observe()
        ticks=stable_feedback(rows,scope)
        board=json.loads(Path(scope["board_config"]).read_text(encoding="utf-8"))
        detections=[]
        for frame in cam["frames"]:
            with np.load(output/"camera"/frame["file"]) as arrays:
                det=detect(arrays["rgb"],board,cam["color"]["intrinsics"],cam["color"]["distortion"])
            if det["corner_count"]<12 or det["reprojection_error_px"]>1:
                raise ValueError("Insufficient board visibility or reprojection quality")
            detections.append({"frame":frame,**det})
        start,end=rows[0]["request_end_ns"],rows[-1]["request_start_ns"]
        if not start<=cam["stream_started_monotonic_ns"]<=cam["buffer_flush_completed_monotonic_ns"]<=cam["frames"][-1]["host_received_monotonic_ns"]<=end:
            raise ValueError("Camera frames not bracketed by stationary feedback")
        report.update(ok=True,positions_ticks=ticks,stationary_interval_host_monotonic_ns=[start,end],
                      camera=cam,board=board,detections=detections,stationary_verified=True,
                      synchronization_method="same-host stationary window, buffered frames discarded, measured encoders throughout",
                      clock_epoch_mapping_verified=False,recorded_at=datetime.now().astimezone().isoformat())
    except BaseException as exc:
        report["error"]={"type":type(exc).__name__,"message":str(exc)}
    finally:
        halt.set()
        if thread is not None:thread.join(timeout=3)
        try:service.close()
        except BaseException as exc:
            report["cleanup_error"]={"type":type(exc).__name__,"message":str(exc)};report["ok"]=False
        report["port_closed"]=not service._opened
        report["robot_events"]=redact(service.events)
        report["ok"]=report["ok"] and report["port_closed"]
        write_json(output/"stationary-sample.json",report)
    return report


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scope",default="config/acquisition-scope-20261212.json")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--axis",choices=list(AXES))
    parser.add_argument("--target",type=int)
    parser.add_argument("--execute",action="store_true")
    args=parser.parse_args(argv)
    scope=json.loads(Path(args.scope).read_text(encoding="utf-8"))
    if (args.axis is None)!=(args.target is None):parser.error("axis and target must be supplied together")
    if args.axis and not args.execute:parser.error("Movement requires explicit --execute")
    if args.axis and scope.get("user_authorized") is not True:parser.error("Sampling scope is not authorized")
    args.output.mkdir(parents=True,exist_ok=False)
    if args.axis:
        motion=move_once(build_service(scope,args.axis,args.target),scope,args.axis,args.target)
        write_json(args.output/"motion.json",motion)
        print(json.dumps({"motion_ok":motion["ok"],"error":motion.get("error"),"cleanup_error":motion.get("cleanup_error"),"final_positions":motion.get("final",{}).get("positions")}),flush=True)
        if not motion["ok"]:return 1
    sample=capture_stationary(build_service(scope),scope,args.output)
    print(json.dumps({"capture_ok":sample["ok"],"error":sample.get("error"),"positions":sample.get("positions_ticks"),
                      "corner_counts":[d["corner_count"] for d in sample.get("detections",[])],"port_closed":sample["port_closed"]}),flush=True)
    return 0 if sample["ok"] else 1


if __name__=="__main__":raise SystemExit(main())
