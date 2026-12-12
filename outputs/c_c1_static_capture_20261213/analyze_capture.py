"""Read saved RGB-D files only; never imports camera SDK or robot transport."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np


def analyze(root):
    camera = json.loads((root/"camera.json").read_text(encoding="utf8"))
    rows = []
    stamps = []
    for i, frame in enumerate(camera["frames"]):
        path = root/frame["file"]
        if hashlib.sha256(path.read_bytes()).hexdigest() != frame["sha256"]:
            raise ValueError("Frame hash mismatch: "+path.name)
        with np.load(path) as arrays:
            rgb, depth, raw = [arrays[k] for k in ("rgb", "depth_raw", "unaligned_depth_raw")]
            if rgb.shape != (720,1280,3) or depth.shape != (720,1280) or raw.shape != (800,1280):
                raise ValueError("Unexpected frame shapes")
            if rgb.dtype != np.uint8 or depth.dtype != np.uint16 or raw.dtype != np.uint16:
                raise ValueError("Unexpected frame types")
            valid = (depth > 0) & (depth < 65535)
            z = depth[valid]*camera["depth_scale_m_per_raw_unit"]
            rows.append(dict(frame=i, file=path.name, sha256_verified=True,
                             rgb_std=float(rgb.std()), valid_depth_fraction=float(valid.mean()),
                             raw_depth_valid_fraction=float(((raw>0)&(raw<65535)).mean()),
                             saturated_depth_fraction=float((depth==65535).mean()),
                             depth_p05_m=float(np.percentile(z,5)),
                             depth_p50_m=float(np.median(z)), depth_p95_m=float(np.percentile(z,95)),
                             rgb_depth_skew_ms=frame["rgb_depth_skew_us"]/1000,
                             host_received_monotonic_ns=frame["host_received_monotonic_ns"]))
        stamps.append(frame["camera_timestamps_us"])
    stamps = np.array(stamps,dtype=np.int64)
    received = np.array([r["host_received_monotonic_ns"] for r in rows],dtype=np.int64)
    flush = np.array(camera["discarded_camera_timestamps_us"], dtype=np.int64)
    alignment = (camera["aligned_to"] == "color"
                 and camera["color"]["intrinsics"] == camera["aligned_depth"]["intrinsics"]
                 and camera["color"]["distortion"] == camera["aligned_depth"]["distortion"]
                 and camera["color"]["distortion_model"] == camera["aligned_depth"]["distortion_model"])
    times = bool(np.all(np.diff(stamps,axis=0)>0) and np.all(stamps>flush)
                 and np.all(np.diff(received)>0))
    stream = (len(rows)==30 and camera["status"]=="stream_verified"
              and camera["serial"]=="AY6M86300C8" and camera["connection_type"]=="USB3.0"
              and all(r["rgb_std"]>=1 and r["valid_depth_fraction"]>0 for r in rows))
    return dict(status="saved_static_stream_review", authorization_message=840,
                frame_count=len(rows), serial=camera["serial"], device_name=camera["device_name"],
                connection_type=camera["connection_type"], stream_pass=stream,
                alignment_metadata_pass=alignment, timestamp_order_pass=times,
                skew_within_one_period=bool(max(r["rgb_depth_skew_ms"] for r in rows)<=33.4),
                camera_span_ms=((stamps[-1]-stamps[0])/1000).tolist(),
                host_receive_span_ms=float((received[-1]-received[0])/1e6),
                camera_interval_ms_minmax=[float(np.diff(stamps,axis=0).min()/1000),
                                          float(np.diff(stamps,axis=0).max()/1000)],
                board_status="absent_not_passed_user_confirmed",
                board_detection="not_scored_board_removed", board_corners=None,
                board_depth_validity=None, board_reprojection_error_px=None,
                handeye_sample_count=0, C2_ready=False, T_base_cam=None,
                depth_accuracy_verified=False, physical_alignment_accuracy_verified=False,
                robot_io=False, rows=rows)


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    result=analyze(args.root)
    with args.output.open("x",encoding="utf8",newline="\n") as out:
        json.dump(result,out,indent=2,allow_nan=False)
    with args.output.with_suffix(".csv").open("x",encoding="utf8",newline="") as out:
        writer=csv.DictWriter(out,fieldnames=list(result["rows"][0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(result["rows"])
