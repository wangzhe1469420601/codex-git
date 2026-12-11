"""Bounded Gemini 2 capture, with SDK alignment to the distorted color grid."""

from datetime import datetime
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import time
import uuid

import cv2
import numpy as np


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def write_png(path, image):
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError("PNG encoding failed")
    Path(path).write_bytes(encoded.tobytes())


def profile_metadata(profile):
    intr = profile.get_intrinsic()
    dist = profile.get_distortion()
    return {
        "profile": str(profile),
        "intrinsics": {k: float(getattr(intr, k)) for k in ("fx", "fy", "cx", "cy")},
        "distortion_model": str(dist.model),
        "distortion": {k: float(getattr(dist, k)) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")},
    }


def host_clock_identity():
    """Identify the Windows host/boot sharing the monotonic counter."""
    boot = subprocess.check_output(
        ["powershell.exe", "-NoProfile", "-Command",
         "(Get-CimInstance Win32_OperatingSystem).LastBootUpTime.ToUniversalTime().ToString('o')"],
        text=True, timeout=15, creationflags=subprocess.CREATE_NO_WINDOW,
    ).strip()
    if not boot:
        raise RuntimeError("Cannot identify host monotonic clock boot")
    return hashlib.sha256((platform.node() + "|" + boot).encode()).hexdigest()


def capture(output, count=20, serial=None):
    """Save frames and measured quality. Opens camera only; never touches robot."""
    import pyorbbecsdk as ob

    if not 1 <= count <= 100:
        raise ValueError("Frame count must be within 1..100")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    result = {"status": "failed", "frame_count": 0, "captured_at": datetime.now().astimezone().isoformat(),
              "robot_io": False, "physical_accuracy_verified": False, "units": "m_rad"}
    pipeline = None
    started = False
    try:
        result.update(capture_id=str(uuid.uuid4()), host_clock_id=host_clock_identity())
        ob.Context.set_logger_level(ob.OBLogLevel.ERROR)
        context = ob.Context()
        devices = context.query_devices()
        candidates = []
        for i in range(devices.get_count()):
            name = devices.get_device_name_by_index(i)
            sn = devices.get_device_serial_number_by_index(i)
            if "gemini2" in name.lower().replace(" ", "") and (serial is None or sn == serial):
                candidates.append((name, sn))
        if len(candidates) != 1:
            raise RuntimeError(f"Expected exactly one Gemini 2; matched {len(candidates)}")
        name, sn = candidates[0]
        device = devices.get_device_by_serial_number(sn)
        info = device.get_device_info()
        result.update(device_name=name, serial=sn, sdk_python_version=ob.__version__,
                      firmware_version=info.get_firmware_version(), connection_type=info.get_connection_type())
        pipeline = ob.Pipeline(device)
        color_profile = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(1280, 720, ob.OBFormat.RGB, 30)
        depth_profile = pipeline.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_default_video_stream_profile()
        result["color"] = profile_metadata(color_profile)
        result["raw_depth"] = profile_metadata(depth_profile)
        result["raw_depth_to_color"] = str(depth_profile.get_extrinsic_to(color_profile))
        config = ob.Config()
        config.enable_stream(color_profile)
        config.enable_stream(depth_profile)
        config.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
        pipeline.enable_frame_sync()
        model = result["color"]["distortion_model"].upper()
        if "NONE" not in model and "BROWN" not in model:
            raise ValueError(f"Unsupported distortion model: {model}")
        aligner = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
        aligner.set_config_value("TargetDistortion", 0 if "NONE" in model else 1)
        pipeline.start(config)
        started = True
        result["stream_started_monotonic_ns"] = time.monotonic_ns()
        frames = []
        discarded = 0
        warmup_end = time.monotonic() + 1.0
        deadline = time.monotonic() + 30
        while len(frames) < count and time.monotonic() < deadline:
            raw = pipeline.wait_for_frames(500)
            if raw is None or raw.get_color_frame() is None or raw.get_depth_frame() is None:
                continue
            host_received = time.monotonic_ns()
            wall_received = datetime.now().astimezone().isoformat()
            if discarded < 10 or time.monotonic() < warmup_end:
                discarded += 1
                result["discarded_camera_timestamps_us"] = [int(raw.get_color_frame().get_timestamp_us()), int(raw.get_depth_frame().get_timestamp_us())]
                result["buffer_flush_completed_monotonic_ns"] = host_received
                continue
            current_stamps = [int(raw.get_color_frame().get_timestamp_us()), int(raw.get_depth_frame().get_timestamp_us())]
            if any(new <= old for new, old in zip(current_stamps, result["discarded_camera_timestamps_us"])):
                continue
            aligned = aligner.process(raw)
            if aligned is None:
                continue
            aligned = aligned.as_frame_set()
            color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
            if color is None or depth is None:
                continue
            h, w = color.get_height(), color.get_width()
            if (depth.get_height(), depth.get_width()) != (h, w):
                raise RuntimeError("Aligned depth shape differs from color")
            ap = profile_metadata(depth.get_stream_profile())
            if not np.allclose(list(ap["intrinsics"].values()), list(result["color"]["intrinsics"].values()), rtol=0, atol=1e-4):
                raise RuntimeError("Aligned depth intrinsics differ from color")
            if ap["distortion_model"] != result["color"]["distortion_model"] or not np.allclose(list(ap["distortion"].values()), list(result["color"]["distortion"].values()), atol=1e-6):
                raise RuntimeError("Aligned depth distortion differs from color")
            scale = float(depth.get_depth_scale()) * 0.001
            if not 0 < scale <= 0.01:
                raise RuntimeError(f"Invalid depth unit: {scale} m")
            rgb = np.frombuffer(color.get_data(), np.uint8).reshape(h, w, 3).copy()
            d = np.frombuffer(depth.get_data(), np.uint16).reshape(h, w).copy()
            rd = raw.get_depth_frame()
            raw_depth = np.frombuffer(rd.get_data(), np.uint16).reshape(rd.get_height(), rd.get_width()).copy()
            valid = (d > 0) & (d < 65535)
            if not valid.any() or not (raw_depth > 0).any() or float(rgb.std()) < 1:
                raise RuntimeError("Empty/constant color or invalid depth frame")
            file = output / f"frame-{len(frames):03d}.npz"
            np.savez_compressed(file, rgb=rgb, depth_raw=d, unaligned_depth_raw=raw_depth)
            stamps = [int(raw.get_color_frame().get_timestamp_us()), int(rd.get_timestamp_us())]
            frames.append({"file": file.name, "sha256": hashlib.sha256(file.read_bytes()).hexdigest(),
                           "host_received_monotonic_ns": host_received, "host_received_at": wall_received,
                           "camera_timestamps_us": stamps, "rgb_depth_skew_us": abs(stamps[0]-stamps[1]),
                           "valid_depth_fraction": float(valid.mean()),
                           "depth_percentiles_m": np.percentile(d[valid]*scale, [0, 1, 50, 99, 100]).tolist(),
                           "saturated_fraction": float((d == 65535).mean())})
        if len(frames) != count:
            raise RuntimeError(f"Frame timeout: requested {count}, received {len(frames)}")
        result.update(status="stream_verified", frame_count=len(frames), aligned_depth=ap,
                      aligned_to="color", resolution=[w, h], depth_scale_m_per_raw_unit=scale,
                      frames=frames, robot_camera_clock_sync_verified=False)
        write_png(output / "rgb.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        preview = cv2.applyColorMap((np.clip(d*scale/1.5,0,1)*255).astype(np.uint8), cv2.COLORMAP_TURBO)
        preview[~valid] = 0
        write_png(output / "depth.png", preview)
        return result
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            if started:
                pipeline.stop()
        finally:
            write_json(output / "camera.json", result)
