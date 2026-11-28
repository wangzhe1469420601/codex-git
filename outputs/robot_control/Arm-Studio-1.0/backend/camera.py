"""Independent Gemini 2 stream, synchronized snapshots, and image-path conversion."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import secrets
import threading
import time

import cv2
import numpy as np

from .camera_geometry import (FRAME, finite_number, identities_match, normalize_identity,
                              sample_surface, validate_calibration)


MAX_PREVIEW_AGE_S = 120.0
MAX_LIVE_AGE_S = 2.0
WARMUP_FRAMES = 30


def _is_gemini2(model):
    """Match SDK spelling variants without admitting other Gemini models."""
    return isinstance(model, str) and re.fullmatch(
        r"(?:Orbbec\s+)?Gemini\s*2", model.strip(), flags=re.IGNORECASE) is not None


@dataclass(frozen=True)
class Frame:
    identifier: str
    mode: str
    captured: float
    identity: dict
    color: np.ndarray
    depth_mm: np.ndarray
    xyz_mm: np.ndarray
    color_jpeg: bytes
    depth_jpeg: bytes
    fps: float


class CameraService:
    def __init__(self, root: Path):
        self.root = Path(root)
        self._lock = threading.RLock()
        self._lifecycle = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self._latest = None
        self._frozen = None
        self._calibration = None
        self._demo_calibration = None
        self._mode = "off"
        self._message = "相机未启动；可打开 Gemini 2 或选择模拟画面"
        self._generation = 0

    def status(self):
        with self._lock:
            frame = self._latest
            calibration = self._matching_calibration(frame) if frame else None
            return {"running": bool(self._thread and self._thread.is_alive()),
                    "mode": self._mode, "message": self._message,
                    "fps": round(frame.fps, 1) if frame else 0.0,
                    "frame_id": frame.identifier if frame else None,
                    "width": int(frame.color.shape[1]) if frame else 0,
                    "height": int(frame.color.shape[0]) if frame else 0,
                    "age_ms": round(max(0, time.monotonic()-frame.captured)*1000) if frame else None,
                    "identity": frame.identity if frame else None,
                    "calibrated": calibration is not None,
                    "calibration_provenance": calibration.provenance if calibration else None,
                    "calibration_error_mm": round(calibration.check_rms_mm, 4) if calibration else None,
                    "frozen_id": self._frozen.identifier if self._frozen else None,
                    "live_max_age_ms": int(MAX_LIVE_AGE_S*1000),
                    "preview_max_age_ms": int(MAX_PREVIEW_AGE_S*1000)}

    def command(self, action, payload):
        if not isinstance(payload, dict):
            raise ValueError("相机请求必须为 JSON 对象")
        if action == "start":
            return self._start(payload)
        if action == "stop":
            self._stop_stream()
            return self.status()
        if action == "freeze":
            with self._lock:
                frame = self._latest
                if frame is None or time.monotonic()-frame.captured > MAX_LIVE_AGE_S:
                    raise ValueError("没有新鲜的完整画面，请先启动相机并等待预热")
                self._frozen = frame
                return {"frame_id": frame.identifier, "frozen_id": frame.identifier,
                        "width": int(frame.color.shape[1]), "height": int(frame.color.shape[0]),
                        "mode": frame.mode, "age_ms": round((time.monotonic()-frame.captured)*1000),
                        "preview_expires_ms": int(MAX_PREVIEW_AGE_S*1000),
                        "live_max_age_ms": int(MAX_LIVE_AGE_S*1000)}
        if action == "sample":
            return self._sample(payload)
        if action == "calibration":
            calibration = validate_calibration(payload.get("document"))
            with self._lock:
                self._calibration = calibration
                frame = self._latest
                matches = bool(frame and calibration.matches(frame.identity))
            return {"validated": True, "matches_current_camera": matches,
                    "provenance": calibration.provenance,
                    "fit_rms_mm": calibration.fit_rms_mm,
                    "check_rms_mm": calibration.check_rms_mm,
                    "max_check_mm": calibration.max_check_mm,
                    "message": "已重算标定与独立检查；应用于匹配的相机及成像参数"}
        raise ValueError("未知相机操作")

    def _matching_calibration(self, frame):
        if self._calibration and self._calibration.matches(frame.identity):
            return self._calibration
        if frame.mode == "demo" and self._demo_calibration and self._demo_calibration.matches(frame.identity):
            return self._demo_calibration
        return None

    def _sample(self, payload):
        clearance = finite_number(payload.get("clearance_mm", 60), "上方距离")
        if not 0 <= clearance <= 150:
            raise ValueError("上方距离需在 0–150 mm")
        with self._lock:
            frame = self._frozen
            if frame is None or payload.get("frame_id") != frame.identifier:
                raise ValueError("冻结画面已替换或不存在，请重新冻结后规划")
            age = time.monotonic()-frame.captured
            if age < 0 or age > MAX_PREVIEW_AGE_S:
                raise ValueError("冻结画面超过 120 秒，请重新冻结并核对场景")
            calibration = self._matching_calibration(frame)
        pixels, camera = sample_surface(frame.depth_mm, frame.xyz_mm, payload.get("pixels"))
        base = calibration.transform(camera) if calibration else None
        above = base + np.asarray([0, 0, clearance]) if base is not None else None
        with self._lock:
            if self._frozen is not frame or self._matching_calibration(frame) is not calibration:
                raise ValueError("采样期间相机、冻结画面或标定发生变化，请重新冻结")
            current = self._latest
            age = time.monotonic()-frame.captured
            if age < 0 or age > MAX_PREVIEW_AGE_S:
                raise ValueError("冻结画面超过 120 秒，请重新冻结并核对场景")
        same_current = bool(current and identities_match(frame.identity, current.identity)
                            and time.monotonic()-current.captured <= MAX_LIVE_AGE_S)
        eligible = (frame.mode == "live" and calibration is not None
                    and calibration.provenance == "measured" and same_current and age <= MAX_LIVE_AGE_S)
        if frame.mode == "demo":
            reason = "模拟场景，仅供预览和模拟机械臂；不能用于实机运动"
        elif calibration is None:
            reason = "尚无匹配且通过独立检查的相机到基座标定，仅返回相机坐标"
        elif calibration.provenance != "measured":
            reason = "合成标定只能预览，不能用于实机运动"
        elif age > MAX_LIVE_AGE_S or not same_current:
            reason = "图像已超过实机规划的 2 秒有效期或相机状态已变化；重新冻结并转换"
        else:
            reason = "坐标测量有效；仍需机械臂工具标定、整条路径检查和执行确认"
        return {"frame_id": frame.identifier, "pixels": [list(p) for p in pixels],
                "points_camera_mm": camera,
                "surface_points_base_mm": base.tolist() if base is not None else None,
                "clearance_points_base_mm": above.tolist() if above is not None else None,
                "points_base_mm": above.tolist() if above is not None else None,
                "clearance_mm": clearance, "clearance_frame": "robot_base_positive_Z",
                "usable_for_robot": bool(eligible), "reason": reason,
                "simulated": frame.mode == "demo", "age_ms": round(age*1000),
                "measurement_only": True, "collision_checked": False,
                "note": "测得的是可见表面及其基座 Z 方向上方点；未推定瓶子尺寸、夹取中心或避障路径"}

    def jpeg(self, kind="color"):
        if kind not in {"color", "depth", "frozen"}:
            raise ValueError("画面类型必须为 color、depth 或 frozen")
        with self._lock:
            frame = self._frozen if kind == "frozen" else self._latest
            if frame is None:
                return None
            if kind != "frozen" and time.monotonic()-frame.captured > MAX_LIVE_AGE_S:
                return None
            return frame.depth_jpeg if kind == "depth" else frame.color_jpeg

    def _start(self, payload):
        mode = payload.get("mode", "live")
        if mode not in {"live", "demo"}:
            raise ValueError("相机模式必须为 live 或 demo")
        serial = payload.get("serial")
        if serial is not None and (not isinstance(serial, str) or len(serial) > 128):
            raise ValueError("相机序列号格式无效")
        with self._lifecycle:
            with self._lock:
                if self._thread and self._thread.is_alive():
                    raise ValueError("相机已运行；先停止当前画面再切换")
                self._generation += 1
                generation = self._generation
                self._latest = self._frozen = None
                self._stop = threading.Event()
                self._mode = mode
                self._message = "正在启动模拟画面" if mode == "demo" else "正在打开 Gemini 2，等待同步画面与预热"
                self._thread = threading.Thread(target=self._run,
                    args=(mode, serial, generation, self._stop), name="arm-studio-camera", daemon=True)
                self._thread.start()
        return self.status()

    def _stop_stream(self):
        with self._lifecycle:
            with self._lock:
                thread = self._thread
                self._stop.set()
            if thread and thread is not threading.current_thread():
                thread.join(timeout=5)
                if thread.is_alive():
                    with self._lock:
                        self._message = "相机尚未完成释放；请等待设备返回，不要启动第二条流"
                    raise RuntimeError("相机停止未完成，设备资源尚未确认释放")
            with self._lock:
                self._latest = self._frozen = None
                self._thread = None
                self._mode = "off"
                self._message = "相机已停止，设备资源已释放"

    def shutdown(self):
        self._stop_stream()

    def _run(self, mode, serial, generation, stop):
        try:
            if mode == "demo":
                self._run_demo(generation, stop)
            else:
                self._run_live(serial, generation, stop)
        except Exception as exc:
            with self._lock:
                if generation == self._generation:
                    self._message = f"相机未启动或已停止：{exc}"
        finally:
            with self._lock:
                if generation == self._generation:
                    self._latest = None
                    # A frozen picture is not valid after losing the device.
                    self._frozen = None

    def _publish(self, color, depth, xyz, identity, captured, fps, mode, generation, sequence, stop):
        if color.shape != (*depth.shape, 3) or xyz.shape != (*depth.shape, 3):
            raise ValueError("相机彩色、深度和点云尺寸不一致")
        scaled = np.clip(np.nan_to_num((depth-150)/2850*255, nan=0, posinf=0, neginf=0), 0, 255).astype(np.uint8)
        depth_image = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
        depth_image[~np.isfinite(depth) | (depth < 150) | (depth > 3000)] = 0
        ok_color, encoded_color = cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 82])
        ok_depth, encoded_depth = cv2.imencode(".jpg", depth_image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok_color or not ok_depth:
            raise ValueError("画面编码失败")
        for array in (color, depth, xyz):
            array.setflags(write=False)
        frame = Frame(f"{generation}-{sequence}-{secrets.token_hex(4)}", mode, captured,
                      identity, color, depth, xyz, encoded_color.tobytes(), encoded_depth.tobytes(), fps)
        with self._lock:
            if generation == self._generation and not stop.is_set():
                self._latest = frame
                self._message = "模拟画面：未打开物理相机" if mode == "demo" else "Gemini 2 彩色与深度实时更新"

    def _run_demo(self, generation, stop):
        document_path = self.root / "profiles" / "camera-calibration-example.json"
        document = json.loads(document_path.read_text(encoding="utf-8"))
        calibration = validate_calibration(document)
        if calibration.provenance != "synthetic":
            raise ValueError("模拟画面需要明确标注的 synthetic 示例标定")
        identity = calibration.identity
        if identity["serial"] != "SIMULATED-GEMINI2":
            raise ValueError("模拟相机示例身份不匹配")
        width, height = identity["resolution"]
        fx, fy, cx, cy = identity["intrinsic"]
        with self._lock:
            self._demo_calibration = calibration
        yy, xx = np.mgrid[:height, :width]
        depth = np.full((height, width), 700, dtype=np.float32)
        left, right, top, bottom = 210, 430, 110, 270
        depth[top:bottom, left:right] = 600
        xyz = np.stack(((xx-cx)*depth/fx, (yy-cy)*depth/fy, depth), axis=-1).astype(np.float32)
        color = np.full((height, width, 3), (224, 231, 235), dtype=np.uint8)
        for x in range(0, width, 40):
            cv2.line(color, (x, 0), (x, height), (202, 212, 220), 1)
        for y in range(0, height, 40):
            cv2.line(color, (0, y), (width, y), (202, 212, 220), 1)
        cv2.rectangle(color, (left, top), (right-1, bottom-1), (170, 111, 61), -1)
        cv2.rectangle(color, (left+8, top+8), (right-9, bottom-9), (195, 142, 89), 2)
        cv2.putText(color, "SIMULATION / NO CAMERA", (18, 32), cv2.FONT_HERSHEY_SIMPLEX, .65, (61, 72, 85), 2)
        cv2.putText(color, "600 mm", (270, 197), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2)
        cv2.putText(color, "Surface points only", (18, height-20), cv2.FONT_HERSHEY_SIMPLEX, .55, (61, 72, 85), 1)
        sequence = 0
        while not stop.is_set():
            sequence += 1
            self._publish(color, depth, xyz, identity, time.monotonic(), 20.0, "demo", generation, sequence, stop)
            stop.wait(.05)

    def _run_live(self, serial, generation, stop):
        try:
            import pyorbbecsdk as ob
        except ImportError as exc:
            raise RuntimeError("尚未安装 Orbbec SDK，请用随程序配置的 Python 环境启动") from exc
        ob.Context.set_logger_level(ob.OBLogLevel.ERROR)
        context = ob.Context()
        devices = context.query_devices()
        count = devices.get_count()
        if not count:
            raise RuntimeError("没有发现相机；请检查 USB 连接和电源")
        available = [(devices.get_device_serial_number_by_index(i), devices.get_device_name_by_index(i))
                     for i in range(count)]
        if serial:
            choices = [item for item in available if item[0] == serial]
        else:
            choices = [item for item in available if _is_gemini2(item[1])]
        if len(choices) != 1:
            raise RuntimeError("需要选择唯一的 Gemini 2，相机序列号：" + ", ".join(s for s, _ in available))
        selected_serial, model = choices[0]
        if not _is_gemini2(model):
            raise RuntimeError("当前仅为 Gemini 2 验证了采集流程，请选择 Gemini 2")
        device = None
        pipeline = None
        started = False
        try:
            # The SDK opens exclusively; failure is surfaced, never solved by killing another app.
            device = devices.get_device_by_serial_number(selected_serial)
            pipeline = ob.Pipeline(device)
            configuration = ob.Config()
            color_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
            try:
                profile = color_profiles.get_video_stream_profile(1280, 720, ob.OBFormat.RGB, 30)
            except Exception:
                profile = color_profiles.get_video_stream_profile(0, 0, ob.OBFormat.RGB, 0)
            configuration.enable_stream(profile)
            depth_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR)
            configuration.enable_stream(depth_profiles.get_default_video_stream_profile())
            configuration.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
            pipeline.enable_frame_sync()
            aligner = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
            point_filter = ob.PointCloudFilter()
            point_filter.set_create_point_format(ob.OBFormat.POINT)
            point_filter.set_coordinate_system(ob.OBCoordinateSystemType.RIGHT_HAND)
            point_filter.set_decimation_factor(1)
            pipeline.start(configuration)
            started = True
            last_index = last_stamps = None
            last_received = fps_start = time.monotonic()
            sequence = fps_count = 0
            fps = 0.0
            identity = None
            while not stop.is_set():
                if time.monotonic()-last_received > 8:
                    raise RuntimeError("8 秒内没有收到新的同步彩色与深度帧；请检查 USB 或设备占用")
                frames = pipeline.wait_for_frames(1000)
                if not frames:
                    continue
                color_raw, depth_raw = frames.get_color_frame(), frames.get_depth_frame()
                if not color_raw or not depth_raw:
                    continue
                index = (color_raw.get_index(), depth_raw.get_index())
                stamps = (color_raw.get_timestamp_us(), depth_raw.get_timestamp_us())
                if index == last_index:
                    continue
                if min(stamps) <= 0 or abs(stamps[0]-stamps[1]) > 20000:
                    continue
                if last_stamps is not None and any(current <= old for current, old in zip(stamps, last_stamps)):
                    raise RuntimeError("相机时间戳停止或倒退，请重新检查设备和标定")
                last_index, last_stamps = index, stamps
                captured = time.monotonic()
                aligned = aligner.process(frames)
                if not aligned:
                    continue
                frame_set = aligned.as_frame_set()
                color_frame, depth_frame = frame_set.get_color_frame(), frame_set.get_depth_frame()
                if not color_frame or not depth_frame:
                    continue
                width, height = color_frame.get_width(), color_frame.get_height()
                if (depth_frame.get_width(), depth_frame.get_height()) != (width, height):
                    raise RuntimeError("SDK 未输出逐像素对齐的深度图")
                scale = float(depth_frame.get_depth_scale())
                if not math.isfinite(scale) or not 0 < scale <= 10:
                    raise RuntimeError("相机返回了无效深度单位比例")
                rgb = np.frombuffer(color_frame.get_data(), dtype=np.uint8).reshape(height, width, 3)
                color = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                depth = np.frombuffer(depth_frame.get_data(), dtype=np.uint16).reshape(height, width).astype(np.float32)*scale
                cloud_frame = point_filter.process(frame_set)
                if not cloud_frame:
                    continue
                cloud = cloud_frame.as_points_frame()
                cloud_scale = float(cloud.get_position_value_scale())
                values = np.frombuffer(cloud.get_data(), dtype=np.float32)
                if not math.isfinite(cloud_scale) or cloud_scale <= 0 or values.size != width*height*3:
                    raise RuntimeError("SDK 点云格式或单位不符合逐像素三维测量要求")
                xyz = values.reshape(height, width, 3).copy()*cloud_scale
                if identity is None:
                    aligned_profile = depth_frame.get_stream_profile()
                    intr = aligned_profile.get_intrinsic()
                    dist = aligned_profile.get_distortion()
                    identity = normalize_identity({"serial": selected_serial, "frame": FRAME,
                        "resolution": [width, height],
                        "intrinsic": [float(getattr(intr, name)) for name in ("fx", "fy", "cx", "cy")],
                        "distortion_model": str(dist.model),
                        "distortion": [float(getattr(dist, name)) for name in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")]})
                last_received = time.monotonic()
                sequence += 1
                fps_count += 1
                if last_received-fps_start >= 1:
                    fps = fps_count/(last_received-fps_start)
                    fps_count, fps_start = 0, last_received
                if sequence < WARMUP_FRAMES:
                    continue
                self._publish(color, depth, xyz, identity, captured, fps, "live", generation, sequence, stop)
        finally:
            if pipeline is not None and started:
                pipeline.stop()
            # Release SDK references in this owner thread before reporting stopped.
            pipeline = None
            device = None
            devices = None
            context = None
