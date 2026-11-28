"""Metric RGB-D geometry and independent fixed-camera calibration validation."""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


FRAME = "aligned_color_optical_Xright_Ydown_Zforward_mm"
SCHEMA = "arm-studio-camera-calibration/v1"


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name}必须是有限数值")
    return float(value)


def point3(value, name="坐标"):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name}需要三个毫米数值")
    return np.asarray([finite_number(v, name) for v in value], dtype=np.float64)


def normalize_identity(value):
    if not isinstance(value, dict):
        raise ValueError("标定缺少相机身份与成像参数")
    serial = value.get("serial")
    if not isinstance(serial, str) or not serial.strip() or len(serial) > 128:
        raise ValueError("相机序列号无效")
    if value.get("frame") != FRAME:
        raise ValueError("相机坐标系必须是对齐彩色的右手光学坐标，单位毫米")
    resolution = value.get("resolution")
    if (not isinstance(resolution, (tuple, list)) or len(resolution) != 2
            or any(type(v) is not int or not 8 <= v <= 8192 for v in resolution)):
        raise ValueError("相机分辨率无效")
    intrinsic = value.get("intrinsic")
    if not isinstance(intrinsic, (tuple, list)) or len(intrinsic) != 4:
        raise ValueError("相机内参需要 fx、fy、cx、cy")
    intrinsic = [finite_number(v, "相机内参") for v in intrinsic]
    if not (intrinsic[0] > 0 and intrinsic[1] > 0 and 0 <= intrinsic[2] < resolution[0]
            and 0 <= intrinsic[3] < resolution[1]):
        raise ValueError("相机内参超出合理范围")
    distortion = value.get("distortion")
    if not isinstance(distortion, (tuple, list)) or len(distortion) != 8:
        raise ValueError("标定身份需要八个畸变参数")
    model = value.get("distortion_model")
    if not isinstance(model, str) or not model:
        raise ValueError("缺少畸变模型")
    return {"serial": serial, "frame": FRAME, "resolution": list(resolution),
            "intrinsic": intrinsic, "distortion_model": model,
            "distortion": [finite_number(v, "畸变参数") for v in distortion]}


def identities_match(first, second):
    try:
        first, second = normalize_identity(first), normalize_identity(second)
    except ValueError:
        return False
    return (all(first[k] == second[k] for k in ("serial", "frame", "resolution", "distortion_model"))
            and np.allclose(first["intrinsic"], second["intrinsic"], rtol=1e-7, atol=1e-6)
            and np.allclose(first["distortion"], second["distortion"], rtol=1e-7, atol=1e-8))


def _pairs(values, name, minimum):
    if not isinstance(values, list) or not minimum <= len(values) <= 256:
        raise ValueError(f"{name}需要 {minimum}–256 对点")
    camera, base = [], []
    for index, item in enumerate(values):
        if not isinstance(item, dict):
            raise ValueError(f"{name}第 {index+1} 对格式无效")
        camera.append(point3(item.get("camera_mm"), "相机点"))
        base.append(point3(item.get("base_mm"), "基座点"))
    return np.asarray(camera), np.asarray(base)


@dataclass(frozen=True)
class ValidatedCalibration:
    identity: dict
    provenance: str
    rotation: np.ndarray
    translation: np.ndarray
    fit_rms_mm: float
    check_rms_mm: float
    max_check_mm: float
    reference_note: str

    def transform(self, points):
        return np.asarray(points, dtype=np.float64) @ self.rotation.T + self.translation

    def matches(self, identity):
        return identities_match(self.identity, identity)


def validate_calibration(document):
    if not isinstance(document, dict) or document.get("schema") != SCHEMA:
        raise ValueError(f"标定文件 schema 必须为 {SCHEMA}")
    if document.get("units") != "mm":
        raise ValueError("标定文件只接受毫米单位 mm")
    provenance = document.get("provenance")
    if provenance not in {"measured", "synthetic"}:
        raise ValueError("标定必须注明 measured 实测或 synthetic 合成来源")
    identity = normalize_identity(document.get("identity"))
    if provenance == "measured" and identity["serial"].startswith("SIMULATED"):
        raise ValueError("模拟相机不能标记为实测来源")
    note = document.get("reference_note")
    if not isinstance(note, str) or not 3 <= len(note.strip()) <= 2000:
        raise ValueError("请说明固定相机、标定参考点和独立测量方法")
    a, b = _pairs(document.get("pairs"), "拟合点", 8)
    check_a, check_b = _pairs(document.get("checks"), "独立检查点", 3)
    # Reject duplicate or planar data: a plausible fit alone cannot establish 3D coverage.
    for name, points in (("相机", a), ("基座", b)):
        singular = np.linalg.svd(points - points.mean(axis=0), compute_uv=False) / math.sqrt(len(points))
        if singular[1] < 20 or singular[2] < 10:
            raise ValueError(f"{name}拟合点需要覆盖左右、前后和不同高度")
    combined_a, combined_b = [], []
    for source, target in zip(np.vstack((a, check_a)), np.vstack((b, check_b))):
        if combined_a:
            da = np.linalg.norm(np.asarray(combined_a) - source, axis=1)
            db = np.linalg.norm(np.asarray(combined_b) - target, axis=1)
            if min(da.min(), db.min()) < 15:
                raise ValueError("拟合点和独立检查点必须分别测量，不能重复或相距过近")
        combined_a.append(source)
        combined_b.append(target)
    ac, bc = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((a-ac).T @ (b-bc))
    sign = np.eye(3)
    sign[2, 2] = np.linalg.det(vt.T @ u.T)
    rotation = vt.T @ sign @ u.T
    translation = bc - rotation @ ac
    raw_rotation = document.get("rotation")
    if not isinstance(raw_rotation, list) or len(raw_rotation) != 3:
        raise ValueError("标定需要明确的 3×3 旋转矩阵")
    supplied_rotation = np.asarray([point3(row, "旋转矩阵行") for row in raw_rotation])
    supplied_translation = point3(document.get("translation_mm"), "平移")
    if (not np.allclose(supplied_rotation.T @ supplied_rotation, np.eye(3), atol=1e-5)
            or abs(np.linalg.det(supplied_rotation)-1) > 1e-5):
        raise ValueError("旋转矩阵不是有效刚体旋转，不能含反射或缩放")
    if (not np.allclose(supplied_rotation, rotation, atol=1e-5, rtol=0)
            or np.linalg.norm(supplied_translation-translation) > 0.1):
        raise ValueError("声明的变换与拟合点重算结果不一致")
    fit_error = np.linalg.norm(a @ rotation.T + translation - b, axis=1)
    check_error = np.linalg.norm(check_a @ rotation.T + translation - check_b, axis=1)
    fit_rms = float(np.sqrt(np.mean(fit_error**2)))
    check_rms = float(np.sqrt(np.mean(check_error**2)))
    if fit_rms > 5 or fit_error.max() > 10:
        raise ValueError("拟合误差超限：需要均方根 ≤5 mm、最大 ≤10 mm")
    if check_rms > 5 or check_error.max() > 10:
        raise ValueError("独立检查未通过：需要均方根 ≤5 mm、最大 ≤10 mm")
    return ValidatedCalibration(identity, provenance, rotation, translation, fit_rms,
                                check_rms, float(check_error.max()), note)


def sample_surface(depth_mm, xyz_mm, pixels):
    """Sample a complete screen polyline, including segment interiors, or fail atomically."""
    if not isinstance(pixels, list) or not 1 <= len(pixels) <= 256:
        raise ValueError("请选择 1–256 个图像路径点")
    if depth_mm.ndim != 2 or xyz_mm.shape != (*depth_mm.shape, 3):
        raise ValueError("深度图与点云未逐像素对齐")
    height, width = depth_mm.shape
    vertices = []
    for pixel in pixels:
        if not isinstance(pixel, (list, tuple)) or len(pixel) != 2:
            raise ValueError("像素需要 [u,v] 两个整数")
        if any(type(v) is not int for v in pixel):
            raise ValueError("像素坐标必须是整数")
        if not (2 <= pixel[0] < width-2 and 2 <= pixel[1] < height-2):
            raise ValueError("图像路径超出边界，请避开画面边缘")
        if not vertices or tuple(pixel) != vertices[-1]:
            vertices.append(tuple(pixel))
    samples = [vertices[0]]
    for start, end in zip(vertices, vertices[1:]):
        count = max(1, math.ceil(math.dist(start, end)/4))
        if len(samples) + count > 1024:
            raise ValueError("图像路径过长，请缩短为较少的局部路径")
        samples.extend((round(start[0]+(end[0]-start[0])*i/count),
                        round(start[1]+(end[1]-start[1])*i/count)) for i in range(1, count+1))
    result = []
    for index, (u, v) in enumerate(samples):
        center = float(depth_mm[v, u])
        if not math.isfinite(center) or not 150 <= center <= 3000:
            raise ValueError(f"路径第 {index+1} 个采样处无有效深度，请在不透明表面内部选点")
        patch = depth_mm[v-2:v+3, u-2:u+3]
        valid = np.isfinite(patch) & (patch >= 150) & (patch <= 3000)
        if int(valid.sum()) < 20:
            raise ValueError(f"路径第 {index+1} 个采样处缺失深度过多")
        low, high = np.percentile(patch[valid], [10, 90])
        if high-low > max(8, center*.015):
            raise ValueError(f"路径第 {index+1} 个采样跨越深度边缘，请缩短路径或分开选取")
        cloud_patch = xyz_mm[v-2:v+3, u-2:u+3][valid]
        if not np.isfinite(cloud_patch).all():
            raise ValueError("点云含无效值，不能转换整条路径")
        point = np.median(cloud_patch, axis=0).astype(np.float64)
        measured_depth = float(np.median(patch[valid]))
        if point[2] <= 0 or abs(point[2]-measured_depth) > max(3, measured_depth*.005):
            raise ValueError("点云与深度单位或坐标不一致")
        result.append(point.tolist())
    return samples, result
