"""Reproduce tests and offline evidence; write only next to this script."""
import hashlib
import json
from pathlib import Path
import platform
import sys
import unittest

import cv2
import numpy as np

from axis_identification import (
    encoder_delta, estimate_axis, fit_fixed_axis, multi_axis_observability, validate_holdout,
)
from test_axis_identification import AXIS, POINT, fixture


ROOT = Path(__file__).resolve().parent
HISTORY = Path("D:/codex/机械臂/eye_to_hand_20261211")


def save(name, value):
    (ROOT / name).write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8", newline="\n")


def historical_diagnostic():
    paths = [HISTORY / "evidence" / f"dev12-{state}-base-camera-01" / "board-detections.json"
             for state in ("before", "after")]
    inputs = [json.loads(path.read_text(encoding="utf-8-sig")) for path in paths]
    poses = [np.array([frame["T_cam_target"] for frame in item["detections"]]) for item in inputs]
    result = estimate_axis(*poses, encoder_delta(2041, 2066), source="historical_unsynchronized",
                           synchronized=False, rigid_mount_confirmed=False)
    result["historical_context"] = {
        "actual_before_base_tick": 2041, "actual_after_base_tick": 2066, "actual_delta_tick": 25,
        "actual_delta_deg": 2.197265625, "other_joint_deltas_tick": [0, 0, 0, 0, 0],
        "robot_camera_feedback_synchronized": False, "valid_paired_handeye_samples": 0,
        "source_note": str(HISTORY / "docs" / "dev12-single-base-result.md"),
        "sources": [{"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                     "frame_count": len(item["detections"]), "board": item["board"]}
                    for path, item in zip(paths, inputs)],
        "interpretation": "Historical visual diagnostic only; not calibrated, no rigid-mount or same-window proof.",
    }
    return result


def main():
    with (ROOT / "tests-final.txt").open("w", encoding="utf-8", newline="\n") as stream:
        tests = unittest.defaultTestLoader.loadTestsFromName("test_axis_identification")
        execution = unittest.TextTestRunner(stream=stream, verbosity=2).run(tests)
    tests_summary = {
        "tests_run": execution.testsRun, "failures": len(execution.failures), "errors": len(execution.errors),
        "successful": execution.wasSuccessful(), "python": platform.python_version(),
        "executable": sys.executable, "numpy": np.__version__, "opencv": cv2.__version__,
        "initial_red_log": "tests-red.txt", "final_test_log": "tests-final.txt",
        "hardware_access": False,
    }
    save("test-results.json", tests_summary)
    if not execution.wasSuccessful():
        print((ROOT / "tests-final.txt").read_text(encoding="utf-8"))
        return 1

    train = [fixture(angle=0.033, seed=91, noise_r=0.0001, noise_t=0.00003),
             fixture(angle=-0.031, seed=92, noise_r=0.0001, noise_t=0.00003)]
    model = fit_fixed_axis(train)
    held = validate_holdout(model, [fixture(angle=0.030, seed=93, noise_r=0.0001, noise_t=0.00003),
                                    fixture(angle=-0.029, seed=94, noise_r=0.0001, noise_t=0.00003)])
    positive = estimate_axis(**fixture(angle=0.20))
    reverse = estimate_axis(**fixture(angle=-0.17))
    independent = estimate_axis(**fixture(axis=np.array([0.8, 0.6, 0.0])))
    transverse = np.cross(AXIS, [0, 0, 1]) * 0.012
    transverse_data = fixture(angle=0.16, seed=31, extra_translation=transverse)
    reference = fit_fixed_axis([fixture(angle=0.2, seed=32), fixture(angle=-0.18, seed=33)])
    synthetic = {
        "source": "synthetic", "calibration_passed": False, "ground_truth_axis": AXIS.tolist(),
        "ground_truth_closest_point_m": POINT.tolist(),
        "positive": positive, "reverse": reverse,
        "negative_axis": estimate_axis(**fixture(angle=0.21, axis=-AXIS)),
        "small_angle_rejected": estimate_axis(**fixture(angle=0.003)),
        "axial_translation_rejected": estimate_axis(**fixture(extra_translation=AXIS * 0.004)),
        "transverse_slip_single_pair_undetectable": estimate_axis(**transverse_data),
        "transverse_slip_holdout_rejected": validate_holdout(reference, [transverse_data]),
        "coaxial_rejected": multi_axis_observability([positive, reverse]),
        "independent_excitation_only": multi_axis_observability([positive, independent]),
        "noisy_small_angle_training": model, "noisy_small_angle_holdout": held,
        "noisy_fit_point_error_m": float(np.linalg.norm(np.array(model["closest_point_cam_m"]) - POINT)),
    }
    save("synthetic-results.json", synthetic)
    historical = historical_diagnostic()
    save("historical-dev12-diagnostic.json", historical)
    uncertainty = historical["uncertainty"]
    c_mm = np.asarray(historical["closest_point_cam_m"]) * 1000 if historical["closest_point_cam_m"] else None
    closure_rotation = max(item["rotation_closure_deg"] for item in held["motions"])
    closure_translation = max(item["translation_closure_m"] for item in held["motions"]) * 1000
    report = f"""# 离线旋转轴辨识交付与真实运行结果

2026-12-12。状态：离线模块和合成验证已执行；历史数据仅诊断。未访问设备，未采集新实测，未提交或推送。

## 已实现

单模块 `axis_identification.py` 支持多帧静止窗口、相机系空间相对变换、编码器正向定义的轴方向、视觉实际角度、最近点、螺旋轴向残差、噪声底限与小角不确定性、固定轴多姿态拟合、独立留出闭合与多轴激励秩评估。接口和限制见 `INTERFACE.md`。所有拒绝保留诊断；退化的原点自由度不以0或单位矩阵补齐。

## 实际测试

- 先行测试：实现不存在时真实失败，`tests-red.txt` 为 ModuleNotFoundError（不是已有算法的回归失败）。
- 初版实现：17项测试通过，日志 `tests-first-implementation.txt`。
- 补充实际约2°噪声场景、20个固定随机种子斜轴正反转子案例、近乎平行激励、不可用模型和重复帧噪声底限后，最终 **{execution.testsRun}项测试全部通过**，失败{len(execution.failures)}，错误{len(execution.errors)}。最终日志 `tests-final.txt`，环境 `test-results.json`。
- 环境：Python {platform.python_version()}，NumPy {np.__version__}，OpenCV {cv2.__version__}；只用既有指定解释器，未安装 SciPy 或其他依赖。
- 合成的实际小角有噪声正反转训练（+1.891°/-1.776°），两个留出动作（+1.719°/-1.662°），固定轴最近点误差 **{synthetic['noisy_fit_point_error_m'] * 1000:.6f} mm**；留出最大旋转闭合 **{closure_rotation:.6f}°**，板原点平移闭合 **{closure_translation:.6f} mm**。
- +4 mm轴向附加位移被拒绝；横向附加位移单对位姿不可辨识，在冻结固定轴的留出检验被拒绝。共轴/平行/近乎平行不能通过多轴可辨识门限。0.172°低角、零角纯平移、编码器角差不符、窗口晃动、近180°方向歧义均拒绝。
- 所有合成数值是算法验证，不能报告为实机精度。完整参数、噪声、逐动作诊断保留在 `synthetic-results.json`；随机种子与独立真值生成式在测试文件。

## dev12历史诊断（不是校准通过）

只读来源为历史 before/after 两个 `board-detections.json`（各{historical['windows']['before']['frame_count']}/{historical['windows']['after']['frame_count']}帧），来源路径与SHA256已记录。真实反馈2041→2066 tick，+25 tick = +2.197265625°，其余五轴变化0。

| 数值 | 结果 |
| --- | --- |
| 视觉转角 | {historical['visual_angle_deg']:.9f}° |
| 视觉/编码器角差绝对误差 | {historical['encoder_angle_error_deg']:.9f}° |
| 编码器增加对应的相机系轴向 | {historical['axis_direction_cam']} |
| 相机原点最近点，mm | {None if c_mm is None else c_mm.tolist()} |
| 螺旋轴向残差 | {historical['screw_axial_residual_m'] * 1000:.6f} mm |
| 方向一阶标准差代理 | {uncertainty.get('axis_direction_sigma_deg', float('nan')):.6f}° |
| 最近点最大主方向标准差代理 | {uncertainty.get('closest_point_sigma_max_m', float('nan')) * 1000:.6f} mm |
| 小角放大倍数 | {uncertainty.get('small_angle_amplification', float('nan')):.6f} |
| 数值质量通过 accepted | {historical['accepted']} |
| 数值拒绝原因 | {historical['rejection_reasons']} |
| 可用实测轴 eligible_measured_axis | {historical['eligible_measured_axis']} |
| calibration_passed | {historical['calibration_passed']} |

这些角度和坐标是非同步历史图像的离线候选。`docs/dev12-single-base-result.md` 明确说明相机与机器人反馈为不同窗口，且刚性安装未确认；有效同步手眼样本仍为0。数值质量门限通过也不改变这一结论。最近点不是腕中心；沿轴原点无法由此动作辨识。`T_base_cam`/`T_Wr_TCP` 均保持null，不生成任何实测变换。

## 交接

采样负责人提供每个静止窗口至少2帧 `T_C_Target`（米）、同窗口真实编码器差、同步及固定安装证据；默认门限不是现场精度验收标准。多姿态拟合须保证同一相机系固定轴，留出动作/窗口必须与训练分离。上游关节改变轴线位置时重新分组。函数只验证数据和几何，不能自动认证同步/刚性标记。

单轴数值合格不关闭沿轴自由度；多轴激励通过也不等于完整手眼可解。机器人几何/方向/零位与独立TCP物理基准由主 agent 继续协调。此处不实施设备窗口、动作或同步采样。

复现命令（在本目录）：

```powershell
& 'D:/orbbec-gemini2/.venv/Scripts/python.exe' -B run_offline_validation.py
```

Git worktree：`D:/arms-worktrees/tcp-01a26545`，分支 `task/tcp-01a26545`。按子任务明确要求不提交、不推送；由主 agent 审阅后纳入本项目版本。
"""
    (ROOT / "REPORT.md").write_text(report, encoding="utf-8", newline="\n")
    print(json.dumps({"tests": tests_summary, "historical_visual_deg": historical["visual_angle_deg"],
                      "historical_numerical_accepted": historical["accepted"],
                      "historical_rejections": historical["rejection_reasons"],
                      "historical_eligible_measured_axis": historical["eligible_measured_axis"],
                      "report": str(ROOT / "REPORT.md")}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
