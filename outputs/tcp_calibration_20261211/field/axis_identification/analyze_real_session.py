"""Read saved session evidence; never import acquisition/FK or access devices.

Uses the existing estimator unchanged. Writes only the two diagnostic reports
beside this script. Does not run the previously completed test suite.
"""
from datetime import datetime
import hashlib
import itertools
import json
from pathlib import Path
import subprocess

import numpy as np

from axis_identification import (
    encoder_delta, estimate_axis, fit_fixed_axis, multi_axis_observability, validate_holdout,
)

ROOT = Path("D:/codex/机械臂/eye_to_hand_20261211")
OUTPUT = Path(__file__).resolve().parent
IDS = [11, 12, 13, 14, 15, 1]
AXES = {0: "base", 1: "shoulder", 3: "elbow", 4: "wrist"}
UPSTREAM = {0: [], 1: [0], 3: [0, 1, 2], 4: [0, 1, 2, 3]}


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def fingerprint(path):
    return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def audit_window(record, sample, scope):
    """Recheck saved evidence against acquisition.py, without importing it."""
    rows = record["robot_rows"]
    states = [row["state"] for row in rows]
    positions = np.array([state["positions"] for state in states])
    ticks = np.median(positions, axis=0)
    camera = record["camera"]
    frames = camera["frames"]
    detections = record["detections"]
    start, end = record["stationary_interval_host_monotonic_ns"]
    servo_times = np.array([[item["at_ms"] for item in state["samples"]] for state in states], dtype=np.int64)
    bounds = np.array(scope["absolute_bounds_ticks"])
    counters = [tuple(state[key] for key in ("target_writes", "hold_writes", "startup_attempts")) for state in states]
    checks = {
        "capture_ok_and_closed": record.get("ok") is True and record.get("port_closed") is True,
        "stationary_flag": record.get("stationary_verified") is True,
        "no_capture_errors": not record.get("error") and not record.get("cleanup_error"),
        "at_least_four_feedback_rows": len(rows) >= 4,
        "firmware_and_ids_match": all(s["firmware"] == scope["firmware"] and s["ids"] == IDS for s in states),
        "healthy_feedback": all(s["fault_active"] is False and s["powered"] is True and
                                s["feedback_valid"] is True and s["feedback_age_ms"] <= 250 and
                                len(s["torques"]) == 6 and all(s["torques"]) and
                                9500 <= s["supply_mv"] <= 12600 for s in states),
        "quiet_and_no_lease": all(s["stationary"] is True and not any(s["moving"]) and
                                  max(abs(v) for v in s["speeds"]) <= 3 and s["lease"] is False for s in states),
        "all_positions_within_recorded_scope": bool(np.all((positions >= bounds[:, 0]) & (positions <= bounds[:, 1]))),
        "servo_feedback_valid": all(len(s["samples"]) == 6 and
                                    all(v["id"] == servo_id and v["valid"] is True and v["error"] == 0
                                        for v, servo_id in zip(s["samples"], IDS)) for s in states),
        "current_raw_positions_match": all(s.get("samples_format") == "current_raw" and
                                           all(v["raw"][0] + 256 * v["raw"][1] == p
                                               for v, p in zip(s["samples"], s["positions"])) for s in states),
        "window_encoder_drift_at_most_two_ticks": bool(np.all(np.ptp(positions, axis=0) <= 2)),
        "fresh_servo_timestamps": bool(np.all((np.diff(servo_times, axis=0) % 2**32) > 0)),
        "no_robot_write_counter_change": len(set(counters)) == 1,
        "bounded_request_latency": max(r["request_end_ns"] - r["request_start_ns"] for r in rows) <= 2_000_000_000,
        "recorded_and_assembled_ticks_match": bool(np.array_equal(ticks, record["positions_ticks"]) and
                                                    np.array_equal(ticks, sample["raw_ticks"])),
        "recorded_window_matches_feedback": start == rows[0]["request_end_ns"] and end == rows[-1]["request_start_ns"],
        "camera_stream_verified": camera["status"] == "stream_verified",
        "start_flush_frames_bracketed": start <= camera["stream_started_monotonic_ns"] <=
                                        camera["buffer_flush_completed_monotonic_ns"] and
                                        all(camera["buffer_flush_completed_monotonic_ns"] <=
                                            frame["host_received_monotonic_ns"] <= end for frame in frames),
        "retained_device_frames_after_discarded": all(
            all(new > old for new, old in zip(frame["camera_timestamps_us"], camera["discarded_camera_timestamps_us"]))
            for frame in frames),
        "frame_times_increase": all(
            b["host_received_monotonic_ns"] > a["host_received_monotonic_ns"] and
            all(y > x for x, y in zip(a["camera_timestamps_us"], b["camera_timestamps_us"]))
            for a, b in zip(frames, frames[1:])),
        "all_three_detections_match_camera_frames": len(detections) == len(frames) == camera["frame_count"] == 3 and
                                                  all(d["frame"] == f for d, f in zip(detections, frames)),
        "board_detection_quality": all(d["corner_count"] >= 12 and d["reprojection_error_px"] <= 1 for d in detections),
        "board_dimensions_confirmed": record["board"].get("physical_dimensions_confirmed") is True,
        "assembled_middle_pose_matches_record": bool(np.allclose(
            sample["T_cam_target"], detections[len(detections) // 2]["T_cam_target"], atol=0, rtol=0)),
    }
    return {
        "sample_id": sample["sample_id"], "recorded_at": record["recorded_at"],
        "dataset_role": sample["dataset_role"], "positions_ticks": ticks.astype(int).tolist(),
        "usable_static_window": all(checks.values()), "checks": checks,
        "failed_checks": [key for key, value in checks.items() if not value],
        "pairing_semantics": "same_host_stationary_window_only_not_hardware_clock_synchronization",
        "rigid_mount_confirmed_in_record": record["board"].get("rigid_mount_confirmed") is True,
        "clock_epoch_mapping_verified": record.get("clock_epoch_mapping_verified") is True,
        "robot_camera_clock_sync_verified": camera.get("robot_camera_clock_sync_verified") is True,
        "fk_verified": record.get("fk_verified") is True,
        "frame_count": len(detections), "feedback_row_count": len(rows),
        "window_duration_s": (end - start) / 1e9,
        "encoder_peak_to_peak_ticks": np.ptp(positions, axis=0).tolist(),
        "feedback_age_ms_range": [min(s["feedback_age_ms"] for s in states), max(s["feedback_age_ms"] for s in states)],
        "max_request_duration_ms": max(r["request_end_ns"] - r["request_start_ns"] for r in rows) / 1e6,
        "max_inter_request_gap_ms": max(b["request_start_ns"] - a["request_end_ns"] for a, b in zip(rows, rows[1:])) / 1e6,
        "reprojection_rms_px_range": [min(d["reprojection_error_px"] for d in detections), max(d["reprojection_error_px"] for d in detections)],
        "frame_metadata_hashes": [f["sha256"] for f in frames],
        "raw_npz_rehashed_this_run": False,
        "note": "Saved poses and feedback audited; raw images not reprocessed or rehashed in this axis-only analysis.",
    }


def main():
    protected = [OUTPUT / "axis_identification.py", OUTPUT / "test_axis_identification.py", OUTPUT / "tests-final.txt"]
    protected_hashes = [fingerprint(path) for path in protected]
    source = ROOT / "evidence/analysis-20261212/samples.json"
    assembled = read_json(source)
    source_files = [source, ROOT / "handeye/acquisition.py", ROOT / "handeye/camera.py", ROOT / "handeye/session.py",
                    ROOT / "docs/completion-status-20261212.md", ROOT / "docs/partial-data-review-20261212.md",
                    ROOT / "docs/elbow-event2-diagnosis.md", ROOT / "docs/robot-kinematics-implementation.md"]
    samples = sorted(assembled["samples"], key=lambda s: s["sample_id"])
    records, audits = {}, {}
    for sample in samples:
        path = ROOT / "evidence/calibration-20261212" / sample["sample_id"] / "stationary-sample.json"
        source_files.append(path)
        record = read_json(path)
        records[sample["sample_id"]] = record
        audits[sample["sample_id"]] = audit_window(record, sample, assembled["scope"])

    camera_identity_consistent = len({(r["camera"]["serial"], r["camera"]["host_clock_id"],
                                      json.dumps(r["camera"]["color"], sort_keys=True)) for r in records.values()}) == 1
    pairs, excluded, motions = [], [], {}
    for left, right in itertools.combinations(samples, 2):
        left_id, right_id = left["sample_id"], right["sample_id"]
        b, f = records[left_id], records[right_id]
        bt, ft = np.array(audits[left_id]["positions_ticks"]), np.array(audits[right_id]["positions_ticks"])
        difference = ft - bt
        changed = np.flatnonzero(difference)
        identity = f"{left_id}__{right_id}"
        selection = {"pair_id": identity, "before": left_id, "after": right_id,
                     "delta_ticks_by_id_order": difference.tolist(), "changed_servo_ids": [IDS[i] for i in changed]}
        if len(changed) != 1 or int(changed[0]) not in AXES:
            excluded.append({**selection, "reason": "not_exactly_one_pose_servo_changed"})
            continue
        index = int(changed[0])
        if not all(audits[x]["usable_static_window"] for x in (left_id, right_id)):
            excluded.append({**selection, "reason": "static_window_audit_failed"})
            continue
        inactive = [i for i in range(6) if i != index]
        if any(row["state"]["positions"][i] != bt[i]
               for record in (b, f) for row in record["robot_rows"] for i in inactive):
            excluded.append({**selection, "reason": "inactive_joint_not_exactly_constant_in_both_windows"})
            continue
        upstream = {str(IDS[i]): int(bt[i]) for i in UPSTREAM[index]}
        group = AXES[index] + ":" + (",".join(f"{key}={value}" for key, value in upstream.items()) or "fixed_root_axis")
        motion = {
            "before": [d["T_cam_target"] for d in b["detections"]],
            "after": [d["T_cam_target"] for d in f["detections"]],
            "encoder_delta_rad": encoder_delta(bt[index], ft[index]), "source": "measured",
            "synchronized": camera_identity_consistent and all(audits[x]["usable_static_window"] for x in (left_id, right_id)),
            "rigid_mount_confirmed": all(audits[x]["rigid_mount_confirmed_in_record"] for x in (left_id, right_id)),
        }
        motions[identity] = motion
        result = estimate_axis(**motion)
        pairs.append({**selection, "joint": AXES[index], "servo_id": IDS[index],
                      "upstream_ticks": upstream, "fixed_spatial_axis_group": group,
                      "dataset_role": "heldout" if "heldout" in (left["dataset_role"], right["dataset_role"]) else "fit",
                      "between_record_times_s": (datetime.fromisoformat(f["recorded_at"]) - datetime.fromisoformat(b["recorded_at"])).total_seconds(),
                      "encoder_tick_delta": int(difference[index]), "result": result})

    groups = []
    for name in sorted({pair["fixed_spatial_axis_group"] for pair in pairs}):
        members = [pair for pair in pairs if pair["fixed_spatial_axis_group"] == name]
        train = [pair for pair in members if pair["dataset_role"] == "fit"]
        held = [pair for pair in members if pair["dataset_role"] == "heldout"]
        group = {"group": name, "pair_ids": [pair["pair_id"] for pair in members],
                 "fit_pair_ids": [pair["pair_id"] for pair in train], "heldout_pair_ids": [pair["pair_id"] for pair in held],
                 "split_rule": "preserve_existing_sample_005_heldout_role_before_axis_fitting",
                 "status": "insufficient_independent_same_spatial_axis_motions", "model": None, "holdout": None}
        if len(train) >= 2 and held:
            fit_ids = {pair[key] for pair in train for key in ("before", "after")}
            held_ids = {pair[key] for pair in held for key in ("before", "after")}
            group["disjoint_training_and_holdout_windows"] = not (fit_ids & held_ids)
            if fit_ids & held_ids:
                group["status"] = "shared_windows_no_independent_holdout"
            else:
                group["model"] = fit_fixed_axis([motions[pair["pair_id"]] for pair in train])
                group["holdout"] = validate_holdout(group["model"], [motions[pair["pair_id"]] for pair in held])
                group["status"] = "numerically_accepted_only" if group["holdout"]["accepted"] else "fixed_axis_consistency_rejected"
        groups.append(group)

    by_id = {pair["pair_id"]: pair for pair in pairs}
    # Same base configuration at sample-004; independent directions, not full calibration.
    base = by_id["sample-003__sample-004"]["result"]
    wrist = by_id["sample-004__sample-005"]["result"]
    excitation = multi_axis_observability([base, wrist])
    excitation["pair_ids"] = ["sample-003__sample-004", "sample-004__sample-005"]
    excitation["shared_window"] = "sample-004"
    excitation["interpretation"] = "Geometric directional rank only; shared-window errors are correlated, no holdout claim."

    # Transport an axis by the observed base displacement, never provisional FK.
    first_wrist = by_id["sample-001__sample-003"]["result"]
    displacement = np.asarray(base["relative_transform"])
    transported_axis = displacement[:3, :3] @ first_wrist["axis_direction_cam"]
    transported_point = displacement[:3, :3] @ first_wrist["closest_point_cam_m"] + displacement[:3, 3]
    transported_point -= transported_axis * (transported_axis @ transported_point)
    transport = {
        "source_pair": "sample-001__sample-003", "observed_transport_pair": "sample-003__sample-004",
        "comparison_pair": "sample-004__sample-005", "uses_fk": False, "is_independent_holdout": False,
        "axis_direction_difference_deg": float(np.rad2deg(np.arccos(np.clip(transported_axis @ wrist["axis_direction_cam"], -1, 1)))),
        "closest_point_difference_m": float(np.linalg.norm(transported_point - wrist["closest_point_cam_m"])),
        "interpretation": "Cross-configuration consistency only; adjacent pairs share pose windows and no rigid-mount proof exists.",
    }
    assert len(samples) == 8 and len(pairs) == 6 and len(excluded) == 22
    assert all(a["usable_static_window"] for a in audits.values())
    assert all(not p["result"]["eligible_measured_axis"] and not p["result"]["calibration_passed"] for p in pairs)
    assert protected_hashes == [fingerprint(path) for path in protected]
    result = {
        "analysis_kind": "offline_saved_real_session_axis_diagnostic", "hardware_access": False,
        "existing_22_test_suite_rerun": False, "estimator_and_existing_test_artifacts_unchanged": protected_hashes,
        "source_commit_observed": subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip(),
        "source_files": [fingerprint(path) for path in source_files],
        "model_status": assembled["model"]["status"], "evidence_kind": "physical_with_provisional_fk",
        "T_base_ee_used": False, "T_base_cam": None, "T_Wr_TCP": None, "calibration_passed": False,
        "camera_identity_and_intrinsics_consistent": camera_identity_consistent,
        "camera_or_base_fixed_mount_independently_verified": False,
        "sample_count": len(samples), "frame_count": sum(a["frame_count"] for a in audits.values()),
        "samples": list(audits.values()), "strict_single_joint_pair_count": len(pairs), "pairs": pairs,
        "excluded_pairs": excluded, "axis_groups": groups, "multi_axis_directional_excitation": excitation,
        "wrist_axis_transport_diagnostic": transport,
        "physical_conclusions": {
            "base": "Three positive encoder motions give camera-frame axis candidates; fixed-axis consistency rejected.",
            "wrist": "Three positive encoder motions give three upstream-specific camera-frame axis candidates; no same-axis holdout.",
            "shoulder": "No isolated paired-shoulder excitation; no measured axis direction.",
            "elbow": "006->007 also changes ID12 by one tick; excluded. Failed reverse action has no usable post-action pose window.",
            "cad": "Candidates constrain CAD axes after an independently established CAD-camera registration; no CAD-frame signed axes or joint zeros established.",
            "origin": "Closest point is not wrist center; along-axis origin and original-HOME TCP remain unobservable here.",
        },
    }
    (OUTPUT / "real-session-diagnostic.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8", newline="\n")
    write_report(result)
    print(json.dumps({"sample_count": len(samples), "strict_pairs": len(pairs),
                      "group_statuses": [{"group": g["group"], "status": g["status"]} for g in groups],
                      "calibration_passed": False, "report": str(OUTPUT / "real-session-diagnostic.md")}, ensure_ascii=False, indent=2))


def write_report(data):
    lines = [
        "# 8姿态实测会话旋转轴离线诊断", "",
        "2026-12-12。只读分析已保存的数据；未访问设备、未调用采集/运动、未提交。既有模块与22项测试保持不变，未重跑该测试集。", "",
        "## 结论", "",
        "8个同静止窗口姿态均通过本次记录复核，使用全部24帧板位姿。28组姿态对中严格筛出6组单关节改变：底座3组、腕部3组。每组单轴数值门限均通过，但板刚性证据未落实，全部 `eligible_measured_axis=false`，不能称实测校准通过。底座的固定轴跨动作一致性进一步被拒绝；腕部按3个不同上游姿态分组，没有独立同一空间轴留出。", "",
        f"来源仓库当前HEAD：`{data['source_commit_observed']}`。来源模型为 `{data['model_status']}` / `physical_with_provisional_fk`。本分析未使用任何 `T_base_ee` 或FK输出；只用原始编码器反馈和保存的 `T_cam_target`。文件路径与SHA256见同名JSON。", "",
        "## 样本可用条件与证据", "",
        "只读检查 `handeye/acquisition.py` 的 validate_state/stable_feedback/capture_stationary、`camera.py` 清缓冲流程、`session.py` 原留出划分及最新状态/故障记录；没有导入这些采集或FK模块。", "",
        "- 核验采集ok、串口已关闭、无错误；每窗口至少4组健康反馈、无lease、速度/运动标志静止、有效新鲜舵机时间戳、无写计数变化、反馈位置在原采集范围内。直接解码 current_raw 位置字节，并与顶层positions及样本raw_ticks核对。",
        "- 每窗口实际15–16条反馈，六轴窗口内漂移均为0 tick；主机请求与相机启动/清缓冲/全部3帧接收时间的包围关系成立，RGB/Depth设备时间戳均晚于被丢弃帧且严格递增。",
        "- 本报告 `synchronized=true` 仅指证据支持的**同主机静止窗口配对**；原记录 `clock_epoch_mapping_verified=false`、`robot_camera_clock_sync_verified=false` 保持不变，不能称硬件同步或推广到运动中采样。",
        "- 全部板快照 `rigid_mount_confirmed=false`，尺寸已确认不代表刚性已确认。其他聊天可能有现场确认，但本记录未落实，不自行补true，也不推断现场必然松动。相机身份/内参与host_clock一致不证明整段安装无滑动。",
        "- 每帧至少22角点且重投影误差满足采集门限；使用保存的3帧全部位姿，未重跑PnP、未挑最佳帧、未把3×3组合当成9次独立动作。本轮不重读/重哈希NPZ图像；保留记录中的帧哈希及样本JSON实际哈希。", "",
        "| 样本 | 原划分 | 六轴实测ticks（11/12/13/14/15/1） | 反馈条数 | 窗口秒 | 最大反馈年龄ms |",
        "| --- | --- | --- | ---: | ---: | ---: |",
    ]
    for sample in data["samples"]:
        lines.append(f"| {sample['sample_id']} | {sample['dataset_role']} | {sample['positions_ticks']} | {sample['feedback_row_count']} | {sample['window_duration_s']:.6f} | {sample['feedback_age_ms_range'][1]} |")
    lines += ["", "## 严格单关节动作", "",
              "只有一个空间关节反馈改变，其他五路反馈必须在前后两窗口逐行完全相同；不使用8tick到位容差把非活动关节漂移视为0。轴方向按编码器增加定义；视觉角度来自空间相对变换 `T_after @ inv(T_before)`。", "",
              "| 姿态对 | 关节 | 实际Δtick | 编码器角° | 视觉角° | 视觉−编码器° | 轴向残差mm | 最近点σ代理mm |",
              "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for pair in data["pairs"]:
        r = pair["result"]
        lines.append(f"| {pair['before'][7:]}→{pair['after'][7:]} | {pair['joint']}/ID{pair['servo_id']} | {pair['encoder_tick_delta']:+d} | {r['encoder_delta_deg']:.6f} | {r['visual_angle_deg']:.6f} | {r['visual_angle_deg']-r['encoder_delta_deg']:+.6f} | {r['screw_axial_residual_m']*1000:.6f} | {r['uncertainty']['closest_point_sigma_max_m']*1000:.6f} |")
    lines += ["", "| 姿态对 | 编码器正向轴 a_C | 最近点 c_C，mm（不是腕中心） | 固定轴分组 |",
              "| --- | --- | --- | --- |"]
    for pair in data["pairs"]:
        r = pair["result"]
        axis = ", ".join(f"{v:.6f}" for v in r["axis_direction_cam"])
        point = ", ".join(f"{1000*v:.3f}" for v in r["closest_point_cam_m"])
        lines.append(f"| {pair['before'][7:]}→{pair['after'][7:]} | [{axis}] | [{point}] | `{pair['fixed_spatial_axis_group']}` |")
    lines += ["", "这些σ为既有模块的独立窗口一阶误差传播代理，保留旋转0.02°/平移0.05mm噪声底限，不是实测置信区间。底座约9mm的位置不确定性说明小角位移对轴线位置辨识敏感；不使用合成误差替代这一结果。", "",
              "**006→007排除**：差值 `[0,+1,0,+37,0,0]`，ID12主肩与ID14肘同时改变；不能将3.252°的肘编码器增量对应的板旋转全部归于肘轴。共排除22组多关节改变配对，逐组原因保存在JSON。sample-000采集失败，002无有效采样，010为反向stalled事件2后的失败动作，没有可用的动作后板窗口，均未加入8姿态集。", "",
              "## 固定轴分组与留出", "",
              "底座没有上游关节，3组底座动作应对应同一相机系固定轴，前提是相机/基座固定。腕轴按上游ID11/12/13/14实测姿态分成3组；不能因为候选FK假定肩肘腕平行就合并轴线。001→003与004→005间底座改变；007→008前底座、主肩与肘均已改变。", "",
              "沿用原samples.json在求解前确定的sample-005=heldout身份：底座训练取003→004、008→009，留出取005→006。训练使用003/004/008/009四个窗口，留出使用005/006两个窗口，无窗口交叉；未按数值好坏调换划分。该拆分只是轴线诊断，不替代原完整手眼的样本数量要求。", ""]
    base_group = next(g for g in data["axis_groups"] if g["group"].startswith("base:"))
    model, held = base_group["model"], base_group["holdout"]
    lines += [f"固定轴模型 **accepted={model['accepted']}**，原因 `{model['rejection_reasons']}`；留出整体 **accepted={held['accepted']}**，原因 `{held['rejection_reasons']}`。没有放宽默认10mm轴线偏移门限。", "",
              "| 检查 | 旋转闭合° | 板原点平移闭合mm | 轴方向差° | 轴线横向偏移mm | 结果 |",
              "| --- | ---: | ---: | ---: | ---: | --- |"]
    for name, check in zip(["训练003→004", "训练008→009", "留出005→006"], model["training_closure"] + held["motions"]):
        lines.append(f"| {name} | {check['rotation_closure_deg']:.6f} | {check['translation_closure_m']*1000:.6f} | {check['axis_direction_difference_deg']:.6f} | {check['axis_line_offset_m']*1000:.6f} | {check['rejection_reasons'] or '数值通过'} |")
    lines += ["", "留出模型未重新拟合。训练模型已被拒绝，表中留出数值只供诊断，不能描述为通过独立验收。闭合误差小而轴线一致性不通过并不矛盾：约2°小角会弱化轴线位置差异在板位移中的表现。现有证据不能把不一致唯一归因于CAD、回差、板滑动或PnP偏差。", "",
              "腕部各分组只有1次动作，没有独立同轴训练与留出；全部有效纯关节动作均为正编码器增量，没有实测反向重复性证据。", "",
              "## 可约束的CAD轴方向与仍缺失的量", ""]
    excitation, transport = data["multi_axis_directional_excitation"], data["wrist_axis_transport_diagnostic"]
    lines += [
        "- **底座ID11**：3对给出编码器正向在相机系的候选方向，约指向相机+Y并含+Z分量。可以作为后续CAD底座旋转轴配准约束；固定轴一致性未通过，不能冻结为已验收轴线、底座原点或最终标定参数。",
        "- **改装腕ID15**：3个上游配置分别给出编码器正向候选，均接近相机+X；可约束对应配置下CAD改装腕轴方向。不能直接命名为CAD的+X/+Y/+Z，也不能把原厂夹爪轴当成改装腕轴。",
        f"- 以003→004底座候选和004→005腕候选检查，两轴无向夹角 **{excitation['max_unoriented_axis_separation_deg']:.6f}°**，方向信息秩{excitation['rank']}、最小/最大特征值比 **{excitation['min_max_eigenvalue_ratio']:.6f}**。支持存在非平行方向，接近正交，但不是精确正交证明。此指标只测方向秩，未按角幅评估完整手眼激励；两对共享004窗口，不冒称独立重复样本，更不能推翻原会话的数据不足结论。",
        f"- 仅用观测到的003→004空间刚体变换传递第一条腕轴，再与004→005腕轴比较：方向差 **{transport['axis_direction_difference_deg']:.6f}°**，最近点差 **{transport['closest_point_difference_m']*1000:.6f}mm**。这是无需FK的跨配置一致性描述，使用共享端点，不能当作独立留出或板刚性证明。",
        "- **肩ID12/13**：没有独立肩关节成对激励；ID12的1tick变化不足以辨识肩轴，ID13未变也不能证明肩从动几何或零位。",
        "- **肘ID14**：唯一成功主要肘动作混有ID12变化，反向失败后没有有效板窗口，不能给出严格纯肘轴方向，也不能验收肘与腕平行。",
        "- **绝对基准**：缺少CAD—相机注册、已验证的关节零位/几何、轴线上物理基准及原HOME固定TCP测量。单轴最近点仅满足a·c=0，沿轴原点仍不可辨识，不是腕中心。多轴非平行也不自动生成T_base_cam/T_Wr_TCP；两者保持null。夹爪全程2510tick，不是已定义的原HOME参考2514tick，不能由本批闭合原HOME TCP。",
        "", "## 交接与复现", "",
        "记录中的最新故障为ID14反向stalled event2且停止已验证；本分析未查询设备当前状态、未恢复或追加采样。设备协调、现场刚性/固定安装证据以及后续激励由主agent处理。当前数据已能提供底座和腕部的候选方向约束，不能宣布CAD轴、完整FK或TCP实测验收通过。", "",
        "新增脚本只读取保存文件并调用既有离线模块，不导入采集/运动/FK实现。真实运行断言核验8窗口、24帧、6严格配对、22排除对、全部不可升级为实测轴；既有模块、测试代码与最终测试日志SHA保持不变。", "",
        "```powershell", "& 'D:/orbbec-gemini2/.venv/Scripts/python.exe' -B analyze_real_session.py", "```", "",
        "同名JSON保留完整原始来源、窗口检查、每对估计、全部排除原因、固定轴训练/留出拒绝诊断。写入仅限本axis_identification目录；没有提交或推送。", "",
    ]
    (OUTPUT / "real-session-diagnostic.md").write_text("\n".join(lines), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
