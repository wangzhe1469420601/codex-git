"""Shared motion planning, Chinese command parsing and teaching records.

This module contains no serial transport.  A real-device controller owns the
execution step, while this module keeps coordinate conventions and records
consistent across the web UI, CLI and Codex/MCP adapters.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

import numpy as np

from . import kinematics as k


JOINT_NAMES = {"底座": "base", "肩部": "shoulder", "主肩": "shoulder",
               "从肩": "shoulder", "肘部": "elbow", "腕部": "wrist"}
JOINT_INDEX = {"base": 0, "shoulder": 1, "elbow": 2, "wrist": 3}
STAGES = {"S": "起始位", "A": "预接近位", "D": "对准位", "C": "夹紧位",
          "H": "保持位", "L": "抬升位", "E": "结束位"}
_NUMBER = r"[-+]?\d+(?:\.\d+)?"


@dataclass(frozen=True)
class CartesianPlan:
    """A B-frame straight-line plan with constant pitch."""

    points_q: tuple[tuple[float, float, float, float], ...]
    target_xyz: tuple[float, float, float]
    pitch_deg: float


def plan_cartesian(q_start: Iterable[float], target_xyz: Iterable[float],
                   pitch_deg: float = 0.0, spacing_mm: float = 5.0) -> CartesianPlan:
    """Plan a B-frame TCP line while keeping pitch constant."""
    start = np.asarray(k._vector(q_start, 4), dtype=float)
    target = np.asarray(k._vector(target_xyz, 3), dtype=float)
    if not np.isfinite(spacing_mm) or spacing_mm <= 0:
        raise ValueError("invalid_spacing")
    origin = np.asarray(k.fk(start)[:3], dtype=float)
    distance = float(np.linalg.norm(target - origin))
    count = max(1, int(np.ceil(distance / spacing_mm)))
    points = []
    for i in range(1, count + 1):
        xyz = origin + (target - origin) * (i / count)
        q = k.ik([*xyz, float(pitch_deg)], start if not points else points[-1])
        points.append(tuple(float(x) for x in q))
    return CartesianPlan(tuple(points), tuple(float(x) for x in target), float(pitch_deg))


def _float(value: str) -> float:
    return float(value)


def parse_natural_language(text: str, *, teach_points: dict[str, dict[str, Any]] | None = None) -> dict[str, Any]:
    """Parse the supported Chinese motion vocabulary into structured actions."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("empty_command")
    source = text.strip()
    if "停止" in source or source in {"急停", "停"}:
        return {"actions": [{"type": "stop"}], "source_text": source}
    if "张开" in source:
        return {"actions": [{"type": "gripper", "mode": "open"}], "source_text": source}
    if "闭合" in source or "夹紧" in source:
        return {"actions": [{"type": "gripper", "mode": "close"}], "source_text": source}
    for stage, label in STAGES.items():
        if stage in source and ("抓取点" in source or "示教点" in source or "移动到" in source):
            return {"actions": [{"type": "teach_point", "stage": stage, "label": label}], "source_text": source}

    xyz = re.search(r"x\s*=\s*(%s)\s*[,，]\s*y\s*=\s*(%s)\s*[,，]\s*z\s*=\s*(%s)" % (_NUMBER, _NUMBER, _NUMBER), source, re.I)
    if xyz:
        pitch = re.search(r"俯仰(?:角)?\s*(?:为|=)?\s*(%s)\s*度" % _NUMBER, source)
        return {"actions": [{"type": "cartesian_absolute", "frame": "B",
                              "target_mm": [_float(xyz.group(i)) for i in range(1, 4)],
                              "pitch_deg": float(pitch.group(1)) if pitch else 0.0}],
                "source_text": source}

    direction = re.search(r"沿?(?:基座|基底)?\s*([XYZ])\s*(正|负)方向(?:移动|抬高|下降)?\s*(%s)\s*(毫米|mm)" % _NUMBER, source, re.I)
    if direction:
        axis = "XYZ".index(direction.group(1).upper())
        sign = 1 if direction.group(2) == "正" else -1
        delta = [0.0, 0.0, 0.0]
        delta[axis] = sign * _float(direction.group(3))
        return {"actions": [{"type": "cartesian_relative", "frame": "B", "delta_mm": delta,
                              "pitch_deg": 0.0}], "source_text": source}

    joint = re.search(r"(底座|肩部|主肩|从肩|肘部|腕部)\s*(向左|向右|抬高|下降|增加|减少|正向|反向)?\s*(%s)?\s*度?" % _NUMBER, source)
    if joint and joint.group(3):
        name = JOINT_NAMES[joint.group(1)]
        value = _float(joint.group(3))
        direction_word = joint.group(2) or "增加"
        sign = -1 if direction_word in {"向左", "向下", "下降", "减少", "反向"} else 1
        return {"actions": [{"type": "joint_relative", "joint": name,
                              "delta_deg": sign * value}], "source_text": source}

    raise ValueError("unsupported_natural_language")


class TeachingStore:
    """Append-only JSONL store for real feedback teaching points."""

    def __init__(self, path: str | Path):
        self.path = Path(path)

    def append(self, stage: str, state: dict[str, Any], *, label: str | None = None,
               source_text: str | None = None) -> dict[str, Any]:
        stage = stage.upper()
        if stage not in STAGES:
            raise ValueError("invalid_stage")
        ticks = state.get("ticks")
        q = state.get("q")
        pose = state.get("pose")
        if not (isinstance(ticks, list) and len(ticks) == 6 and isinstance(q, list) and len(q) == 4
                and isinstance(pose, list) and len(pose) >= 4):
            raise ValueError("feedback_required")
        item = {
            "stage": stage, "label": label or STAGES[stage],
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "frame": "B", "position_b_mm": [float(x) for x in pose[:3]],
            "pitch_deg": float(pose[3]), "joint_deg": [float(x) for x in q],
            "encoder_ticks": [int(x) for x in ticks],
            "gripper_tick": int(ticks[5]),
            "coordinate_source": "nominal_cad_model",
            "hardware_position_verified": bool(state.get("hardware_position_verified", False)),
            "compensation_table_id": state.get("compensation_table_id") or state.get("board_compensation", {}).get("table_id"),
            "compensation_rule_id": state.get("compensation_rule_id") or state.get("board_compensation", {}).get("matched_rule_ids"),
            "compensation_before": state.get("compensation_before"),
            "compensation_after": state.get("compensation_after") or state.get("board_compensation", {}).get("applied_offsets"),
            "source_text": source_text,
            "raw_state": state,
        }
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n")
        return item

    def load(self) -> list[dict[str, Any]]:
        if not self.path.exists():
            return []
        return [json.loads(line) for line in self.path.read_text(encoding="utf-8").splitlines() if line.strip()]
