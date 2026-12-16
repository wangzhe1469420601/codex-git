"""Minimal stdio MCP adapter for the real-device control service.

The adapter delegates all validation and motion execution to the local HTTP
control service. It never opens a serial port itself.
"""
from __future__ import annotations

import json
import sys
from uuid import uuid4

from . import Arm


TOOLS = [
    ("arm_status", "读取真实机械臂状态", {}),
    ("arm_command", "解析并执行中文运动指令", {"text": {"type": "string"}}),
    ("arm_joint_move", "执行四关节绝对角度运动", {"q": {"type": "array"}}),
    ("arm_cartesian_move", "执行基底 B 坐标直线运动", {"target_mm": {"type": "array"}, "pitch_deg": {"type": "number"}}),
    ("arm_cartesian_jog", "执行基底 B 坐标连续移动", {"v": {"type": "array"}}),
    ("arm_gripper", "设置夹爪目标 tick", {"tick": {"type": "integer"}}),
    ("arm_stop", "停止真实机械臂", {}),
    ("teach_record", "记录当前真实示教点", {"stage": {"type": "string"}, "label": {"type": "string"}}),
    ("teach_list", "读取示教点列表", {}),
    ("teach_export", "导出示教点 JSONL 数据", {}),
]


def response(request_id, result=None, error=None):
    packet = {"jsonrpc": "2.0", "id": request_id}
    packet["error" if error else "result"] = error or result
    return packet


def handle(request, arm):
    method = request.get("method")
    request_id = request.get("id")
    if method == "initialize":
        return response(request_id, {"protocolVersion": "2024-11-05", "capabilities": {"tools": {}}, "serverInfo": {"name": "roarm-teaching", "version": "0.1.0"}})
    if method == "notifications/initialized":
        return None
    if method == "tools/list":
        return response(request_id, {"tools": [{"name": n, "description": d, "inputSchema": {"type": "object", "properties": p}} for n, d, p in TOOLS]})
    if method != "tools/call":
        return response(request_id, error={"code": -32601, "message": "method_not_found"})
    params = request.get("params") or {}
    name = params.get("name")
    args = params.get("arguments") or {}
    try:
        if name == "arm_status": result = arm.status()
        elif name == "arm_command": result = arm.command(args["text"])
        elif name == "arm_joint_move": result = arm.joint_move(args["q"])
        elif name == "arm_cartesian_move": result = arm.cartesian_move(args["target_mm"], args.get("pitch_deg", 0.0))
        elif name == "arm_cartesian_jog": result = arm.jog_tcp(*args["v"], frame="B")
        elif name == "arm_gripper": result = arm.grip(args["tick"])
        elif name == "arm_stop": result = arm.stop()
        elif name == "teach_record": result = arm.teach_record(args["stage"], args.get("label"), args.get("source_text"))
        elif name == "teach_list": result = arm.teach_list()
        elif name == "teach_export": result = arm.teach_export()
        else: return response(request_id, error={"code": -32602, "message": "unknown_tool"})
        return response(request_id, {"content": [{"type": "text", "text": json.dumps(result, ensure_ascii=False)}]})
    except (KeyError, TypeError, ValueError, OSError) as exc:
        return response(request_id, error={"code": -32000, "message": str(exc)})


def main():
    arm = Arm()
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            packet = handle(json.loads(line), arm)
            if packet is not None:
                sys.stdout.write(json.dumps(packet, ensure_ascii=False) + "\n")
                sys.stdout.flush()
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            sys.stdout.write(json.dumps(response(None, error={"code": -32700, "message": str(exc)}), ensure_ascii=False) + "\n")
            sys.stdout.flush()


if __name__ == "__main__":
    main()
