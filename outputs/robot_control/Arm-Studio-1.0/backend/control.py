"""Independent control-session, diagnostic and path execution service."""
from __future__ import annotations

from collections import deque
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import secrets
import threading
import time

from .kinematics import (AXES, LABELS, IDS, LEADERS, TICK_DEG, Geometry,
                         finite, point3, to_ticks, from_ticks, validate_angles,
                         cartesian_plan, segment_distance, MANUAL_BOUNDS, MANUAL_PROFILE, ANGLE_CONVENTION, ENVELOPE_FIRMWARE, ENVELOPE_FIRMWARES, SUPPLY_FIRMWARE)
from .transport import (SerialLink, FirmwareClient, DeviceError, ContinuousCancelled,
                        assert_ready, assert_held, assert_startup_hold_candidate,
                        validate_hardware_target, manual_bounds, assert_manual_pose, assert_fresh, manual_motion_session, assert_manual_hold_candidate)
from . import initial_position, startup_home
from .angle_control import AngleControl


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def control_issue(snapshot):
    if not snapshot or (snapshot["state"] in {"ready", "moving"} and not snapshot["paused"]):
        return None
    code = snapshot.get("reason") or snapshot["state"]
    can_recover = False
    try:
        assert_startup_hold_candidate(snapshot)
        can_recover = True
    except DeviceError:
        pass
    manual_recovery = False
    try:
        assert_manual_hold_candidate(snapshot)
        manual_recovery = True
    except DeviceError:
        pass
    explanations = {
        "servos_not_stationary": ("上电静止检查未通过，控制尚未就绪", "主板保留了此前静止检查失败的状态；该原因不等于舵机此刻仍在运动。"),
        "position_unstable_before_hold": ("上电保持前的位置稳定检查未通过", "主板检测到位置变化，尚未完成保持初始化。"),
        "waiting_for_stable_supply": ("正在等待动力电源稳定", "尚未启动回位；供电进入正常范围并连续稳定后，才执行本次上电回位。"),
        "startup_supply_out_of_range": ("供电检查未通过，自动回位未完成", "主板保留了供电异常状态。当前电压恢复正常不会自动重试动作。"),
        "inactive_joint_moved": ("未操作关节偏离目标，动作已停止", "请核对下面的关节和偏差；这与固件是否支持持续控制无关。"),
        "manual_session_end_position_deviation": ("手动操作已结束，整机位置核对未通过", "操作过程中的位置偏差在结束时统一检查；扭矩保持开启，未自动回位或重试。"),
        "arrival_timeout_no_retry": ("上一次动作到位超时，主板已锁定", "需要核对目标与实际位置及负载；程序不会自动重试或清除这个故障。"),
        "position_changed_while_holding": ("保持期间位置偏离目标，主板已锁定", "实际位置超过保持容差，需要核对舵机参数与负载；程序不会自动清除故障或重设保持起点。"),
        "hold_settling_timeout_no_retry": ("当前位置保持未能通过稳定检查", "本次保持没有确认成功，已停止；请检查反馈，不会自动重试。"),
        "paused_torque_unchanged": ("主板处于暂停状态", "暂停不会自动释放扭矩；需要核对当前控制状态。"),
    }
    title, detail = explanations.get(code, ("主板尚未就绪，关节控制已锁定", "请读取一次反馈并核对故障原因。"))
    if (snapshot.get('startup_home_phase')=='fault' and snapshot.get('startup_stop_writes')==1
            and snapshot.get('startup_stop_verified') is True and snapshot.get('startup_home_failure')==code):
        title = '已停稳，回位未完成'
        diagnostic = snapshot.get('startup_diagnostic') or {}
        ident = diagnostic.get('axis_id')
        detail = f'回位故障为 {code}。'
        if ident in IDS:
            detail += f' 首次故障关节 ID {ident}。'
            if diagnostic.get('fault_ticks') is not None:
                detail += f" 故障时位置 {diagnostic['fault_ticks']} tick。"
    first_fault = startup_home.health_message(snapshot.get('startup_diagnostic'))
    if code == 'startup_supply_out_of_range':
        fault_power = (snapshot.get('startup_diagnostic') or {}).get('fault_power_mv')
        current_power = snapshot.get('startup_power_mv')
        if type(fault_power) is int and fault_power >= 0:
            detail += f' 首次故障电压 {fault_power/1000:.3f} V。'
        else:
            detail += ' 当前主板没有保存故障瞬间电压。'
        if type(current_power) is int and current_power >= 0:
            detail += f' 最近采样电压 {current_power/1000:.3f} V。'
        if snapshot.get('firmware') != SUPPLY_FIRMWARE:
            detail += ' 此供电故障的明确保持接管需要配套主板 0.3.15。'
    if first_fault:
        detail += ' ' + first_fault
    deviations = []
    for motor in snapshot["servos"]:
        error = abs(motor["position_ticks"] - motor["goal_ticks"])
        if error > (8 if snapshot.get('firmware') in startup_home.REAL_FEEDBACK_FIRMWARES else 4):
            index = 1 if motor["id"] == 13 else LEADERS.index(motor["id"])
            deviations.append({"id": motor["id"], "label": LABELS[index],
                               "position_ticks": motor["position_ticks"], "goal_ticks": motor["goal_ticks"],
                               "error_ticks": error, "error_deg": round(error * TICK_DEG, 4)})
    if code in {"arrival_timeout_no_retry", "position_changed_while_holding", "inactive_joint_moved", "manual_session_end_position_deviation"} and deviations:
        detail += " " + "；".join(f"{item['label']} ID {item['id']}：目标 {item['goal_ticks']} tick，实际 {item['position_ticks']} tick，误差 {item['error_ticks']} tick（{item['error_deg']:.3f}°）" for item in deviations) + "。"
    off = [motor["id"] for motor in snapshot["servos"] if motor["torque_enabled_raw"] == 0]
    if len(off) == 6:
        detail += " 最近一次反馈：六只舵机扭矩均关闭。"
    elif off:
        detail += " 最近一次反馈中扭矩关闭的舵机 ID：" + "、".join(map(str, off)) + "。"
    if code == 'observed_envelope_exceeded':
        title = '旧保持范围已越过，控制已停止'
        detail = ('当前位置需通过健康、扭矩、静止和绝对限位检查，再明确恢复保持并开始全范围控制。'
                  if snapshot.get('firmware') in ENVELOPE_FIRMWARES else
                  '当前主板不支持此故障的显式恢复，请先升级到配套 0.3.14；不会清除旧板故障或发送动作。')
    if can_recover:
        detail += " 当前符合上电保持恢复的初步条件；确认后会重新连续检查静止状态，再在当前位置开启保持扭矩。"
    if manual_recovery:
        detail += ' 可以确认恢复当前位置保持并重新控制；已有保持起点会保留，首次接管会建立当前位置基准，不重放刚才的运动。'
    return {"code": code, "title": title, "detail": detail,
            "can_recover_startup_hold": can_recover, "can_recover_manual_hold": manual_recovery, "deviations": deviations}


class ControlService(AngleControl):
    def __init__(self, root: Path):
        self.root = Path(root)
        self._profile = json.loads((self.root / "profiles/robot.json").read_text(encoding="utf-8"))
        self._example = json.loads((self.root / "profiles/example-geometry.json").read_text(encoding="utf-8"))
        self._state_lock = threading.RLock()
        self._operation = threading.Lock()
        self._cancel = threading.Event()
        self._epoch = 0
        self._closed = False
        self._ending = False
        self._clock = time.monotonic
        self._press = None
        self._used_presses = set()
        self._continuous_thread = None
        self._continuous = {"active": False, "axis": None, "direction": 0,
                            "stopping": False, "reason": "idle"}
        self._simulation_origins = None
        self._simulation_pair_sum = 4096
        self._manual_range_enabled = False
        self._simulation_wide_adjusted = False
        self._sample_wait = time.sleep
        self._mode = "simulation"
        self._port = "COM3"
        self._session_id = None
        self._owner = None
        self._client = None
        self._capabilities = None
        self._startup_home = None
        self._continuous_error = None
        self._snapshot = None
        self._angles = validate_angles((0, 25, 65, 90, 150))
        self._busy = False
        self._state = "ready"
        self._message = "离线模拟已就绪；未连接机械臂"
        self._torque = True
        self._torque_verified = True
        self._feedback_at = None
        self._diagnostics = None
        self._events = deque(maxlen=60)
        self._plans = {}
        self._execution = {"running": False, "completed": 0, "total": 0}
        self._geometry_verified = False
        self._profile_revision = 0
        self._device_identity = initial_position.device_identity(self._profile)
        self._initial_position, self._initial_position_message = initial_position.load_record(
            self.root,self._mode,self._device_identity)
        self._angle_init()
        self.client_factory = lambda port, profile: FirmwareClient(SerialLink(port, profile))
        self._event("simulation_ready", "Simulation started without opening serial hardware")
        saved_profile = self.root / "data/installed-geometry.json"
        if saved_profile.is_file():
            try:
                stored = json.loads(saved_profile.read_text(encoding="utf-8"))
                keys = {"upper_a_mm", "upper_b_mm", "forearm_a_mm", "forearm_b_mm", "tool_a_mm", "tool_b_mm", "floor_z_mm", "verification", "bottle_dimensions_mm"}
                self._set_profile({"profile": {k: v for k, v in stored.items() if k in keys}})
            except Exception as exc:
                self._event("stored_profile_rejected", str(exc))
                self._message = "已忽略无效的已保存工具参数；实机 XYZ 保持锁定"

    def _event(self, name, message):
        with self._state_lock:
            self._events.append({"time": utc_now(), "event": name, "message": str(message)})

    def _model(self):
        return Geometry.from_profile(self._example if self._mode == "simulation" else self._profile)

    def _handshake(self, client):
        # Cache verified capabilities for display, independently of serial ownership.
        with self._state_lock:
            self._capabilities = None
        capability = client.handshake()
        board=getattr(client,'startup_home_status',None)
        if board and board['profile']['device_profile']!=self._device_identity:
            raise DeviceError('Startup home device profile does not match this arm')
        self._startup_home=deepcopy(board)
        with self._state_lock:
            self._capabilities = dict(build=capability['build'],
                continuous_supported=bool(getattr(client,'continuous_supported',False)),
                manual_range_supported=bool(getattr(client,'manual_range_supported',False)),
                pose_control_supported=bool(getattr(client,'pose_control_supported',False)),
                full_range_entry_supported=bool(getattr(client,'full_range_entry_supported',False)))
        return capability

    def _supports(self, name):
        return self._mode=='simulation' or bool(
            getattr(self._client,name,False) if self._client else (self._capabilities or {}).get(name))

    def _motion_warning(self, snapshot):
        if not snapshot or not manual_motion_session(snapshot) or snapshot['state']=='fault':
            return None
        axis=snapshot.get('continuous_axis',-1)
        active=({12,13} if axis==1 else {LEADERS[axis]}) if snapshot.get('continuous_active') and 0<=axis<5 else set()
        offsets=[m for m in snapshot['servos'] if m['id'] not in active
                 and abs(m['position_ticks']-m['goal_ticks'])>4]
        if not offsets:
            return None
        return '手动操作中，位置偏差将在结束时统一核对：'+'；'.join(
            f"ID {m['id']} 偏差 {m['position_ticks']-m['goal_ticks']} tick" for m in offsets)+'。'

    def _accept_snapshot(self, snapshot):
        by_id = {m["id"]: m for m in snapshot["servos"]}
        with self._state_lock:
            self._snapshot = deepcopy(snapshot)
            if snapshot.get('firmware') in startup_home.FIRMWARES:
                self._startup_home=startup_home.metadata(snapshot)
            if not snapshot.get('manual_range_enabled'):
                self._manual_range_enabled = False
            self._angles = tuple(from_ticks(i, by_id[servo_id]["position_ticks"]) for i, servo_id in enumerate(LEADERS))
            self._torque = all(m["torque_enabled_raw"] == 1 for m in by_id.values())
            self._torque_verified = True
            self._feedback_at = time.monotonic()
            self._state = snapshot["state"]
            self._message = snapshot.get("reason") or ("设备反馈已更新" if self._state == "ready" else self._state)

    def status(self):
        with self._state_lock:
            angles = self._angles
            mode = self._mode
            snapshot = deepcopy(self._snapshot)
            by_id = {m["id"]: m for m in snapshot["servos"]} if snapshot else {}
            manual_range = self._manual_status()
            rows = []
            for i, key in enumerate(AXES):
                ids = [12, 13] if i == 1 else [LEADERS[i]]
                known = mode == "simulation" or bool(by_id)
                torque = True if mode == "simulation" else (
                    all(by_id[servo_id]["torque_enabled_raw"] == 1 for servo_id in ids) if by_id else None)
                rows.append({"key": key, "label": LABELS[i], "servo_ids": ids,
                             "angle_deg": round(angles[i], 4) if known else None,
                             "ticks": (by_id[LEADERS[i]]['position_ticks'] if by_id else to_ticks(i, angles[i])) if known else None,
                             "torque_enabled": torque, "simulated": mode == "simulation"})
            try:
                model = self._model()
                position, pitch = model.forward(angles)
                chain = model.chain(angles)
            except ValueError:
                position, pitch, chain = None, None, []
            if mode == "hardware" and (not by_id or not self._geometry_verified):
                position, pitch, chain = None, None, []
            issue = control_issue(snapshot) if mode == 'hardware' else None
            if mode == 'hardware' and not issue and self._continuous_error:
                issue = dict(code='control_session_released', title='控制会话已释放，可重新开始控制',
                    detail=self._continuous_error, can_recover_startup_hold=False, can_recover_manual_hold=False, deviations=[])
            return {
                "mode": mode, "connected": self._session_id is not None,
                "port": self._port, "firmware": snapshot.get("firmware") if snapshot else (self._capabilities or {}).get("build"),
                "session_id": self._session_id, "owner": self._owner,
                "torque_enabled": self._torque, "torque_verified": self._torque_verified,
                "state": self._state, "busy": self._busy, "message": self._message,
                "capabilities_known": mode == "simulation" or self._capabilities is not None,
                "continuous_supported": self._supports("continuous_supported"),
                "full_range_entry_supported": self._supports("full_range_entry_supported"),
                "manual_fault": deepcopy((snapshot or {}).get("manual_fault")),
                "motion_warning": self._motion_warning(snapshot),
                "continuous": dict(self._continuous),
                "angle_control": self._angle_status(),
                "manual_range": manual_range,
                "startup_home": startup_home.display_status(mode, self._startup_home,
                    self._initial_position, self._capabilities is not None),
                "initial_position": deepcopy(self._initial_position),
                "initial_position_message": self._initial_position_message,
                "initial_target": {"shoulder": 90, "elbow": 90},
                "narrow_motion_available": self._inside_narrow_envelope(),
                "motion_ready": bool(self._session_id and not self._busy and not self._ending and not self._angle_fault and self._state == "ready"
                                     and self._torque and self._torque_verified
                                     and (not manual_range['firmware_enabled'] or manual_range['enabled'])
                                     and (manual_range['enabled'] or ((snapshot or {}).get("firmware") not in ENVELOPE_FIRMWARES and self._inside_narrow_envelope()))
                                     and (mode == "simulation" or snapshot and not snapshot["paused"])),
                "control_issue": issue,
                "servo_feedback": deepcopy(snapshot["servos"]) if snapshot else [],
                "axes": rows, "position_mm": list(position) if position else None,
                "pitch_deg": pitch, "arm_points_mm": chain,
                "geometry_verified": self._geometry_verified if mode == "hardware" else False,
                "geometry_source": "simulation_example" if mode == "simulation" else "installed_profile",
                "xyz_available": mode == "simulation" or self._geometry_verified,
                "feedback_age_ms": round((time.monotonic() - self._feedback_at) * 1000) if self._feedback_at else None,
                "limits": {"max_jog_deg": 10.0 if mode == "simulation" else 10 * TICK_DEG,
                           "speed_min_deg_s": 0.1 if mode == "simulation" else 20 * TICK_DEG,
                           "speed_max_deg_s": 45.0 if mode == "simulation" else 100 * TICK_DEG,
                           "native_hold_envelope_deg": None if mode == "simulation" else 32 * TICK_DEG,
                           "continuous_hold_envelope_deg": None if manual_range['enabled'] else 32 * TICK_DEG,
                           "continuous_speed_min_deg_s": 20 * TICK_DEG,
                           "continuous_speed_max_deg_s": 100 * TICK_DEG,
                           "collision_model": "floor_clearance_only", "bottle_dimensions_mm": self._profile.get("bottle_dimensions_mm")},
                "execution": dict(self._execution), "diagnostics": deepcopy(self._diagnostics),
                "events": list(self._events)[-30:],
            }

    def _session(self, payload):
        if not self._session_id or payload.get("session_id") != self._session_id:
            raise ValueError("当前控制会话不存在或不匹配，请先开始控制")

    def capture_epoch(self):
        """Capture when work is submitted, not when a queued worker begins."""
        with self._state_lock:
            return self._epoch

    def command(self, action, payload, expected_epoch=None):
        if not isinstance(payload, dict):
            raise ValueError("Command payload must be an object")
        if action in ("jog_start", "jog_keepalive", "jog_stop"):
            return self._continuous_command(action, payload, expected_epoch)
        if action == "stop":
            with self._state_lock:
                self._epoch += 1
                self._cancel.set()
                self._cancel_press("global_stop")
                self._message = "已取消后续路径段；保持扭矩，不自动返回"
            self._event("stop_requested", "Future steps cancelled; no torque release requested")
            if (self._mode=='hardware' and not self._continuous['active'] and not self._execution['running']
                    and (not self._session_id or self._startup_home)):
                self._stop_autonomous_home()
            return self.status()
        handlers = {"mode": self._set_mode, "diagnose": self._diagnose, "begin": self._begin,
                    "end": self._end, "disconnect": self._end, "refresh": self._refresh,
                    "manual_range_enable": self._manual_enable, "manual_range_disable": self._manual_disable,
                    "initial_save": self._initial_save, "saved_home": self._saved_home,
                    "angle_move": self._angle_move, "safe_pose_save": self._safe_pose_save,
                    "safe_reset": self._safe_reset,
                    "plan": self._plan, "execute": self._execute, "profile": self._set_profile}
        if action not in handlers:
            raise ValueError("Unknown control action")
        if expected_epoch is not None and (type(expected_epoch) is not int or expected_epoch < 0):
            raise ValueError("Invalid internal job epoch")
        if action in ("end", "disconnect"):
            with self._state_lock:
                self._session(payload)
                if expected_epoch is not None and expected_epoch != self._epoch:
                    raise ValueError("Queued operation was cancelled before starting")
                self._epoch += 1
                self._cancel.set()
                self._ending = True
                self._cancel_press("session_end")
            # Once accepted, cleanup still runs if another stop arrives while
            # waiting for the bounded in-flight operation to finish.
            expected_epoch = None
            acquired = self._operation.acquire(timeout=20)
        else:
            acquired = self._operation.acquire(blocking=False)
        if not acquired:
            raise ValueError("另一项操作正在进行；界面和相机可继续使用")
        with self._state_lock:
            self._busy = True
            stale_request = expected_epoch is not None and expected_epoch != self._epoch
            # Matching the submission generation and clearing an old stop are
            # atomic with stop's generation increment and cancellation signal.
            if stale_request:
                self._cancel.set()
            elif action in ("begin", "execute", "manual_range_enable", "initial_save", "saved_home", "angle_move", "safe_reset", "safe_pose_save"):
                self._cancel.clear()
        try:
            if self._closed:
                raise ValueError("Control service has stopped")
            if self._ending and action not in ("end", "disconnect"):
                raise ValueError("Control session is ending")
            if stale_request:
                raise ValueError("Queued operation was cancelled before starting")
            if action in ("plan", "execute", "angle_move", "safe_reset", "saved_home",
                          "safe_pose_save", "initial_save", "manual_range_enable"):
                self._require_motion_unlocked()
            result = handlers[action](payload)
        except Exception as exc:
            with self._state_lock:
                self._message = str(exc)
            self._event("operation_failed", str(exc))
            raise
        finally:
            with self._state_lock:
                self._busy = False
                self._execution["running"] = False
                if self._mode == "simulation" and self._state == "moving":
                    self._state = "ready"
            self._operation.release()
        if isinstance(result, dict) and "axes" in result:
            result.update(self.status())
        return result

    def request_end(self, payload):
        """Cancel on HTTP arrival, before cleanup waits for a job or serial I/O."""
        with self._state_lock:
            if not self._session_id or payload.get("session_id") != self._session_id:
                return False  # Legacy end reports bad sessions through its job.
            self._ending = True
            self._epoch += 1
            self._cancel.set()
            self._cancel_press("session_end")
            return True

    def _cancel_press(self, reason):
        # Called under the state lock, never waits for the serial worker.
        if self._press and not self._press["cancelled"]:
            self._press["cancelled"] = True
            self._continuous.update(stopping=True, reason=reason)
            self._press["wake"].set()

    def _press_live(self, press):
        with self._state_lock:
            if (self._press is not press or press["cancelled"] or self._closed or self._ending
                    or press["epoch"] != self._epoch or press["session"] != self._session_id):
                return False
            if self._clock() >= press["deadline"]:
                self._cancel_press("lease_timeout")
                return False
            return True

    def _continuous_command(self, action, payload, expected_epoch=None):
        with self._state_lock:
            self._session(payload)
            identifier = payload.get("press_id")
            if (not isinstance(identifier, str) or not 1 <= len(identifier) <= 128
                    or not identifier.isascii() or any(c.isspace() for c in identifier)):
                raise ValueError("A fresh bounded press identifier is required")
            key = hashlib.sha256(identifier.encode("ascii")).digest()
            press = self._press
            matching = press is not None and press["key"] == key
            if action == "jog_keepalive":
                accepted = matching and self._press_live(press)
                if accepted:
                    press["deadline"] = self._clock() + .350
                return {"accepted": bool(accepted), "continuous": dict(self._continuous)}
            if action == "jog_stop":
                # Remember even an unknown release: HTTP requests can arrive
                # in reverse order. Never evict tombstones within a session.
                if key not in self._used_presses and len(self._used_presses) < 4096:
                    self._used_presses.add(key)
                if matching:
                    self._cancel_press("released")
                return {"accepted": matching, "continuous": dict(self._continuous)}
            self._require_motion_unlocked()
            if self._closed or self._ending:
                raise ValueError("Control session is ending")
            if expected_epoch is not None and expected_epoch != self._epoch:
                raise ValueError("Queued operation was cancelled before starting")
            if key in self._used_presses:
                raise ValueError("Press was already used or released; use a fresh physical press")
            if len(self._used_presses) >= 4096:
                raise ValueError("Press history is full; end and explicitly begin a new session")
            self._used_presses.add(key)
            if not self.status()["continuous_supported"]:
                raise ValueError("Continuous control requires verified firmware 0.3.5 capabilities")
            if not self.status()["motion_ready"]:
                raise ValueError("Control is not ready for a continuous press")
            axis, direction = payload.get("axis"), payload.get("direction")
            if axis not in AXES or type(direction) is not int or direction not in (-1, 1):
                raise ValueError("Continuous control requires a valid axis and direction")
            speed = finite(payload.get("speed_deg_s"), "continuous speed")
            if not 20 * TICK_DEG <= speed <= 100 * TICK_DEG:
                raise ValueError("Continuous speed must be between 20 and 100 ticks per second")
            if (self._mode == "simulation" and not self._manual_range_enabled
                    and abs(self._angles[AXES.index(axis)] - self._simulation_origins[AXES.index(axis)]) > 32 * TICK_DEG + 1e-9):
                raise ValueError("Current simulation position exceeds the original continuous envelope")
            if not self._operation.acquire(blocking=False):
                raise ValueError("Another control operation is in progress")
            # Reserve the operation and invalidate previously queued work
            # before starting the thread. Release can now cancel this object.
            self._epoch += 1
            self._cancel.clear()
            self._plans.clear()
            self._busy = True
            press = {"key": key, "session": self._session_id, "epoch": self._epoch,
                     "axis": AXES.index(axis), "direction": direction, "speed": round(speed / TICK_DEG),
                     "deadline": self._clock() + .350, "cancelled": False, "wake": threading.Event()}
            self._press = press
            self._continuous = {"active": True, "axis": axis, "direction": direction,
                                "stopping": False, "reason": "pending"}
        try:
            self._launch_continuous(press)
        except Exception:
            with self._state_lock:
                self._press = None
                self._busy = False
                self._continuous.update(active=False, stopping=False, reason="worker_start_failed")
                self._operation.release()
            raise ValueError("Continuous worker could not start") from None
        return {"accepted": True, "continuous": dict(self._continuous)}

    def _launch_continuous(self, press):
        self._continuous_thread = threading.Thread(target=self._run_continuous, args=(press,),
                                                   name="arm-continuous", daemon=True)
        self._continuous_thread.start()

    def _wait_continuous(self, press, seconds):
        with self._state_lock:
            remaining = press["deadline"] - self._clock()
        press["wake"].wait(max(0, min(seconds, remaining)))

    def _run_continuous(self, press):
        client = self._client
        before_start = client.command_counts.get("530", 0) if client else 0
        failed = False
        failure_detail = None
        try:
            if not self._press_live(press):
                return
            if client:
                expected = next(m["position_ticks"] for m in self._snapshot["servos"]
                                if m["id"] == LEADERS[press["axis"]])
                sent_at = self._clock()
                current = client.continuous_start(press["axis"], press["direction"], press["speed"], expected,
                                                   lambda: not self._press_live(press))
                self._accept_snapshot(current)
                while current["continuous_active"] and self._press_live(press):
                    with self._state_lock:
                        if not press["cancelled"]:
                            self._continuous["reason"] = "running"
                    self._wait_continuous(press, .100 - (self._clock() - sent_at))
                    if not self._press_live(press):
                        break
                    sent_at = self._clock()
                    current = client.continuous_keepalive(lambda: not self._press_live(press))
                    self._accept_snapshot(current)
                if not current["continuous_active"]:
                    with self._state_lock:
                        self._continuous["reason"] = current.get("continuous_reason") or "firmware_stopped"
                    if current["state"] == "fault":
                        raise DeviceError("Continuous firmware reported a fault")
            else:
                previous = self._clock()
                while self._press_live(press):
                    self._wait_continuous(press, .025)
                    with self._state_lock:
                        if not self._press_live(press):
                            break
                        now = self._clock()
                        index = press["axis"]
                        angles = list(self._angles)
                        desired = angles[index] + press["direction"] * press["speed"] * TICK_DEG * (now - previous)
                        lower,upper = self._continuous_limits(index)
                        angles[index] = max(lower, min(upper, desired))
                        angles = validate_angles(angles)
                        if not self._manual_range_enabled:
                            self._model().check_pose(angles)
                        self._angles = angles
                        if self._manual_range_enabled:
                            self._simulation_wide_adjusted=True
                        self._state = "moving"
                        self._continuous["reason"] = "running"
                        previous = now
                        if angles[index] <= lower+1e-9 or angles[index] >= upper-1e-9:
                            self._cancel_press("boundary")
        except ContinuousCancelled:
            pass
        except Exception as exc:
            # Cancellation checked during start/heartbeat preparation is a
            # normal stop. A failed serial request still requires verification.
            if client and (client.snapshot is None or client.command_counts.get("530", 0) > before_start):
                failed = True
            elif self._press_live(press):
                failed = True
            if failed:
                failure_detail = str(exc) if isinstance(exc, DeviceError) else type(exc).__name__
                self._event("continuous_failed", failure_detail + "; no motion retry")
        finally:
            if client and client.command_counts.get("530", 0) > before_start:
                try:
                    current = client.continuous_stop()
                    if current:
                        self._accept_snapshot(current)
                except Exception as exc:
                    failed = True
                    self._torque_verified = False
                    failure_detail = str(exc) if isinstance(exc, DeviceError) else type(exc).__name__
                    self._event("continuous_stop_unverified", failure_detail + "; firmware watchdog required")
            if failed and client:
                # The worker owns the operation lock. Close once after bounded
                # read-only/end-audit cleanup; never replay a motion or stop write.
                self._end({'session_id': self._session_id})
            with self._state_lock:
                if failed:
                    self._state = self._snapshot["state"] if self._snapshot and self._torque_verified else "fault"
                    self._continuous["reason"] = "communication_or_firmware_fault"
                    self._continuous_error = "本次控制已结束并释放串口；不会重放运动。" + (failure_detail or "请核对停止结果")
                    self._message = self._continuous_error
                elif not client:
                    self._state = "ready"
                self._continuous.update(active=False, stopping=False)
                self._press = None
                self._busy = False
                self._operation.release()

    def _set_mode(self, payload):
        if self._session_id:
            raise ValueError("请先结束当前控制会话，再切换模式")
        mode = payload.get("mode")
        if mode not in ("simulation", "hardware"):
            raise ValueError("Mode must be simulation or hardware")
        port = payload.get("port", self._port)
        if not isinstance(port, str) or not port.upper().startswith("COM") or not port[3:].isdigit() or not 1 <= int(port[3:]) <= 256:
            raise ValueError("Port must be a Windows COM port")
        with self._state_lock:
            self._mode, self._port = mode, port.upper()
            self._manual_range_enabled = False
            self._initial_position,self._initial_position_message = initial_position.load_record(
                self.root,mode,self._device_identity)
            self._snapshot = None
            self._capabilities = None
            self._startup_home = None
            self._angle_targets = None
            self._plans.clear()
            self._feedback_at = None
            self._torque = True if mode == "simulation" else None
            self._torque_verified = mode == "simulation"
            self._state = "ready" if mode == "simulation" else "disconnected"
            if mode == "simulation":
                self._angles = validate_angles((0, 25, 65, 90, 150))
                self._simulation_origins = None
                self._simulation_pair_sum = 4096
                self._simulation_wide_adjusted = False
            self._message = "离线模拟已就绪" if mode == "simulation" else "实机模式；串口尚未打开"
        self._event("mode_changed", mode)
        return self.status()

    def _stop_autonomous_home(self):
        if not self._operation.acquire(timeout=1.5):
            raise DeviceError('Stop not verified: another bounded serial operation is still active')
        client=None
        borrowed=False
        release_session=False
        try:
            client=self._client
            borrowed=client is not None
            if client is None:client=self.client_factory(self._port,self._profile)
            self._handshake(client)
            if getattr(client,'startup_home_status',None):
                release_session=client.startup_home_status['active'] or client.startup_home_status['phase']=='waiting_power'
                result=client.cancel_startup_home()
                self._startup_home=deepcopy(client.startup_home_status)
                if result is not None:self._accept_snapshot(result)
                else:
                    self._torque_verified=False
                    self._state='fault'
                self._message='主板已接受停止；本次上电回位不再继续，扭矩不主动释放'
            else:
                self._message='当前固件没有自主上电回位；未发送新协议停止命令'
        except Exception:
            release_session=True
            self._torque_verified=False
            self._message='上电回位停止未确认；未自动重试，请使用现场停止手段'
            raise
        finally:
            try:
                if client and (not borrowed or release_session):client.close()
                if borrowed and release_session:
                    self._client=None
                    self._session_id=None
                    self._owner=None
                    self._manual_range_enabled=False
            finally:self._operation.release()

    def _diagnose(self, payload):
        if self._session_id:
            raise ValueError("请先结束控制会话；独立检测不会争用控制中的串口")
        report = {"mode": self._mode, "time": utc_now(), "transport_closed": True,
                  "motion_commands_sent": 0, "configuration_commands_sent": 0,
                  "servos": [], "error": None}
        if self._mode == "simulation":
            report["servos"] = [{"id": i, "connected": True, "status": "simulated", "torque_enabled": True,
                                  "voltage_v": 12.0, "temperature_c": 30, "status_error_bits": 0} for i in IDS]
            report["firmware"] = "simulation"
        else:
            client = None
            try:
                client = self.client_factory(self._port, self._profile)
                report["transport_closed"] = False
                report["firmware"] = self._handshake(client)["build"]
                snapshot = client.refresh()
                self._accept_snapshot(snapshot)
                report["controller_state"] = snapshot["state"]
                report["controller_reason"] = snapshot.get("reason", "")
                report["servos"] = [{"id": m["id"], "connected": True, "status": "connected",
                                      "torque_enabled": m["torque_enabled_raw"] == 1,
                                      "voltage_v": m["voltage_v"], "temperature_c": m["temperature_c"],
                                      "status_error_bits": m["status_error_bits"], "position_ticks": m["position_ticks"],
                                      "goal_ticks": m["goal_ticks"], "moving_raw": m["moving_raw"],
                                      "speed_steps_s": m["speed_steps_s"]}
                                     for m in snapshot["servos"]]
            except Exception as exc:
                report["error"] = str(exc)
                report["servos"] = [{"id": i, "connected": None, "status": "unknown"} for i in IDS]
                with self._state_lock:
                    self._torque_verified = False
                    self._state = "disconnected"
            finally:
                if client:
                    try:
                        client.close()
                        report["transport_closed"] = True
                    except Exception as exc:
                        report["transport_closed"] = False
                        report["error"] = (report["error"] or "") + "; serial close failed: " + str(exc)
        with self._state_lock:
            self._diagnostics = report
            self._message = "一次性检测完成，串口已释放" if report["transport_closed"] else "串口释放未确认"
        self._event("diagnostics_finished", "One-shot report saved; no persistent detector")
        return deepcopy(report)

    def _begin(self, payload):
        if self._session_id:
            raise ValueError("已有控制会话，请先结束它")
        epoch = self.capture_epoch()
        full_entry = payload.get('full_range_control') is True
        cancelled = lambda: self.capture_epoch()!=epoch or self._cancel.is_set() or self._ending
        owner = payload.get("owner", "manual")
        if owner not in ("manual", "codex"):
            raise ValueError("Owner must be manual or codex")
        if self._mode == "hardware":
            if payload.get("workspace_clear") is not True or payload.get("stop_ready") is not True:
                raise ValueError("实机控制需要本次工作空间清空与可停止确认")
            recover = payload.get("recover_startup_hold") is True
            recover_manual = payload.get("recover_manual_hold") is True
            if recover and recover_manual:
                raise ValueError("请选择一种保持恢复方式")
            if (recover or recover_manual) and payload.get("allow_hold") is not True:
                raise ValueError("恢复保持需要明确允许以当前位置建立保持目标")
            candidate = None
            try:
                candidate = self.client_factory(self._port, self._profile)
                self._handshake(candidate)
                if full_entry and not getattr(candidate,'full_range_entry_supported',False):
                    raise DeviceError('正常全范围控制需要升级主板至 0.3.14；当前固件不支持该入口')
                full_entry = full_entry or getattr(candidate,'full_range_entry_supported',False)
                if full_entry and payload.get('confirm_range') is not True:
                    raise ValueError('开始控制需要明确确认本次五轴全范围控制')
                snapshot = candidate.refresh()
                self._accept_snapshot(snapshot)
                if recover:
                    snapshot = candidate.recover_startup_hold(cancelled)
                    self._accept_snapshot(snapshot)
                elif recover_manual:
                    snapshot = candidate.recover_manual_hold(cancelled)
                    self._accept_snapshot(snapshot)
                elif snapshot["state"] == "released" and payload.get("allow_hold") is True:
                    snapshot = candidate.hold(cancelled)
                    self._accept_snapshot(snapshot)
                assert_ready(snapshot)
                if cancelled():
                    raise DeviceError("Control acquisition was cancelled")
                if full_entry:
                    self._accept_snapshot(candidate.manual_range_enable(cancelled))
                with self._state_lock:
                    if cancelled():
                        raise DeviceError("Control acquisition was cancelled")
                    self._client = candidate
            except Exception:
                if candidate:
                    # Revoke a possibly accepted grant; this never sends a servo target.
                    if full_entry and getattr(candidate,'full_range_entry_supported',False):
                        try:
                            self._accept_snapshot(candidate.manual_range_disable())
                        except Exception:
                            self._torque_verified = False
                    if candidate.snapshot is not None:
                        self._accept_snapshot(candidate.snapshot)
                    else:
                        self._torque_verified = False
                    candidate.close()
                self._client = None
                raise
        else:
            if full_entry and payload.get('confirm_range') is not True:
                raise ValueError('开始控制需要明确确认本次五轴全范围控制')
            self._state = "ready"
            self._torque = self._torque_verified = True
        with self._state_lock:
            if cancelled():
                if self._client:
                    try:self._accept_snapshot(self._client.manual_range_disable())
                    finally:self._client.close();self._client=None
                raise DeviceError("Control acquisition was cancelled")
            self._continuous_error = None
            self._angle_fault = None
            self._angle_targets = None
            self._session_id = secrets.token_urlsafe(24)
            self._manual_range_enabled = full_entry
            self._ending = False
            self._used_presses.clear()
            self._continuous = {"active": False, "axis": None, "direction": 0,
                                "stopping": False, "reason": "idle"}
            if self._mode == "simulation" and self._simulation_origins is None:
                self._simulation_origins = tuple(self._angles)
            self._owner = owner
            self._message = "控制已开始；六只舵机扭矩保持开启" if self._mode == "hardware" else "模拟控制已开始"
        self._event("control_started", f"{owner}; torque enabled and verified in {self._mode}")
        return self.status()

    def _end(self, payload):
        self._session(payload)
        error = None
        if self._client:
            try:
                snapshot = self._client.refresh(timeout=1.0)
                self._accept_snapshot(snapshot)
                assert_held(snapshot, stationary=False)
                if snapshot.get("continuous_active"):
                    raise DeviceError("Continuous stop is not verified; firmware watchdog required")
                if snapshot.get('manual_range_enabled'):
                    self._accept_snapshot(self._client.manual_range_disable())
                    if self._snapshot["state"] == "fault":
                        error = "Final whole-arm audit failed: " + self._snapshot["reason"]
            except Exception as exc:
                error = str(exc)
                self._torque_verified = False
            finally:
                try:
                    self._client.close()
                except Exception as exc:
                    error = (error or "") + "; serial close failed: " + str(exc)
                self._client = None
        with self._state_lock:
            self._session_id = None
            self._manual_range_enabled = False
            self._ending = False
            self._owner = None
            self._plans.clear()
            self._message = "控制结束，已核验扭矩开启，串口已释放" if not error else (
                "串口已释放；扭矩已核验，结束检查报告：" if self._torque_verified else "串口已释放；扭矩最终状态未确认：") + error
        self._event("control_ended", "No torque-release command sent" + ("; feedback unverified" if error else "; torque verified"))
        result = self.status()
        result["end_verified"] = not bool(error)
        result["error"] = error
        return result

    def _refresh(self, payload):
        self._session(payload)
        if self._client:
            try:
                self._accept_snapshot(self._client.refresh())
            except Exception:
                self._torque_verified = False
                self._cancel.set()
                raise
        return self.status()

    def _simulation_snapshot(self):
        positions={key:to_ticks(index,self._angles[index]) for index,key in enumerate(LEADERS)}
        positions[13]=self._simulation_pair_sum-positions[12]
        origins={key:to_ticks(index,(self._simulation_origins or self._angles)[index])
                 for index,key in enumerate(LEADERS)}
        origins[13]=self._simulation_pair_sum-origins[12]
        stamp=int(time.monotonic()*1000)%4294967296
        return dict(state=self._state,paused=False,firmware='simulation',sample_ms=stamp,bus_writes=0,
                    manual_range_enabled=self._manual_range_enabled,continuous_active=bool(self._press),
                    servos=[dict(id=key,position_ticks=positions[key],goal_ticks=positions[key],origin_ticks=origins[key],
                                 min_ticks=0,max_ticks=4095,manual_min_ticks=MANUAL_BOUNDS[key][0],
                                 manual_max_ticks=MANUAL_BOUNDS[key][1],torque_enabled_raw=1,status_error_bits=0,
                                 voltage_v=12,temperature_c=30,mode_raw=0,torque_limit_raw=1000,moving_raw=0,
                                 speed_steps_s=0,sample_ms=stamp) for key in IDS])

    def _manual_status(self):
        supported=self._supports('manual_range_supported')
        snapshot=self._simulation_snapshot() if self._mode=='simulation' else self._snapshot
        firmware_enabled=bool(snapshot and snapshot.get('manual_range_enabled'))
        enabled=bool(supported and self._manual_range_enabled and firmware_enabled
                     and (self._mode=='simulation' or self._client and self._client.manual_range_confirmed))
        limits={}
        paired_endpoints=None
        if snapshot:
            try:
                by_id={m['id']:m for m in snapshot['servos']}
                for index,key in enumerate(AXES):
                    lower,upper=manual_bounds(by_id[LEADERS[index]], snapshot.get('firmware'))
                    if index==1:
                        pair_sum=by_id[12]['position_ticks']+by_id[13]['position_ticks']
                        peer_low,peer_high=manual_bounds(by_id[13], snapshot.get('firmware'))
                        lower,upper=max(lower,pair_sum-peer_high),min(upper,pair_sum-peer_low)
                    if lower>upper:
                        raise DeviceError('Invalid effective manual bounds')
                    limits[key]=sorted((from_ticks(index,lower),from_ticks(index,upper)))
                    if index==1:
                        paired_endpoints=[[lower,pair_sum-lower],[upper,pair_sum-upper]]
            except DeviceError:
                limits={}
                enabled=False
        return dict(supported=supported,enabled=enabled,firmware_enabled=firmware_enabled,
                    profile=MANUAL_PROFILE,limits_deg=limits,shoulder_pair_endpoints=paired_endpoints,
                    observed_limits=snapshot is not None and snapshot.get('firmware') in ('simulation',*startup_home.RANGE_FIRMWARES),
                    requires_confirmation=supported and not enabled)

    def _inside_narrow_envelope(self):
        snapshot=self._simulation_snapshot() if self._mode=='simulation' else self._snapshot
        return bool(snapshot and all(abs(m['position_ticks']-m['origin_ticks'])<=32
                                     and abs(m['goal_ticks']-m['origin_ticks'])<=32 for m in snapshot['servos']))

    def _continuous_limits(self,index):
        lower,upper=self._manual_status()['limits_deg'][AXES[index]]
        if not self._manual_range_enabled:
            origin=self._simulation_origins[index]
            lower,upper=max(lower,origin-32*TICK_DEG),min(upper,origin+32*TICK_DEG)
        return lower,upper

    def _reject_wide_automatic(self):
        if self._manual_range_enabled or self._snapshot and self._snapshot.get('manual_range_enabled'):
            raise ValueError('大范围手动模式不允许小步、路径规划或自动执行；请先退出大范围')
        if (self._mode=='hardware' or self._simulation_wide_adjusted) and not self._inside_narrow_envelope():
            raise ValueError('当前位置已超出原保持范围；需要明确开启大范围手动控制')

    def _manual_enable(self,payload):
        self._session(payload)
        if payload.get('confirm_range') is not True:
            raise ValueError('请明确确认本次大范围手动控制')
        if self._mode=='hardware' and (payload.get('workspace_clear') is not True or payload.get('stop_ready') is not True):
            raise ValueError('大范围实机控制需要本次空间清空与可停止确认')
        epoch=self.capture_epoch()
        self._manual_range_enabled=False
        try:
            if self._client:
                self._accept_snapshot(self._client.manual_range_enable(
                    lambda: self.capture_epoch()!=epoch or self._cancel.is_set() or self._ending))
            else:
                snapshot=self._simulation_snapshot()
                assert_ready(snapshot)
                assert_manual_pose(snapshot)
            with self._state_lock:
                if self._epoch!=epoch or self._cancel.is_set() or self._ending:
                    raise ValueError('Manual range confirmation cancelled; no local grant restored')
                self._manual_range_enabled=True
                self._plans.clear()
                self._epoch+=1
                self._message='已开启大范围手动控制；按住调节，松开停止'
        except Exception:
            if self._client and self._client.snapshot is not None:
                self._accept_snapshot(self._client.snapshot)
            self._manual_range_enabled=False
            raise
        self._event('manual_range_enabled','Explicit session-local manual range confirmation; no servo writes')
        return self.status()

    def _manual_disable(self,payload):
        self._session(payload)
        self._manual_range_enabled=False
        try:
            if self._client and self._client.manual_range_supported:
                self._accept_snapshot(self._client.manual_range_disable())
        finally:
            self._plans.clear()
        self._message='已退出大范围；保持当前位置，未重设保持起点'
        self._event('manual_range_disabled','Manual grant cleared; no servo writes or return movement')
        return self.status()

    def _saved_home(self,payload):
        self._session(payload)
        if self._mode!='hardware' or not self._client or not (self._startup_home or {}).get('request_supported'):
            raise ValueError('当前模式或固件不支持显式回到板端保存姿态')
        if any(payload.get(k) is not True for k in ('confirm_saved_home','workspace_clear','stop_ready')):
            raise ValueError('请确认六轴保存目标、完整运动空间和现场停止条件')
        restore_range = self._manual_range_enabled and self._supports('full_range_entry_supported')
        if self._manual_range_enabled and not restore_range:
            raise ValueError('请先退出大范围手动控制，再确认回到保存姿态')
        self._plans.clear()
        self._execution={'running':True,'completed':0,'total':1}
        stop_attempted=False
        writes_before=self._client.command_counts.get("546",0)
        try:
            if restore_range:
                self._manual_range_enabled=False
                self._accept_snapshot(self._client.manual_range_disable())
                assert_ready(self._snapshot)
            # Track submission through the protocol count: a lost acknowledgement is ambiguous,
            # so only a read and one stop are permitted during failure cleanup.
            current=self._client.request_saved_home(payload.get('request_id'),self._cancel.is_set)
            self._accept_snapshot(current)
            deadline=time.monotonic()+240
            while True:
                if self._cancel.is_set():
                    stop_attempted=True
                    current=self._client.cancel_startup_home()
                    if current:self._accept_snapshot(current)
                    self._message='已停止本次回保存姿态；扭矩保持，不自动重试'
                    break
                if not current.get('startup_home_active') and not current.get('startup_stop_pending'):
                    if current.get('startup_home_phase')!='complete':
                        raise DeviceError('Saved home did not complete: '+current.get('reason','unknown'))
                    assert_ready(current)
                    profile=current['startup_home_profile']
                    by_id={m['id']:m for m in current['servos']}
                    if any(by_id[i]['goal_ticks']!=goal or abs(by_id[i]['position_ticks']-goal)>8
                           for i,goal in zip(IDS,profile['positions'])):
                        raise DeviceError('Saved home final absolute target check failed')
                    if restore_range:
                        self._accept_snapshot(self._client.manual_range_enable(self._cancel.is_set))
                        if self._cancel.is_set():
                            raise DeviceError('Saved home handback cancelled')
                        self._manual_range_enabled=True
                    self._execution['completed']=1
                    self._message='六轴已回到板端保存的绝对位置，反馈到位已核验'
                    break
                if time.monotonic()>=deadline:
                    raise DeviceError('Saved home observation deadline exceeded; no motion retry')
                self._cancel.wait(.1)
                if not self._cancel.is_set():
                    current=self._client.refresh(timeout=.3)
                    self._accept_snapshot(current)
        except Exception:
            if self._client.command_counts.get("546",0)>writes_before and not stop_attempted:
                try:
                    current=self._client.refresh()
                    self._accept_snapshot(current)
                    if current.get('startup_home_active'):
                        stop_attempted=True
                        stopped=self._client.cancel_startup_home()
                        if stopped:self._accept_snapshot(stopped)
                except Exception:
                    self._torque_verified=False
            raise
        finally:
            self._execution['running']=False
            if self._execution['completed']!=1:
                # Terminal stop/failure relinquishes the control session.
                try:
                    try:self._accept_snapshot(self._client.manual_range_disable())
                    except Exception:pass
                    self._client.close()
                finally:
                    self._client=None;self._session_id=None;self._owner=None
                    self._manual_range_enabled=False
        return self.status()

    def _initial_save(self,payload):
        self._session(payload)
        if payload.get('confirm_save') is not True:
            raise ValueError('请明确确认将当前位置保存为初始位置')
        if 'accept_actual' in payload and type(payload['accept_actual']) is not bool:
            raise ValueError('accept_actual must be an explicit boolean')
        epoch=self.capture_epoch()
        samples=[]
        for index in range(3):
            if index:
                self._sample_wait(.100)
            if self.capture_epoch()!=epoch or self._cancel.is_set() or self._ending or self._press:
                raise ValueError('Initial position save cancelled before feedback')
            current=self._client.refresh(timeout=.3) if self._client else self._simulation_snapshot()
            assert_ready(current)
            assert_fresh(current)
            assert_manual_pose(current)
            if any(m['moving_raw'] or abs(m['speed_steps_s'])>2 for m in current['servos']):
                raise DeviceError('Initial position save requires all joints stationary')
            if current.get('continuous_active') or current.get('home_active'):
                raise ValueError('Initial position save requires idle control')
            if self._client:
                self._accept_snapshot(current)
            by_id={m['id']:m for m in current['servos']}
            if samples:
                previous={m['id']:m for m in samples[-1]['servos']}
                if any(not 100 <= (by_id[key]['sample_ms']-previous[key]['sample_ms'])%4294967296 < 2147483648 for key in IDS):
                    raise DeviceError('Initial position requires three fresh samples at least 100 ms apart')
                if current['bus_writes']!=samples[0]['bus_writes']:
                    raise DeviceError('Servo writes occurred during read-only initial position capture')
                for key in IDS:
                    values=[next(m['position_ticks'] for m in s['servos'] if m['id']==key) for s in samples]+[by_id[key]['position_ticks']]
                    if max(values)-min(values)>2:
                        raise DeviceError('Servo position changed during initial position capture')
                    if any(by_id[key][field]!=previous[key][field] for field in ('goal_ticks','origin_ticks','torque_enabled_raw')):
                        raise DeviceError('Held target changed during initial position capture')
            samples.append(current)
        positions={str(m['id']):m['position_ticks'] for m in samples[-1]['servos']}
        angles={axis:from_ticks(index,positions[str(LEADERS[index])]) for index,axis in enumerate(AXES)}
        matched=abs(positions['12']-3072)<=4 and abs(positions['14']-2048)<=4
        if not matched and payload.get('accept_actual') is not True:
            raise ValueError(f"肩部实际 {angles['shoulder']:.4f}°，肘部实际 {angles['elbow']:.4f}°，尚未同时达到90°；请明确确认保存实际姿态")
        record=dict(schema=1,angle_convention=ANGLE_CONVENTION,mode=self._mode,saved_at=utc_now(),
                    firmware=samples[-1]['firmware'],device_profile=self._device_identity,
                    positions=positions,angles=angles,requested_angles=dict(shoulder=90,elbow=90),target_matched=matched)
        initial_position.validate_record(record,self._mode,self._device_identity)
        temporary,path=initial_position.prepare_record(self.root,record)
        try:
            # Serialize the irreversible replace with stop/end generation changes.
            with self._state_lock:
                if self._epoch!=epoch or self._cancel.is_set() or self._ending or self._press:
                    raise ValueError('Initial position save cancelled before persistence')
                initial_position.commit_record(temporary,path)
                self._initial_position=record
                self._initial_position_message='已保存电脑端实际姿态参考；保存不移动，也不会更新板端上电目标'
        finally:
            temporary.unlink(missing_ok=True)
        self._event('initial_position_saved','Three stable read-only samples persisted without motion or rebase')
        return self.status()

    def _speed(self, payload):
        value = finite(payload.get("speed_deg_s", 5.0), "speed")
        lower, upper = (0.1, 45) if self._mode == "simulation" else (20 * TICK_DEG, 100 * TICK_DEG)
        if not lower <= value <= upper:
            raise ValueError(f"速度需在 {lower:.3f}–{upper:.3f} °/s 之间")
        return value

    def _simulate_to(self, target, speed):
        start = self._angles
        seconds = max(abs(a - b) for a, b in zip(start, target)) / speed
        count = max(1, math.ceil(seconds / 0.025))
        for step in range(1, count + 1):
            if self._cancel.is_set():
                raise ValueError("已停止后续模拟动作，扭矩保持开启")
            fraction = step / count
            with self._state_lock:
                self._angles = tuple(a + (b - a) * fraction for a, b in zip(start, target))
                self._state = "moving"
            if self._cancel.wait(min(0.025, seconds / count)):
                raise ValueError("已停止后续模拟动作，扭矩保持开启")
        with self._state_lock:
            self._angles = tuple(target)
            self._state = "ready"

    def _plan(self, payload):
        self._reject_wide_automatic()
        speed = self._speed(payload)
        if self._mode == "hardware" and not self._geometry_verified:
            raise ValueError("改装工具尺寸和独立验证尚未完成；实机 XYZ 路径暂不可执行")
        pitch = finite(payload["pitch_deg"] if "pitch_deg" in payload else self._model().forward(self._angles)[1], "pitch")
        if self._mode == "hardware":
            self._session(payload)
            self._accept_snapshot(self._client.refresh())
            assert_ready(self._snapshot)
        model = self._model()
        planned = cartesian_plan(model, self._angles, payload.get("points_mm"), pitch)
        hardware_steps = None
        if self._mode == "hardware":
            hardware_steps = self._hardware_path(planned, model)
        planned.update(plan_id=secrets.token_urlsafe(18), created=time.monotonic(), mode=self._mode,
                       session_id=self._session_id, profile_revision=self._profile_revision,
                       speed_deg_s=speed, hardware_steps=hardware_steps)
        with self._state_lock:
            self._plans = {planned["plan_id"]: planned}
        duration = sum(max(abs(a - b) for a, b in zip(start, end)) / speed
                       for start, end in zip((planned["start_angles"],) + planned["samples"], planned["samples"]))
        self._event("route_planned", f"{len(planned['samples'])} samples validated without movement")
        return {"plan_id": planned["plan_id"], "points_mm": [list(p) for p in planned["targets_mm"]],
                "preview_points_mm": [list(p) for p in planned["requested_mm"]],
                "sample_count": len(planned["samples"]), "length_mm": planned["length_mm"],
                "estimated_duration_s": round(duration, 2), "can_execute": True,
                "reason": "模拟路径；工具为示例尺寸，未检查环境碰撞" if self._mode == "simulation" else "整条受限路径已检查；执行前仍需确认现场空间",
                "collision_checked": False, "max_quantization_error_mm": planned["max_quantization_error_mm"],
                "valid_for_seconds": 120 if self._mode == "simulation" else 30}

    def _hardware_path(self, plan, model):
        working = deepcopy(self._snapshot)
        by_id = {m["id"]: m for m in working["servos"]}
        current = [to_ticks(i, a, self._snapshot.get("firmware")) for i, a in enumerate(plan["start_angles"])]
        commands = []
        for sample_index, angles in enumerate(plan["samples"]):
            target = [to_ticks(i, a, self._snapshot.get("firmware")) for i, a in enumerate(angles)]
            while current != target:
                for axis in range(4):
                    delta = max(-10, min(10, target[axis] - current[axis]))
                    if not delta:
                        continue
                    next_tick = current[axis] + delta
                    validate_hardware_target(working, axis, next_tick)
                    actual_angles = [from_ticks(i, v) for i, v in enumerate(current)]
                    next_angles = list(actual_angles)
                    next_angles[axis] = from_ticks(axis, next_tick)
                    for fraction in (0.25, 0.5, 0.75, 1.0):
                        intermediate = [a + (b - a) * fraction for a, b in zip(actual_angles, next_angles)]
                        model.check_pose(intermediate)
                        position = model.forward(intermediate)[0]
                        if segment_distance(position, plan["requested_mm"][sample_index], plan["requested_mm"][sample_index + 1]) > 3:
                            raise ValueError("顺序舵机小步偏离空间路径超过 3 mm；此固件不支持同步直线插补")
                    commands.append((axis, -delta if axis == 0 else delta, current[axis]))
                    current[axis] = next_tick
                    by_id[LEADERS[axis]]["position_ticks"] = next_tick
                    if axis == 1:
                        by_id[13]["position_ticks"] -= delta
                    if len(commands) > 200:
                        raise ValueError("实机路径超过 200 个受限小步")
        return tuple(commands)

    def _execute(self, payload):
        self._session(payload)
        self._reject_wide_automatic()
        plan = self._plans.get(payload.get("plan_id"))
        if not plan:
            raise ValueError("请先检查路径；计划不存在或已失效")
        if plan["mode"] != self._mode or plan["profile_revision"] != self._profile_revision:
            raise ValueError("工作模式或工具参数已改变，请重新检查路径")
        if self._mode == "hardware":
            if plan["session_id"] != self._session_id:
                raise ValueError("实机路径属于另一控制会话")
            if payload.get("workspace_clear") is not True or payload.get("stop_ready") is not True:
                raise ValueError("请确认本次完整实机路径空间和可停止条件")
            self._accept_snapshot(self._client.refresh())
            assert_ready(self._snapshot)
        expiry = 120 if self._mode == "simulation" else 30
        if time.monotonic() - plan["created"] > expiry:
            raise ValueError("路径检查已过期，请重新检查")
        if max(abs(a - b) for a, b in zip(self._angles, plan["start_angles"])) > 2 * TICK_DEG:
            raise ValueError("机械臂起点已改变，请重新检查整条路径")
        self._plans.clear()
        steps = plan["samples"] if self._mode == "simulation" else plan["hardware_steps"]
        with self._state_lock:
            self._execution = {"running": True, "completed": 0, "total": len(steps)}
        try:
            for index, step in enumerate(steps):
                if self._cancel.is_set():
                    raise ValueError("后续路径已取消；不自动返回")
                if self._mode == "simulation":
                    self._simulate_to(step, plan["speed_deg_s"])
                else:
                    axis, delta, expected = step
                    self._client.move(axis, delta, round(plan["speed_deg_s"] / TICK_DEG), expected,
                                      self._cancel.is_set, self._accept_snapshot)
                with self._state_lock:
                    self._execution["completed"] = index + 1
            self._event("route_completed", f"{len(steps)} steps; torque preserved")
            return self.status()
        except Exception:
            self._cancel.set()
            if self._client and self._client.snapshot is None:
                self._torque_verified = False
            raise
        finally:
            with self._state_lock:
                self._execution["running"] = False
                if self._mode == "simulation":
                    self._state = "ready"

    def _set_profile(self, payload):
        if self._session_id:
            raise ValueError("请先结束控制，再更新工具参数")
        supplied = payload.get("profile", payload)
        if not isinstance(supplied, dict):
            raise ValueError("Profile must be an object")
        allowed = {"upper_a_mm", "upper_b_mm", "forearm_a_mm", "forearm_b_mm", "tool_a_mm", "tool_b_mm", "floor_z_mm", "verification", "bottle_dimensions_mm", "geometry_verified"}
        if set(supplied) - allowed:
            raise ValueError("Profile contains unsupported fields")
        candidate = deepcopy(self._profile)
        candidate.update(deepcopy({k: v for k, v in supplied.items() if k != "geometry_verified"}))
        model = Geometry.from_profile(candidate)
        verification = candidate.get("verification")
        verified = False
        if verification is not None:
            if (not isinstance(verification, dict) or verification.get("provenance") != "measured"
                    or not isinstance(verification.get("source_note"), str) or not verification["source_note"].strip()):
                raise ValueError("Geometry verification needs independently measured evidence and a source note")
            checks = verification.get("checks")
            if not isinstance(checks, list) or not 6 <= len(checks) <= 100:
                raise ValueError("Geometry verification needs 6–100 independent measured poses")
            actual_points, errors = [], []
            for check in checks:
                angles = validate_angles(check["angles_deg"])
                actual = point3(check["tcp_mm"])
                if any(math.dist(actual, previous) < 10 for previous in actual_points):
                    raise ValueError("Geometry check points must be independent and separated by at least 10 mm")
                actual_points.append(actual)
                errors.append(math.dist(model.forward(angles)[0], actual))
            if any(max(p[i] for p in actual_points) - min(p[i] for p in actual_points) < 20 for i in range(3)):
                raise ValueError("Geometry checks must span all three dimensions")
            rms = math.sqrt(sum(e * e for e in errors) / len(errors))
            if max(errors) > 5 or rms > 3:
                raise ValueError("Independent geometry checks exceed 5 mm maximum or 3 mm RMS error")
            verification["computed_rms_mm"] = rms
            verification["computed_max_mm"] = max(errors)
            verified = True
        dimensions = candidate.get("bottle_dimensions_mm")
        if dimensions is not None:
            if not isinstance(dimensions, dict) or set(dimensions) != {"diameter", "height"}:
                raise ValueError("Bottle dimensions need diameter and height, or null")
            if any(not 1 <= finite(v, "bottle dimension") <= 1000 for v in dimensions.values()):
                raise ValueError("Bottle dimensions are outside the supported range")
        candidate["geometry_verified"] = verified
        data_directory = self.root / "data"
        data_directory.mkdir(exist_ok=True)
        encoded = json.dumps(candidate, ensure_ascii=False, indent=2, allow_nan=False)
        (data_directory / "installed-geometry.json").write_text(encoded, encoding="utf-8")
        with self._state_lock:
            self._profile = candidate
            self._geometry_verified = verified
            self._profile_revision += 1
            self._plans.clear()
        self._event("profile_updated", "Independent checks passed" if verified else "Dimensions saved; hardware XYZ remains unverified")
        return {"geometry_verified": verified, "profile_sha256": hashlib.sha256(encoded.encode("utf-8")).hexdigest(),
                "message": "参数已保存；实机 XYZ 的独立检查已通过" if verified else "参数已保存，仍需独立实测检查"}

    def shutdown(self):
        with self._state_lock:
            self._closed = True
            self._ending = True
            self._epoch += 1
            self._cancel.set()
            self._cancel_press("shutdown")
        if not self._operation.acquire(timeout=20):
            self._event("shutdown_incomplete", "A bounded device operation has not finished; torque was not released")
            return
        try:
            if self._session_id:
                self._end({"session_id": self._session_id})
            self._closed = True
        finally:
            self._operation.release()
