"""Tool-frame orchestration; existing controller owns cancellation and stopping."""
from __future__ import annotations

import math
import copy
from pathlib import Path

from .model import AXES, AXIS_INDEX, HOME_TICKS, TICKS_PER_DEGREE, angle_to_tick, tick_to_angle

ROOT = Path(__file__).resolve().parents[1]
from .cad_tool import TCP_DEFINITION, load_cad_tool_model


class ToolControlMixin:
    def load_tcp_calibration(self, path):
        """Load evidence for offline display only; never replace the motion model."""
        from .tcp_calibration import read_calibration
        self._tcp_calibration = read_calibration(path)
        self._tcp_calibration['calibration_summary'] = (
            ('当前运动模型：已确认CAD固定TCP；已载入编码器测量记录，运行前校验。'
             if getattr(self, 'config', {}).get('encoder_mapping') else
             '当前运动模型：已确认CAD固定TCP；编码器映射仅用于离线仿真。')
            + self._tcp_calibration['calibration_summary']
        )
        return copy.deepcopy(self._tcp_calibration)

    def tcp_calibration_info(self):
        if not hasattr(self, '_tcp_calibration'):
            self.load_tcp_calibration(ROOT / 'config/tcp_measurements.json')
        return copy.deepcopy(self._tcp_calibration)

    def _tool_model(self):
        if self.mode != 'mock':
            from .measured_tool import load_measured_tool_model
            if getattr(self, 'config', {}).get('encoder_mapping') is None:
                raise ValueError('encoder_mapping_unverified: CAD工具几何已确定；需要实际编码器映射记录。')
            return load_measured_tool_model(self.config)
        return load_cad_tool_model(self.config)

    def _tool_feedback(self, *, require_stationary=True, state=None, allow_cached_age=False):
        if state is None:
            state = self.driver.snapshot() if self.driver is not None else None
        if not state or state.get('connected') is not True or state.get('feedback_valid') is not True:
            raise ValueError('tool_feedback_invalid: 需要已连接的有效关节反馈。')
        age = state.get('feedback_age_ms', 0 if self.mode == 'mock' else None)
        if (type(age) not in (int, float) or not math.isfinite(age) or age < 0
                or (age > 250 and not allow_cached_age)):
            raise ValueError('tool_feedback_stale: 关节反馈已过期。')
        if state.get('error') or state.get('fault_active'):
            raise ValueError('tool_feedback_fault: 当前反馈存在故障。')
        if require_stationary and state.get('stationary') is not True:
            raise ValueError('tool_feedback_moving: 请等待停止确认。')
        positions = state.get('positions')
        if not isinstance(positions, (tuple, list)) or len(positions) != 6:
            raise ValueError('tool_feedback_invalid: 需要六只舵机的反馈。')
        limits = state.get('limits', self.config['servo_limits'])
        if not isinstance(limits, (tuple, list)) or len(limits) != 6:
            raise ValueError('tool_feedback_invalid_limits')
        for index, tick in enumerate(positions):
            low, high = self.config['servo_limits'][index]
            device_low, device_high = limits[index]
            if type(tick) is not int or not max(low, device_low) <= tick <= min(high, device_high):
                raise ValueError('tool_feedback_joint_limit')
        for axis in AXES:
            angle_to_tick(self.config, axis, tick_to_angle(self.config, axis, positions[AXIS_INDEX[axis]]))
        if abs(positions[1] + positions[2] - 4096) > 20:
            raise ValueError('tool_feedback_shoulder_pair')
        return state

    def tool_info(self):
        calibration = self.tcp_calibration_info()
        info = dict(enabled=False, reason='', tcp_definition=TCP_DEFINITION, mode=self.mode,
                    position_mm=None, rotation=None, pitch_deg=None, simulation_only=True,
                    active_model_kind='cad_nominal', active_model_tool_length_mm=None,
                    angle_mapping_status='simulation_only',
                    calibration=calibration, calibration_summary=calibration['calibration_summary'])
        try:
            model = self._tool_model()
            state = self._tool_feedback(require_stationary=False)
            info.update(model.state(state['positions']))
            info.update(enabled=True, simulation_only=self.mode == 'mock',
                        reason=('CAD名义几何 / 模拟编码器映射；位置优先、保持俯仰。' if self.mode == 'mock'
                                else '已测编码器映射；连续轨迹模式，实机验收结果另行记录。'))
        except (ValueError, TypeError) as exc:
            info['reason'] = str(exc)
        return info

    def preview_tool(self, delta_mm, *, rotation_deg=None, preserve_orientation=False):
        with self.lock:
            model = self._tool_model()
            state = self._tool_feedback()
            if self.phase != 'ready' or self.failure or self.stop_pending or self.closing:
                raise ValueError('tool_not_ready: 当前状态不允许生成运动请求。')
            return model.plan(state['positions'], delta_mm, rotation_deg=rotation_deg,
                              preserve_orientation=preserve_orientation)

    def _tool_angles(self, targets):
        return {axis: tick_to_angle(self.config, axis, targets[AXIS_INDEX[axis]]) for axis in AXES}

    def _tool_check_start(self, expected):
        if self._tool_feedback()['positions'] != list(expected):
            raise ValueError('tool_start_pose_changed: 规划后反馈起点改变，请重新规划。')

    def move_tool(self, delta_mm, *, rotation_deg=None, preserve_orientation=False,
                  speed_deg_s=None, acceleration_raw=None):
        with self.lock:
            speed, acc = self._parameters(speed_deg_s, acceleration_raw)
            plan = self.preview_tool(delta_mm, rotation_deg=rotation_deg,
                                     preserve_orientation=preserve_orientation)
            def execute(driver, token, cancelled):
                if cancelled():
                    return {'status': 'cancelled_before_dispatch'}
                self._tool_check_start(plan['start_ticks'])
                result = driver.follow_tool_plan(plan, speed_ticks_s=speed,
                                                acceleration_raw=acc, token=token, cancelled=cancelled)
                return dict(result, tool_plan=plan)
            return self._submit_motion('工具坐标平移/姿态请求', execute,
                                       targets=self._tool_angles(plan['targets_ticks']))

    def _gripper_request(self, delta_deg, *, state=None, preflight=False):
        if type(delta_deg) not in (int, float) or not math.isfinite(delta_deg) or delta_deg == 0:
            raise ValueError('tool_t_invalid: T需要非零有限角度；正值张开。')
        state = self._tool_feedback(state=state, allow_cached_age=preflight and self.mode=='hardware')
        start = state['positions']
        angle = tick_to_angle(self.config, 'gripper', start[5]) - delta_deg
        target = angle_to_tick(self.config, 'gripper', angle)
        if target == start[5]:
            raise ValueError('tool_t_below_resolution: T小于编码器分辨率。')
        low, high = state.get('limits', self.config['servo_limits'])[5]
        if not low <= target <= high:
            raise ValueError('tool_t_joint_limit')
        if delta_deg < 0 and state.get('gripper_contact_pending'):
            raise ValueError('gripper_contact_pending: 接触锁存时不能继续闭合。')
        if delta_deg > 0 and state.get('gripper_contact_pending') and start[5] - target <= 8:
            raise ValueError('gripper_unlock_displacement: 张开解除接触需要大于8tick。')
        return start, target

    def move_gripper_tool(self, delta_deg, *, speed_deg_s=None, acceleration_raw=None):
        with self.lock:
            speed, acc = self._parameters(speed_deg_s, acceleration_raw)
            start, target = self._gripper_request(delta_deg, preflight=True)
            targets = list(start); targets[5] = target
            def execute(driver, token, cancelled):
                if cancelled():
                    return {'status': 'cancelled_before_dispatch'}
                actual_start, actual_target = start, target
                if self.mode=='hardware':
                    fresh=driver.read_tool_feedback(token=token,cancelled=cancelled)
                    if cancelled():
                        return {'status': 'cancelled_before_dispatch'}
                    actual_start,actual_target=self._gripper_request(delta_deg,state=fresh)
                    with self.lock:
                        updated=list(actual_start);updated[5]=actual_target
                        self.target_angles=self._tool_angles(updated)
                else:
                    self._tool_check_start(start)
                return driver.move_gripper_tool(actual_target, expected_tick=actual_start[5],
                                                speed_ticks_s=speed, acceleration_raw=acc,
                                                token=token, cancelled=cancelled)
            return self._submit_motion('工具T张开' if delta_deg > 0 else '工具T闭合', execute,
                                       targets=self._tool_angles(targets))

    def tool_press(self, axis, direction, *, speed_deg_s=None, acceleration_raw=None):
        if axis not in ('X', 'Y', 'Z', 'T') or type(direction) is not int or direction not in (-1, 1):
            raise ValueError('tool_press_invalid: 需要X/Y/Z/T和正负方向。')
        with self.lock:
            if self.phase != 'ready' or self.failure or self.stop_pending or self.closing:
                raise ValueError('tool_not_ready: 当前状态不允许按住运动。')
            if axis == 'T':
                state = self._tool_feedback(allow_cached_age=self.mode=='hardware')
                low, high = state.get('limits', self.config['servo_limits'])[5]
                bounds = self.config['axes']['gripper']
                low = max(low, self.config['servo_limits'][5][0],
                          math.ceil(HOME_TICKS[5] + bounds['min_deg'] * TICKS_PER_DEGREE - 1e-9))
                high = min(high, self.config['servo_limits'][5][1],
                           math.floor(HOME_TICKS[5] + bounds['max_deg'] * TICKS_PER_DEGREE + 1e-9))
                target = low if direction > 0 else high
                return self.move_gripper_tool((state['positions'][5] - target) / TICKS_PER_DEGREE,
                                              speed_deg_s=speed_deg_s, acceleration_raw=acceleration_raw)
            model = self._tool_model()
            speed, acc = self._parameters(speed_deg_s, acceleration_raw)
            start = self._tool_feedback()['positions']
            delta = [0., 0., 0.]; delta['XYZ'.index(axis)] = 2. * direction
            hold_pitch = model.forward(start)['pitch_deg']
            first = model.plan(start, delta, hold_pitch_deg=hold_pitch)
            def execute(driver, token, cancelled):
                if cancelled():
                    return {'status': 'cancelled_before_dispatch'}
                self._tool_check_start(start)
                # The mock keeps one active motion across replanned waypoints;
                # this is not a series of stop-and-restart button clicks.
                return driver.follow_tool_plan(first, continuation=lambda ticks: model.plan(ticks, delta, hold_pitch_deg=hold_pitch),
                                               speed_ticks_s=speed, acceleration_raw=acc,
                                               token=token, cancelled=cancelled)
            return self._submit_motion('按住工具' + axis, execute, targets=self._tool_angles(first['targets_ticks']))

    def tool_release(self):
        return self.stop(reason='tool_release')
