"""Angle targets and explicitly saved safe poses over the existing control session."""
from copy import deepcopy
from datetime import datetime, timezone
import json
import math
import os
import tempfile
import threading
import time

from .kinematics import AXES, IDS, LABELS, LEADERS, ANGLE_CONVENTION, TICK_DEG, from_ticks, to_ticks
from .transport import ContinuousCancelled, assert_ready, manual_bounds


class AngleControl:
    """Mixin for ControlService; shares its operation lock, epoch and cancellation."""

    def _angle_init(self):
        self._angle_targets = None
        self._angle_fault = None
        self._safe_poses = {}
        self._angle_log_lock = threading.Lock()
        for mode in ('simulation', 'hardware'):
            try:
                path = self.root / 'data' / ('safe-pose-' + mode + '.json')
                if path.stat().st_size > 16384:
                    raise ValueError('Safe pose file is too large')
                record = json.loads(path.read_text(encoding='utf-8'))
                if (not isinstance(record,dict) or type(record.get('schema')) is not int or record.get('schema') != 1 or record.get('mode') != mode
                        or record.get('device_profile') != self._device_identity
                        or record.get('angle_convention') != ANGLE_CONVENTION):
                    raise ValueError('Safe pose identity or schema does not match')
                self._validate_pose(record['positions'], None)
                self._safe_poses[mode] = record
            except FileNotFoundError:
                pass
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self._event('safe_pose_rejected', str(exc))

    def _safe_pose(self):
        record = self._safe_poses.get(self._mode)
        if record:
            return deepcopy(record)
        # Existing records are authoritative. No fabricated factory or round-number default.
        if self._initial_position:
            positions = self._initial_position['positions']
            source = 'existing_initial_position'
        elif self._mode == 'hardware' and self._startup_home:
            profile = self._startup_home['profile']
            positions = {str(i): v for i, v in zip(profile['ids'], profile['positions'])}
            source = 'board_saved_initial_position'
        else:
            return None
        return dict(schema=1, mode=self._mode, device_profile=self._device_identity,
                    angle_convention=ANGLE_CONVENTION, source=source, positions=deepcopy(positions))

    def _angle_snapshot(self):
        return self._simulation_snapshot() if self._mode == 'simulation' else self._snapshot

    def _angle_servo_rows(self, snapshot):
        by_id = {m['id']:m for m in snapshot['servos']} if snapshot else {}
        rows = []
        for ident in IDS:
            motor = by_id.get(ident,{})
            actual = motor.get('position_ticks')
            target = (self._angle_targets or {}).get(str(ident),motor.get('goal_ticks'))
            torque = motor.get('torque_enabled_raw')
            rows.append(dict(id=ident,actual_ticks=actual,target_ticks=target,
                             error_ticks=actual-target if actual is not None and target is not None else None,
                             torque_enabled=bool(torque) if torque in (0,1) else None))
        return rows

    def _angle_log(self, event, targets=None, speed=None, acceleration=None, elapsed=None,
                   error=None, error_message=None):
        """Persist selected numeric evidence only; never serialize wire data or exceptions."""
        try:
            snapshot = self._angle_snapshot()
            by_id = {m['id']:m for m in snapshot['servos']} if snapshot else {}
            numeric = lambda value: value if type(value) is int and 0 <= value <= 4095 else None
            goals = {str(i):numeric((targets or {}).get(str(i))) for i in IDS}
            actual = {str(i):numeric(by_id.get(i,{}).get('position_ticks')) for i in IDS}
            error_types = {'ValueError','TypeError','TimeoutError','ConnectionError','OSError',
                           'RuntimeError','DeviceError','ContinuousCancelled'}
            error_name = type(error).__name__ if type(error).__name__ in error_types else 'OperationError'
            record = dict(time=datetime.now(timezone.utc).isoformat(),event=event,mode=self._mode,
                          state=self._state if self._state in {'ready','moving','fault','released','paused','disconnected'} else 'unknown',
                          targets_ticks=goals,logical_targets_ticks={axis:goals[str(ident)] for axis,ident in zip(AXES,LEADERS)},
                          actual_ticks=actual,parameters=dict(speed_ticks_s=speed,acceleration_raw=acceleration),
                          elapsed_s=round(elapsed,6) if elapsed is not None else None,
                          error=dict(type=error_name,message=error_message or 'Angle operation failed') if error else None)
            path = self.root/'data/angle-control.jsonl'
            path.parent.mkdir(parents=True,exist_ok=True)
            encoded = json.dumps(record,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n'
            with self._angle_log_lock:
                with path.open('a',encoding='utf-8') as handle:
                    handle.write(encoded)
                    handle.flush()
        except (OSError,ValueError,TypeError):
            self._event('angle_log_write_failed','Angle audit could not be written; motion cleanup continues')

    def _angle_status(self):
        snapshot = self._angle_snapshot()
        by_id = {m['id']: m for m in snapshot['servos']} if snapshot else {}
        rows = []
        for index, axis in enumerate(AXES):
            ident = LEADERS[index]
            motor = by_id.get(ident)
            low, high = manual_bounds(motor, snapshot.get('firmware')) if motor else (None, None)
            if index == 1 and motor and 13 in by_id:
                peer_low, peer_high = manual_bounds(by_id[13], snapshot.get('firmware'))
                pair_sum = motor['position_ticks'] + by_id[13]['position_ticks']
                low, high = max(low, pair_sum-peer_high), min(high, pair_sum-peer_low)
            actual = motor['position_ticks'] if motor else None
            target = (self._angle_targets or {}).get(str(ident), motor.get('goal_ticks') if motor else None)
            rows.append(dict(key=axis, label=LABELS[index], servo_ids=[12,13] if index==1 else [ident],
                             actual_ticks=actual, actual_deg=from_ticks(index, actual) if actual is not None else None,
                             target_ticks=target, target_deg=from_ticks(index, target) if target is not None else None,
                             min_ticks=low, max_ticks=high))
        supported = self._mode == 'simulation' or self._supports('pose_control_supported')
        identified = self._mode == 'simulation' or self._capabilities is not None
        reason = '' if supported else ('当前固件不支持多轴目标与加速度控制；未发送目标，请核对配套固件。' if identified else
            '尚未完成设备握手，当前固件能力与位置均未确认。请先核对主板协议和连接状态。')
        return dict(supported=supported, reason=reason,
                    unit='ticks', axes=rows, servos=self._angle_servo_rows(snapshot),safe_pose=self._safe_pose(), fault=self._angle_fault,
                    speed_min_ticks_s=20, speed_max_ticks_s=100, acceleration_min_raw=1,
                    acceleration_max_raw=10, reset_speed_ticks_s=40, reset_acceleration_raw=5)

    def _validate_pose(self, positions, snapshot):
        if not isinstance(positions,dict) or set(positions) != {str(i) for i in IDS}:
            raise ValueError('Safe pose needs all six servo IDs')
        by_id = {m['id']:m for m in snapshot['servos']} if snapshot else {}
        from .kinematics import MANUAL_BOUNDS
        for ident in IDS:
            value = positions[str(ident)]
            low, high = manual_bounds(by_id[ident], snapshot.get('firmware')) if ident in by_id else MANUAL_BOUNDS[ident]
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f'ID {ident} target exceeds soft limits {low}..{high} tick')
        if abs(positions['12'] + positions['13'] - 4096) > 24:
            raise ValueError('Shoulder pair target exceeds the existing alignment limit')

    def _pose_parameters(self, payload, reset=False):
        speed = payload.get('speed_ticks_s', 40 if reset else 80)
        acceleration = payload.get('acceleration_raw', 5)
        for name, value, upper in (('speed_ticks_s', speed, 80 if reset else 100),
                                  ('acceleration_raw', acceleration, 5 if reset else 10)):
            lower = 20 if name == 'speed_ticks_s' else 1
            if type(value) is not int or not lower <= value <= upper:
                raise ValueError(f'{name} must be an integer in {lower}..{upper}')
        return speed, acceleration

    def _angle_preflight(self, payload):
        self._session(payload)
        self._require_motion_unlocked()
        if self._mode == 'hardware' and not self._supports('pose_control_supported'):
            raise ValueError('当前固件不支持已核验的多轴目标指令；未发送目标')
        if self._continuous['active'] or self._press:
            raise ValueError('请先停止按住控制，再设置角度目标')
        if self._cancel.is_set() or self._ending:
            raise ValueError('Target command was cancelled before feedback acquisition')
        if self._mode == 'hardware':
            try:
                self._accept_snapshot(self._client.refresh())
                assert_ready(self._snapshot)
            except Exception as exc:
                self._angle_fault = str(exc) or type(exc).__name__
                self._torque_verified = False
                self._state = 'fault'
                self._event('angle_preflight_failed',f'{type(exc).__name__}: {exc}; no target sent or retry')
                self._angle_log('angle_preflight_failed',error=exc,
                                error_message='Feedback acquisition or readiness check failed; no target sent or retry')
                raise
        return self._angle_snapshot()

    def _require_motion_unlocked(self):
        if self._angle_fault:
            raise ValueError('上一项角度控制异常已锁定，请检查日志并显式断开后重新连接：' + self._angle_fault)

    def _angle_move(self, payload):
        targets = payload.get('targets')
        if not isinstance(targets,dict) or not targets or not set(targets).issubset(AXES):
            raise ValueError('Provide one or more known joint targets')
        unit = payload.get('unit', 'ticks')
        if unit not in ('ticks','degrees'):
            raise ValueError('Target unit must be ticks or degrees')
        speed, acceleration = self._pose_parameters(payload)
        # Convert and validate typed user inputs before even reading hardware.
        converted = {}
        for axis,value in targets.items():
            index = AXES.index(axis)
            if unit == 'ticks':
                if type(value) is not int:
                    raise ValueError('Tick targets must be integers')
                converted[axis] = value
            else:
                converted[axis] = to_ticks(index, value)
        snapshot = self._angle_preflight(payload)
        positions = {str(m['id']):m['position_ticks'] for m in snapshot['servos']}
        pair_sum = positions['12'] + positions['13']
        for axis,value in converted.items():
            positions[str(LEADERS[AXES.index(axis)])] = value
        if 'shoulder' in converted:
            positions['13'] = pair_sum-positions['12']
        self._validate_pose(positions,snapshot)
        return self._run_angle_pose(positions,speed,acceleration)

    def _safe_pose_save(self, payload):
        self._session(payload)
        if payload.get('confirm_save') is not True:
            raise ValueError('Explicit safe pose save confirmation is required')
        if self._continuous['active'] or self._press or self._state == 'moving':
            raise ValueError('Stop motion before saving a safe pose')
        positions = payload.get('positions')
        if positions is None:
            if self._mode == 'hardware':
                self._accept_snapshot(self._client.refresh())
                assert_ready(self._snapshot)
                if any(m.get('moving_raw') or abs(m.get('speed_steps_s',0))>2 for m in self._snapshot['servos']):
                    raise ValueError('Measured pose is not stationary')
            positions = {str(m['id']):m['position_ticks'] for m in self._angle_snapshot()['servos']}
        self._validate_pose(positions,self._angle_snapshot())
        record = dict(schema=1, mode=self._mode, device_profile=self._device_identity,
                      angle_convention=ANGLE_CONVENTION, source='explicit_saved_safe_pose',
                      saved_at=datetime.now(timezone.utc).isoformat(), positions=deepcopy(positions))
        path = self.root/'data'/('safe-pose-'+self._mode+'.json')
        path.parent.mkdir(parents=True,exist_ok=True)
        descriptor,name = tempfile.mkstemp(prefix=path.name+'.',suffix='.tmp',dir=path.parent)
        try:
            with os.fdopen(descriptor,'w',encoding='utf-8') as handle:
                json.dump(record,handle,indent=2,ensure_ascii=False,allow_nan=False)
                handle.flush()
                os.fsync(handle.fileno())
            with self._state_lock:
                if self._cancel.is_set() or self._ending:
                    raise ValueError('Safe pose save cancelled before commit')
                os.replace(name,path)
                self._safe_poses[self._mode] = record
        finally:
            if os.path.exists(name):
                os.unlink(name)
        self._event('safe_pose_saved','Six explicit targets saved without motion or firmware changes')
        self._angle_log('safe_pose_saved',targets=positions)
        return self.status()

    def _safe_reset(self, payload):
        if any(payload.get(k) is not True for k in ('confirm_reset','workspace_clear','stop_ready')):
            raise ValueError('Confirm saved targets, workspace and stop readiness before reset')
        speed, acceleration = self._pose_parameters(payload,reset=True)
        record = self._safe_pose()
        if not record:
            raise ValueError('No saved safe initial pose exists; save it explicitly first')
        expected = payload.get('expected_positions')
        if (not isinstance(expected,dict) or set(expected) != {str(i) for i in IDS}
                or any(type(value) is not int for value in expected.values())
                or expected != record['positions']):
            raise ValueError('Saved safe pose differs from the confirmed six targets; confirm the current targets again')
        snapshot = self._angle_preflight(payload)
        self._validate_pose(record['positions'],snapshot)
        return self._run_angle_pose(record['positions'],speed,acceleration)

    def _simulate_pose(self, positions, speed, acceleration):
        start = {str(m['id']):m['position_ticks'] for m in self._simulation_snapshot()['servos']}
        distance = max(abs(positions[k]-start[k]) for k in start)
        if not distance:
            return
        # A shared trapezoidal progress parameter starts all joints together and
        # respects the requested maximum tick rate. Raw acceleration is labelled raw.
        accel = acceleration * 100.0
        ramp = min(speed/accel, math.sqrt(distance/accel))
        peak = accel*ramp
        cruise = max(0.0,(distance-accel*ramp*ramp)/peak)
        duration = 2*ramp+cruise
        began = time.monotonic()
        with self._state_lock:
            self._state = 'moving'
        while True:
            if self._cancel.is_set():
                raise ValueError('Motion cancelled; current position held with torque enabled')
            elapsed = min(duration,time.monotonic()-began)
            if elapsed < ramp:
                travelled = .5*accel*elapsed*elapsed
            elif elapsed < ramp+cruise:
                travelled = .5*accel*ramp*ramp+peak*(elapsed-ramp)
            else:
                remaining = duration-elapsed
                travelled = distance-.5*accel*remaining*remaining
            fraction = min(1.,travelled/distance)
            current = {k:round(start[k]+(positions[k]-start[k])*fraction) for k in start}
            with self._state_lock:
                self._angles = tuple(from_ticks(i,current[str(ident)]) for i,ident in enumerate(LEADERS))
                self._simulation_pair_sum = current['12']+current['13']
            if elapsed >= duration:
                break
            self._cancel.wait(.02)
        self._state = 'ready'

    def _run_angle_pose(self, positions, speed, acceleration):
        self._execution = dict(running=True,completed=0,total=1)
        self._angle_targets = deepcopy(positions)
        started = time.monotonic()
        self._angle_log('angle_pose_started',positions,speed,acceleration,elapsed=0)
        try:
            if self._cancel.is_set() or self._ending:
                raise ValueError('Target cancelled immediately before command write')
            if self._mode == 'simulation':
                self._simulate_pose(positions,speed,acceleration)
            else:
                self._accept_snapshot(self._client.move_pose(positions,speed,acceleration,
                                                           self._cancel.is_set,self._accept_snapshot))
            self._execution['completed'] = 1
            self._message = '角度目标已到位；保持扭矩开启'
            self._event('angle_pose_completed',f'Six-servo target completed in {time.monotonic()-started:.3f}s')
            self._angle_log('angle_pose_completed',positions,speed,acceleration,time.monotonic()-started)
        except Exception as exc:
            cancelled_cleanly = self._cancel.is_set() and self._mode == 'simulation'
            if self._cancel.is_set() and self._mode == 'hardware' and isinstance(exc,ContinuousCancelled):
                snapshot = self._angle_snapshot()
                if (snapshot and snapshot.get('pose_active') is False
                        and snapshot.get('pose_stop_verified') is True):
                    try:
                        assert_ready(snapshot)
                        cancelled_cleanly = True
                    except Exception:
                        pass
            if cancelled_cleanly:
                snapshot = self._angle_snapshot()
                if snapshot:
                    self._angle_targets = {str(m['id']):m['position_ticks'] for m in snapshot['servos']}
                self._message = '本次目标已中止；保持当前位置，不自动返回或重试'
                self._angle_log('angle_pose_stopped',positions,speed,acceleration,time.monotonic()-started,
                                error=exc,error_message='Motion cancelled; current position held without automatic return')
            else:
                self._angle_fault = str(exc) or type(exc).__name__
                self._state = 'fault'
                if self._mode == 'hardware':
                    self._torque_verified = False
                self._event('angle_pose_failed',f'{type(exc).__name__}: {exc}; no retry or reset')
                self._angle_log('angle_pose_failed',positions,speed,acceleration,time.monotonic()-started,
                                error=exc,error_message='Pose execution failed; no automatic retry or reset')
            raise
        finally:
            self._execution['running'] = False
        return self.status()
