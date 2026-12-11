"""Degree-level orchestration, separate from GUI and hardware communication."""
from __future__ import annotations
import copy
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
from pathlib import Path
import queue
import threading
import time
import uuid

from .model import (AXES, AXIS_INDEX, HOME_TICKS, TICKS_PER_DEGREE, ConfigError,
                    angle_to_tick, tick_to_angle, load_config, save_config,
                    speed_to_ticks, validate_pose, validate_acceleration, validate_safe_pose)
from .tool_control import ToolControlMixin

ROOT = Path(__file__).resolve().parents[1]

def clean(value):
    if isinstance(value, dict):
        return {k:clean(v) for k,v in value.items()
                if k not in {'session_id','token','access_token','secret','session','press_id'}}
    if isinstance(value,(tuple,list)):return [clean(v) for v in value]
    return value

def make_driver(mode, config):
    if mode=='mock':
        from .mock_driver import MockDriver
        return MockDriver(config,motion_duration_s=.8)
    if mode=='hardware':
        from .drivers import HardwareDriver
        return HardwareDriver(config)
    raise ValueError('Unknown driver mode')

class AngleController(ToolControlMixin):
    def __init__(self, config_path, *, driver_factory=make_driver, log_directory=None):
        self.config_path=Path(config_path)
        self.config=load_config(self.config_path)
        self.factory=driver_factory
        self.messages=queue.Queue()
        self.driver=None
        self.mode='mock'
        self.phase='idle'
        self.failure=None
        self.latest=None
        self.target_angles={axis:None for axis in AXES}
        self.worker=ThreadPoolExecutor(1,thread_name_prefix='angle-motion')
        self.priority=ThreadPoolExecutor(1,thread_name_prefix='angle-stop')
        self.lock=threading.RLock()
        self.epoch=0
        self.active=None
        self.stop_future=None
        self.stop_pending=False
        self.closing=False
        self.fault_stop_attempted=False
        self.stop_attempted=False
        self.events=[]
        folder=Path(log_directory or ROOT/'runs');folder.mkdir(parents=True,exist_ok=True)
        self.log_path=folder/('angle-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]+'.jsonl')
        self.emit('info','程序已就绪；未连接，不占用串口。')

    def emit(self,kind,message,**fields):
        row=clean(dict(at=datetime.now().isoformat(),kind=kind,message=message,**fields))
        with self.lock:
            self.events.append(row)
            try:
                with self.log_path.open('a',encoding='utf-8') as stream:
                    stream.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n')
            except OSError as exc:
                self.messages.put(dict(kind='error',message='日志写入失败：'+str(exc)))
        self.messages.put(row)

    def snapshot(self):
        driver=self.driver
        raw=driver.snapshot() if driver is not None else copy.deepcopy(self.latest)
        if raw is None:return None
        self.latest=copy.deepcopy(raw)
        value=copy.deepcopy(raw)
        positions=value.get('positions')
        if positions and len(positions)==6:
            try:
                value['angles_deg']={axis:tick_to_angle(self.config,axis,positions[AXIS_INDEX[axis]]) for axis in AXES}
                value['follower_angle_deg']=(positions[2]-HOME_TICKS[2])/TICKS_PER_DEGREE
            except (ValueError,TypeError) as exc:
                value['feedback_valid']=False;value['error']='invalid_angle_feedback: '+str(exc)
        value.update(controller_phase=self.phase,mode=self.mode,target_angles_deg=copy.deepcopy(self.target_angles),
                     controller_error=self.failure)
        if value.get('tool_stream_active'):
            value['target_angles_deg']={axis:tick_to_angle(self.config,axis,value['targets'][AXIS_INDEX[axis]]) for axis in AXES}
        return clean(value)

    def check_health(self):
        """Propagate asynchronously recorded driver errors without device I/O."""
        state=self.snapshot()
        if (state and state.get('error') and self.driver is not None and self.failure is None
                and self.phase not in ('idle','connecting','disconnecting','fault')):
            self._failure(RuntimeError(str(state['error'])))
        return state

    def connect(self, mode='mock', port='COM3', *, confirmed=False):
        if mode not in ('mock','hardware'):raise ValueError('Unknown mode')
        if mode=='hardware' and not confirmed:raise ValueError('请确认现场条件后连接真实机械臂。')
        with self.lock:
            if self.phase not in ('idle','fault') or self.driver is not None or self.closing:
                raise RuntimeError('请先断开当前会话。')
            self.epoch+=1;token=self.epoch
            self.mode=mode;self.phase='connecting';self.failure=None;self.fault_stop_attempted=False
            self.stop_attempted=False
        self.emit('info','正在连接Mock…' if mode=='mock' else '正在核对真实机械臂身份和状态…')
        def run():
            try:
                driver=self.factory(mode,copy.deepcopy(self.config));self.driver=driver
                result=driver.connect(port=port,workspace_clear=confirmed,physical_stop_ready=confirmed)
                if token!=self.epoch or self.closing:
                    if not self.closing:
                        driver.disconnect();self.latest=driver.snapshot();self.driver=None;self.phase='idle'
                    self.emit('info','连接已取消。');return result
                self.phase='ready';self.latest=driver.snapshot()
                self.target_angles={axis:tick_to_angle(self.config,axis,self.latest['positions'][AXIS_INDEX[axis]]) for axis in AXES}
                self.emit('connected','Mock已连接，无真实硬件动作。' if mode=='mock' else '机械臂已连接，未发送复位指令。',feedback=self.latest)
                return result
            except Exception as exc:
                self._failure(exc,request_stop=False)
                if self.driver is not None:
                    try:self.driver.disconnect()
                    except Exception as close_error:self.emit('error','连接失败后的端口清理失败。',error=str(close_error))
                    if not self.driver.snapshot().get('connected'):
                        self.latest=self.driver.snapshot();self.driver=None
                raise
        self.active=self.worker.submit(run);return self.active

    def _failure(self,error,*,request_stop=True):
        with self.lock:
            if self.failure is None:self.failure=dict(code=getattr(error,'code',type(error).__name__),message=str(error))
            self.phase='fault';self.epoch+=1
        self.emit('error','操作失败；已禁止新目标。',error=self.failure,feedback=self.snapshot())
        if request_stop and not self.fault_stop_attempted:
            self.fault_stop_attempted=True
            self.stop(reason='error')

    def _parameters(self,speed_deg_s,acceleration_raw):
        speed=self.config['motion']['speed_deg_s'] if speed_deg_s is None else speed_deg_s
        acceleration=self.config['motion']['acceleration_raw'] if acceleration_raw is None else acceleration_raw
        return speed_to_ticks(self.config,speed),validate_acceleration(acceleration)

    def _submit_motion(self, label, call, *, targets):
        with self.lock:
            if self.phase!='ready' or self.driver is None or self.failure is not None or self.stop_pending or self.closing:
                raise RuntimeError('当前状态不允许移动；故障后请先断开并检查。')
            driver=self.driver;self.epoch+=1;token=self.epoch
            self.phase='moving';self.target_angles=copy.deepcopy(targets)
            self.stop_attempted=False
            driver_token=driver.prepare_motion()
        self.emit('command',label,targets_deg=targets)
        def cancelled():return token!=self.epoch or self.closing
        def work():
            try:
                if cancelled():return {'status':'cancelled_before_dispatch'}
                result=call(driver,driver_token,cancelled)
                self.latest=driver.snapshot()
                if token==self.epoch and self.failure is None and not self.closing:
                    self.phase='ready'
                    interrupted=result.get('status') in ('interrupted','cancelled_before_dispatch') or result.get('interrupted')
                    self.emit('result','移动已中止。' if interrupted else '目标已到达。',result=result,feedback=self.latest)
                return result
            except Exception as exc:
                self._failure(exc);raise
        self.active=self.worker.submit(work);return self.active

    def move_axis(self, axis, angle_deg, *, speed_deg_s=None, acceleration_raw=None):
        tick=angle_to_tick(self.config,axis,angle_deg)
        speed,acc=self._parameters(speed_deg_s,acceleration_raw)
        targets=copy.deepcopy(self.target_angles);targets[axis]=float(angle_deg)
        return self._submit_motion('单关节角度指令',
            lambda d,t,c:d.move_axis(axis,tick,speed_ticks_s=speed,acceleration_raw=acc,token=t,cancelled=c),targets=targets)

    def move_pose(self, angles_deg, *, speed_deg_s=None, acceleration_raw=None):
        ticks=validate_pose(self.config,angles_deg)
        speed,acc=self._parameters(speed_deg_s,acceleration_raw)
        return self._submit_motion('多关节同步角度指令',
            lambda d,t,c:d.move_pose(ticks,speed_ticks_s=speed,acceleration_raw=acc,token=t,cancelled=c),targets=angles_deg)

    def reset(self, *, confirmed=False):
        if confirmed is not True:raise ValueError('复位未确认，没有发送任何指令。')
        safe=validate_safe_pose(self.config,self.config['safe_pose'])
        angles={axis:tick_to_angle(self.config,axis,safe['targets_ticks'][AXIS_INDEX[axis]]) for axis in AXES}
        return self._submit_motion('已确认低速复位',
            lambda d,t,c:d.reset(safe,confirmed=True,token=t,cancelled=c),targets=angles)

    def save_safe_pose(self, angles_deg, *, speed_deg_s=1.7578125, acceleration_raw=1, confirmed=False):
        if confirmed is not True:raise ValueError('保存安全姿态未确认。')
        with self.lock:
            if self.phase not in ('idle','ready','fault') or self.stop_pending or self.closing:
                raise RuntimeError('请在未运动时修改安全姿态。')
            cfg=copy.deepcopy(self.config)
            cfg['safe_pose']=dict(type='custom',targets_ticks=validate_pose(cfg,angles_deg),
                       speed_ticks_s=speed_to_ticks(cfg,speed_deg_s),acceleration_raw=validate_acceleration(acceleration_raw))
            if cfg['safe_pose']['speed_ticks_s']>40:raise ValueError('自定义安全复位速度应不超过3.515625°/秒。')
            self.config=save_config(self.config_path,cfg)
            if self.driver is not None:self.driver.config=copy.deepcopy(self.config)
        self.emit('info','安全姿态已保存；没有执行复位。',safe_pose=self.config['safe_pose'])

    def use_board_home(self, *, confirmed=False):
        if confirmed is not True:raise ValueError('保存安全姿态未确认。')
        with self.lock:
            if self.phase not in ('idle','ready','fault') or self.stop_pending or self.closing:raise RuntimeError('请先停止运动。')
            cfg=copy.deepcopy(self.config)
            cfg['safe_pose']=dict(type='board_home',targets_ticks=list(HOME_TICKS),speed_ticks_s=40,acceleration_raw=2)
            self.config=save_config(self.config_path,cfg)
            if self.driver is not None:self.driver.config=copy.deepcopy(self.config)
        self.emit('info','安全姿态已设为原保存HOME；没有执行复位。')

    def stop(self, *, reason='operator'):
        with self.lock:
            self.epoch+=1;driver=self.driver
            if driver is None:return None
            driver.signal_stop()
            if self.stop_pending:return self.stop_future
            if self.stop_attempted:return self.stop_future
            self.stop_attempted=True
            self.stop_pending=True
            if self.failure is None:self.phase='stopping'
        self.emit('info','已请求停止，正在核对保持状态…',reason=reason)
        def work():
            try:
                result=driver.stop();self.latest=driver.snapshot()
                if result.get('status') != 'stopped' and result.get('stop_verified') is not True:
                    raise RuntimeError('停止未确认。')
                if self.failure is None and not self.closing:self.phase='ready' if self.latest.get('connected') else 'idle'
                self.emit('stopped','已停止，位置扭矩保持。',result=result)
                return result
            except Exception as exc:
                if self.failure is None:self.failure=dict(code=getattr(exc,'code',type(exc).__name__),message=str(exc))
                self.phase='fault';self.emit('error','停止无法确认；请检查机械臂及动力开关。',error=str(exc));raise
            finally:self.stop_pending=False
        self.stop_future=self.priority.submit(work);return self.stop_future

    def disconnect(self, *, close_window=False):
        with self.lock:
            if self.closing:return self.stop_future
            self.closing=True;self.epoch+=1;driver=self.driver;active=self.active
            if driver is not None:driver.signal_stop()
            self.phase='disconnecting'
        def work():
            try:
                if driver is not None:
                    # Stop is independent of the long operation; then wait before close.
                    if not self.stop_attempted:
                        self.stop_attempted=True
                        try:
                            stopped=driver.stop()
                            if stopped.get('status')!='stopped' and stopped.get('stop_verified') is not True:
                                self.emit('error','断开前停止未确认。')
                        except Exception as exc:self.emit('error','断开前停止未确认。',error=str(exc))
                    if active is not None:
                        try:active.result(timeout=6)
                        except Exception as exc:self.emit('info','活动任务已结束或报错。',error=str(exc))
                    result=driver.disconnect();self.latest=driver.snapshot()
                    if self.latest.get('connected'):raise RuntimeError('端口尚未释放。')
                else:result={'status':'not_connected','port_closed':True}
                self.driver=None;self.phase='idle';self.stop_pending=False
                self.emit('closed' if close_window else 'disconnected','已断开，通信端口已释放。',result=result)
                return result
            except Exception as exc:
                state=driver.snapshot() if driver is not None else {}
                if driver is not None and not state.get('connected'):
                    self.latest=state;self.driver=None;self.phase='idle'
                    self.emit('closed' if close_window else 'disconnected',
                              '端口已释放；此前停止或会话异常已保留在日志中。',cleanup_error=str(exc))
                    return {'status':'disconnected','port_closed':True,'cleanup_error':str(exc)}
                self.phase='fault';self.emit('error','断开失败，保留当前连接信息。',error=str(exc));raise
            finally:self.closing=False
        self.stop_future=self.priority.submit(work);return self.stop_future

    def inject_error(self, code):
        if self.mode!='mock' or self.driver is None:raise ValueError('只有已连接的Mock可注入异常。')
        self.driver.inject_error(code)
        self.emit('info','下一次Mock动作将触发：'+code)

    def shutdown(self):
        self.worker.shutdown(wait=False,cancel_futures=True)
        self.priority.shutdown(wait=False,cancel_futures=True)
