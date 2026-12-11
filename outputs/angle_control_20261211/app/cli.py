"""Explicit commands and a hardware-free demonstration of the full lifecycle."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import tempfile
import time

from .controller import AngleController,ROOT,clean
from .model import AXES,default_config,save_config,tick_to_angle

def demo(output):
    from .mock_driver import MockDriver
    with tempfile.TemporaryDirectory(prefix='angle-demo-',dir=ROOT/'runs') as folder:
        config=Path(folder)/'arm.json';save_config(config,default_config())
        controller=AngleController(config,driver_factory=lambda mode,cfg:MockDriver(cfg,motion_duration_s=.25))
        checks={}
        try:
            controller.connect().result(3)
            driver=controller.driver
            checks['connect_no_reset']=not driver.motion_log
            controller.move_axis('base',tick_to_angle(controller.config,'base',2700)).result(3)
            checks['single_axis']=controller.snapshot()['positions'][0]==2700
            controller.move_pose(dict(base=-5,shoulder=-5,elbow=-5,wrist=2,gripper=0)).result(3)
            checks['multi_axis']=controller.snapshot()['positions'][1]+controller.snapshot()['positions'][2]==4096
            before=len(driver.motion_log)
            try:controller.move_axis('base',1000)
            except ValueError:pass
            checks['limit_rejected_before_send']=len(driver.motion_log)==before
            try:controller.reset(confirmed=False)
            except ValueError:pass
            checks['reset_requires_confirmation']=len(driver.motion_log)==before
            controller.reset(confirmed=True).result(3)
            checks['board_reset']=controller.snapshot()['positions']==list(default_config()['safe_pose']['targets_ticks'])
            controller.save_safe_pose(dict(base=0,shoulder=-5,elbow=-4,wrist=0,gripper=0),confirmed=True)
            controller.reset(confirmed=True).result(3)
            checks['custom_reset_persisted']=json.loads(config.read_text('utf-8'))['safe_pose']['type']=='custom'
            future=controller.move_axis('base',40)
            deadline=time.monotonic()+1
            while controller.snapshot()['stationary'] and time.monotonic()<deadline:time.sleep(.005)
            stopped=controller.stop();stopped.result(3);result=future.result(3)
            checks['priority_stop']=controller.snapshot()['stationary'] and (result.get('status')=='interrupted' or result.get('interrupted') is True)
            controller.inject_error('timeout')
            try:controller.move_axis('base',0).result(3)
            except Exception:pass
            if controller.stop_future:
                try:controller.stop_future.result(3)
                except Exception:pass
            checks['timeout_latched']=controller.failure is not None
            before=len(driver.motion_log)
            try:controller.move_axis('base',1)
            except RuntimeError:pass
            checks['no_retry_after_error']=len(driver.motion_log)==before
            controller.disconnect().result(4)
            checks['disconnected']=controller.driver is None
            report=dict(mock=True,real_hardware_access=False,checks=checks,passed=all(checks.values()),log=str(controller.log_path))
            Path(output).parent.mkdir(parents=True,exist_ok=True)
            Path(output).write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
            print(json.dumps(report,ensure_ascii=False,indent=2))
            return 0 if report['passed'] else 1
        finally:
            if controller.driver is not None:
                try:controller.disconnect().result(5)
                except Exception:pass
            controller.shutdown()

def main(argv=None):
    parser=argparse.ArgumentParser(description='关节角度/整数tick控制；默认Mock，无自动复位。')
    parser.add_argument('--config',type=Path,default=ROOT/'config/arm.json')
    parser.add_argument('--driver',choices=('mock','hardware'),default='mock')
    parser.add_argument('--port',default='COM3')
    parser.add_argument('--site-ready',action='store_true',help='真实机械臂路径已净空且可立即切断动力')
    sub=parser.add_subparsers(dest='command')
    sub.add_parser('gui')
    p=sub.add_parser('demo');p.add_argument('--output',type=Path,default=ROOT/'reports/mock-demo.json')
    sub.add_parser('status')
    p=sub.add_parser('move-axis');p.add_argument('axis',choices=AXES);p.add_argument('value',type=float);p.add_argument('--unit',choices=('deg','tick'),default='deg')
    p.add_argument('--speed',type=float);p.add_argument('--acceleration',type=int)
    p=sub.add_parser('move-pose');p.add_argument('values',nargs=5,type=float,metavar='ANGLE');p.add_argument('--unit',choices=('deg','tick'),default='deg')
    p.add_argument('--speed',type=float);p.add_argument('--acceleration',type=int)
    p=sub.add_parser('reset');p.add_argument('--confirm',action='store_true')
    p=sub.add_parser('save-safe');p.add_argument('values',nargs=5,type=float);p.add_argument('--unit',choices=('deg','tick'),default='deg');p.add_argument('--confirm',action='store_true')
    p=sub.add_parser('use-home');p.add_argument('--confirm',action='store_true')
    args=parser.parse_args(argv)
    if args.command in (None,'gui'):
        from .gui import AngleWindow
        AngleWindow(args.config).run();return 0
    if args.command=='demo':return demo(args.output)
    controller=AngleController(args.config)
    def angle(axis,value):
        if args.unit=='deg':return value
        if not value.is_integer():raise ValueError('tick输入必须是整数')
        return tick_to_angle(controller.config,axis,int(value))
    try:
        # Confirmation is checked before connecting or taking any lease.
        if args.command in ('reset','save-safe','use-home') and not args.confirm:
            raise ValueError('需要 --confirm；未发送指令。')
        if args.command=='save-safe':
            controller.save_safe_pose({a:angle(a,v) for a,v in zip(AXES,args.values)},confirmed=True)
            print('安全姿态已保存，无硬件访问。');return 0
        if args.command=='use-home':
            controller.use_board_home(confirmed=True);print('安全姿态已设为原HOME，无硬件访问。');return 0
        controller.connect(args.driver,args.port,confirmed=args.site_ready).result(10)
        if args.command=='move-axis':
            result=controller.move_axis(args.axis,angle(args.axis,args.value),speed_deg_s=args.speed,acceleration_raw=args.acceleration).result(135)
        elif args.command=='move-pose':
            result=controller.move_pose({a:angle(a,v) for a,v in zip(AXES,args.values)},speed_deg_s=args.speed,acceleration_raw=args.acceleration).result(135)
        elif args.command=='reset':result=controller.reset(confirmed=True).result(135)
        else:result=controller.snapshot()
        print(json.dumps(clean(result),ensure_ascii=False,indent=2));return 0
    except KeyboardInterrupt:
        future=controller.stop()
        if future:
            try:future.result(5)
            except Exception as exc:print(json.dumps({'stop_error':str(exc)}))
        return 130
    except Exception as exc:
        print(json.dumps({'ok':False,'error':str(exc),'log':str(controller.log_path)},ensure_ascii=False));return 1
    finally:
        if controller.driver is not None:
            try:controller.disconnect().result(8)
            except Exception as exc:print(json.dumps({'disconnect_error':str(exc)}))
        controller.shutdown()

if __name__=='__main__':raise SystemExit(main())
