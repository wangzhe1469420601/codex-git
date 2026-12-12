"""Explicit commands and a hardware-free demonstration of the full lifecycle."""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import tempfile
import time

from .controller import AngleController,ROOT,clean
from .model import AXES,HOME_TICKS,default_config,load_config,save_config,tick_to_angle,speed_to_ticks,validate_acceleration


def finite_number(raw):
    try:value=float(raw)
    except ValueError:raise argparse.ArgumentTypeError('必须输入数字。') from None
    if not math.isfinite(value):raise argparse.ArgumentTypeError('必须输入有限数值，不能是 NaN 或 Infinity。')
    return value


def offline_tool_plan(args):
    """Plan with confirmed CAD geometry and simulated encoders; no driver."""
    try:
        from .cad_tool import load_cad_tool_model
        model=load_cad_tool_model(load_config(args.config))
        ticks=list(args.ticks if args.ticks is not None else HOME_TICKS)
        plan=model.plan(ticks,[args.dx,args.dy,args.dz],rotation_deg=args.rotation_deg,
                        preserve_orientation=args.preserve_orientation)
        print(json.dumps(clean(dict(simulation_only=True,model='cad_nominal',angle_mapping_status='simulation_only',
            device_access=False,ticks=ticks,
            note='已确认CAD固定TCP；T开合不改变空间位姿。当前tick映射仅供仿真。',
            plan=plan)),ensure_ascii=False,indent=2,allow_nan=False))
        return 0
    except Exception as exc:
        print(json.dumps(dict(ok=False,error=str(exc),simulation_only=True,
            device_access=False),ensure_ascii=False));return 1


def offline_tool_calibration(path):
    """Report local evidence and transforms without controller/config/device access."""
    from .tcp_calibration import read_calibration
    report = read_calibration(path)
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if report['status'] == 'complete' else 1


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
    p=sub.add_parser('tool-calibration',aliases=['tcp-calibration'],help='离线固定TCP资料状态与坐标变换，不连接设备')
    p.add_argument('record',type=Path,nargs='?',default=ROOT/'config/tcp_measurements.json')
    p=sub.add_parser('tcp-cad',help='CAD固定虚拟TCP基座坐标；不连接设备，不依赖夹爪开度')
    p.add_argument('--joint-deltas-deg',nargs=4,type=finite_number,default=[0,0,0,0],
                   metavar=('BASE','SHOULDER','ELBOW','WRIST'),
                   help='相对STEP装配姿态的右手几何转角，不是编码器角度')
    p=sub.add_parser('tcp-state',help='直接解析完整TCP状态：四个CAD几何角和独立夹爪角；离线')
    p.add_argument('--joint-deltas-deg',nargs=4,type=finite_number,default=[0,0,0,0])
    p.add_argument('--gripper-angle-deg',type=finite_number,default=0.,help='沿用现有夹爪角：正值为tick增加；正T张开使该角减小')
    p=sub.add_parser('tcp-ik',help='基座目标位置的解析逆解；CAD几何角输入，离线')
    p.add_argument('position_mm',nargs=3,type=finite_number)
    p.add_argument('--seed-deg',nargs=4,type=finite_number,default=[0,0,0,0])
    p.add_argument('--pitch-deg',type=finite_number)
    p.add_argument('--gripper-angle-deg',type=finite_number,default=0.)
    p=sub.add_parser('move-axis');p.add_argument('axis',choices=AXES);p.add_argument('value',type=float);p.add_argument('--unit',choices=('deg','tick'),default='deg')
    p.add_argument('--speed',type=float);p.add_argument('--acceleration',type=int)
    p=sub.add_parser('move-pose');p.add_argument('values',nargs=5,type=float,metavar='ANGLE');p.add_argument('--unit',choices=('deg','tick'),default='deg')
    p.add_argument('--speed',type=float);p.add_argument('--acceleration',type=int)
    p=sub.add_parser('reset');p.add_argument('--confirm',action='store_true')
    p=sub.add_parser('save-safe');p.add_argument('values',nargs=5,type=float);p.add_argument('--unit',choices=('deg','tick'),default='deg');p.add_argument('--confirm',action='store_true')
    p=sub.add_parser('use-home');p.add_argument('--confirm',action='store_true')
    for command in ('tool-plan','tool-move'):
        p=sub.add_parser(command,help='工具坐标增量：X前/Y左/Z上，单位mm；CAD几何、模拟编码器映射')
        for axis in ('dx','dy','dz'):p.add_argument(axis,type=finite_number)
        if command=='tool-plan':
            p.add_argument('--ticks',nargs=6,type=int,metavar='TICK',help='六舵机ID11/12/13/14/15/1；默认原HOME，仅为模拟起点')
        else:
            p.add_argument('--speed',type=finite_number);p.add_argument('--acceleration',type=int)
        p.add_argument('--rotation-deg',nargs=3,type=finite_number,help='工具系右手旋转向量；不可达姿态拒绝')
        p.add_argument('--preserve-orientation',action='store_true')
    p=sub.add_parser('tool-gripper',help='独立T增量，单位度；正数张开（不是增加编码器tick），固定TCP不变')
    p.add_argument('delta_deg',type=finite_number)
    p.add_argument('--speed',type=finite_number);p.add_argument('--acceleration',type=int)
    args=parser.parse_args(argv)
    if args.command in (None,'gui'):
        from .gui import AngleWindow
        AngleWindow(args.config).run();return 0
    if args.command=='demo':return demo(args.output)
    if args.command=='tool-plan':return offline_tool_plan(args)
    if args.command in ('tcp-state','tcp-ik'):
        from .cad_tool import load_cad_tool_model
        try:
            model=load_cad_tool_model(load_config(args.config))
            result=(model.forward_geometric(args.joint_deltas_deg,args.gripper_angle_deg) if args.command=='tcp-state'
                    else model.inverse_geometric(args.position_mm,args.seed_deg,pitch_deg=args.pitch_deg,
                                                 gripper_angle_deg=args.gripper_angle_deg))
            print(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False));return 0
        except ValueError as exc:
            print(json.dumps(dict(ok=False,error=str(exc),device_access=False),ensure_ascii=False));return 1
    if args.command=='tcp-cad':
        from .cad_tcp import report
        print(json.dumps(report(args.joint_deltas_deg),ensure_ascii=False,indent=2,allow_nan=False))
        return 0
    if args.command in ('tool-calibration','tcp-calibration'):return offline_tool_calibration(args.record)
    if args.command=='tool-move' and args.driver=='hardware':
        from .measured_tool import load_measured_tool_model
        try:
            config = load_config(args.config)
            if config.get('encoder_mapping') is None:
                raise ValueError('encoder_mapping_unverified: 需要实际测量的四轴映射记录。')
            load_measured_tool_model(config)
        except ValueError as exc:
            print(json.dumps({'ok':False,'error':str(exc),'device_access':False},ensure_ascii=False))
            return 1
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
        if args.command in ('tool-move','tool-gripper'):
            if args.speed is not None:speed_to_ticks(controller.config,args.speed)
            if args.acceleration is not None:validate_acceleration(args.acceleration)
        controller.connect(args.driver,args.port,confirmed=args.site_ready).result(10)
        if args.command=='tool-move':
            options={}
            if args.rotation_deg is not None:options['rotation_deg']=args.rotation_deg
            if args.preserve_orientation:options['preserve_orientation']=True
            result=controller.move_tool([args.dx,args.dy,args.dz],speed_deg_s=args.speed,
                                        acceleration_raw=args.acceleration,**options).result(135)
        elif args.command=='tool-gripper':
            result=controller.move_gripper_tool(args.delta_deg,speed_deg_s=args.speed,acceleration_raw=args.acceleration).result(135)
        elif args.command=='move-axis':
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
