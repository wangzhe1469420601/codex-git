import argparse
import json
import time
from . import Arm


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8765)
    sub = p.add_subparsers(dest="cmd", required=True)
    service = sub.add_parser(
        "serve",
        help="启动同时供网页手动控制和命令行调用的本地后台",
    )
    backend = service.add_mutually_exclusive_group()
    backend.add_argument("--native", action="store_true", help="使用原生离线模拟器")
    backend.add_argument("--observe", metavar="SERIAL_PORT", help="只读观察串口")
    service.add_argument("--manual", metavar="SERIAL_PORT", help="连接统一固件并启用实机手动控制")
    backend.add_argument(
        "--backend",
        choices=("sim", "native", "observe", "manual"),
        help="选择后台类型，默认使用 Python 离线模拟器",
    )
    service.add_argument("--port", dest="service_port", type=int, help="后台监听端口")
    service.add_argument("--unified", action="store_true", help="观察统一固件")
    service.add_argument("--confirm", action="store_true", help="确认允许实机控制")
    service.add_argument("--workspace-clear", action="store_true", help="确认工作空间已清空")
    service.add_argument("--physical-stop-ready", action="store_true", help="确认物理停止装置可用")
    service.add_argument("--full-range", action="store_true", help="确认本次动作范围已核对")
    for name in ("status","stop","home","joints","tcp"):
        sub.add_parser(name)
    sub.add_parser("result").add_argument("request_id")
    grip = sub.add_parser("grip", help="设置夹爪目标 tick")
    grip.add_argument("tick", type=int)
    movej = sub.add_parser("movej", help="执行四关节 MoveJ")
    movej.add_argument("q", nargs=4, type=float)
    movel = sub.add_parser("movel", help="执行 TCP MoveL")
    movel.add_argument("pose", nargs="+", type=float)
    jog = sub.add_parser("jog", help="发送关节 Jog，可按 duration 持续发送")
    jog.add_argument("v", nargs=4, type=float)
    jog.add_argument("--duration", type=float, default=0.0, help="持续秒数，默认只发送一次")
    jog.add_argument("--interval", type=float, default=0.08, help="续发间隔，范围 0.03 至 0.14 秒")
    tcp = sub.add_parser("jog-tcp", help="发送 TCP Jog，可按 duration 持续发送")
    tcp.add_argument("v", nargs=3, type=float)
    tcp.add_argument("--frame", choices=("B", "G"), default="B")
    tcp.add_argument("--duration", type=float, default=0.0, help="持续秒数，默认只发送一次")
    tcp.add_argument("--interval", type=float, default=0.08, help="续发间隔，范围 0.03 至 0.14 秒")
    args = vars(p.parse_args())
    cmd = args.pop("cmd")
    if cmd == "serve":
        from .service import serve
        backend = args.pop("backend")
        service_port = args.pop("service_port")
        if service_port is not None:
            args["port"] = service_port
        if backend == "native":
            args["native"] = True
        elif backend == "observe":
            if not args.get("observe"):
                p.error("--backend observe 需要同时提供 --observe SERIAL_PORT")
        elif backend == "manual":
            if not args.get("manual"):
                p.error("--backend manual 需要同时提供 --manual SERIAL_PORT")
            args["unified"] = True
        elif backend == "sim":
            if args.get("observe") or args.get("native") or args.get("manual"):
                p.error("--backend sim 不能与其他串口或原生后台参数同时使用")
        return serve(**args)
    arm = Arm(args.pop("port"))
    try:
        duration = args.pop("duration", 0.0)
        interval = args.pop("interval", 0.08)
        if cmd in ("joints","tcp"):
            data = arm.status()["q" if cmd=="joints" else "pose"]
        elif cmd in ("jog", "jog-tcp") and duration > 0:
            if not 0.03 <= interval <= 0.14:
                raise ValueError("interval_out_of_range")
            if duration > 3600:
                raise ValueError("duration_out_of_range")
            started = time.monotonic()
            sent = 0
            while time.monotonic() - started < duration:
                if cmd == "jog":
                    data = arm.jog(*args["v"])
                else:
                    data = arm.jog_tcp(*args["v"], frame=args["frame"])
                sent += 1
                time.sleep(interval)
            arm.stop()
            data = {"event": "stopped", "sent": sent, "duration_s": round(time.monotonic() - started, 3)}
        else:
            data = arm.call("tcp" if cmd=="jog-tcp" else cmd,**args)
    except (ValueError, OSError) as e:
        p.error(str(e))
    print(json.dumps(data))


if __name__ == "__main__":
    main()

