import argparse
import json
import sys
import time
from http.client import HTTPException
from . import Arm


def _hold(arm, cmd, fields, duration, interval):
    # A single gesture stays on its starting epoch, including the release.
    epoch = arm.status()["epoch"]
    if not epoch:
        raise ValueError("stale_control")
    started = time.monotonic()
    deadline = started + duration
    sent = 0
    completed = False
    try:
        while (now := time.monotonic()) < deadline:
            response = arm.call(cmd, epoch=epoch, **fields)
            if response.get("state", {}).get("epoch") != epoch:
                raise ValueError("stale_control")
            sent += 1
            delay = min(now + interval, deadline) - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        completed = True
    finally:
        elapsed = time.monotonic() - started
        try:
            arm.call("release", epoch=epoch)
        except (ValueError, OSError, HTTPException) as exc:
            if completed:
                raise
            # Preserve the original motion error if release was rejected too.
            print(f"release_failed: {exc}", file=sys.stderr)
    return {"event": "released", "sent": sent, "duration_s": round(elapsed, 3)}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8765)
    sub = p.add_subparsers(dest="cmd", required=True)
    service = sub.add_parser(
        "serve",
        help="启动同时供网页手动控制和命令行调用的本地后台",
    )
    service.add_argument("--observe", metavar="SERIAL_PORT", help="只读观察串口")
    service.add_argument("--manual", metavar="SERIAL_PORT", help="连接统一固件并启用实机手动控制")
    service.add_argument("--standby", action="store_true", default=argparse.SUPPRESS,
                         help="启动后只读取状态，等待点击重新接管")
    service.add_argument(
        "--backend",
        choices=("observe", "manual"),
        help="选择真实设备后台类型",
    )
    service.add_argument("--port", dest="service_port", type=int, help="后台监听端口")
    service.add_argument("--unified", action="store_true", help="观察统一固件")
    service.add_argument("--confirm", action="store_true", help="确认允许实机控制")
    service.add_argument("--workspace-clear", action="store_true", help="确认工作空间已清空")
    service.add_argument("--physical-stop-ready", action="store_true", help="确认物理停止装置可用")
    service.add_argument("--full-range", action="store_true", help="确认本次动作范围已核对")
    for name in ("status","stop","rearm","home","joints","tcp"):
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
    tcp = sub.add_parser("jog-tcp", help="发送 TCP Jog，可按 duration 持续发送")
    tcp.add_argument("v", nargs=3, type=float)
    tcp.add_argument("--frame", choices=("B", "G"), default="B")
    for parser in (jog, tcp):
        parser.add_argument("--duration", type=float, default=0.0, help="持续秒数，默认只发送一次")
        parser.add_argument("--interval", type=float, default=0.04, help="续发间隔，范围 0.03 至 0.10 秒")
    args = vars(p.parse_args())
    cmd = args.pop("cmd")
    if cmd == "serve":
        from .service import serve
        backend = args.pop("backend")
        service_port = args.pop("service_port")
        if service_port is not None:
            args["port"] = service_port
        if backend == "observe":
            if not args.get("observe"):
                p.error("--backend observe 需要同时提供 --observe SERIAL_PORT")
            if args.get("manual"):
                p.error("--backend observe 不能同时提供 --manual")
        elif backend == "manual":
            if not args.get("manual"):
                p.error("--backend manual 需要同时提供 --manual SERIAL_PORT")
            args["unified"] = True
            if args.get("observe"):
                p.error("--backend manual 不能同时提供 --observe")
        if backend is None:
            p.error("必须选择 --backend observe 或 --backend manual")
        return serve(**args)
    arm = Arm(args.pop("port"))
    try:
        if cmd in ("joints","tcp"):
            data = arm.status()["q" if cmd=="joints" else "pose"]
        elif cmd == "rearm":
            data = arm.rearm()
        elif cmd in ("jog", "jog-tcp"):
            duration = args.pop("duration")
            interval = args.pop("interval")
            if not 0.03 <= interval <= 0.10:
                raise ValueError("interval_out_of_range")
            if not 0 <= duration <= 3600:
                raise ValueError("duration_out_of_range")
            cmd = "tcp" if cmd == "jog-tcp" else "jog"
            data = _hold(arm, cmd, args, duration, interval) if duration else arm.call(cmd, **args)
        else:
            data = arm.call(cmd, **args)
    except (ValueError, OSError, HTTPException) as e:
        p.error(str(e))
    print(json.dumps(data))


if __name__ == "__main__":
    main()

