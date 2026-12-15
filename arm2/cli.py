import argparse
import json
from . import Arm


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8765)
    sub = p.add_subparsers(dest="cmd", required=True)
    service = sub.add_parser("serve")
    backend = service.add_mutually_exclusive_group()
    backend.add_argument("--native",action="store_true")
    backend.add_argument("--observe",metavar="SERIAL_PORT")
    service.add_argument("--unified",action="store_true")
    for name in ("status","stop","home","joints","tcp"):
        sub.add_parser(name)
    sub.add_parser("result").add_argument("request_id")
    sub.add_parser("grip").add_argument("tick",type=int)
    sub.add_parser("movej").add_argument("q",nargs=4,type=float)
    sub.add_parser("movel").add_argument("pose",nargs="+",type=float)
    sub.add_parser("jog").add_argument("v",nargs=4,type=float)
    tool = sub.add_parser("jog-tcp")
    tool.add_argument("v",nargs=3,type=float)
    tool.add_argument("--frame",choices=["B","G"],default="B")
    args = vars(p.parse_args())
    cmd = args.pop("cmd")
    if cmd == "serve":
        from .service import serve
        return serve(**args)
    arm = Arm(args.pop("port"))
    try:
        if cmd in ("joints","tcp"):
            data = arm.status()["q" if cmd=="joints" else "pose"]
        else:
            data = arm.call("tcp" if cmd=="jog-tcp" else cmd,**args)
    except (ValueError, OSError) as e:
        p.error(str(e))
    print(json.dumps(data))


if __name__ == "__main__":
    main()

