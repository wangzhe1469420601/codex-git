import argparse
import json
from . import Arm


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("status","stop","home","joints","tcp","serve"):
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
        return serve()
    arm = Arm()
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

