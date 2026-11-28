"""Call the running local program. Never opens a second serial connection."""
import argparse
import json
from pathlib import Path
import sys
import time
import urllib.request
import urllib.error
ROOT = Path(__file__).resolve().parent

def redact_identifiers(value):
    """Keep authorization and physical-press identifiers out of CLI logs."""
    if isinstance(value, dict):
        return {key: ('<redacted>' if key in {'token', 'session_id', 'press_id', 'session'} and item is not None
                      else redact_identifiers(item)) for key, item in value.items()}
    if isinstance(value, list):
        return [redact_identifiers(item) for item in value]
    return value

def main():
    parser=argparse.ArgumentParser(description="Arm Studio local control bridge")
    parser.add_argument("--runtime",type=Path)
    sub=parser.add_subparsers(dest="action",required=True)
    for name in ("status","diagnose","stop"):
        sub.add_parser(name)
    mode=sub.add_parser("mode"); mode.add_argument("name",choices=["simulation","hardware"]); mode.add_argument("--port",default="COM3")
    begin=sub.add_parser("begin"); begin.add_argument("--owner",choices=["codex","manual"],default="codex"); begin.add_argument("--workspace-clear",action="store_true"); begin.add_argument("--stop-ready",action="store_true"); begin.add_argument("--allow-hold",action="store_true")
    for name in ("end","refresh"):
        item=sub.add_parser(name);item.add_argument("--session",required=True)
    for name in ('manual_range_enable','manual_range_disable','initial_save'):
        item=sub.add_parser(name);item.add_argument('--session',required=True)
        if name=='manual_range_enable':
            item.add_argument('--confirm-range',action='store_true')
            item.add_argument('--workspace-clear',action='store_true')
            item.add_argument('--stop-ready',action='store_true')
        if name=='initial_save':
            item.add_argument('--confirm-save',action='store_true')
            item.add_argument('--accept-actual',action='store_true')
    jog=sub.add_parser("jog");jog.add_argument("axis",choices=["base","shoulder","elbow","wrist","gripper"]);jog.add_argument("delta_deg",type=float);jog.add_argument("--speed",type=float,default=3.515625);jog.add_argument("--session",required=True)
    for name in ("jog_start", "jog_keepalive", "jog_stop"):
        item = sub.add_parser(name)
        item.add_argument("--session", required=True)
        item.add_argument("--press", required=True)
        if name == "jog_start":
            item.add_argument("axis", choices=["base", "shoulder", "elbow", "wrist", "gripper"])
            item.add_argument("direction", type=int, choices=[-1, 1])
            item.add_argument("--speed", type=float, default=3.515625)
    plan=sub.add_parser("plan");plan.add_argument("file",type=Path);plan.add_argument("--session");plan.add_argument("--speed",type=float,default=3.515625)
    execute=sub.add_parser("execute");execute.add_argument("plan_id");execute.add_argument("--session",required=True);execute.add_argument("--workspace-clear",action="store_true");execute.add_argument("--stop-ready",action="store_true")
    cam=sub.add_parser("camera");cam.add_argument("operation",choices=["start","stop","freeze","sample","calibration"]);cam.add_argument("--mode",choices=["live","demo"],default="live");cam.add_argument("--file",type=Path)
    args=parser.parse_args()
    candidates=[args.runtime] if args.runtime else [ROOT/'data/runtime.json',ROOT/'dist/ArmStudio/data/runtime.json']
    runtime=None
    for candidate in candidates:
        if candidate and candidate.is_file():
            value=json.loads(candidate.read_text(encoding="utf-8"))
            if value.get("running"):
                runtime=value
                break
    if not runtime:
        raise ValueError("Start Arm Studio first; no running local session was found")
    def request(path,payload=None):
        data=json.dumps(payload,allow_nan=False).encode() if payload is not None else None
        req=urllib.request.Request(runtime['url']+path,data=data,headers={'Content-Type':'application/json','X-Arm-Token':runtime['token']})
        try:
            with urllib.request.urlopen(req,timeout=15) as response:
                value=json.load(response)
        except urllib.error.HTTPError as exc:
            value=json.load(exc)
            raise ValueError(value.get('error','Local request failed')) from None
        if not value.get('ok'):
            raise ValueError(value.get('error','Local request failed'))
        return value['result']
    if args.action=='status':
        result=request('/api/status')
    else:
        payload={'action':args.action};endpoint='/api/control'
        if args.action=='mode':payload.update(mode=args.name,port=args.port)
        elif args.action=='begin':payload.update(owner=args.owner,workspace_clear=args.workspace_clear,stop_ready=args.stop_ready,allow_hold=args.allow_hold)
        elif args.action in ('end','refresh'):payload.update(session_id=args.session)
        elif args.action in ('manual_range_enable','manual_range_disable','initial_save'):
            payload.update(session_id=args.session)
            if args.action=='manual_range_enable':
                payload.update(confirm_range=args.confirm_range,workspace_clear=args.workspace_clear,stop_ready=args.stop_ready)
            elif args.action=='initial_save':
                payload.update(confirm_save=args.confirm_save,accept_actual=args.accept_actual)
        elif args.action=='jog':payload.update(session_id=args.session,axis=args.axis,delta_deg=args.delta_deg,speed_deg_s=args.speed)
        elif args.action in ('jog_start', 'jog_keepalive', 'jog_stop'):
            payload.update(session_id=args.session, press_id=args.press)
            if args.action == 'jog_start':
                payload.update(axis=args.axis, direction=args.direction, speed_deg_s=args.speed)
        elif args.action=='plan':
            document=json.loads(args.file.read_text(encoding='utf-8'))
            if document.get('units')!='mm' or document.get('frame')!='robot_base':
                raise ValueError('Path units must be mm in robot_base')
            payload.update(session_id=args.session,points_mm=document['points_mm'],pitch_deg=document['pitch_deg'],speed_deg_s=args.speed)
        elif args.action=='execute':payload.update(session_id=args.session,plan_id=args.plan_id,workspace_clear=args.workspace_clear,stop_ready=args.stop_ready)
        elif args.action=='camera':
            endpoint='/api/camera';payload={'action':args.operation}
            if args.operation=='start':payload['mode']=args.mode
            elif args.operation in ('sample','calibration'):
                if not args.file:raise ValueError('--file is required')
                document=json.loads(args.file.read_text(encoding='utf-8'))
                payload.update({'document':document} if args.operation=='calibration' else document)
        result=request(endpoint,payload)
        if isinstance(result,dict) and result.get('job_id'):
            key=result['job_id'];deadline=time.monotonic()+300
            while time.monotonic()<deadline:
                time.sleep(.15);job=request('/api/jobs/'+key)
                if job['state']=='failed':raise ValueError(job['error'])
                if job['state']=='completed':result=job.get('result');break
            else:raise ValueError('Operation is still running; query status or explicitly stop it')
    print(json.dumps(redact_identifiers(result),ensure_ascii=False,indent=2,allow_nan=False))
if __name__=='__main__':
    if sys.stdout:sys.stdout.reconfigure(encoding='utf-8')
    try:main()
    except Exception as exc:
        print(json.dumps({'ok':False,'error':str(exc)},ensure_ascii=False),file=sys.stderr)
        raise SystemExit(1)
