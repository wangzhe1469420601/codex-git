"""Stage-one read-only handshake and bounded telemetry; never acquires control."""
from pathlib import Path
import argparse
import json
import sys
import time
from datetime import datetime, timezone, timedelta

RUNTIME = Path(__file__).resolve().parents[2]/'angle_control_20261211/runtime'
sys.path.insert(0,str(RUNTIME))
from arm_absolute_client.transport import SerialTransport
from arm_absolute_client.protocol import active_home_identity

KEYS = ('protocol','firmware','board','state','phase','reason','powered','supply_mv',
        'feedback_valid','feedback_age_ms','stationary','reached','torque_on','lease',
        'positions','speeds','moving','torques','ids','home','saved_at','home_hash',
        'limits','fault_active','fault_event_id','fault','target_writes','hold_writes',
        'startup_attempts','profile_verified','recoverable')


def observe(transport, pause=time.sleep):
    result={'stage':1,'date':datetime.now(timezone(timedelta(hours=8))).isoformat(),
            'operations':[],'motion_commands':0,'reset_or_recovery_commands':0,
            'serial_closed':False,'observations':[],'read_completed':False}
    try:
        transport.open()
        # Hello is required for the protocol sequence handshake. No begin/lease.
        for op in ('hello','status','status'):
            result['operations'].append(op)
            status=transport.request(op)
            result['observations'].append({key:status.get(key) for key in KEYS})
            if status.get('lease') or not status.get('stationary'):
                break
            if op == 'hello' or len(result['observations']) < 3:
                pause(.15)
        result['read_completed']=True
    except Exception as exc:
        result['error']={'type':type(exc).__name__,'message':str(exc)}
        status=getattr(exc,'status',None)
        if isinstance(status,dict):
            result['rejected_reply_status']={key:status.get(key) for key in KEYS}
    finally:
        transport.close()
        result['serial_closed']=True
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',action='store_true')
    parser.add_argument('--port',default='COM3')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if not args.run:
        print(json.dumps({'mode':'plan','device_access':False,'operations':['hello','status','status'],
                          'motion_commands':0,'recovery_commands':0,'dtr':False,'rts':False}))
        return 0
    if args.output is None or args.output.exists():
        parser.error('A new evidence output path is required; no automatic repeat')
    transport=SerialTransport(args.port,timeout=3.0,read_only_home_identity=active_home_identity())
    result=observe(transport)
    result['port']=args.port
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x',encoding='utf-8',newline='\n') as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2)
        stream.write('\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if result['read_completed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
