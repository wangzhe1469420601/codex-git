"""Explicit integration run: simulation only, optional live camera, never real serial."""
import argparse
import json
from pathlib import Path
import time
import urllib.request
import urllib.error
ROOT=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser();parser.add_argument('--live-camera',action='store_true');parser.add_argument('--runtime',type=Path);args=parser.parse_args()
runtime=json.loads((args.runtime or ROOT/'data/runtime.json').read_text())
def request(path,payload=None):
    req=urllib.request.Request(runtime['url']+path,data=json.dumps(payload).encode() if payload is not None else None,headers={'Content-Type':'application/json','X-Arm-Token':runtime['token']})
    try:
        with urllib.request.urlopen(req,timeout=10) as response:value=json.load(response)
    except urllib.error.HTTPError as exc:raise RuntimeError(json.load(exc)['error']) from None
    if not value['ok']:raise RuntimeError(value['error'])
    result=value['result']
    if payload is not None and isinstance(result,dict) and result.get('job_id'):
        key=result['job_id'];deadline=time.monotonic()+45
        while time.monotonic()<deadline:
            time.sleep(.05);job=request('/api/jobs/'+key)
            if job['state']=='failed':raise RuntimeError(job['error'])
            if job['state']=='completed':return job['result']
        raise RuntimeError('Integration job timeout')
    return result
def control(action,**payload):return request('/api/control',dict(action=action,**payload))
def camera(action,**payload):return request('/api/camera',dict(action=action,**payload))
report={'serial_hardware_opened':False,'hardware_motion_commands_sent':0,'checks':{}}
control('mode',mode='simulation')
diag=control('diagnose');assert diag['transport_closed'] and len(diag['servos'])==6
report['checks']['one_shot_diagnostic']=True
state=control('begin',owner='codex');sid=state['session_id'];assert state['torque_enabled'] and state['torque_verified']
for axis in ('base','shoulder','elbow','wrist','gripper'):
    control('jog',session_id=sid,axis=axis,delta_deg=.439453125,speed_deg_s=10)
report['checks']['all_five_discrete_axes']=True
state=request('/api/status')['control'];p=state['position_mm'];pitch=state['pitch_deg']
points=[[p[0]-10,p[1],p[2]],[p[0]-10,p[1]+10,p[2]+5],[p[0],p[1]+10,p[2]],p]
plan=control('plan',session_id=sid,points_mm=points,pitch_deg=pitch,speed_deg_s=10)
result=control('execute',session_id=sid,plan_id=plan['plan_id'])
report['checks']['cartesian_route_completed']=not result['execution']['running'] and result['execution']['completed']==result['execution']['total']
result=control('end',session_id=sid);assert result['end_verified'] and not result['connected'] and result['torque_enabled']
report['checks']['codex_end_keeps_torque_and_releases_connection']=True
camera('start',mode='demo')
for _ in range(100):
    if request('/api/status')['camera']['frame_id']:break
    time.sleep(.05)
frozen=camera('freeze');sample=camera('sample',frame_id=frozen['frame_id'],pixels=[[270,160],[290,160],[310,180]],clearance_mm=60)
assert sample['points_base_mm'] and not sample['usable_for_robot']
report['checks']['image_path_reconstructed_with_demo_isolation']=True
report['image_path_samples']=len(sample['points_base_mm'])
camera('stop');assert not request('/api/status')['camera']['running']
report['checks']['camera_stop_releases_stream']=True
if args.live_camera:
    try:
        camera('start',mode='live');deadline=time.monotonic()+14
        while time.monotonic()<deadline:
            current=request('/api/status')['camera']
            if current['frame_id']:
                report['live_camera']={'verified':True,'width':current['width'],'height':current['height'],'fps':current['fps'],'age_ms':current['age_ms'],'identity':current['identity']}
                with urllib.request.urlopen(runtime['url']+'/api/camera.jpg?kind=color') as response:(ROOT/'evidence/live-camera.jpg').write_bytes(response.read())
                break
            if not current['running']:
                report['live_camera']={'verified':False,'error':current['message']};break
            time.sleep(.2)
        else:report['live_camera']={'verified':False,'error':'No complete frame in 14 seconds'}
    finally:
        camera('stop')
control('mode',mode='simulation')
(ROOT/'evidence/integration.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=True,indent=2))
