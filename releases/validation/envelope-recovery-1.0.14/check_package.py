"""Acceptance of packaged application, on an isolated port in simulation only."""
from pathlib import Path
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import hashlib
import json
import subprocess
import time

ROOT=Path(__file__).resolve().parent
APP=Path(r"D:\arms\outputs\robot_control\Arm-Studio-1.0")
RELEASE=Path('D:/arms/work/robot_control/envelope-recovery-1.0.14/release/ArmStudio')
EXE=RELEASE/'ArmStudio.exe'
report=dict(version='1.0.14',passed=False,hardware_access=False,checks=[],
            executable_sha256=hashlib.sha256(EXE.read_bytes()).hexdigest())
process=None
address=token=None

def request(path,payload=None):
    headers={'Content-Type':'application/json'}
    if token: headers['X-Arm-Token']=token
    req=Request(address+path,headers=headers,data=json.dumps(payload).encode() if payload is not None else None)
    with urlopen(req,timeout=3) as response: value=json.load(response)
    if value.get('ok') is not True: raise RuntimeError('Packaged request failed')
    value=value['result']
    if payload is not None and isinstance(value,dict) and value.get('job_id'):
        for _ in range(250):
            job=request('/api/jobs/'+value['job_id'])
            if job['state']=='completed': return job['result']
            if job['state']=='failed': raise RuntimeError('Packaged control job failed: '+str(job.get('error','unknown')))
            time.sleep(.02)
        raise RuntimeError('Packaged job timed out')
    return value

def launch():
    global process,address,token
    address=token=None
    process=subprocess.Popen([str(EXE),'--port','0','--no-browser'],cwd=RELEASE,creationflags=subprocess.CREATE_NO_WINDOW)
    for _ in range(150):
        if process.poll() is not None: raise RuntimeError('Package exited during boot')
        try:
            runtime=json.loads((RELEASE/'data/runtime.json').read_text(encoding='utf-8'))
            if runtime.get('running'):
                address,token=runtime['url'],runtime['token']
                if not address.startswith('http://127.0.0.1:') or address.endswith(':8766'):
                    raise RuntimeError('Package must use isolated port')
                state=request('/api/status')
                if state['version']=='1.0.14': return state
        except (OSError,ValueError): pass
        time.sleep(.1)
    raise RuntimeError('Package startup timeout')

def close():
    if process is not None and process.poll() is None:
        request('/api/shutdown',{})
        process.wait(timeout=10)

def idle():
    for _ in range(150):
        state=request('/api/status')['control']
        if not state['busy']: return state
        time.sleep(.02)
    raise RuntimeError('Control did not become idle')

try:
    state=launch()
    assert state['control']['mode']=='simulation' and not state['control']['connected'] and not state['camera']['running']
    report['checks'].append('isolated_simulation_startup_no_devices')
    for path in (APP/'static').rglob('*'):
        if not path.is_file(): continue
        route='/' if path.name=='index.html' else '/'+path.relative_to(APP/'static').as_posix()
        with urlopen(address+route,timeout=3) as response: actual=response.read()
        assert hashlib.sha256(actual).digest()==hashlib.sha256(path.read_bytes()).digest()
    report['checks'].append('all_packaged_static_assets_match_final_sources')
    for body in ({'action':'begin'},{'action':'stop','padding':'x'*8000}):
        denied=Request(address+'/api/control',data=json.dumps(body).encode(),headers={'Content-Type':'application/json'})
        try:
            urlopen(denied,timeout=3)
            raise AssertionError('Unauthenticated package request accepted')
        except HTTPError as error:
            assert error.code==403
            error.close()
        assert not request('/api/status')['control']['connected']
    report['checks'].append('unauthenticated_bodies_return_403_without_mutation')
    begun=request('/api/control',{'action':'begin','owner':'manual','full_range_control':True,'confirm_range':True})
    sid=begun['session_id']
    granted=begun
    assert granted['manual_range']['enabled']
    before={a['key']:a['angle_deg'] for a in granted['axes']}
    for index,axis in enumerate(('base','shoulder','elbow','wrist','gripper')):
        payload={'session_id':sid,'press_id':'package-wide-'+str(index)}
        accepted=request('/api/control',dict(action='jog_start',axis=axis,direction=1,speed_deg_s=8.7890625,**payload))
        assert accepted['accepted']
        end=time.monotonic()+1.0
        while time.monotonic()<end:
            time.sleep(.08)
            request('/api/control',dict(action='jog_keepalive',**payload))
        request('/api/control',dict(action='jog_stop',**payload))
        current=idle()
        angle=next(a['angle_deg'] for a in current['axes'] if a['key']==axis)
        assert angle-before[axis]>64*360/4096
        time.sleep(.12)
        assert next(a['angle_deg'] for a in request('/api/status')['control']['axes'] if a['key']==axis)==angle
    report['checks'].append('five_packaged_axes_exceed_old_envelope_and_stop')
    saved=request('/api/control',{'action':'initial_save','session_id':sid,'confirm_save':True,'accept_actual':True})['initial_position']
    assert saved['mode']=='simulation' and saved['angle_convention']=='roarm-existing-gripper-a-factory-v1'
    assert len(saved['positions'])==6 and len(saved['angles'])==5
    assert abs(saved['angles']['gripper']-(saved['positions']['1']*360/4096-90))<1e-8
    assert not (RELEASE/'data/initial-position-hardware.json').exists()
    report['checks'].append('saved_actual_pose_and_factory_gripper_convention')
    ended=request('/api/control',{'action':'end','session_id':sid})
    assert ended['end_verified'] and ended['torque_enabled'] and not ended['connected']
    assert not ended['manual_range']['enabled']
    close()
    restarted=launch()
    current=restarted['control']
    assert not current['connected'] and not current['manual_range']['enabled'] and not restarted['camera']['running']
    assert current['initial_position']==saved
    assert current['axes'][0]['angle_deg']!=saved['angles']['base']
    report['checks'].append('restart_restores_record_only_no_pose_motion_or_grant')
    report['passed']=True
except Exception as exc:
    report['error']=type(exc).__name__+': '+str(exc)
    raise
finally:
    try: close()
    except Exception:
        report['passed']=False
    if process is not None and process.poll() is None:
        process.kill()
        process.wait(timeout=3)
        report['passed']=False
    report['process_exited']=process is None or process.poll() is not None
    (ROOT/'release-acceptance.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))
