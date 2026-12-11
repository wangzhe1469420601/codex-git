"""Compare two existing numerical wrist conventions without using devices."""
from pathlib import Path
import hashlib
import json
import math
import sys
import numpy as np

ROOT=Path(__file__).resolve().parent
CONTROL=ROOT.parents[1]/'angle_control_20261211'
HANDEYE=Path('D:/codex/机械臂/eye_to_hand_20261211')
sys.path.insert(0,str(CONTROL))
sys.path.insert(0,str(HANDEYE))
from app.tool_frame import load_tool_model
from app.model import load_config
from handeye.robot_kinematics import load_model,pose_from_ticks


def main():
    model=load_tool_model(CONTROL/'config/tool_frame_simulation.json',load_config(CONTROL/'config/arm.json'),'simulation')
    handeye=load_model(HANDEYE/'config/robot_kinematics.json')
    declared=np.diag([-1.,-1.,1.])
    poses=[[2040,2040,2049,2140,2567,2514],[2066,2058,2029,2153,2572,2510],
           [2137,2059,2029,2195,2663,2510],[1800,2100,1996,1800,2300,2514]]
    checks=[]
    for ticks in poses:
        f=model.forward(ticks)
        yaw,s,e,w=model._angles(ticks)
        pitch=s+e+w-math.pi/2
        program_pre_mount=np.asarray(model._basis(yaw,pitch))@np.asarray(model.mount).T
        wrist_position=np.asarray(f['position_mm'])-np.asarray(f['rotation'])@np.asarray(model.offset)
        other=np.asarray(pose_from_ticks(ticks,handeye)['T_base_ee'])
        relation=other[:3,:3].T@program_pre_mount
        rotation_error=float(np.max(np.abs(relation-declared)))
        position_error=float(np.linalg.norm(wrist_position-other[:3,3]*1000))
        assert rotation_error<1e-12 and position_error<1e-9
        checks.append({'ticks':ticks,'rotation_matrix_max_error':rotation_error,'wrist_origin_error_mm':position_error})
    source_paths=[CONTROL/'app/tool_frame.py',CONTROL/'config/tool_frame_simulation.json',
                  HANDEYE/'handeye/robot_kinematics.py',HANDEYE/'config/robot_kinematics.json']
    transform=np.eye(4);transform[:3,:3]=declared
    result={'schema':'wrist-frame-convention-comparison/1','device_access':False,
        'status':'numerical_convention_verified_only','T_handeye_EE_program_pre_mount':transform.tolist(),
        'meaning':'Program pre-mount wrist equals handeye EE rotated 180 degrees about its local Z; same nominal origin.',
        'assumptions':['Same nominal base origin and upper/forearm geometry','Existing identical encoder geometric mapping'],
        'physical_equivalence_verified':False,'T_cam_target_is_wrist':False,
        'wrist_to_tcp_requires_separate_measurement':True,'checks':checks,
        'source_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}}
    (ROOT/'frame-convention-comparison.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n','utf-8',newline='\n')
    print(json.dumps({'checks':len(checks),'rotation_relation':'Rz(180deg)','physical_equivalence_verified':False}))


if __name__=='__main__':main()
