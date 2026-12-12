"""Assemble measured stationary samples and solve only with sufficient coverage."""

import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .acquisition import stable_feedback
from .camera import write_json
from .robot_kinematics import (load_model, pose_from_ticks, model_sha256,
                               DEFAULT_MODEL_PATH, MissingEncoderMapping, frame_contract)
from .solver import solve_samples
from .validation import evaluate_samples,evaluate_depth_consistency


def assemble(root,scope,model):
    samples=[];excluded=[];depth_reports=[]
    for folder in sorted(Path(root).glob('sample-*')):
        path=folder/'stationary-sample.json'
        if not path.exists():
            excluded.append({'sample':folder.name,'reason':'no_stationary_capture'});continue
        record=json.loads(path.read_text(encoding='utf-8'))
        if not record.get('ok'):
            excluded.append({'sample':folder.name,'reason':record.get('error')});continue
        stable_feedback(record['robot_rows'],scope)
        detection=record['detections'][len(record['detections'])//2]
        frame=detection['frame'];file=folder/'camera'/frame['file']
        if hashlib.sha256(file.read_bytes()).hexdigest()!=frame['sha256']:
            raise ValueError(f'Frame hash mismatch: {folder.name}')
        timestamp=frame['host_received_monotonic_ns']
        nearest=min(record['robot_rows'],key=lambda r:abs(r['request_end_ns']-timestamp))
        ticks=nearest['state']['positions']
        try:
            pose=pose_from_ticks(ticks,model,servo_ids=nearest['state']['ids'])
        except MissingEncoderMapping as exc:
            excluded.append({'sample':folder.name,'reason':'actual_encoder_mapping_unavailable',
                             'missing_fields':exc.missing_fields,'raw_ticks':ticks,
                             'source_record':str(path),'frame_sha256':frame['sha256']})
            continue
        camera=record['camera']['color']
        sample={k:v for k,v in detection.items() if k!='frame'}
        sample.update(**frame_contract(model), sample_id=folder.name,T_base_ee=pose['T_base_ee'],camera=camera,
                      raw_ticks=ticks,pose_evidence=pose,frame_sha256=frame['sha256'],
                      frame_host_monotonic_ns=timestamp,robot_host_received_ns=nearest['request_end_ns'],
                      nearest_host_receive_delta_ms=abs(nearest['request_end_ns']-timestamp)/1e6,
                      stationary_interval_host_monotonic_ns=record['stationary_interval_host_monotonic_ns'],
                      evidence_kind='physical_with_cad_fk',fk_verified=pose['fk_verified'],
                      dataset_role='heldout' if int(folder.name.split('-')[-1])%5==0 else 'fit')
        samples.append(sample)
        with np.load(file) as arrays:
            depth=evaluate_depth_consistency(detection,arrays['depth_raw'],camera['intrinsics'],camera['distortion'],
                                             depth_scale_m=record['camera']['depth_scale_m_per_raw_unit'])
        depth_reports.append({'sample_id':folder.name,**{k:v for k,v in depth.items() if k!='point_residuals'}})
    return samples,excluded,depth_reports


def angle_invariants(samples):
    rows=[]
    for i,left in enumerate(samples):
        for right in samples[:i]:
            a,b=np.asarray(left['T_base_ee']),np.asarray(right['T_base_ee'])
            c,d=np.asarray(left['T_cam_target']),np.asarray(right['T_cam_target'])
            robot=float(np.degrees(np.linalg.norm(cv2.Rodrigues(a[:3,:3].T@b[:3,:3])[0])))
            vision=float(np.degrees(np.linalg.norm(cv2.Rodrigues(c[:3,:3].T@d[:3,:3])[0])))
            rows.append({'left':left['sample_id'],'right':right['sample_id'],
                         'robot_deg':robot,'vision_deg':vision,'absolute_difference_deg':abs(robot-vision)})
    return {'pair_count':len(rows),'max_difference_deg':max((x['absolute_difference_deg'] for x in rows),default=None),
            'mean_difference_deg':float(np.mean([x['absolute_difference_deg'] for x in rows])) if rows else None,
            'max_robot_relative_angle_deg':max((x['robot_deg'] for x in rows),default=None),'pairs':rows,
            'meaning':'Rotation-angle conjugacy consistency only; no absolute metrology'}


def analyze(root,output,scope_path='config/acquisition-scope-20261212.json',model_path=DEFAULT_MODEL_PATH):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    scope=json.loads(Path(scope_path).read_text(encoding='utf-8'));model=load_model(model_path)
    samples,excluded,depth=assemble(root,scope,model)
    fit=[s for s in samples if s['dataset_role']=='fit'];held=[s for s in samples if s['dataset_role']=='heldout']
    report={**frame_contract(model),'created_at':datetime.now().astimezone().isoformat(),'status':'pending',
            'sample_count':len(samples),'fit_count':len(fit),'heldout_count':len(held),
            'excluded':excluded,'model_sha256':model_sha256(model),'model_status':model['status'],
            'sampling_split':'sample numeric suffix divisible by 5 held out, before solving',
            'angle_invariants':angle_invariants(samples),'depth_consistency':depth,'T_base_cam':None,
            'physical_accuracy_verified':False,'grasp_ready':False}
    write_json(output/'samples.json',{'samples':samples,'model':model,'scope':scope})
    reasons=[]
    if len(fit)<15:reasons.append('fewer_than_15_fit_poses')
    if len(held)<5:reasons.append('fewer_than_5_independent_heldout_poses')
    if any(s.get('reason')=='actual_encoder_mapping_unavailable' for s in excluded):
        reasons.append('actual_encoder_mapping_unavailable')
    if any(s.get('fk_verified') is not True for s in samples):
        reasons.append('physical_fk_unverified')
    if reasons:
        report.update(status='mapping_unavailable' if 'actual_encoder_mapping_unavailable' in reasons else 'insufficient_data',blocking_reasons=reasons)
    else:
        try:
            solution=solve_samples(fit)
            validation=evaluate_samples(held,solution['T_base_cam'],solution['T_ee_target'])
            solution.update(**frame_contract(model),camera=samples[0]['camera'],depth_scale_m_per_raw_unit=.001,
                            quaternion_order='xyzw',resolution=[1280,720],
                            model=model,calibrated_at=report['created_at'],
                            heldout_validation=validation,physical_accuracy_verified=False,
                            status='model_based_candidate_pending_independent_physical_reference')
            write_json(output/'calibration.candidate.json',solution)
            report.update(status=solution['status'],heldout_validation=validation,
                          candidate_file='calibration.candidate.json')
        except ValueError as exc:
            report.update(status='solve_rejected',blocking_reasons=[str(exc)])
    write_json(output/'report.json',report)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root');parser.add_argument('output')
    args=parser.parse_args();r=analyze(args.root,args.output)
    print(json.dumps({k:r.get(k) for k in ('status','sample_count','fit_count','heldout_count','blocking_reasons','grasp_ready')},indent=2))


if __name__=='__main__':main()
