"""Offline numerical acceptance; optional independent owner CAD comparison.

Run: python -B -m handeye.verify_cad --source D:/arms/outputs/angle_control_20261211
Prints JSON only. Does not connect devices, solve handeye, or write source data.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

from .api import robot_coordinates
from .robot_kinematics import load_model, model_sha256, pose_from_joint_angles


def verify(source=None):
    reference = None
    source_hashes = {}
    if source is not None:
        source = Path(source).resolve()
        sys.path.insert(0, str(source))
        from app.cad_tool import load_cad_tool_model
        from app.model import default_config
        reference = load_cad_tool_model(default_config())
        for name in ('app/cad_tool.py', 'app/tool_frame.py', 'app/model.py', 'config/tcp_cad_fixed.json'):
            source_hashes[name] = hashlib.sha256((source/name).read_bytes()).hexdigest()
    cases = [[0,0,0,0], [90,0,0,0], [-90,0,0,0], [0,0,0,90],
             [0,0,0,-90], [35,-25,40,-55]]
    rng = np.random.default_rng(20261212)
    cases += np.column_stack([rng.uniform(-100,100,40), rng.uniform(-15,25,40),
                              rng.uniform(-20,25,40), rng.uniform(-50,50,40)]).tolist()
    points = [[0,0,0], [.31,-.08,.23], [-.1,.15,.4]]
    metrics = dict(point_roundtrip_error_m=0., direction_roundtrip_error=0.,
                   inverse_matrix_error=0., chain_matrix_error=0.,
                   rotation_orthogonality_error=0., gripper_transform_error=0.)
    if reference:
        metrics.update(source_position_error_m=0., source_rotation_matrix_error=0.)
    for degrees in cases:
        baseline = None
        for opening in (-.4, 0., .7):
            state = pose_from_joint_angles(np.radians(degrees), gripper_angle_rad=opening)
            a, y, c = (np.array(state[k]) for k in ('T_base_ee','T_ee_tcp','T_base_tcp'))
            metrics['chain_matrix_error'] = max(metrics['chain_matrix_error'], float(np.max(np.abs(a@y-c))))
            metrics['inverse_matrix_error'] = max(metrics['inverse_matrix_error'],float(np.max(np.abs(np.array(state['T_ee_base'])@a-np.eye(4)))))
            metrics['rotation_orthogonality_error'] = max(metrics['rotation_orthogonality_error'],float(np.max(np.abs(a[:3,:3].T@a[:3,:3]-np.eye(3)))))
            if baseline is None:
                baseline = a, y, c
            else:
                metrics['gripper_transform_error'] = max(metrics['gripper_transform_error'],max(float(np.max(np.abs(x-z))) for x,z in zip(baseline,(a,y,c))))
            if reference:
                expected = reference.forward_geometric(degrees, gripper_angle_deg=float(np.degrees(opening)))
                for key in ('T_base_ee','T_ee_tcp','T_base_tcp'):
                    expected_t, actual = np.array(expected[key]), np.array(state[key])
                    metrics['source_position_error_m'] = max(metrics['source_position_error_m'],float(np.linalg.norm(actual[:3,3]-expected_t[:3,3]*.001)))
                    metrics['source_rotation_matrix_error'] = max(metrics['source_rotation_matrix_error'],float(np.max(np.abs(actual[:3,:3]-expected_t[:3,:3]))))
            for point in points:
                r = robot_coordinates(np.radians(degrees), point_base=point, gripper_angle_rad=opening)
                metrics['point_roundtrip_error_m'] = max(metrics['point_roundtrip_error_m'],r['roundtrip_error_ee'],r['roundtrip_error_tcp'])
            r = robot_coordinates(np.radians(degrees), direction_base=[.2,-.3,.4], gripper_angle_rad=opening)
            metrics['direction_roundtrip_error'] = max(metrics['direction_roundtrip_error'],r['roundtrip_error_ee'],r['roundtrip_error_tcp'])
    limits = {key: (1e-9 if key == 'source_position_error_m' else 1e-12) for key in metrics}
    assert all(value <= limits[key] for key,value in metrics.items()), metrics
    return dict(status='passed', device_access=False, physical_accuracy_verified=False,
                input_kind='offline_geometric_joint_deltas_from_STEP', model_sha256=model_sha256(load_model()),
                geometric_poses=len(cases), pose_opening_cases=len(cases)*3,
                point_roundtrips=len(cases)*3*len(points)*2,
                metrics=metrics, tolerances=limits, independent_source_hashes=source_hashes,
                meaning='Numerical geometry consistency, not measured robot accuracy')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', help='Optional owner angle_control directory; imports pure offline geometry')
    args = parser.parse_args()
    print(json.dumps(verify(args.source), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
