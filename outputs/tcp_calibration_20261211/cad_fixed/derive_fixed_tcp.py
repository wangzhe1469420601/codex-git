"""Reuse hash-bound CAD feature extraction to define a body-fixed virtual TCP."""
from pathlib import Path
import hashlib
import json
import math

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent
CONFIG = ROOT.parent / 'angle_control_20261211/config/tcp_cad_fixed.json'


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def translation(point):
    return [[float(i == j) for j in range(3)]+[point[i]] for i in range(3)]+[[0, 0, 0, 1]]


def difference(a, b):
    return [x-y for x, y in zip(a, b)]


def midpoint(a, b):
    return [(x+y)/2 for x, y in zip(a, b)]


def main():
    geometry_path = ROOT / 'geometry/geometry.json'
    axes_path = ROOT / 'field/cad-arm-axis-constraints.json'
    g, axes = read(geometry_path), read(axes_path)
    checks = []
    for key, source in g['source_files'].items():
        actual = digest(source['path'])
        checks.append({'source': key, 'path': source['path'], 'sha256': actual,
                       'matches_previous_extraction': actual == source['sha256']})
    checks.append({'source': 'official_arm', 'path': axes['source_path'],
                   'sha256': digest(axes['source_path']),
                   'matches_previous_extraction': digest(axes['source_path']) == axes['source_sha256']})
    if not all(c['matches_previous_extraction'] for c in checks):
        raise ValueError('CAD source changed; re-extract before using dimensions')
    points = g['points']
    fixed = midpoint(points['left_front_fixed']['C_mm'], points['right_front_fixed']['C_mm'])
    lengths = [points[f'{side}_tip_front_face_centroid']['G_mm'][0]
               - points[f'{side}_front_moving']['G_mm'][0] for side in ('left', 'right')]
    if abs(lengths[0]-lengths[1]) > 1e-6:
        raise ValueError('Finger structural dimensions disagree')
    length = sum(lengths)/2
    # A virtual construction from BODY-fixed pivots and a rigid finger dimension.
    # It is defined once; this is not the instantaneous midpoint of moving tips.
    tcp = [fixed[0]+length, fixed[1], fixed[2]]
    base = [axes['axes']['base']['line_point_C_mm'][0],
            axes['declared_motion_plane_y_C_mm'],
            axes['axes']['shoulder']['line_point_C_mm'][2]]
    joint_axes = {}
    for name, axis in axes['axes'].items():
        point = base if name == 'base' else axis['intersection_with_declared_motion_plane_C_mm']
        joint_axes[name] = {'point_mm': difference(point, base), 'direction': axis['direction_C']}
    profile = {
        'schema': 'cad-fixed-tcp/1', 'definition_id': 'body_fixed_front_projection_v1',
        'status': 'cad_nominal', 'hardware_xyz_ready': False,
        'definition': 'Body front fixed-pivot midpoint plus rigid finger front-pivot-to-end length along +G.X, on the central finger plate mid-plane',
        'selection_authority': '2026-12-12 user requested CAD-derived aperture-independent TCP',
        'selection_confirmed': True,
        'selection_confirmation': '2026-12-12 user explicitly accepted this TCP',
        'replaces_original_home_reference_for_this_profile': True,
        'is_original_home_tip_midpoint': False,
        'camera_calibration_required_for_definition': False,
        'gripper_opening_affects_tcp': False,
        'units': 'mm and degrees', 'transform_convention': 'p_A = T_A_B @ p_B; column vectors',
        'base_frame': 'B: base rotation axis at shoulder-axis height; +X CAD forward, +Y left, +Z up; not bottom mounting face',
        'base_origin_C_mm': base, 'T_C_B': translation(base),
        'T_B_C': translation([-v for v in base]),
        'tool_axes': {'X': 'gripper_forward', 'Y': 'gripper_left', 'Z': 'gripper_up'},
        'construction': {'fixed_pivot_midpoint_C_mm': fixed,
                         'finger_rigid_forward_offset_mm': length,
                         'left_right_offsets_mm': lengths,
                         'section': 'central 1.5 mm finger plate mid-plane'},
        'tcp_C_mm': tcp,
        'T_G_TCP_fixed': translation(difference(tcp, g['wrist']['bracket_midpoint_C_mm'])),
        'T_Wc_TCP_fixed': translation(difference(tcp, g['wrist']['origin_C_mm'])),
        'T_B_TCP_cad_pose': translation(difference(tcp, base)),
        'joint_axes_B': joint_axes,
        'CAD_pose_joint_deltas_deg': [0, 0, 0, 0],
        'encoder_mapping': None,
        'program_base_relation': 'Same shoulder-height base convention algebraically; physical encoder alignment not asserted',
        'source_files': {'geometry': {'path': str(geometry_path), 'sha256': digest(geometry_path)},
                         'arm_axes': {'path': str(axes_path), 'sha256': digest(axes_path)}},
        'verification': {'source_hashes': checks, 'source_hashes_match': True,
                         'cad_tip_midpoint_coincidence_mm': math.dist(tcp, midpoint(
                             points['left_tip_front_face_centroid']['C_mm'],
                             points['right_tip_front_face_centroid']['C_mm']))},
        'acceptance': {'cad_geometry': 'determined_nominal', 'physical_dimensions': 'not_measured',
                       'encoder_axis_mapping': 'pending_physical_acceptance',
                       'tool_motion': 'pending_physical_acceptance'},
    }
    CONFIG.write_text(json.dumps(profile, ensure_ascii=False, indent=2)+'\n', encoding='utf-8', newline='\n')
    print(json.dumps({'profile': str(CONFIG), 'position_B_mm': difference(tcp, base),
                      'position_Wc_mm': difference(tcp, g['wrist']['origin_C_mm']),
                      'source_hashes_match': True}, indent=2))


if __name__ == '__main__':
    main()
