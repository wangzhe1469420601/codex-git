"""Hash and summarize existing saved evidence. Never imports capture/control code."""
import hashlib
import itertools
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
HAND = Path('D:/codex/机械臂/eye_to_hand_20261211')
FIELD = Path('D:/arms/outputs/tcp_calibration_20261211/field')


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def fingerprint(path):
    path = Path(path)
    if not path.is_file():
        return {'path': str(path), 'exists': False, 'sha256': None}
    with path.open('rb') as source:
        digest = hashlib.file_digest(source, 'sha256').hexdigest()
    return {'path': str(path), 'exists': True, 'sha256': digest, 'bytes': path.stat().st_size}


def build():
    sources = {}
    files = {
        'cad_profile': ROOT/'outputs/angle_control_20261211/config/tcp_cad_fixed.json',
        'cad_tool': ROOT/'outputs/angle_control_20261211/app/cad_tool.py',
        'cad_tcp': ROOT/'outputs/angle_control_20261211/app/cad_tcp.py',
        'cad_axes': ROOT/'outputs/tcp_calibration_20261211/field/cad-arm-axis-constraints.json',
        'axis_diagnostic': FIELD/'axis_identification/real-session-diagnostic.json',
        'axis_report': FIELD/'axis_identification/real-session-diagnostic.md',
        'registration': FIELD/'registration/registration_result.json',
        'frame_comparison': FIELD/'frame-convention-comparison.json',
        'handoff': Path('D:/arms/collaboration/handoffs/handeye_01a26469.md'),
        'handeye_review': HAND/'docs/partial-data-review-20261212.md',
        'handeye_report': HAND/'evidence/analysis-20261212/report.json',
        'provisional_kinematics': HAND/'config/robot_kinematics.json',
    }
    sources.update({key: fingerprint(path) for key, path in files.items()})
    profile = read(files['cad_profile'])
    for entry in profile['verification']['source_hashes']:
        actual = fingerprint(entry['path'])
        actual.update(declared_sha256=entry['sha256'], matches_declared=actual['sha256'] == entry['sha256'])
        sources['cad_origin_'+entry['source']] = actual
    poses, frames = [], []
    for number in (1, 3, 4, 5, 6, 7, 8, 9):
        name = f'sample-{number:03}'
        folder = HAND/'evidence/calibration-20261212'/name
        path = folder/'stationary-sample.json'
        sources[name] = fingerprint(path)
        saved = read(path)
        poses.append({'sample': name, 'ticks': saved['positions_ticks'],
                      'fit_role': 'holdout' if number == 5 else 'fit',
                      'stationary_verified': saved['stationary_verified'],
                      'fk_verified': saved['fk_verified'],
                      'rigid_mount_confirmed': saved['board']['rigid_mount_confirmed'],
                      'recorded_at': saved['recorded_at'],
                      'absolute_cad_angles_deg': None,
                      'shoulder_feedback_sum': sum(saved['positions_ticks'][1:3])})
        for detection in saved['detections']:
            frame = fingerprint(folder/'camera'/detection['frame']['file'])
            frame.update(declared_sha256=detection['frame']['sha256'],
                         matches_declared=frame['sha256'] == detection['frame']['sha256'])
            frames.append(frame)
    pairs = []
    for a, b in itertools.combinations(poses, 2):
        delta = [v-u for u, v in zip(a['ticks'], b['ticks'])]
        changed = [i for i, value in enumerate(delta) if value != 0]
        if len(changed) == 1:
            pairs.append({'from': a['sample'], 'to': b['sample'],
                          'servo_id': [11, 12, 13, 14, 15, 1][changed[0]], 'delta_ticks': delta})
    diagnostic, registration = read(files['axis_diagnostic']), read(files['registration'])
    return {'schema': 'encoder-cad-evidence-audit/1', 'device_access': False,
            'source_files': sources, 'saved_poses': poses, 'frames': frames,
            'all_24_frame_hashes_match': len(frames) == 24 and all(f['matches_declared'] for f in frames),
            'encoder_span_ticks': {str(servo): max(p['ticks'][i] for p in poses)-min(p['ticks'][i] for p in poses)
                                   for i, servo in enumerate((11, 12, 13, 14, 15, 1))},
            'strict_single_encoder_pairs': pairs,
            'axis_diagnostic': {k: diagnostic[k] for k in ('calibration_passed', 'sample_count', 'frame_count',
                                                         'strict_single_joint_pair_count', 'physical_conclusions')},
            'registration': {k: registration[k] for k in ('status', 'accepted_T_cam_G_mm',
                                                         'accepted_q_current_rad', 'physical_accuracy_verified')},
            'mapping': None, 'hardware_xyz_ready': False,
            'reason': 'No independently measured signed CAD joint angles or absolute mechanical datum registration.'}


if __name__ == '__main__':
    result = build()
    (HERE/'evidence-audit.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({'saved_poses': len(result['saved_poses']), 'verified_frames': len(result['frames']),
                      'all_frame_hashes_match': result['all_24_frame_hashes_match'],
                      'strict_pairs': len(result['strict_single_encoder_pairs']),
                      'encoder_span_ticks': result['encoder_span_ticks'], 'mapping': None}))
