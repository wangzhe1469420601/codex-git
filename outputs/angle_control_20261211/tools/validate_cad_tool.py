"""Offline CAD/analytic kinematics checks. No controller or device is constructed.

Prints the complete JSON report to stdout unless --output is supplied. The
encoder mapping is a simulation convention, not physical calibration evidence.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from app.cad_tcp import CadTcpModel, multiply
from app.model import HOME_TICKS, TICKS_PER_DEGREE, default_config
from app.tool_frame import ToolFrameError

POSITION_TOLERANCE_MM = 1e-6
ROTATION_TOLERANCE = 1e-10
REFERENCE_TICKS = [2048, 2048, 2048, 2048, 2048, 2514]
SPATIAL_KEYS = ('position_mm', 'rotation', 'T_base_tcp', 'T_base_ee', 'T_ee_tcp')


def require(condition, message):
    # Keep report validation active under python -O as well.
    if not condition:
        raise AssertionError(message)


def matrix_error(actual, expected):
    require(len(actual) == len(expected), 'Matrix row count differs')
    require(all(len(a) == len(b) for a, b in zip(actual, expected)),
            'Matrix column count differs')
    return max(abs(a-b) for row_a, row_b in zip(actual, expected)
               for a, b in zip(row_a, row_b))


def cad_angles(ticks):
    """Independent declared simulation map; do not read model.mapping."""
    return [180-ticks[0]*360/4096, ticks[1]*360/4096-180,
            ticks[3]*360/4096-180, ticks[4]*360/4096-180]


def simulated_ticks(base=0., shoulder=0., elbow=0., wrist=0., gripper=2514):
    s = round(2048+shoulder*4096/360)
    return [round(2048-base*4096/360), s, 4096-s,
            round(2048+elbow*4096/360), round(2048+wrist*4096/360), gripper]


def compare_pose(actual, expected):
    error = math.dist(actual['position_mm'], expected['position_B_mm'])
    rotation_error = matrix_error(actual['rotation'], expected['rotation_B_TCP'])
    require(error <= POSITION_TOLERANCE_MM, f'POE position error: {error} mm')
    require(rotation_error <= ROTATION_TOLERANCE, f'POE rotation error: {rotation_error}')
    require(matrix_error(actual['T_base_tcp'], expected['T_B_TCP']) <= POSITION_TOLERANCE_MM,
            'TCP homogeneous transform differs from POE')
    require(matrix_error(multiply(actual['T_base_ee'], actual['T_ee_tcp']),
                         actual['T_base_tcp']) <= 1e-10, 'EE/TCP transform chain differs')
    for key in ('T_base_tcp', 'T_base_ee', 'T_ee_tcp'):
        require(actual[key][3] == [0., 0., 0., 1.], f'{key} is not homogeneous')
    require(actual['device_access'] is False, 'State must remain offline')
    require(actual['angle_mapping_status'] == 'simulation_only', 'Mapping status is not explicit')
    return {'position_error_mm': error, 'rotation_matrix_error': rotation_error}


def check_geometry(model, reference, angles, opening):
    state = model.forward_geometric(angles, gripper_angle_deg=opening)
    metrics = compare_pose(state, reference.forward(angles))
    zero_opening = model.forward_geometric(angles)
    for key in SPATIAL_KEYS:
        require(state[key] == zero_opening[key], f'Gripper changes {key}')
    require(abs(state['gripper']['angle_deg']-opening) < 1e-10, 'Gripper angle lost')
    require(abs(state['gripper']['opening_angle_deg']+opening) < 1e-10,
            'Opening angle must negate the encoder angle')
    require(state['gripper']['spatially_decoupled'] is True, 'Gripper decoupling is not declared')
    return metrics


def check_direction(model, reference, ticks, axis, sign):
    before = model.state(ticks)
    expected = reference.forward(cad_angles(ticks))
    compare_pose(before, expected)
    if axis == 3:
        target = ticks[:]
        # Existing T positive command means opening, hence decreasing ticks.
        target[5] -= sign*round(5*TICKS_PER_DEGREE)
        after = model.state(target)
        for key in SPATIAL_KEYS:
            require(after[key] == before[key], f'T command changes {key}')
        require(target[:5] == ticks[:5], 'T changes an arm joint')
        require(sign*(after['gripper']['opening_angle_deg']-
                      before['gripper']['opening_angle_deg']) > 0, 'T direction reversed')
        return {'position_error_mm': 0., 'target_ticks': target,
                'opening_delta_deg': after['gripper']['opening_angle_deg']-
                                     before['gripper']['opening_angle_deg']}
    delta = [0., 0., 0.]
    delta[axis] = sign*3.
    plan = model.plan(ticks, delta)
    after = model.state(plan['targets_ticks'])
    compare_pose(after, reference.forward(cad_angles(plan['targets_ticks'])))
    world = [b-a for a, b in zip(before['position_mm'], after['position_mm'])]
    rotation = expected['rotation_B_TCP']
    local = [sum(rotation[i][j]*world[i] for i in range(3)) for j in range(3)]
    error = math.dist(local, delta)
    require(error <= model.position_tolerance_mm, f'Local XYZ error: {error} mm')
    require(sign*local[axis] > 2., 'Requested XYZ direction not achieved')
    requested = [before['position_mm'][i]+sum(rotation[i][j]*delta[j] for j in range(3))
                 for i in range(3)]
    require(math.dist(plan['requested_position_mm'], requested) <= 1e-9,
            'Requested XYZ direction does not follow POE tool axes')
    require(plan['samples_ticks'][0] == ticks, 'Path loses exact start ticks')
    require(plan['samples_ticks'][-1] == plan['targets_ticks'], 'Path misses its target')
    require(all(s[5] == ticks[5] for s in plan['samples_ticks']), 'XYZ changes T')
    require(all(s[1]+s[2] == 4096 for s in plan['samples_ticks']), 'Shoulder pair is inconsistent')
    require(all(max(abs(a-b) for a, b in zip(left, right)) <= model.max_sample_ticks
                for left, right in zip(plan['samples_ticks'], plan['samples_ticks'][1:])),
            'Path exceeds the tick interpolation bound')
    for step in plan['steps']:
        actual = reference.forward(cad_angles(step['targets_ticks']))['position_B_mm']
        require(math.dist(actual, step['requested_position_mm']) <=
                model.position_tolerance_mm+POSITION_TOLERANCE_MM, 'POE path residual is too large')
    return {'position_error_mm': error, 'actual_local_delta_mm': local,
            'target_ticks': plan['targets_ticks'], 'sample_count': len(plan['samples_ticks'])}


def check_roundtrip(model, reference, angles, seed, opening, strict):
    target = reference.forward(angles)
    kwargs = {'rotation': target['rotation_B_TCP']} if strict else {'pitch_deg': sum(angles[1:])}
    result = model.inverse_geometric(target['position_B_mm'], seed,
                                     gripper_angle_deg=opening, **kwargs)
    metrics = compare_pose(result['state'], target)
    require(max(abs(a-b) for a, b in zip(result['joint_deltas_deg'], angles)) < 1e-5,
            'IK changes the local geometric branch')
    require(abs(result['state']['gripper']['angle_deg']-opening) < 1e-10,
            'IK changes T')
    rounded = result['simulated_target_ticks']
    require(all(type(t) is int for t in rounded), 'Quantized targets must be integer ticks')
    require(rounded[1]+rounded[2] == 4096, 'IK shoulder pair is inconsistent')
    quantized = reference.forward(cad_angles(rounded))
    metrics['quantized_position_error_mm'] = math.dist(quantized['position_B_mm'], target['position_B_mm'])
    require(metrics['quantized_position_error_mm'] <= model.position_tolerance_mm,
            'Quantized IK position residual exceeds tolerance')
    return metrics


def check_rejection(operation, code):
    try:
        operation()
    except ToolFrameError as exc:
        require(exc.code == code, f'Expected {code}, received {exc.code}: {exc}')
        return {'rejection_code': exc.code}
    raise AssertionError(f'Expected rejection: {code}')


def run(seed=20261212, random_cases=80):
    from app.cad_tool import CadToolModel, cad_motion_profile, load_cad_tool_model

    model = load_cad_tool_model(default_config())
    reference = CadTcpModel.load()
    rng = random.Random(seed)
    cases = []

    def record(group, inputs, operation):
        case = {'group': group, **inputs}
        try:
            case.update(operation())
            case['passed'] = True
        except Exception as exc:
            case.update(passed=False, error_type=type(exc).__name__, error=str(exc))
        cases.append(case)

    fixed = [[0., 0., 0., 0.], [90., 0., 0., 0.], [-90., 0., 0., 0.],
             [0., 0., 0., 90.], [0., 0., 0., -90.], [45., -25., 35., -40.]]
    geometric = fixed+[[rng.uniform(-150, 150), rng.uniform(-40, 40),
                       rng.uniform(-40, 40), rng.uniform(-75, 75)] for _ in range(random_cases)]
    for angles in geometric:
        for opening in (-30., 0., 45.):
            record('poe_fk', {'joint_deltas_deg': angles, 'gripper_angle_deg': opening},
                   lambda: check_geometry(model, reference, angles, opening))
    for base in (-120., -60., 0., 60., 120.):
        for wrist in (-60., 0., 60.):
            for axis in range(4):
                for sign in (-1, 1):
                    ticks = simulated_ticks(base=base, wrist=wrist)
                    record('xyzt_direction', {'base_deg': base, 'wrist_deg': wrist,
                                              'axis': 'XYZT'[axis], 'sign': sign, 'start_ticks': ticks},
                           lambda: check_direction(model, reference, ticks, axis, sign))
    for index in range(random_cases):
        angles = [rng.uniform(-140, 140), rng.uniform(-15, 30),
                  rng.uniform(-25, 30), rng.uniform(-60, 60)]
        nearby = [a+rng.uniform(-2, 2) for a in angles]
        opening = rng.uniform(-25, 40)
        strict = bool(index % 2)
        record('random_fk_ik', {'joint_deltas_deg': angles, 'seed_joint_deltas_deg': nearby,
                                'gripper_angle_deg': opening, 'full_orientation': strict},
               lambda: check_roundtrip(model, reference, angles, nearby, opening, strict))
    for index in range(24):
        ticks = simulated_ticks(base=rng.uniform(-140, 140), shoulder=rng.uniform(-10, 25),
                                elbow=rng.uniform(-15, 20), wrist=rng.uniform(-50, 50),
                                gripper=rng.randint(2250, 2900))
        axis, sign = index % 3, (-1 if index % 2 else 1)
        record('random_xyz_path', {'start_ticks': ticks, 'axis': 'XYZ'[axis], 'sign': sign},
               lambda: check_direction(model, reference, ticks, axis, sign))
    for index, pair in enumerate(default_config()['servo_limits']):
        for tick in (pair[0]-1, pair[1]+1):
            ticks = REFERENCE_TICKS[:]
            ticks[index] = tick
            record('rejection', {'name': 'servo_limit', 'servo_index': index, 'tick': tick},
                   lambda: check_rejection(lambda: model.forward(ticks), 'joint_limit'))
    singular = math.degrees(math.atan2(model.ub, model.ua))-90.
    rejection_cases = [
        ('unreachable', 'unreachable', lambda: model.inverse_geometric([1000, 0, 200], [0, 0, 0, 0])),
        ('base_axis', 'singularity', lambda: model.inverse_geometric([0, 0, 200], [0, 0, 0, 0])),
        ('extended_elbow', 'singularity', lambda: model.inverse_geometric(
            [300, 0, 200], [0, 0, singular, 0])),
        ('orientation_translation', 'orientation_unreachable', lambda: model.plan(
            REFERENCE_TICKS, [0, 3, 0], preserve_orientation=True)),
        ('orientation_roll', 'orientation_unreachable', lambda: model.plan(
            REFERENCE_TICKS, [0, 0, 0], rotation_deg=[2, 0, 0])),
        ('tiny_translation', 'below_resolution', lambda: model.plan(REFERENCE_TICKS, [1e-7, 0, 0])),
        ('oversized_step', 'step_too_large', lambda: model.plan(REFERENCE_TICKS, [101, 0, 0])),
    ]
    floor_profile = cad_motion_profile()
    floor_profile['tcp_floor_z_mm'] = 300.
    floor_model = CadToolModel(floor_profile, default_config())
    rejection_cases.append(('configured_floor', 'floor_limit', lambda: floor_model.plan(REFERENCE_TICKS, [1, 0, 0])))
    for name, code, operation in rejection_cases:
        record('rejection', {'name': name, 'expected_code': code},
               lambda: check_rejection(operation, code))
    groups = {}
    for case in cases:
        entry = groups.setdefault(case['group'], {'count': 0, 'passed': 0})
        entry['count'] += 1
        entry['passed'] += int(case['passed'])
    return {'schema': 'cad-tool-offline-validation/1',
            'generated_at': datetime.now(timezone.utc).isoformat(), 'seed': seed,
            'device_access': False, 'physical_validation': False,
            'geometry_source': 'confirmed_CAD_nominal', 'angle_mapping_status': 'simulation_only',
            'reference_ticks': REFERENCE_TICKS[:], 'reference_ticks_are_physical_home': False,
            'tcp_floor_z_mm': model.info()['tcp_floor_z_mm'],
            'independent_reference': 'app.cad_tcp.CadTcpModel_product_of_exponentials',
            'position_tolerance_mm': POSITION_TOLERANCE_MM,
            'rotation_matrix_tolerance': ROTATION_TOLERANCE,
            'case_count': len(cases), 'passed_count': sum(c['passed'] for c in cases),
            'failed_count': sum(not c['passed'] for c in cases), 'groups': groups,
            'max_poe_position_error_mm': max((c.get('position_error_mm', 0.) for c in cases
                                             if c['group'] == 'poe_fk'), default=0.),
            'max_motion_position_error_mm': max((c.get('position_error_mm', 0.) for c in cases
                                                if c['group'] in ('xyzt_direction', 'random_xyz_path')), default=0.),
            'cases': cases}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='Write JSON here; default is stdout only')
    parser.add_argument('--seed', type=int, default=20261212)
    parser.add_argument('--random-cases', type=int, default=80)
    args = parser.parse_args(argv)
    if args.random_cases < 1:
        parser.error('--random-cases must be positive')
    try:
        report = run(args.seed, args.random_cases)
    except Exception as exc:
        report = {'schema': 'cad-tool-offline-validation/1', 'device_access': False,
                  'physical_validation': False, 'failed_count': 1,
                  'setup_error': {'type': type(exc).__name__, 'message': str(exc)}}
    serialized = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(serialized, encoding='utf-8')
        print(json.dumps({k: v for k, v in report.items() if k != 'cases'}, allow_nan=False))
    else:
        print(serialized, end='')
    return 1 if report['failed_count'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
