"""Offline measured-angle encoder mapping. Standard library, no hardware access.

qCAD_deg = sign*(tick-reference_tick)*360/4096 + reference_delta_deg.
No encoder wrap, HOME convention, CAD-zero tick or physical sign is inferred.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

JOINTS = ('base', 'shoulder', 'elbow', 'wrist')
INDEX = dict(zip(JOINTS, (0, 1, 3, 4)))
SERVO_IDS = (11, 12, 13, 14, 15, 1)
SCALE = 360 / 4096
FRAME = 'cad_step_pose_right_hand_deltas_B'
FORMULA = 'qCAD_deg = sign*(tick-reference_tick)*360/4096 + reference_delta_deg'


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _number(value, name):
    _require(type(value) in (int, float) and math.isfinite(value), f'{name} must be finite numeric')
    return float(value)


def _hash(value):
    _require(isinstance(value, str) and len(value) == 64
             and all(c in '0123456789abcdef' for c in value), 'Invalid SHA256')
    return value


def _digest(text):
    return hashlib.sha256(text.encode('utf-8')).hexdigest()


def _json(text):
    def invalid(value):
        raise ValueError(f'Nonfinite JSON value: {value}')
    return json.loads(text.lstrip('\ufeff'), parse_constant=invalid)


def _ticks(values):
    _require(isinstance(values, list) and len(values) == 6, 'Expected six ticks ordered 11/12/13/14/15/1')
    _require(all(type(v) is int and 0 <= v <= 4095 for v in values),
             'Ticks must be integers in 0..4095; wrap or multi-turn needs explicit separate calibration')
    return values


def _sources(document):
    result = {}
    for key, item in document['evidence'].items():
        _require(isinstance(item['path'], str) and bool(item['path']), 'Missing source path')
        _require(item['kind'] in ('measured', 'synthetic'), 'Invalid evidence kind')
        _require(document['calibration_kind'] == 'synthetic' or item['kind'] == 'measured',
                 'Measured envelope cannot contain synthetic evidence')
        _require(_digest(item['source_text']) == _hash(item['sha256']), 'Evidence source hash mismatch')
        result[key] = _json(item['source_text'])
    return result


def _resolve(sources, reference):
    _require(isinstance(reference, dict), 'Missing evidence reference')
    value = sources[reference['evidence_id']]
    pointer = reference['pointer']
    _require(isinstance(pointer, str) and pointer.startswith('/'), 'Expected JSON pointer')
    for token in pointer[1:].split('/'):
        token = token.replace('~1', '/').replace('~0', '~')
        value = value[int(token)] if isinstance(value, list) else value[token]
    _require(isinstance(value, dict), 'Evidence pointer must resolve to an object')
    return value


def _policy(document):
    policy = document['policy']
    for key in ('max_residual_deg', 'min_span_ticks', 'max_uncertainty_deg',
                'shoulder_max_sum_residual_ticks', 'shoulder_min_span_ticks'):
        _require(_number(policy[key], key) > 0, f'{key} must be positive, explicitly selected')
    return policy


def _rows(name, definition, sources, policy):
    rows, captures = [], set()
    for reference in definition['observations']:
        row = copy.deepcopy(_resolve(sources, reference))
        capture = row['capture_id']
        _require(isinstance(capture, str) and capture and capture not in captures,
                 f'{name}: repeated or invalid capture; repeated frames are not independent poses')
        captures.add(capture)
        _require(row['role'] in ('fit', 'holdout'), 'Role must be fit or holdout')
        _ticks(row['ticks'])
        _number(row['q_deg'], 'q_deg')
        uncertainty = _number(row['uncertainty_deg'], 'uncertainty_deg')
        _require(0 <= uncertainty <= policy['max_uncertainty_deg'], 'Angle uncertainty exceeds policy')
        rows.append(row)
    return rows


def _fit_joint(name, definition, rows, sources, document, policy):
    out = {'status': 'missing_measurements', 'sign': None, 'reference_tick': None,
           'reference_delta_deg': None, 'validated_tick_range': None,
           'fit_max_residual_deg': None, 'holdout_max_residual_deg': None}
    if not rows:
        return out
    kind = definition['angle_kind']
    _require(kind in ('absolute_cad_delta', 'relative_angle'), 'Unknown angle_kind')
    if kind == 'absolute_cad_delta':
        datum = _resolve(sources, definition['datum'])
        _require(datum['joint'] == name and datum['frame'] == FRAME
                 and datum['cad_profile_sha256'] == document['cad_profile_sha256']
                 and datum['absolute_zero_registered'] is True,
                 f'{name}: absolute datum must register signed angle to this CAD STEP pose')
        for key in ('definition', 'measurement_method'):
            _require(isinstance(datum[key], str) and bool(datum[key].strip()), 'Missing mechanical datum description')
    fit = [r for r in rows if r['role'] == 'fit']
    holdout = [r for r in rows if r['role'] == 'holdout']
    if len(fit) < 2:
        out['status'] = 'insufficient_fit_poses'
        return out
    index = INDEX[name]
    observed = [r['ticks'][index] for r in rows]
    _require(max(observed)-min(observed) < 2048,
             f'{name}: ambiguous half-turn or wrapped encoder branch; no implicit unwrapping')
    low, high = min(r['ticks'][index] for r in fit), max(r['ticks'][index] for r in fit)
    if high-low < policy['min_span_ticks']:
        out['status'] = 'insufficient_excitation'
        return out
    reference_tick = fit[0]['ticks'][index]
    candidates = []
    for sign in (-1, 1):
        offsets = [r['q_deg']-sign*(r['ticks'][index]-reference_tick)*SCALE for r in fit]
        # Inverse-variance weights with encoder quantization floor (uniform +/- half tick).
        weights = [1/(r['uncertainty_deg']**2+SCALE**2/12) for r in fit]
        offset = sum(w*x for w, x in zip(weights, offsets))/sum(weights)
        residual = max(abs(x-offset) for x in offsets)
        if residual <= policy['max_residual_deg']:
            candidates.append((sign, offset, residual))
    if len(candidates) != 1:
        out['status'] = 'ambiguous_sign' if candidates else 'fixed_scale_fit_failed'
        return out
    sign, offset, residual = candidates[0]
    distinguishable = any(
        sign*(a['ticks'][index]-b['ticks'][index])*(a['q_deg']-b['q_deg']) > 0
        and abs(a['q_deg']-b['q_deg']) > a['uncertainty_deg']+b['uncertainty_deg']+SCALE
        for a in fit for b in fit)
    if not distinguishable:
        out['status'] = 'direction_below_uncertainty'
        return out
    out.update(sign=sign, fit_max_residual_deg=residual)
    if not holdout:
        out['status'] = 'missing_holdout'
        return out
    hold_error = max(abs(r['q_deg']-(sign*(r['ticks'][index]-reference_tick)*SCALE+offset)) for r in holdout)
    out['holdout_max_residual_deg'] = hold_error
    if hold_error > policy['max_residual_deg']:
        out['status'] = 'holdout_failed'
        return out
    if any(not low <= r['ticks'][index] <= high for r in holdout):
        out['status'] = 'holdout_outside_fit_range'
        return out
    if kind == 'relative_angle':
        out['status'] = 'direction_only'
        return out
    out.update(status='absolute_validated', reference_tick=reference_tick,
               reference_delta_deg=offset, validated_tick_range=[low, high])
    return out


def _shoulder(rows, all_rows, policy):
    out = {'status': 'missing_measurements', 'reference_sum_ticks': None,
           'fit_max_sum_residual_ticks': None, 'holdout_max_sum_residual_ticks': None,
           'max_sum_residual_ticks': policy['shoulder_max_sum_residual_ticks'],
           'command_sum_ticks': None, 'home_modified': False}
    fit = [r for r in rows if r['role'] == 'fit']
    holdout = [r for r in rows if r['role'] == 'holdout']
    if len(fit) < 2 or not holdout:
        return out
    for index in (1, 2):
        span = max(r['ticks'][index] for r in fit)-min(r['ticks'][index] for r in fit)
        if span < policy['shoulder_min_span_ticks']:
            out['status'] = 'insufficient_excitation'
            return out
    sums = [r['ticks'][1]+r['ticks'][2] for r in fit]
    mean = sum(sums)/len(sums)
    error = max(abs(v-mean) for v in sums)
    out.update(reference_sum_ticks=mean, fit_max_sum_residual_ticks=error)
    if error > policy['shoulder_max_sum_residual_ticks']:
        out['status'] = 'fit_failed'
        return out
    error = max(abs(r['ticks'][1]+r['ticks'][2]-mean) for r in holdout)
    out['holdout_max_sum_residual_ticks'] = error
    if error > policy['shoulder_max_sum_residual_ticks']:
        out['status'] = 'holdout_failed'
        return out
    if any(abs(r['ticks'][1]+r['ticks'][2]-mean) > policy['shoulder_max_sum_residual_ticks'] for r in all_rows):
        out['status'] = 'other_pose_pair_failed'
        return out
    # A constant sum alone is weak if its tolerance exceeds the measured travel.
    leader_span = max(r['ticks'][1] for r in fit)-min(r['ticks'][1] for r in fit)
    if leader_span <= 2*policy['shoulder_max_sum_residual_ticks']:
        out['status'] = 'ambiguous_linkage'
        return out
    out['status'] = 'validated'
    return out


def solve(document):
    """Fit explicit measurements; incomplete evidence produces a nonusable report.

    Malformed/provenance-invalid inputs raise ValueError. A fit does not establish
    the truth of the submitted metrology or authorize device access.
    """
    try:
        return _solve(document)
    except (KeyError, TypeError, IndexError, OverflowError) as exc:
        raise ValueError(f'Invalid measurement structure: {exc}') from exc


def _solve(document):
    _require(document['schema'] == 'encoder-cad-measurements/1', 'Unsupported measurements schema')
    _hash(document['cad_profile_sha256'])
    _require(document['frame'] == FRAME, 'Incorrect CAD angle frame')
    _require(document['calibration_kind'] in ('measured', 'synthetic'), 'Invalid calibration_kind')
    _require(set(document['joints']) == set(JOINTS), 'Exactly four spatial joints required')
    policy, sources = _policy(document), _sources(document)
    rows = {n: _rows(n, document['joints'][n], sources, policy) for n in JOINTS}
    # Independent poses may measure several joints, but split identities must agree.
    captures = {}
    for row in sum(rows.values(), []):
        signature = (row['role'], row['ticks'])
        prior = captures.setdefault(row['capture_id'], signature)
        _require(prior == signature, 'Cross-joint capture role/tick conflict')
    joints = {n: _fit_joint(n, document['joints'][n], rows[n], sources, document, policy) for n in JOINTS}
    shoulder = _shoulder(rows['shoulder'], sum(rows.values(), []), policy)
    complete = all(j['status'] == 'absolute_validated' for j in joints.values()) and shoulder['status'] == 'validated'
    return {'schema': 'encoder-cad-mapping/1', 'formula': FORMULA,
            'frame': FRAME, 'servo_ids': list(SERVO_IDS), 'ticks_per_revolution': 4096,
            'cad_profile_sha256': document['cad_profile_sha256'],
            'calibration_kind': document['calibration_kind'],
            'status': 'absolute_mapping_validated' if complete else 'incomplete',
            'joints': joints, 'shoulder_linkage': shoulder,
            'hardware_xyz_ready': False, 'device_access': False,
            'input': copy.deepcopy(document)}


def validate_mapping(record, *, expected_cad_sha256=None):
    """Validate a measured artifact object entirely offline; return it or raise ValueError.

    Recomputes fits, holdouts and provenance from embedded raw source text. Local
    provenance paths are NOT opened. This is an integrity check, not a signature
    or automatic certification that operator-supplied measurements are truthful.
    """
    _require(isinstance(record, dict), 'Mapping must be an object, not a path')
    _require(record.get('schema') == 'encoder-cad-mapping/1', 'Unsupported mapping schema')
    _require(record.get('calibration_kind') == 'measured', 'Production mapping rejects synthetic data')
    if expected_cad_sha256 is not None:
        _require(record.get('cad_profile_sha256') == _hash(expected_cad_sha256), 'CAD profile hash mismatch')
    _require(isinstance(record.get('input'), dict), 'Missing embedded measurement input')
    recomputed = solve(record['input'])
    _require(json.dumps(record, sort_keys=True, allow_nan=False)
             == json.dumps(recomputed, sort_keys=True, allow_nan=False),
             'Mapping differs from recomputed evidence')
    _require(record['status'] == 'absolute_mapping_validated', 'Incomplete absolute mapping or shoulder linkage')
    return record


def model_mapping(record):
    """Return ToolFrameModel affine internal angles; elbow = CAD delta + 90 deg."""
    validate_mapping(record)
    result = {}
    for name, joint in record['joints'].items():
        scale = joint['sign']*SCALE
        result[name] = {'scale_deg_per_tick': scale,
                        'offset_deg': joint['reference_delta_deg']-scale*joint['reference_tick']+(90 if name == 'elbow' else 0)}
    return result


def validate_ticks(record, ticks):
    """Check measured intervals and shoulder feedback; return four CAD deltas.

    This does not generate targets or change a controller's command pairing.
    """
    validate_mapping(record)
    _ticks(ticks)
    result = []
    for name in JOINTS:
        joint, tick = record['joints'][name], ticks[INDEX[name]]
        low, high = joint['validated_tick_range']
        _require(low <= tick <= high, f'{name}: outside measured calibration interval')
        result.append(joint['sign']*(tick-joint['reference_tick'])*SCALE+joint['reference_delta_deg'])
    pair = record['shoulder_linkage']
    _require(abs(ticks[1]+ticks[2]-pair['reference_sum_ticks']) <= pair['max_sum_residual_ticks'],
             'Shoulder feedback linkage mismatch')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    fit = commands.add_parser('solve', help='Fit measurements; exit 2 for incomplete mapping')
    fit.add_argument('measurements', type=Path)
    fit.add_argument('--output', type=Path, required=True)
    verify = commands.add_parser('validate', help='Recompute and validate measured mapping')
    verify.add_argument('mapping', type=Path)
    verify.add_argument('--expected-cad-sha256')
    args = parser.parse_args(argv)
    try:
        if args.command == 'solve':
            document = _json(args.measurements.read_text(encoding='utf-8-sig'))
            for source in document['evidence'].values():
                if 'source_text' not in source:
                    path = Path(source['path'])
                    if not path.is_absolute():
                        path = args.measurements.parent/path
                    source['source_text'] = path.read_bytes().decode('utf-8')
            record = solve(document)
            args.output.write_text(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
            print(json.dumps({'status': record['status'], 'calibration_kind': record['calibration_kind'],
                              'output': str(args.output), 'hardware_xyz_ready': False}))
            return 0 if record['status'] == 'absolute_mapping_validated' else 2
        record = _json(args.mapping.read_text(encoding='utf-8-sig'))
        validate_mapping(record, expected_cad_sha256=args.expected_cad_sha256)
        print(json.dumps({'status': 'valid_measured_mapping', 'hardware_xyz_ready': False}))
        return 0
    except (ValueError, OSError, KeyError, TypeError) as exc:
        print(json.dumps({'error': str(exc), 'hardware_xyz_ready': False}), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
