"""Offline, provenance-bearing fixed TCP transforms; no device or motion API.

Columns of R_CT are tool axes in CAD wrist C. R_PC and t_PC independently
map C to the model's pre-mount wrist P: p_P = R_PC p_C + t_PC.
The existing model stores wrist-to-TCP offset in tool axes, so o_T = R_PT^T c_P.
No current gripper angle enters this body-fixed HOME reference calculation.
"""
from __future__ import annotations

import hashlib
import copy
import json
import math
from pathlib import Path

from .model import HOME_TICKS
from .tool_frame import _mm, _mv, _transpose

SCHEMA = 'arm-tcp-calibration/1'
PROGRAM_WRIST_FRAME = 'tool_frame_pre_mount'
SOURCE_KINDS = ('cad', 'measured', 'synthetic', 'recorded', 'configuration', 'user_confirmed')
DEFAULT_RECORD_PATH = Path(__file__).resolve().parents[1] / 'config/tcp_measurements.json'


class MissingValue(ValueError):
    """An unknown measurement is incomplete, never a numeric zero."""


def _text(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('Expected nonempty text')
    return value


def _number(value):
    if value is None:
        raise MissingValue('Required value is unknown')
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Expected a finite number, excluding bool')
    return float(value)


def _vector(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError('Expected three coordinates in mm')
    return [_number(v) for v in value]


def _rotation(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError('Expected a 3x3 rotation matrix')
    matrix = [_vector(row) for row in value]
    gram = _mm(_transpose(matrix), matrix)
    if any(abs(gram[i][j] - int(i == j)) > 1e-6 for i in range(3) for j in range(3)):
        raise ValueError('Rotation must be orthonormal within 1e-6')
    a, b, c = matrix
    determinant = (a[0]*(b[1]*c[2]-b[2]*c[1]) - a[1]*(b[0]*c[2]-b[2]*c[0])
                   + a[2]*(b[0]*c[1]-b[1]*c[0]))
    if abs(determinant - 1) > 1e-6:
        raise ValueError('Rotation must be right handed (determinant +1)')
    return matrix


def _choice(*choices):
    def validate(value):
        if value not in choices:
            raise ValueError(f'Expected one of {choices}')
        return value
    return validate


def _home_tick(value):
    if type(value) is not int or value != HOME_TICKS[5]:
        raise ValueError(f'Fixed reference requires original HOME gripper tick {HOME_TICKS[5]}')
    return value


def _euler(rotation):
    """Return Rz(yaw) Ry(pitch) Rx(roll), with roll=0 at gimbal lock."""
    pitch = math.atan2(-rotation[2][0], math.hypot(rotation[0][0], rotation[1][0]))
    if math.hypot(rotation[0][0], rotation[1][0]) > 1e-10:
        yaw = math.atan2(rotation[1][0], rotation[0][0])
        roll = math.atan2(rotation[2][1], rotation[2][2])
    else:
        yaw = math.atan2(-rotation[0][1], rotation[1][1])
        roll = 0.
    return dict(zip(('yaw', 'pitch', 'roll'), map(math.degrees, (yaw, pitch, roll))))


def _report(status, issues=()):
    return {
        'schema': SCHEMA, 'status': status, 'issues': list(issues),
        'missing': [issue['path'] for issue in issues if issue['code'] == 'missing'],
        'source_kinds': [], 'evidence_kind': None, 'sources': [], 'result': None,
        'offline_only': True, 'device_access': False, 'hardware_available': False,
        'hardware_unavailable_reason': 'tool_geometry_unverified',
        'hardware_requirements': ['physical_measurement_and_axis_commissioning',
                                  'hardware_synchronized_trajectory_capability'],
        'active_model_kind': 'synthetic', 'active_model_tool_length_mm': 100,
    }


def calibration_summary(report):
    labels = {'missing': '未载入', 'incomplete': '资料不完整', 'invalid': '资料无效', 'complete': '离线变换可计算'}
    kinds = '/'.join(report['source_kinds']) or '来源待补'
    detail = f"；缺失{len(report['missing'])}项" if report['missing'] else ''
    return (f"TCP标定：{labels[report['status']]}；来源 {kinds}{detail}。"
            '运动模型仍为 synthetic 100 mm，与CAD/实测资料独立；实机XYZ不可用。')


def _finish(report):
    report['calibration_summary'] = calibration_summary(report)
    return report


def evaluate_calibration(record):
    """Validate data and return missing/incomplete/invalid/complete without mutation.

    A complete result means only that this transform can be calculated. Sources
    are declarations preserved for review, not proof of physical commissioning.
    Extra fields (including verified) do not affect hardware availability.
    """
    fields = {
        'schema': _choice(SCHEMA), 'units': _choice('mm'),
        'wrist_cad_frame.name': _text, 'wrist_cad_frame.origin': _text,
        **{f'wrist_cad_frame.axes.{axis}': _text for axis in 'xyz'},
        'home_reference.gripper_tick.value': _home_tick,
        'home_reference.left_tip_mm.value': _vector,
        'home_reference.right_tip_mm.value': _vector,
        'tool_rotation_in_cad.value': _rotation,
        'cad_to_program_wrist.from_frame': _text,
        'cad_to_program_wrist.to_frame': _choice(PROGRAM_WRIST_FRAME),
        'cad_to_program_wrist.rotation.value': _rotation,
        'cad_to_program_wrist.translation_mm.value': _vector,
    }
    evidence_paths = ['wrist_cad_frame', 'home_reference.gripper_tick',
                      'home_reference.left_tip_mm', 'home_reference.right_tip_mm',
                      'tool_rotation_in_cad', 'cad_to_program_wrist.rotation',
                      'cad_to_program_wrist.translation_mm']
    for path in evidence_paths:
        fields[path + '.source.kind'] = _choice(*SOURCE_KINDS)
        fields[path + '.source.reference'] = _text
    values, issues = {}, []
    for path, validate in fields.items():
        try:
            value = record
            for key in path.split('.'):
                if value is None:
                    raise MissingValue('Required value is unknown')
                if not isinstance(value, dict):
                    raise ValueError('Expected a JSON object')
                value = value.get(key)
            if value is None:
                raise MissingValue('Required value is unknown')
            values[path] = validate(value)
        except (ValueError, OverflowError) as exc:
            issues.append({'path': path, 'code': 'missing' if isinstance(exc, MissingValue) else 'invalid',
                           'message': str(exc)})
    if ('cad_to_program_wrist.from_frame' in values and 'wrist_cad_frame.name' in values
            and values['cad_to_program_wrist.from_frame'] != values['wrist_cad_frame.name']):
        issues.append({'path': 'cad_to_program_wrist.from_frame', 'code': 'invalid',
                       'message': 'Transform source must match wrist_cad_frame.name'})
    status = 'invalid' if any(issue['code'] == 'invalid' for issue in issues) else 'incomplete' if issues else 'complete'
    report = _report(status, issues)
    # Nominal annotations are displayed as declarations, never supplied to the
    # HOME reference or transform inputs. Preserve their explicit non-HOME label.
    report['cad_nominal_reference'] = copy.deepcopy(record.get('cad_reference')) if isinstance(record, dict) else None
    report['cad_reference_used_for_transform'] = False
    for path in evidence_paths:
        kind, reference = values.get(path + '.source.kind'), values.get(path + '.source.reference')
        if kind is not None:
            report['sources'].append({'path': path, 'kind': kind, 'reference': reference})
    report['source_kinds'] = sorted({source['kind'] for source in report['sources']})
    kinds = report['source_kinds']
    report['evidence_kind'] = kinds[0] if len(kinds) == 1 else 'mixed' if kinds else None
    if issues:
        return _finish(report)
    left, right = (values[f'home_reference.{side}_tip_mm.value'] for side in ('left', 'right'))
    separation = math.dist(left, right)
    if separation <= 1e-9 or not math.isfinite(separation):
        report.update(status='invalid', issues=[{'path': 'home_reference', 'code': 'invalid',
                      'message': 'HOME fingertip references must be distinct with finite separation'}])
        return _finish(report)
    center_cad = [a/2 + b/2 for a, b in zip(left, right)]
    rotation_pc = values['cad_to_program_wrist.rotation.value']
    translation_pc = values['cad_to_program_wrist.translation_mm.value']
    center_program = [a+b for a, b in zip(_mv(rotation_pc, center_cad), translation_pc)]
    rotation_pt = _mm(rotation_pc, values['tool_rotation_in_cad.value'])
    offset_tool = _mv(_transpose(rotation_pt), center_program)
    if not all(math.isfinite(v) for v in center_program + offset_tool):
        report.update(status='invalid', issues=[{'path': 'result', 'code': 'invalid',
                      'message': 'Transform calculation exceeded finite numeric range'}])
        return _finish(report)
    report['result'] = {
        'tcp_in_cad_wrist_mm': center_cad, 'tcp_in_program_wrist_mm': center_program,
        'tool_rotation_in_program_wrist': rotation_pt,
        'tool_offset_mm': offset_tool, 'tool_offset_frame': 'tool',
        'installation_deg': _euler(rotation_pt), 'installation_order': 'Rz(yaw) Ry(pitch) Rx(roll)',
        'home_tip_separation_mm': separation, 'home_gripper_tick': HOME_TICKS[5],
        'tcp_fixed_to_body': True, 'depends_on_current_t': False,
    }
    return _finish(report)


def read_calibration(path=None):
    """Read one local record; does not save configuration or construct a driver."""
    path = DEFAULT_RECORD_PATH if path is None else Path(path)
    try:
        raw = path.read_bytes()
        report = evaluate_calibration(json.loads(raw.decode('utf-8-sig')))
        report['record_sha256'] = hashlib.sha256(raw).hexdigest()
    except FileNotFoundError:
        report = _finish(_report('missing', [{'path': 'record', 'code': 'missing',
                                             'message': 'Calibration record does not exist'}]))
    except (OSError, ValueError) as exc:
        report = _finish(_report('invalid', [{'path': 'record', 'code': 'invalid', 'message': str(exc)}]))
    report['record_path'] = str(path.resolve())
    return report
