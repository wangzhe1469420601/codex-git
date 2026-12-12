"""Confirmed CAD tool geometry with analytic IK and explicit simulated encoders.

The geometric API uses physical joint angles relative to the saved STEP pose.
The tick API is a simulation convention, not a measured hardware calibration.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

from .model import AXIS_INDEX, HOME_TICKS, TICKS_PER_DEGREE
from .tool_frame import ToolFrameModel, _fail, _number, _vector, _mv, _transpose

ROOT = Path(__file__).resolve().parents[1]
TCP_DEFINITION = '已确认CAD固定虚拟TCP：本体前固定铰轴中点向前42.600 mm；T开合不改变原点'


def cad_motion_profile(path=ROOT / 'config/tcp_cad_fixed.json'):
    raw = Path(path).read_bytes()
    cad = json.loads(raw)
    if cad.get('schema') != 'cad-fixed-tcp/1' or cad.get('definition_id') != 'body_fixed_front_projection_v1':
        _fail('invalid_profile', 'Expected confirmed CAD fixed TCP definition')
    axes = cad['joint_axes_B']
    s, e, w = [axes[name]['point_mm'] for name in ('shoulder', 'elbow', 'wrist')]
    tcp = [row[3] for row in cad['T_B_TCP_cad_pose'][:3]]
    scale = 1 / TICKS_PER_DEGREE
    return {
        'schema': 'arm-tool-frame/1', 'model_kind': 'cad_nominal', 'synthetic': False,
        'verified': False, 'tcp_definition': TCP_DEFINITION,
        'tcp_definition_id': cad['definition_id'],
        'geometry_mm': {'upper_a': e[2]-s[2], 'upper_b': e[0]-s[0],
                        'fore_a': w[0]-e[0], 'fore_b': w[2]-e[2]},
        'tool_offset_mm': [a-b for a, b in zip(tcp, w)],
        'body_to_tcp_mm': [row[3] for row in cad['T_G_TCP_fixed'][:3]],
        'installation_deg': {'yaw': 180., 'pitch': 0., 'roll': 0.},
        'angle_mapping': {
            'base': {'scale_deg_per_tick': -scale, 'offset_deg': 180.},
            'shoulder': {'scale_deg_per_tick': scale, 'offset_deg': -180.},
            'elbow': {'scale_deg_per_tick': scale, 'offset_deg': -90.},
            'wrist': {'scale_deg_per_tick': scale, 'offset_deg': -180.}},
        'angle_mapping_status': 'simulation_only',
        'cad_reference_ticks': [2048, 2048, 2048, 2048, 2048, HOME_TICKS[5]],
        'cad_reference_joint_angles_deg': {'base': 0., 'shoulder': 0., 'elbow': 90., 'wrist': 0.},
        'tcp_floor_z_mm': None, 'floor_constraint': 'tcp_only',
        'max_delta_mm': 100., 'max_rotation_deg': 15., 'max_sample_ticks': 4,
        'min_axis_radius_mm': 2., 'min_elbow_sine': .02,
        'position_tolerance_mm': 1., 'orientation_tolerance_deg': .3,
        'source_cad_sha256': hashlib.sha256(raw).hexdigest(),
        'base_frame': cad['base_frame'], 'geometry_units': 'mm',
        'hardware_available': False,
    }


def transform(rotation, position):
    return [[*rotation[i], position[i]] for i in range(3)]+[[0., 0., 0., 1.]]


class CadToolModel(ToolFrameModel):
    def __init__(self, profile, arm_config):
        if profile.get('model_kind') != 'cad_nominal':
            _fail('invalid_profile', 'CAD motion requires a nominal CAD profile')
        super().__init__(profile, arm_config)
        if self.ua <= 0 or self.fa <= 0:
            _fail('invalid_profile', 'Upper arm and forearm lengths must be positive')
        self.body_offset = _vector(profile['body_to_tcp_mm'], 'body_to_tcp_mm')

    def info(self):
        return dict(super().info(), angle_mapping_status='simulation_only',
                    tcp_definition_id=self.profile['tcp_definition_id'],
                    tool_offset_mm=self.offset[:], geometry_mm=self.profile['geometry_mm'].copy(),
                    pose_policy='position_and_pitch; full_orientation_only_if_reachable',
                    base_frame=self.profile['base_frame'])

    def _state(self, ticks, pose, input_kind):
        rotation, position = pose['rotation'], pose['position_mm']
        displacement = _mv(rotation, self.body_offset)
        ee_position = [a-b for a, b in zip(position, displacement)]
        gripper_angle = (ticks[5]-HOME_TICKS[5])/TICKS_PER_DEGREE
        return dict(pose, T_base_tcp=transform(rotation, position),
                    T_base_ee=transform(rotation, ee_position),
                    T_ee_tcp=transform([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], self.body_offset),
                    ee_frame='G_body', tool_frame='TCP', units={'length': 'mm', 'angle': 'deg'},
                    input_kind=input_kind, angle_mapping_status='simulation_only',
                    model_kind='cad_nominal', device_access=False, hardware_available=False,
                    gripper={'angle_deg': gripper_angle, 'opening_angle_deg': -gripper_angle,
                             'tick': ticks[5], 'positive_command': 'open_decrease_tick',
                             'spatially_decoupled': True},
                    tcp_definition_id=self.profile['tcp_definition_id'])

    def state(self, ticks):
        ticks = self._check_ticks(ticks, integer=True)
        return self._state(ticks, self._fk(ticks), 'simulated_encoder_ticks')

    def geometric_to_simulated_ticks(self, joint_deltas_deg, gripper_angle_deg=0.):
        angles = _vector(joint_deltas_deg, 'joint_deltas_deg', 4)
        angles[2] += 90.
        ticks = list(map(float, HOME_TICKS))
        for name, degrees in zip(('base', 'shoulder', 'elbow', 'wrist'), angles):
            scale, offset = self.mapping[name]
            ticks[AXIS_INDEX[name]] = (degrees-offset)/scale
        ticks[2] = 4096-ticks[1]
        ticks[5] = HOME_TICKS[5]+_number(gripper_angle_deg, 'gripper_angle_deg')*TICKS_PER_DEGREE
        return self._check_ticks(ticks)

    def forward_geometric(self, joint_deltas_deg, gripper_angle_deg=0.):
        ticks = self.geometric_to_simulated_ticks(joint_deltas_deg, gripper_angle_deg)
        # No integer rounding: analytic FK for the supplied geometric angles.
        result = self._state(ticks, self._fk(ticks), 'geometric_joint_deltas_from_STEP')
        result['joint_deltas_deg'] = list(joint_deltas_deg)
        result['geometric_angle_units'] = 'deg'
        return result

    def inverse_geometric(self, position_mm, seed_joint_deltas_deg, *, pitch_deg=None,
                          rotation=None, gripper_angle_deg=0.):
        """Analytic position+pitch IK, continuous seed branch; no quantization.

        Four DOF cannot realize every full orientation. Supplying rotation asks
        for an exact reachable orientation; otherwise the seed pitch is kept.
        """
        position = _vector(position_mm, 'position_mm')
        seed = self.geometric_to_simulated_ticks(seed_joint_deltas_deg, gripper_angle_deg)
        initial, branch = self._check_path_pose(seed)
        pitch = math.radians(initial['pitch_deg'] if pitch_deg is None else _number(pitch_deg, 'pitch_deg'))
        if rotation is not None:
            rows = [_vector(row, 'rotation row') for row in rotation] if isinstance(rotation, (list, tuple)) else []
            if len(rows) != 3:
                _fail('invalid_input', 'rotation requires a 3x3 proper rotation')
            if any(abs(sum(rows[k][i]*rows[k][j] for k in range(3))-(i == j)) > 1e-6
                   for i in range(3) for j in range(3)):
                _fail('invalid_input', 'rotation must be orthonormal')
            cross = [rows[1][0]*rows[2][1]-rows[2][0]*rows[1][1],
                     rows[2][0]*rows[0][1]-rows[0][0]*rows[2][1],
                     rows[0][0]*rows[1][1]-rows[1][0]*rows[0][1]]
            if max(abs(cross[i]-rows[i][2]) for i in range(3)) > 1e-6:
                _fail('invalid_input', 'rotation must be right handed')
            rotation = rows
            # _basis = pre-mount basis * mount, same convention as plan().
            from .tool_frame import _mm, _lift_near
            unmounted = _mm(rotation, _transpose(self.mount))
            requested_pitch = _lift_near(math.atan2(unmounted[2][0], unmounted[2][2]), pitch)
            if pitch_deg is not None and abs(requested_pitch-pitch) > 1e-6:
                _fail('invalid_input', 'pitch and full orientation disagree')
            pitch = requested_pitch
        raw, rounded = self._ik(position, pitch, seed, branch, rotation)
        angles = list(map(math.degrees, self._angles(raw)))
        angles[2] -= 90.
        return {'joint_deltas_deg': angles, 'position_error_mm': math.dist(self._fk(raw)['position_mm'], position),
                'state': self._state(raw, self._fk(raw), 'geometric_IK'),
                'simulated_target_ticks': rounded, 'device_access': False,
                'hardware_available': False, 'branch': list(branch)}


def load_cad_tool_model(arm_config):
    return CadToolModel(cad_motion_profile(), arm_config)
