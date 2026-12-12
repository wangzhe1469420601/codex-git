"""Nominal CAD forward kinematics; no encoder mapping or device access.

Angles are right-handed joint rotations relative to the delivered STEP pose.
The gripper actuator is deliberately absent from this four-joint calculation.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[1] / 'config/tcp_cad_fixed.json'
JOINTS = ('base', 'shoulder', 'elbow', 'wrist')


def multiply(a, b):
    return [[sum(x*y for x, y in zip(row, col)) for col in zip(*b)] for row in a]


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def rotation_about_line(point, axis, degrees):
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = axis
    cross = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
    result = identity()
    for i in range(3):
        for j in range(3):
            result[i][j] = c*(i == j)+(1-c)*axis[i]*axis[j]+s*cross[i][j]
        result[i][3] = point[i]-sum(result[i][j]*point[j] for j in range(3))
    return result


class CadTcpModel:
    def __init__(self, profile):
        if profile.get('schema') != 'cad-fixed-tcp/1':
            raise ValueError('Unsupported CAD TCP profile')
        self.profile = profile

    @classmethod
    def load(cls, path=PROFILE):
        return cls(json.loads(Path(path).read_text(encoding='utf-8')))

    def forward(self, joint_deltas_deg=(0, 0, 0, 0)):
        if len(joint_deltas_deg) != 4 or any(
            isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v)
            for v in joint_deltas_deg
        ):
            raise ValueError('Expected four finite CAD joint deltas in degrees')
        transform = identity()
        for name, degrees in zip(JOINTS, joint_deltas_deg):
            axis = self.profile['joint_axes_B'][name]
            transform = multiply(transform, rotation_about_line(
                axis['point_mm'], axis['direction'], degrees))
        transform = multiply(transform, self.profile['T_B_TCP_cad_pose'])
        return {
            'schema': 'cad-tcp-pose/1', 'device_access': False,
            'status': 'cad_nominal', 'hardware_xyz_ready': False,
            'tcp_definition_id': self.profile['definition_id'],
            'base_frame': self.profile['base_frame'],
            'pose_reference': 'delivered_STEP_pose_not_HOME_or_current_feedback',
            'joint_deltas_deg': dict(zip(JOINTS, joint_deltas_deg)),
            'angle_convention': 'right_hand_about_CAD_axes_not_encoder_degrees',
            'gripper_opening_affects_tcp': False,
            'position_B_mm': [row[3] for row in transform[:3]],
            'rotation_B_TCP': [row[:3] for row in transform[:3]],
            'T_B_TCP': transform,
        }


def report(joint_deltas_deg=(0, 0, 0, 0)):
    return CadTcpModel.load().forward(joint_deltas_deg)
