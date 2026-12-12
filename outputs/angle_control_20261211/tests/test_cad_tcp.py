"""Independent geometric checks for the CAD-defined, aperture-independent TCP."""
import contextlib
import io
import json
import math
from pathlib import Path
import random
from unittest.mock import patch

import pytest

from app.cad_tcp import CadTcpModel, multiply
from app.cli import main

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def model():
    return CadTcpModel.load()


def test_reference_pose_and_local_transform_chain(model):
    g = json.loads((ROOT / 'config/tool_geometry_cad.json').read_text('utf-8'))
    p = model.profile
    chain = multiply(multiply(p['T_B_C'], g['transforms']['T_C_G']), p['T_G_TCP_fixed'])
    got = model.forward()
    assert got['position_B_mm'] == pytest.approx([354.524316553338, -.780004820062, 226.607561691583], abs=1e-8)
    for a, b in zip(chain, got['T_B_TCP']):
        assert a == pytest.approx(b, abs=1e-9)


def test_wrist_offset_includes_axial_datum_difference(model):
    p = model.profile
    wrist = p['joint_axes_B']['wrist']['point_mm']
    offset = [x-y for x, y in zip(model.forward()['position_B_mm'], wrist)]
    assert offset[1] == pytest.approx(-.780004820062)
    assert p['T_Wc_TCP_fixed'][1][3]-offset[1] == pytest.approx(1.165)


def test_base_quarter_turn_rotates_position_and_right_handed_axes(model):
    a = model.forward()['position_B_mm']
    b = model.forward([90, 0, 0, 0])
    assert b['position_B_mm'] == pytest.approx([-a[1], a[0], a[2]], abs=1e-9)
    assert b['rotation_B_TCP'][0] == pytest.approx([0, -1, 0], abs=1e-12)
    assert b['rotation_B_TCP'][1] == pytest.approx([1, 0, 0], abs=1e-12)


def test_wrist_rotation_keeps_axis_distance(model):
    wrist = model.profile['joint_axes_B']['wrist']['point_mm']
    ref = model.forward()['position_B_mm']
    for deg in (-120, -30, 15, 90, 180):
        p = model.forward([0, 0, 0, deg])['position_B_mm']
        assert math.hypot(p[0]-wrist[0], p[2]-wrist[2]) == pytest.approx(
            math.hypot(ref[0]-wrist[0], ref[2]-wrist[2]))
        assert p[1] == pytest.approx(ref[1])
    q = model.forward([0, 0, 0, 90])['position_B_mm']
    assert q[0]-wrist[0] == pytest.approx(ref[2]-wrist[2])
    assert q[2]-wrist[2] == pytest.approx(-(ref[0]-wrist[0]))


def test_product_of_axes_matches_independent_planar_chain(model):
    p = model.profile
    shoulder, elbow, wrist = [p['joint_axes_B'][k]['point_mm'] for k in ('shoulder', 'elbow', 'wrist')]
    upper = [b-a for a, b in zip(shoulder, elbow)]
    fore = [b-a for a, b in zip(elbow, wrist)]
    offset = [b-a for a, b in zip(wrist, model.forward()['position_B_mm'])]
    rng = random.Random(20261212)
    for _ in range(100):
        angles = [rng.uniform(-150, 150) for _ in range(4)]
        yaw, s, e, w = map(math.radians, angles)
        radial, tangent, height = shoulder
        for vec, pitch in ((upper, s), (fore, s+e), (offset, s+e+w)):
            radial += vec[0]*math.cos(pitch)+vec[2]*math.sin(pitch)
            tangent += vec[1]
            height += -vec[0]*math.sin(pitch)+vec[2]*math.cos(pitch)
        expected = [radial*math.cos(yaw)-tangent*math.sin(yaw),
                    radial*math.sin(yaw)+tangent*math.cos(yaw), height]
        actual = model.forward(angles)
        assert actual['position_B_mm'] == pytest.approx(expected, abs=1e-9)
        r = actual['rotation_B_TCP']
        for i in range(3):
            for j in range(3):
                assert sum(r[k][i]*r[k][j] for k in range(3)) == pytest.approx(float(i == j), abs=1e-12)
        cross = [r[1][0]*r[2][1]-r[2][0]*r[1][1], r[2][0]*r[0][1]-r[0][0]*r[2][1],
                 r[0][0]*r[1][1]-r[1][0]*r[0][1]]
        assert cross == pytest.approx([row[2] for row in r], abs=1e-12)


def test_opening_is_not_an_input_or_home_requirement(model):
    ref = model.forward()['position_B_mm']
    assert model.profile['camera_calibration_required_for_definition'] is False
    assert model.profile['is_original_home_tip_midpoint'] is False
    assert model.profile['encoder_mapping'] is None
    assert set(model.profile['joint_axes_B']) == {'base', 'shoulder', 'elbow', 'wrist'}
    # Actual tip centres move in X on the ideal four-bar; the selected TCP stays fixed.
    for opening_angle in (-.5, 0, .5):
        moving_tip_x = ref[0]+43.2*math.sin(opening_angle)
        assert model.forward()['position_B_mm'] == ref
        if opening_angle:
            assert abs(moving_tip_x-ref[0]) > 20


@pytest.mark.parametrize('angles', [[0, 0, 0], [0, 0, 0, float('nan')], [0, 0, 0, float('inf')], [0, 0, 0, True]])
def test_invalid_geometric_angles_rejected(model, angles):
    with pytest.raises(ValueError):
        model.forward(angles)


def test_cli_returns_before_controller_or_device_construction():
    with patch('app.cli.AngleController', side_effect=AssertionError('No device access')), contextlib.redirect_stdout(io.StringIO()) as stream:
        assert main(['--driver', 'hardware', '--port', 'INVALID', 'tcp-cad', '--joint-deltas-deg', '90', '0', '0', '0']) == 0
    pose = json.loads(stream.getvalue())
    assert pose['device_access'] is False
    assert pose['hardware_xyz_ready'] is False
    assert pose['position_B_mm'][0] == pytest.approx(.780004820062)
