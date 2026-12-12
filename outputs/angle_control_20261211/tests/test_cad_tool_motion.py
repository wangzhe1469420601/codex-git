"""Independent CAD POE acceptance for analytic FK/IK and simulated XYZT motion."""
import copy
import json
import math
import random

import pytest

from app.cad_tcp import CadTcpModel
from app.cad_tool import CadToolModel, cad_motion_profile, load_cad_tool_model
from app.model import HOME_TICKS, TICKS_PER_DEGREE, default_config
from app.tool_frame import ToolFrameError, ToolFrameModel
from tools.validate_cad_tool import (
    POSITION_TOLERANCE_MM, REFERENCE_TICKS, SPATIAL_KEYS,
    cad_angles, check_direction, check_geometry, check_roundtrip,
    compare_pose, main as validation_main, matrix_error, simulated_ticks,
)


@pytest.fixture
def model():
    return load_cad_tool_model(default_config())


@pytest.fixture
def reference():
    return CadTcpModel.load()


def test_default_profile_matches_cad_and_explicit_simulation_map(model, reference):
    assert isinstance(model, ToolFrameModel)
    profile = cad_motion_profile()
    assert profile['synthetic'] is False
    assert profile['angle_mapping_status'] == 'simulation_only'
    assert profile['geometry_mm'] == pytest.approx(dict(
        upper_a=236.815132922, upper_b=30.002399267, fore_a=215.986170645, fore_b=0.), abs=1e-9)
    assert profile['tool_offset_mm'] == pytest.approx([108.535746391, -.780004820, -10.207571231], abs=1e-9)
    assert profile['installation_deg'] == {'yaw': 180., 'pitch': 0., 'roll': 0.}
    for name, scale, offset in [('base', -360/4096, 180.), ('shoulder', 360/4096, -180.),
                                ('elbow', 360/4096, -90.), ('wrist', 360/4096, -180.)]:
        assert profile['angle_mapping'][name] == {'scale_deg_per_tick': scale, 'offset_deg': offset}
    compare_pose(model.state(REFERENCE_TICKS), reference.forward([0, 0, 0, 0]))
    assert model.state(REFERENCE_TICKS)['pitch_deg'] == pytest.approx(0.)
    assert model.info()['hardware_available'] is False
    assert model.info()['tcp_floor_z_mm'] is None
    assert model.forward(HOME_TICKS)['position_mm'] != model.forward(REFERENCE_TICKS)['position_mm']


@pytest.mark.parametrize('angles', [
    [0, 0, 0, 0], [90, 0, 0, 0], [-90, 0, 0, 0],
    [0, 0, 0, 90], [0, 0, 0, -90], [35, -25, 40, -55],
])
@pytest.mark.parametrize('opening', [-30., 0., 45.])
def test_fk_matches_independent_poe_at_multiple_apertures(model, reference, angles, opening):
    check_geometry(model, reference, angles, opening)


def test_random_geometric_fk_and_ik_with_nearby_seeds(model, reference):
    rng = random.Random(20261212)
    for index in range(100):
        angles = [rng.uniform(-140, 140), rng.uniform(-15, 30),
                  rng.uniform(-25, 30), rng.uniform(-60, 60)]
        seed = [a+rng.uniform(-2, 2) for a in angles]
        opening = rng.uniform(-30, 45)
        check_geometry(model, reference, angles, opening)
        check_roundtrip(model, reference, angles, seed, opening, bool(index % 2))


def test_tick_fk_stays_spatial_only_and_gripper_state_is_separate(model):
    base = model.forward(REFERENCE_TICKS)
    assert set(base) == {'position_mm', 'rotation', 'pitch_deg', 'yaw_deg', 'joint_angles_deg'}
    original = model.state(REFERENCE_TICKS)
    for tick in (2047, 2250, 2514, 2900, 3150):
        ticks = REFERENCE_TICKS[:]
        ticks[5] = tick
        assert model.forward(ticks) == base
        state = model.state(ticks)
        for key in SPATIAL_KEYS:
            assert state[key] == original[key]
        assert state['gripper']['tick'] == tick
        assert state['gripper']['angle_deg'] == pytest.approx((tick-2514)/TICKS_PER_DEGREE)
        assert state['gripper']['opening_angle_deg'] == pytest.approx((2514-tick)/TICKS_PER_DEGREE)


def test_state_matrices_do_not_alias_each_other_or_future_calls(model):
    state = model.state(REFERENCE_TICKS)
    original = copy.deepcopy(state)
    state['T_base_tcp'][0][0] = 123.
    assert state['rotation'] == original['rotation']
    assert state['T_base_ee'] == original['T_base_ee']
    state['T_ee_tcp'][0][3] = -999.
    state['gripper']['angle_deg'] = 999.
    assert model.state(REFERENCE_TICKS) == original


def test_local_ee_to_tcp_is_body_fixed_and_not_wrist_reference(model):
    offset = cad_motion_profile()['body_to_tcp_mm']
    initial = model.forward_geometric([0, 0, 0, 0])
    for angles in ([65, 20, -25, 35], [-70, -15, 20, -60]):
        state = model.forward_geometric(angles, 25.)
        assert state['T_ee_tcp'] == initial['T_ee_tcp']
        assert [row[3] for row in state['T_ee_tcp'][:3]] == offset
        assert state['ee_frame'] == 'G_body'
    assert offset[1] == pytest.approx(0., abs=1e-9)
    assert model.offset[1] == pytest.approx(-.780004820, abs=1e-9)


@pytest.mark.parametrize('base', [-120., 0., 120.])
@pytest.mark.parametrize('wrist', [-60., 0., 60.])
@pytest.mark.parametrize('axis', range(4), ids=list('XYZT'))
@pytest.mark.parametrize('sign', [-1, 1])
def test_xyzt_direction_and_independent_path_reference(model, reference, base, wrist, axis, sign):
    check_direction(model, reference, simulated_ticks(base=base, wrist=wrist), axis, sign)


def test_reachable_pitch_rotation_preserves_tcp_and_gripper(model, reference):
    for sign in (-1, 1):
        result = model.plan(REFERENCE_TICKS, [0, 0, 0], rotation_deg=[0, sign*2., 0])
        assert result['orientation_error_deg'] <= model.orientation_tolerance_deg
        after = model.state(result['targets_ticks'])
        compare_pose(after, reference.forward(cad_angles(result['targets_ticks'])))
        assert after['pitch_deg'] == pytest.approx(sign*2., abs=.2)
        assert math.dist(after['position_mm'], model.forward(REFERENCE_TICKS)['position_mm']) < 1.
        assert all(t[5] == 2514 for t in result['samples_ticks'])


@pytest.mark.parametrize('rotation', [[2., 0., 0.], [0., 0., 2.]])
def test_four_dof_rejects_incompatible_full_orientation(model, rotation):
    with pytest.raises(ToolFrameError) as failure:
        model.plan(REFERENCE_TICKS, [0, 0, 0], rotation_deg=rotation)
    assert failure.value.code == 'orientation_unreachable'


def test_preserve_orientation_rejects_lateral_translation_but_accepts_radial(model):
    with pytest.raises(ToolFrameError) as failure:
        model.plan(REFERENCE_TICKS, [0, 3, 0], preserve_orientation=True)
    assert failure.value.code == 'orientation_unreachable'
    result = model.plan(REFERENCE_TICKS, [3, 0, 0], preserve_orientation=True)
    assert result['orientation_error_deg'] < .3


@pytest.mark.parametrize('index', range(6))
@pytest.mark.parametrize('side', [0, 1])
def test_hard_limits_for_all_six_servos(model, index, side):
    ticks = REFERENCE_TICKS[:]
    ticks[index] = default_config()['servo_limits'][index][side]+(-1 if side == 0 else 1)
    with pytest.raises(ToolFrameError) as failure:
        model.forward(ticks)
    assert failure.value.code == 'joint_limit'


def test_soft_limit_cannot_be_evaded_by_geometric_interface():
    config = default_config()
    config['axes']['base']['max_deg'] = 1.
    model = load_cad_tool_model(config)
    with pytest.raises(ToolFrameError) as failure:
        model.forward_geometric([-2, 0, 0, 0])
    assert failure.value.code == 'joint_limit'


@pytest.mark.parametrize('angles', [[181, 0, 0, 0], [0, 100, 0, 0], [0, 0, 100, 0], [0, 0, 0, 130]])
def test_geometric_inputs_obey_simulated_limits(model, angles):
    with pytest.raises(ToolFrameError) as failure:
        model.forward_geometric(angles)
    assert failure.value.code == 'joint_limit'


@pytest.mark.parametrize('error', [-21, 21])
def test_shoulder_pair_mismatch_is_not_silently_normalized(model, error):
    ticks = REFERENCE_TICKS[:]
    ticks[2] += error
    with pytest.raises(ToolFrameError) as failure:
        model.state(ticks)
    assert failure.value.code == 'shoulder_pair_mismatch'


def test_unreachable_axis_and_extension_have_distinct_rejections(model):
    for position, code in [([1000, 0, 200], 'unreachable'), ([0, 0, 200], 'singularity')]:
        with pytest.raises(ToolFrameError) as failure:
            model.inverse_geometric(position, [0, 0, 0, 0])
        assert failure.value.code == code
    elbow = math.degrees(math.atan2(model.ub, model.ua))-90.
    with pytest.raises(ToolFrameError) as failure:
        model.inverse_geometric([300, 0, 200], [0, 0, elbow, 0])
    assert failure.value.code == 'singularity'


def test_segment_cannot_cross_elbow_singularity(model):
    a = simulated_ticks(elbow=-80)
    b = simulated_ticks(elbow=-85)
    _, branch = model._check_path_pose(a)
    model._check_path_pose(b)
    with pytest.raises(ToolFrameError) as failure:
        model._check_segment(a, b, branch)
    assert failure.value.code == 'branch_change'


def test_floor_is_unknown_by_default_and_only_explicit_floor_is_enforced(model):
    assert model.floor is None
    assert model.plan(REFERENCE_TICKS, [1, 0, 0])['tcp_floor_z_mm'] is None
    profile = cad_motion_profile()
    profile['tcp_floor_z_mm'] = 300.
    floor_model = CadToolModel(profile, default_config())
    with pytest.raises(ToolFrameError) as failure:
        floor_model.plan(REFERENCE_TICKS, [1, 0, 0])
    assert failure.value.code == 'floor_limit'


@pytest.mark.parametrize('angles', [[0, 0, 0], [0, 0, 0, True], [0, 0, 0, float('nan')], [0, 0, 0, float('inf')]])
def test_invalid_geometric_input(model, angles):
    with pytest.raises(ToolFrameError) as failure:
        model.forward_geometric(angles)
    assert failure.value.code == 'invalid_input'


@pytest.mark.parametrize('opening', [True, float('nan'), float('inf'), '0'])
def test_invalid_gripper_input(model, opening):
    with pytest.raises(ToolFrameError) as failure:
        model.forward_geometric([0, 0, 0, 0], opening)
    assert failure.value.code == 'invalid_input'


@pytest.mark.parametrize('rotation', [
    [[1, 0, 0], [0, 1, 0]], [[1, 0, 0], [0, 2, 0], [0, 0, 1]],
    [[1, 0, 0], [0, 1, 0], [0, 0, -1]],
])
def test_ik_rejects_non_rotations(model, rotation):
    with pytest.raises(ToolFrameError) as failure:
        model.inverse_geometric([354, -.78, 226], [0, 0, 0, 0], rotation=rotation)
    assert failure.value.code == 'invalid_input'


def test_ik_keeps_seed_pitch_unless_requested_and_rejects_conflicting_orientation(model):
    seed = [30., 10., -5., 20.]
    state = model.forward_geometric(seed)
    inverse = model.inverse_geometric(state['position_mm'], seed)
    assert inverse['joint_deltas_deg'] == pytest.approx(seed, abs=1e-9)
    with pytest.raises(ToolFrameError) as failure:
        model.inverse_geometric(state['position_mm'], seed, pitch_deg=26., rotation=state['rotation'])
    assert failure.value.code == 'invalid_input'


def test_zero_motion_preserves_exact_home_and_tiny_motion_is_rejected(model):
    assert model.plan(HOME_TICKS, [0, 0, 0])['targets_ticks'] == list(HOME_TICKS)
    for delta in ([1e-7, 0, 0], [0, -1e-7, 0], [0, 0, 1e-7]):
        with pytest.raises(ToolFrameError) as failure:
            model.plan(REFERENCE_TICKS, delta)
        assert failure.value.code == 'below_resolution'


def test_json_report_all_cases_pass_and_explicitly_stays_offline(capsys):
    assert validation_main(['--random-cases', '12']) == 0
    report = json.loads(capsys.readouterr().out)
    assert report['failed_count'] == 0
    assert report['case_count'] == report['passed_count']
    assert report['device_access'] is False
    assert report['physical_validation'] is False
    assert report['angle_mapping_status'] == 'simulation_only'
    assert report['tcp_floor_z_mm'] is None
    assert report['max_poe_position_error_mm'] <= POSITION_TOLERANCE_MM
    assert set(report['groups']) == {'poe_fk', 'xyzt_direction', 'random_fk_ik', 'random_xyz_path', 'rejection'}


def test_report_failure_is_json_and_nonzero(monkeypatch, capsys):
    from tools import validate_cad_tool

    def fail_run(*_args):
        raise RuntimeError('Injected setup failure')

    monkeypatch.setattr(validate_cad_tool, 'run', fail_run)
    assert validation_main([]) == 1
    result = json.loads(capsys.readouterr().out)
    assert result['setup_error']['message'] == 'Injected setup failure'
    assert result['failed_count'] == 1
