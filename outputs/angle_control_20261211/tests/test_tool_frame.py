import json
import math
from pathlib import Path

import pytest

from app.model import HOME_TICKS, default_config
from app.tool_frame import ToolFrameModel, ToolFrameError, load_tool_model

ROOT = Path(__file__).resolve().parents[1]


def profile():
    return json.loads((ROOT / 'config/tool_frame_simulation.json').read_text(encoding='utf-8'))


def model():
    return ToolFrameModel(profile(), default_config())


def pose(base=2048, shoulder=2048, elbow=2048, wrist=2048, t=2514):
    return [base, shoulder, 4096 - shoulder, elbow, wrist, t]


@pytest.mark.parametrize('base,expected', [(2048, [345.99, 0, 236.82]), (1024, [0, 345.99, 236.82]), (3072, [0, -345.99, 236.82])])
def test_hand_computed_pitch_180_axes(base, expected):
    f = model().forward(pose(base=base))
    assert f['position_mm'] == pytest.approx(expected)
    assert f['pitch_deg'] == pytest.approx(180)
    yaw = math.radians(180 - base * 360 / 4096)
    assert [row[0] for row in f['rotation']] == pytest.approx([math.cos(yaw), math.sin(yaw), 0], abs=1e-12)
    assert [row[1] for row in f['rotation']] == pytest.approx([-math.sin(yaw), math.cos(yaw), 0], abs=1e-12)
    assert [row[2] for row in f['rotation']] == pytest.approx([0, 0, 1], abs=1e-12)


def test_pitch_90_axes_and_t_independence():
    m = model()
    f = m.forward(pose(wrist=1024))
    assert f['position_mm'] == pytest.approx([245.99, 0, 336.82])
    assert [row[0] for row in f['rotation']] == pytest.approx([0, 0, 1], abs=1e-12)
    assert [row[2] for row in f['rotation']] == pytest.approx([-1, 0, 0], abs=1e-12)
    assert f == m.forward(pose(wrist=1024, t=3000))


def test_mount_rotation_rotates_axes_and_full_xyz_offset():
    p = profile()
    p['installation_deg'] = {'yaw': 90, 'pitch': 0, 'roll': 0}
    p['tool_offset_mm'] = [100, 20, 30]
    f = ToolFrameModel(p, default_config()).forward(pose())
    assert f['position_mm'] == pytest.approx([225.99, -100, 206.82])
    assert [row[0] for row in f['rotation']] == pytest.approx([0, -1, 0], abs=1e-12)


def test_default_home_points_down_and_t_stays_fixed():
    m = model()
    f = m.forward(HOME_TICKS)
    assert f['rotation'][2][0] < 0
    plan = m.plan(HOME_TICKS, [2, 1, 0])
    assert plan['start_ticks'] == list(HOME_TICKS)
    assert plan['samples_ticks'][0] == list(HOME_TICKS)
    assert plan['samples_ticks'][-1] == plan['targets_ticks']
    assert all(t[5] == HOME_TICKS[5] for t in plan['samples_ticks'])
    assert all(max(abs(a-b) for a,b in zip(x,y)) <= 4 for x,y in zip(plan['samples_ticks'],plan['samples_ticks'][1:]))
    assert plan['position_error_mm'] <= 1
    assert set(plan['target_angles_deg']) == {'base','shoulder','elbow','wrist','gripper'}
    assert plan['steps']


def test_local_axes_not_displacement_guess():
    m = model()
    f = m.forward(pose())
    p = m.plan(pose(), [0, 2, 0])
    assert p['requested_position_mm'] == pytest.approx([f['position_mm'][0], 2, f['position_mm'][2]])
    assert p['actual_position_mm'] == pytest.approx(p['requested_position_mm'], abs=1)


def test_orientation_requests():
    m = model()
    with pytest.raises(ToolFrameError, match='orientation_unreachable'):
        m.plan(pose(), [0, 5, 0], preserve_orientation=True)
    with pytest.raises(ToolFrameError, match='orientation_unreachable'):
        m.plan(pose(), [0, 0, 0], rotation_deg=[2, 0, 0])
    result = m.plan(pose(), [0, 0, 0], rotation_deg=[0, 2, 0])
    assert result['orientation_error_deg'] < .3
    # In the standard simulated mounting, positive body Y increases geometric pitch.
    assert m.forward(result['targets_ticks'])['pitch_deg'] == pytest.approx(182,abs=.2)


@pytest.mark.parametrize('bad', [True, float('nan'), float('inf'), '1', None])
def test_invalid_numbers(bad):
    with pytest.raises(ToolFrameError):
        model().plan(pose(), [bad, 0, 0])
    with pytest.raises(ToolFrameError):
        model().forward(pose(base=bad))


def test_limits_before_rounding_and_all_six_axes():
    m = model()
    for i, tick in [(0, -1), (1, 948), (2, 3152), (3, 511), (4, 699), (5, 3151)]:
        p = pose()
        p[i] = tick
        with pytest.raises(ToolFrameError, match='joint_limit'):
            m.forward(p)
    c = default_config()
    c['axes']['base']['max_deg'] = 1
    narrow = ToolFrameModel(profile(), c)
    with pytest.raises(ToolFrameError, match='joint_limit'):
        narrow.plan(pose(), [0, -5, 0])


def test_size_and_hardware_gate():
    with pytest.raises(ToolFrameError, match='step_too_large'):
        model().plan(pose(), [100.001, 0, 0])
    for name in ['tool_frame.json', 'tool_frame_simulation.json']:
        with pytest.raises(ToolFrameError, match='tool_geometry_unverified'):
            load_tool_model(ROOT / 'config' / name, default_config(), 'hardware')
    p = profile()
    p.update(verified=True, synthetic=False)
    with pytest.raises(ToolFrameError, match='tool_geometry_unverified'):
        ToolFrameModel(p, default_config())


def test_singular_extension_and_base():
    p = profile()
    p['geometry_mm']['upper_b'] = 0
    m = ToolFrameModel(p, default_config())
    with pytest.raises(ToolFrameError, match='singularity'):
        m.plan(pose(elbow=1024), [0, 0, 1])
    with pytest.raises(ToolFrameError, match='singularity'):
        m.plan(pose(elbow=3072), [0, 0, 1])
    p['tool_offset_mm'] = [-215.99, 0, 0]
    m = ToolFrameModel(p, default_config())
    with pytest.raises(ToolFrameError, match='singularity'):
        m.plan(pose(), [1, 0, 0])


def test_zero_delta_preserves_exact_saved_home():
    r = model().plan(HOME_TICKS, [0, 0, 0])
    assert r['targets_ticks'] == list(HOME_TICKS)


def test_unreachable_and_no_base_wrap():
    with pytest.raises(ToolFrameError):
        model().plan(pose(base=0), [0, 5, 0])
    with pytest.raises(ToolFrameError):
        model().plan(pose(shoulder=2900, elbow=1024), [100, 0, 0])


def test_simulated_floor_is_explicit():
    p = profile()
    assert p['tcp_floor_z_mm'] == -1000
    p['tcp_floor_z_mm'] = 300
    with pytest.raises(ToolFrameError, match='floor_limit'):
        ToolFrameModel(p, default_config()).plan(pose(), [1, 0, 0])


@pytest.mark.parametrize('shoulder,elbow,sign,interval', [(1200,2048,-1,0),(2048,700,-1,-1),(2800,700,1,-1)])
def test_signed_radial_and_elbow_branches(shoulder,elbow,sign,interval):
    m = model()
    p = pose(shoulder=shoulder,elbow=elbow)
    result = m.plan(p,[2,1,0])
    assert result['branch'] == {'elbow_interval':interval,'radial_sign':sign}
    assert abs(result['targets_ticks'][0]-p[0]) < 20
    for sample in result['samples_ticks']:
        f = m.forward(sample)
        beta = math.radians(f['joint_angles_deg']['elbow'])-math.atan2(30,236.82)
        assert math.floor(beta/math.pi) == interval


def test_custom_mapping_is_used_and_profile_is_detached():
    p = profile()
    p['angle_mapping']['base'] = {'scale_deg_per_tick': .087890625,'offset_deg':-180}
    m = ToolFrameModel(p,default_config())
    p['angle_mapping']['base']['offset_deg'] = 0
    assert m.forward(pose(base=1024))['position_mm'] == pytest.approx([0,-345.99,236.82])
    assert m.plan(pose(base=1024),[1,1,0])['position_error_mm'] < 1


def test_full_offset_and_mount_roundtrip():
    p = profile()
    p['installation_deg'] = {'yaw':20,'pitch':15,'roll':-10}
    p['tool_offset_mm'] = [100,20,30]
    m = ToolFrameModel(p,default_config())
    result = m.plan(pose(),[2,-1,1])
    assert result['position_error_mm'] < 1
    f = m.forward(pose())
    r = f['rotation']
    cross = [r[1][0]*r[2][1]-r[2][0]*r[1][1],r[2][0]*r[0][1]-r[0][0]*r[2][1],r[0][0]*r[1][1]-r[1][0]*r[0][1]]
    assert cross == pytest.approx([row[2] for row in r])


def test_quantization_rechecks_soft_limit():
    c = default_config()
    # Continuous target fits <=2048.75; rounding to 2049 must fail.
    c['axes']['base']['max_deg'] = (2048.75-HOME_TICKS[0])/ (4096/360)
    m = ToolFrameModel(profile(),c)
    angle = math.radians(.7*360/4096)
    radius = 345.99
    with pytest.raises(ToolFrameError,match='joint_limit'):
        m.plan(pose(),[radius*(math.cos(angle)-1),-radius*math.sin(angle),0])


def test_pre_quantization_limit_cannot_round_back_into_bounds():
    c = default_config()
    c['axes']['base']['max_deg'] = (2048.2-HOME_TICKS[0])/(4096/360)
    m = ToolFrameModel(profile(),c)
    angle = math.radians(.3*360/4096)
    with pytest.raises(ToolFrameError,match='joint_limit'):
        m.plan(pose(),[345.99*(math.cos(angle)-1),-345.99*math.sin(angle),0])


def test_joint_interpolation_floor_between_valid_endpoints():
    p = profile()
    # Only wrist moves: TCP height has its minimum at wrist=3072 (pitch=270).
    p['tcp_floor_z_mm'] = 136.8201
    m = ToolFrameModel(p,default_config())
    a,b = pose(wrist=3070),pose(wrist=3074)
    _, branch = m._check_path_pose(a)
    m._check_path_pose(b,branch)
    with pytest.raises(ToolFrameError,match='floor_limit'):
        m._check_segment(a,b,branch)


@pytest.mark.parametrize('mutate', [lambda p:p['tool_offset_mm'].__setitem__(0,True), lambda p:p['installation_deg'].__setitem__('yaw',float('nan')), lambda p:p['angle_mapping']['base'].__setitem__('scale_deg_per_tick',0),lambda p:p.__setitem__('max_sample_ticks',True)])
def test_bad_profiles(mutate):
    p=profile()
    mutate(p)
    with pytest.raises(ToolFrameError):
        ToolFrameModel(p,default_config())


def test_errors_have_machine_readable_codes():
    with pytest.raises(ToolFrameError) as failure:
        model().plan(pose(),[101,0,0])
    assert failure.value.code == 'step_too_large'


def test_full_path_checks_continuous_interpolation_and_small_steps():
    m=model()
    result=m.plan(HOME_TICKS,[25,5,-5])
    assert result['path_check_method'] == 'linear_joint_segments_with_curvature_bounds'
    start=m.forward(HOME_TICKS)
    pitch=start['pitch_deg']
    for a,b in zip(result['samples_ticks'],result['samples_ticks'][1:]):
        assert max(abs(u-v) for u,v in zip(a,b)) <= 4
        for i in range(9):
            t=i/8
            ticks=[u+(v-u)*t for u,v in zip(a,b)]
            f=m._fk(ticks)
            assert abs(f['pitch_deg']-pitch) < .3
            assert f['position_mm'][2] > -1000
            assert ticks[5] == HOME_TICKS[5]


def test_fold_singularity_interior_rejected():
    p=profile()
    p['geometry_mm']['upper_b']=0
    p['min_elbow_sine']=.0001
    m=ToolFrameModel(p,default_config())
    a,b=pose(shoulder=2560,elbow=3070),pose(shoulder=2560,elbow=3074)
    _,branch=m._check_path_pose(a)
    with pytest.raises(ToolFrameError,match='branch_change'):
        m._check_segment(a,b,branch)


def test_hand_basis_at_pitch_zero_and_nonzero_yaw():
    # s=-90,e=90,w=90 -> p=0; all six positions remain in servo limits.
    f=model().forward(pose(base=1024,shoulder=1024,wrist=1024))
    assert f['position_mm'] == pytest.approx([0,-336.82,245.99],abs=1e-10)
    assert [row[0] for row in f['rotation']] == pytest.approx([0,-1,0],abs=1e-12)
    assert [row[1] for row in f['rotation']] == pytest.approx([-1,0,0],abs=1e-12)
    assert [row[2] for row in f['rotation']] == pytest.approx([0,0,-1],abs=1e-12)


@pytest.mark.parametrize('error',[-21,21])
def test_forward_and_plan_reject_inconsistent_shoulder_feedback(error):
    ticks=pose()
    ticks[2]+=error
    m=model()
    for operation in (lambda:m.forward(ticks),lambda:m.plan(ticks,[1,0,0])):
        with pytest.raises(ToolFrameError) as failure:
            operation()
        assert failure.value.code == 'shoulder_pair_mismatch'


@pytest.mark.parametrize('error',[-20,20,-7,0])
def test_shoulder_feedback_tolerance_inclusive_and_path_normalizes(error):
    ticks=pose()
    ticks[2]+=error
    m=model()
    m.forward(ticks)
    result=m.plan(ticks,[2,0,0])
    assert result['start_ticks'] == ticks
    assert result['targets_ticks'][1]+result['targets_ticks'][2] == 4096
    assert all(abs(s[1]+s[2]-4096)<=20 for s in result['samples_ticks'])


def test_simulation_reference_is_identity_and_floor_only_constrains_tcp():
    p=profile()
    assert p['installation_deg'] == {'yaw':0,'pitch':0,'roll':180}
    m=ToolFrameModel(p,default_config())
    for row,expected in zip(m.forward(pose())['rotation'],[[1,0,0],[0,1,0],[0,0,1]]):
        assert row == pytest.approx(expected,abs=1e-12)
    assert m.info()['floor_constraint'] == 'tcp_only'
    assert m.info()['tcp_floor_z_mm'] == -1000
    p['tcp_floor_z_mm']=300
    m=ToolFrameModel(p,default_config())
    # Wrist is below 300, but the TCP at pitch=90 is above 300.
    result=m.plan(pose(wrist=1024),[0,0,0])
    assert result['floor_constraint'] == 'tcp_only'
    assert result['collision_verified'] is False


@pytest.mark.parametrize('delta',[
    [1e-6,0,0],[-1e-6,0,0],[0,1e-6,0],
    [0,-1e-6,0],[0,0,1e-6],[0,0,-1e-6],
])
def test_tiny_translation_cannot_succeed_by_only_normalizing_home_follower(delta):
    # HOME follower could change 2049 -> 2056 while all geometric joints stay put.
    with pytest.raises(ToolFrameError) as failure:
        model().plan(HOME_TICKS,delta)
    assert failure.value.code == 'below_resolution'


@pytest.mark.parametrize('start',[HOME_TICKS,pose()])
@pytest.mark.parametrize('angle',[1e-6,-1e-6])
def test_tiny_rotation_requires_actual_orientation_change(start,angle):
    with pytest.raises(ToolFrameError) as failure:
        model().plan(start,[0,0,0],rotation_deg=[0,angle,0])
    assert failure.value.code == 'below_resolution'
