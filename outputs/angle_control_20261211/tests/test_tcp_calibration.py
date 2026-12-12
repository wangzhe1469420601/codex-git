"""Offline calibration evidence, frame composition and control isolation."""
import copy
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from unittest.mock import Mock, patch

import pytest

from app import cli
from app.model import HOME_TICKS, default_config
from app.tool_control import ToolControlMixin
from app.tool_frame import ToolFrameModel
from app.tcp_calibration import evaluate_calibration, read_calibration

ROOT = Path(__file__).resolve().parents[1]
IDENTITY = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def test_nominal_cad_candidate_is_visible_but_never_fills_missing_home():
    data = record()
    data['home_reference']['left_tip_mm']['value'] = [None, None, None]
    data['cad_reference'] = {
        'status': 'cad_nominal_only', 'is_home_tcp': False,
        'saved_cad_candidate_midpoint_Wc_mm': [108.535746, .384995, -10.207571]}
    report = evaluate_calibration(data)
    assert report['status'] == 'incomplete'
    assert report['result'] is None
    assert report['cad_nominal_reference']['is_home_tcp'] is False
    assert report['cad_nominal_reference']['saved_cad_candidate_midpoint_Wc_mm'][0] == 108.535746
    assert report['cad_reference_used_for_transform'] is False
    assert report['hardware_available'] is False
    report['cad_nominal_reference']['saved_cad_candidate_midpoint_Wc_mm'][0] = 0
    assert data['cad_reference']['saved_cad_candidate_midpoint_Wc_mm'][0] == 108.535746


def evidence(value, kind='cad'):
    return {'value': value, 'source': {'kind': kind, 'reference': 'test fixture only'}}


def record():
    return {
        'schema': 'arm-tcp-calibration/1', 'units': 'mm',
        'wrist_cad_frame': {
            'name': 'wrist_C', 'origin': 'CAD wrist pivot',
            'axes': {'x': 'CAD datum X', 'y': 'CAD datum Y', 'z': 'CAD datum Z'},
            'source': {'kind': 'cad', 'reference': 'fixture STEP and datum sheet'}},
        'home_reference': {
            'gripper_tick': evidence(2514),
            'left_tip_mm': evidence([100, 20, 30]),
            'right_tip_mm': evidence([100, -20, 30])},
        'tool_rotation_in_cad': evidence([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
        'cad_to_program_wrist': {
            'from_frame': 'wrist_C', 'to_frame': 'tool_frame_pre_mount',
            'rotation': evidence([[1, 0, 0], [0, 0, -1], [0, 1, 0]]),
            'translation_mm': evidence([10, 20, 30])}}


def test_noncommuting_rotations_and_translation_use_tool_axis_offset():
    report = evaluate_calibration(record())
    assert report['status'] == 'complete'
    assert report['evidence_kind'] == 'cad'
    result = report['result']
    assert result['tcp_in_cad_wrist_mm'] == pytest.approx([100, 0, 30])
    assert result['tcp_in_program_wrist_mm'] == pytest.approx([110, -10, 30])
    assert result['tool_offset_mm'] == pytest.approx([30, -110, 10])
    assert result['tool_rotation_in_program_wrist'] == [[0, -1, 0], [0, 0, -1], [1, 0, 0]]
    assert result['home_tip_separation_mm'] == pytest.approx(40)
    assert report['offline_only'] and not report['hardware_available']
    # Recompose through the existing model, including its Euler convention.
    profile = json.loads((ROOT / 'config/tool_frame_simulation.json').read_text('utf-8'))
    profile.update(tool_offset_mm=result['tool_offset_mm'], installation_deg=result['installation_deg'])
    model = ToolFrameModel(profile, default_config())
    for actual, expected in zip(model.mount, result['tool_rotation_in_program_wrist']):
        assert actual == pytest.approx(expected, abs=1e-10)
    assert model.forward(HOME_TICKS) == model.forward([*HOME_TICKS[:5], 2700])


@pytest.mark.parametrize('rotation', [
    [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
    [[0, 0, -1], [0, 1, 0], [1, 0, 0]],
])
def test_euler_gimbal_lock_recomposes(rotation):
    data = record()
    data['tool_rotation_in_cad']['value'] = rotation
    data['cad_to_program_wrist']['rotation']['value'] = IDENTITY
    result = evaluate_calibration(data)['result']
    profile = json.loads((ROOT / 'config/tool_frame_simulation.json').read_text('utf-8'))
    profile['installation_deg'] = result['installation_deg']
    model = ToolFrameModel(profile, default_config())
    for actual, expected in zip(model.mount, rotation):
        assert actual == pytest.approx(expected, abs=1e-10)


@pytest.mark.parametrize('value', [None, [None, 0, 0]])
def test_unknown_translation_is_incomplete_not_zero(value):
    data = record(); data['cad_to_program_wrist']['translation_mm']['value'] = value
    result = evaluate_calibration(data)
    assert result['status'] == 'incomplete'
    assert result['result'] is None
    assert any('translation_mm' in item['path'] for item in result['issues'])


@pytest.mark.parametrize('value', [True, float('nan'), float('inf'), '30'])
def test_non_numeric_coordinates_rejected(value):
    data = record(); data['home_reference']['left_tip_mm']['value'][0] = value
    assert evaluate_calibration(data)['status'] == 'invalid'


@pytest.mark.parametrize('rotation', [
    [[1, 0, 0], [0, 1, 0], [0, 0, -1]],
    [[2, 0, 0], [0, 1, 0], [0, 0, 1]],
    [[1, 0, 0], [0.1, 1, 0], [0, 0, 1]],
    [[1, 0], [0, 1]],
])
def test_reflection_scaling_skew_and_wrong_shape_rejected(rotation):
    data = record(); data['tool_rotation_in_cad']['value'] = rotation
    assert evaluate_calibration(data)['status'] == 'invalid'


def test_frame_direction_home_identity_and_degenerate_points_rejected():
    for path, value in [
        (('cad_to_program_wrist', 'from_frame'), 'another_CAD_frame'),
        (('cad_to_program_wrist', 'to_frame'), 'base'),
        (('home_reference', 'gripper_tick', 'value'), 2500),
        (('home_reference', 'right_tip_mm', 'value'), [100, 20, 30]),
    ]:
        data = record(); target = data
        for key in path[:-1]: target = target[key]
        target[path[-1]] = value
        assert evaluate_calibration(data)['status'] == 'invalid'


def test_source_required_and_mixed_kinds_are_preserved_without_mutation():
    data = record(); data['home_reference']['left_tip_mm']['source']['kind'] = 'measured'
    before = copy.deepcopy(data)
    report = evaluate_calibration(data)
    assert data == before
    assert report['evidence_kind'] == 'mixed'
    assert report['source_kinds'] == ['cad', 'measured']
    data['home_reference']['left_tip_mm']['source']['reference'] = None
    assert evaluate_calibration(data)['status'] == 'incomplete'


@pytest.mark.parametrize('kind', ['cad', 'measured', 'synthetic', 'recorded', 'configuration', 'user_confirmed'])
def test_verified_flag_never_authorizes_hardware(kind):
    data = record(); data['verified'] = True; data['hardware_available'] = True
    data['wrist_cad_frame']['source']['kind'] = kind
    for group in [*data['home_reference'].values(), data['tool_rotation_in_cad'],
                  data['cad_to_program_wrist']['rotation'], data['cad_to_program_wrist']['translation_mm']]:
        group['source']['kind'] = kind
    report = evaluate_calibration(data)
    assert report['status'] == 'complete' and report['evidence_kind'] == kind
    assert report['hardware_available'] is False


def test_template_and_file_errors_are_reported(tmp_path):
    report = read_calibration(ROOT / 'config/tcp_measurements.template.json')
    assert report['status'] == 'incomplete' and report['result'] is None
    assert read_calibration(tmp_path / 'absent.json')['status'] == 'missing'
    malformed = tmp_path / 'bad.json'; malformed.write_text('{', encoding='utf-8')
    assert read_calibration(malformed)['status'] == 'invalid'


def test_default_path_reads_main_agent_record_and_configuration_home_is_preserved(tmp_path):
    path = tmp_path / 'tcp_measurements.json'
    data = record()
    data['home_reference']['gripper_tick']['source'] = {
        'kind': 'configuration', 'reference': 'app/model.py: HOME_TICKS[5]'}
    path.write_text(json.dumps(data), encoding='utf-8')
    with patch('app.tcp_calibration.DEFAULT_RECORD_PATH', path):
        report = read_calibration()
    assert report['status'] == 'complete'
    assert report['source_kinds'] == ['cad', 'configuration']
    assert report['evidence_kind'] == 'mixed'
    assert report['hardware_available'] is False


def test_cli_calibration_is_independent_of_controller_arm_config_and_driver(tmp_path):
    path = tmp_path / 'record.json'; path.write_text(json.dumps(record()), encoding='utf-8')
    output = io.StringIO()
    with patch.object(cli, 'AngleController', side_effect=AssertionError('Device forbidden')) as factory:
        with redirect_stdout(output):
            rc = cli.main(['--driver', 'hardware', '--config', str(tmp_path / 'absent.json'),
                           'tcp-calibration', str(path)])
    factory.assert_not_called()
    report = json.loads(output.getvalue())
    assert rc == 0 and report['status'] == 'complete'
    assert report['device_access'] is False and report['hardware_available'] is False


@pytest.mark.parametrize('status', ['missing', 'incomplete', 'invalid', 'complete'])
def test_cli_four_states_with_missing_paths_and_no_driver(tmp_path, status):
    path = tmp_path / 'record.json'
    if status != 'missing':
        data = record()
        if status == 'incomplete': data['tool_rotation_in_cad']['value'] = None
        if status == 'invalid': data['tool_rotation_in_cad']['value'] = [[1, 2]]
        path.write_text(json.dumps(data), encoding='utf-8')
    output = io.StringIO()
    with patch.object(cli, 'AngleController', side_effect=AssertionError('Device forbidden')) as factory:
        with redirect_stdout(output):
            rc = cli.main(['--driver', 'hardware', 'tool-calibration', str(path)])
    factory.assert_not_called()
    report = json.loads(output.getvalue())
    assert report['status'] == status
    assert rc == (0 if status == 'complete' else 1)
    assert bool(report['missing']) == (status in ('missing', 'incomplete'))
    assert '不替换已确认CAD运动模型' in report['calibration_summary']


def test_missing_tool_orientation_cannot_be_inferred_from_two_tips():
    data = record(); del data['tool_rotation_in_cad']
    report = evaluate_calibration(data)
    assert report['status'] == 'incomplete' and report['result'] is None
    assert 'tool_rotation_in_cad.value' in report['missing']


def test_invalid_json_types_and_numeric_overflow_do_not_create_results():
    for data in ([], True, 'bad', {'schema': 'unknown'}):
        assert evaluate_calibration(data)['status'] == 'invalid'
    data = record()
    data['home_reference']['left_tip_mm']['value'] = [1.7e308, 20, 30]
    data['home_reference']['right_tip_mm']['value'] = [1.7e308, -20, 30]
    data['cad_to_program_wrist']['translation_mm']['value'] = [1.7e308, 0, 0]
    report = evaluate_calibration(data)
    assert report['status'] == 'invalid' and report['result'] is None
    json.dumps(report, allow_nan=False)


def test_tool_info_includes_calibration_while_hardware_stays_disabled(tmp_path):
    path = tmp_path / 'record.json'; path.write_text(json.dumps(record()), encoding='utf-8')
    controller = ToolControlMixin(); controller.mode = 'hardware'
    controller.driver = Mock(side_effect=AssertionError('Device forbidden'))
    controller.load_tcp_calibration(path)
    info = controller.tool_info()
    assert info['calibration']['status'] == 'complete'
    assert info['calibration_summary'] == info['calibration']['calibration_summary']
    assert info['active_model_kind'] == 'cad_nominal'
    assert info['enabled'] is False
    controller.driver.snapshot.assert_not_called()
    with pytest.raises(ValueError, match='encoder_mapping_unverified'):
        controller._tool_model()


def test_import_and_returned_report_do_not_change_synthetic_model(tmp_path):
    path = tmp_path / 'record.json'; path.write_text(json.dumps(record()), encoding='utf-8')
    controller = ToolControlMixin(); controller.mode = 'mock'; controller.config = default_config()
    before = controller._tool_model().forward(HOME_TICKS)
    imported = controller.load_tcp_calibration(path)
    imported['result']['tool_offset_mm'] = [999, 999, 999]
    controller.tcp_calibration_info()['status'] = 'invalid'
    assert controller.tcp_calibration_info()['status'] == 'complete'
    assert controller.tcp_calibration_info()['result']['tool_offset_mm'] == [30, -110, 10]
    assert controller._tool_model().forward(HOME_TICKS) == before
