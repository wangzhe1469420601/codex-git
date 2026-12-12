"""Independent offline review regressions. Failing tests expose integration gaps.

All measurement fixtures are fabricated. No device, GUI window or runtime
transport is opened. Subprocesses isolate global runtime imports.
"""
import contextlib
import io
from pathlib import Path
import queue
import subprocess
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent
APP = HERE.parents[1]/'angle_control_20261211'
CANDIDATE = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(APP))

from test_encoder_mapping import fixture, change_source
import encoder_mapping as em
from app.cad_tool import cad_motion_profile, load_cad_tool_model
from app.drivers import HardwareDriver
from app.measured_tool import load_measured_tool_model
from app.model import default_config, TOOL_RUNTIME, TOOL_IDENTITY, AXIS_INDEX


def mapping(pair_sum=4096, base_sign=-1):
    doc = fixture('measured')
    cad_hash = cad_motion_profile()['source_cad_sha256']
    doc['cad_profile_sha256'] = cad_hash
    def edit(data):
        for name in em.JOINTS:
            data['datums'][name]['cad_profile_sha256'] = cad_hash
            for row, delta in zip(data['observations'][name], (-80, 80, 0)):
                row['ticks'] = [2048]*5+[2514]
                row['ticks'][AXIS_INDEX[name]] += delta
                row['ticks'][2] = pair_sum-row['ticks'][1]
                row['q_deg'] = (base_sign if name == 'base' else 1)*delta*em.SCALE
    change_source(doc, edit)
    return em.solve(doc)


def config(record):
    return dict(default_config(), runtime_profile=TOOL_RUNTIME,
                identity=TOOL_IDENTITY, encoder_mapping=record)


class LocalService:
    """No transport. Captures calls rather than enforcing a production protocol."""
    failure = cleanup_error = None
    def __init__(self, ticks):
        self.current = {'positions': list(ticks), 'lease': True}
        self.calls = []
    def snapshot(self):
        return dict(self.current)
    def follow_trajectory(self, points, **options):
        self.calls.append(options)
        self.points = list(points)
        return {'status': 'reached', 'feedback': self.snapshot()}


def driver(record, ticks):
    service = LocalService(ticks)
    instance = HardwareDriver(config(record), service_factory=lambda *a, **k: service,
                              port_provider=lambda: [])
    instance._service, instance._connected = service, True
    return instance, service


def isolated(code):
    return subprocess.run([sys.executable, '-B', '-c', code], capture_output=True, text=True)


class IntegrationReview(unittest.TestCase):
    def test_cli_null_mapping_rejected_before_controller_creation(self):
        from app.cli import main
        with patch('app.cli.load_config', return_value=config(None)), \
             patch('app.cli.AngleController', side_effect=AssertionError('No controller/device')) as constructor, \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(['--driver', 'hardware', 'tool-move', '1', '0', '0']), 1)
        constructor.assert_not_called()

    def test_cli_synthetic_mapping_rejected_before_controller_creation(self):
        from app.cli import main
        document = mapping()['input']
        document['calibration_kind'] = 'synthetic'
        document['evidence']['angles']['kind'] = 'synthetic'
        with patch('app.cli.load_config', return_value=config(em.solve(document))), \
             patch('app.cli.AngleController', side_effect=AssertionError('No controller/device')) as constructor, \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(['--driver', 'hardware', 'tool-move', '1', '0', '0']), 1)
        constructor.assert_not_called()

    def test_state_and_info_agree_about_measured_availability(self):
        model = load_measured_tool_model(config(mapping()))
        self.assertEqual(model.state([2048]*5+[2514])['hardware_available'], model.info()['hardware_available'])

    def test_noncanonical_observed_pair_reaches_service_preflight(self):
        record = mapping(pair_sum=4090)
        ticks = [2048, 2048, 2042, 2048, 2048, 2514]
        model = load_measured_tool_model(config(record))
        model.check_feedback(ticks)
        plan = model.plan(ticks, [2, 0, 0])
        # A sentinel transport guarantees no accidental device access. This
        # test should reach readiness validation, not reject measured pairing.
        code = f"""
import sys
sys.path.insert(0, {str(CANDIDATE/'client')!r})
from control.service import UnifiedControlService
service = UnifiedControlService(object(), start_heartbeat=False)
try:
    service.follow_trajectory([], start_ticks={plan['start_ticks']!r})
except Exception as exc:
    print(type(exc).__name__ + ': ' + str(exc))
"""
        result = isolated(code)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn('start shoulders must sum to 4096', result.stdout)

    def test_simulation_plan_cannot_be_dispatched_as_measured(self):
        # Reversing the calibrated base sign makes a simulation Y plan move in
        # the wrong physical lateral direction while all interval checks pass.
        record = mapping(base_sign=1)
        ticks = [2048]*5+[2514]
        simulated = load_cad_tool_model(default_config()).plan(ticks, [0, 2, 0])
        self.assertEqual(simulated['angle_mapping_status'], 'simulation_only')
        device, service = driver(record, ticks)
        with self.assertRaises((ValueError, RuntimeError)):
            device.follow_tool_plan(simulated, speed_ticks_s=12, acceleration_raw=1)
        self.assertEqual(service.calls, [])

    def test_current_feedback_must_pass_measured_pair_before_dispatch(self):
        record = mapping()
        ticks = [2048]*5+[2514]
        plan = load_measured_tool_model(config(record)).plan(ticks, [2, 0, 0])
        # Each leader/follower deviation is within the service's +/-2 start
        # tolerance, yet sum=4100 violates the metrology's 4096 +/-2 check.
        actual = ticks[:]
        actual[1] += 2
        actual[2] += 2
        with self.assertRaises(ValueError):
            em.validate_ticks(record, actual)
        device, service = driver(record, actual)
        with self.assertRaises((ValueError, RuntimeError)):
            device.follow_tool_plan(plan, speed_ticks_s=12, acceleration_raw=1)
        self.assertEqual(service.calls, [])

    def test_observed_pair_tolerance_is_not_a_command_target_constraint(self):
        record = mapping(pair_sum=4090)
        ticks = [2048, 2048, 2042, 2048, 2048, 2514]
        model = load_measured_tool_model(config(record))
        plan = model.plan(ticks, [2, 0, 0])
        self.assertEqual(sum(plan['targets_ticks'][1:3]), 4096)
        model._check_ticks(plan['targets_ticks'], integer=True)
        with self.assertRaises(ValueError):
            model.check_feedback(plan['targets_ticks'])

    def test_outside_measured_target_is_blocked_before_service(self):
        record = mapping()
        ticks = [2048]*5+[2514]
        target = ticks[:]
        target[0] = 2129
        device, service = driver(record, ticks)
        with self.assertRaises(ValueError):
            device.follow_tool_plan(dict(start_ticks=ticks, samples_ticks=[ticks, target], targets_ticks=target))
        self.assertEqual(service.calls, [])

    def test_runtime_selection_honors_requested_path_before_imports(self):
        code = f"""
import sys
from pathlib import Path
sys.path.insert(0, {str(APP)!r})
from app.drivers import _runtime
from app.model import TOOL_RUNTIME
_runtime(TOOL_RUNTIME)
_runtime('legacy-dev9')
_runtime(TOOL_RUNTIME)
import control.service
assert Path(control.service.__file__).resolve().is_relative_to(Path({str(CANDIDATE/'client')!r}).resolve()), control.service.__file__
"""
        result = isolated(code)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_runtime_rejects_switch_after_other_runtime_import(self):
        code = f"""
import sys
sys.path.insert(0, {str(APP)!r})
from app.drivers import _runtime, DriverError
from app.model import TOOL_RUNTIME
_runtime('legacy-dev9')
import arm_absolute_client
try:
    _runtime(TOOL_RUNTIME)
except DriverError as exc:
    assert exc.code == 'runtime_already_loaded_restart_required'
else:
    raise AssertionError('Mixed runtime import accepted')
"""
        result = isolated(code)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_gui_poll_keeps_valid_hardware_xyz_press_active(self):
        # Exercise the actual poll method without creating Tk or a controller
        # worker. Only widgets and the already-valid model report are mocked.
        from app.gui import AngleWindow
        controller = SimpleNamespace(messages=queue.Queue(), check_health=lambda: None,
            failure=None, phase='ready', stop_pending=False, closing=False, mode='hardware',
            config=config(mapping()), driver=object(), tool_info=lambda: {'enabled': True, 'reason': ''})
        window = SimpleNamespace(controller=controller, tool_futures=[], tool_held=('X', 1),
            axis_buttons=[], tool_hold_buttons={}, safe_description=lambda: '', poll=lambda: None,
            cancel_tool=Mock())
        for name in ('tool_calibration_summary', 'tool_description', 'tool_status', 'tool_preview_button',
                     'tool_move_button', 'tool_gripper_button', 'pose_button', 'reset_button', 'fill_button',
                     'connect_button', 'disconnect_button', 'mode_box', 'save_button', 'default_button',
                     'inject_button', 'safe_text', 'root'):
            setattr(window, name, Mock())
        AngleWindow.poll(window)
        window.cancel_tool.assert_not_called()


if __name__ == '__main__':
    unittest.main()
