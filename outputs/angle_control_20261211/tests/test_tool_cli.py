"""CLI tool commands: offline planning and explicit, mocked connection lifecycle."""
from concurrent.futures import Future
from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app import cli
from app.model import HOME_TICKS,default_config,save_config


def resolved(value):
    future=Future();future.set_result(value);return future


class ToolCliTests(unittest.TestCase):
    def setUp(self):
        self.folder=tempfile.TemporaryDirectory();self.addCleanup(self.folder.cleanup)
        self.config=Path(self.folder.name)/'arm.json';save_config(self.config,default_config())
        self.output=io.StringIO()

    def run_cli(self,*arguments):
        with redirect_stdout(self.output):
            return cli.main(['--config',str(self.config),*arguments])

    def model_module(self):
        module=ModuleType('app.tool_frame')
        model=Mock();model.plan.return_value={'targets_ticks':list(HOME_TICKS),'path_checked':True}
        module.load_tool_model=Mock(return_value=model)
        return module,model

    def test_plan_uses_simulation_home_and_never_constructs_controller(self):
        module,model=self.model_module()
        with patch.dict(sys.modules,{'app.tool_frame':module}),patch.object(cli,'AngleController') as constructor:
            self.assertEqual(self.run_cli('--driver','hardware','tool-plan','1','-2','3'),0)
        constructor.assert_not_called()
        model.plan.assert_called_once_with(list(HOME_TICKS),[1.,-2.,3.])
        args=module.load_tool_model.call_args.args
        self.assertEqual(args[0],cli.ROOT/'config/tool_frame_simulation.json')
        self.assertEqual(args[1],default_config());self.assertEqual(args[2],'simulation')
        report=json.loads(self.output.getvalue())
        self.assertFalse(report['device_access']);self.assertTrue(report['simulation_only'])
        self.assertEqual(report['model'],'simulation')

    def test_explicit_ticks_are_forwarded_in_six_servo_order(self):
        module,model=self.model_module();ticks=[2040,2040,2056,2200,2500,2400]
        with patch.dict(sys.modules,{'app.tool_frame':module}),patch.object(cli,'AngleController') as constructor:
            self.assertEqual(self.run_cli('tool-plan','0','0','0','--ticks',*map(str,ticks)),0)
        model.plan.assert_called_once_with(ticks,[0.,0.,0.]);constructor.assert_not_called()

    def test_plan_failure_keeps_specific_error_and_zero_device_access(self):
        module,_=self.model_module();module.load_tool_model.side_effect=ValueError('invalid_profile: missing calibration')
        with patch.dict(sys.modules,{'app.tool_frame':module}),patch.object(cli,'AngleController') as constructor:
            self.assertEqual(self.run_cli('tool-plan','0','0','0'),1)
        constructor.assert_not_called()
        report=json.loads(self.output.getvalue());self.assertFalse(report['device_access'])
        self.assertIn('invalid_profile',report['error'])

    def test_nonfinite_and_incomplete_ticks_rejected_before_controller(self):
        invalid=[('tool-plan','nan','0','0'),('tool-move','1','inf','0'),
                 ('tool-gripper','nan'),('tool-gripper','2','--speed','inf'),
                 ('tool-plan','0','0','0','--ticks','1','2','3')]
        for args in invalid:
            with self.subTest(args=args),patch.object(cli,'AngleController') as constructor,redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as caught:self.run_cli(*args)
                self.assertEqual(caught.exception.code,2);constructor.assert_not_called()

    def controller(self):
        controller=Mock(config=default_config(),driver=None,log_path='mock-only.jsonl')
        controller.connect.return_value=resolved({})
        controller.move_tool.return_value=resolved({'status':'arrived'})
        controller.move_gripper_tool.return_value=resolved({'status':'arrived'})
        return controller

    def test_move_defaults_mock_and_preserves_increment_and_parameters(self):
        controller=self.controller()
        with patch.object(cli,'AngleController',return_value=controller):
            self.assertEqual(self.run_cli('tool-move','1','-2','3','--speed','2','--acceleration','3'),0)
        controller.connect.assert_called_once_with('mock','COM3',confirmed=False)
        controller.move_tool.assert_called_once_with([1.,-2.,3.],speed_deg_s=2.,acceleration_raw=3)
        controller.reset.assert_not_called();controller.shutdown.assert_called_once()

    def test_gripper_positive_means_open_without_encoder_sign_conversion(self):
        controller=self.controller()
        with patch.object(cli,'AngleController',return_value=controller):
            self.assertEqual(self.run_cli('tool-gripper','5'),0)
        controller.move_gripper_tool.assert_called_once_with(5.,speed_deg_s=None,acceleration_raw=None)
        controller.move_tool.assert_not_called();controller.move_axis.assert_not_called()

    def test_invalid_speed_or_acceleration_does_not_connect(self):
        for flags in (('--speed','0'),('--acceleration','21')):
            with self.subTest(flags=flags):
                controller=self.controller()
                with patch.object(cli,'AngleController',return_value=controller):
                    self.assertEqual(self.run_cli('tool-gripper','5',*flags),1)
                controller.connect.assert_not_called();controller.move_gripper_tool.assert_not_called()

    def test_hardware_xyz_rejected_before_controller_or_connection(self):
        with patch.object(cli,'AngleController') as constructor:
            self.assertEqual(self.run_cli('--driver','hardware','--site-ready','tool-move','1','0','0'),1)
        constructor.assert_not_called()
        value=json.loads(self.output.getvalue())
        self.assertFalse(value['device_access'])
        self.assertIn('tool_geometry_unverified',value['error'])

    def test_future_failure_reports_error_and_disconnects(self):
        controller=self.controller();controller.driver=object()
        future=Future();future.set_exception(RuntimeError('tool_geometry_unverified: measured geometry absent'))
        controller.move_tool.return_value=future;controller.disconnect.return_value=resolved({})
        with patch.object(cli,'AngleController',return_value=controller):
            self.assertEqual(self.run_cli('tool-move','1','0','0'),1)
        self.assertIn('tool_geometry_unverified',json.loads(self.output.getvalue())['error'])
        controller.disconnect.assert_called_once();controller.shutdown.assert_called_once()


if __name__=='__main__':unittest.main()
