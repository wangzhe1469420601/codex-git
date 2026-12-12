"""New default model must never interpret actual ticks through the old wrist FK."""
import unittest
import copy
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

import numpy as np

from handeye.robot_kinematics import (load_model, pose_from_ticks, pose_from_joint_angles,
                                     frame_contract, validate_frame_contract)
from handeye.api import robot_coordinates, target_coordinates_from_pose, target_coordinates
from handeye import __main__ as cli

ROOT = Path(__file__).resolve().parents[1]


class CadDefaultRegressionTests(unittest.TestCase):
    def test_default_ee_is_confirmed_body_frame(self):
        self.assertEqual(load_model()['ee_frame'], 'G_body')

    def test_actual_ticks_without_wrist_mapping_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'encoder.*mapping|wrist'):
            pose_from_ticks([2037, 2041, 2048, 2146, 2568, 2510], load_model(ROOT/'config/robot_cad.json'))

    def test_flags_or_simulation_map_cannot_enable_actual_feedback(self):
        model = load_model(ROOT/'config/robot_cad.json')
        model.update(encoder_mapping={'wrist': {'zero_tick': 2048}}, fk_verified=True,
                     hardware_xyz_ready=True, physical_accuracy_verified=True)
        with self.assertRaisesRegex(ValueError, 'encoder mapping'):
            pose_from_ticks([2048]*6, model)
        pose = pose_from_joint_angles([0]*4, model)
        for key in ('fk_verified', 'hardware_xyz_ready', 'physical_accuracy_verified'):
            self.assertIs(pose[key], False)

    def test_frozen_config_and_evaluator_hashes_match(self):
        model = load_model()
        for source in model['sources']:
            self.assertEqual(hashlib.sha256((ROOT/source['path']).read_bytes()).hexdigest(), source['sha256'])
        model['cad_profile']['T_G_TCP_fixed'][0][3] += 1
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            pose_from_joint_angles([0]*4, model)

    def test_reference_units_axes_and_fixed_offset(self):
        pose = pose_from_joint_angles([0]*4)
        np.testing.assert_allclose(np.array(pose['T_base_tcp'])[:3, 3],
                                   [.354524316553338, -.000780004820062, .226607561691583], atol=1e-14)
        np.testing.assert_allclose(np.array(pose['T_ee_tcp'])[:3, 3],
                                   [.10853574445850342, 0, -.010207566461047406], atol=1e-14)
        np.testing.assert_allclose(np.array(pose['T_base_tcp'])[:3, :3], np.eye(3), atol=1e-14)
        turned = pose_from_joint_angles([np.pi/2, 0, 0, 0])
        p = np.array(pose['T_base_tcp'])[:3, 3]
        np.testing.assert_allclose(np.array(turned['T_base_tcp'])[:3, 3], [-p[1], p[0], p[2]], atol=1e-14)

    def test_multiple_poses_openings_chain_and_roundtrip(self):
        for degrees in ([0]*4, [90,0,0,0], [0,0,0,90], [35,-25,40,-55], [-40,20,-15,32]):
            baseline = None
            for opening in (-.4, 0., .7):
                state = robot_coordinates(np.radians(degrees), point_base=[.31,-.08,.23], gripper_angle_rad=opening)
                a, y, c = (np.array(state[k]) for k in ('T_base_ee','T_ee_tcp','T_base_tcp'))
                np.testing.assert_allclose(a @ y, c, atol=1e-14)
                np.testing.assert_allclose(state['T_ee_base'] @ a, np.eye(4), atol=1e-14)
                for frame in ('ee','tcp'):
                    self.assertLess(state[f'roundtrip_error_{frame}'], 1e-14)
                if baseline is None:
                    baseline = (a, y, c)
                else:
                    for old, new in zip(baseline, (a, y, c)):
                        np.testing.assert_array_equal(old, new)

    def test_legacy_config_and_mixed_contract_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Legacy'):
            load_model(ROOT/'config/robot_kinematics.json')
        for key, value in [('ee_frame','virtual_wrist'),('units','mm_deg'),('T_ee_tcp',np.eye(4)),
                           ('fk_model_sha256','old')]:
            document = {**frame_contract(), key: value}
            with self.assertRaises(ValueError):
                validate_frame_contract(document)

    def test_camera_wrapper_keeps_nominal_status_and_confirmed_offset(self):
        pose = pose_from_joint_angles([.2,.1,-.1,.3])
        calibration = {**frame_contract(), 'T_base_cam':np.eye(4).tolist(), 'physical_accuracy_verified':True}
        result = target_coordinates_from_pose(calibration, pose, point_cam=[.3,.1,.2])
        expected = robot_coordinates([.2,.1,-.1,.3], point_base=[.3,.1,.2])
        np.testing.assert_allclose(result['point_tcp'], expected['point_tcp'], atol=1e-14)
        self.assertFalse(result['physical_accuracy_verified'])
        with self.assertRaises(ValueError):
            target_coordinates_from_pose({**calibration,'ee_frame':'virtual_wrist'}, pose, point_cam=[0,0,1])

    def test_public_camera_api_rejects_legacy_metadata_and_bare_matrix(self):
        for key, value in [('ee_frame','virtual_wrist'),('units','mm_deg'),('fk_model_sha256','old')]:
            with self.assertRaises(ValueError):
                target_coordinates({'T_base_cam':np.eye(4).tolist(), key:value},
                                   np.eye(4), point_cam=[.1,.2,.3])
        with self.assertRaises(ValueError):
            target_coordinates({**frame_contract(),'T_base_cam':np.eye(4).tolist()},
                               np.eye(4), point_cam=[.1,.2,.3])

    def test_cli_actual_ticks_exits_without_pose_and_geometric_command_works(self):
        prefix = [sys.executable, '-B', '-m', 'handeye', 'robot-state', '--model', 'config/robot_cad.json']
        run = subprocess.run(prefix+['--actual-ticks','2037','2041','2048','2146','2568','2510',
                                     '--point-base','.3','.1','.2'], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(run.returncode, 2, run.stderr)
        self.assertIsNone(json.loads(run.stdout)['T_base_ee'])
        run = subprocess.run(prefix+['--joint-rad','0','.1','.2','.3','--point-base','.3','.1','.2'],
                             cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(run.returncode, 0, run.stderr)
        result = json.loads(run.stdout)
        self.assertEqual(result['ee_frame'],'G_body')
        self.assertFalse(result['device_access'])

    def test_pending_cad_config_matches_current_model(self):
        pending = json.loads((ROOT/'config/calibration.cad.pending.json').read_text())
        validate_frame_contract(pending, load_model(ROOT/'config/robot_cad.json'))
        self.assertIsNone(pending['T_base_cam'])

    def test_raw_session_excludes_missing_mapping_without_solving_or_overwriting(self):
        from handeye.session import analyze
        root = ROOT/'evidence/calibration-20261212'
        if not root.exists():
            self.skipTest('Local original RGB-D data is not distributed')
        with tempfile.TemporaryDirectory() as directory, patch('handeye.session.solve_samples') as solve:
            report = analyze(root, Path(directory)/'derived', model_path=ROOT/'config/robot_cad.json')
            self.assertEqual(report['status'],'mapping_unavailable')
            self.assertEqual(report['sample_count'],0)
            blocked = [r for r in report['excluded'] if r['reason']=='actual_encoder_mapping_unavailable']
            self.assertEqual(len(blocked),8)
            self.assertEqual(report['ee_frame'],'G_body')
            self.assertIsNone(report['T_base_cam'])
            solve.assert_not_called()

    def test_cli_rejects_old_sample_session_before_solver(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/'old.json'
            source.write_text(json.dumps({'samples':[], 'ee_frame':'virtual_wrist'}))
            with patch('sys.argv',['handeye','solve',str(source),str(Path(directory)/'out.json')]), \
                 patch('handeye.solver.solve_samples') as solve, self.assertRaises(ValueError):
                cli.main()
            solve.assert_not_called()
