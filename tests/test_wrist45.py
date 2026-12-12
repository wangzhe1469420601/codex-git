"""User-selected nominal phase; never a physical calibration or motion test."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from handeye.robot_kinematics import load_model, pose_from_ticks, pose_from_joint_angles, frame_contract
from handeye.geometry import base_ee_tcp_coordinates
from handeye.session import analyze

ROOT = Path(__file__).resolve().parents[1]


class Wrist45Tests(unittest.TestCase):
    def test_zero_reference_subtracts_phase_exactly_once(self):
        pose = pose_from_ticks([2048,2048,2048,2048,2560,2514])
        reference = pose_from_joint_angles([0,0,0,0])
        self.assertEqual(pose['joint_angles_deg'],dict(base=0.,shoulder=0.,elbow=0.,wrist=0.))
        for key in ('T_base_ee','T_base_tcp','T_ee_tcp'):
            np.testing.assert_allclose(pose[key],reference[key],atol=1e-15)

    def test_midpoint_and_signed_wrist_changes(self):
        for tick, expected in [(2048,-45.),(2560,0.),(3072,45.),(2552,-.703125),(2568,.703125)]:
            pose = pose_from_ticks([2048,2048,2048,2048,tick,2514])
            self.assertAlmostEqual(pose['joint_angles_deg']['wrist'], expected)
            target = pose_from_joint_angles([0,0,0,np.radians(expected)])
            np.testing.assert_allclose(pose['T_base_tcp'], target['T_base_tcp'], atol=1e-15)

    def test_saved_feedback_nominal_result_flags_and_roundtrip(self):
        model = load_model()
        model.update(fk_verified=True,physical_accuracy_verified=True,hardware_xyz_ready=True)
        model['encoder_mapping']['physical_mapping_verified'] = True
        pose = pose_from_ticks([2037,2041,2048,2146,2568,2510],model)
        np.testing.assert_allclose(list(pose['joint_angles_deg'].values()),
                                   [.966796875,-.615234375,8.61328125,.703125],atol=1e-14)
        for key in ('fk_verified','physical_accuracy_verified','hardware_xyz_ready','physical_mapping_verified','device_access'):
            self.assertIs(pose[key],False)
        r = base_ee_tcp_coordinates(pose['T_base_ee'],pose['T_ee_tcp'],point_base=[.3,.1,.2])
        self.assertLess(max(r['roundtrip_error_ee'],r['roundtrip_error_tcp']),1e-14)
        self.assertIsNone(pose['gripper_angle_rad'])
        self.assertEqual(pose['gripper_tick'],2510)

    def test_gripper_and_shoulder_follower_do_not_change_spatial_pose(self):
        original = pose_from_ticks([2048,2048,2048,2048,2560,2514])
        changed = pose_from_ticks([2048,2048,2030,2048,2560,2800])
        for key in ('T_base_ee','T_base_tcp','T_ee_tcp'):
            self.assertEqual(original[key],changed[key])
        self.assertEqual(changed['raw_ticks'][2],2030)
        self.assertEqual(changed['shoulder_pair']['pair_sum_ticks'],4078)

    def test_malformed_mapping_and_wrong_servo_order_rejected(self):
        model = load_model()
        for key, value in [('schema','simulation'),('wrist_zero_tick',2048),('wrist_direction',-1),
                           ('wrist_installation_phase_deg',-45.)]:
            bad = copy.deepcopy(model);bad['encoder_mapping'][key] = value
            with self.assertRaises(ValueError):
                pose_from_ticks([2048]*6,bad)
        with self.assertRaises(ValueError):
            pose_from_ticks([2048]*6,servo_ids=[11,13,12,14,15,1])

    def test_cli_ticks_returns_nominal_pose_without_device(self):
        run = subprocess.run([sys.executable,'-B','-m','handeye','robot-state','--actual-ticks',
                              '2037','2041','2048','2146','2568','2510','--point-base','.3','.1','.2'],
                             cwd=ROOT,capture_output=True,text=True)
        self.assertEqual(run.returncode,0,run.stderr)
        result=json.loads(run.stdout)
        self.assertEqual(result['joint_angles_deg']['wrist'],.703125)
        self.assertEqual(result['input_kind'],'encoder_ticks_with_user_nominal_mapping')
        self.assertFalse(result['fk_verified'])
        self.assertFalse(result['device_access'])

    def test_original_eight_samples_replay_as_nominal_without_solving(self):
        root = ROOT/'evidence/calibration-20261212'
        if not root.exists():
            self.skipTest('Local original RGB-D data is not distributed')
        with tempfile.TemporaryDirectory() as directory,patch('handeye.session.solve_samples') as solve:
            report = analyze(root,Path(directory)/'derived')
            self.assertEqual(report['sample_count'],8)
            self.assertEqual(report['fit_count'],7)
            self.assertEqual(report['heldout_count'],1)
            self.assertIn('physical_fk_unverified',report['blocking_reasons'])
            self.assertNotIn('actual_encoder_mapping_unavailable',report['blocking_reasons'])
            self.assertIsNone(report['T_base_cam'])
            solve.assert_not_called()

    def test_new_pending_configuration_matches_default(self):
        from handeye.robot_kinematics import validate_frame_contract
        document=json.loads((ROOT/'config/calibration.wrist45.pending.json').read_text())
        validate_frame_contract(document)
        self.assertIsNone(document['T_base_cam'])
