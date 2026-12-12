"""Sample contract regressions; synthetic files, no hardware access."""
import copy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from handeye import __main__ as cli


class SampleTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.camera_path = self.root / 'camera.json'
        self.pose_path = self.root / 'pose.json'
        self.board_path = self.root / 'board.json'
        self.samples_path = self.root / 'samples.json'
        np.savez(self.root / 'frame.npz', rgb=np.zeros((8, 8, 3), dtype=np.uint8))
        digest = hashlib.sha256((self.root / 'frame.npz').read_bytes()).hexdigest()
        self.camera = {
            'status': 'stream_verified', 'capture_id': 'd3a55882-e9a3-4cd5-b30c-218605cffb39',
            'host_clock_id': 'a' * 64, 'serial': 'camera-A', 'units': 'm_rad',
            'stream_started_monotonic_ns': 200, 'buffer_flush_completed_monotonic_ns': 300,
            'discarded_camera_timestamps_us': [1000, 1001],
            'resolution': [8, 8], 'depth_scale_m_per_raw_unit': .001, 'aligned_to': 'color',
            'color': {'intrinsics': {'fx': 10, 'fy': 10, 'cx': 4, 'cy': 4}, 'distortion': {}},
            'frames': [{'file': 'frame.npz', 'sha256': digest, 'host_received_monotonic_ns': 400,
                        'camera_timestamps_us': [1002, 1003], 'host_received_at': '2026-12-11T18:00:00+08:00'}],
        }
        self.board = {'physical_dimensions_confirmed': True, 'rigid_mount_confirmed': True}
        self.pose = {
            'units': 'm_rad', 'fk_verified': True, 'stationary_verified': True,
            'camera_buffer_flushed_in_stationary_interval': True,
            'host_clock_id': self.camera['host_clock_id'], 'camera_capture_id': self.camera['capture_id'],
            'stationary_interval_host_monotonic_ns': [100, 500],
            'robot_identity': 'robot-A', 'frame_definition': 'base_from_virtual_wrist',
            'fk_model_sha256': 'b' * 64, 'target_mount_id': 'target-A', 'camera_mount_id': 'mount-A',
            'T_base_ee': np.eye(4).tolist(),
        }
        from handeye.robot_kinematics import frame_contract
        # Synthetic contract fixtures test sample I/O, not actual FK validity.
        self.pose.update(frame_contract())
        self.detection = {'T_cam_target': np.eye(4).tolist(), 'reprojection_error_px': .1}

    def run_sample(self):
        for path, value in ((self.camera_path, self.camera), (self.pose_path, self.pose), (self.board_path, self.board)):
            path.write_text(json.dumps(value), encoding='utf-8')
        with patch.object(cli, 'detect', return_value=copy.deepcopy(self.detection)):
            return cli.add_sample(self.camera_path, 0, self.pose_path, self.board_path, self.samples_path)

    def assert_rejected(self):
        before = self.samples_path.read_bytes() if self.samples_path.exists() else None
        with self.assertRaises(ValueError):
            self.run_sample()
        self.assertEqual(self.samples_path.read_bytes() if self.samples_path.exists() else None, before)

    def test_valid_sample_retains_all_timing_evidence(self):
        self.assertEqual(self.run_sample()['sample_count'], 1)
        session = cli.read_json(self.samples_path)
        sample = session['samples'][0]
        self.assertEqual(sample['host_received_monotonic_ns'], 400)
        self.assertEqual(sample['camera_capture_id'], self.camera['capture_id'])
        self.assertEqual(sample['host_clock_id'], self.camera['host_clock_id'])
        self.assertEqual(sample['camera_capture_evidence'], {k: v for k, v in self.camera.items() if k != 'frames'})
        self.assertEqual(sample['camera_frame_evidence'], self.camera['frames'][0])
        self.assertEqual(sample['robot_pose_evidence'], self.pose)
        self.assertEqual(sample['camera_frame_index'], 0)
        self.assertEqual(sample['camera_manifest_sha256'], hashlib.sha256(self.camera_path.read_bytes()).hexdigest())
        for key in ('fk_model_sha256', 'target_mount_id', 'camera_mount_id'):
            self.assertEqual(session[key], self.pose[key])

    def test_timing_order_rejects_old_frames(self):
        cases = [('stream_started_monotonic_ns', 99), ('stream_started_monotonic_ns', 301),
                 ('buffer_flush_completed_monotonic_ns', 401)]
        for key, value in cases:
            with self.subTest(key=key, value=value):
                old = self.camera[key]; self.camera[key] = value
                self.assert_rejected(); self.camera[key] = old
        self.pose['stationary_interval_host_monotonic_ns'] = [100, 399]
        self.assert_rejected()

    def test_both_device_timestamps_must_follow_discarded(self):
        for stamps in ([1000, 1003], [1002, 1001], [999, 1003], [1002, 999]):
            with self.subTest(stamps=stamps):
                self.camera['frames'][0]['camera_timestamps_us'] = stamps
                self.assert_rejected()

    def test_clock_and_capture_identity_must_match(self):
        for key in ('host_clock_id', 'camera_capture_id'):
            with self.subTest(key=key):
                old = self.pose[key]; self.pose[key] = 'different'
                self.assert_rejected(); self.pose[key] = old

    def test_confirmation_flags_require_boolean_true(self):
        pairs = [(self.board, k) for k in ('physical_dimensions_confirmed', 'rigid_mount_confirmed')]
        pairs += [(self.pose, k) for k in ('fk_verified', 'stationary_verified', 'camera_buffer_flushed_in_stationary_interval')]
        for obj, key in pairs:
            for value in ('false', 1, False):
                with self.subTest(key=key, value=value):
                    obj[key] = value; self.assert_rejected()
            obj[key] = True

    def test_timestamps_require_int_not_bool(self):
        cases = [(self.camera, 'stream_started_monotonic_ns'), (self.camera, 'buffer_flush_completed_monotonic_ns'),
                 (self.camera['frames'][0], 'host_received_monotonic_ns')]
        for obj, key in cases:
            for value in (True, 250.0, '250'):
                with self.subTest(key=key, value=value):
                    old = obj[key]; obj[key] = value
                    self.assert_rejected(); obj[key] = old
        for obj, key in [(self.pose, 'stationary_interval_host_monotonic_ns'),
                         (self.camera, 'discarded_camera_timestamps_us'),
                         (self.camera['frames'][0], 'camera_timestamps_us')]:
            old = obj[key]
            for value in ([True, 5000], [1.0, 5000], [1], None):
                with self.subTest(key=key, value=value):
                    obj[key] = value; self.assert_rejected()
            obj[key] = old

    def test_legacy_preflight_cannot_be_promoted(self):
        for key in ('capture_id', 'host_clock_id', 'stream_started_monotonic_ns',
                    'buffer_flush_completed_monotonic_ns', 'discarded_camera_timestamps_us'):
            with self.subTest(key=key):
                old = self.camera.pop(key); self.assert_rejected(); self.camera[key] = old

    def test_required_pose_identities_are_nonempty_strings(self):
        for key in ('robot_identity', 'frame_definition', 'fk_model_sha256', 'target_mount_id', 'camera_mount_id'):
            for value in (None, '', '  ', 12, {}):
                with self.subTest(key=key, value=value):
                    old = self.pose[key]; self.pose[key] = value
                    self.assert_rejected(); self.pose[key] = old

    def test_all_session_identities_match(self):
        self.run_sample()
        baseline = cli.read_json(self.samples_path)
        replacements = {'serial': 'other', 'board': {}, 'camera': {}, 'robot_identity': 'other',
                        'frame_definition': 'other', 'fk_model_sha256': 'c' * 64,
                        'target_mount_id': 'other', 'camera_mount_id': 'other',
                        'resolution': [4, 4], 'depth_scale_m_per_raw_unit': .002,
                        'units': 'mm_deg', 'aligned_to': 'depth', 'host_clock_id': 'c' * 64}
        for key, value in replacements.items():
            with self.subTest(key=key):
                session = copy.deepcopy(baseline); session['samples'] = []; session[key] = value
                self.samples_path.write_text(json.dumps(session), encoding='utf-8')
                self.assert_rejected()

    def test_camera_units_and_alignment_are_explicit(self):
        for key, value in [('units', 'mm_deg'), ('units', None), ('aligned_to', 'depth'), ('aligned_to', None)]:
            with self.subTest(key=key, value=value):
                old = self.camera[key]; self.camera[key] = value
                self.assert_rejected(); self.camera[key] = old

    def test_hash_and_duplicate_rejections_remain(self):
        original = self.camera['frames'][0]['sha256']
        self.camera['frames'][0]['sha256'] = '0' * 64
        self.assert_rejected()
        self.camera['frames'][0]['sha256'] = original
        self.run_sample(); self.assert_rejected()

    def test_new_capture_same_session_is_allowed(self):
        self.run_sample()
        self.camera['capture_id'] = 'a4ec2a00-4257-4101-9d1c-1f554ce9ab00'
        self.pose['camera_capture_id'] = self.camera['capture_id']
        np.savez(self.root / 'frame.npz', rgb=np.ones((8, 8, 3), dtype=np.uint8))
        self.camera['frames'][0]['sha256'] = hashlib.sha256((self.root / 'frame.npz').read_bytes()).hexdigest()
        self.assertEqual(self.run_sample()['sample_count'], 2)

    def test_solve_exports_explicit_transform_and_inlier_count(self):
        self.run_sample()
        session = cli.read_json(self.samples_path)
        session['samples'].append(copy.deepcopy(session['samples'][0]))
        self.samples_path.write_text(json.dumps(session), encoding='utf-8')
        T = np.eye(4); T[:3, 3] = [.1, .2, .3]
        solved = {'T_base_cam': T.tolist(), 'inlier_indices': [0], 'status': 'offline_unverified'}
        output = self.root / 'calibration.json'
        with patch('sys.argv', ['handeye', 'solve', str(self.samples_path), str(output)]), \
             patch('handeye.solver.solve_samples', return_value=solved), patch('sys.stdout', new_callable=io.StringIO):
            cli.main()
        result = cli.read_json(output)
        self.assertEqual(result['status'], 'solved_pending_physical_validation')
        self.assertEqual(result['valid_sample_count'], 1)
        self.assertEqual(result['rotation_base_cam'], T[:3, :3].tolist())
        self.assertEqual(result['translation_base_cam_m'], [.1, .2, .3])
        self.assertFalse(result['physical_accuracy_verified'])
        self.assertEqual(result['ee_frame'], 'G_body')
        self.assertEqual(result['T_ee_tcp'], self.pose['T_ee_tcp'])


if __name__ == '__main__':
    unittest.main()
