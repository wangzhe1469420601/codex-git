"""Camera tests use synthetic frames and SDK doubles; no hardware is opened."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

from backend.camera import CameraService, Frame, MAX_PREVIEW_AGE_S, MAX_LIVE_AGE_S
from backend.camera_geometry import (FRAME, identities_match, sample_surface,
                                      validate_calibration)


ROOT = Path(__file__).resolve().parents[1]


def document():
    return json.loads((ROOT/"profiles/camera-calibration-example.json").read_text(encoding="utf-8"))


def make_frame(mode="demo", age=0):
    identity = document()["identity"]
    if mode == "live":
        identity["serial"] = "TEST-HARDWARE"
    width, height = identity["resolution"]
    yy, xx = np.mgrid[:height, :width]
    depth = np.full((height, width), 600, dtype=np.float32)
    xyz = np.stack(((xx-320)*depth/600, (yy-180)*depth/600, depth), axis=-1).astype(np.float32)
    color = np.full((height, width, 3), 127, dtype=np.uint8)
    jpeg = cv2.imencode(".jpg", color)[1].tobytes()
    return Frame("frozen-test-1", mode, time.monotonic()-age, identity,
                 color, depth, xyz, jpeg, jpeg, 30)


class CalibrationTests(unittest.TestCase):
    def test_example_recomputes_valid_rigid_transform(self):
        calibration = validate_calibration(document())
        self.assertLess(calibration.check_rms_mm, 1e-6)
        np.testing.assert_allclose(calibration.transform([[0, 0, 600]]), [[280, 0, 150]], atol=1e-6)

    def test_claimed_valid_boolean_does_not_bypass_independent_checks(self):
        value = document()
        value["validated"] = True
        value["checks"][0]["base_mm"][0] += 30
        with self.assertRaisesRegex(ValueError, "独立检查"):
            validate_calibration(value)

    def test_training_point_reused_as_check_is_rejected(self):
        value = document()
        value["checks"][0] = copy.deepcopy(value["pairs"][0])
        with self.assertRaisesRegex(ValueError, "重复"):
            validate_calibration(value)

    def test_planar_data_cannot_establish_spatial_calibration(self):
        value = document()
        for pair in value["pairs"]:
            pair["camera_mm"][2] = 600
            pair["base_mm"][2] = 150
        with self.assertRaisesRegex(ValueError, "不同高度"):
            validate_calibration(value)

    def test_declared_transform_is_checked_against_measurements(self):
        value = document()
        value["translation_mm"][0] += 2
        with self.assertRaisesRegex(ValueError, "重算结果"):
            validate_calibration(value)

    def test_reflection_units_and_nonfinite_numbers_are_rejected(self):
        for field, item in [("rotation", [[1,0,0],[0,1,0],[0,0,-1]]),
                            ("units", "m"), ("translation_mm", [float("nan"),0,0])]:
            with self.subTest(field=field):
                value = document()
                value[field] = item
                with self.assertRaises(ValueError):
                    validate_calibration(value)

    def test_synthetic_identity_cannot_be_relabelled_measured(self):
        value = document()
        value["provenance"] = "measured"
        with self.assertRaisesRegex(ValueError, "模拟相机"):
            validate_calibration(value)

    def test_changed_camera_intrinsics_invalidates_match(self):
        identity = document()["identity"]
        changed = copy.deepcopy(identity)
        changed["intrinsic"][0] += 1
        self.assertFalse(identities_match(identity, changed))


class SamplingTests(unittest.TestCase):
    def setUp(self):
        self.frame = make_frame()

    def test_metric_surface_sampling_and_segment_interiors(self):
        pixels, points = sample_surface(self.frame.depth_mm, self.frame.xyz_mm, [[300,180],[340,180]])
        self.assertGreater(len(pixels), 2)
        np.testing.assert_allclose(points[0], [-20,0,600], atol=1e-6)
        np.testing.assert_allclose(points[-1], [20,0,600], atol=1e-6)

    def test_invalid_depth_inside_a_segment_rejects_whole_path(self):
        self.frame.depth_mm[:,319:323] = 0
        with self.assertRaisesRegex(ValueError, "深度"):
            sample_surface(self.frame.depth_mm, self.frame.xyz_mm, [[300,180],[340,180]])

    def test_depth_edge_is_not_interpolated_into_free_space(self):
        self.frame.depth_mm[:,320:] = 700
        self.frame.xyz_mm[:,320:,2] = 700
        with self.assertRaisesRegex(ValueError, "边缘"):
            sample_surface(self.frame.depth_mm, self.frame.xyz_mm, [[316,180],[324,180]])

    def test_wrong_scale_and_nan_cloud_are_rejected(self):
        self.frame.xyz_mm[:] *= .001
        with self.assertRaisesRegex(ValueError, "单位"):
            sample_surface(self.frame.depth_mm, self.frame.xyz_mm, [[320,180]])
        self.frame = make_frame()
        self.frame.xyz_mm[180,320] = np.nan
        with self.assertRaisesRegex(ValueError, "无效"):
            sample_surface(self.frame.depth_mm, self.frame.xyz_mm, [[320,180]])

    def test_fractional_pixels_boolean_and_outside_image_fail(self):
        for pixels in ([[320.5,180]], [[True,180]], [[0,0]], [], [[640,180]]):
            with self.subTest(pixels=pixels), self.assertRaises(ValueError):
                sample_surface(self.frame.depth_mm, self.frame.xyz_mm, pixels)


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.service = CameraService(ROOT)

    def tearDown(self):
        self.service.shutdown()

    def install_frame(self, frame, calibration=None):
        self.service._latest = self.service._frozen = frame
        self.service._mode = frame.mode
        if calibration:
            self.service._calibration = validate_calibration(calibration)

    def sample(self, frame=None, **fields):
        frame = frame or self.service._frozen
        return self.service.command("sample", {"frame_id": frame.identifier,
            "pixels": [[320,180]], "clearance_mm": 60, **fields})

    def test_no_calibration_does_not_substitute_identity(self):
        self.install_frame(make_frame("live"))
        result = self.sample()
        self.assertEqual(result["points_camera_mm"], [[0,0,600]])
        self.assertIsNone(result["points_base_mm"])
        self.assertFalse(result["usable_for_robot"])

    def test_demo_clearance_uses_base_z_and_never_authorizes_robot(self):
        self.install_frame(make_frame(), document())
        result = self.sample()
        np.testing.assert_allclose(result["surface_points_base_mm"], [[280,0,150]], atol=1e-6)
        np.testing.assert_allclose(result["clearance_points_base_mm"], [[280,0,210]], atol=1e-6)
        self.assertTrue(result["simulated"])
        self.assertFalse(result["usable_for_robot"])
        self.assertFalse(result["collision_checked"])

    def test_measured_calibration_and_fresh_matching_live_frame_required(self):
        value = document()
        value["identity"]["serial"] = "TEST-HARDWARE"
        value["provenance"] = "measured"
        self.install_frame(make_frame("live"), value)
        self.assertTrue(self.sample()["usable_for_robot"])
        self.service._frozen = replace(self.service._frozen, captured=time.monotonic()-MAX_LIVE_AGE_S-.1)
        result = self.sample()
        self.assertFalse(result["usable_for_robot"])
        self.assertIsNotNone(result["points_base_mm"])

    def test_frozen_frame_replaced_or_expired_is_rejected(self):
        self.install_frame(make_frame())
        with self.assertRaisesRegex(ValueError, "替换"):
            self.sample(frame_id="different-frame")
        self.service._frozen = replace(self.service._frozen, captured=time.monotonic()-MAX_PREVIEW_AGE_S-1)
        with self.assertRaisesRegex(ValueError, "120 秒"):
            self.sample()

    def test_new_camera_identity_cancels_live_eligibility(self):
        value = document()
        value["identity"]["serial"] = "TEST-HARDWARE"
        value["provenance"] = "measured"
        self.install_frame(make_frame("live"), value)
        changed = copy.deepcopy(self.service._latest.identity)
        changed["serial"] = "REPLACEMENT-CAMERA"
        self.service._latest = replace(self.service._latest, identity=changed)
        self.assertFalse(self.sample()["usable_for_robot"])

    def test_stop_during_sampling_invalidates_selection(self):
        self.install_frame(make_frame(), document())
        original = sample_surface
        def interrupt(depth, xyz, pixels):
            result = original(depth, xyz, pixels)
            self.service.command("stop", {})
            return result
        with patch("backend.camera.sample_surface", side_effect=interrupt):
            with self.assertRaisesRegex(ValueError, "变化"):
                self.sample()

    def test_freeze_retains_exact_rgbd_frame(self):
        first = make_frame()
        self.service._latest = first
        frozen = self.service.command("freeze", {})
        self.service._latest = replace(make_frame(), identifier="next-frame")
        self.assertEqual(frozen["frame_id"], first.identifier)
        self.assertIs(self.service._frozen, first)
        self.assertEqual(self.service.jpeg("frozen"), first.color_jpeg)

    def test_calibration_command_recomputes_validation(self):
        self.install_frame(make_frame())
        result = self.service.command("calibration", {"document": document()})
        self.assertTrue(result["matches_current_camera"])
        self.assertEqual(result["provenance"], "synthetic")
        json.dumps(self.service.status(), allow_nan=False)

    def test_demo_lifecycle_uses_no_sdk_and_releases_frame(self):
        with patch.object(self.service, "_run_live", side_effect=AssertionError("Unexpected hardware access")):
            self.service.command("start", {"mode":"demo"})
            deadline = time.monotonic()+3
            while self.service._latest is None and time.monotonic()<deadline:
                time.sleep(.01)
            status = self.service.status()
            self.assertTrue(status["running"])
            self.assertEqual(status["mode"], "demo")
            image = self.service.jpeg()
            self.assertTrue(image.startswith(b"\xff\xd8"))
            self.assertEqual(cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR).shape, (360,640,3))
            self.service.command("freeze", {})
            self.assertFalse(self.sample()["usable_for_robot"])
            self.service.command("stop", {})
            self.assertFalse(self.service.status()["running"])
            self.assertIsNone(self.service.jpeg("frozen"))

    def test_live_failure_never_falls_back_to_demo(self):
        with patch.object(self.service, "_run_live", side_effect=RuntimeError("Device already owned")), \
                patch.object(self.service, "_run_demo", side_effect=AssertionError("Unexpected fallback")):
            self.service.command("start", {"mode":"live"})
            self.service._thread.join(1)
            status = self.service.status()
            self.assertFalse(status["running"])
            self.assertEqual(status["mode"], "live")
            self.assertIn("Device already owned", status["message"])
            self.assertIsNone(self.service.jpeg())

    def test_repeated_start_does_not_create_second_stream(self):
        self.service.command("start", {"mode":"demo"})
        with self.assertRaisesRegex(ValueError, "已运行"):
            self.service.command("start", {"mode":"demo"})

    def sdk_double(self):
        sdk = SimpleNamespace(
            Context=MagicMock(), Pipeline=MagicMock(), Config=MagicMock(),
            AlignFilter=MagicMock(), PointCloudFilter=MagicMock(),
            OBLogLevel=SimpleNamespace(ERROR=1),
            OBSensorType=SimpleNamespace(COLOR_SENSOR=1, DEPTH_SENSOR=2),
            OBStreamType=SimpleNamespace(COLOR_STREAM=1),
            OBFormat=SimpleNamespace(RGB=1, POINT=2),
            OBFrameAggregateOutputMode=SimpleNamespace(FULL_FRAME_REQUIRE=1),
            OBCoordinateSystemType=SimpleNamespace(RIGHT_HAND=1))
        devices = sdk.Context.return_value.query_devices.return_value
        devices.get_count.return_value = 1
        devices.get_device_serial_number_by_index.return_value = "TEST-HARDWARE"
        devices.get_device_name_by_index.return_value = "Orbbec Gemini 2"
        sdk.AlignFilter.return_value.process.return_value = None
        return sdk

    def raw_frames(self, index, color_us, depth_us):
        color = MagicMock()
        color.get_index.return_value = index
        color.get_timestamp_us.return_value = color_us
        depth = MagicMock()
        depth.get_index.return_value = index
        depth.get_timestamp_us.return_value = depth_us
        frames = MagicMock()
        frames.get_color_frame.return_value = color
        frames.get_depth_frame.return_value = depth
        return frames

    def test_sdk_stream_failure_stops_pipeline_without_fallback(self):
        sdk = self.sdk_double()
        pipeline = sdk.Pipeline.return_value
        pipeline.wait_for_frames.side_effect = RuntimeError("Injected frame failure")
        with patch.dict(sys.modules, {"pyorbbecsdk": sdk}):
            with self.assertRaisesRegex(RuntimeError, "Injected frame failure"):
                self.service._run_live(None, 1, threading.Event())
        pipeline.start.assert_called_once()
        pipeline.stop.assert_called_once()

    def test_sdk_model_names_accept_exact_gemini2(self):
        for model in ("Orbbec Gemini2", "Orbbec Gemini 2", "Gemini2", "Gemini 2", "  ORBBEC Gemini2  "):
            for serial in (None, "TEST-HARDWARE"):
                with self.subTest(model=model, serial=serial):
                    sdk = self.sdk_double()
                    devices = sdk.Context.return_value.query_devices.return_value
                    devices.get_device_name_by_index.return_value = model
                    pipeline = sdk.Pipeline.return_value
                    pipeline.wait_for_frames.side_effect = RuntimeError("End accepted model fixture")
                    with patch.dict(sys.modules, {"pyorbbecsdk": sdk}):
                        with self.assertRaisesRegex(RuntimeError, "End accepted model fixture"):
                            self.service._run_live(serial, 1, threading.Event())
                    devices.get_device_by_serial_number.assert_called_once_with("TEST-HARDWARE")
                    pipeline.stop.assert_called_once()

    def test_sdk_other_gemini_models_never_open(self):
        for model in ("Orbbec Gemini 2L", "Orbbec Gemini2L", "Orbbec Gemini 2XL",
                      "Orbbec Gemini2XL", "Orbbec Gemini 3", "Gemini 20", "Gemini 2 Pro"):
            for serial in (None, "TEST-HARDWARE"):
                with self.subTest(model=model, serial=serial):
                    sdk = self.sdk_double()
                    devices = sdk.Context.return_value.query_devices.return_value
                    devices.get_device_name_by_index.return_value = model
                    sdk.Pipeline.return_value.wait_for_frames.side_effect = RuntimeError("Unexpected stream started")
                    with patch.dict(sys.modules, {"pyorbbecsdk": sdk}):
                        with self.assertRaises(RuntimeError):
                            self.service._run_live(serial, 1, threading.Event())
                    devices.get_device_by_serial_number.assert_not_called()
                    sdk.Pipeline.assert_not_called()

    def test_backward_sensor_timestamps_stop_and_release_pipeline(self):
        sdk = self.sdk_double()
        pipeline = sdk.Pipeline.return_value
        pipeline.wait_for_frames.side_effect = [self.raw_frames(1, 50000, 50000),
                                                self.raw_frames(2, 40000, 40000)]
        with patch.dict(sys.modules, {"pyorbbecsdk": sdk}):
            with self.assertRaisesRegex(RuntimeError, "时间戳"):
                self.service._run_live(None, 1, threading.Event())
        pipeline.stop.assert_called_once()

    def test_duplicate_and_unsynchronized_frames_are_not_published(self):
        sdk = self.sdk_double()
        pipeline = sdk.Pipeline.return_value
        pipeline.wait_for_frames.side_effect = [
            self.raw_frames(1, 50000, 50000), self.raw_frames(1, 50000, 50000),
            self.raw_frames(2, 60000, 100000), RuntimeError("Finished fixture")]
        with patch.dict(sys.modules, {"pyorbbecsdk": sdk}):
            with self.assertRaisesRegex(RuntimeError, "Finished fixture"):
                self.service._run_live(None, 1, threading.Event())
        self.assertEqual(sdk.AlignFilter.return_value.process.call_count, 1)
        self.assertIsNone(self.service._latest)
        pipeline.stop.assert_called_once()


if __name__ == "__main__":
    unittest.main()
