import unittest

import numpy as np

from handeye.api import target_coordinates
from handeye.robot_kinematics import frame_contract


class APITests(unittest.TestCase):
    def setUp(self):
        self.X = np.eye(4)
        self.X[:3,3] = [0.1,0.2,0.3]
        self.A = np.eye(4)
        self.A[:3,3] = [0.05,0.1,0.2]
        self.calibration = {"T_base_cam":self.X.tolist(), "camera":{"intrinsics":{"fx":600,"fy":600,"cx":320,"cy":240},"distortion":{}},
                            "depth_scale_m_per_raw_unit":0.001,"resolution":[640,480],"T_ee_tcp":None}
        self.calibration.update(frame_contract())
        self.pose = {**frame_contract(), 'T_base_ee':self.A.tolist(), 'fk_verified':False}

    def test_raw_pixel_converts_to_base_and_current_ee(self):
        result = target_coordinates(self.calibration, self.pose, pixel=[380,300], depth=500, depth_unit="raw")
        np.testing.assert_allclose(result["point_base"], [0.15,0.25,0.8])
        np.testing.assert_allclose(result["point_ee"], [0.1,0.15,0.6])
        self.assertIsNone(result["pose_base"])
        np.testing.assert_allclose(result["point_tcp"], np.array([0.1,0.15,0.6])-np.array(self.pose['T_ee_tcp'])[:3,3])
        self.assertFalse(result["physical_accuracy_verified"])

    def test_pending_calibration_is_not_identity(self):
        with self.assertRaisesRegex(ValueError,"pending"):
            target_coordinates({"T_base_cam":None},self.pose,point_cam=[0,0,1])

    def test_invalid_pixel_depth_and_ambiguous_input(self):
        for kwargs in ({"pixel":[640,10],"depth":1}, {"pixel":[0,0],"depth":65535,"depth_unit":"raw"},
                       {"pixel":[0,0],"depth":0}, {"point_cam":[0,0,1],"pose_cam":np.eye(4)}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                target_coordinates(self.calibration,self.pose,**kwargs)


if __name__ == "__main__":
    unittest.main()
