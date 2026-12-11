import unittest
from unittest.mock import patch

import cv2
import numpy as np

from handeye.board import detect, make_board


class BoardTests(unittest.TestCase):
    def test_rendered_board_recovers_metric_pose(self):
        config = {"dictionary":"DICT_4X4_50", "squares_x":7, "squares_y":5,
                  "square_length_m":0.025, "marker_length_m":0.018}
        board = make_board(config)
        image = np.full((800, 1000), 255, dtype=np.uint8)
        image[150:650,150:850] = board.generateImage((700,500), marginSize=0, borderBits=1)
        result = detect(cv2.cvtColor(image, cv2.COLOR_GRAY2RGB), config,
                        {"fx":1200,"fy":1200,"cx":500,"cy":400}, {})
        T = np.array(result["T_cam_target"])
        self.assertGreaterEqual(result["corner_count"], 20)
        self.assertLess(result["reprojection_error_px"], 0.5)
        self.assertAlmostEqual(T[2,3], 0.3, delta=0.002)
        np.testing.assert_allclose(T[:2,3], [-0.0875,-0.0625], atol=0.002)

    def test_blank_image_is_rejected(self):
        config = {"dictionary":"DICT_4X4_50", "squares_x":7, "squares_y":5,
                  "square_length_m":0.025, "marker_length_m":0.018}
        with self.assertRaisesRegex(ValueError, "corners"):
            detect(np.zeros((720,1280,3), dtype=np.uint8), config,
                   {"fx":688,"fy":688,"cx":640,"cy":360}, {})

    def test_nonfinite_pnp_output_rejected(self):
        config = {"dictionary":"DICT_4X4_50", "squares_x":7, "squares_y":5,
                  "square_length_m":0.025, "marker_length_m":0.018}
        image = np.full((800,1000),255,dtype=np.uint8)
        image[150:650,150:850] = make_board(config).generateImage((700,500))
        with patch('handeye.board.cv2.solvePnP', return_value=(True,np.zeros((3,1)),np.full((3,1),np.nan))):
            with self.assertRaisesRegex(ValueError,'finite'):
                detect(cv2.cvtColor(image,cv2.COLOR_GRAY2RGB),config,
                       {"fx":1200,"fy":1200,"cx":500,"cy":400},{})


if __name__ == "__main__":
    unittest.main()
