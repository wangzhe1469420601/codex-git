import unittest
import cv2
import numpy as np

from handeye.geometry import base_ee_tcp_coordinates, transform_direction


class FrameTransformTests(unittest.TestCase):
    def test_general_rotated_tcp_roundtrips_points_and_vectors(self):
        a, y = np.eye(4), np.eye(4)
        a[:3,:3] = cv2.Rodrigues(np.array([.3,-.4,.8]))[0]
        y[:3,:3] = cv2.Rodrigues(np.array([-.5,.2,.6]))[0]
        a[:3,3], y[:3,3] = [.2,-.3,.4], [.1,.03,-.02]
        for kind in ('point','direction'):
            r = base_ee_tcp_coordinates(a,y,**{kind+'_base':[.3,-.4,.2]})
            for frame in ('ee','tcp'):
                self.assertLess(r['roundtrip_error_'+frame], 1e-14)
        expected = a[:3,:3] @ [.3,-.4,.2]
        np.testing.assert_allclose(transform_direction(a,[.3,-.4,.2]),expected,atol=1e-14)
        np.testing.assert_array_equal(transform_direction(a,[0,0,0]),np.zeros(3))

    def test_reject_invalid_or_ambiguous_input(self):
        for arguments in ({}, {'point_base':[1,2,3],'direction_base':[0,0,1]},
                          {'point_base':[1,2]}, {'direction_base':[0,float('nan'),0]}):
            with self.assertRaises(ValueError):
                base_ee_tcp_coordinates(np.eye(4),np.eye(4),**arguments)
        for bad in (np.diag([-1,1,1,1]),np.diag([2,1,1,1]),np.zeros((3,3))):
            with self.assertRaises(ValueError):
                base_ee_tcp_coordinates(bad,np.eye(4),point_base=[0,0,0])
