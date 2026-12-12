import unittest
import numpy as np
from coordinates import point_chain


class Points(unittest.TestCase):
    def test_chain(self):
        T = np.array([[0,-1,0,1],[1,0,0,2],[0,0,1,3],[0,0,0,1]])
        K = np.array([[500.,0,640],[0,500,360],[0,0,1]])
        got = point_chain((740,360), .5, K, None, T, T[:3,:3], [.02,0,0])
        np.testing.assert_allclose(got, [[.1,0,.5],[1,2.1,3.5],[1,2.12,3.5]])

    def test_rejection(self):
        for z, T in [(0, np.eye(4)), (.3, None), (np.nan, np.eye(4))]:
            with self.assertRaises(ValueError):
                point_chain((0,0), z, np.eye(3), None, T, np.eye(3), np.zeros(3))

