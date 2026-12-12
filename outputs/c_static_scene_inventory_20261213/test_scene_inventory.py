import unittest
import numpy as np
from scene_inventory import probe, summarize


class SavedDepth(unittest.TestCase):
    def test_optical_axis_z_and_xy(self):
        K=np.array([[100.,0,10],[0,100,10],[0,0,1]])
        depth=np.full((50,50),500,np.uint16)
        result=probe(depth,[20,20],K,None,.001)
        np.testing.assert_allclose(result["xyz_m"],[.05,.05,.5])
        self.assertEqual(result["valid_fraction"],1)

    def test_holes_do_not_become_zero_coordinates(self):
        depth=np.zeros((50,50),np.uint16)
        result=probe(depth,[20,20],np.eye(3),None,.001)
        self.assertIsNone(result["xyz_m"])
        stats=summarize([result,result])
        self.assertEqual(stats["supported_frames"],0)
        self.assertIsNone(stats["xyz_m_median"])
        self.assertIsNone(probe(depth,[0,0],np.eye(3),None,.001)["xyz_m"])


if __name__=="__main__":
    unittest.main()
