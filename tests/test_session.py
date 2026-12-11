import copy
import tempfile
from pathlib import Path
import unittest
import numpy as np
import cv2

from handeye.session import angle_invariants,analyze


class SessionTests(unittest.TestCase):
    def test_rotation_invariant_under_unknown_fixed_mount(self):
        X=np.eye(4);X[:3,:3]=cv2.Rodrigues(np.array([.3,-.2,.1]))[0]
        Y=np.eye(4);Y[:3,:3]=cv2.Rodrigues(np.array([-.4,.1,.2]))[0]
        rows=[]
        for i,angle in enumerate((0,.1,.2)):
            A=np.eye(4);A[:3,:3]=cv2.Rodrigues(np.array([angle,angle/2,0]))[0]
            B=np.linalg.inv(X)@A@Y
            rows.append({'sample_id':str(i),'T_base_ee':A.tolist(),'T_cam_target':B.tolist()})
        r=angle_invariants(rows)
        self.assertLess(r['max_difference_deg'],1e-8)
        bad=copy.deepcopy(rows);bad[-1]['T_cam_target']=np.eye(4).tolist()
        self.assertGreater(angle_invariants(bad)['max_difference_deg'],1)
    def test_empty_session_never_emits_fake_calibration(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)/'raw';root.mkdir();out=Path(d)/'report'
            r=analyze(root,out)
            self.assertEqual(r['status'],'insufficient_data')
            self.assertIsNone(r['T_base_cam'])
            self.assertFalse((out/'calibration.candidate.json').exists())


if __name__=='__main__':unittest.main()
