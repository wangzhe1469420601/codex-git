import copy
import json
from pathlib import Path
import unittest

from handeye.acquisition import validate_move,stable_feedback,validate_state,transient_begin_reply

ROOT=Path(__file__).resolve().parents[1]
SCOPE=json.loads((ROOT/'config/acquisition-scope-20261212.json').read_text())
STATE=json.loads((ROOT/'evidence/20261212-robot-preflight.json').read_text())['frames'][-1]


class AcquisitionTests(unittest.TestCase):
    def test_only_known_unverified_begin_transient_allows_fresh_read(self):
        raw={'ok':True,'status':{'firmware':'2.0.0-rc.9-dev.12','state':'stopping','fault_active':False,
                               'stop_evidence':{'active':True,'verified':False,'stable_frames':0}}}
        err=ValueError('Stop residual disagrees with captured reference')
        self.assertTrue(transient_begin_reply('begin',err,raw))
        self.assertFalse(transient_begin_reply('move_axis',err,raw))
        self.assertFalse(transient_begin_reply('begin',ValueError('bad protocol'),raw))
        raw['status']['stop_evidence']['verified']=True
        self.assertFalse(transient_begin_reply('begin',err,raw))
    def test_single_joint_bounded_target(self):
        expected,affected=validate_move(STATE,SCOPE,'base',STATE['positions'][0]+30)
        self.assertEqual(affected,[0]);self.assertEqual(expected[1:],STATE['positions'][1:])
    def test_target_outside_step_or_range_rejected(self):
        for target in (STATE['positions'][0]+35,4000):
            with self.assertRaises(ValueError):validate_move(STATE,SCOPE,'base',target)
    def test_shoulder_follower_displacement_also_checked(self):
        s=copy.deepcopy(STATE);s['positions'][2]-=20
        with self.assertRaises(ValueError):validate_move(s,SCOPE,'shoulder',s['positions'][1]-34)
    def test_gripper_axis_never_allowed(self):
        with self.assertRaises(ValueError):validate_move(STATE,SCOPE,'gripper',2510)
    def test_fault_and_invalid_sample_rejected(self):
        for key in ('fault','sample','power'):
            s=copy.deepcopy(STATE)
            if key=='fault':s['fault_active']=True
            if key=='sample':s['samples'][3]['valid']=False
            if key=='power':s['powered']=False
            with self.assertRaises(ValueError):validate_state(s,SCOPE)
    def rows(self):
        rows=[]
        for i in range(4):
            s=copy.deepcopy(STATE)
            for x in s['samples']:x['at_ms']+=100*i
            rows.append({'state':s,'request_start_ns':i*1_000_000_000,'request_end_ns':i*1_000_000_000+500_000_000})
        return rows
    def test_stationary_fresh_window(self):
        self.assertEqual(stable_feedback(self.rows(),SCOPE),STATE['positions'])
    def test_drift_repeated_feedback_and_writes_rejected(self):
        for kind in ('drift','repeat','write','lease'):
            rows=self.rows()
            if kind=='drift':rows[-1]['state']['positions'][0]+=3
            if kind=='repeat':rows[-1]['state']['samples']=copy.deepcopy(rows[-2]['state']['samples'])
            if kind=='write':rows[-1]['state']['target_writes']+=1
            if kind=='lease':rows[-1]['state']['lease']=True
            with self.subTest(kind=kind),self.assertRaises(ValueError):stable_feedback(rows,SCOPE)


if __name__=='__main__':unittest.main()
