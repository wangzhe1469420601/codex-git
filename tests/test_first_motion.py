import copy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from contextlib import redirect_stdout,redirect_stderr
from unittest.mock import patch

from handeye.first_motion import main,run_once,check_drive

ROOT=Path(__file__).resolve().parents[1]
PLAN=json.loads((ROOT/'config/first-base-check.plan.json').read_text(encoding='utf-8'))


class FakeService:
    def __init__(self, change=None, fail_move=False, fail_close=False, fail_begin=False, fail_end=False):
        self.state={'firmware':PLAN['firmware_expected'],'fault_active':False,'stationary':True,
                    'feedback_valid':True,'feedback_age_ms':1,'ids':PLAN['expected_ids'],
                    'positions':list(PLAN['expected_start_positions_ticks']),'lease':False}
        self.change=change;self.fail_move=fail_move;self.fail_close=fail_close
        self.fail_begin=fail_begin;self.fail_end=fail_end
        self._begin_attempted=False;self._end_attempted=False
        self.events=[];self._opened=False;self._stop_verified=False;self.calls=[]
    def open(self):
        self._opened=True;self.calls.append('open');return copy.deepcopy(self.state)
    def begin(self,**kwargs):
        self._begin_attempted=True
        self.calls.append('begin');self.state['lease']=True
        if self.fail_begin:raise TimeoutError('Injected begin reply failure')
        if self.change:self.state.update(self.change)
    def status(self):return copy.deepcopy(self.state)
    def move_axis(self,*args,**kwargs):
        self.calls.append(('move_axis',args,kwargs))
        if self.fail_move:raise TimeoutError('Injected motion failure')
        self.state['positions'][0]=2073
        return {'status':'reached'}
    def end(self):
        self._end_attempted=True
        self.calls.append('end');self.state['lease']=False;self._stop_verified=True
        if self.fail_end:
            self._stop_verified=False
            raise TimeoutError('Injected end reply failure')
        return {'status':'stopped','feedback':copy.deepcopy(self.state),
                'positions_ticks':list(self.state['positions']),'fault_active':False,'reason':''}
    def close(self):
        self.calls.append('close')
        try:
            if self._begin_attempted and not self._end_attempted:self.end()
        finally:self._opened=False
        if self.fail_close:raise RuntimeError('Injected stop verification failure')


class FirstMotionTests(unittest.TestCase):
    def test_actual_dev10_compensation_fields(self):
        status={'board_compensation':{'requested_targets':[2073]*6,'command_targets':[2073]*6,
                                     'applied_offsets':[0]*6,'requested_mask':1}}
        check_drive(status)
        status['board_compensation']['command_targets'][0]=2085
        with self.assertRaisesRegex(ValueError,'drive target'):check_drive(status)
    def test_default_plan_never_builds_hardware(self):
        with patch('handeye.first_motion.build_service') as factory,redirect_stdout(io.StringIO()):
            self.assertEqual(main(['--plan',str(ROOT/'config/first-base-check.plan.json')]),0)
        factory.assert_not_called()
    def test_missing_confirmation_never_builds_hardware(self):
        with patch('handeye.first_motion.build_service') as factory,redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):main(['--plan',str(ROOT/'config/first-base-check.plan.json'),'--execute'])
        factory.assert_not_called()
    def test_existing_output_never_builds_hardware(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'existing.json';output.write_text('keep')
            with patch('handeye.first_motion.build_service') as factory:
                with self.assertRaises(FileExistsError):
                    main(['--plan',str(ROOT/'config/first-base-check.plan.json'),'--execute','--confirm-motion',
                          '--workspace-clear','--physical-stop-ready','--board-secured','--output',str(output)])
            factory.assert_not_called();self.assertEqual(output.read_text(),'keep')
    def test_exactly_one_low_speed_move_then_end_close(self):
        service=FakeService();result=run_once(service,PLAN)
        self.assertTrue(result['ok']);self.assertTrue(result['stop_verified'])
        motion=[c for c in service.calls if isinstance(c,tuple)]
        self.assertEqual(motion,[('move_axis',('base',2073),{'speed_ticks_s':22,'acceleration_raw':1,'maximum_displacement_ticks':34})])
        self.assertEqual(service.calls.count('end'),1)
    def test_start_changes_after_begin_abort_without_move(self):
        positions=list(PLAN['expected_start_positions_ticks']);positions[0]+=1
        service=FakeService(change={'positions':positions});result=run_once(service,PLAN)
        self.assertFalse(result['ok']);self.assertEqual(result['motion_attempts'],0)
        self.assertEqual(service.calls.count('end'),1);self.assertFalse(service._opened)
    def test_active_fault_abort_before_begin(self):
        service=FakeService();service.state['fault_active']=True
        result=run_once(service,PLAN)
        self.assertFalse(result['ok']);self.assertNotIn('begin',service.calls)
    def test_motion_failure_closes_without_retry(self):
        service=FakeService(fail_move=True);result=run_once(service,PLAN)
        self.assertFalse(result['ok']);self.assertEqual(result['motion_attempts'],1)
        self.assertEqual(service.calls.count('end'),1);self.assertFalse(service._opened)
    def test_cleanup_failure_is_not_success(self):
        result=run_once(FakeService(fail_close=True),PLAN)
        self.assertFalse(result['ok']);self.assertIsNotNone(result['cleanup_error'])
    def test_begin_reply_failure_still_ends_once(self):
        service=FakeService(fail_begin=True);result=run_once(service,PLAN)
        self.assertFalse(result['ok']);self.assertEqual(result['motion_attempts'],0)
        self.assertEqual(service.calls.count('end'),1);self.assertFalse(service._opened)
    def test_end_reply_failure_is_not_retried(self):
        service=FakeService(fail_end=True);result=run_once(service,PLAN)
        self.assertFalse(result['ok']);self.assertEqual(service.calls.count('end'),1)
        self.assertFalse(service._opened);self.assertFalse(result['stop_verified'])
    def test_rejected_ack_preserved_and_redacted(self):
        service=FakeService(fail_move=True)
        service.transport=SimpleNamespace(rejected_ack={'command_targets':[2085], 'session_id':'test-only'})
        result=run_once(service,PLAN)
        self.assertEqual(result['rejected_ack'],{'command_targets':[2085]})


if __name__=='__main__':unittest.main()
