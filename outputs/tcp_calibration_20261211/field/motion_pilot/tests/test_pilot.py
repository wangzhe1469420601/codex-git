import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest

from pilot.__main__ import plan_result
from pilot.evidence import CHECKS, evidence_record
from pilot.planning import ROOT, build_plan, client_modules, file_hash, healthy, identity
from pilot.runner import reserve_action, run_action
from pilot.sampling import verify_window
from pilot.transport import BoundedTransport
from support import FakeBoard, plan, readiness, sample, service_for, status


class PlanTests(unittest.TestCase):
    def test_fault_is_gap_plan_without_origin_or_actions(self):
        s = status(); s.update(fault_active=True, state='fault', reason='stalled', fault_event_id=2)
        result = plan_result(dict(state=s), [], 'pilot')
        self.assertEqual(result['status'], 'blocked')
        self.assertIsNone(result['origin_ticks'])
        self.assertEqual(result['actions'], [])
        self.assertEqual(plan_result(dict(status=s), [], 'pilot'), result)

    def test_stale_and_fault_snapshots_rejected(self):
        now=time.time_ns()
        for state_value, stamp in [(status(), now-6_000_000_000), ({**status(),'fault_active':True},now),
                                   ({**status(),'lease':True},now)]:
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                build_plan(dict(state=state_value, recorded_at_unix_ns=stamp, source='test'),
                           [dict(axis='base', target_ticks=2050)], batch_id='test', now_ns=now)

    def test_limits_count_T_and_cumulative(self):
        bad = [[dict(axis='base',target_ticks=x) for x in (2062,2084)],
               [dict(axis='base',target_ticks=x) for x in (2050,2040,2050,2040,2050)],
               [dict(axis='gripper',target_ticks=2515)],
               [dict(axis='base',target_ticks=2063)],
               [dict(axis='shoulder',target_ticks=2018)]]  # Slave delta is +29, although master is -22.
        for actions in bad:
            with self.subTest(actions=actions), self.assertRaises(ValueError): plan(actions)

    def test_four_explicit_reverse_actions_use_one_origin(self):
        p=plan([dict(axis='base', target_ticks=x) for x in (2062,2040,2018,2040)])
        self.assertEqual(len(p['actions']),4)
        self.assertEqual(p['origin_ticks'][0],2040)

    def test_identity_home_capability_fault_gates(self):
        expected=identity(status())
        for key,value in [('firmware','2.0.0-rc.9-dev.13'),('home_hash','0'*64),
                          ('capabilities',[]),('fault_active',True),('feedback_age_ms',251)]:
            s=status(); s[key]=value
            with self.subTest(key=key), self.assertRaises((ValueError,RuntimeError)):
                healthy(s, expected=expected)

    def test_default_cli_has_zero_device_imports_or_open(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            fault=Path(tmp)/'fault.json'
            fault.write_text(json.dumps(dict(state=dict(state='fault',fault_active=True,reason='stalled'))))
            code = """
import importlib.abc, sys
class NoDevices(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'pilot.device' or fullname.split('.')[0] in {'serial','pyorbbecsdk','handeye'}:
            raise AssertionError('Device import during plan: '+fullname)
sys.meta_path.insert(0,NoDevices())
from pilot.__main__ import main
raise SystemExit(main(['--snapshot',sys.argv[1]]))
"""
            result=subprocess.run([sys.executable,'-B','-c',code,str(fault)],cwd=ROOT,capture_output=True,text=True)
            self.assertEqual(result.returncode,2,result.stderr)
            self.assertEqual(json.loads(result.stdout)['status'],'blocked')


class RuntimeTests(unittest.TestCase):
    def run_case(self, p=None, board=None, cancelled=None, sampler=sample, supervisor=lambda: None):
        p=p or plan()
        service,board,cancelled=service_for(p,board,cancelled,supervisor)
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            result=run_action(service,p,0,Path(tmp),p['origin_ticks'],readiness=readiness,
                              supervisor=supervisor,cancelled=cancelled,sampler=sampler)
        return result,board,service

    def test_single_begin_single_12_1_target_stop_then_sample(self):
        observed=[]
        def sampling(s,p,o,c):
            observed.append([op for op,_ in s.transport.inner.ops])
            return sample(s,p,o,c)
        r,b,s=self.run_case(sampler=sampling)
        self.assertTrue(r['ok'],r)
        self.assertEqual([op for op,_ in b.ops].count('begin'),1)
        moves=[fields for op,fields in b.ops if op=='move_axis']
        self.assertEqual(moves,[dict(axis='base',target=2050,speed=12,acceleration=1)])
        self.assertNotIn('begin',observed[0])
        self.assertIn('end',observed[1])
        self.assertEqual(r['actual_delta_ticks'],[10,0,0,0,0,0])
        self.assertFalse(r['fk_verified'])

    def test_pre_cancel_does_not_open_or_begin(self):
        cancel=threading.Event(); cancel.set()
        r,b,_=self.run_case(cancelled=cancel)
        self.assertFalse(r['ok']); self.assertEqual(b.ops,[])

    def test_cancel_during_begin_wins_before_target(self):
        cancel=threading.Event(); b=FakeBoard()
        def hook(op,fields):
            if op=='begin': cancel.set()
        b.on_request=hook
        r,b,_=self.run_case(board=b,cancelled=cancel)
        self.assertFalse(r['ok'])
        self.assertEqual([op for op,_ in b.ops].count('begin'),1)
        self.assertNotIn('move_axis',[op for op,_ in b.ops])
        self.assertEqual([op for op,_ in b.ops].count('end'),1)

    def test_cancel_races_preflight_no_target_after_stop_signal(self):
        p=plan(); s,b,cancel=service_for(p)
        s.open(); s.begin(workspace_clear=True,physical_stop_ready=True)
        entered=threading.Event(); proceed=threading.Event(); outcomes=[]
        def hook(op,fields):
            if op=='heartbeat' and not entered.is_set():
                entered.set(); proceed.wait(timeout=2)
        b.on_request=hook
        def move():
            try: outcomes.append(s.move_axis('base',2050,speed_ticks_s=12,acceleration_raw=1,maximum_displacement_ticks=22))
            except BaseException as exc: outcomes.append(exc)
        motion=threading.Thread(target=move); motion.start()
        self.assertTrue(entered.wait(timeout=2))
        cancel.set()
        stop=threading.Thread(target=s.end); stop.start()
        self.assertTrue(s._interrupt.wait(timeout=2))
        proceed.set(); motion.join(timeout=3); stop.join(timeout=3)
        self.assertFalse(motion.is_alive()); self.assertFalse(stop.is_alive())
        self.assertNotIn('move_axis',[op for op,_ in b.ops])
        s.close()

    def test_target_error_still_ends_once_and_closes(self):
        b=FakeBoard(); b.fail_target=True
        r,b,_=self.run_case(board=b)
        self.assertFalse(r['ok']); self.assertTrue(r['port_closed'])
        self.assertEqual([op for op,_ in b.ops].count('end'),1)
        self.assertEqual([op for op,_ in b.ops].count('move_axis'),1)

    def test_cleanup_error_is_reported_and_not_retried(self):
        b=FakeBoard(); b.fail_target=True; b.fail_end=True
        r,b,_=self.run_case(board=b)
        self.assertFalse(r['ok']); self.assertTrue(r['cleanup_errors'])
        self.assertEqual([op for op,_ in b.ops].count('end'),1)

    def test_fault_and_changed_start_do_not_begin(self):
        for fault in (True,False):
            b=FakeBoard()
            if fault: b.s.update(fault_active=True,state='fault')
            else: b.s['positions'][0]+=3
            r,b,_=self.run_case(board=b)
            self.assertFalse(r['ok']); self.assertNotIn('begin',[op for op,_ in b.ops])

    def test_forbidden_operations_and_wrong_speed_never_forward(self):
        p=plan(); b=FakeBoard(); t=BoundedTransport(b,p,p['actions'][0],threading.Event(),supervisor=lambda:None)
        t.request('hello'); t.request('begin')
        for op,fields in [('recover',{}),('home',{}),('move_axis_feedback',{}),
                          ('move_axis',dict(axis='base',target=2050,speed=40,acceleration=2))]:
            with self.assertRaises(ValueError): t.request(op,**fields)
        self.assertEqual([op for op,_ in b.ops],['hello','begin'])

    def test_deadline_blocks_next_heartbeat_but_not_end(self):
        p=plan(); b=FakeBoard(); now=[0]
        t=BoundedTransport(b,p,p['actions'][0],threading.Event(),supervisor=lambda:None,clock=lambda:now[0])
        t.request('hello'); t.request('begin')
        t.request('move_axis',axis='base',target=2050,speed=12,acceleration=1)
        now[0]=8.5
        with self.assertRaises(ValueError): t.request('heartbeat')
        t.request('end')
        self.assertEqual(b.ops[-1][0],'end')

    def test_scope_violation_after_target_does_not_block_cleanup(self):
        p=plan(); b=FakeBoard(); s,_,cancel=service_for(p,b)
        s.open(); s.begin(workspace_clear=True,physical_stop_ready=True)
        s.move_axis('base',2050,speed_ticks_s=12,acceleration_raw=1,maximum_displacement_ticks=22)
        b.s['positions'][0]=2063
        with self.assertRaises(ValueError): s.status()
        self.assertEqual(s.end()['status'],'stopped')
        s.close()
        self.assertEqual([op for op,_ in b.ops].count('end'),1)

    def test_lost_board_supervision_blocks_target_but_not_end(self):
        p=plan(); b=FakeBoard(); live=[True]
        def supervise():
            if not live[0]: raise ValueError('Board lost')
        s,_,cancel=service_for(p,b,supervisor=supervise)
        s.open(); s.begin(workspace_clear=True,physical_stop_ready=True)
        live[0]=False
        with self.assertRaises(ValueError):
            s.move_axis('base',2050,speed_ticks_s=12,acceleration_raw=1,maximum_displacement_ticks=22)
        s.end(); s.close()
        self.assertNotIn('move_axis',[op for op,_ in b.ops])

    def test_attempt_ledger_cannot_retry_or_rebase(self):
        p=plan()
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            reserve_action(p,0,runs_root=tmp)
            with self.assertRaises(FileExistsError): reserve_action(p,0,runs_root=tmp)
            changed=plan([dict(axis='base',target_ticks=2055)])
            with self.assertRaises(ValueError): reserve_action(changed,0,runs_root=tmp)

    def test_same_batch_readiness_reusable_without_action_approval(self):
        p=plan()
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as tmp:
            source=Path(tmp)/'operator.txt'; source.write_text('Synthetic unit-test evidence only')
            now=time.time_ns()
            record=dict(batch_id=p['batch_id'],plan_sha256=p['plan_sha256'],observer='unit test',
                        synthetic=True, observed_at_unix_ns=now, valid_until_unix_ns=now+1_000_000_000,
                        checks={name:dict(confirmed=True,detail='test',source_file=str(source.resolve()),
                                        source_sha256=file_hash(source),source_locator='line 1') for name in CHECKS})
            path=Path(tmp)/'readiness.json'; path.write_text(json.dumps(record))
            self.assertEqual(evidence_record(path,p,real=False),evidence_record(path,p,real=False))
            with self.assertRaises(ValueError): evidence_record(path,p)
            record['checks']['workspace_clear']['confirmed']=False
            path.write_text(json.dumps(record))
            with self.assertRaises(ValueError): evidence_record(path,p,real=False)


class AckTests(unittest.TestCase):
    def test_exact_begin_exception_gets_one_status_no_repeat_begin(self):
        p=plan(); protocol,_=client_modules()
        class AckBoard(FakeBoard):
            def __init__(self, message):
                super().__init__(); self.message=message
                self._serial=type('Recorder',(),{'received':bytearray()})()
            def request(self,op,**fields):
                value=super().request(op,**fields)
                if op=='begin':
                    raw=dict(ok=True,status=dict(firmware='2.0.0-rc.9-dev.12',state='stopping',fault_active=False,
                                                 stop_evidence=dict(active=True,verified=False,stable_frames=0)))
                    self._serial.received.extend(json.dumps(raw).encode()+b'\n')
                    raise protocol.ProtocolError(self.message)
                return value
        for message,expected in [('Stop residual disagrees with captured reference',['hello','begin','status']),
                                 ('Unrelated parser error',['hello','begin'])]:
            b=AckBoard(message); t=BoundedTransport(b,p,p['actions'][0],threading.Event(),supervisor=lambda:None)
            t.request('hello')
            if message.startswith('Unrelated'):
                with self.assertRaises(protocol.ProtocolError): t.request('begin')
            else: t.request('begin')
            self.assertEqual([op for op,_ in b.ops],expected)
            with self.assertRaises(ValueError): t.request('begin')


class WindowTests(unittest.TestCase):
    def fixture(self):
        p=plan(); rows=[]
        for i in range(12):
            s=status()
            for item in s['samples']: item['at_ms']=i*100
            rows.append(dict(request_start_ns=i*100_000_000,request_end_ns=i*100_000_000+1,state=s))
        camera=dict(status='stream_verified',host_clock_id='test-clock',capture_id='test-capture',frame_count=1,
                    stream_started_monotonic_ns=650_000_000,buffer_flush_completed_monotonic_ns=700_000_000,
                    discarded_camera_timestamps_us=[10,10],
                    frames=[dict(host_received_monotonic_ns=900_000_000,camera_timestamps_us=[20,20])])
        return p,rows,camera

    def test_good_window_keeps_measured_ticks(self):
        p,rows,c=self.fixture(); ticks,window=verify_window(rows,c,p['scope'],host_clock_id='test-clock')
        self.assertEqual(ticks,p['origin_ticks'])

    def test_window_time_order_repeated_samples_drift_lease_and_early_camera(self):
        for problem in ['time_order','repeat','drift','lease','early','outside','clock','write']:
            p,rows,c=self.fixture()
            if problem=='time_order': rows[5]['request_start_ns']=rows[4]['request_end_ns']-1
            if problem=='repeat': rows[5]['state']['samples']=copy.deepcopy(rows[4]['state']['samples'])
            if problem=='drift': rows[5]['state']['positions'][0]+=3
            if problem=='lease': rows[5]['state']['lease']=True
            if problem=='early': c['stream_started_monotonic_ns']=200_000_000
            if problem=='outside': c['frames'][0]['host_received_monotonic_ns']=2_000_000_000
            if problem=='clock': c['host_clock_id']='other'
            if problem=='write': rows[5]['state']['target_writes']=1
            with self.subTest(problem=problem), self.assertRaises(ValueError):
                verify_window(rows,c,p['scope'],host_clock_id='test-clock')


if __name__=='__main__': unittest.main()
