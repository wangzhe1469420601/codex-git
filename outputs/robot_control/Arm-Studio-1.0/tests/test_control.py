"""Service-level concurrency and torque invariants using fake hardware only."""
from copy import deepcopy
import json
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest
from backend.control import ControlService
from backend.transport import FirmwareClient, DeviceError
from test_transport import FakeLink

ROOT = Path(__file__).resolve().parents[1]


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        (self.root/'profiles').mkdir()
        for name in ['robot.json','example-geometry.json']:
            shutil.copyfile(ROOT/'profiles'/name,self.root/'profiles'/name)
        self.service = ControlService(self.root)
        self.links = []
        def factory(port, profile):
            link = FakeLink()
            self.links.append(link)
            return FirmwareClient(link)
        self.service.client_factory = factory

    def tearDown(self):
        self.service.shutdown()
        self.temp.cleanup()

    def begin(self):
        return self.service.command('begin',dict(owner='codex',workspace_clear=True,stop_ready=True))['session_id']

    def hardware(self):
        self.service.command('mode',{'mode':'hardware'})

    def test_startup_and_status_never_open_hardware(self):
        for _ in range(30):
            self.service.status()
        self.hardware()
        self.service.status()
        self.assertEqual(self.links,[])
        self.assertIsNone(self.service.status()['torque_enabled'])

    def test_independent_diagnostic_closes_and_retains_result(self):
        self.hardware()
        report=self.service.command('diagnose',{})
        self.assertTrue(report['transport_closed'])
        self.assertTrue(self.links[0].closed)
        self.assertEqual([c['T'] for c in self.links[0].calls],[510,520])
        self.assertEqual(len(report['servos']),6)
        self.assertIsNone(self.service.status()['session_id'])
        self.assertEqual(self.service.status()['diagnostics'],report)
        for _ in range(20):
            self.service.status()
        self.assertEqual(len(self.links[0].calls),2)

    def test_diagnostic_failure_closes_and_shows_unknown(self):
        link=FakeLink()
        link.raise_on=520
        self.service.client_factory=lambda p,c:FirmwareClient(link)
        self.hardware()
        report=self.service.command('diagnose',{})
        self.assertTrue(link.closed)
        self.assertTrue(report['transport_closed'])
        self.assertIsNotNone(report['error'])
        self.assertTrue(all(m['connected'] is None for m in report['servos']))

    def test_begin_end_keep_all_torque_and_release_port(self):
        self.hardware()
        session=self.begin()
        self.assertTrue(self.service.status()['torque_verified'])
        result=self.service.command('end',{'session_id':session})
        self.assertTrue(result['end_verified'])
        self.assertTrue(result['torque_enabled'])
        self.assertFalse(result['connected'])
        self.assertTrue(self.links[0].closed)
        self.assertEqual([r['T'] for r in self.links[0].calls],[510,520,520])

    def test_end_lost_feedback_never_claims_verified(self):
        self.hardware()
        session=self.begin()
        self.links[0].raise_on=520
        result=self.service.command('end',{'session_id':session})
        self.assertFalse(result['end_verified'])
        self.assertFalse(result['torque_verified'])
        self.assertTrue(self.links[0].closed)
        self.assertTrue(all(r['T'] in (510,520) for r in self.links[0].calls))

    def test_fault_begin_does_not_clear_fault_or_write_hold(self):
        link=FakeLink()
        link.value['state']='fault'
        link.value['reason']='arrival_timeout_no_retry'
        self.service.client_factory=lambda p,c:FirmwareClient(link)
        self.hardware()
        with self.assertRaisesRegex(DeviceError,'not ready'):
            self.begin()
        self.assertTrue(link.closed)
        self.assertEqual([r['T'] for r in link.calls],[510,520])
        self.assertIsNone(self.service.status()['session_id'])

    def test_stop_during_begin_feedback_prevents_hold_write(self):
        link=FakeLink()
        link.value['state']='released'
        for motor in link.value['servos']:motor['torque_enabled_raw']=0
        fired=False
        def stop_at_feedback(request, reply):
            nonlocal fired
            if request['T']==520 and not fired:
                fired=True
                self.service.command('stop',{})
        link.rewrite=stop_at_feedback
        self.service.client_factory=lambda p,c:FirmwareClient(link)
        self.hardware()
        with self.assertRaises(DeviceError):
            self.service.command('begin',{'owner':'codex','workspace_clear':True,'stop_ready':True,'allow_hold':True})
        self.assertNotIn(521,[v['T'] for v in link.calls])
        self.assertTrue(link.closed)

    def test_diagnostic_and_mode_reject_active_session(self):
        session=self.begin()
        for action, data in [('diagnose',{}),('mode',{'mode':'hardware'})]:
            with self.assertRaises(ValueError):
                self.service.command(action,data)
        self.assertEqual(self.service.status()['session_id'],session)

    def test_wrong_end_session_does_not_cancel_owner(self):
        session=self.begin()
        with self.assertRaises(ValueError):
            self.service.command('end',{'session_id':'wrong'})
        self.assertFalse(self.service._cancel.is_set())
        self.assertEqual(self.service.status()['session_id'],session)

    def test_all_five_discrete_controls_change_only_named_axis(self):
        session=self.begin()
        for axis in ['base','shoulder','elbow','wrist','gripper']:
            before={a['key']:a['angle_deg'] for a in self.service.status()['axes']}
            self.service.command('jog',{'session_id':session,'axis':axis,'delta_deg':0.5,'speed_deg_s':45})
            after={a['key']:a['angle_deg'] for a in self.service.status()['axes']}
            self.assertGreater(after[axis],before[axis])
            for key in before:
                if key != axis:self.assertEqual(before[key],after[key])
        self.assertTrue(self.service.status()['torque_enabled'])

    def test_stop_during_move_is_immediate_and_state_settles(self):
        session=self.begin()
        errors=[]
        def work():
            try:self.service.command('jog',{'session_id':session,'axis':'base','delta_deg':5,'speed_deg_s':0.1})
            except Exception as exc:errors.append(exc)
        thread=threading.Thread(target=work)
        thread.start()
        deadline=time.monotonic()+2
        while not self.service.status()['busy'] and time.monotonic()<deadline:time.sleep(.005)
        started=time.monotonic()
        self.service.command('stop',{})
        self.assertLess(time.monotonic()-started,.1)
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertTrue(errors)
        self.assertFalse(self.service.status()['busy'])
        self.assertEqual(self.service.status()['state'],'ready')
        self.assertTrue(self.service.status()['torque_enabled'])

    def test_queued_job_cannot_revive_after_stop(self):
        from concurrent.futures import ThreadPoolExecutor
        self.hardware()
        session=self.begin()
        queued_epoch=self.service.capture_epoch()
        release=threading.Event()
        entered=threading.Event()
        def occupy_worker():
            entered.set()
            release.wait(2)
        with ThreadPoolExecutor(max_workers=1) as executor:
            blocker=executor.submit(occupy_worker)
            self.assertTrue(entered.wait(1))
            future=executor.submit(self.service.command,'jog',
                {'session_id':session,'axis':'base','delta_deg':.5,'speed_deg_s':5},
                queued_epoch)
            before=len(self.links[0].calls)
            self.service.command('stop',{})
            release.set()
            blocker.result(timeout=2)
            with self.assertRaisesRegex(ValueError,'cancelled'):
                future.result(timeout=2)
        self.assertEqual(len(self.links[0].calls),before)
        self.assertTrue(self.service._cancel.is_set())
        self.assertFalse(self.service.status()['busy'])

    def test_stale_execute_and_begin_jobs_are_invalidated(self):
        session=self.begin()
        current=self.service.status()
        x,y,z=current['position_mm']
        planned=self.service.command('plan',{'points_mm':[[x-10,y,z]],'pitch_deg':current['pitch_deg']})
        captured=self.service.capture_epoch()
        self.service.command('stop',{})
        with self.assertRaisesRegex(ValueError,'cancelled'):
            self.service.command('execute',{'session_id':session,'plan_id':planned['plan_id']},captured)
        self.assertEqual(self.service.status()['position_mm'],current['position_mm'])
        self.service.command('end',{'session_id':session})
        self.hardware()
        captured=self.service.capture_epoch()
        self.service.command('stop',{})
        with self.assertRaisesRegex(ValueError,'cancelled'):
            self.service.command('begin',{'owner':'codex','workspace_clear':True,'stop_ready':True},captured)
        self.assertEqual(self.links,[])

    def test_end_invalidates_old_submissions_but_new_jobs_can_start(self):
        session=self.begin()
        captured=self.service.capture_epoch()
        self.service.command('end',{'session_id':session})
        self.assertGreater(self.service.capture_epoch(),captured)
        with self.assertRaisesRegex(ValueError,'cancelled'):
            self.service.command('begin',{'owner':'manual'},captured)
        new_epoch=self.service.capture_epoch()
        self.service.command('begin',{'owner':'manual'},new_epoch)
        self.assertIsNotNone(self.service.status()['session_id'])

    def test_stop_after_epoch_check_remains_effective(self):
        self.hardware()
        session=self.begin()
        expected_epoch=self.service.capture_epoch()
        original_speed=self.service._speed
        def stop_in_prepare(payload):
            self.service.command('stop',{})
            return original_speed(payload)
        self.service._speed=stop_in_prepare
        before=len(self.links[0].calls)
        with self.assertRaisesRegex(DeviceError,'Cancelled'):
            self.service.command('jog',
                {'session_id':session,'axis':'base','delta_deg':.5,'speed_deg_s':5},expected_epoch)
        self.assertNotIn(522,[c['T'] for c in self.links[0].calls[before:]])
        self.assertTrue(self.service._cancel.is_set())

    def test_stop_during_preparation_is_not_cleared_by_jog(self):
        session=self.begin()
        original=self.service._speed
        def stop_then_speed(payload):
            self.service.command('stop',{})
            return original(payload)
        self.service._speed=stop_then_speed
        before=self.service.status()['axes'][0]['angle_deg']
        with self.assertRaises(ValueError):
            self.service.command('jog',{'session_id':session,'axis':'base','delta_deg':1,'speed_deg_s':45})
        self.assertEqual(self.service.status()['axes'][0]['angle_deg'],before)

    def test_xyz_plan_then_execute_and_gripper_unchanged(self):
        session=self.begin()
        status=self.service.status()
        x,y,z=status['position_mm']
        plan=self.service.command('plan',{'points_mm':[[x-10,y+5,z]],'pitch_deg':status['pitch_deg'],'speed_deg_s':45})
        gripper=status['axes'][4]['angle_deg']
        self.service.command('execute',{'session_id':session,'plan_id':plan['plan_id']})
        after=self.service.status()
        self.assertLess(sum((a-b)**2 for a,b in zip(after['position_mm'],[x-10,y+5,z]))**.5,1.5)
        self.assertEqual(after['axes'][4]['angle_deg'],gripper)
        self.assertFalse(after['execution']['running'])
        self.assertTrue(after['torque_enabled'])

    def test_plan_invalidated_by_jog(self):
        session=self.begin()
        s=self.service.status()
        plan=self.service.command('plan',{'points_mm':[s['position_mm']],'pitch_deg':s['pitch_deg']})
        self.service.command('jog',{'session_id':session,'axis':'base','delta_deg':.5,'speed_deg_s':45})
        with self.assertRaises(ValueError):
            self.service.command('execute',{'session_id':session,'plan_id':plan['plan_id']})

    def test_missing_tool_blocks_hardware_xyz_without_writes(self):
        self.hardware()
        session=self.begin()
        before=len(self.links[0].calls)
        with self.assertRaises(ValueError):
            self.service.command('plan',{'session_id':session,'points_mm':[[200,0,200]],'pitch_deg':90})
        self.assertEqual(before,len(self.links[0].calls))

    def test_profile_reload_recomputes_instead_of_trusting_flag(self):
        self.service.command('profile',{'profile':{'tool_a_mm':110,'tool_b_mm':5,'geometry_verified':True}})
        saved=self.root/'data/installed-geometry.json'
        document=json.loads(saved.read_text(encoding='utf-8'))
        document['geometry_verified']=True
        saved.write_text(json.dumps(document),encoding='utf-8')
        reopened=ControlService(self.root)
        self.assertEqual(reopened._profile['tool_a_mm'],110)
        self.assertFalse(reopened._geometry_verified)
        reopened.shutdown()

    def test_browser_verified_boolean_does_not_unlock_real_geometry(self):
        result=self.service.command('profile',{'profile':{'tool_a_mm':100,'tool_b_mm':0,'geometry_verified':True}})
        self.assertFalse(result['geometry_verified'])
        self.hardware()
        self.assertFalse(self.service.status()['xyz_available'])


if __name__=='__main__':
    unittest.main()
