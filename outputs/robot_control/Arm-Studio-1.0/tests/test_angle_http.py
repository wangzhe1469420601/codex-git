"""Exercise new actions through the production asynchronous HTTP dispatcher."""
import test_server
import unittest
import threading
import time


class AngleHttpTests(unittest.TestCase):
    setUp=test_server.HttpTests.setUp
    tearDown=test_server.HttpTests.tearDown
    request=test_server.HttpTests.request
    wait=test_server.HttpTests.wait
    def begin_angle(self):
        self.app.control.client_factory=lambda *_:self.fail('Unexpected hardware access')
        job=self.wait(self.request('/api/control',{'action':'begin','owner':'manual'}))
        self.assertEqual(job['state'],'completed')
        return self.app.control.status()['session_id']

    def action(self,action,**payload):
        return self.wait(self.request('/api/control',dict(action=action,**payload)))

    def test_move_save_and_confirmed_reset_via_jobs(self):
        sid=self.begin_angle()
        original=self.app.control.status()['angle_control']['axes'][0]['actual_ticks']
        saved=self.action('safe_pose_save',session_id=sid,confirm_save=True)
        self.assertEqual(saved['state'],'completed')
        moved=self.action('angle_move',session_id=sid,targets={'base':original+3},unit='ticks',speed_ticks_s=100,acceleration_raw=5)
        self.assertEqual(moved['state'],'completed')
        rejected=self.action('safe_reset',session_id=sid)
        self.assertEqual(rejected['state'],'failed')
        reset=self.action('safe_reset',session_id=sid,expected_positions=saved['result']['angle_control']['safe_pose']['positions'],confirm_reset=True,workspace_clear=True,stop_ready=True,speed_ticks_s=40,acceleration_raw=3)
        self.assertEqual(reset['state'],'completed')
        self.assertEqual(self.app.control.status()['angle_control']['axes'][0]['actual_ticks'],original)

    def test_stop_bypasses_running_angle_job(self):
        sid=self.begin_angle()
        original=self.app.control.status()['angle_control']['axes'][0]['actual_ticks']
        job=self.request('/api/control',dict(action='angle_move',session_id=sid,targets={'base':original+400},unit='ticks',speed_ticks_s=40,acceleration_raw=3))
        deadline=time.monotonic()+2
        while self.app.control.status()['state']!='moving' and time.monotonic()<deadline:
            time.sleep(.005)
        began=time.monotonic()
        self.request('/api/control',{'action':'stop'})
        self.assertLess(time.monotonic()-began,.5)
        result=self.wait(job)
        self.assertEqual(result['state'],'failed')
        state=self.app.control.status()
        self.assertTrue(state['torque_enabled'])
        self.assertLess(state['angle_control']['axes'][0]['actual_ticks'],original+400)

    def test_stopped_queued_angle_target_never_starts(self):
        sid=self.begin_angle()
        before=self.app.control.status()['angle_control']['axes'][0]['actual_ticks']
        pending=[]
        original=self.app.jobs.pool.submit
        self.app.jobs.pool.submit=lambda fn:pending.append(fn)
        try:
            job=self.app.dispatch('control',dict(action='angle_move',session_id=sid,targets={'base':before+3},unit='ticks'))
            self.app.dispatch('control',{'action':'stop'})
            pending.pop()()
            self.assertEqual(self.app.jobs.get(job['job_id'])['state'],'failed')
            self.assertEqual(self.app.control.status()['angle_control']['axes'][0]['actual_ticks'],before)
        finally:
            self.app.jobs.pool.submit=original
