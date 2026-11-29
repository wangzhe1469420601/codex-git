import json
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from http.server import ThreadingHTTPServer
from app import Application, handler_for
ROOT=Path(__file__).resolve().parents[1]

class HttpTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.root=Path(self.temp.name)
        shutil.copytree(ROOT/'profiles',self.root/'profiles')
        self.app=Application(self.root,ROOT)
        self.server=ThreadingHTTPServer(('127.0.0.1',0),handler_for(self.app))
        self.address='http://127.0.0.1:'+str(self.server.server_address[1])
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join();self.app.close();self.temp.cleanup()
    def request(self,path,payload=None,token=True,headers=None):
        h={'Content-Type':'application/json'}
        if token:h['X-Arm-Token']=self.app.token
        if headers:h.update(headers)
        data=json.dumps(payload).encode() if payload is not None else None
        req=Request(self.address+path,data=data,headers=h)
        with urlopen(req,timeout=3) as response:return json.load(response)
    def wait(self,result):
        key=result['result']['job_id']
        for _ in range(200):
            job=self.request('/api/jobs/'+key)['result']
            if job['state']!='running':return job
            time.sleep(.01)
        self.fail('Job did not finish')
    def test_status_does_not_open_hardware(self):
        value=self.request('/api/status')['result']
        self.assertFalse(value['control']['connected']);self.assertFalse(value['camera']['running'])
    def test_mutation_rejects_missing_token(self):
        for body in ({'action':'begin'}, {'action':'begin','padding':'x'*8000}, {'action':'stop'}):
            with self.assertRaises(HTTPError) as result:self.request('/api/control',body,token=False)
            self.assertEqual(result.exception.code,403)
            self.assertFalse(self.app.control.status()['connected'])
            self.assertFalse(self.app.control._cancel.is_set())
    def test_foreign_origin_and_host_rejected(self):
        for headers in ({'Origin':'https://example.org'},{'Host':'evil.example'},{'Sec-Fetch-Site':'cross-site'}):
            with self.assertRaises(HTTPError) as result:self.request('/api/bootstrap',headers=headers)
            self.assertEqual(result.exception.code,403)
    def test_diagnostics_async_and_release(self):
        job=self.wait(self.request('/api/control',{'action':'diagnose'}))
        self.assertEqual(job['state'],'completed')
        self.assertFalse(self.app.control.status()['connected'])
    def test_begin_continuous_end_preserves_torque(self):
        self.assertEqual(self.wait(self.request('/api/control',{'action':'begin','owner':'codex'}))['state'],'completed')
        sid=self.app.control.status()['session_id']
        payload=dict(session_id=sid,press_id='http-continuous',axis='base',direction=1,speed_deg_s=3.515625)
        result=self.request('/api/control',dict(action='jog_start',**payload))
        self.assertTrue(result['result']['accepted'])
        self.request('/api/control',dict(action='jog_stop',**payload))
        self.assertEqual(self.wait(self.request('/api/control',{'action':'end','session_id':sid}))['state'],'completed')
        state=self.app.control.status();self.assertFalse(state['connected']);self.assertTrue(state['torque_enabled'])
    def test_wrong_end_request_does_not_cancel_current_session(self):
        self.app.control.command('begin',{'owner':'codex'})
        self.assertFalse(self.app.control._cancel.is_set())
        job=self.wait(self.request('/api/control',{'action':'end','session_id':'wrong-session'}))
        self.assertEqual(job['state'],'failed')
        self.assertFalse(self.app.control._cancel.is_set())
        self.assertIsNotNone(self.app.control.status()['session_id'])
    def test_queued_motion_before_stop_cannot_start_later(self):
        self.app.control.command('begin',{'owner':'codex'})
        sid=self.app.control.status()['session_id']
        before=self.app.control.status()['axes'][0]['angle_deg']
        pending=[]
        original=self.app.jobs.pool.submit
        self.app.jobs.pool.submit=lambda fn:pending.append(fn)
        try:
            state=self.app.control.status()
            plan=self.app.control.command('plan',dict(points_mm=[state['position_mm']],pitch_deg=state['pitch_deg']))
            job=self.app.dispatch('control',dict(action='execute',session_id=sid,plan_id=plan['plan_id']))
            self.app.dispatch('control',{'action':'stop'})
            pending.pop()()
            result=self.app.jobs.get(job['job_id'])
            self.assertEqual(result['state'],'failed')
            self.assertIn('cancelled',result['error'])
            self.assertEqual(self.app.control.status()['axes'][0]['angle_deg'],before)
        finally:
            self.app.jobs.pool.submit=original
    def test_invalid_camera_observation_rejected(self):
        job=self.wait(self.request('/api/control',{'action':'plan','points_mm':[[1,2,3]],'camera_observation_id':'missing'}))
        self.assertEqual(job['state'],'failed')
    def test_path_traversal_not_served(self):
        with self.assertRaises(HTTPError) as result:self.request('/../app.py')
        self.assertEqual(result.exception.code,404)

if __name__=='__main__':unittest.main()
