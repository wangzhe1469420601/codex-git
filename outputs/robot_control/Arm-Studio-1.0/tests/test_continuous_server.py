"""HTTP contract tests on an ephemeral localhost port with offline simulation."""
import json
import contextlib
import io
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from app import Application, handler_for
from codex_bridge import redact_identifiers
import codex_bridge

ROOT = Path(__file__).resolve().parents[1]


class ContinuousHttpTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.app = Application(Path(self.temp.name), ROOT)
        self.app.control.client_factory = lambda *_: self.fail('Unexpected hardware access')
        self.session = self.app.control.command('begin', {'owner': 'manual'})['session_id']
        self.pending = []
        self.app.control._launch_continuous = lambda press: self.pending.append(press)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(self.app))
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': .01})
        self.thread.start()
        self.address = 'http://127.0.0.1:' + str(self.server.server_address[1])

    def tearDown(self):
        self.app.control.command('stop', {})
        while self.pending:
            self.app.control._run_continuous(self.pending.pop())
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)
        self.app.close()
        self.temp.cleanup()

    def post(self, action, press='http-test-press', **fields):
        payload = dict(action=action, session_id=self.session, press_id=press, **fields)
        req = Request(self.address + '/api/control', data=json.dumps(payload).encode(),
                      headers={'Content-Type': 'application/json', 'X-Arm-Token': self.app.token})
        with urlopen(req, timeout=2) as response:
            return json.load(response)['result']

    def test_start_renew_stop_are_immediate_and_do_not_enter_jobs(self):
        start = time.monotonic()
        result = self.post('jog_start', axis='base', direction=1, speed_deg_s=3.515625)
        self.assertLess(time.monotonic() - start, .5)
        self.assertTrue(result['accepted'])
        self.assertNotIn('job_id', result)
        self.assertEqual(self.app.jobs.snapshot(), [])
        self.assertTrue(self.post('jog_keepalive')['accepted'])
        self.assertTrue(self.post('jog_stop')['accepted'])
        self.assertFalse(self.post('jog_keepalive')['accepted'])
        self.assertFalse(self.app.camera.status()['running'])

    def test_release_http_arrival_before_start_rejects_delayed_start(self):
        self.post('jog_stop')
        with self.assertRaises(HTTPError):
            self.post('jog_start', axis='base', direction=1, speed_deg_s=3.515625)
        self.assertEqual(self.pending, [])

    def test_end_arrival_cancels_press_before_queued_cleanup(self):
        self.post('jog_start', axis='base', direction=1, speed_deg_s=3.515625)
        queued = []
        original = self.app.jobs.pool.submit
        self.app.jobs.pool.submit = lambda fn: queued.append(fn)
        try:
            result = self.post('end')
            self.assertIn('job_id', result)
            self.assertTrue(self.app.control.status()['continuous']['stopping'])
            before = self.app.control._angles
            self.app.control._run_continuous(self.pending.pop())
            queued.pop()()
            self.assertEqual(self.app.control._angles, before)
            self.assertFalse(self.app.control.status()['connected'])
        finally:
            self.app.jobs.pool.submit = original

    def test_global_stop_invalidates_pending_press(self):
        self.post('jog_start', axis='base', direction=1, speed_deg_s=3.515625)
        self.post('stop')
        self.app.control._run_continuous(self.pending.pop())
        self.assertEqual(self.app.control.status()['continuous']['reason'], 'global_stop')
        self.assertTrue(self.app.control.status()['torque_enabled'])

    def test_bridge_output_redacts_nested_identifiers(self):
        result = redact_identifiers({'control': {'session_id': 'secret-session'},
                                     'items': [{'press_id': 'secret-press', 'token': 'secret-token'}]})
        self.assertNotIn('secret-', json.dumps(result))
        self.assertEqual(result['control']['session_id'], '<redacted>')

    def wait_job(self,result):
        self.assertIn('job_id',result)
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            job=self.app.jobs.get(result['job_id'])
            if job['state']!='running':
                self.assertEqual(job['state'],'completed',job.get('error'))
                return job['result']
            time.sleep(.01)
        self.fail('Offline HTTP job did not finish')

    def test_manual_range_and_initial_save_use_serialized_http_jobs(self):
        result=self.wait_job(self.post('manual_range_enable',confirm_range=True))
        self.assertTrue(result['manual_range']['enabled'])
        saved=self.wait_job(self.post('initial_save',confirm_save=True,accept_actual=True))
        self.assertEqual(set(saved['initial_position']['angles']),{'base','shoulder','elbow','wrist','gripper'})
        self.assertEqual(saved['initial_position']['mode'],'simulation')
        disabled=self.wait_job(self.post('manual_range_disable'))
        self.assertFalse(disabled['manual_range']['enabled'])
        self.assertFalse(self.app.camera.status()['running'])

    def test_queued_save_and_enable_are_invalidated_by_stop(self):
        for action,fields in [('initial_save',dict(confirm_save=True,accept_actual=True)),
                              ('manual_range_enable',dict(confirm_range=True))]:
            queued=[]
            with patch.object(self.app.jobs.pool,'submit',side_effect=lambda fn:queued.append(fn)):
                result=self.post(action,**fields)
                self.post('stop')
                queued.pop()()
            self.assertEqual(self.app.jobs.get(result['job_id'])['state'],'failed')
            self.assertIsNone(self.app.control.status()['initial_position'])
            self.assertFalse(self.app.control.status()['manual_range']['enabled'])

    def test_bridge_begin_confirms_range_in_one_http_operation(self):
        self.app.control.command('end',dict(session_id=self.session))
        runtime=Path(self.temp.name)/'bridge-runtime-test.json'
        runtime.write_text(json.dumps(dict(running=True,url=self.address,token=self.app.token)),encoding='utf-8')
        arguments=['codex_bridge','--runtime',str(runtime),'begin','--confirm-range']
        output=io.StringIO()
        with patch('sys.argv',arguments),contextlib.redirect_stdout(output):
            codex_bridge.main()
        state=self.app.control.status()
        self.assertTrue(state['motion_ready'])
        self.assertTrue(state['manual_range']['enabled'])
        self.assertNotIn(state['session_id'],output.getvalue())
        self.session=state['session_id']

    def test_bridge_new_flags_are_explicit_and_output_is_sanitized(self):
        runtime=Path(self.temp.name)/'bridge-runtime-test.json'
        runtime.write_text(json.dumps(dict(running=True,url=self.address,token=self.app.token)),encoding='utf-8')
        # This endpoint is this test's isolated HTTP server, never an installed app.
        for action,flags in [('manual_range_enable',['--confirm-range','--workspace-clear','--stop-ready']),
                             ('initial_save',['--confirm-save','--accept-actual']),('manual_range_disable',[])]:
            output=io.StringIO()
            # A valid random token may start with '-', so bind it to the option.
            arguments=['codex_bridge','--runtime',str(runtime),action,'--session='+self.session]+flags
            with patch('sys.argv',arguments),contextlib.redirect_stdout(output):
                codex_bridge.main()
            parsed=json.loads(output.getvalue())
            self.assertEqual(parsed['session_id'],'<redacted>')
            self.assertNotIn(self.session,output.getvalue())
        self.assertIsNotNone(self.app.control.status()['initial_position'])


if __name__ == '__main__':
    unittest.main()
