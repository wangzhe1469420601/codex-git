"""Actual Tk widget lifecycle with no device factory or serial access."""
import sys
from pathlib import Path
import tempfile
import unittest
import tkinter as tk
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app.gui import AngleWindow
from app.controller import AngleController
from app.model import default_config,save_config,HOME_TICKS

class GuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tk_root=tk.Tk();cls.tk_root.withdraw()
        cls.addClassCleanup(cls.tk_root.destroy)

    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        p=Path(self.directory.name)/'arm.json';save_config(p,default_config())
        self.calls=[]
        def forbidden(*args):self.calls.append(args);raise AssertionError('Hardware access forbidden')
        self.controller=AngleController(p,driver_factory=forbidden,log_directory=self.directory.name)
        root=tk.Toplevel(self.tk_root);root.withdraw()
        with patch('app.gui.tk.Tk',return_value=root):
            self.window=AngleWindow(p,controller=self.controller)
        self.addCleanup(self.finish)
    def finish(self):
        for timer in self.tk_root.tk.call('after','info'):self.tk_root.after_cancel(timer)
        try:self.window.root.destroy()
        except Exception:pass
        self.controller.shutdown()
    def test_default_mock_disconnected_and_motion_disabled(self):
        self.assertEqual(self.window.mode.get(),'Mock 仿真')
        self.assertIsNone(self.controller.driver)
        self.assertTrue(all(str(w['state'])=='disabled' for w in self.window.axis_buttons))
        self.assertFalse(self.calls)
    def test_unit_change_sends_nothing_and_preserves_targets(self):
        self.window.unit.set('角度 °');self.window.change_unit()
        self.assertTrue(all(abs(float(v.get()))<1e-6 for v in self.window.inputs.values()))
        self.window.unit.set('tick');self.window.change_unit()
        for axis,index in [('base',0),('shoulder',1),('elbow',3),('wrist',4),('gripper',5)]:
            self.assertEqual(int(self.window.inputs[axis].get()),HOME_TICKS[index])
        self.assertFalse(self.calls)
    def test_reset_rejected_in_dialog_has_no_effect(self):
        with patch('app.gui.messagebox.askyesno',return_value=False):self.window.reset()
        self.assertFalse(self.calls);self.assertIsNone(self.controller.driver)
    def test_close_disconnected_exits_without_port_access(self):
        self.window.root.after(20,lambda:self.controller.disconnect(close_window=True))
        self.window.root.wait_window();self.assertFalse(self.calls)

    def test_structured_error_details_reach_notice_and_visible_log(self):
        error={'code':'home_goal_register_mismatch','message':'servo 12 goal 2100 differs from 2048'}
        self.controller.emit('error','Operation failed.',error=error)
        self.window.poll()
        for detail in error.values():
            self.assertIn(detail,self.window.notice.get())
            self.assertIn(detail,self.window.log.get('1.0','end'))
        self.assertEqual(str(self.window.notice_label['foreground']),'#b92e2a')
        self.assertFalse(self.calls)

    def test_string_error_details_are_visible(self):
        self.controller.emit('error','Stop verification failed.',error='stop_timeout: no fresh feedback')
        self.window.poll()
        self.assertIn('stop_timeout: no fresh feedback',self.window.notice.get())
        self.assertIn('stop_timeout: no fresh feedback',self.window.log.get('1.0','end'))
        self.assertFalse(self.calls)

    def test_latched_failure_survives_stop_events_and_later_polls(self):
        self.controller._failure(RuntimeError('home_timeout: arrival not verified'),request_stop=False)
        self.controller.emit('info','Stop requested.')
        self.controller.emit('stopped','Stopped with torque holding.')
        self.window.poll()
        self.controller.emit('info','Unrelated update.')
        self.window.poll()
        self.assertIn('RuntimeError',self.window.notice.get())
        self.assertIn('home_timeout: arrival not verified',self.window.notice.get())
        self.assertEqual(str(self.window.notice_label['foreground']),'#b92e2a')
        self.assertTrue(all(str(w['state'])=='disabled' for w in self.window.axis_buttons+[self.window.reset_button]))
        log=self.window.log.get('1.0','end')
        for text in ('home_timeout: arrival not verified','Stop requested.','Stopped with torque holding.'):
            self.assertIn(text,log)
        self.assertFalse(self.calls)

    def test_disconnect_preserves_failure_and_new_session_clears_notice(self):
        self.controller._failure(RuntimeError('old_home_failure'),request_stop=False)
        self.controller.disconnect().result(timeout=2)
        self.window.poll()
        self.assertIn('已断开',self.window.notice.get())
        self.assertIn('old_home_failure',self.window.notice.get())
        self.assertEqual(str(self.window.connect_button['state']),'normal')
        # Mirror connect's state transition without invoking any driver factory.
        self.controller.failure=None;self.controller.phase='connecting'
        self.controller.emit('info','Connecting new session.')
        self.window.poll()
        self.assertEqual(self.window.notice.get(),'Connecting new session.')
        self.assertEqual(str(self.window.notice_label['foreground']),'#213f57')
        self.controller.phase='ready';self.controller.emit('connected','New session connected.')
        self.window.poll()
        self.assertEqual(self.window.notice.get(),'New session connected.')
        self.assertIn('old_home_failure',self.window.log.get('1.0','end'))
        self.assertFalse(self.calls)

    def test_health_failure_is_visible_in_same_poll(self):
        def health_failure():
            self.controller._failure(RuntimeError('stale_feedback'),request_stop=False)
            return None
        with patch.object(self.controller,'check_health',side_effect=health_failure):
            self.window.poll()
        self.assertIn('stale_feedback',self.window.notice.get())
        self.assertFalse(self.calls)

if __name__=='__main__':unittest.main()
