"""Withdrawn Tk widgets and fake tool API; no application or device is opened."""
from concurrent.futures import Future
import gc
from pathlib import Path
import sys
import tempfile
import tkinter as tk
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app.controller import AngleController
from app.gui import AngleWindow
from app.model import default_config,save_config


def resolved(value=None):
    future=Future();future.set_result(value);return future


class ToolGuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Dispose prior Tk callback cycles on this thread before creating Tcl.
        gc.collect()
        cls.tk_root=tk.Tk();cls.tk_root.withdraw()
        cls.addClassCleanup(cls.tk_root.destroy)

    def setUp(self):
        self.folder=tempfile.TemporaryDirectory();self.addCleanup(self.folder.cleanup)
        config=Path(self.folder.name)/'arm.json';save_config(config,default_config())
        self.factory=Mock(side_effect=AssertionError('Device access forbidden'))
        self.controller=AngleController(config,driver_factory=self.factory,log_directory=self.folder.name)
        self.info=dict(enabled=False,reason='not_connected',tcp_definition='Fixed HOME reference TCP',
                       mode='mock',position_mm=None,rotation=None,pitch_deg=None,simulation_only=True)
        self.controller.tool_info=Mock(side_effect=lambda:dict(self.info))
        self.controller.preview_tool=Mock(return_value={
            'targets_ticks':[1,2,3,4,5,6],'path_checked':True,
            'requested_position_mm':[101.,-2.,.5], 'actual_position_mm':[100.9,-2.,.5],
            'position_error_mm':.1})
        for method in ('move_tool','move_gripper_tool','tool_release','stop','disconnect'):
            setattr(self.controller,method,Mock(return_value=resolved({'status':'ok'})))
        self.held_future=Future();self.controller.tool_press=Mock(return_value=self.held_future)
        self.controller.check_health=Mock(return_value=None)
        self.root=tk.Toplevel(self.tk_root);self.root.withdraw()
        with patch('app.gui.tk.Tk',return_value=self.root):
            self.window=AngleWindow(config,controller=self.controller)
        self.addCleanup(self.finish)

    def finish(self):
        self.factory.assert_not_called()
        for timer in self.root.tk.call('after','info'):self.root.after_cancel(timer)
        self.root.destroy();self.controller.driver=None;self.controller.shutdown()

    def ready(self,mode='mock'):
        self.controller.phase='ready';self.controller.driver=object();self.controller.mode=mode
        self.info.update(enabled=True,reason='',position_mm=[100,0,0],pitch_deg=0,mode=mode)
        self.window.notebook.select(self.window.tool_tab)
        self.window.poll()

    def test_default_disconnected_has_no_feedback_or_motion(self):
        self.assertEqual(self.window.mode.get(),'Mock 仿真')
        self.assertIsNone(self.controller.driver)
        self.assertIn('无有效反馈',self.window.tool_status.get())
        self.assertIn('T开合不改变TCP',self.window.tool_description.get())
        for button in self.window.tool_hold_buttons.values():self.assertEqual(str(button['state']),'disabled')
        self.assertEqual(str(self.window.tool_move_button['state']),'disabled')
        self.controller.tool_press.assert_not_called();self.controller.move_tool.assert_not_called()

    def test_default_layout_fits_initial_window_height(self):
        self.window.root.update_idletasks()
        actual=int(self.window.root.geometry().split('x')[1].split('+')[0])
        self.assertLessEqual(self.window.root.winfo_reqheight(),actual)

    def test_preview_is_read_only_and_displays_plan(self):
        self.ready()
        for axis,value in zip(('X','Y','Z'),('1','-2','.5')):self.window.tool_inputs[axis].set(value)
        self.window.preview_tool()
        self.controller.preview_tool.assert_called_once_with([1.,-2.,.5])
        self.assertIn('101.00, -2.00, 0.50',self.window.tool_preview.get('1.0','end'))
        self.assertIn('0.100 mm',self.window.tool_preview.get('1.0','end'))
        self.assertIn('未发送动作',self.window.tool_preview.get('1.0','end'))
        self.controller.move_tool.assert_not_called();self.controller.tool_press.assert_not_called()

    def test_move_and_independent_gripper_forward_units_and_open_sign(self):
        self.ready();self.window.tool_inputs['X'].set('2.5');self.window.move_tool()
        self.assertEqual(self.controller.move_tool.call_args.args,([2.5,0.,0.],))
        self.window.tool_gripper_delta.set('3');self.window.move_tool_gripper()
        self.assertEqual(self.controller.move_gripper_tool.call_args.args,(3.,))

    def test_nonfinite_inputs_and_invalid_acceleration_never_dispatch(self):
        self.ready()
        for raw in ('nan','inf','-inf','abc'):
            with self.subTest(raw=raw):
                self.window.tool_inputs['Y'].set(raw);self.window.preview_tool();self.window.move_tool()
                self.window.tool_gripper_delta.set(raw);self.window.move_tool_gripper()
        self.window.tool_inputs['Y'].set('0');self.window.speed.set('nan');self.window.move_tool()
        self.window.speed.set('2');self.window.acceleration.set('21');self.window.move_tool()
        self.assertIn('1–20',self.window.notice.get())
        self.controller.preview_tool.assert_not_called();self.controller.move_tool.assert_not_called()
        self.controller.move_gripper_tool.assert_not_called()

    def test_hardware_xyz_disabled_even_if_info_claims_enabled(self):
        self.ready('hardware')
        self.assertIn('encoder_mapping_unverified',self.window.tool_status.get())
        self.assertEqual(str(self.window.tool_move_button['state']),'disabled')
        self.assertEqual(str(self.window.tool_gripper_button['state']),'normal')
        self.window.move_tool();self.window.preview_tool();self.window.press_tool('X',1)
        self.controller.move_tool.assert_not_called();self.controller.preview_tool.assert_not_called()
        self.controller.tool_press.assert_not_called()
        self.assertIn('encoder_mapping_unverified',self.window.notice.get())
        self.window.release_tool();self.window.press_tool('T',1)
        self.controller.tool_press.assert_called_once()
        self.assertEqual(self.controller.tool_press.call_args.args,('T',1))
        self.window.release_tool();self.controller.tool_release.assert_called_once()

    def test_missing_feedback_shows_exact_reason_and_disables_xyz(self):
        self.ready();self.info.update(enabled=False,reason='feedback_unavailable',position_mm=None)
        self.window.poll();self.window.move_tool()
        self.assertIn('feedback_unavailable',self.window.tool_status.get())
        self.assertIn('feedback_unavailable',self.window.notice.get())
        self.controller.move_tool.assert_not_called()

    def test_held_press_only_once_release_only_once_and_no_poll_resend(self):
        self.ready();self.window.press_tool('X',1)
        self.window.press_tool('X',1);self.window.press_tool('Y',-1)
        self.window.poll();self.window.poll()
        self.controller.tool_press.assert_called_once()
        self.assertEqual(self.controller.tool_press.call_args.args,('X',1))
        self.window.release_tool();self.window.release_tool();self.window.poll()
        self.controller.tool_release.assert_called_once();self.controller.tool_press.assert_called_once()

    def test_mouse_leave_cancels_and_cannot_restart_until_release(self):
        self.ready();self.window.press_tool('Y',-1);self.window.cancel_tool()
        self.window.press_tool('Y',-1);self.window.poll()
        self.controller.tool_release.assert_called_once();self.controller.tool_press.assert_called_once()
        self.window.release_tool();self.window.press_tool('Y',-1)
        self.assertEqual(self.controller.tool_press.call_count,2)
        self.window.release_tool()

    def test_focus_hide_release_and_keyboard_handlers_are_bound(self):
        self.ready()
        for sequence in ('<FocusOut>','<Unmap>','<ButtonRelease-1>','<Escape>','<space>'):
            self.assertTrue(self.root.bind(sequence),sequence)
        for button in self.window.tool_hold_buttons.values():
            for sequence in ('<Leave>','<ButtonPress-1>','<ButtonRelease-1>'):
                self.assertTrue(button.bind(sequence),sequence)
            self.assertFalse(str(button['command']))
        # Tcl can generate focus/visibility/key events while the window stays withdrawn.
        for sequence in ('<FocusOut>','<Unmap>'):
            with self.subTest(sequence=sequence):
                self.window.press_tool('Z',1)
                before=self.controller.tool_release.call_count
                self.root.event_generate(sequence)
                self.assertEqual(self.controller.tool_release.call_count,before+1)
                self.assertIsNone(self.window.tool_held)
                self.window.release_tool()

    def test_stop_blocks_repeated_press_until_physical_release(self):
        self.ready();self.window.press_tool('T',-1);self.window.stop()
        self.window.press_tool('T',-1);self.window.poll()
        self.controller.tool_press.assert_called_once();self.controller.tool_release.assert_called_once()
        self.window.release_tool();self.window.press_tool('T',-1)
        self.assertEqual(self.controller.tool_press.call_count,2)
        self.window.release_tool()

    def test_stop_keys_precede_button_class_and_cannot_activate_increment(self):
        self.ready();self.window.press_tool('T',1)
        button=self.window.tool_move_button
        tags=button.bindtags()
        self.assertTrue(tags[0].startswith('ToolStop'))
        self.assertLess(tags.index(tags[0]),tags.index('TButton'))
        for sequence in ('<space>','<Escape>'):
            script=self.root.bind_class(tags[0],sequence)
            self.assertTrue(script)
            # Invoke the Tcl binding command with harmless event placeholders,
            # without focusing or mapping the desktop window.
            command=script.split('[',1)[1].split()[0]
            self.assertEqual(self.root.tk.call(command,*(['0']*19)),'break')
        self.controller.tool_release.assert_called_once()
        self.controller.move_tool.assert_not_called()

    def test_switching_tab_cancels_held_command(self):
        self.ready();self.window.press_tool('X',1)
        self.window.notebook.select(0);self.window.tool_tab_changed()
        self.controller.tool_release.assert_called_once();self.assertIsNone(self.window.tool_held)

    def test_disconnect_and_close_release_before_disconnect(self):
        self.ready();sequence=[]
        self.controller.tool_release.side_effect=lambda:sequence.append('release')
        self.controller.disconnect.side_effect=lambda **kw:sequence.append(('disconnect',kw))
        self.window.press_tool('T',1);self.window.disconnect(close_window=True)
        self.assertEqual(sequence,['release',('disconnect',{'close_window':True})])

    def test_pending_stop_and_fault_prevent_all_tool_dispatch(self):
        self.ready();self.controller.stop_pending=True;self.window.poll()
        self.window.move_tool();self.window.move_tool_gripper();self.window.press_tool('T',1)
        self.controller.move_tool.assert_not_called();self.controller.move_gripper_tool.assert_not_called()
        self.controller.tool_press.assert_not_called()
        self.window.release_tool();self.controller.stop_pending=False
        self.window.press_tool('X',1);self.controller.failure={'code':'stale_feedback','message':'No fresh state'}
        self.window.poll();self.controller.tool_release.assert_called_once()

    def test_async_failure_visible_without_future_callback_restarting_motion(self):
        self.ready();self.window.press_tool('X',1);self.window.release_tool()
        self.held_future.set_exception(RuntimeError('path_deviation: residual exceeded'))
        self.window.poll()
        self.assertIn('path_deviation',self.window.notice.get())
        self.assertEqual(str(self.window.notice_label['foreground']),'#b92e2a')
        self.controller.tool_press.assert_called_once()

    def test_preview_error_clears_old_plan_and_keeps_specific_reason(self):
        self.ready();self.window.preview_tool()
        self.controller.preview_tool.side_effect=ValueError('unreachable_target: outside workspace')
        self.window.preview_tool()
        self.assertIn('unreachable_target',self.window.notice.get())
        self.assertEqual(self.window.tool_preview.get('1.0','end').strip(),'')

    def test_release_error_requests_existing_stop_and_displays_failure(self):
        self.ready();self.window.press_tool('X',1)
        self.controller.tool_release.side_effect=RuntimeError('release_failed: test')
        self.window.release_tool()
        self.controller.stop.assert_called_once()
        self.assertIn('release_failed',self.window.notice.get())
        self.assertFalse(self.window.tool_pointer_down);self.assertIsNone(self.window.tool_held)


if __name__=='__main__':unittest.main()
