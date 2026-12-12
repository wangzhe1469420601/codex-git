"""Withdrawn mock GUI: calibration loading is independent of device access."""
import gc
from pathlib import Path
import tkinter as tk
from unittest.mock import Mock, patch

import pytest

from app.controller import AngleController
from app.gui import AngleWindow
from app.model import default_config, save_config

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def tk_root():
    # Reuse one interpreter; repeatedly destroying/recreating Tk on Windows
    # can race Tcl's shared library teardown despite the scripts being present.
    gc.collect()
    root = tk.Tk(); root.withdraw()
    yield root
    gc.collect()
    root.destroy()


@pytest.fixture
def window(tmp_path, tk_root):
    root = tk_root
    config = tmp_path / 'arm.json'; save_config(config, default_config())
    factory = Mock(side_effect=AssertionError('Device access forbidden'))
    controller = AngleController(config, driver_factory=factory, log_directory=tmp_path)
    with patch('app.gui.tk.Tk', return_value=root):
        gui = AngleWindow(config, controller=controller)
    try:
        yield gui
    finally:
        factory.assert_not_called()
        for timer in root.tk.call('after', 'info'): root.after_cancel(timer)
        controller.shutdown()
        for widget in root.winfo_children(): widget.destroy()


def test_import_incomplete_record_displays_missing_and_keeps_motion_disabled(window):
    with patch('app.gui.filedialog.askopenfilename', return_value=str(ROOT / 'config/tcp_measurements.template.json')):
        window.tool_calibration_button.invoke()
    assert '资料不完整' in window.tool_calibration_summary.get()
    assert '已确认CAD固定TCP' in window.tool_calibration_summary.get()
    assert 'wrist_cad_frame.name' in window.tool_preview.get('1.0', 'end')
    assert window.controller.driver is None
    window.poll()
    assert str(window.tool_move_button['state']) == 'disabled'
    assert str(window.tool_gripper_button['state']) == 'disabled'
    assert window.controller.tool_info()['calibration']['status'] == 'incomplete'
    window.root.update_idletasks()
    height = int(window.root.geometry().split('x')[1].split('+')[0])
    assert window.root.winfo_reqheight() <= height


def test_import_cancel_preserves_current_record_and_does_not_stop_or_connect(window):
    window.controller.load_tcp_calibration = Mock()
    window.controller.stop = Mock()
    before = window.tool_calibration_summary.get()
    with patch('app.gui.filedialog.askopenfilename', return_value=''):
        window.load_tool_calibration()
    window.controller.load_tcp_calibration.assert_not_called()
    window.controller.stop.assert_not_called()
    assert window.tool_calibration_summary.get() == before


def test_cad_coordinates_available_without_driver_or_home(window):
    with patch('app.gui.messagebox.showinfo') as show:
        window.cad_tcp_button.invoke()
    assert show.call_count == 1
    message = show.call_args.args[1]
    assert '354.524' in message and '-0.780' in message and '226.608' in message
    assert '不要求相机或原HOME开度' in message
    assert window.controller.driver is None
