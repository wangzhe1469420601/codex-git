"""Hold-wide pitch must not drift as rounded horizons are replanned."""
import pytest

from app.cad_tool import load_cad_tool_model
from app.model import HOME_TICKS, default_config
from app.tool_control import ToolControlMixin


class CapturedHold(ToolControlMixin):
    """Exercise the real press and continuation, without timing or hardware."""
    def __init__(self, axis):
        import threading
        self.lock = threading.RLock()
        self.config = default_config()
        self.mode = 'mock'
        self.phase = 'ready'
        self.failure = None
        self.stop_pending = self.closing = False
        self.start = list(HOME_TICKS)
        self.model = load_cad_tool_model(self.config)
        self.initial = self.model.forward(self.start)
        self.visited = []
        self.axis = axis

    def _parameters(self, *args):
        return 40, 2

    def _tool_feedback(self, **kwargs):
        return {'positions': self.start[:]}

    def _submit_motion(self, label, execute, **kwargs):
        return execute(self, 0, lambda: False)

    def follow_tool_plan(self, plan, *, continuation, **kwargs):
        for _ in range(60):
            self.visited.append(plan)
            plan = continuation(plan['targets_ticks'])
        return {'status': 'offline_checked'}


@pytest.mark.parametrize('axis', ['X', 'Y'])
def test_sixty_horizons_hold_original_pitch_and_allow_base_yaw(axis):
    hold = CapturedHold(axis)
    hold.tool_press(axis, 1)
    errors = [abs(hold.model.forward(p['targets_ticks'])['pitch_deg']-hold.initial['pitch_deg'])
              for p in hold.visited]
    assert max(errors) <= hold.model.orientation_tolerance_deg
    assert all(p['targets_ticks'][5] == HOME_TICKS[5] for p in hold.visited)
    if axis == 'Y':
        assert abs(hold.model.forward(hold.visited[-1]['targets_ticks'])['yaw_deg']-hold.initial['yaw_deg']) > 1


def test_pitch_reference_rejects_lost_constraint_and_conflicting_full_rotation():
    from app.tool_frame import ToolFrameError
    model = load_cad_tool_model(default_config())
    pitch = model.forward(HOME_TICKS)['pitch_deg']
    with pytest.raises(ToolFrameError, match='hold_pitch_lost'):
        model.plan(HOME_TICKS, [2, 0, 0], hold_pitch_deg=pitch+1)
    with pytest.raises(ToolFrameError, match='invalid_input'):
        model.plan(HOME_TICKS, [2, 0, 0], hold_pitch_deg=pitch, preserve_orientation=True)
    with pytest.raises(ToolFrameError, match='invalid_input'):
        model.plan(HOME_TICKS, [2, 0, 0], hold_pitch_deg=float('nan'))
