"""Offline fixtures for mirrored shoulder observation."""
import pytest
from tools.shoulder_replay import review


def sample(progress, verified=True):
    def pose(x,y):
        return [2048,2069+x,2034-y,2048,2560,2510]
    def frame(op, **data):
        return dict(op=op, start=1, end=1.1, data=data)
    rows = [frame("status", positions=pose(0,0))]
    for i, step in enumerate(progress):
        rows.append(frame("jog", p=pose(*step), goal=[0,2051+i,2045-i,0,0,0]))
    rows.append(frame("stop"))
    for t in (0, 3100):
        rows.append(frame("status", positions=pose(*progress[-1]), state="ready",
                          stationary=True, feedback_valid=True, lease=False, fault_active=False,
                          samples=[dict(at_ms=t)]*6, stop_evidence=dict(
                              verified=verified, mask=63, stable_frames=3,
                              requested_at=10, verified_at=410)))
    return rows


@pytest.mark.parametrize("steps,label", [
    ([(0,0),(0,3),(2,5),(6,11),(12,16)], "both_reached_12"),
    ([(0,0),(0,5),(1,7)], "progress_guard"),
    ([(0,0),(0,0)], "no_motion"),
    ([(0,0),(2,2)], "partial"),
])
def test_replay(steps,label):
    result = review(sample(steps))
    assert result["outcome"] == label
    assert result["stable_ms"] == 3100
    assert result["stop_ms"] == 400


def test_convergence_does_not_cancel_guard():
    result = review(sample([(0,0),(1,7)],False))
    assert result["signed_pair"] == [7,1,1]
    assert result["max_gap"] == 6
    assert not result["stop_verified"]


def test_missing_stop():
    with pytest.raises(ValueError):
        review(sample([(0,0),(1,7)])[:3])

def test_hot_intermediate_sample():
    from tools.forward_100 import check_shoulder_temperature
    samples = [dict(id=i,valid=True,raw=[0]*7+[36]) for i in (11,12,13,14,15,1)]
    check_shoulder_temperature(dict(samples=samples))
    samples[2]["raw"][7] = 87
    with pytest.raises(RuntimeError, match="temperature"):
        check_shoulder_temperature(dict(samples=samples))
