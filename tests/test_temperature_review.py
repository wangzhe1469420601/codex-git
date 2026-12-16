import pytest
from tools.temperature_review import TemperatureReview


def frame(t, temp=37):
    samples = []
    for axis in range(11, 15):
        raw = [0]*15
        raw[7] = temp if axis == 13 else 40
        samples.append(dict(id=axis, raw=raw, at_ms=t, valid=True, error=0))
    return dict(samples=samples, state="ready", lease=False, fault_active=False,
                stationary=True, powered=True, feedback_valid=True, supply_mv=12000,
                target_writes=5, positions=[2000]*6,
                stop_evidence=dict(verified=True, mask=63, positions=[2000]*6))


@pytest.mark.parametrize("axis,limit", [(12,65), (13,65), (14,47)])
def test_limit_and_compact_feedback(axis, limit):
    r = TemperatureReview()
    s = frame(100)
    v = s["samples"][axis-11]
    v["raw"][7] = limit
    s["samples"][axis-11] = [axis, True, 0, 100, bytes(v["raw"]).hex()]
    r.observe(s)
    for i in range(1,7):
        report = r.recheck(frame(100+i*480))
        assert report["paused"] and report["flagged_axes"] == [axis]
        assert report["result"] == ("sampling" if i<6 else "isolated_reading")


@pytest.mark.parametrize("problem", ["stale","short","invalid","wrong_id","current","warming"])
def test_reject_bad_evidence(problem):
    r = TemperatureReview()
    r.observe(frame(100,72))
    r.recheck(frame(600))
    s = frame(1100)
    v = s["samples"][2]
    if problem == "stale":
        v["at_ms"] = 600
    elif problem == "short":
        v["raw"].pop()
    elif problem == "invalid":
        v["valid"] = False
    elif problem == "wrong_id":
        v["id"] = 12
    elif problem == "current":
        v["raw"][13] = 11
    else:
        v["raw"][7] += 3
    assert r.recheck(s)["result"] == "invalid_feedback"


def test_repeated_alert_even_with_normal_frames_between():
    r = TemperatureReview()
    r.observe(frame(100,75))
    for i in range(1,5):
        r.recheck(frame(100+480*i))
    assert r.recheck(frame(2500,70))["result"] == "repeated_high"


@pytest.mark.parametrize("key,value", [("fault_active",True), ("lease",True),
                                      ("supply_mv",None), ("stop_evidence",1),
                                      ("powered",False), ("feedback_valid",False),
                                      ("positions",[2001]*6)])
def test_hold_must_be_verified(key,value):
    r = TemperatureReview()
    r.observe(frame(0,67))
    s = frame(500)
    s[key] = value
    assert r.recheck(s)["result"] == "hold_unverified"


@pytest.mark.parametrize("drift", [True,False])
def test_hold_must_not_change_between_samples(drift):
    r = TemperatureReview()
    r.observe(frame(0,67))
    r.recheck(frame(500))
    s = frame(1000)
    if drift:
        s["positions"][0] += 1
        s["stop_evidence"]["positions"][0] += 1
    else:
        s["target_writes"] += 1
    assert r.recheck(s)["result"] == "hold_unverified"
