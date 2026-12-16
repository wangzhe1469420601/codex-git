from io import StringIO
import json
import pytest
from arm2.native import NativeController
from tools.encoder_trial import endpoint, trial


def test_pair_and_bounds():
    home = [2047,2047,2049,2047,2559,2514]
    assert endpoint(12,-50,home,home)==[2047,1997,2099,2047,2559,2514]
    for axis, d in [(13,10),(11,151),(14,0),(15,1.5)]:
        with pytest.raises(RuntimeError):
            endpoint(axis,d,home,home)
    with pytest.raises(RuntimeError):
        endpoint(11,100,home,[2147]+home[1:])


@pytest.mark.parametrize("alert_at", [None, 2, 4, 6])
def test_stopped_increment(alert_at):
    c = NativeController()
    try:
        w = c.wire
        def step(t):
            w.fast("sim",_sim={"step_ms":17,"samples":4})
        w.fast("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
        w.fast("stop")
        for _ in range(10):
            step(.05)
        class Clock:
            count = 0

            def status(self):
                for _ in range(6):
                    step(.05)
                reply = w.status()
                self.count += 1
                # The native simulator has zero-filled raw temperature bytes.
                samples = reply["status"]["samples"]
                samples[1]["raw"][7] = 41
                samples[2]["raw"][7] = 87 if self.count == alert_at else 36
                samples[3]["raw"][7] = 42
                return reply
            def __getattr__(self,key):
                return getattr(w,key)
        log = StringIO()
        def run():
            trial(Clock(),log,step,increment=lambda b,d:endpoint(11,40,b,d))
        if alert_at:
            with pytest.raises(RuntimeError, match="shoulder_temperature"):
                run()
            rows = list(map(json.loads, log.getvalue().splitlines()))
            review = rows[-1]["data"]["temperature_review"]
            assert review["result"] == "isolated_reading"
            assert review["frames"] == 6
            assert sum(r["op"]=="trajectory_begin" for r in rows) == int(alert_at==6)
            assert all(r["op"]=="status" for r in rows[-6:])
        else:
            run()
        s = w.status()["status"]
        assert s["positions"][0]==(2047 if alert_at in (2,4) else 2087) and not s["lease"]
    finally:
        c.close()
