from io import StringIO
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


def test_stopped_increment():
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
            def status(self):
                for _ in range(6):
                    step(.05)
                return w.status()
            def __getattr__(self,key):
                return getattr(w,key)
        trial(Clock(),StringIO(),step,increment=lambda b,d:endpoint(11,40,b,d))
        s = w.status()["status"]
        assert s["positions"][0]==2087 and not s["lease"]
    finally:
        c.close()
