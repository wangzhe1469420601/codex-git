import unittest
from pathlib import Path
from io import StringIO
from arm2.native import NativeController
from tools.coordinated_trial import guard, trial


class CoordinationGuard(unittest.TestCase):
    @unittest.skipUnless(Path("firmware/unified.exe").is_file(), "build native harness")
    def test_endpoint_crossing(self):
        c = NativeController()
        self.addCleanup(c.close)
        w = c.wire
        w.fast("begin",confirm=True,workspace_clear=True,physical_stop_ready=True,full_range=True)
        w.fast("jog",v=[16,0,0,0])
        w.fast("sim",_sim={"step_ms":20,"samples":5})
        w.fast("stop")
        w.fast("sim",_sim={"step_ms":20,"samples":40})
        # Elapsed time including the 600 ms buffer: 2519 -> 2523 ms.
        intervals = iter([40]*62+[39,4])
        def advance(_):
            w.fast("sim",_sim={"step_ms":next(intervals,40)})
        trial(w,StringIO(),advance)

    def test_observed_pair_drift(self):
        drive = [2059,2051,2045,2035,2572,2514]
        s = dict(lease=True,fault=False,voltage=12072,
                 goal=[2059,2063,2033,2018,2581,2514],
                 p=[2065,2068,2033,2051,2579,2510])
        guard(s,drive)
        s["p"][2] = 2032
        guard(s,drive)
        s["p"][3] = 2059
        guard(s,drive)
        s["fault"] = True
        with self.assertRaisesRegex(RuntimeError,"board_fault"):
            guard(s,drive)
