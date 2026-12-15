import unittest
from tools.coordinated_trial import guard


class CoordinationGuard(unittest.TestCase):
    def test_observed_pair_drift(self):
        base = [2065,2068,2038,2054,2572,2510]
        drive = [2059,2051,2045,2035,2572,2514]
        s = dict(lease=True,fault=False,voltage=12072,
                 goal=[2059,2063,2033,2018,2581,2514],
                 p=[2065,2068,2033,2051,2579,2510])
        guard(s,base,drive)
        s["p"][2] = 2032
        with self.assertRaisesRegex(RuntimeError,"pair_drift"):
            guard(s,base,drive)
