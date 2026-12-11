import unittest
from pilot.planning import bounded_target


def state():
    return dict(firmware='2.0.0-rc.9-dev.12', ids=[11,12,13,14,15,1],
                fault_active=False, powered=True, feedback_valid=True, feedback_age_ms=1,
                torques=[True]*6, supply_mv=12000, stationary=True, moving=[False]*6,
                speeds=[0]*6, positions=[2040,2040,2056,2140,2567,2514],
                limits=[[0,4095]]*6,
                samples=[dict(id=i,valid=True,error=0) for i in [11,12,13,14,15,1]])


def scope():
    return dict(firmware='2.0.0-rc.9-dev.12', absolute_bounds_ticks=[[0,4095]]*6,
                max_step_ticks=22, origin_ticks=state()['positions'])


class BoundsTests(unittest.TestCase):
    def test_cumulative_range_is_not_reset_at_new_feedback(self):
        s=state(); s['positions'][0]+=22
        with self.assertRaises(ValueError):
            bounded_target(s,scope(),'base',2084)

    def test_outside_start_cannot_rebase_batch(self):
        s=state(); s['positions'][0]+=30
        with self.assertRaises(ValueError):
            bounded_target(s,scope(),'base',2071)

    def test_explicit_reverse_within_frozen_origin_allowed(self):
        s=state(); s['positions'][0]+=22
        predicted,affected=bounded_target(s,scope(),'base',2040)
        self.assertEqual(predicted[0],2040)
        self.assertEqual(affected,[0])


if __name__=='__main__': unittest.main()
