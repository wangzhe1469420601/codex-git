"""Range capabilities, saved records and shoulder pairing without device I/O."""
import copy
import unittest
from backend.kinematics import (ANGLE_CONVENTION, AXES, IDS, LEADERS, RANGE_FIRMWARE,
    MANUAL_BOUNDS, from_ticks, to_ticks)
from backend.initial_position import validate_record
from backend.transport import manual_bounds, assert_manual_pose, validate_hardware_target, DeviceError

class ObservedRangeTests(unittest.TestCase):
    def snapshot(self, firmware=RANGE_FIRMWARE):
        return dict(firmware=firmware, servos=[dict(id=i, position_ticks=p, goal_ticks=p,
            origin_ticks=p, min_ticks=0, max_ticks=4095)
            for i,p in zip(IDS,(2055,949,3151,3097,2531,2494))])

    def test_observed_pose_and_shoulder_pair_are_versioned(self):
        value=self.snapshot()
        assert_manual_pose(value)
        validate_hardware_target(value,1,949,wide=True)
        validate_hardware_target(value,1,3071,wide=True)
        validate_hardware_target(value,2,512,wide=True)
        validate_hardware_target(value,2,3097,wide=True)
        for firmware in ('roarm-servo-console-0.3.11','roarm-servo-console-0.3.12'):
            with self.assertRaises(DeviceError):assert_manual_pose(self.snapshot(firmware))
            self.assertEqual(manual_bounds(value['servos'][1],firmware),(1024,3072))
        for axis,target in ((1,948),(1,3072),(2,511),(2,3098)):
            with self.assertRaises(DeviceError):validate_hardware_target(value,axis,target,wide=True)
        value['servos'][1].update(min_ticks=1000,max_ticks=3000)
        self.assertEqual(manual_bounds(value['servos'][1],RANGE_FIRMWARE),(1000,3000))
        with self.assertRaises(DeviceError):assert_manual_pose(value)

    def test_conversion_preserves_historical_origin(self):
        for axis,id in enumerate(LEADERS):
            for ticks in MANUAL_BOUNDS[id]:
                self.assertEqual(to_ticks(axis,from_ticks(axis,ticks)),ticks)
        self.assertEqual(from_ticks(1,2048),0)
        self.assertEqual(from_ticks(4,2522),131.66015625)
        self.assertEqual(to_ticks(1,90,firmware='roarm-servo-console-0.3.12'),3072)
        with self.assertRaises(ValueError):to_ticks(1,90,firmware=RANGE_FIRMWARE)

    def test_new_record_and_old_record_keep_same_schema_identity(self):
        positions=dict(zip(map(str,IDS),(2055,949,3151,3097,2531,2494)))
        record=dict(schema=1,angle_convention=ANGLE_CONVENTION,mode='hardware',
            saved_at='2026-11-29T16:00:00+08:00',firmware=RANGE_FIRMWARE,device_profile='test',
            positions=positions,angles={a:from_ticks(n,positions[str(LEADERS[n])]) for n,a in enumerate(AXES)},
            requested_angles={'shoulder':90,'elbow':90},target_matched=False)
        original=copy.deepcopy(record)
        self.assertEqual(validate_record(record,'hardware','test'),original)
        record['firmware']='roarm-servo-console-0.3.12'
        with self.assertRaises(ValueError):validate_record(record,'hardware','test')
        record['positions']=dict(zip(map(str,IDS),(2044,2009,2087,2080,2562,2522)))
        record['angles']={a:from_ticks(n,record['positions'][str(LEADERS[n])]) for n,a in enumerate(AXES)}
        for version in range(2,17):
            record['firmware']='roarm-servo-console-0.3.'+str(version)
            self.assertEqual(validate_record(record,'hardware','test'),record)
        record['firmware']='roarm-servo-console-0.3.17'
        with self.assertRaises(ValueError):validate_record(record,'hardware','test')

if __name__=='__main__':unittest.main()
