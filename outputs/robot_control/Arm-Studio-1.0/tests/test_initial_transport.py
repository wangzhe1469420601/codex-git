"""Wide-range protocol tests, with in-memory replies only."""
from copy import deepcopy
import unittest

from backend.transport import DeviceError, FirmwareClient, validate_hardware_target
from backend.kinematics import from_ticks, to_ticks, IDS, LEADERS
from test_continuous_transport import ContinuousLink

BOUNDS = {11: (0,4095), 12: (1024,3072), 13: (1024,3072),
          14: (1024,3071), 15: (700,3396), 1: (2047,3150)}


class WideLink(ContinuousLink):
    def __init__(self):
        super().__init__()
        self.value.update(manual_range_enabled=False, sample_ms=100, bus_writes=2)
        for motor, position in zip(self.value['servos'], (2044,2385,1699,2255,2496,3020)):
            motor.update(position_ticks=position, goal_ticks=position, origin_ticks=position,
                         manual_min_ticks=BOUNDS[motor['id']][0], manual_max_ticks=BOUNDS[motor['id']][1])

    def exchange(self, request, timeout):
        command = request['T']
        self.value['sample_ms'] += 150
        for motor in self.value['servos']:
            motor['sample_ms'] = self.value['sample_ms']
        if command in (540,541):
            self.value['manual_range_enabled'] = command == 540
        rewrite = self.rewrite
        self.rewrite = None
        try:
            result = super().exchange(request, timeout)
        finally:
            self.rewrite = rewrite
        if command == 510:
            result.update(build='roarm-servo-console-0.3.6', manual_range_control=True,
                          manual_range_profile='roarm-gripper-a-factory-v1')
        if rewrite:
            rewrite(request, result)
        return result


class InitialTransportTests(unittest.TestCase):
    def make_client(self):
        link=WideLink()
        client=FirmwareClient(link)
        client.handshake()
        return link,client

    def test_factory_gripper_angle_and_endpoints(self):
        self.assertEqual(from_ticks(4,3020),175.4296875)
        for ticks in (2047,3020,3150):
            self.assertEqual(to_ticks(4,from_ticks(4,ticks)),ticks)

    def test_enable_and_disable_do_not_change_pose_or_bus_writes(self):
        link = WideLink()
        client = FirmwareClient(link)
        self.assertTrue(client.handshake()['manual_range_supported'])
        before = deepcopy(link.value)
        current = client.manual_range_enable()
        self.assertTrue(current['manual_range_enabled'])
        current = client.manual_range_disable()
        self.assertFalse(current['manual_range_enabled'])
        for first,last in zip(before['servos'],current['servos']):
            for field in ('position_ticks','goal_ticks','origin_ticks','torque_enabled_raw'):
                self.assertEqual(first[field],last[field])
        self.assertEqual(current['bus_writes'],before['bus_writes'])
        self.assertEqual([c['T'] for c in link.calls],[510,520,540,520,541])

    def test_known_legacy_firmware_remains_narrow(self):
        for suffix in ('2','3','4','5'):
            link=ContinuousLink()
            link.rewrite=lambda request,reply: reply.update(build='roarm-servo-console-0.3.'+suffix)
            client=FirmwareClient(link)
            self.assertFalse(client.handshake()['manual_range_supported'])
            with self.assertRaises(DeviceError):
                client.manual_range_enable()
            self.assertEqual([c['T'] for c in link.calls],[510])

    def test_capability_profile_and_strict_flags_are_required(self):
        for field,value in [('build','roarm-servo-console-0.3.7'),('manual_range_control',1),
                            ('manual_range_profile','other'),('manual_continuous',False),('continuous_watchdog_ms',True)]:
            link=WideLink()
            link.rewrite=lambda request,reply: reply.update({field:value})
            client=FirmwareClient(link)
            with self.assertRaises(DeviceError):
                client.handshake()
            self.assertFalse(client.manual_range_supported)
            self.assertFalse(client.continuous_supported)

    def test_invalid_or_fabricated_manual_feedback_is_rejected(self):
        for change in ('bool','bounds_type','widened','empty_intersection'):
            link,client=self.make_client()
            def alter(request,reply):
                if change=='bool':reply['manual_range_enabled']=1
                elif change=='bounds_type':reply['servos'][0]['manual_min_ticks']=False
                elif change=='widened':reply['servos'][-1]['manual_min_ticks']=0
                else:reply['servos'][-1]['max_ticks']=2000
            link.rewrite=alter
            with self.assertRaises(DeviceError):client.refresh()
            self.assertIsNone(client.snapshot)

    def test_enable_rejects_unhealthy_moving_stale_or_out_of_bounds(self):
        for change in ('moving','paused','fault','torque','stale','position','goal','pair'):
            link,client=self.make_client()
            def alter(request,reply):
                if change=='moving':reply['state']='moving'
                elif change=='paused':reply['paused']=True
                elif change=='fault':reply['state']='fault'
                elif change=='torque':reply['servos'][0]['torque_enabled_raw']=0
                elif change=='stale':reply['servos'][0]['sample_ms']=reply['sample_ms']-101
                elif change=='pair':reply['servos'][2]['position_ticks']+=25
                else:reply['servos'][-1][change+'_ticks']=2000
            link.rewrite=alter
            with self.assertRaises(DeviceError):client.manual_range_enable()
            self.assertNotIn(540,[c['T'] for c in link.calls])

    def test_enable_verifies_unchanged_hold_and_bus_counter(self):
        for change in ('goal_ticks','origin_ticks','torque_enabled_raw','bus_writes','grant','position_ticks','min_ticks'):
            link,client=self.make_client()
            def alter(request,reply):
                if request['T']!=540:return
                if change=='bus_writes':reply['bus_writes']+=1
                elif change=='grant':reply['manual_range_enabled']=False
                elif change=='torque_enabled_raw':reply['servos'][0][change]=0
                else:reply['servos'][0][change]+=3
            link.rewrite=alter
            with self.assertRaises(DeviceError):client.manual_range_enable()
            self.assertFalse(client.manual_range_confirmed)
            self.assertEqual(sum(c['T']==540 for c in link.calls),1)

    def test_enable_builds_six_expected_values_in_ids_order(self):
        link,client=self.make_client()
        link.value['servos'].reverse()
        client.manual_range_enable()
        request=link.calls[-1]
        expected={m['id']:m['position_ticks'] for m in link.value['servos']}
        self.assertEqual(request['expected'],[expected[key] for key in IDS])
        self.assertEqual(request['confirm'],'manual_range_reviewed')
        client.manual_range_enable()
        self.assertEqual(sum(c['T']==540 for c in link.calls),2)

    def test_grant_cancellation_and_lost_ack_do_not_restore_authority(self):
        for mode in ('before','after','lost'):
            link,client=self.make_client()
            cancelled=False
            def alter(request,reply):
                nonlocal cancelled
                if request['T']==(520 if mode=='before' else 540):cancelled=True
            link.rewrite=alter
            if mode=='lost':link.raise_on=540
            with self.assertRaises(DeviceError):client.manual_range_enable(lambda:cancelled)
            self.assertFalse(client.manual_range_confirmed)
            self.assertEqual(sum(c['T']==540 for c in link.calls),0 if mode=='before' else 1)

    def test_orphan_grant_needs_new_local_confirmation(self):
        link,client=self.make_client()
        link.value['manual_range_enabled']=True
        with self.assertRaisesRegex(DeviceError,'confirmation'):
            client.continuous_start(0,1,100,2044)
        self.assertNotIn(530,[c['T'] for c in link.calls])
        client.manual_range_enable()
        client.continuous_start(0,1,100,2044)
        client.continuous_stop()
        client.handshake()
        self.assertFalse(client.manual_range_confirmed)

    def test_all_five_axes_can_cross_64_ticks_and_preserve_origins(self):
        for axis in range(5):
            for direction in (-1,1):
                link,client=self.make_client()
                client.manual_range_enable()
                positions={m['id']:m['position_ticks'] for m in link.value['servos']}
                client.continuous_start(axis,direction,100,positions[LEADERS[axis]])
                selected=(12,13) if axis==1 else (LEADERS[axis],)
                for motor in link.value['servos']:
                    if motor['id'] in selected:
                        delta=100*direction*(-1 if axis==0 or motor['id']==13 else 1)
                        motor['position_ticks']+=delta
                        motor['goal_ticks']=motor['position_ticks']
                result=client.continuous_keepalive()
                self.assertEqual(abs(next(m['position_ticks'] for m in result['servos'] if m['id']==LEADERS[axis])-positions[LEADERS[axis]]),100)
                stopped=client.continuous_stop()
                self.assertTrue(all(m['origin_ticks']==positions[m['id']] for m in stopped['servos']))
                self.assertTrue(all(m['torque_enabled_raw']==1 for m in stopped['servos']))

    def test_shoulder_effective_limit_keeps_measured_pair_offset(self):
        link,client=self.make_client()
        value=client.manual_range_enable()
        validate_hardware_target(value,1,3060,wide=True)
        with self.assertRaises(DeviceError):validate_hardware_target(value,1,3061,wide=True)
        with self.assertRaises(DeviceError):validate_hardware_target(value,1,3072,wide=True)
        self.assertEqual(sum(m['position_ticks'] for m in value['servos'] if m['id'] in (12,13)),4084)

    def test_wide_checks_eeprom_boundaries_unrelated_goals_and_pair(self):
        for change in ('eeprom','unrelated','pair','origin','grant'):
            link,client=self.make_client()
            client.manual_range_enable()
            client.continuous_start(1,1,100,2385)
            def alter(request,reply):
                if change=='eeprom':reply['servos'][1]['goal_ticks']=3073
                elif change=='unrelated':reply['servos'][-1]['goal_ticks']+=1
                elif change=='pair':reply['servos'][1]['goal_ticks']+=1
                elif change=='origin':reply['servos'][1]['origin_ticks']+=1
                else:reply['manual_range_enabled']=False
            link.rewrite=alter
            with self.assertRaises(DeviceError):client.continuous_keepalive()

    def test_eeprom_intersection_restricts_manual_targets(self):
        link,client=self.make_client()
        motor=link.value['servos'][-1]
        motor.update(min_ticks=2900,max_ticks=3100,manual_min_ticks=2900,manual_max_ticks=3100)
        value=client.manual_range_enable()
        validate_hardware_target(value,4,3100,wide=True)
        with self.assertRaises(DeviceError):validate_hardware_target(value,4,3101,wide=True)

    def test_disable_rejects_active_and_preserves_fault_when_idle(self):
        link,client=self.make_client()
        client.manual_range_enable()
        client.continuous_start(0,1,100,2044)
        with self.assertRaises(DeviceError):client.manual_range_disable()
        self.assertNotIn(541,[c['T'] for c in link.calls])
        client.continuous_stop()
        link.value.update(state='fault',paused=True,reason='arrival_timeout_no_retry')
        result=client.manual_range_disable()
        self.assertEqual(result['reason'],'arrival_timeout_no_retry')
        self.assertTrue(result['paused'])
        client.manual_range_disable()
        self.assertEqual(sum(c['T']==541 for c in link.calls),1)

    def test_disabled_wide_pose_cannot_bypass_original_step_envelope(self):
        link,client=self.make_client()
        client.manual_range_enable()
        client.continuous_start(0,1,100,2044)
        link.value['servos'][0]['position_ticks']-=100
        link.value['servos'][0]['goal_ticks']-=100
        client.continuous_stop()
        client.manual_range_disable()
        with self.assertRaises(DeviceError):client.continuous_start(0,-1,100,1944)
        with self.assertRaises(DeviceError):client.move(0,-1,100,1944,lambda:False,lambda _:None)
        self.assertNotIn(522,[c['T'] for c in link.calls])
        self.assertEqual(sum(c['T']==530 for c in link.calls),1)

    def test_wide_mode_cannot_authorize_step_or_hold(self):
        link,client=self.make_client()
        client.manual_range_enable()
        for operation in (lambda:client.move(0,1,100,2044,lambda:False,lambda _:None),client.hold,client.recover_startup_hold):
            with self.assertRaises(DeviceError):operation()
        self.assertFalse(any(c['T'] in (521,522,529) for c in link.calls))

    def test_session_token_and_unknown_fields_remain_strict(self):
        link,client=self.make_client()
        client.refresh()
        with self.assertRaises(DeviceError):client._request(541,unexpected=True)
        link.rewrite=lambda request,reply: reply.update(token=request['token']) if request['T']==540 else None
        with self.assertRaisesRegex(DeviceError,'token'):client.manual_range_enable()
        link.rewrite=None
        link.board_session+=1
        with self.assertRaisesRegex(DeviceError,'restarted'):client.manual_range_enable()

    def test_exact_raw_endpoints_roundtrip(self):
        for axis,key in enumerate(LEADERS):
            for ticks in BOUNDS[key]:
                self.assertEqual(to_ticks(axis,from_ticks(axis,ticks), firmware="roarm-servo-console-0.3.6"),ticks)

    def boundary_reply(self,link,command,reply):
        if command['T']!=531:return
        reply.update(ok=False,error='continuous_not_active',state='ready',paused=False,
                     continuous_active=False,continuous_axis=-1,continuous_direction=0,
                     continuous_reason='continuous_boundary')
        reply['servos'][0].update(position_ticks=0,goal_ticks=0)
        link.value.update(state='ready',paused=False,continuous_active=False,continuous_axis=-1,
                          continuous_direction=0,continuous_reason='continuous_boundary')
        link.value['servos'][0].update(position_ticks=0,goal_ticks=0)

    def test_heartbeat_after_verified_boundary_is_normal_stopped_result(self):
        link,client=self.make_client()
        client.manual_range_enable()
        client.continuous_start(0,1,100,2044)
        link.rewrite=lambda request,reply:self.boundary_reply(link,request,reply)
        result=client.continuous_keepalive()
        self.assertFalse(result['continuous_active'])
        self.assertEqual(result['continuous_reason'],'continuous_boundary')
        self.assertEqual(result['servos'][0]['position_ticks'],0)
        before=len(link.calls)
        client.continuous_stop()
        with self.assertRaises(DeviceError):client.continuous_keepalive()
        self.assertEqual(len(link.calls),before)

    def test_shoulder_start_allows_unchanged_held_goals_within_existing_tolerance(self):
        link,client=self.make_client()
        link.value['servos'][1]['goal_ticks']+=1
        client.manual_range_enable()
        self.assertTrue(client.continuous_start(1,1,100,2385)['continuous_active'])
        for motor in link.value['servos']:
            if motor['id'] in (12,13):
                motor['position_ticks']+=100 if motor['id']==12 else -100
                motor['goal_ticks']=motor['position_ticks']
        result=client.continuous_keepalive()
        self.assertEqual(sum(m['goal_ticks'] for m in result['servos'] if m['id'] in (12,13)),4084)

    def test_delayed_boundary_heartbeat_refreshes_once_readonly_without_writes(self):
        link,client=self.make_client()
        client.manual_range_enable()
        client.continuous_start(0,1,100,2044)
        def delayed(request,reply):
            self.boundary_reply(link,request,reply)
            if request['T']==531:
                # 250 ms passed after the real controller stopped, before T531.
                reply['sample_ms']+=250
        link.rewrite=delayed
        before=len(link.calls)
        result=client.continuous_keepalive()
        self.assertEqual([c['T'] for c in link.calls[before:]],[531,520])
        self.assertFalse(result['continuous_active'])
        self.assertEqual(result['continuous_reason'],'continuous_boundary')
        self.assertEqual(result['bus_writes'],2)
        self.assertEqual(result['servos'][0]['origin_ticks'],2044)

    def test_boundary_exception_cannot_hide_identity_token_health_or_motion_errors(self):
        for change in ('session','req','T','token','torque','moving','fault','paused','reason','feedback','goal','origin','stale'):
            link,client=self.make_client()
            client.manual_range_enable()
            client.continuous_start(0,1,100,2044)
            def alter(request,reply):
                self.boundary_reply(link,request,reply)
                if change in ('session','req','T'):reply[change]+=1
                elif change=='token':reply['token']=request['token']
                elif change=='torque':reply['servos'][0]['torque_enabled_raw']=0
                elif change=='moving':reply['servos'][0]['moving_raw']=1
                elif change=='fault':reply['state']='fault'
                elif change=='paused':reply['paused']=True
                elif change=='reason':reply['continuous_reason']='continuous_watchdog'
                elif change=='feedback':reply['feedback_valid']=False
                elif change=='goal':reply['servos'][0]['goal_ticks']=10
                elif change=='origin':reply['servos'][0]['origin_ticks']+=1
                else:reply['servos'][0]['sample_ms']=reply['sample_ms']-101
            link.rewrite=alter
            with self.subTest(change=change):
                with self.assertRaises(DeviceError):client.continuous_keepalive()


if __name__ == '__main__':
    unittest.main()
