"""Pose capability admission tests; no physical serial or guessed wire commands."""
from copy import deepcopy
import unittest

from backend.transport import DeviceError, FirmwareClient
from test_transport import FakeLink
from test_startup_home import StartupLink
from test_initial_transport import WideLink
from test_startup_home import PROFILE
from backend import startup_home
from backend.kinematics import POSE_FIRMWARE, MANUAL_BOUNDS, IDS
from backend.transport import SERVO_ROW_FIELDS, ContinuousCancelled


class PoseLink(WideLink):
    """Exact .16 wire fixture; hardware behavior is covered separately in C++."""
    def __init__(self):
        super().__init__()
        self.complete_on_heartbeat=True
        self.value.update(state='ready',paused=False,reason='held',manual_range_enabled=True,
            manual_entry_policy='explicit_full_range-v1',manual_fault=None,
            manual_audit_policy='session_boundaries-v1',manual_hold_recovery_policy='preserve_origins-v1',
            startup_home=True,startup_home_policy='explicit_only_saved_pose-v1',
            startup_home_active=False,startup_home_phase='waiting_confirmation',startup_home_failure='none',
            startup_home_attempts=0,startup_power_mv=12000,startup_home_profile=deepcopy(PROFILE),
            startup_supply_policy='qualified_power_explicit_hold-v1',startup_power_qualified=True,
            startup_supply_recovery_available=False,startup_trigger='power_cycle',saved_home_request_id=0,
            saved_home_request_policy='explicit_held_full_target-v1',previous_startup_diagnostic=None,
            joint_limits_profile='roarm-observed-20261129-v1',pose_control_supported=True,
            pose_acceleration_supported=True,pose_control_policy='sync_absolute_targets-v1',
            pose_watchdog_ms=500,pose_tolerance_ticks=8,automatic_saved_home=False,
            pose_active=False,pose_reason='inactive',pose_stop_verified=False,
            startup_diagnostic=dict(startup_home.GROUP_POLICY,fault_snapshot_version=1,
                fault_sample=None,health_check=None,fault_power_mv=-1))
        for m in self.value['servos']:
            m['manual_min_ticks'],m['manual_max_ticks']=MANUAL_BOUNDS[m['id']]
            m.update(load_raw_signed=0,current_raw_signed=0)

    def exchange(self,request,timeout):
        command=request['T']
        if command==550:
            self.value.update(state='moving',pose_active=True,pose_reason='pose_tracking')
            for m,goal in zip(self.value['servos'],request['targets']):m['goal_ticks']=goal
        if command==551 and self.complete_on_heartbeat:
            self.value.update(state='ready',pose_active=False,pose_reason='pose_arrived')
            for m in self.value['servos']:m['position_ticks']=m['goal_ticks']
        if command==552:
            self.value.update(state='ready',pose_active=False,pose_reason='pose_stopped',pose_stop_verified=True)
            for m in self.value['servos']:m['goal_ticks']=m['position_ticks']
        rewrite=self.rewrite;self.rewrite=None
        try:result=super().exchange(request,timeout)
        finally:self.rewrite=rewrite
        if command==510:
            result.update(build=POSE_FIRMWARE,homing=True,manual_hold_recovery=True)
        if rewrite:rewrite(request,result)
        if request.get('servo_rows_v1'):
            result['servo_rows_v1']=[[m.get(k) for k in SERVO_ROW_FIELDS] for m in result.pop('servos')]
        return result


class NativePoseTransportTests(unittest.TestCase):
    def ready(self):
        link=PoseLink();client=FirmwareClient(link);client.handshake();client.refresh()
        client.manual_range_confirmed=True
        goals={m['id']:m['position_ticks'] for m in link.value['servos']}
        goals[14]-=100
        return link,client,goals

    def test_exact_version_supports_native_pose_and_disables_automatic_home(self):
        link,client,_=self.ready()
        self.assertTrue(client.pose_control_supported)
        self.assertFalse(client.automatic_saved_home)
        self.assertEqual(client.startup_home_policy,'explicit_only_saved_pose-v1')

    def test_native_pose_one_six_goal_command_with_acceleration(self):
        link,client,goals=self.ready()
        result=client.move_pose({str(k):v for k,v in goals.items()},60,3,lambda:False,lambda _:None)
        sent=[r for r in link.calls if r['T']==550]
        self.assertEqual(len(sent),1)
        self.assertEqual(sent[0]['targets'],[goals[i] for i in IDS])
        self.assertEqual(sent[0]['acceleration'],3)
        self.assertEqual(result['pose_reason'],'pose_arrived')
        self.assertNotIn(552,[r['T'] for r in link.calls])

    def test_cancel_after_start_sends_single_measured_stop(self):
        link,client,goals=self.ready();cancelled=False
        def observe(value):
            nonlocal cancelled
            if value.get('pose_active'):cancelled=True
        with self.assertRaises(ContinuousCancelled):
            client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:cancelled,observe)
        self.assertEqual(sum(r['T']==552 for r in link.calls),1)
        self.assertTrue(client.snapshot['pose_stop_verified'])
        self.assertTrue(all(m['torque_enabled_raw']==1 for m in link.value['servos']))

    def test_soft_limits_and_settings_rejected_before_any_query(self):
        for key,value in ((14,500),(15,600),(1,3151)):
            link,client,goals=self.ready();before=len(link.calls);goals[key]=value
            with self.assertRaises(DeviceError):client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:False,lambda _:None)
            self.assertEqual(len(link.calls),before)

    def test_eeprom_intersection_rejected_before_target_write(self):
        link,client,goals=self.ready()
        link.value['servos'][3]['min_ticks']=2200;goals[14]=2199
        with self.assertRaises(DeviceError):client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:False,lambda _:None)
        self.assertNotIn(550,[r['T'] for r in link.calls])

    def test_cancel_on_preflight_feedback_prevents_start(self):
        link,client,goals=self.ready();cancelled=False
        def rewrite(request,result):
            nonlocal cancelled
            if request['T']==520:cancelled=True
        link.rewrite=rewrite
        with self.assertRaises(ContinuousCancelled):client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:cancelled,lambda _:None)
        self.assertNotIn(550,[r['T'] for r in link.calls])

    def test_lost_start_reply_never_repeats_target_and_attempts_one_stop(self):
        link,client,goals=self.ready()
        link.raise_on=550
        with self.assertRaises(DeviceError):client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:False,lambda _:None)
        self.assertEqual(sum(r['T']==550 for r in link.calls),1)
        self.assertEqual(sum(r['T']==552 for r in link.calls),1)

    def test_lost_stop_reply_never_retries_stop(self):
        link,client,goals=self.ready();link.raise_on=552
        with self.assertRaises(DeviceError):
            client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:link.value['pose_active'],lambda _:None)
        self.assertEqual(sum(r['T']==550 for r in link.calls),1)
        self.assertEqual(sum(r['T']==552 for r in link.calls),1)

    def test_corrupt_capability_is_rejected_for_exact_new_build(self):
        for key,value in (('automatic_saved_home',True),('pose_watchdog_ms',501),
                          ('pose_tolerance_ticks',9),('pose_control_policy','unknown')):
            with self.subTest(key=key):
                link=PoseLink();link.rewrite=lambda request,result:result.update({key:value})
                client=FirmwareClient(link)
                with self.assertRaises(DeviceError):client.handshake()
                self.assertFalse(client.pose_control_supported)

    def test_no_range_grant_no_pose_mutation(self):
        link,client,goals=self.ready();client.manual_range_confirmed=False
        with self.assertRaises(DeviceError):client.move_pose({str(k):v for k,v in goals.items()},60,5,lambda:False,lambda _:None)
        self.assertNotIn(550,[r['T'] for r in link.calls])

    def test_pose_requires_exact_string_servo_id_keys(self):
        link,client,goals=self.ready();before=len(link.calls)
        wrong={str(k):v for k,v in goals.items()};wrong['99']=wrong.pop('1')
        for invalid in (goals,wrong):
            with self.assertRaises(DeviceError):client.move_pose(invalid,60,5,lambda:False,lambda _:None)
        self.assertEqual(len(link.calls),before)


class PoseTransportTests(unittest.TestCase):
    def test_default_has_no_pose_or_acceleration_capability(self):
        client = FirmwareClient(FakeLink())
        self.assertFalse(client.pose_control_supported)
        self.assertFalse(client.pose_acceleration_supported)

    def test_known_legacy_firmware_does_not_claim_sync_pose(self):
        link = FakeLink()
        client = FirmwareClient(link)
        result = client.handshake()
        self.assertFalse(result['pose_control_supported'])
        self.assertFalse(result['pose_acceleration_supported'])
        self.assertFalse(result['automatic_saved_home'])
        self.assertIn('synchronized', client.pose_control_reason)

    def test_legacy_advertisement_cannot_enable_unimplemented_protocol(self):
        link = FakeLink()
        link.rewrite = lambda request, reply: reply.update(
            pose_control_supported=True, pose_acceleration_supported=True,
            pose_control_policy='sync_absolute_targets-v1', automatic_saved_home=False)
        client = FirmwareClient(link)
        self.assertFalse(client.handshake()['pose_control_supported'])
        self.assertFalse(client.pose_control_supported)

    def test_startup_board_reports_actual_autohome_policy(self):
        link = StartupLink()
        client = FirmwareClient(link)
        result = client.handshake()
        self.assertTrue(result['automatic_saved_home'])
        self.assertEqual(result['startup_home_policy'], 'voltage_cycle_full_target-v1')
        self.assertFalse(result['pose_control_supported'])
        self.assertEqual([c['T'] for c in link.calls], [510])

    def test_pose_request_never_falls_back_to_discrete_or_continuous_motion(self):
        link = FakeLink()
        client = FirmwareClient(link)
        client.handshake()
        positions = {m['id']: m['position_ticks'] for m in link.value['servos']}
        before = deepcopy(link.value)
        progress = []
        with self.assertRaisesRegex(DeviceError, 'synchronized'):
            client.move_pose(positions, 40, 5, lambda: False, progress.append)
        self.assertEqual([c['T'] for c in link.calls], [510])
        self.assertEqual(link.value, before)
        self.assertEqual(progress, [])

    def test_pose_without_handshake_has_no_io(self):
        link = FakeLink()
        client = FirmwareClient(link)
        with self.assertRaises(DeviceError):
            client.move_pose({}, 40, 5, lambda: False, lambda _: None)
        self.assertEqual(link.calls, [])

    def test_closed_pose_has_no_io_or_torque_mutation(self):
        link = FakeLink()
        client = FirmwareClient(link)
        client.handshake()
        client.close()
        with self.assertRaises(DeviceError):
            client.move_pose({}, 40, 5, lambda: False, lambda _: None)
        self.assertEqual([c['T'] for c in link.calls], [510])
        self.assertTrue(all(m['torque_enabled_raw'] == 1 for m in link.value['servos']))

    def test_cancelled_pose_is_cancelled_without_serial_query(self):
        link = FakeLink()
        client = FirmwareClient(link)
        with self.assertRaisesRegex(DeviceError, 'cancelled'):
            client.move_pose({}, 40, 5, lambda: True, lambda _: None)
        self.assertEqual(link.calls, [])

    def test_unknown_new_build_does_not_become_supported_by_advertisement(self):
        link = FakeLink()
        link.rewrite = lambda request, reply: reply.update(
            build='roarm-servo-console-0.3.99', pose_control_supported=True)
        client = FirmwareClient(link)
        with self.assertRaisesRegex(DeviceError, 'Unsupported'):
            client.handshake()
        self.assertFalse(client.pose_control_supported)
        self.assertEqual([c['T'] for c in link.calls], [510])

    def test_failed_rehandshake_clears_all_pose_admission(self):
        link = FakeLink()
        client = FirmwareClient(link)
        client.handshake()
        client.pose_control_supported = True
        client.pose_acceleration_supported = True
        client.automatic_saved_home = True
        link.raise_on = 510
        with self.assertRaises(DeviceError):
            client.handshake()
        self.assertFalse(client.pose_control_supported)
        self.assertFalse(client.pose_acceleration_supported)
        self.assertIsNone(client.automatic_saved_home)


if __name__ == '__main__':
    unittest.main()
