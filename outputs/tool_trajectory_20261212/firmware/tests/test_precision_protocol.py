"""New HOME/stop wire contract through the production C++ protocol, offline only."""
import unittest
import test_terminal_protocol as legacy

HOME=legacy.HOME

HOME_HASH='636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b'


class PrecisionProtocolTests(unittest.TestCase):
    max_reply=0
    setUpClass=classmethod(legacy.ProtocolTest.setUpClass.__func__)
    tearDownClass=classmethod(legacy.ProtocolTest.tearDownClass.__func__)
    setUp=legacy.ProtocolTest.setUp
    tearDown=legacy.ProtocolTest.tearDown
    request=legacy.ProtocolTest.request
    connect=legacy.ProtocolTest.connect
    sim=legacy.ProtocolTest.sim
    acquire=legacy.ProtocolTest.acquire

    def home(self,**overrides):
        fields=dict(confirm=True,workspace_clear=True,physical_stop_ready=True,expected_home_hash=HOME_HASH)
        fields.update(overrides)
        return self.request('home_feedback',**fields)

    def test_requires_session_and_exact_saved_home_identity(self):
        self.assertEqual(self.home()['error'],'session_mismatch')
        self.connect()
        before=self.request('status')['status']['target_writes']
        self.assertEqual(self.home(expected_home_hash='0'*64)['error'],'home_identity_mismatch')
        self.assertEqual(self.home(confirm=False)['error'],'confirmation_required')
        self.assertEqual(self.request('status')['status']['target_writes'],before)

    def test_explicit_home_rejects_offsets_and_nonbool_permission(self):
        self.connect()
        self.assertEqual(self.home(compensation_ticks=0)['error'],'home_host_compensation_forbidden')
        self.assertEqual(self.home(targets=HOME)['error'],'home_target_override_forbidden')
        self.assertEqual(self.home(empty_gripper_free_motion=1)['error'],'invalid_empty_gripper_free_motion')
        self.assertEqual(self.home(speed=60)['error'],'home_profile_requires_40_2')
        self.assertEqual(self.home(acceleration=True)['error'],'home_profile_requires_40_2')

    def test_home_feedback_preserves_original_and_counts_two_internal_updates(self):
        self.connect()
        start=[h+100 for h in HOME];start[2]=HOME[2]-100
        self.sim(positions=start,samples=5)
        reply=self.home();self.assertTrue(reply['ok'],reply.get('error'))
        s=reply['status'];h=s['home_feedback'];original=(h['original_motion_since'],h['original_deadline_ms'])
        self.assertEqual(h['policy_id'],'bounded-home-feedback-40-2-v1')
        self.assertEqual(s['board_compensation']['requested_targets'],HOME)
        self.assertEqual(s['board_compensation']['source_mode'],'home_feedback')
        count=0
        for _ in range(55):
            drive=s['board_compensation']['command_targets']
            # Independent simple model: actual = drive +25 for decreasing
            # axes, drive -25 for the increasing shoulder follower.
            positions=[v+25 for v in drive];positions[2]=drive[2]-25
            s=self.sim(positions=positions,samples=1)
            self.assertFalse(s['fault_active'],s.get('reason'))
            self.assertEqual((s['home_feedback']['original_motion_since'],s['home_feedback']['original_deadline_ms']),original)
            count=s['home_feedback']['trim_count']
            self.assertEqual(s['target_writes'],1+count)
            if s['reached']:break
        self.assertEqual(count,2)
        self.assertTrue(s['reached'])
        self.assertTrue(all(abs(v-goal)<=8 for v,goal in zip(s['positions'],HOME)))
        self.assertEqual(s['board_compensation']['requested_targets'][1:3],[2040,2049])

    def test_home_cancel_has_frozen_drive_and_no_more_trim(self):
        self.connect();start=[h+100 for h in HOME];start[2]=HOME[2]-100
        self.sim(positions=start,samples=5);self.assertTrue(self.home()['ok'])
        s=self.request('cancel')['status'];writes=s['target_writes']
        self.assertFalse(s['home_feedback']['active'])
        s=self.sim(samples=10)
        self.assertEqual(s['target_writes'],writes)
        self.assertTrue(s['stop_evidence']['verified'])

    def test_stop_exports_reference_and_verified_residual(self):
        self.acquire()
        self.assertTrue(self.request('press',axis='base',direction=1,speed=40,acceleration=2)['ok'])
        s=self.request('release')['status'];self.assertTrue(s['stop_evidence']['active'])
        self.assertFalse(s['stop_evidence']['verified'])
        s=self.sim(samples=7)
        stop=s['stop_evidence']
        self.assertEqual(stop['policy_id'],'fresh-position-hold-v1')
        self.assertTrue(stop['verified'])
        self.assertGreaterEqual(stop['stable_frames'],3)
        self.assertTrue(all(abs(stop['residual_ticks'][i])<=8 for i in range(6) if stop['mask']&(1<<i)))

    def test_home_fault_status_keeps_complete_bounded_evidence(self):
        self.connect();start=[h+100 for h in HOME];start[2]=HOME[2]-100
        self.sim(positions=start,samples=5);self.assertTrue(self.home()['ok'])
        errors=[0]*6;errors[3]=1
        reply=self.request('sim',_sim=dict(errors=errors,samples=1))
        self.assertTrue(reply['ok'],reply.get('error'))
        s=reply['status'];self.assertTrue(s['fault_active'])
        self.assertEqual(s['fault']['target'],HOME)
        self.assertEqual(s['fault']['home_feedback']['policy_id'],'bounded-home-feedback-40-2-v1')

    def test_failed_stop_has_bounded_current_and_captured_reference(self):
        self.acquire()
        self.assertTrue(self.request('press',axis='base',direction=1,speed=40,acceleration=2)['ok'])
        self.request('release')
        positions=HOME.copy();positions[0]+=12
        for _ in range(30):
            s=self.sim(positions=positions,samples=2)
            if s['fault_active']:break
            self.request('heartbeat')
        self.assertTrue(s['fault_active'])
        self.assertFalse(s['stop_evidence']['verified'])
        self.assertEqual(s['fault']['stop_evidence']['residual_ticks'][0],12)
        self.assertEqual(s['fault']['stop_evidence']['reference_goal'][0],HOME[0])

    def test_failed_stop_after_axis_feedback_keeps_fault_query_available(self):
        self.acquire()
        self.assertTrue(self.request('move_axis_feedback',axis='elbow',target=2040,speed=40,acceleration=2)['ok'])
        self.request('release')
        positions=HOME.copy();positions[3]+=12
        for _ in range(30):
            reply=self.request('sim',_sim=dict(positions=positions,samples=2))
            if not reply['ok']:
                self.assertEqual(reply['error'],'terminal_reply_too_large')
                self.assertTrue(reply['command_may_have_executed'])
                event=self.request('fault_event',event_id=reply['fault_event_id'])
                self.assertTrue(event['ok'])
                self.assertEqual(event['evidence']['reason'],'stop_unverified')
                return
            if reply['status']['fault_active']:
                self.assertFalse(reply['status']['stop_evidence']['verified'])
                return
            self.request('heartbeat')
        self.fail('Stop must fail within its unchanged deadline')


if __name__=='__main__':unittest.main(verbosity=2)
