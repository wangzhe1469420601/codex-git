"""Offline update plan and preflight/boot guards; no serial access."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('deploy_diagnostics', ROOT/'host/deploy_diagnostics.py')
deploy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(deploy)


class FakeLink:
    def __init__(self, boot=False, **changes):
        self.boot = boot
        self.changes = changes
        self.calls = []

    def exchange(self, request, timeout):
        self.calls.append(request)
        reply = dict(T=request['T']*10+1, req=request['req'], session=7, ok=True,
                     build=deploy.BUILD if self.boot else deploy.previous.BUILD,
                     protocol=2, state='waiting_power' if self.boot else 'fault',
                     home_active=False, bus_writes=0, startup_hold=True, homing=False,
                     readonly_servo_tuning=self.boot, max_step_ticks=10, max_from_start_ticks=32,
                     oled={'status': 'ready', 'frames': 1})
        if request['T'] == 520:
            reply.update(ok=False, feedback_valid=False)
        reply.update(self.changes)
        return reply


class DeploymentTests(unittest.TestCase):
    def test_preparation_required_before_execute(self):
        for prepared, restart in [(False, False), (True, False), (False, True)]:
            with self.assertRaises(RuntimeError):
                deploy.require_preparation(True, prepared, restart)
        deploy.require_preparation(True, True, True)
        deploy.require_preparation(False, False, False)

    def test_offline_plan_uses_verified_oled_image_and_only_app_region(self):
        current, image, plan, rollback, _ = deploy.prepare()
        self.assertEqual(plan['previous_build'], 'roarm-servo-console-0.3.3')
        self.assertEqual(plan['image_sha256'], deploy.EXPECTED_IMAGE)
        self.assertEqual(plan['write_offset'], 0x10000)
        self.assertEqual(rollback, current[0x10000:0x10000+plan['erase_covered_bytes']])
        self.assertLessEqual(plan['erase_covered_bytes'], plan['target']['size'])
        for field in ('bootloader_written', 'partition_table_written', 'nvs_written',
                      'ota_selection_written', 'filesystem_written', 'motion_limits_changed', 'pid_or_deadband_writes'):
            self.assertFalse(plan[field])

    def test_old_board_preflight_is_only_two_reads(self):
        link = FakeLink()
        result = deploy.preflight_usb(link)
        self.assertEqual([c['T'] for c in link.calls], [510, 520])
        self.assertNotIn('session', result)

    def test_powered_servo_or_wrong_board_is_rejected(self):
        for changes in ({'feedback_valid': True}, {'build': 'wrong'}, {'home_active': True}, {'state': 'moving'}):
            with self.assertRaises(RuntimeError):
                deploy.preflight_usb(FakeLink(**changes))

    def test_new_boot_requires_oled_readonly_capability_and_zero_writes(self):
        link = FakeLink(boot=True)
        self.assertEqual(deploy.verify_usb_boot(link)['build'], deploy.BUILD)
        self.assertEqual([c['T'] for c in link.calls], [510])
        for changes in ({'readonly_servo_tuning': False}, {'bus_writes': 2}, {'state': 'ready'},
                        {'build': 'wrong'}, {'oled': {'status': 'unavailable'}}):
            with self.assertRaises(RuntimeError):
                deploy.verify_usb_boot(FakeLink(boot=True, **changes))

    def test_wrong_identity_or_session_is_rejected(self):
        with self.assertRaises(RuntimeError):
            deploy.exchange(FakeLink(req=1), 510, 17100)
        with self.assertRaises(RuntimeError):
            deploy.exchange(FakeLink(), 510, 17100, session=8)


if __name__ == '__main__':
    unittest.main()
