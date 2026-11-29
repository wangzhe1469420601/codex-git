"""Offline plan, fake USB reply guards and fake flash writer; no device access."""
import contextlib
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import zlib

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('deploy_manual_range', ROOT/'host/deploy_manual_range.py')
deploy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(deploy)


class FakeLink:
    def __init__(self, boot=False, **changes):
        self.boot, self.changes, self.calls = boot, changes, []

    def exchange(self, request, timeout):
        self.calls.append(request)
        reply = dict(T=request['T']*10+1, req=request['req'], session=7, token=4, ok=True,
                     build=deploy.BUILD if self.boot else deploy.previous.BUILD,
                     protocol=2, state='waiting_power',
                     home_active=False, bus_writes=0, startup_hold=True, homing=False,
                     readonly_servo_tuning=True, max_step_ticks=10, max_from_start_ticks=32,
                     manual_continuous=True, continuous_active=False, continuous_axis=-1,
                     continuous_direction=0, continuous_reason='inactive',
                     manual_entry_policy='explicit_full_range-v1',manual_fault=None,manual_range_control=True, manual_range_enabled=False,
                     manual_audit_policy='session_boundaries-v1',
                     manual_hold_recovery=True, manual_hold_recovery_policy='preserve_origins-v1',
                     saved_home_request_policy='explicit_held_full_target-v1',saved_home_request_id=0,startup_trigger='power_cycle',previous_startup_diagnostic=None,
                     manual_range_profile='roarm-gripper-a-factory-v1',joint_limits_profile='roarm-observed-20261129-v1',
                     continuous_watchdog_ms=500, continuous_max_speed_ticks_s=100,
                     feedback_valid=False, oled={'status': 'ready', 'error': 'none', 'frames': 1})
        if request['T'] == 520:
            reply.update(ok=False, feedback_valid=False)
        if not self.boot:
            reply['bus_writes']=4
        if request['T'] in (510,520):
            reply.update(homing=True,startup_home=True,startup_home_policy='voltage_cycle_full_target-v1',
                startup_home_active=False,startup_home_phase='waiting_power',continuous_reason='power_off',
                startup_power_off_verified=True,startup_power_mv=0,
                startup_target_writes=0,startup_stop_writes=0,
                startup_diagnostic=dict(bus_settle_ms=0,bus_discarded_bytes=0,fault_snapshot_version=1,health_check=None,fault_sample=None,hold_tolerance_ticks=8,group_near_ticks=24,group_progress_ticks=4,axis_stall_ms=2500,near_stall_max_ms=8000),
                startup_home_profile=dict(valid=True,storage='immutable_app_flash',command_policy='single_full_target',
                    ids=[11,12,13,14,15,1],positions=[2044,2009,2087,2080,2562,2522],speed_ticks_s=80,acceleration_raw=5,
                    record_sha256='40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f',
                    device_profile='8f22315e12d0d0786c645f5725acc77e2c7cb52af734808afddc6694b586f126'))
        reply.update(self.changes)
        return reply


class FakeEsp:
    FLASH_WRITE_SIZE = 1024

    def __init__(self, current, fail=None):
        self.flash = bytearray(current)
        self.fail, self.begins, self.blocks, self.resets = fail, 0, 0, 0

    def flash_set_parameters(self, size):
        assert size == len(self.flash)

    def change_baud(self, baud):
        pass

    def flash_md5sum(self, offset, count):
        if self.fail == 'old_mismatch' or self.fail == 'outside_mismatch' and self.begins:
            return 'incorrect'
        return hashlib.md5(self.flash[offset:offset+count]).hexdigest()

    def flash_defl_begin(self, image_length, compressed_length, offset):
        self.begins += 1
        self.image_length, self.offset = image_length, offset
        self.compressed = b''
        return (compressed_length+self.FLASH_WRITE_SIZE-1)//self.FLASH_WRITE_SIZE

    def flash_defl_block(self, chunk, sequence):
        self.blocks += 1
        if self.fail == 'write':
            raise RuntimeError('Injected flash failure')
        self.compressed += chunk

    def read_flash(self, offset, count):
        image = zlib.decompress(self.compressed)
        assert len(image) == self.image_length
        self.flash[offset:offset+count] = image+b'\xff'*(count-len(image))
        return b'wrong' if self.fail == 'readback' else bytes(self.flash[offset:offset+count])

    def flash_begin(self, size, offset):
        assert size == 0 and offset == 0

    def flash_defl_finish(self, reboot):
        assert reboot is False

    def hard_reset(self):
        self.resets += 1


class DeploymentTests(unittest.TestCase):
    def test_real_esptool_loads_successful_settled_rom_config_without_port_access(self):
        import os
        with patch('serial.Serial',side_effect=AssertionError('Physical serial forbidden')):
            deploy.load_flash_dependencies()
            from esptool import loader
        self.assertEqual(Path(os.environ['ESPTOOL_CFGFILE']),ROOT/'host/settled-rom.cfg')
        self.assertEqual(loader.cfg['custom_reset_sequence'],'D0|R1|D0|W0.1|D1|R0|D1|W0.2|D0|W0.65')
        self.assertEqual(loader.SYNC_TIMEOUT,.75)

    @classmethod
    def setUpClass(cls):
        cls.prepared = deploy.prepare()

    def test_preparation_required_before_execute(self):
        for prepared, restart in [(False, False), (True, False), (False, True)]:
            with self.assertRaises(RuntimeError):
                deploy.require_preparation(True, prepared, restart)
        deploy.require_preparation(True, True, True)
        deploy.require_preparation(False, False, False)

    def test_offline_plan_uses_verified_installed_image_and_only_app(self):
        current, image, plan, rollback, _ = self.prepared
        self.assertEqual(plan['previous_build'], 'roarm-servo-console-0.3.13')
        self.assertEqual(plan['candidate_build'], deploy.BUILD)
        self.assertEqual(plan['image_sha256'], deploy.EXPECTED_IMAGE)
        self.assertEqual(plan['write_offset'], 0x10000)
        self.assertEqual(rollback, current[0x10000:0x10000+plan['erase_covered_bytes']])
        old = (deploy.PREVIOUS/'artifacts/roarm-servo-console-0.3.13.bin').read_bytes()
        self.assertEqual(current[0x10000:0x10000+len(old)], old)
        self.assertLessEqual(plan['erase_covered_bytes'], plan['target']['size'])
        for field in ('bootloader_written', 'partition_table_written', 'nvs_written',
                      'ota_selection_written', 'filesystem_written',
                      'pid_or_deadband_writes', 'deployed'):
            self.assertFalse(plan[field])
        self.assertFalse(plan['motion_limits_changed'])
        self.assertEqual(plan['manual_entry_policy'],'explicit_full_range-v1')
        self.assertFalse(plan['legacy_motion_limits_changed'])
        self.assertEqual(plan['shoulder_elbow_limits'],{'12':[949,3071],'13':[1023,3151],'14':[512,3097]})
        self.assertTrue(plan['wide_range_applies_only_to_explicit_continuous'])
        self.assertFalse(plan['manual_range_defaults_enabled'])

    def test_candidate_and_deployment_evidence_tampering_rejected(self):
        with patch.object(deploy, 'EXPECTED_IMAGE', '0'*64), self.assertRaises(ValueError):
            deploy.prepare()
        original = Path.read_text
        def corrupted(path, *args, **kwargs):
            value = original(path, *args, **kwargs)
            if path == deploy.PREVIOUS/'evidence/deployment-usb-approved-20261129/deployment-report.json':
                data = json.loads(value)
                data['outside_app_unchanged'] = False
                return json.dumps(data)
            return value
        with patch.object(Path, 'read_text', corrupted), self.assertRaises(RuntimeError):
            deploy.prepare()

    def test_default_main_never_opens_devices_or_workbench(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as folder:
            output = Path(folder)/'plan'
            with patch.object(deploy, 'prepare', return_value=self.prepared), \
                 patch.object(deploy.helpers, 'SerialTransport', side_effect=AssertionError('Serial forbidden')), \
                 patch.object(deploy, 'workbench_idle', side_effect=AssertionError('Workbench forbidden')), \
                 patch('sys.argv', ['deploy_manual_range', '--output', str(output)]), \
                 contextlib.redirect_stdout(io.StringIO()):
                deploy.main()
            self.assertTrue((output/'app-only-plan.json').is_file())
            self.assertEqual(len(list(output.iterdir())), 1)

    def test_preflight_is_only_two_reads_and_redacts_identity(self):
        link = FakeLink()
        result = deploy.preflight_usb(link)
        self.assertEqual([c['T'] for c in link.calls], [510, 520])
        for key in ('session', 'token', 'req'):
            self.assertNotIn(key, result)

    def test_wrong_board_power_or_active_state_rejected(self):
        cases = ({'feedback_valid': True}, {'build': 'wrong'}, {'home_active': True},
                 {'state': 'moving'}, {'readonly_servo_tuning': False}, {'max_step_ticks': 32},
                 {'bus_writes': False}, {'oled': {'status': 'unavailable'}},
                 {'continuous_active': True}, {'manual_continuous': False}, {'continuous_watchdog_ms': 499})
        for changes in cases:
            with self.subTest(changes=changes), self.assertRaises(RuntimeError):
                deploy.preflight_usb(FakeLink(**changes))
        link = FakeLink()
        original = link.exchange
        def changed_writes(request, timeout):
            reply = original(request, timeout)
            if request['T'] == 520:
                reply['bus_writes'] = 2
            return reply
        link.exchange = changed_writes
        with self.assertRaises(RuntimeError):
            deploy.preflight_usb(link)

    def test_boot_requires_exact_continuous_caps_idle_oled_and_zero_writes(self):
        result = deploy.verify_usb_boot(FakeLink(boot=True))
        self.assertEqual(result['build'], deploy.BUILD)
        for key in ('session', 'token', 'req'):
            self.assertNotIn(key, result)
        changes = [{'manual_hold_recovery': False}, {'manual_hold_recovery_policy': 'wrong'}, {'manual_range_control': False}, {'manual_range_enabled': True},
                   {'manual_range_enabled': 0}, {'manual_range_profile': 'wrong'}, {'manual_continuous': False}, {'continuous_watchdog_ms': 499},
                   {'continuous_max_speed_ticks_s': 101}, {'continuous_active': True},
                   {'continuous_axis': 0}, {'continuous_direction': True},
                   {'continuous_reason': 'continuous_stopped'}, {'feedback_valid': True},
                   {'readonly_servo_tuning': False}, {'bus_writes': 2}, {'bus_writes': False},
                   {'state': 'ready'}, {'build': 'wrong'}, {'oled': {'status': 'unavailable'}}]
        for value in changes:
            with self.subTest(value=value), self.assertRaises(RuntimeError):
                deploy.verify_usb_boot(FakeLink(boot=True, **value))

    def test_reply_identity_and_command_allowlist(self):
        for changes in ({'req': 1}, {'T': 5201}, {'session': True}, {'session': -1}):
            with self.assertRaises(RuntimeError):
                deploy.exchange(FakeLink(**changes), 510, 17100)
        with self.assertRaises(RuntimeError):
            deploy.exchange(FakeLink(), 510, 17100, session=8)
        for command in (521, 522, 523, 528, 530, 531, 532, 540, 541, 542):
            link = FakeLink()
            with self.assertRaises(RuntimeError):
                deploy.exchange(link, command, 1)
            self.assertEqual(link.calls, [])

    def test_oled_deadline_and_session_change_fail_without_reset(self):
        with patch.object(deploy.time, 'sleep'):
            link = FakeLink(boot=True, oled={'status': 'initializing', 'error': 'none', 'frames': 0})
            with self.assertRaises(RuntimeError):
                deploy.verify_usb_boot(link)
            self.assertEqual(len(link.calls), 20)
            link = FakeLink(boot=True)
            original = link.exchange
            def changed_session(request, timeout):
                reply = original(request, timeout)
                reply['oled']['status'] = 'initializing'
                reply['session'] = len(link.calls)
                return reply
            link.exchange = changed_session
            with self.assertRaises(RuntimeError):
                deploy.verify_usb_boot(link)
            self.assertEqual(len(link.calls), 2)

    def test_app_writer_verifies_and_resets_once(self):
        current, image, plan, _, _ = self.prepared
        esp, report = FakeEsp(current), {}
        with contextlib.redirect_stdout(io.StringIO()):
            deploy.helpers.prior_deployment.execute(esp, current, image, plan, report)
        self.assertEqual(esp.begins, 1)
        self.assertEqual(esp.resets, 1)
        self.assertTrue(report['readback_verified'] and report['outside_app_unchanged'])
        offset, covered = plan['write_offset'], plan['erase_covered_bytes']
        self.assertEqual(esp.flash[:offset], current[:offset])
        self.assertEqual(esp.flash[offset+covered:], current[offset+covered:])

    def test_active_continuous_workbench_blocks_before_open(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as folder:
            app = Path(folder)
            (app/'data').mkdir()
            (app/'data/runtime.json').write_text(json.dumps({'running': True, 'url': 'http://127.0.0.1:9999'}), encoding='utf-8')
            for continuous in ({'active': True}, {'stopping': True}):
                response = io.BytesIO(json.dumps({'result': {'control': {'continuous': continuous}}}).encode())
                with patch.object(deploy, 'APP', app), patch.object(deploy.urllib.request, 'urlopen', return_value=response), self.assertRaises(RuntimeError):
                    deploy.workbench_idle()

    def test_failed_preflight_closes_fake_link_and_records_no_flash(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'evidence') as folder:
            output = Path(folder)/'failed'
            link = FakeLink(build='wrong')
            closed = []
            link.close = lambda: closed.append(True)
            args = ['deploy_manual_range', '--output', str(output), '--execute',
                    '--supported-12v-off-usb-only', '--acknowledge-startup-home-on-power-return']
            with patch.object(deploy, 'prepare', return_value=self.prepared), \
                 patch.object(deploy.helpers, 'SerialTransport', return_value=link), \
                 patch.object(deploy, 'workbench_idle'), patch('sys.argv', args), \
                 contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
                deploy.main()
            report = json.loads((output/'deployment-report.json').read_text(encoding='utf-8'))
            self.assertEqual(closed, [True])
            self.assertFalse(report['flash_may_have_been_modified'])
            self.assertFalse(report['rebooted'])
            self.assertTrue(report['transport_closed'])
            self.assertEqual([c['T'] for c in link.calls], [510])

    def test_missing_dependencies_rejected_before_any_device_access(self):
        with tempfile.TemporaryDirectory() as folder:
            args=['deploy_manual_range','--output',str(Path(folder)/'none'),'--execute',
                  '--supported-12v-off-usb-only','--acknowledge-startup-home-on-power-return']
            with patch('sys.argv',args), patch.object(deploy,'load_flash_dependencies',side_effect=RuntimeError('missing esptool')), \
                 patch.object(deploy.helpers,'SerialTransport',side_effect=AssertionError('Device opened')) as serial, \
                 patch.object(deploy,'prepare') as prepare, self.assertRaisesRegex(RuntimeError,'missing esptool'):
                deploy.main()
            serial.assert_not_called();prepare.assert_not_called()

    def test_voltage_and_profile_are_verified_before_power_return(self):
        with patch.object(deploy.time,'sleep'):
            for changes in ({'startup_power_mv':-1},{'startup_power_off_verified':False},
                            {'startup_home_profile':{}},{'startup_home_active':True},{'startup_target_writes':1}):
                with self.subTest(changes=changes),self.assertRaises(RuntimeError):deploy.verify_usb_boot(FakeLink(boot=True,**changes))

    def test_app_writer_failures_do_not_retry_or_reset(self):
        current, image, plan, _, _ = self.prepared
        for mode in ('old_mismatch', 'write', 'readback', 'outside_mismatch'):
            esp, report = FakeEsp(current, mode), {}
            with self.subTest(mode=mode), contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
                deploy.helpers.prior_deployment.execute(esp, current, image, plan, report)
            self.assertEqual(esp.begins, 0 if mode == 'old_mismatch' else 1)
            self.assertEqual(esp.resets, 0)
            if mode == 'write':
                self.assertEqual(esp.blocks, 1)


if __name__ == '__main__':
    unittest.main()
