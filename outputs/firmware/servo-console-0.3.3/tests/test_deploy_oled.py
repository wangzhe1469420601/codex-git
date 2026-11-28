"""Offline deployment guards and boot checks. No device is opened."""
from copy import deepcopy
import importlib.util
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('deploy_oled', ROOT/'host/deploy_oled.py')
deploy=importlib.util.module_from_spec(spec)
spec.loader.exec_module(deploy)


class FakeTransport:
    def __init__(self, **changes):
        self.reply=dict(T=5101,req=16000,session=1234,ok=True,build=deploy.BUILD,
                        protocol=2,state='waiting_power',bus_writes=0,homing=False,
                        oled={'status':'ready','frames':1})
        self.reply.update(changes)
        self.calls=[]

    def exchange(self, request, timeout):
        self.calls.append(request)
        return deepcopy(self.reply)


class DeploymentTests(unittest.TestCase):
    def test_requires_both_physical_preparation_and_restart_acknowledgement(self):
        for supported,restart in [(False,False),(True,False),(False,True)]:
            with self.assertRaises(RuntimeError):
                deploy.require_preparation(True,supported,restart)
        deploy.require_preparation(True,True,True)
        deploy.require_preparation(False,False,False)

    def test_offline_plan_preserves_every_byte_outside_application(self):
        current,image,plan,rollback,_=deploy.prepare()
        self.assertEqual(plan['write_offset'],0x10000)
        self.assertEqual(deploy.sha256(image),deploy.EXPECTED_IMAGE)
        self.assertEqual(len(rollback),plan['erase_covered_bytes'])
        offset=plan['write_offset'];covered=plan['erase_covered_bytes']
        self.assertEqual(rollback,current[offset:offset+covered])
        self.assertLessEqual(covered,plan['target']['size'])
        for field in ('bootloader_written','partition_table_written','nvs_written','ota_selection_written','filesystem_written'):
            self.assertIs(plan[field],False)

    def test_usb_boot_requires_display_acknowledged_frame(self):
        link=FakeTransport()
        self.assertEqual(deploy.verify_usb_boot(link)['oled']['frames'],1)
        self.assertEqual([c['T'] for c in link.calls],[510])

    def test_failed_screen_does_not_trigger_hold_or_retry(self):
        link=FakeTransport(oled={'status':'unavailable','frames':0})
        with self.assertRaisesRegex(RuntimeError,'OLED did not acknowledge'):
            deploy.verify_usb_boot(link)
        self.assertEqual(len(link.calls),1)

    def test_servo_write_or_ready_state_is_not_usb_only_success(self):
        for changes in ({'bus_writes':2},{'state':'ready'},{'build':'wrong'},{'protocol':3}):
            with self.assertRaisesRegex(RuntimeError,'USB-only boot'):
                deploy.verify_usb_boot(FakeTransport(**changes))

    def test_mismatched_request_id_or_session_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError,'identity'):
            deploy.exchange(FakeTransport(req=2),510,16000)
        with self.assertRaisesRegex(RuntimeError,'session'):
            deploy.exchange(FakeTransport(),510,16000,999)


if __name__=='__main__':
    unittest.main()
