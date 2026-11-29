"""Fault injection for the upgrade workflow; no serial imports or hardware."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import zlib

from pipeline import Bundle, execute, read_json, run_lock, UpgradeError


class Device:
    FLASH_WRITE_SIZE = 32

    def __init__(self, bundle, failure=None, flash=None):
        self.bundle = bundle
        self.failure = failure
        self.flash = bytearray(bundle.current if flash is None else flash)
        self.calls = []
        self.compressed = b''
        self.closed = False

    def open(self, resume):
        self.calls.append(('open', resume))
        if self.failure == 'preflight':
            raise RuntimeError('power is present')
        return None if resume else dict(build='old', startup_power_off_verified=True)

    def connect(self):
        self.calls.append(('connect',))
        if self.failure == 'identity':
            raise RuntimeError('wrong device')

    def change_baud(self, baud):
        self.calls.append(('baud', baud))

    def flash_md5sum(self, start, size):
        self.calls.append(('md5', start, size))
        if self.failure == 'baseline' or self.failure == 'outside' and self.compressed:
            return 'bad'
        return hashlib.md5(self.flash[start:start+size]).hexdigest()

    def read_flash(self, start, size):
        self.calls.append(('read', start, size))
        if self.failure == 'truncated' and start == self.bundle.layout['write_offset']:
            return bytes(self.flash[start:start+size-1])
        if self.failure == 'transport' and start == self.bundle.layout['write_offset']:
            raise RuntimeError('Corrupt data, expected 0x1000 bytes but received 0xa12 bytes')
        return bytes(self.flash[start:start+size])

    def flash_defl_begin(self, length, compressed_length, offset):
        self.calls.append(('write_begin',))
        self.length, self.offset = length, offset
        return (compressed_length+self.FLASH_WRITE_SIZE-1)//self.FLASH_WRITE_SIZE

    def flash_defl_block(self, chunk, sequence):
        self.calls.append(('write_block', sequence))
        if self.failure == 'write':
            raise RuntimeError('lost write acknowledgement')
        self.compressed += chunk
        try:
            data = zlib.decompress(self.compressed)
        except zlib.error:
            return
        covered = self.bundle.layout['erase_covered_bytes']
        self.flash[self.offset:self.offset+covered] = data+b'\xff'*(covered-len(data))

    def hard_reset(self):
        self.calls.append(('reset',))
        if self.failure == 'reset':
            raise RuntimeError('uncertain reset')

    def verify_boot(self):
        self.calls.append(('boot',))
        if self.failure == 'boot':
            raise RuntimeError('wrong build')
        return dict(build=self.bundle.build, bus_writes=0, startup_power_mv=56,
                    oled={'status':'ready'}, session=123, nested={'token':'private'})

    def close(self):
        self.calls.append(('close',))
        if self.failure == 'close':
            raise RuntimeError('close failed')
        self.closed = True


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.run = Path(self.temp.name)/'run'
        current = bytes(range(256))*48
        image = b'candidate image'+bytes(range(256))*2
        self.bundle = Bundle(current, image, dict(write_offset=4096, erase_covered_bytes=4096),
                             {'chip':'fixture'}, '0.3.15', {'source':'bound-source'})

    def execute(self, device, **kwargs):
        return execute(self.bundle, self.run, device, prepared=True, acknowledged=True, **kwargs)

    def test_success_order_low_speed_read_no_full_serial_backup(self):
        device=Device(self.bundle)
        report=self.execute(device)
        self.assertTrue(report['passed'])
        self.assertEqual(sum(c[0]=='write_begin' for c in device.calls),1)
        self.assertNotIn(('read',0,len(self.bundle.current)),device.calls)
        self.assertLess(device.calls.index(('baud',115200)),device.calls.index(('read',4096,4096)))
        self.assertLess(device.calls.index(('md5',8192,4096)),device.calls.index(('reset',)))
        self.assertTrue(device.closed)
        self.assertEqual((self.run/'private-preupdate/full-flash.bin').read_bytes(),self.bundle.current)
        self.assertNotIn('session',report['post_update_state'])
        self.assertNotIn('token',report['post_update_state']['nested'])
        self.assertTrue((self.run/'public/deployment-report.json').is_file())

    def test_explicit_full_backup_download(self):
        device=Device(self.bundle)
        self.assertTrue(self.execute(device,full_backup_read=True)['passed'])
        self.assertIn(('read',0,len(self.bundle.current)),device.calls)

    def test_no_preparation_no_device_access(self):
        device=Device(self.bundle)
        with self.assertRaises(UpgradeError):
            execute(self.bundle,self.run,device)
        self.assertEqual(device.calls,[])

    def test_preflight_identity_baseline_fail_without_write(self):
        for failure in ('preflight','identity','baseline'):
            with self.subTest(failure=failure):
                self.run=Path(self.temp.name)/failure
                device=Device(self.bundle,failure)
                report=self.execute(device)
                self.assertFalse(report['passed'])
                self.assertNotIn(('write_begin',),device.calls)
                self.assertNotIn(('reset',),device.calls)
                self.assertTrue(device.closed)

    def test_partial_write_cannot_resume(self):
        device=Device(self.bundle,'write')
        self.assertFalse(self.execute(device)['passed'])
        self.assertNotIn(('reset',),device.calls)
        second=Device(self.bundle)
        with self.assertRaises(UpgradeError):self.execute(second,resume=True)
        self.assertEqual(second.calls,[])

    def test_truncated_or_transport_read_can_be_completed_without_rewrite(self):
        for failure in ('truncated','transport'):
            with self.subTest(failure=failure):
                self.run=Path(self.temp.name)/failure
                first=Device(self.bundle,failure)
                report=self.execute(first)
                self.assertFalse(report['passed'])
                original=(self.run/'attempts/0001.json').read_bytes()
                second=Device(self.bundle,flash=first.flash)
                report=self.execute(second,resume=True)
                self.assertTrue(report['passed'])
                self.assertFalse(any(c[0].startswith('write_') for c in second.calls))
                self.assertEqual(original,(self.run/'attempts/0001.json').read_bytes())
                self.assertEqual(len(report['attempt_reports']),2)
                self.assertTrue(report['initial_readback_error'])

    def test_readback_mismatch_and_outside_failure_never_reset(self):
        for failure in ('truncated','outside'):
            self.run=Path(self.temp.name)/failure
            device=Device(self.bundle,failure)
            report=self.execute(device)
            self.assertFalse(report['passed'])
            self.assertNotIn(('reset',),device.calls)

    def test_reset_or_boot_failure_cannot_resume(self):
        for failure in ('reset','boot'):
            self.run=Path(self.temp.name)/failure
            first=Device(self.bundle,failure)
            self.assertFalse(self.execute(first)['passed'])
            second=Device(self.bundle,flash=first.flash)
            with self.assertRaises(UpgradeError):self.execute(second,resume=True)
            self.assertEqual(second.calls,[])

    def test_close_failure_is_not_success(self):
        report=self.execute(Device(self.bundle,'close'))
        self.assertFalse(report['passed'])
        self.assertFalse(report['transport_closed'])
        self.assertIsNotNone(report['close_error'])

    def test_run_reuse_and_completed_resume_do_not_open_device(self):
        self.execute(Device(self.bundle))
        for resume in (False,True):
            second=Device(self.bundle)
            with self.assertRaises((UpgradeError,FileExistsError)):
                self.execute(second,resume=resume)
            self.assertEqual(second.calls,[])

    def test_tampered_binding_or_backup_rejects_before_device_open(self):
        first=Device(self.bundle,'transport')
        self.execute(first)
        self.bundle.bindings['source']='changed'
        with self.assertRaises(UpgradeError):self.execute(Device(self.bundle),resume=True)
        self.bundle.bindings['source']='bound-source'
        (self.run/'private-preupdate/full-flash.bin').write_bytes(b'tampered')
        with self.assertRaises(UpgradeError):self.execute(Device(self.bundle),resume=True)

    def test_interrupted_write_state_rejected(self):
        self.execute(Device(self.bundle,'transport'))
        path=self.run/'state.json'
        state=read_json(path);state['write_completed']=False
        path.write_text(json.dumps(state),encoding='utf-8')
        with self.assertRaises(UpgradeError):self.execute(Device(self.bundle),resume=True)

    def test_missing_attempt_after_crash_is_preserved_as_interrupted(self):
        first=Device(self.bundle,'transport');self.execute(first)
        (self.run/'attempts/0001.json').unlink()
        (self.run/'public/attempts/0001.json').unlink()
        path=self.run/'state.json';state=read_json(path)
        state.update(attempt_reports=[],error=None)
        path.write_text(json.dumps(state),encoding='utf-8')
        report=self.execute(Device(self.bundle,flash=first.flash),resume=True)
        self.assertTrue(report['passed'])
        self.assertIn('Interrupted process',read_json(self.run/'attempts/0001.json')['error'])

    def test_concurrent_resume_is_rejected_before_device_access(self):
        first=Device(self.bundle,'transport');self.execute(first)
        second=Device(self.bundle,flash=first.flash)
        with run_lock(self.run):
            with self.assertRaises(UpgradeError):self.execute(second,resume=True)
        self.assertEqual(second.calls,[])

    def test_archive_failure_does_not_report_complete_success(self):
        device=Device(self.bundle)
        with patch('pipeline.export_public',side_effect=OSError('archive unavailable')):
            with self.assertRaises(OSError):self.execute(device)
        state=read_json(self.run/'state.json')
        self.assertTrue(state['usb_boot_verified'])
        self.assertFalse(state['passed'])
        self.assertIn('archive unavailable',state['archive_error'])
        self.assertTrue(device.closed)

    def test_checkpoint_failure_before_write_never_sends_write(self):
        import pipeline
        original=pipeline.write_json
        failed=False
        def save(path,value):
            nonlocal failed
            if not failed and path.name=='state.json' and value['phase']=='write':
                failed=True
                raise OSError('journal unavailable')
            return original(path,value)
        device=Device(self.bundle)
        with patch('pipeline.write_json',side_effect=save):
            self.assertFalse(self.execute(device)['passed'])
        self.assertNotIn(('write_begin',),device.calls)
        self.assertNotIn(('reset',),device.calls)

    def test_crash_after_attempt_saved_recovers_original_failure_reference(self):
        first=Device(self.bundle,'transport');self.execute(first)
        path=self.run/'state.json';state=read_json(path)
        state.update(attempt_reports=[],error=None)
        path.write_text(json.dumps(state),encoding='utf-8')
        report=self.execute(Device(self.bundle,flash=first.flash),resume=True)
        self.assertEqual(report['attempt_reports'],['attempts/0001.json','attempts/0002.json'])
        self.assertIn('Corrupt data',report['initial_readback_error'])

    def test_public_archive_rejects_non_attempt_paths(self):
        import pipeline
        report=self.execute(Device(self.bundle))
        report['attempt_reports']=['private-preupdate/full-flash.bin']
        with self.assertRaises(UpgradeError):pipeline.export_public(self.run,report)
        self.assertFalse((self.run/'public/private-preupdate').exists())


if __name__=='__main__':unittest.main(verbosity=2)
