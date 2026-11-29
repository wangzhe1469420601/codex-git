"""The completion verifier must only read and reject any mismatch."""
import hashlib
import unittest
from verify_written_image import verify_flash

class Flash:
    def __init__(self,data):self.data=data;self.calls=[]
    def read_flash(self,start,size):self.calls.append(('read',start,size));return self.data[start:start+size]
    def flash_md5sum(self,start,size):self.calls.append(('checksum',start,size));return hashlib.md5(self.data[start:start+size]).hexdigest()

class VerificationTests(unittest.TestCase):
    def setUp(self):
        self.old=bytes(range(256))*40;self.image=b'reviewed image'*40
        self.layout=dict(write_offset=4096,erase_covered_bytes=4096)
        self.expected=self.old[:4096]+self.image+b'\xff'*(4096-len(self.image))+self.old[8192:]
    def test_exact_application_and_outside_regions(self):
        flash=Flash(self.expected);report={};verify_flash(flash,self.old,self.image,self.layout,report)
        self.assertTrue(report['readback_verified'] and report['outside_app_unchanged'])
        self.assertEqual(flash.calls,[('read',4096,4096),('checksum',0,4096),('checksum',8192,2048)])
    def test_application_mismatch_stops_before_outside_checks(self):
        flash=Flash(self.old)
        with self.assertRaisesRegex(RuntimeError,'Application'):verify_flash(flash,self.old,self.image,self.layout,{})
        self.assertEqual(len(flash.calls),1)
    def test_each_outside_mismatch_rejected(self):
        for index in (0,8192):
            data=bytearray(self.expected);data[index]^=1;flash=Flash(bytes(data));report={}
            with self.assertRaisesRegex(RuntimeError,'Outside-app'):verify_flash(flash,self.old,self.image,self.layout,report)
            self.assertNotIn('outside_app_unchanged',report)
    def test_truncated_read_is_failure_without_retry(self):
        flash=Flash(self.expected[:5000])
        with self.assertRaisesRegex(RuntimeError,'Application'):verify_flash(flash,self.old,self.image,self.layout,{})
        self.assertEqual(len(flash.calls),1)

if __name__=='__main__':unittest.main(verbosity=2)
