"""Connection display and foreign-protocol regressions; no device is opened."""
import json
from pathlib import Path
import shutil
import tempfile
import threading
import unittest

from backend.control import ControlService
from backend.transport import DeviceError, SerialLink

ROOT=Path(__file__).resolve().parents[1]


class ConnectionStateTests(unittest.TestCase):
    def test_unidentified_board_is_not_reported_as_unsupported(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            shutil.copytree(ROOT/'profiles',root/'profiles')
            service=ControlService(root)
            service.command('mode',{'mode':'hardware'})
            try:
                status=service.status()
                self.assertFalse(status['capabilities_known'])
                self.assertIn('尚未',status['angle_control']['reason'])
                self.assertNotIn('固件未声明',status['angle_control']['reason'])
                self.assertNotIn('自动 HOME 未修改',status['angle_control']['reason'])
            finally:
                service.shutdown()

    def test_foreign_protocol_reply_reports_mismatch_without_retry(self):
        for response in ({'protocol':'arm-rebuild/1','ok':False},
                         {'seq':0,'ok':False,'error':'invalid_request','status':{'protocol':'arm-rebuild/1'}}):
            with self.subTest(response=response):
                self.check_foreign_reply(response)

    def check_foreign_reply(self,response):
        class MemorySerial:
            write_timeout=.5
            in_waiting=0
            def __init__(self):
                self.pending=(json.dumps(response)+'\n').encode()
                self.writes=[]
            def write(self,data):
                self.writes.append(data)
                return len(data)
            def read(self,count):
                result=self.pending
                self.pending=b''
                return result
        link=object.__new__(SerialLink)
        link.serial=MemorySerial()
        link.closed=False
        link._lock=threading.Lock()
        with self.assertRaisesRegex(DeviceError,'protocol mismatch'):
            link.exchange({'T':510,'req':1},timeout=.02)
        self.assertEqual(len(link.serial.writes),1)
        self.assertEqual(json.loads(link.serial.writes[0])['T'],510)
