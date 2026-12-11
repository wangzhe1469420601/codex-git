"""Production Python client against compiled production C++ API, no serial."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile
import unittest

HERE=Path(__file__).resolve().parent
APP=HERE.parents[3]/'outputs/robot_control/Arm-Studio-1.0'
sys.path.insert(0,str(APP))
from backend.transport import FirmwareClient, ContinuousCancelled


class NativeLink:
    def __init__(self, executable, stall=False):
        self.process=subprocess.Popen([str(executable)]+(['stall'] if stall else []),
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,encoding='utf-8')
        self.calls=[]
    def exchange(self,request,timeout):
        self.calls.append(dict(request))
        self.process.stdin.write(json.dumps(request)+'\n');self.process.stdin.flush()
        return json.loads(self.process.stdout.readline())
    def close(self):
        self.process.stdin.close();self.process.wait(timeout=3);self.process.stdout.close()


class NativeProtocolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory();cls.executable=Path(cls.temp.name)/'pose-board.exe'
        firmware=HERE.parent/'firmware'
        subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-I',str(firmware/'include'),
            '-I',str(firmware/'lib/ArduinoJson/src'),'-I',str(HERE),str(HERE/'native_pose_board.cpp'),
            '-o',str(cls.executable)],check=True,capture_output=True,text=True)
    @classmethod
    def tearDownClass(cls):cls.temp.cleanup()
    def ready(self,stall=False):
        link=NativeLink(self.executable,stall);self.addCleanup(link.close)
        client=FirmwareClient(link);client.handshake();snapshot=client.refresh()
        self.assertEqual(snapshot['bus_writes'],0)
        self.assertEqual(snapshot['state'],'released')
        client.hold();snapshot=client.manual_range_enable()
        return link,client,snapshot
    def test_actual_api_complete_pose_preserves_targets_origins_and_torque(self):
        link,client,snapshot=self.ready()
        origins={m['id']:m['origin_ticks'] for m in snapshot['servos']}
        targets={m['id']:m['position_ticks'] for m in snapshot['servos']}
        targets[11]+=100;targets[12]-=100;targets[13]+=100;targets[14]-=150
        result=client.move_pose({str(k):v for k,v in targets.items()},60,3,lambda:False,lambda _:None)
        self.assertEqual(result['pose_reason'],'pose_arrived')
        self.assertEqual(result['pose_writes'],1)
        self.assertEqual(result['pose_stop_writes'],0)
        for m in result['servos']:
            self.assertEqual(m['goal_ticks'],targets[m['id']])
            self.assertEqual(m['origin_ticks'],origins[m['id']])
            self.assertEqual(m['torque_enabled_raw'],1)
        self.assertEqual(sum(r['T']==550 for r in link.calls),1)
    def test_actual_api_cancel_stops_once_and_keeps_torque(self):
        link,client,snapshot=self.ready(stall=True)
        targets={m['id']:m['position_ticks'] for m in snapshot['servos']};targets[14]-=100
        cancelled=False
        def observe(value):
            nonlocal cancelled
            if value.get('pose_active'):cancelled=True
        with self.assertRaises(ContinuousCancelled):
            client.move_pose({str(k):v for k,v in targets.items()},60,5,lambda:cancelled,observe)
        self.assertTrue(client.snapshot['pose_stop_verified'])
        self.assertEqual(client.snapshot['pose_stop_writes'],1)
        self.assertEqual(sum(r['T']==552 for r in link.calls),1)
        self.assertTrue(all(m['torque_enabled_raw']==1 for m in client.snapshot['servos']))


if __name__=='__main__':unittest.main(verbosity=2)
