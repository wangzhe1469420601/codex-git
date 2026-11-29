"""Native firmware process with logical links; never imports physical transport."""
import json
import os
from pathlib import Path
import queue
import subprocess
import threading
import time

ROOT=Path(__file__).resolve().parent
class Emulator:
    def __init__(self,executable=None):
        env=dict(os.environ)
        env['PATH']=r'C:\Users\admin\Documents\x86_64-8.1.0-release-posix-sjlj-rt_v6-rev0\mingw64\bin'+os.pathsep+env.get('PATH','')
        self.process=subprocess.Popen([str(executable or ROOT/'native_protocol_fixture.exe')],stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True,bufsize=1,env=env,creationflags=subprocess.CREATE_NO_WINDOW)
        self.replies=queue.Queue();self.lock=threading.Lock();self.commands=[];self.history=[];self.fields={}
        self.advance_ms=0;self.clock=time.monotonic();self.drop_command=None
        self.reader=threading.Thread(target=self._read,daemon=True);self.reader.start()
    def _read(self):
        for line in self.process.stdout:self.replies.put(line)
    def link(self):return Link(self)
    def exchange(self,message,timeout):
        with self.lock:
            now=time.monotonic();elapsed=int((now-self.clock)*1000)+self.advance_ms
            self.clock=now;self.advance_ms=0;self.commands.append(message['T'])
            self.process.stdin.write(json.dumps(dict(self.fields,elapsed_ms=elapsed,request=message))+'\n');self.process.stdin.flush()
            reply=json.loads(self.replies.get(timeout=max(timeout,2)))
            self.history.append({key:reply.get(key) for key in ('T','state','reason','bus_writes','startup_home_phase','startup_home_active','startup_target_writes','startup_stop_writes','startup_stop_verified')})
            if self.drop_command==message['T']:
                self.drop_command=None
                from backend.transport import DeviceError
                raise DeviceError('Injected lost native response after command acceptance')
            return reply
    def close(self):
        if self.process.poll() is None:self.process.stdin.close()
        try:self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=3)
        self.reader.join(timeout=1);self.process.stdout.close()

class Link:
    def __init__(self,board):self.board=board;self.closed=False
    def exchange(self,message,timeout=5):
        if self.closed:raise RuntimeError('Logical link closed')
        return self.board.exchange(message,timeout)
    def close(self):self.closed=True
