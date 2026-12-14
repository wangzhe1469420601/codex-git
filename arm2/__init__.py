import json
from http.client import HTTPConnection
from uuid import uuid4


class Arm:
    def __init__(self, port=8765):
        self.conn = HTTPConnection("127.0.0.1", port, timeout=1)
        self.owner = uuid4().hex

    def call(self, cmd, **fields):
        packet = dict(cmd=cmd, owner=self.owner, id=uuid4().hex, **fields)
        try:
            self.conn.request("POST","/cmd",json.dumps(packet,allow_nan=False),
                              {"Content-Type":"application/json"})
            data = json.loads(self.conn.getresponse().read())
        except Exception:
            self.conn.close()
            raise
        if not data["ok"]:
            raise ValueError(data["error"])
        return data

    def status(self):
        return self.call("status")["state"]

    def result(self, key):
        return self.call("result",request_id=key)

    def home(self):
        return self.call("home")

    def stop(self):
        return self.call("stop")

    def jog(self, j1=0, j2=0, j3=0, j4=0):
        return self.call("jog",v=[j1,j2,j3,j4])

    def jog_tcp(self, vx=0, vy=0, vz=0, frame="B"):
        return self.call("tcp",v=[vx,vy,vz],frame=frame)

    def move_j(self,q):
        return self.call("movej",q=q)

    def move_l(self,pose):
        return self.call("movel",pose=pose)

    def grip(self,tick):
        return self.call("grip",tick=tick)

