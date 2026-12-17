import json
from http.client import HTTPConnection
from uuid import uuid4


class Arm:
    def __init__(self, port=8765):
        self.conn = HTTPConnection("127.0.0.1", port, timeout=1)
        self.owner = uuid4().hex
        self.epoch = None

    def call(self, cmd, **fields):
        if cmd == "stop":
            self.epoch = "stopped"
        if cmd not in ("status","result","stop"):
            if self.epoch is None:
                epoch = self.status()["epoch"]
                if self.epoch is None:
                    self.epoch = epoch
            fields["epoch"] = self.epoch
        conn = HTTPConnection("127.0.0.1",self.conn.port,timeout=1) if cmd=="stop" else self.conn
        packet = dict(cmd=cmd, owner=self.owner, id=uuid4().hex, **fields)
        try:
            conn.request("POST","/cmd",json.dumps(packet,allow_nan=False),
                              {"Content-Type":"application/json"})
            data = json.loads(conn.getresponse().read())
        except Exception:
            conn.close()
            raise
        finally:
            if cmd == "stop":
                conn.close()
        if not data["ok"]:
            raise ValueError(data["error"])
        returned_state = data.get("state")
        if isinstance(returned_state, dict) and returned_state.get("epoch"):
            # Jog, release and stop all rotate or carry the HTTP control
            # epoch. Keep CLI duration loops aligned with the same session
            # semantics as the browser hold controls.
            self.epoch = returned_state["epoch"]
        return data

    def rearm(self):
        state = self.status()
        if state["mode"] != "idle" or state["fault"]:
            raise ValueError("not_idle")
        self.epoch = state["epoch"]

    def status(self):
        return self.call("status")["state"]

    def result(self, key):
        return self.call("result",request_id=key)

    def home(self):
        return self.call("home")

    def stop(self):
        return self.call("stop")

    def release(self):
        """Stop the current Jog while retaining this manual lease."""
        return self.call("release")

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

    def command(self, text):
        return self.call("command", text=text)

    def joint_move(self, q):
        return self.call("joint_move", q=q)

    def cartesian_move(self, target_mm, pitch_deg=0.0):
        return self.call("cartesian_move", target_mm=target_mm, pitch_deg=pitch_deg)

    def teach_record(self, stage, label=None, source_text=None):
        fields = {"stage": stage}
        if label is not None:
            fields["label"] = label
        if source_text is not None:
            fields["source_text"] = source_text
        return self.call("teach_record", **fields)

    def teach_list(self):
        return self.call("teach_list")

    def teach_export(self):
        """Return the append-only teaching records and JSONL export text."""
        return self.call("teach_export")

