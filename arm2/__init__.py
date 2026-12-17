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
        if cmd not in ("status", "status_fast", "result", "stop"):
            if cmd != "rearm" and self.epoch == "stopped":
                raise ValueError("stale_control")
            if "epoch" not in fields:
                if self.epoch is None:
                    self.status()
                fields["epoch"] = self.epoch
        conn = self.conn
        if cmd in ("release", "stop", "rearm"):
            # Reacquiring a stationary board needs several full status reads.
            # Keep the independent emergency stop connection short-lived.
            timeout = 10 if cmd == "rearm" else 1
            conn = HTTPConnection("127.0.0.1", self.conn.port, timeout=timeout)
        packet = dict(cmd=cmd, owner=self.owner, id=uuid4().hex, **fields)
        try:
            conn.request("POST","/cmd",json.dumps(packet,allow_nan=False),
                              {"Content-Type":"application/json"})
            data = json.loads(conn.getresponse().read())
        except BaseException:
            if conn is self.conn:
                conn.close()
            raise
        finally:
            if conn is not self.conn:
                conn.close()
        if not data["ok"]:
            raise ValueError(data["error"])
        returned_state = data.get("state")
        if isinstance(returned_state, dict) and returned_state.get("epoch"):
            # Reading status must not revive an old gesture after a stop.
            if cmd == "rearm" or self.epoch is None or (
                    cmd not in ("status", "status_fast", "result", "stop")
                    and fields.get("epoch") == self.epoch):
                self.epoch = returned_state["epoch"]
        return data

    def rearm(self):
        state = self.status()
        if state["fault"]:
            raise ValueError(state["fault"])
        if state["mode"] == "ready":
            return self.call("rearm", epoch=state["epoch"])
        released = (state["mode"] == "manual" and state["lease"] and state["feedback_valid"]
                    and state["verified"] and not state["active"] and not state["owner"])
        if state["mode"] != "idle" and not released:
            raise ValueError("not_idle")
        self.epoch = state["epoch"]
        return {"event": "armed", "state": state}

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

