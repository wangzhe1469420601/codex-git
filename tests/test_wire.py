import unittest

from arm2.wire import WireError, WireSession, decode_line, encode_line


class FakeStream:
    def __init__(self):
        self.sent = []
        self.override = {}

    def write(self, raw):
        self.sent.append(decode_line(raw))
        return len(raw)

    def readline(self, limit):
        req = self.sent[-1]
        status = dict(session_id="session", lease=False, protocol="arm-rebuild/1",
                      firmware="2.0.0-rc.9-dev.54-arm2")
        data = dict(p=[2047]*6) if req["op"] == "jog" else dict(status=status)
        return encode_line(dict(seq=req["seq"], ok=True, **data) | self.override)[:limit]


class WireTests(unittest.TestCase):
    def setUp(self):
        self.stream = FakeStream()
        self.client = WireSession(self.stream)

    def test_session(self):
        c = self.client
        c.hello()
        c.begin(confirm=True, workspace_clear=True, physical_stop_ready=True, full_range=True)
        c.heartbeat()
        self.assertEqual(c.jog([1, -2, 0, 40])["p"], [2047]*6)
        c.jog([0]*4)
        self.assertEqual([r["op"] for r in self.stream.sent],
                         ["hello", "begin", "heartbeat", "jog", "stop"])
        self.assertEqual(self.stream.sent[3]["session_id"], "session")
        with self.assertRaises(WireError):
            c.heartbeat()

    def test_bad_reply_clears_session(self):
        self.client.hello()
        self.stream.override = {"seq": 1}
        with self.assertRaisesRegex(WireError, "sequence"):
            self.client.heartbeat()
        self.assertIsNone(self.client.session_id)
        self.stream.override = {}
        self.client.stop()

    def test_invalid(self):
        self.stream.override = dict(ok=False,error="terminal_reply_too_large",
                                    fault_event_id=4,command_may_have_executed=True)
        with self.assertRaises(WireError) as caught:
            self.client.status()
        self.assertTrue(caught.exception.command_may_have_executed)
        self.assertEqual(caught.exception.fault_event_id,4)
        self.stream.sent.clear()
        for line in (b"", b"{}", b"[]\n", b"!\n"):
            with self.assertRaises(WireError):
                decode_line(line)
        for v in ([41]*4, [True]*4, [1]*3):
            with self.assertRaises(ValueError):
                self.client.jog(v)
        self.assertFalse(self.stream.sent)

    def test_board_rejection_keeps_session(self):
        self.client.hello()
        self.stream.override = {"ok": False, "error": "no_lease"}
        with self.assertRaisesRegex(WireError, "no_lease"):
            self.client.status()
        self.assertEqual(self.client.session_id, "session")

    def test_unmatched_rejection_revokes_session(self):
        self.client.hello()
        self.stream.override = {"seq": 1, "ok": False, "error": "no_lease"}
        with self.assertRaisesRegex(WireError, "sequence_mismatch"):
            self.client.fast("poll")
        self.assertIsNone(self.client.session_id)

    def test_trajectory(self):
        self.client.hello()
        self.client.trajectory_begin(1, [2047]*6, 40, 2, 100)
        points = [dict(point_seq=1, t_ms=100, targets=[2047]*6)]
        self.client.trajectory_append(1, points, True)
        self.assertEqual(self.stream.sent[-1]["points"], points)
        with self.assertRaises(ValueError):
            self.client.trajectory_append(1, points*9, False)
