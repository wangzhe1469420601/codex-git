from read_stage1_status import observe


class Transport:
    def __init__(self, lease=False, reject=False):
        self.ops=[]
        self.closed=False
        self.lease,self.reject=lease,reject
    def open(self):
        pass
    def request(self,op):
        self.ops.append(op)
        assert op in ('hello','status')
        if self.reject:
            raise RuntimeError('sequence_replayed')
        return {'stationary':True,'lease':self.lease,'session_id':'must_not_be_saved'}
    def close(self):
        self.closed=True


def test_handshake_then_two_reads_without_control_and_redacted():
    t=Transport()
    result=observe(t,lambda _:None)
    assert t.ops==['hello','status','status']
    assert t.closed and result['read_completed']
    assert all('session_id' not in s for s in result['observations'])


def test_active_lease_does_not_interfere():
    t=Transport(lease=True)
    observe(t,lambda _:None)
    assert t.ops==['hello'] and t.closed


def test_error_closes_without_retry_or_stop():
    t=Transport(reject=True)
    result=observe(t,lambda _:None)
    assert t.ops==['hello'] and t.closed
    assert not result['read_completed']
