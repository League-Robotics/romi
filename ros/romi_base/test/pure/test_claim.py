from romi_base.claim import ClaimManager


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make(default=5.0, maximum=20.0):
    c = Clock()
    n = iter(range(1, 100))
    return c, ClaimManager(c, default, maximum, token_factory=lambda: f"tok{next(n)}")


def test_grant_and_state():
    c, m = make()
    r = m.claim("alice")
    assert r.granted and r.token == "tok1" and r.holder == "alice"
    assert r.expires_at == 105.0
    assert m.held and m.owner == "alice"


def test_renew_keeps_token_and_extends():
    c, m = make()
    tok = m.claim("alice").token
    c.t = 103.0
    r = m.claim("alice", token=tok)
    assert r.granted and r.token == tok and r.message == "renewed"
    assert r.expires_at == 108.0


def test_other_claimant_refused_with_holder_named():
    c, m = make()
    m.claim("alice")
    r = m.claim("bob")
    assert not r.granted and r.holder == "alice" and "alice" in r.message
    r = m.claim("bob", token="wrong")
    assert not r.granted


def test_lease_clamped_to_max_and_default_used():
    c, m = make(default=5, maximum=20)
    assert m.claim("a", 1000).expires_at == 120.0
    c2, m2 = make()
    assert m2.claim("a", 0).expires_at == 105.0


def test_lapse_after_lease_and_poll_reports_once():
    c, m = make()
    tok = m.claim("alice").token
    c.t = 104.9
    assert m.check(tok) == (True, "")
    assert m.poll() is False
    c.t = 105.0
    assert m.poll() is True
    assert m.poll() is False
    assert not m.held and m.owner == ""
    ok, why = m.check(tok)
    assert not ok


def test_reclaim_after_lapse_gets_new_token():
    c, m = make()
    old = m.claim("alice").token
    c.t = 200.0
    r = m.claim("bob")
    assert r.granted and r.token != old and r.holder == "bob"
    assert not m.check(old)[0]


def test_renewing_a_lapsed_token_is_refused():
    c, m = make()
    tok = m.claim("alice").token
    c.t = 200.0
    r = m.claim("alice", token=tok)
    assert not r.granted


def test_release():
    c, m = make()
    tok = m.claim("alice").token
    assert m.release("nope")[0] is False
    assert m.release(tok)[0] is True
    assert not m.held
    assert m.release(tok)[0] is False
    assert m.claim("bob").granted


def test_check_and_cmd_vel_gate():
    c, m = make()
    assert m.allow_unclaimed() == (True, "")
    assert not m.check("")[0]            # nothing claimed: tokenless commands refused
    tok = m.claim("alice").token
    assert m.check(tok)[0]
    ok, why = m.check("other")
    assert not ok and "alice" in why
    ok, why = m.allow_unclaimed()
    assert not ok and "alice" in why
    c.t = 500.0
    assert m.allow_unclaimed()[0]
