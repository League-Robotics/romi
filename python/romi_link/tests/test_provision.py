import pytest

from romi_link import provision
from romi_link.provision import main, random_uid
from romi_link_fakepeer import FakePeer


def test_random_uid_is_nonzero_32_bit():
    for _ in range(200):
        assert 0 < random_uid() <= 0xFFFFFFFF


def test_provision_with_explicit_uid_confirms(capsys):
    peer = FakePeer("usb")
    peer.auto_tlm_period = 0.02
    rc = main(["--port", "fake", "--name", "robot-7", "--uid", "deadbeef", "--timeout", "3"],
              transports={"usb": peer})
    assert rc == 0
    assert (peer.uid, peer.device_name) == (0xDEADBEEF, "robot-7")
    assert "identity confirmed" in capsys.readouterr().out


def test_provision_generates_uid_when_absent():
    peer = FakePeer("usb", uid=1)
    peer.auto_tlm_period = 0.02
    rc = main(["--port", "fake", "--name", "bot", "--timeout", "3"], transports={"usb": peer})
    assert rc == 0 and peer.uid != 1 and 0 < peer.uid <= 0xFFFFFFFF


def test_provision_fails_when_readback_differs(capsys):
    peer = FakePeer("usb")
    peer.auto_tlm_period = 0.02

    real = peer._process

    def lying(message):
        status = real(message)
        peer.device_name = "oldname"  # EEPROM write did not stick
        return status
    peer._process = lying
    rc = main(["--port", "fake", "--name", "newname", "--uid", "1", "--timeout", "3"],
              transports={"usb": peer})
    assert rc == 1
    assert "verification failed" in capsys.readouterr().err


def test_provision_no_robot(capsys):
    peer = FakePeer("usb", answers_hello=False)
    rc = main(["--port", "fake", "--name", "bot", "--timeout", "0.5"], transports={"usb": peer})
    assert rc == 1
    assert "no ROMI robot" in capsys.readouterr().err


@pytest.mark.parametrize("name", ["", "x" * 17, "a:b", "café"])
def test_bad_names_rejected(name):
    with pytest.raises(SystemExit):
        main(["--port", "p", "--name", name])


def test_docs_mention_romi_base_must_be_stopped():
    assert "romi_base" in provision.__doc__ and "stopped" in provision.__doc__
