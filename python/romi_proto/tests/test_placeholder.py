def test_package_imports():
    import romi_proto  # noqa: F401


def test_messages_mirror_protocol_json():
    import json
    from pathlib import Path

    from romi_proto import messages as m

    root = Path(__file__).resolve().parents[3]
    table = json.loads((root / "protocol" / "protocol.json").read_text())
    for frame in table["frames"]:
        cls = m.MESSAGE_TYPES[frame["type"]]
        assert cls.__name__ == frame["py"]
        assert m.MsgType(frame["type"]).name == frame["name"]
