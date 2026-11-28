"""EEPROM file: created erased, kept across restarts, erased on request."""
import os

from romi_simtools import SimProcess


def test_eeprom_file_persists_across_restarts(romi_sim_binary, tmp_path):
    path = tmp_path / "ee.bin"
    with SimProcess(binary=romi_sim_binary, eeprom=str(path), workdir=tmp_path / "w1") as sim:
        assert path.read_bytes() == b"\xff" * 1024  # created filled with 0xFF
    data = bytearray(path.read_bytes())
    data[0], data[1023] = 0x12, 0xAB  # (the firmware core writes here; ticket 011)
    path.write_bytes(bytes(data))
    with SimProcess(binary=romi_sim_binary, eeprom=str(path), workdir=tmp_path / "w2") as sim:
        sim.reset()  # a power cycle keeps the EEPROM
        assert path.read_bytes()[0] == 0x12
        sim.reset(eeprom=True)
        assert path.read_bytes() == b"\xff" * 1024
    assert os.path.getsize(path) == 1024
