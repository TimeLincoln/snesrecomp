"""A plain board (no consumer of the S-CPU's cycles) gets no publish statements (designs/central-queue.md): the runtime publishes nothing there."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_region_pacing import _emit  # noqa: E402

from v2 import bus_pattern  # noqa: E402

CODE = "A912AAE88D001060"


def test_plain_board_emits_no_publish_but_keeps_the_instruction_hook():
    c = _emit(CODE)                                   # the test ROM's header says a plain cart
    assert "cpu_aot_pub" not in c
    assert c.count("cpu_aot_insn_begin") == 6          # the instruction hook is the region pacing's, not the queue's (the STA has a second body, compiled I/O)


def test_consumer_board_keeps_them(monkeypatch):
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: True)
    assert "cpu_aot_pub(" in _emit(CODE)


def test_board_rules():
    rom = bytearray(0x10000)
    assert not bus_pattern.board_has_consumer(rom, "lorom")
    rom[0x7FD6] = 0x13                                 # Super FX
    assert bus_pattern.board_has_consumer(rom, "lorom")
    assert bus_pattern.board_has_consumer(rom, "sa1") and bus_pattern.board_has_consumer(rom, "sdd1_exlorom")
