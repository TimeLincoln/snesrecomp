"""Block mode (designs/central-queue.md C, Rule 7): runs of no-access instructions get one fast head; insn mode emits none of it."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_region_pacing import _emit  # noqa: E402

from v2 import bus_pattern  # noqa: E402
import pytest  # noqa: E402


@pytest.fixture(autouse=True)
def _consumer_board(monkeypatch):
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: True)

CODE = "A912AAE88F00800060"      # LDA #$12; TAX; INX; STA $008000 (cart ROM space, chip-visible); RTS


def test_insn_mode_has_no_block_head(monkeypatch):
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "insn")
    c = _emit(CODE)
    assert "CpuAotBlkInsn" not in c and "CPU_AOT_BLK_FITS" not in c and "_i:" not in c


def test_block_mode_merges_the_run_and_keeps_the_per_instruction_path(monkeypatch):
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit(CODE)
    assert c.count("cpu_aot_blk_enter(cpu, _bk, 3u)") == 1          # LDA #, TAX, INX: one block; STA and RTS are not members
    assert "goto L_8000_M1X1_i;" in c and "L_8000_M1X1_i:" in c
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "CPU_AOT_BLK_FITS" in head and head.count("cpu->cycles +=") == 1 and "cpu_aot_insn_begin" not in head
    assert "goto L_8004_M1X1;" in head                               # continues at the STA
    assert c.count("cpu_aot_insn_begin") == 6                         # every instruction still has its own block (the STA has two bodies: the compiled-I/O one inside its register guard)


def test_block_mode_leaves_lone_instructions_alone(monkeypatch):
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A9128F00800060")                                      # LDA #; STA long (cart space); RTS: a run of one
    assert "CpuAotBlkInsn" not in c


def test_plain_board_merges_access_members_with_their_io_guard(monkeypatch):
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: False)
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A9128D00108D0110AA8D021060")      # LDA #; STA $1000; STA $1001; TAX; STA $1002; RTS: access members merge
    assert "cpu_aot_blk_enter" not in c and "cpu_aot_pub" not in c
    assert "cpu_aot_blk_mark" in c and "g_cpu_aot_blk_hooks" in c
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "CPU_AOT_BLK_FITS" in head and "may be I/O: its own block" in head and "cpu_write8_paced" in head
    assert "goto L_8002_M1X1;   /* may be I/O" in head                # the second member's guard goes to its own block
    assert head.count("cpu_aot_blk_mark") == 1                       # once, for the last member
    assert "cpu_aot_insn_begin" not in head


def test_plain_board_keeps_static_io_and_flow_out_of_runs(monkeypatch):
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: False)
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A9128D0021A9338D012160")                              # STA $2100 is I/O for sure: not a member
    assert "CPU_AOT_BLK_FITS" not in c or "2100" not in c[c.index("CPU_AOT_BLK_FITS"):c.index("_i:")]


def test_plain_board_merges_stack_ops(monkeypatch):
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: False)
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A9124868AA60")                                        # LDA #; PHA; PLA; TAX; RTS: stack ops are members
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "cpu_trace_stack_op" in head and head.count("cpu->S >= 0x1FFBu") == 2


def test_chip_board_merges_access_members_the_chip_cannot_see(monkeypatch):
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A9128D00108D0110AA8D021060")      # LDA #; STA $1000; STA $1001; TAX; STA $1002; RTS
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "cpu_aot_blk_enter(cpu, _bk, 5u)" in head                       # the stores are members, published as one block
    assert head.count("may be seen by the chip") == 3                      # one test per access member
    assert head.rindex("may be seen by the chip") < head.index("cpu_aot_blk_enter")   # all tested before the block is published
    assert "0x7Eu" in head and head.count("cpu_write8_paced") == 3
    assert "{0x008002u, 0x8Du, 7u, 3u}" in head and "{0x008008u, 0xAAu, 3u, 1u}" in head   # access members carry the flag (mx bit 2)


def test_chip_board_keeps_visible_access_and_changed_registers_out_of_runs(monkeypatch):
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A2058D0010BD0010E8BD00108F00800060")   # LDX #5; STA $1000; LDA $1000,X; INX; LDA $1000,X; STA long $008000; RTS
    # indexed loads can charge a page-cross extra the published pattern does not hold, and a store to cart space is chip-visible:
    # only LDX, STA is a run
    assert c.count("cpu_aot_blk_enter(cpu, _bk, 2u)") == 1 and c.count("cpu_aot_blk_enter") == 1


def test_chip_board_splits_a_run_where_a_guard_reads_a_changed_register(monkeypatch):
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit("A9018D00109D0010E89D00108D021060")     # LDA #1; STA $1000; STA $1000,X; INX; STA $1000,X; STA $1002; RTS
    # the guards are evaluated at the head, before any member ran: the second STA ,X reads an X that INX changed
    runs = [int(x.split("u)")[0]) for x in c.split("cpu_aot_blk_enter(cpu, _bk, ")[1:]]
    assert runs == [4, 2]


def test_heads_carry_the_halt_rules(monkeypatch):
    """Halts and the APU flush do not end a merged block: the log head tests only work-RAM HDMA for a run with accesses; a plain run without
    I/O guards tells the bridge where an HDMA point is (halt prep); one with a guard sends an HDMA point inside to the per-instruction path."""
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    c = _emit(CODE)
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "CPU_AOT_BLK_RAM_HALT" not in head                         # no access member: nothing for an HDMA to touch
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: False)
    c = _emit("A9128D00108D0110AA8D021060")
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "CPU_AOT_BLK_RAM_HALT" in head and "CPU_AOT_BLK_BEAM(cpu" in head and "cpu_aot_blk_halt_prep" not in head   # guards: an HDMA point goes per instruction
    c = _emit("A9123AAAE860")
    head = c[c.index("L_8000_M1X1:"):c.index("L_8000_M1X1_i:")]
    assert "cpu_aot_blk_halt_prep" in head and "CPU_AOT_BLK_RAM_HALT" not in head
