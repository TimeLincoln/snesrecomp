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

CODE = "A912AAE88D001060"        # LDA #$12; TAX; INX; STA $1000; RTS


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
    c = _emit("A9128D001060")                                        # LDA #; STA; RTS: a run of one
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
