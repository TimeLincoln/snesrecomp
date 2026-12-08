"""A call whose callee exit the analysis could not prove (--unproven-calls) is a balanced call into the interpreter on the
C stack, closed with an ack: the PC it returned to and the M/X it left. A normal ack continues in the same C frame; any
other ack leaves through the interpreter unwind. Without the site in the set the emission is the ordinary call."""
from pathlib import Path
import shutil
import subprocess

import pytest
from _helpers import make_lorom_bank0
from v2 import codegen
from v2.emit_function import emit_function

ROOT = Path(__file__).resolve().parents[2]


def _emit(rom, sites, **kw):
    saved = codegen._UNPROVEN_CALL_SITES
    try:
        codegen.set_unproven_call_sites(sites)
        return emit_function(rom, bank=0, start=0x8000, entry_m=1, entry_x=1, **kw)
    finally:
        codegen.set_unproven_call_sites(saved)


def _rom():
    return make_lorom_bank0({0x8000: bytes([0x20, 0x00, 0x90,          # JSR $9000 (callee exit unknown)
                                            0x22, 0x00, 0x90, 0x01,    # JSL $019000
                                            0x60])})


def test_unproven_sites_get_an_ack_others_do_not():
    plain = _emit(_rom(), set())
    assert '_ack_pc' not in plain
    acked = _emit(_rom(), {0x008000, 0x008003})
    assert acked.count('uint32 _ack_pc = 0xFFFFFFFFu;') == 2
    assert acked.count('interp_bridge_lle_yield_unwind(cpu, (((uint32)cpu->PB << 16) | 0x8003u))') >= 1   # JSR continuation
    assert acked.count('interp_bridge_lle_yield_unwind(cpu, (((uint32)cpu->PB << 16) | 0x8007u))') >= 1   # JSL continuation
    assert '2, &_ack_pc)' in acked and '3, &_ack_pc)' in acked
    only_jsr = _emit(_rom(), {0x008000})
    assert only_jsr.count('uint32 _ack_pc = 0xFFFFFFFFu;') == 1


def test_call_into_work_ram_is_an_acked_call_into_the_interpreter():
    """JSR/JSL into work RAM (code the game builds at run time) is neither skipped as a non-code target nor handed off:
    the interpreter runs it as a balanced call and the ack guards the continuation, with no site in the unproven set."""
    rom = make_lorom_bank0({0x8000: bytes([0x22, 0xE9, 0x4E, 0x7E,    # JSL $7E4EE9
                                           0x20, 0x00, 0x03,          # JSR $0300 (low-RAM mirror)
                                           0x60])})
    text = _emit(rom, set())
    assert 'skipped' not in text
    assert text.count('uint32 _ack_pc = 0xFFFFFFFFu;') == 2
    assert '3, &_ack_pc)' in text and '2, &_ack_pc)' in text
    assert 'interp_tier_run_call_frame(cpu, 0x7e4ee9u, 0x008000u, 3, &_ack_pc)' in text
    assert '| 0x0300u), 0x008004u, 2, &_ack_pc)' in text
    # a ROM target in the same shape stays the ordinary, un-acked call
    assert '_ack_pc' not in _emit(_rom(), set())


def test_ack_contract_executes(tmp_path):
    """Compile the ack text with stand-ins for the two runtime calls: a normal ack falls through, a different return PC or
    other widths leave through the unwind, and in a chain of two acked calls the first unwind ends the function."""
    cc = shutil.which('gcc') or shutil.which('cc')
    if cc is None:
        pytest.skip('C11 compiler unavailable')
    from v2.ir import Call
    ack_only = [codegen._emit_ack(Call(target=0x9000, long=False, entry_m=1, entry_x=1, source_pc24=0x008000)),
                codegen._emit_ack(Call(target=0x019000, long=True, entry_m=1, entry_x=1, source_pc24=0x008003))]
    harness = r'''
#include <stdint.h>
#include <stdio.h>
typedef uint32_t uint32;
typedef struct { uint8_t m_flag, x_flag, PB; } CpuState;
typedef int RecompReturn;
static int unwound_to = -1;
static int cpu_dispatch_pc_matches(uint32_t a, uint32_t b) { return (a & 0xFFFFFF) == (b & 0xFFFFFF); }
static RecompReturn interp_bridge_lle_yield_unwind(CpuState *cpu, uint32_t pc) { (void)cpu; unwound_to = (int)pc; return 99; }
/* Two acked calls in a row; the callee of each is scripted by (_ack_pc, widths) through globals. */
static uint32_t s_ret_pc[2]; static uint8_t s_m[2], s_x[2];
static RecompReturn fn(CpuState *cpu, int *reached) {
  uint32_t _ack_pc = s_ret_pc[0]; cpu->m_flag = s_m[0]; cpu->x_flag = s_x[0];
  ''' + '\n'.join(ack_only[0]) + r'''
  *reached = 1;
  _ack_pc = s_ret_pc[1]; cpu->m_flag = s_m[1]; cpu->x_flag = s_x[1];
  ''' + '\n'.join(ack_only[1]) + r'''
  *reached = 2;
  return 0;
}
static int run(uint32_t p0, uint8_t m0, uint8_t x0, uint32_t p1, uint8_t m1, uint8_t x1, int *reached) {
  CpuState c = { 1, 1, 0 };
  s_ret_pc[0] = p0; s_m[0] = m0; s_x[0] = x0; s_ret_pc[1] = p1; s_m[1] = m1; s_x[1] = x1;
  unwound_to = -1; *reached = 0;
  RecompReturn r = fn(&c, reached);
  return r == 99 ? unwound_to : -1;
}
int main(void) {
  int reached;
  /* normal acks (PC as predicted, or no interpreter PC at all: a compiled callee), same widths: continues to the end */
  if (run(0x8003, 1, 1, 0xFFFFFFFFu, 1, 1, &reached) != -1 || reached != 2) return 1;
  /* diverted: the callee returned somewhere else; the function ends at the first ack, no second call is made */
  if (run(0x8123, 1, 1, 0x8007, 1, 1, &reached) != 0x8003 || reached != 0) return 2;
  /* diverted by widths (the callee left M clear) */
  if (run(0xFFFFFFFFu, 0, 1, 0x8007, 1, 1, &reached) != 0x8003 || reached != 0) return 3;
  /* nested: the first ack holds, the second is diverted by the index width */
  if (run(0x8003, 1, 1, 0x8007, 1, 0, &reached) != 0x8007 || reached != 1) return 4;
  return 0;
}
'''
    src = tmp_path / 'ack.c'
    src.write_text(harness, encoding='utf-8')
    exe = tmp_path / 'ack.exe'
    subprocess.run([cc, '-std=c11', '-O1', '-Wall', '-Wextra', '-Wno-unused', str(src), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, f'ack scenario {result.returncode} failed'
