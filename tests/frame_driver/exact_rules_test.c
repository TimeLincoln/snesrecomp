/* The beam frame driver's exact rules (SNESRECOMP_BEAM_EXACT=1) against the
 * real beam (snes.c), with a scripted CPU in place of the bridge: every
 * instruction lasts 8 master clocks and its last cycle 8 (an 8-clock access).
 * DRAM refresh is off here (SNESRECOMP_REFRESH_AT_BEAM=0, the charge is
 * snesrecomp's runtime, not linked); the short line too, so a field is 357,368.
 *
 *  - the field's NMI follows the first instruction whose last cycle starts at
 *    V=225 H=6 or later, and the interrupt sequence costs 62 clocks (a read
 *    at the slow-ROM resume PC, an internal cycle, four pushes and two vector
 *    bytes: cpu_interrupt_entry_clocks);
 *  - an NMI enabled inside vblank, RDNMI still set, fires after the next
 *    instruction, in that field. */
#define main hdma_harness_main
#include "../dma/hdma_timing_test.c"
#undef main
#include "../../runner/src/beam_frame_driver.c"
#include "../../runner/src/beam_frame_driver_state.c"
#include <assert.h>
#include <stdlib.h>
#include "snes_cycles.h"

Snes *g_snes;
/* The driver's state chunk (beam_frame_driver_state.c) is linked in; what it wraps besides the
 * driver's cursor is not exercised here, so the PPU raster and execution-state hooks are stubs. */
bool PpuPixelsRequested(void) { return false; }
size_t ppu_rasterStateSize(void) { return 0; }
bool ppu_rasterStateValid(const void *in, size_t size) { (void)in; return size == 0; }
bool ppu_rasterStateSave(SaveLoadInfo *s) { (void)s; return true; }
bool ppu_rasterStateLoad(SaveLoadInfo *s) { (void)s; return true; }
size_t RtlSnapshotGuestSize(uint32 *version) { *version = 10; return 8; }
size_t RtlExecutionStateSize(void) { return 0; }
bool RtlExecutionStateValid(const void *in, size_t size) { (void)in; return size == 0; }
void RtlSaveExecutionState(SaveLoadInfo *s) { (void)s; }
bool RtlLoadExecutionState(SaveLoadInfo *s) { (void)s; return true; }
size_t RtlSnapshotGuestSizeFor(uint32 v) { (void)v; return 8; }
size_t RtlExecutionStateSizeFor(uint32_t v) { (void)v; return 0; }
bool RtlExecutionStateValidFor(const void *in, size_t size, uint32_t v) { (void)in; (void)v; return size == 0; }
bool RtlLoadExecutionStateFor(SaveLoadInfo *s, uint32_t v) { (void)s; (void)v; return true; }
void RtlApplyExecutionState(void) {}
void RtlStateStreamFail(SaveLoadInfo *s) { (void)s; assert(!"state stream failed"); }
void (*g_interp_bridge_pc_hook)(uint32_t pc24, int m_flag, int x_flag);

void cart_sync_coprocessors(Cart *cart, uint64_t master_clock) { (void)cart; (void)master_clock; }
void cart_catch_up_coprocessors(Cart *cart) { (void)cart; }
int cart_coproc_irq_slow(Cart *cart) { (void)cart; return 0; }
int cx4_irq_pending(const Cx4 *cx4) { (void)cx4; return 0; }
bool sa1_cpu_irq_pending(const Sa1 *sa1) { (void)sa1; return false; }
int cart_link_decide(Cart *cart, uint64_t now, int polled) __attribute__((weak));   /* the two-way queue's consumption (cart.c): the polled line decides here */
int cart_link_decide(Cart *cart, uint64_t now, int polled) { (void)cart; (void)now; return polled; }
uint64_t cart_link_irq_due(const Cart *cart) __attribute__((weak));
uint64_t cart_link_irq_due(const Cart *cart) { (void)cart; return UINT64_MAX; }
void cpu_write8(CpuState *cpu, uint8 bank, uint16 addr, uint8 v) { (void)cpu; (void)bank; (void)addr; (void)v; }
void ppu_runLine(Ppu *ppu, int line) { (void)ppu; (void)line; }
void ppu_rasterBegin(Ppu *ppu) { (void)ppu; }
void ppu_rasterBeginPicture(Ppu *ppu) { (void)ppu; }
bool ppu_rasterReplayReady(void) { return true; }
void ppu_renderRasterLine(Ppu *ppu, int line) { (void)ppu; (void)line; }
void ppu_rasterRenderBegin(Ppu *ppu) { (void)ppu; }
void ppu_rasterRenderEnd(Ppu *ppu) { (void)ppu; }
int ppu_rasterTakeHdmaen(uint8_t *out) { (void)out; return 0; }
void ppu_rasterApplyLine(Ppu *ppu, int line) { (void)ppu; (void)line; }
void snes_refresh_charge(void) {}
void snes_refresh_exempt(void) {}
unsigned snes_last_cycle_clocks(uint32_t pc24, uint32_t next_pc24) { (void)pc24; (void)next_pc24; return 8; }
bool snes_idle_cycle_reads_for_interrupt(uint32_t pc24) { (void)pc24; return false; }
uint32_t cpu_region_speed(uint32_t adr) { return (uint32_t)snes_region_speed(adr, 0); }
uint8 interp_bridge_irq_poll_i(const CpuState *cpu) { return cpu->_flag_I; }
void interp_bridge_irq_poll_reset(void) {}
#define ENTRY 62u

/* The scripted CPU: main-line PCs count up from $808000; the NMI vector reads
 * as 0 (cart_read), and its handler returns at once. */
static uint64_t s_bridge_deadline, s_nmi_at, s_enable_from;
static uint64_t (*s_irq_hook)(void);
static uint32_t s_pc = 0x808000;
static int s_nmis, s_slices;
void interp_bridge_set_master_deadline(uint64_t master_clock) { s_bridge_deadline = master_clock; }
void interp_bridge_set_irq_deadline(uint64_t (*hook)(void)) { s_irq_hook = hook; }
void interp_bridge_set_refresh_inplace_hook(bool (*hook)(uint64_t *next_deadline)) { (void)hook; }
void interp_bridge_set_edge_irq_hook(int (*hook)(uint32_t, uint64_t *, uint32_t *)) { (void)hook; }
int interp_bridge_run_interrupt_nested(CpuState *cpu, uint32_t entry_pc24) { (void)cpu; (void)entry_pc24; return 0; }
int interp_bridge_run_until_quiescent(CpuState *cpu, uint32_t entry_pc24) {
  if (entry_pc24 == 0) {
    /* A handler entered through run_until_quiescent can execute main-line
     * code after RTI: it must not lose either slice observer. */
    assert(g_interp_bridge_pc_hook == record_pc && s_irq_hook == next_irq_latch);
    return 0;
  }
  s_pc = entry_pc24;
  s_slices++;
  while (!s_bridge_deadline || cpu->master_cycles < s_bridge_deadline) {
    if (g_interp_bridge_pc_hook) g_interp_bridge_pc_hook(s_pc, 1, 1);
    /* An instruction that enables NMI ($4200 write) from s_enable_from on. */
    if (s_enable_from && cpu->master_cycles >= s_enable_from) { snes_writeReg(g_snes, 0x4200, 0x80); s_enable_from = 0; }
    cpu->master_cycles += 8;
    s_pc = 0x808000u | ((s_pc + 1u) & 0x7FFFu); /* stays in slow ROM: the entry reads there */
    if (!s_bridge_deadline) break;
  }
  return 0;
}
int interp_bridge_run_interrupt(CpuState *cpu, uint32_t entry_pc24) { (void)cpu; (void)entry_pc24; return 0; }
uint32_t interp_bridge_lle_resume_pc(void) { return s_pc; }
int interp_bridge_lle_took_wai(void) { return 0; }

static void on_nmi(void) { s_nmi_at = g_cpu.master_cycles; s_nmis++; }
static const SnesBeamFrameHooks s_test_hooks = { .nmi_taken = on_nmi };

int main(void) {
  setenv("SNESRECOMP_BEAM_EXACT", "1", 1);
  setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
  setenv("SNESRECOMP_SHORT_LINE", "0", 1);
  static Snes snes;
  static Dma dma;
  static Ppu ppu;
  snes.dma = &dma;
  snes.ppu = &ppu;
  g_snes = &snes;
  g_ppu = &ppu;
  g_interp_apu_driving = 1;
  snes_beam_frame_driver_set_hooks(&s_test_hooks);
  snes_beam_frame_driver_set_position(0x808000, false);

  /* Field 1 from V=225 H=0 at clock 1,000,000, NMI on. */
  const uint64_t f0 = 1000000;
  snes.vPos = 225; snes.hPos = 0; snes.beamMasterLast = f0; g_cpu.master_cycles = f0;
  snes.nmiEnabled = true;
  snes_beam_frame_driver_run_frame();
  assert(s_nmis == 1 && s_nmi_at == f0 + ENTRY);
  assert(g_interp_bridge_pc_hook == NULL && s_irq_hook == NULL);
  const uint64_t f1 = f0 + 357368;
  /* The CPU ran past V=225 to the instruction NMI follows; the next field
   * takes it there, ENTRY clocks later. Instructions start at f0 + ENTRY + 8k. */
  snes_beam_frame_driver_run_frame();
  assert(s_nmis == 2);
  const uint64_t end = s_nmi_at - ENTRY, last_start = end - 8;
  assert(last_start >= f1 + 6 && last_start - 8 < f1 + 6);
  assert((end - (f0 + ENTRY)) % 8 == 0);

  /* NMI off: enabled by an instruction 300 clocks into vblank, it fires after
   * the next instruction, in that field. */
  const uint64_t f2 = f1 + 357368, f3 = f2 + 357368;
  snes_beam_frame_driver_run_frame();   /* field 2: NMI taken at its start, still on */
  assert(s_nmis == 3);
  snes.nmiEnabled = false;              /* the handler turned it off */
  s_enable_from = f3 + 300;
  s_slices = 0;
  snes_beam_frame_driver_run_frame();   /* field 3 starts at f3, NMI off: the late NMI in it */
  /* The watch is an event on the $4200 write, not a one-instruction slice per instruction: the field takes a handful of slices
   * (the old per-instruction watch took ~40 before the write alone), and the hook is off again after it. */
  assert(s_slices < 8 && g_snes_nmi_enable_hook == NULL);
  assert(s_nmis == 4 && s_nmi_at > f3 + 300 && s_nmi_at < f3 + 300 + 8 + 8 + ENTRY + 8);
  /* the enabling instruction (it starts within 8 clocks of f3 + 300, where
   * the 8-clock grid falls), one more, then the sequence */
  assert((s_nmi_at - ENTRY) - (f3 + 300) >= 2 * 8 && (s_nmi_at - ENTRY) - (f3 + 300) < 3 * 8);

  /* The IRQ deadline with the beam synced to the match clock itself: the walk
   * has not latched it yet (it latches on its next clock), so the match is
   * one clock ahead, not a field away. Compiled code synced there yields at
   * the next boundary, as the interpreter takes it. */
  {
    const uint64_t at = 5000000;
    snes.inIrq = false; snes.irqMatchMaster = 0;
    snes.nmiEnabled = false; snes.hIrqEnabled = false; snes.vIrqEnabled = true; snes.vTimer = 36;
    snes.vPos = 36; snes.hPos = 0; snes.beamMasterLast = at; g_cpu.master_cycles = at;
    assert(next_irq_latch() == at + 1);   /* V only: the match is H=0 of V=36 */
    snes.vIrqEnabled = false; snes.hIrqEnabled = true; snes.hTimer = 99;   /* H=400 */
    snes.vPos = 40; snes.hPos = 400;
    assert(next_irq_latch() == at + 1);
    snes.hPos = 399;
    assert(next_irq_latch() == at + 2);
    snes.hPos = 400;
    snes_sync_master_clock(&snes, at + 1);  /* the walk agrees: latched one clock on */
    assert(snes.inIrq && snes.irqMatchMaster == at);
    assert(next_irq_latch() == 0);          /* pending: no deadline ahead */
    snes.inIrq = false; snes.hIrqEnabled = false;
  }

  puts("exact rules: NMI after the instruction with a cycle from H=6, 62-clock sequence, late NMI in its field, IRQ deadline at the match clock PASS");
  return 0;
}
