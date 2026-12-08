/* The IRQ approach's subtraction of halted time (beam_frame_driver.c, irq_seen_by_last_instruction) with a
 * scripted CPU: every instruction lasts 8 master clocks, its last cycle 8, and one instruction carries a
 * halt of 40 clocks charged to it.
 *
 * A V-only IRQ matches at L (line 38 H=0); the CPU takes it after the first instruction whose last cycle starts
 * at or after L+14. Instructions end at L+2+8k, so the one ending at L+18 starts its last cycle at L+10 and
 * does not see the line; the one after it does.
 *
 * - A general DMA started by the instruction's write ($420B) runs after the write cycle, which was the last
 *   cycle: the DMA clocks come after the last cycle's start, are in g_snes_dma_charged and are subtracted.
 * - An HDMA or refresh halt charged to the instruction also comes after its last cycle's start but is not in
 *   g_snes_dma_charged: the last cycle's start is read from the bridge (interp_bridge_last_cycle_start), which
 *   knows where each cycle and each halt began, so it is not derived from the end.
 */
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
/* The bridge's accessor: this instruction's last cycle starts at its own start clock + 0 (8 clock instructions
 * whose last cycle is 8 long start it at the instruction's start + 0); halts come after it. */
static uint64_t s_insn_start;
static bool s_have_accessor = true;   /* false: a compiled instruction, the end less DMA less the last cycle */
bool interp_bridge_last_cycle_start(uint64_t *start) { *start = s_insn_start; return s_have_accessor && s_insn_start != 0; }
unsigned snes_last_cycle_clocks(uint32_t pc24, uint32_t next_pc24) { (void)pc24; (void)next_pc24; return 8; }
bool snes_idle_cycle_reads_for_interrupt(uint32_t pc24) { (void)pc24; return false; }
uint32_t cpu_region_speed(uint32_t adr) { return (uint32_t)snes_region_speed(adr, 0); }
uint8 interp_bridge_irq_poll_i(const CpuState *cpu) { return cpu->_flag_I; }
void interp_bridge_irq_poll_reset(void) {}

static uint64_t s_bridge_deadline;
static uint32_t s_pc = 0x808000;
static int s_empty_slices;   /* unused here */
static int s_halt_instr = -1, s_halt_dma;   /* the instruction (by index from the first) that carries the halt */
static int s_n;
static uint64_t s_irq_at;    /* the clock the IRQ was taken at (0: not yet) */
void interp_bridge_set_master_deadline(uint64_t master_clock) { s_bridge_deadline = master_clock; }
void interp_bridge_set_irq_deadline(uint64_t (*hook)(void)) { (void)hook; }
void interp_bridge_set_refresh_inplace_hook(bool (*hook)(uint64_t *next_deadline)) { (void)hook; }
void interp_bridge_set_edge_irq_hook(int (*hook)(uint32_t, uint64_t *, uint32_t *)) { (void)hook; }
int interp_bridge_run_interrupt_nested(CpuState *cpu, uint32_t entry_pc24) { (void)cpu; (void)entry_pc24; return 0; }
int interp_bridge_run_until_quiescent(CpuState *cpu, uint32_t entry_pc24) {
  if (entry_pc24 == 0) return 0;
  s_pc = entry_pc24;
  if (s_empty_slices > 0 && g_snes->inIrq) { s_empty_slices--; return 1; }   /* the approach slices */
  while (!s_bridge_deadline || cpu->master_cycles < s_bridge_deadline) {
    if (g_interp_bridge_pc_hook) g_interp_bridge_pc_hook(s_pc, 1, 1);
    s_insn_start = cpu->master_cycles;
    cpu->master_cycles += 8;
    if (s_n++ == s_halt_instr) {
      cpu->master_cycles += 40;
      if (s_halt_dma) g_snes_dma_charged += 40;
    }
    s_pc = 0x808000u | ((s_pc + 1u) & 0x7FFFu);
    snes_sync_master_clock(g_snes, cpu->master_cycles);
    if (g_snes->inIrq) break;   /* an IRQ pending after at least one instruction yields */
    if (!s_bridge_deadline) break;
  }
  return 0;
}
int interp_bridge_run_interrupt(CpuState *cpu, uint32_t entry_pc24) {
  (void)cpu; (void)entry_pc24;
  g_snes->inIrq = false;   /* the handler's $4211 read */
  return 0;
}
uint32_t interp_bridge_lle_resume_pc(void) { return s_pc; }
int interp_bridge_lle_took_wai(void) { return 0; }

static void on_interrupt(bool nmi) { if (!nmi && !s_irq_at) s_irq_at = g_cpu.master_cycles; }
static const SnesBeamFrameHooks s_test_hooks = { .interrupt_entry = on_interrupt };

/* V-only IRQ at line 38 from a CPU whose instructions start on the 8-clock grid F + 8k, F on line 37 at H=6:
 * line 38 starts at L = F + 1358 and an instruction starts at L + 2 (the one before it crosses the match). */
static uint64_t irq_clock(int halt_instr, int halt_is_dma) {
  static Snes snes;
  static Dma dma;
  static Ppu ppu;
  memset(&snes, 0, sizeof snes);
  snes.dma = &dma;
  snes.ppu = &ppu;
  g_snes = &snes;
  g_ppu = &ppu;
  snes.vIrqEnabled = true; snes.vTimer = 38;
  snes.vPos = 37; snes.hPos = 6;
  const uint64_t F = 5000000;
  snes.beamMasterLast = F; g_cpu.master_cycles = F;
  g_cpu._flag_I = 0;   /* the previous IRQ set it */
  snes_beam_frame_driver_reset();
  snes_beam_frame_driver_set_position(0x808000, false);
  s_irq_at = 0; s_n = 0; s_halt_instr = halt_instr; s_halt_dma = halt_is_dma; s_last_dma = g_snes_dma_charged;
  snes_beam_frame_driver_run_frame();
  assert(s_irq_at && snes.irqMatchMaster == F + 1358);
  return s_irq_at - snes.irqMatchMaster;
}

int main(void) {
  setenv("SNESRECOMP_BEAM_EXACT", "1", 1);
  setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
  setenv("SNESRECOMP_SHORT_LINE", "0", 1);
  g_interp_apu_driving = 1;
  snes_beam_frame_driver_set_hooks(&s_test_hooks);

  assert(irq_clock(-1, 0) == 26);   /* no halt: the instruction ending at L+26 */
  /* The halt belongs to the instruction ending at L+18 (index 171: ends L+2, +10, +18 are 169..171). Its last cycle
   * started at L+10: not seen; the next instruction (last cycle at L+58) takes it, ending at L+66. */
  assert(irq_clock(171, 1) == 66);
  /* The same with an HDMA or refresh halt (not in g_snes_dma_charged): it also comes after the last cycle's
   * start, and the cycle's real start is read from the instruction, not derived from its end less the halts. */
  assert(irq_clock(171, 0) == 66);
  /* Without the accessor (a compiled instruction) the general DMA is still subtracted, an HDMA halt is not (the IRQ is early). */
  s_have_accessor = false;
  assert(irq_clock(171, 1) == 66);
  assert(irq_clock(171, 0) != 66);

  puts("irq halt subtraction: a $420B DMA after the last cycle is subtracted PASS");
  return 0;
}
