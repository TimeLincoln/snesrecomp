/* The APU's device-side shape table (runner/src/snes/shapes/apu_timing.c) against the old core at one timing reference (argv[1]).
 * common_rtl.c, apu.c, spc.c and dsp*.c are linked, so the timer power-on phase, the wait-state costs, the DSP sample clock and the
 * port-visibility mapping (rtl_apu_write_target / rtl_apu_read_last_at) are the old core's own. Synthetic SPC code only. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../runner/src/common_rtl.c"
#include "../../runner/src/snes/dsp_shadow.h"
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
SpcPlayer *g_spc_player;
Snes *g_snes;
CpuState g_cpu;
uint64_t g_cpu_aot_edge_due;   /* defined by cpu_state.c in a game build; common_rtl.c clears it on a register access */
int snes_frame_counter;
uint64_t g_apu_timer0_total_ticks;
DspShadow *dsp_shadow_create(void) { return NULL; }
void snes_sync_master_clock(Snes *snes, uint64_t master) { (void)snes; (void)master; }
int snes_runahead_active(void) { return 0; }
void snes_catchupApu(Snes *snes) { (void)snes; }
bool snes_refresh_at_beam(void) { return false; }
uint64_t snes_next_refresh(const Snes *snes, uint64_t after) { (void)snes; return after; }
uint32_t snes_refresh_stall(const Snes *snes, uint64_t start, uint32_t lead) { (void)snes; (void)start; (void)lead; return 0; }
void snes_refresh_charge(void) {}
/* Region speed of a bank-0 $2100-$3FFF access (cpu_state.c cpu_region_speed). */
uint32_t cpu_region_speed(uint32_t adr) { (void)adr; return 6; }

/* The interpreter reports each byte's own lead while one of its accesses runs;
 * the stub plays that role when `interp_lo` is set. */
static bool interp_on;
static uint32_t interp_lo;
uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback) {
  if (!interp_on) return fallback;
  if (adr == 0x2140) return interp_lo;
  if (adr == 0x2141) return interp_lo + 6;
  return fallback;
}
uint64_t interp_bridge_access_cycle(uint16_t adr, uint64_t fallback) { (void)adr; return fallback; }

#include "snes/shapes/apu_timing.h"

static int g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
static Snes machine;
static Apu *apu;

static void restart(uint64_t master) {
  apu_reset(apu);
  apu_clearPortQueue(apu);
  memset(apu->inPorts, 0, sizeof(apu->inPorts));
  s_apu_spc_offset = 0;
  g_cpu.master_cycles = master;
  RtlApuUseMasterClock(true, 8);
}
static void spin(void) {   /* bra self at $0200 */
  static const uint8_t code[] = { 0x2f, 0xfe };
  memcpy(apu->ram + 0x200, code, sizeof code);
  apu->romReadable = false;
  apu->spc->pc = 0x200;
}

static void probe_timers(DevRef ref) {
  const DevTable *t = apu_event_table(ref);
  for (int i = 0; i < 3; i++) {
    restart(1000000);
    spin();
    apu->timer[i].enabled = true; apu->timer[i].target = 1;
    unsigned first = 0, second = 0;
    for (unsigned n = 1; n < 2000 && !second; n++) {
      apu_cycle(apu);
      if (apu->timer[i].counter == 1 && !first) first = n;
      if (apu->timer[i].counter == 2) second = n;
    }
    const DevEntry *f = dev_entry(t, i == 2 ? APU_E_TIMER2_FIRST_TICK : APU_E_TIMER01_FIRST_TICK);
    const DevEntry *p = dev_entry(t, i == 2 ? APU_E_TIMER2_PERIOD : APU_E_TIMER01_PERIOD);
    CHECK(first == (unsigned)f->due && second - first == p->length);
  }
  /* target 0 = 256 pulses */
  restart(1000000); spin();
  apu->timer[2].enabled = true; apu->timer[2].target = 0;
  unsigned n = 0, got = 0;
  const DevEntry *z = dev_entry(t, APU_E_TIMER_TARGET_ZERO), *p2 = dev_entry(t, APU_E_TIMER2_PERIOD);
  while (n < 10u * 4096u && !got) { apu_cycle(apu); n++; if (apu->timer[2].counter) got = n; }
  CHECK(got == (unsigned)dev_entry(t, APU_E_TIMER2_FIRST_TICK)->due + (z->count - 1u) * p2->length);
  CHECK(z->period == 16);   /* the 4-bit counter */
  /* wait-state costs */
  for (unsigned w = 0; w < 4; w++) {
    uint8_t cost, ticks;
    const uint16_t ext = 0x0200;
    apu->pad[0] = (uint8_t)((w << 4) ^ 0x0a);
    apu_cycleCost(apu, &ext, &cost, &ticks);
    CHECK(cost == dev_entry(t, APU_E_WAIT_COST_0 + w)->length && ticks == dev_entry(t, APU_E_WAIT_COST_0 + w)->count);
    apu->pad[0] = (uint8_t)((w << 6) ^ 0x0a);
    const uint16_t io = 0x00f4;
    apu_cycleCost(apu, &io, &cost, &ticks);
    CHECK(cost == dev_entry(t, APU_E_WAIT_COST_0 + w)->length);
  }
  /* the DSP sample clock: dsp->sampleWrite advances once per 32 SPC cycles */
  restart(1000000); spin();
  uint32_t prev = apu->dsp->sampleWrite;
  unsigned since = 0, gaps = 0;
  for (unsigned c = 0; c < 32u * 40u; c++) {
    apu_cycle(apu); since++;
    if (apu->dsp->sampleWrite != prev) { if (gaps) CHECK(since == dev_entry(t, APU_E_DSP_SAMPLE)->length); gaps++; since = 0; prev = apu->dsp->sampleWrite; }
  }
  CHECK(gaps >= 38);
}

static void probe_ports(DevRef ref) {
  /* a CPU write at instruction start `master` (lead 8) is first seen by SPC cycle target_cycle */
  for (uint64_t master = 1000000; master < 1000000 + 3000; ++master) {
    restart(master);
    RtlApuWrite(0x2140, 0x5a);
    const ApuPortWrite *w = &apu->portQueue[apu->portQHead & (APU_PORT_QUEUE_LEN - 1)];
    CHECK(w->target_cycle == apu_port_write_target(ref, master + 8));
  }
  for (uint64_t master = 20000000; master < 20000000 + 400; master += 7) {
    restart(master);
    RtlApuWrite(0x2140, 0x5a);
    const ApuPortWrite *w = &apu->portQueue[apu->portQHead & (APU_PORT_QUEUE_LEN - 1)];
    CHECK(w->target_cycle == apu_port_write_target(ref, master + 8));
  }
  /* a CPU read sampling at `m` sees SPC writes through cycle read_last */
  restart(1000000);
  for (uint64_t m = 1000000; m < 1000000 + 3000; ++m) {
    uint64_t c = 0;
    CHECK(rtl_apu_read_last_at(m, &c));
    CHECK(c == apu_port_read_last(ref, m));
  }
  for (uint64_t m = 20000000; m < 20000000 + 400; m += 7) {
    uint64_t c = 0;
    CHECK(rtl_apu_read_last_at(m, &c));
    CHECK(c == apu_port_read_last(ref, m));
  }
  /* the cycle -> master mapping */
  for (uint64_t c = 0; c < 5000; c++) CHECK(rtl_apu_master_of_spc_cycle(c) == apu_spc_cycle_master(ref, c));
  CHECK(rtl_apu_master_of_spc_cycle(1000000) == apu_spc_cycle_master(ref, 1000000));
}

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "bsnes";
  const DevRef ref = !strcmp(name, "fpga") ? DEV_REF_FPGA : DEV_REF_BSNES;
  setenv("SNESRECOMP_TIMING_REF", name, 1);
  g_snes = &machine;
  apu = apu_init();
  machine.apu = apu;
  probe_timers(ref);
  probe_ports(ref);
  const QmShapeTable *q = apu_event_shapes(ref);
  CHECK(q->cls == QM_SHAPE_EVENT && q->count == APU_E_COUNT && !qm_shape_lookup(q, APU_E_COUNT, 0));
  /* the one difference: the prescaler phase */
  const DevTable *b = apu_event_table(DEV_REF_BSNES), *f = apu_event_table(DEV_REF_FPGA);
  unsigned diff = 0;
  for (unsigned i = 0; i < APU_E_COUNT; i++) {
    const DevEntry *x = &b->e[i], *y = &f->e[i];
    if (x->due != y->due || x->length != y->length || x->count != y->count) { diff++; CHECK(i == APU_E_TIMER01_FIRST_TICK || i == APU_E_TIMER2_FIRST_TICK); }
  }
  CHECK(diff == 2 && b->hash != f->hash);
  printf("apu events hash bsnes %016llx fpga %016llx\n", (unsigned long long)b->hash, (unsigned long long)f->hash);
  CHECK(b->hash == 0xaf4bf3ea8bff52abull && f->hash == 0x8cb8bab0b0e5a767ull);   /* pinned */
  printf("apu timing [%s]: %d checks PASS\n", name, g_checks);
  return 0;
}
