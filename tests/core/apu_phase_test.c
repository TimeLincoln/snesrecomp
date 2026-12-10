#define _POSIX_C_SOURCE 200809L
/* The APU's power-on points come from the run's execution model (spec 6.2: points in time and latencies are execution model; DECIDED (user,
 * 2026-12-09) the leaf takes them from the model, not from the old global switch SNESRECOMP_TIMING_REF). Two points, measured on the leaf after
 * the APU participant's reset, in SPC steps from the reset:
 *   - the first prescaler pulse of timers 0/1 and of timer 2 (the timer phase; apu-events TIMER01/2_FIRST_TICK);
 *   - the first opcode (the reset point: the SPC cycles the reset spends before the IPL's first fetch; apu-events/mesence APU_ME_RESET_CYCLES).
 * The values each model documents (behavior references only; nothing copied; the numbers live in the table rows and are cited once in
 * tests/shapes/exec_model_values_test.c, this test reads them from the rows):
 *   bsnes    (row values) 0  sfc/smp/smp.cpp:40-51 power(): PC from iplrom[62..63] with no clock step, timers zeroed; the first ticks are the
 *                          apu-events/bsnes row (measured, apu_timing_test: the prescaler 2 cycles past the period boundary, phase -1).
 *   fpga     128 / 16 / 0  MiSTer rtl/SMP.vhd:233-234, 319-352 (TM01_CNT / TM2_CNT from 0; GHDL: first tick at 128 / 16, phase +1). The reset
 *                          point is the leaf's 0 (no row in apu-events/fpga; see the note in the report: SPC700.vhd's reset runs the BRK
 *                          microcode first, unmeasured).
 *   mesence  128 / 16 / 2  MesenCE Spc.cpp:36-48 (state zeroed, then ReadWord(ResetVector): two counted Reads, Spc.cpp:159-181 IncCycleCount
 *                          steps the timers 2 half-cycles each), SpcTimer.h:60-69 (stage 1 toggles every 64 cycles, the tick is its 1->0 edge):
 *                          the first opcode at SPC cycle 2, the first ticks 128 / 16 cycles from power-on with those 2 counted.
 * Checked for each (X, X) pair: the table rows equal the documented values; the leaf after core_apu_init, after the participant's reset, and in a
 * core_run session of the pair (core_run's pair init); a mixed pair (execution model mesence, cost model bsnes) takes the execution model's
 * points; a state load that switches the pair rebuilds the APU under the state's pair (its reset gives that pair's points). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_apu.h"
#include "core_run.h"
#include "core_log.h"
#include "saveload.h"
#include "shapes/apu_timing.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Points { unsigned t01, t2, reset; } Points;
typedef struct Doc { const char *model; DevRef ref; Points p; } Doc;
/* the points each model's table rows give (the values are cited once, in tests/shapes/exec_model_values_test.c): filled from the rows in main */
static Doc k_doc[] = {
  { "bsnes", DEV_REF_BSNES, { 0, 0, 0 } },
  { "fpga", DEV_REF_FPGA, { 0, 0, 0 } },
  { "mesence", DEV_REF_MESENCE, { 0, 0, 0 } },
};

/* the points of a freshly reset leaf: timers 0 and 2 enabled with target 1 (each pulse counts), stepped one SPC cycle at a time (the IPL's first
 * ~2400 cycles clear RAM below $F0 and touch no I/O register) */
static Points measure(Apu *apu) {
  Points p = { 0, 0, 0 }; int seen_op = 0;
  apu->timer[0].enabled = apu->timer[2].enabled = true; apu->timer[0].target = apu->timer[2].target = 1;
  const uint16_t pc0 = apu->spc->pc;
  for (unsigned step = 1; step <= 400 && (!p.t01 || !p.t2 || !seen_op); step++) {
    apu_cycle(apu);
    if (!seen_op && apu->spc->pc != pc0) { seen_op = 1; p.reset = step - 1; }
    if (!p.t01 && apu->timer[0].counter) p.t01 = step;
    if (!p.t2 && apu->timer[2].counter) p.t2 = step;
  }
  return p;
}
static int same(Points a, Points b) { return a.t01 == b.t01 && a.t2 == b.t2 && a.reset == b.reset; }
static void report(const char *what, Points got, Points want) {
  printf("  [%s] first ticks %u / %u, first opcode after %u (documented %u / %u / %u)%s\n", what, got.t01, got.t2, got.reset, want.t01, want.t2,
         want.reset, same(got, want) ? "" : "  MISMATCH");
  if (!same(got, want)) fprintf(stderr, "  [%s] got %u/%u/%u want %u/%u/%u\n", what, got.t01, got.t2, got.reset, want.t01, want.t2, want.reset);
  CHECK(same(got, want));
}
static Points after_reset(CoreApu *a) { qm_part_reset(&a->part); return measure(a->apu); }

/* the table rows of the model equal the documented values */
static void test_rows(const Doc *d) {
  const DevTable *t = apu_event_table(d->ref);
  const unsigned t01 = (unsigned)dev_entry(t, APU_E_TIMER01_FIRST_TICK)->due, t2 = (unsigned)dev_entry(t, APU_E_TIMER2_FIRST_TICK)->due;
  const unsigned reset = t->count > APU_ME_RESET_CYCLES ? dev_entry(t, APU_ME_RESET_CYCLES)->count : 0;
  char w[64]; snprintf(w, sizeof w, "%s rows", d->model);
  report(w, (Points){ t01, t2, reset }, d->p);
}
/* the participant's init and reset (both axes the model) */
static void test_part(const Doc *d) {
  CoreApu *a = calloc(1, sizeof *a);
  CHECK(core_apu_init(a, d->ref));
  char w[64]; snprintf(w, sizeof w, "(%s, %s) core_apu_init", d->model, d->model);
  report(w, measure(a->apu), d->p);
  snprintf(w, sizeof w, "(%s, %s) participant reset", d->model, d->model);
  report(w, after_reset(a), d->p);
  core_apu_free(a); free(a);
}

/* a minimal LoROM: SEI, then BRA * */
static uint8_t *rom_make(void) {
  uint8_t *rom = calloc(0x10000, 1);
  rom[0] = 0x78; rom[1] = 0x80; rom[2] = 0xfe;
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE APU PHASE TEST  ", 21);
  h[0x15] = 0x20; h[0x17] = 0x06; h[0x19] = 1;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;
  h[0x1c] = 0xff; h[0x1d] = 0xff;
  uint32_t sum = 0; for (unsigned i = 0; i < 0x10000; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

/* a session of the pair (model: both axes; NULL: the axis switches), its APU as core_run's pair init built it, then reset */
static void test_session(const char *what, const char *model, const uint8_t *rom, Points want) {
  CoreRunResult *r = calloc(1, sizeof *r);
  CoreRunOpts o = { .frames = 1, .model = model };
  CoreRunSession *s = core_run_open(rom, 0x10000, &o, NULL, r);
  CHECK(s != NULL);
  if (s) {
    char w[96]; snprintf(w, sizeof w, "%s session (%s, %s)", what, r->behavior, r->timing);
    report(w, measure(core_run_apu(s)->apu), want);
    snprintf(w, sizeof w, "%s session (%s, %s) reset", what, r->behavior, r->timing);
    report(w, after_reset(core_run_apu(s)), want);
    core_run_close(s);
  }
  free(r);
}

typedef struct Buf { SaveLoadInfo sli; uint8_t *p; size_t n, cap, pos; } Buf;
static void buf_func(SaveLoadInfo *s, void *d, size_t n) {
  Buf *b = (Buf *)s;
  if (s->loading) { if (b->pos + n <= b->n) memcpy(d, b->p + b->pos, n); b->pos += n; return; }
  if (b->n + n > b->cap) { b->cap = (b->n + n) * 2; b->p = realloc(b->p, b->cap); }
  memcpy(b->p + b->n, d, n); b->n += n;
}
static unsigned g_ninfo; static void on_info(const char *m) { if (strstr(m, "save state:")) g_ninfo++; }
/* state_pair: saved under (a, a), loaded into a (b, b) run: the run continues under (a, a) and its APU is rebuilt for it */
static void test_state_pair(const Doc *a, const Doc *b, const uint8_t *rom) {
  Buf st; memset(&st, 0, sizeof st); st.sli.func = buf_func;
  CoreRunResult *ra = calloc(1, sizeof *ra), *rb = calloc(1, sizeof *rb);
  CoreRunOpts oa = { .frames = 1, .model = a->model }, ob = { .frames = 2, .model = b->model };
  CoreRunSession *sa = core_run_open(rom, 0x10000, &oa, NULL, ra);
  CHECK(sa && core_run_field(sa));
  st.sli.loading = false; CHECK(sa && core_run_save_state(sa, &st.sli));
  core_run_close(sa);
  CoreRunSession *sb = core_run_open(rom, 0x10000, &ob, NULL, rb);
  CHECK(sb && core_run_field(sb));
  g_ninfo = 0; core_set_info_handler(on_info);
  st.sli.loading = true; st.pos = 0;
  const int ok = sb && core_run_load_state(sb, &st.sli) && st.pos == st.n;
  core_set_info_handler(NULL);
  CHECK(ok && g_ninfo == 1);
  if (ok) {
    char w[96]; snprintf(w, sizeof w, "state of (%s, %s) loaded into a (%s, %s) run, reset", a->model, a->model, b->model, b->model);
    report(w, after_reset(core_run_apu(sb)), a->p);
  }
  if (sb) core_run_close(sb);
  free(ra); free(rb); free(st.p);
}

/* the SPC700 / S-DSP power-on state and what a reset keeps (APU-15 S / P, APU-14 FLG, SCPU-35 ARAM / DSP RAM): the model's values */
static void test_powerstate(const Doc *d) {
  const ShapeScpuPoints *x = shape_model_scpu(shape_model_find(d->model));
  CoreApu *a = calloc(1, sizeof *a);
  CHECK(core_apu_init(a, d->ref));
  Apu *u = a->apu;
  if (u->spc->sp != x->apu_power_sp || (unsigned)(u->spc->z ? 2 : 0) != (x->apu_power_psw & 2u) || dsp_read(u->dsp, 0x6c) != x->apu_power_flg) {
    fprintf(stderr, "  power state (%s): S %02x P.z %d FLG %02x, want S %02x P %02x FLG %02x\n", d->model, u->spc->sp, u->spc->z, dsp_read(u->dsp, 0x6c),
            x->apu_power_sp, x->apu_power_psw, x->apu_power_flg); g_fail++; }
  u->ram[0x1234] = 0x55; u->dsp->ram[0x0c] = 0x33;
  /* the per-clock S-DSP's registers and voice state (bsnes SPC_DSP::soft_reset: only FLG is written; noise, echo history position, the every-other-sample
   * flag, echo offset, phase and counter are re-initialised, dsp/SPC_DSP.cpp:863-881) */
  u->dsp->clk.regs[0x0c] = 0x33; u->dsp->clk.v[2].env = 0x123; u->dsp->clk.echoHist[3][1] = 7; u->dsp->clk.noise = 0x1111; u->dsp->clk.echoOff = 9; u->dsp->clk.counter = 77;
  qm_part_reset(&a->part);
  const int keep = x->reset_keeps_memories;
  { const DspClock *k = &u->dsp->clk;
    const int cok = keep ? k->regs[0x0c] == 0x33 && k->v[2].env == 0x123 && k->echoHist[3][1] == 7 : k->regs[0x0c] == 0 && k->v[2].env == 0 && k->echoHist[3][1] == 0;
    if (!cok || (keep && k->regs[0x6c] != x->apu_power_flg) || k->noise != 0x4000 || k->echoOff != 0 || k->counter != 0 || !k->everyOther) {
      fprintf(stderr, "  reset (%s): clk regs[0C] %02x env %d echoHist %d FLG %02x noise %x echoOff %u counter %u, want %s\n", d->model, k->regs[0x0c], k->v[2].env, k->echoHist[3][1], k->regs[0x6c], k->noise, k->echoOff, k->counter, keep ? "kept state, FLG E0, noise 4000, offsets 0" : "cleared"); g_fail++; } }
  const int ok = keep ? u->ram[0x1234] == 0x55 && dsp_read(u->dsp, 0x0c) == 0x33 : u->ram[0x1234] == 0 && dsp_read(u->dsp, 0x0c) == 0;
  if (!ok || dsp_read(u->dsp, 0x6c) != x->apu_power_flg) {
    fprintf(stderr, "  reset (%s): ARAM %02x DSP $0C %02x FLG %02x, want %s and FLG %02x\n", d->model, u->ram[0x1234], dsp_read(u->dsp, 0x0c), dsp_read(u->dsp, 0x6c),
            keep ? "55 33 (kept)" : "00 00 (cleared)", x->apu_power_flg); g_fail++; }
  core_apu_free(a); free(a);
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL");
  unsetenv("SNESRECOMP_APU_REFERENCE"); unsetenv("SNESRECOMP_SPC_TIMER_PHASE");
  for (unsigned i = 0; i < 3; i++) {
    const DevTable *t = apu_event_table(k_doc[i].ref);
    k_doc[i].p = (Points){ (unsigned)dev_entry(t, APU_E_TIMER01_FIRST_TICK)->due, (unsigned)dev_entry(t, APU_E_TIMER2_FIRST_TICK)->due,
                           t->count > APU_ME_RESET_CYCLES ? (unsigned)dev_entry(t, APU_ME_RESET_CYCLES)->count : 0u };
  }
  for (unsigned i = 0; i < 3; i++) test_rows(&k_doc[i]);
  for (unsigned i = 0; i < 3; i++) test_part(&k_doc[i]);
  for (unsigned i = 0; i < 3; i++) test_powerstate(&k_doc[i]);
  uint8_t *rom = rom_make();
  for (unsigned i = 0; i < 3; i++) test_session("named", k_doc[i].model, rom, k_doc[i].p);
  /* a mixed pair: execution model mesence, cost model bsnes: the points are the execution model's */
  setenv("SNESRECOMP_EXEC_MODEL", "mesence", 1); setenv("SNESRECOMP_COST_MODEL", "bsnes", 1);
  test_session("mixed", NULL, rom, k_doc[2].p);
  unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL");
  test_state_pair(&k_doc[2], &k_doc[0], rom);   /* mesence state into a bsnes run */
  test_state_pair(&k_doc[0], &k_doc[2], rom);   /* bsnes state into a mesence run */
  free(rom);
  if (g_fail) { fprintf(stderr, "core apu phase: %d failures\n", g_fail); return 1; }
  printf("core apu phase: ok\n");
  return 0;
}
