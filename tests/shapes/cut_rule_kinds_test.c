/* The interrupt cut-rule kinds that express MesenCE's S-CPU interrupt sampling as data (spec 5.3, I1, I7), each checked against an independent transcription of MesenCE's
 * per-cycle-start logic (SnesCpu.Shared.h DetectNmiSignalEdge, SnesCpu.cpp ProcessCpuCycle / IdleOrDummyWrite; behavior only):
 *   SHP_SAMPLE_CYCLES   the sample is N cycle STARTS before the last start, not clocks (an NMI whose counter needs two starts: SetNmiFlag(2));
 *   dummy_write_starts  a cycle that is a dummy write is two starts at one clock (IdleOrDummyWrite runs ProcessCpuCycle, then Write runs it again);
 *   SHP_LOCK_SUPPRESS / SHP_LOCK_DEFER / SHP_LOCKS_START   a halt that landed at a cycle start (IrqLock) suppresses the IRQ sampled there and defers the NMI's final count by one start;
 *   QM_EVENT_NMI_ENABLE the kind of the NMI raised by enabling it (its own rule).
 * Random cycle lists x every due time x every subset of locked starts; the rows (shape_policy_edges) and the reader (qm_unit_interrupt_taken) must agree with the transcription.
 * Also: models without the new kinds (bsnes, fpga) produce exactly the edge rows they produced before (rule bits below the new flags are untouched). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape_model.h"
#include "queue/qm_unit.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 30) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)
static uint64_t rng = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(uint32_t n) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)((rng >> 11) % n); }

#define NCY 7
typedef struct { unsigned len; int dbl; } Cy;

/* ---- the transcription. Starts in order, one entry per ProcessCpuCycle call (a dummy write: two entries at one clock; only the first can see a halt that ran there).
 * A prior start (previous unit's last cycle, `prevlen` before this unit) is entry -1. Returns whether the interrupt is taken at the end of the unit. */
static int sim(const Cy *c, unsigned n, unsigned prevlen, int is_irq, unsigned counter, long due, const int *locked) {
  long clk[2 * NCY + 2]; int lock[2 * NCY + 2]; unsigned ne = 0;
  clk[ne] = -(long)prevlen; lock[ne++] = 0;
  long s = 0;
  for (unsigned i = 0; i < n; i++) { clk[ne] = s; lock[ne++] = locked[i]; if (c[i].dbl) { clk[ne] = s; lock[ne++] = 0; } s += c[i].len; }
  int prev_irq = 0, need_nmi = 0; unsigned cnt = 0; int armed = 0;
  for (unsigned e = 0; e < ne; e++) {
    if (!armed && clk[e] >= due) { armed = 1; cnt = counter; }
    if (armed && cnt) { cnt--; if (cnt == 0) { if (!lock[e]) { need_nmi = 1; } else cnt = 1; } }
    prev_irq = !lock[e] && clk[e] >= due;                       /* PrevIrqSource at this start: the source is up (due <= start) and no lock */
  }
  return is_irq ? prev_irq : need_nmi;
}

/* ---- a unit whose edge list is the rows under test */
static const QmEdge *g_rows; static unsigned g_nrows;
static const QmEdge *rows_op(const QmUnit *u, unsigned *n) { (void)u; *n = g_nrows; return g_rows; }
static QmUnitOps g_ops;

static void run_case(const ShapeModel *m, QmKind kind, int is_irq, unsigned counter, int use_lock) {
  for (unsigned it = 0; it < 600; it++) {
    Cy c[NCY]; ShapeCyc sc[NCY]; unsigned n = 2 + rnd(NCY - 1), total = 0;
    for (unsigned j = 0; j < n; j++) {
      const unsigned lens[3] = { 6, 8, 12 };
      c[j].len = lens[rnd(3)]; c[j].dbl = j + 1 < n && rnd(4) == 0;   /* only an inner cycle is a dummy write */
      sc[j] = (ShapeCyc){ (uint8_t)c[j].len, 0, 0, 0, (uint8_t)(c[j].dbl ? 2 : 1) };
      total += c[j].len;
    }
    QmEdge rows[1024]; uint32_t len;
    const unsigned nr = shape_policy_edges(m, sc, n, rows, 1024, &len);
    CHECK(nr != ~0u && len == total, "edges");
    if (nr == ~0u) continue;
    g_rows = rows; g_nrows = nr;
    const unsigned prevlen = 6 + 2 * rnd(4);
    QmUnit u; qm_unit_init(&u, &g_ops, QM_UNIT_INSN, QM_PART_SCPU, 1000, total); u.prev_cycle_len = prevlen;
    for (unsigned mask = 0; mask < (use_lock ? (1u << n) : 1u); mask += 1 + rnd(3)) {
      if ((mask & (mask >> 1) & (mask >> 2) & (mask >> 3)) != 0) continue;   /* the rows look back SHP_LOCK_WINDOW + 1 starts: four locked starts in a row are not representable */
      int locked[NCY]; u.nlock = 0;
      uint32_t off = 0;
      for (unsigned j = 0; j < n; j++) { locked[j] = (mask >> j) & 1; if (locked[j]) qm_unit_note_lock(&u, off); off += c[j].len; }
      for (long due = is_irq ? -(long)prevlen - 3 : -(long)prevlen + (counter == 1); due <= (long)total; due++) {   /* an NMI due at or before the previous start was taken in the previous unit */
        const int want = sim(c, n, prevlen, is_irq, counter, due, locked);
        const int got = qm_unit_interrupt_taken(&u, kind, (uint64_t)(1000 + due));
        CHECK(want == got, "%s counter %u n %u mask %x due %ld: sim %d rows %d", is_irq ? "IRQ" : "NMI", counter, n, mask, due, want, got);
      }
    }
  }
}

#define K "test"
int main(void) {
  g_ops = qm_unit_default_ops; g_ops.edges = rows_op;
  /* kinds: IRQ (plain sample 0), NMI (counter 1: sample 0), NMI_ENABLE (counter 2: one start earlier), each with and without the lock rules */
  static const ShapeCutRule plain[] = {
    { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_SAMPLE(0), 0, K },
    { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_SAMPLE_CYCLES(0), 0, K },
    { QM_EVENT_NMI_ENABLE, SHP_CHK_UNIT_END | SHP_SAMPLE_CYCLES(1), 0, K } };
  static const ShapeCutRule locked[] = {
    { QM_EVENT_IRQ, SHP_CHK_UNIT_END | SHP_SAMPLE(0) | SHP_LOCK_SUPPRESS, 0, K },
    { QM_EVENT_NMI, SHP_CHK_UNIT_END | SHP_SAMPLE_CYCLES(0) | SHP_LOCK_DEFER, 0, K },
    { QM_EVENT_NMI_ENABLE, SHP_CHK_UNIT_END | SHP_SAMPLE_CYCLES(1) | SHP_LOCK_DEFER, 0, K },
    { QM_EVENT_HALT_HDMA, SHP_CHK_END | SHP_LOCKS_START, 1, K } };
  ShapeModel mp = { "kinds_plain", NULL, 0, 6, plain, 3, "", NULL, 0, NULL, NULL, 0, 0, 0, 0, NULL };
  ShapeModel ml = { "kinds_locked", NULL, 0, 6, locked, 4, "", NULL, 0, NULL, NULL, 0, 0, 0, 0, NULL };
  run_case(&mp, QM_EVENT_IRQ, 1, 1, 0); run_case(&mp, QM_EVENT_NMI, 0, 1, 0); run_case(&mp, QM_EVENT_NMI_ENABLE, 0, 2, 0);
  run_case(&ml, QM_EVENT_IRQ, 1, 1, 1); run_case(&ml, QM_EVENT_NMI, 0, 1, 1); run_case(&ml, QM_EVENT_NMI_ENABLE, 0, 2, 1);
  CHECK(shape_model_halt_locks(&ml, QM_EVENT_HALT_HDMA) && !shape_model_halt_locks(&ml, QM_EVENT_HALT_REFRESH) && !shape_model_halt_locks(&mp, QM_EVENT_HALT_HDMA), "the halt kinds that lock a start are data");

  /* the new flags are inert for the models that do not use them: bsnes and fpga rows over random lists equal rows regenerated without the new fields set (all-zero starts) */
  const char *names[2] = { "bsnes", "fpga" };
  for (unsigned k = 0; k < 2; k++) {
    ShapeModel *m = shape_model_find(names[k]);
    for (unsigned it = 0; it < 1000; it++) {
      ShapeCyc a[NCY], b[NCY]; unsigned n = 2 + rnd(NCY - 1);
      for (unsigned j = 0; j < n; j++) { const unsigned lens[3] = { 6, 8, 12 }; const unsigned t = rnd(3); a[j] = (ShapeCyc){ (uint8_t)lens[rnd(3)], t == 0, t == 1, 0, 0 }; b[j] = a[j]; b[j].starts = 1; }
      QmEdge ra[512], rb[512]; uint32_t la, lb;
      const unsigned na = shape_policy_edges(m, a, n, ra, 512, &la), nb = shape_policy_edges(m, b, n, rb, 512, &lb);
      CHECK(na == nb && la == lb && !memcmp(ra, rb, na * sizeof *ra), "%s: starts 0 and 1 give the same rows", names[k]);
    }
  }
  if (fails) return 1;
  puts("cut_rule_kinds_test: PASS");
  return 0;
}
