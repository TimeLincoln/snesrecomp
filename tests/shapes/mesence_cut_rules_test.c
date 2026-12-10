/* The mesence cut rules against an independent simulation of MesenCE's mechanism (written from the cited lines, behavior only):
 *  - the CPU cycle loop: at the START of every CPU cycle ProcessCpuCycle calls ProcessPendingTransfers (SnesCpu.cpp:123-132; SnesDmaController.cpp:380-417): while _dmaStartDelay is up the
 *    call only clears it; else a pending HDMA, then a pending DMA, runs there;
 *  - events fire inside the 2-clock master-clock step that reaches their clock (SnesMemoryManager.cpp:206-222) and set the pending flags: HdmaStart (BeginHdmaTransfer, :364-371) sets
 *    _hdmaPending + _dmaStartDelay; the $420B write (:422-436) sets _dmaPending + _dmaStartDelay when it executes (after its cycle's clocks, SnesMemoryManager.cpp:345-347);
 *    the refresh runs IncMasterClock40 in the step that reaches its point (:233-242);
 *  - interrupts: the instruction is followed by CheckForInterrupts (SnesCpu.cpp:38-39,45-60) using PrevIrqSource / NeedNmi as set at the start of the LAST cycle (SnesCpu.Shared.h:317-348).
 * Random cycle lists (6/8/12-clock reads, writes, internal cycles) x every request clock; the model's edge rows (shape_policy_edges) must land every event where the simulation does.
 * Pin: the 65816 table hash of the mesence model. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape65.h"
#include "queue/qm_unit.h"

#ifndef MESENCE_TABLE_HASH
#define MESENCE_TABLE_HASH 0x0e6b38d7f079d2cfull   /* re-pinned 2026-12-09 (was 0x9e6f8ab960e8e058): the stopped step (STP_IDLE) is 4 clocks with no HDMA/DMA rows (facts/mesence-wai-render.md) */
#endif
static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 30) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)
static uint64_t rng = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(uint32_t n) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)((rng >> 11) % n); }

typedef struct { unsigned len; int rd, wr; } Cy;
#define NCY 7

/* An event firing at clock q (in the step reaching q) with a start delay; returns the offset where its halt takes the bus (the start of the cycle that runs it), ok = 0 when that is
 * not inside this unit. `by_write`: the event is raised by the write of cycle w (flags set at the write's end). */
static unsigned sim_halt(const Cy *c, unsigned n, unsigned q, int by_write, unsigned *ok) {
  int delay = 0, pending = 0; unsigned s = 0;
  for (unsigned i = 0; i <= n; i++) {   /* i == n: the start of the cycle after the unit = the unit's end offset (a landing exactly there counts, as for bsnes) */
    if (q <= s && !pending) { pending = 1; delay = 1; }                    /* fired in an earlier step (q <= start); the write's flags are set at its end (q = that end) */
    /* ProcessCpuCycle at the cycle start */
    if (pending && delay) delay = 0;
    else if (pending) { *ok = 1; return s; }
    if (i < n) s += c[i].len;
  }
  (void)by_write;
  /* an event that fires at or before the unit's end but is not yet served here */
  *ok = 0; return 0;
}
/* The refresh: the step that reaches q runs the 40-clock stall: it begins at q (an even clock) inside the cycle holding it. */
static unsigned sim_refresh(const Cy *c, unsigned n, unsigned q, unsigned *ok) {
  unsigned s = 0;
  for (unsigned i = 0; i < n; i++) { if (q > s && q <= s + c[i].len) { *ok = 1; return q; } s += c[i].len; }
  *ok = 0; return 0;
}
static unsigned table_land(const QmEdge *rows, unsigned nr, unsigned q, QmKind kind, unsigned *ok) {
  for (unsigned i = 0; i < nr; i++)
    if ((rows[i].cut_mask & QM_EVENT_BIT(kind)) && (int64_t)rows[i].offset - (int64_t)rows[i].back >= (int64_t)q) { *ok = 1; return rows[i].offset; }
  *ok = 0; return 0;
}


/* ---- interrupt sampling (item: the sample cycles, NMI-enable rule, lock flags, double-step dummy write) against a transcription of MesenCE's per-cycle-start logic (SnesCpu.cpp:123-132 ProcessCpuCycle,
 * SnesCpu.Shared.h:317-348 DetectNmiSignalEdge: counter, IrqLock, NeedNmi, PrevIrqSource; SnesCpu.cpp:98-111 IdleOrDummyWrite: two starts in E mode). Starts in order, one per ProcessCpuCycle call. */
#define NCY2 7
typedef struct { unsigned len; int dbl; } Cy2;
static int isim(const Cy2 *c, unsigned n, unsigned prevlen, int is_irq, unsigned counter, long due, const int *locked) {
  long clk[2 * NCY2 + 2]; int lock[2 * NCY2 + 2]; unsigned ne = 0;
  clk[ne] = -(long)prevlen; lock[ne++] = 0;
  long s = 0;
  for (unsigned i = 0; i < n; i++) { clk[ne] = s; lock[ne++] = locked[i]; if (c[i].dbl) { clk[ne] = s; lock[ne++] = 0; } s += c[i].len; }
  int prev_irq = 0, need_nmi = 0; unsigned cnt = 0; int armed = 0;
  for (unsigned e = 0; e < ne; e++) {
    if (!armed && clk[e] >= due) { armed = 1; cnt = counter; }                                   /* SetNmiFlag(counter) at the first start at or after the due time */
    if (armed && cnt) { cnt--; if (cnt == 0) { if (!lock[e]) need_nmi = 1; else cnt = 1; } }      /* DetectNmiSignalEdge: IrqLock delays the NMI by one start */
    prev_irq = !lock[e] && clk[e] >= due;                                                         /* PrevIrqSource: 0 under the lock */
  }
  return is_irq ? prev_irq : need_nmi;
}
static const QmEdge *g_rows; static unsigned g_nrows;
static const QmEdge *rows_op(const QmUnit *u, unsigned *n) { (void)u; *n = g_nrows; return g_rows; }
static void interrupt_case(const ShapeModel *m, QmKind kind, int is_irq, unsigned counter) {
  QmUnitOps ops = qm_unit_default_ops; ops.edges = rows_op;
  for (unsigned it = 0; it < 500; it++) {
    Cy2 c[NCY2]; ShapeCyc sc[NCY2]; unsigned n = 2 + rnd(NCY2 - 1), total = 0;
    for (unsigned j = 0; j < n; j++) {
      const unsigned lens[3] = { 6, 8, 12 };
      c[j].len = lens[rnd(3)]; c[j].dbl = j + 1 < n && rnd(4) == 0;
      sc[j] = (ShapeCyc){ (uint8_t)c[j].len, 0, 0, 0, (uint8_t)(c[j].dbl ? m->dummy_write_starts : 1) };
      total += c[j].len;
    }
    QmEdge rows[1024]; uint32_t len;
    const unsigned nr = shape_policy_edges(m, sc, n, rows, 1024, &len);
    CHECK(nr != ~0u && len == total, "interrupt edges");
    if (nr == ~0u) continue;
    g_rows = rows; g_nrows = nr;
    const unsigned prevlen = 6 + 2 * rnd(4);
    QmUnit u; qm_unit_init(&u, &ops, QM_UNIT_INSN, QM_PART_SCPU, 1000, total); u.prev_cycle_len = prevlen;
    for (unsigned mask = 0; mask < (1u << n); mask += 1 + rnd(3)) {
      if ((mask & (mask >> 1) & (mask >> 2) & (mask >> 3)) != 0) continue;
      int locked[NCY2]; u.nlock = 0; uint32_t off = 0;
      for (unsigned j = 0; j < n; j++) { locked[j] = (mask >> j) & 1; if (locked[j]) qm_unit_note_lock(&u, off); off += c[j].len; }
      for (long due = is_irq ? -(long)prevlen - 3 : -(long)prevlen + (counter == 1); due <= (long)total; due++) {
        Cy2 cc[NCY2]; memcpy(cc, c, sizeof cc);
        for (unsigned j = 0; j < n; j++) cc[j].dbl = c[j].dbl && m->dummy_write_starts == 2;
        const int want = isim(cc, n, prevlen, is_irq, counter, due, locked);
        const int got = qm_unit_interrupt_taken(&u, kind, (uint64_t)(1000 + due));
        CHECK(want == got, "mesence %s counter %u n %u mask %x due %ld: sim %d rows %d", is_irq ? "IRQ" : "NMI", counter, n, mask, due, want, got);
      }
    }
  }
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  ShapeModel *m = shape_model_find("mesence");
  CHECK(m && m->nrules == 6, "mesence has six cut rules (HDMA, DMA, refresh, IRQ, NMI, NMI enable)");
  if (!m) return 1;
  CHECK(m->dummy_write_starts == 2, "an E-mode dummy write is two cycle starts (SnesCpu.cpp:98-111)");
  CHECK(shape_model_halt_locks(m, QM_EVENT_HALT_HDMA) && shape_model_halt_locks(m, QM_EVENT_HALT_DMA) && !shape_model_halt_locks(m, QM_EVENT_HALT_REFRESH),
        "HDMA and DMA lock the start they run at (IrqLock = ProcessPendingTransfers, SnesCpu.cpp:123-132); the refresh does not");
  { const ShapeModel *b = shape_model_find("bsnes"); CHECK(b && !shape_model_halt_locks(b, QM_EVENT_HALT_HDMA) && b->dummy_write_starts == 0, "bsnes has neither"); }
  interrupt_case(m, QM_EVENT_IRQ, 1, 1); interrupt_case(m, QM_EVENT_NMI, 0, 1); interrupt_case(m, QM_EVENT_NMI_ENABLE, 0, 2);
  for (unsigned it = 0; it < 4000; it++) {
    Cy c[NCY]; ShapeCyc sc[NCY];
    const unsigned n = 2 + rnd(NCY - 1);
    unsigned total = 0;
    for (unsigned j = 0; j < n; j++) {
      const unsigned kind = rnd(3), lens[3] = { 6, 8, 12 };
      c[j].len = lens[rnd(3)]; c[j].rd = kind == 0; c[j].wr = kind == 1;
      sc[j] = (ShapeCyc){ (uint8_t)c[j].len, (uint8_t)c[j].rd, (uint8_t)c[j].wr, 0, 1 };
      total += c[j].len;
    }
    QmEdge rows[1024]; uint32_t len;
    const unsigned nr = shape_policy_edges(m, sc, n, rows, 1024, &len);
    CHECK(nr != ~0u && len == total, "edges");
    if (nr == ~0u) continue;
    for (unsigned q = 1; q <= total; q++) {
      unsigned mo, to, ml, tl;
      ml = sim_halt(c, n, q, 0, &mo); tl = table_land(rows, nr, q, QM_EVENT_HALT_HDMA, &to);
      CHECK(mo == to && (!mo || ml == tl), "HDMA request at %u (n %u): sim %u/%u rows %u/%u", q, n, mo, ml, to, tl);
      if (q % 2 == 0) {
        ml = sim_refresh(c, n, q, &mo); tl = table_land(rows, nr, q, QM_EVENT_HALT_REFRESH, &to);
        CHECK(mo == to && (!mo || ml == tl), "refresh point at %u (n %u): sim %u/%u rows %u/%u", q, n, mo, ml, to, tl);
      }
    }
    unsigned e = 0;
    for (unsigned j = 0; j < n; j++) {
      e += c[j].len;
      if (!c[j].wr) continue;
      unsigned mo, to;
      const unsigned ml = sim_halt(c, n, e, 1, &mo), tl = table_land(rows, nr, e, QM_EVENT_HALT_DMA, &to);
      CHECK(mo == to && (!mo || ml == tl), "DMA raised by the write ending at %u (n %u): sim %u/%u rows %u/%u", e, n, mo, ml, to, tl);
    }
    /* a read is not a DMA source; an internal cycle neither: no row serves a DMA request at their end unless a write precedes */
    /* interrupts: taken iff the flag is up by the start of the last cycle (q <= s_last); the end row serves exactly those */
    const unsigned s_last = total - c[n - 1].len;
    for (unsigned q = 0; q <= total; q++) for (unsigned k = 0; k < 2; k++) {
      unsigned ok; const unsigned l = table_land(rows, nr, q, k ? QM_EVENT_IRQ : QM_EVENT_NMI, &ok);
      CHECK(ok == (q <= s_last) && (!ok || l == total), "%s due %u (last cycle starts %u, n %u): rows %u/%u", k ? "IRQ" : "NMI", q, s_last, n, ok, l);
    }
  }
  /* the table (instruction + edges) and its pin */
  const Shape65Table *t = shape65_for(m);
  const uint64_t h = shape65_hash(t);
  printf("mesence 65816 table with cut rules: %u keys, %u distinct shapes, %u edge lists, hash %016llx\n", shape65_nkeys(t), shape65_ndistinct(t), shape65_edge_lists(t), (unsigned long long)h);
  CHECK(h == MESENCE_TABLE_HASH, "mesence table hash %016llx (pinned %016llx)", (unsigned long long)h, (unsigned long long)MESENCE_TABLE_HASH);
  /* an instruction's rows: a 2-cycle implied opcode (NOP) has the refresh at every 2 clocks and the interrupt row at its end */
  unsigned ne; const QmEdge *ed = shape65_edges(t, S65_KEY(0xea, 1, S65_CLS_INSN, 0), 0, &ne);
  unsigned nref = 0, nirq = 0; for (unsigned i = 0; i < ne; i++) { nref += (ed[i].cut_mask & QM_EVENT_BIT(QM_EVENT_HALT_REFRESH)) != 0; nirq += (ed[i].cut_mask & QM_EVENT_BIT(QM_EVENT_IRQ)) != 0; }
  CHECK(nref == 7 && nirq == 1, "NOP rows: refresh %u (want 7: the 8-clock fetch 4 + the 6-clock idle 3), irq %u", nref, nirq);
  if (fails) return 1;
  puts("mesence_cut_rules_test: PASS");
  return 0;
}
