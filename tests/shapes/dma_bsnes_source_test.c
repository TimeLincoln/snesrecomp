/* The bsnes model's DMA, HDMA, refresh and halt tables against the bsnes SOURCE (spec 1.3a: each model's source is its truth), not against the old core.
 * The expectation is a small re-expression of bsnes's CPU timing written from its behavior (cpu/timing.cpp step(), dmaEdge(); cpu/dma.cpp; cpu/memory.cpp;
 * the cites say which lines; nothing is copied). Facts/dma-bsnes-conformance.md has the per-rule table.
 *   (A) formulas: a model of dmaEdge + dmaRun / hdmaSetup / hdmaRun, run over random channel states, equals the table's formulas (set-up, alignment, counter
 *       reads, indirect reads, terminated counters, the tail to the preempted cycle's grid, a refresh inside the stretch not counting in the tail).
 *   (B) landing: for random cycle lists, the edge rows the bsnes model's cut rules generate land an HDMA request, a general DMA and a refresh exactly where the
 *       model's step checks do (a read is two steps, the last 4 clocks being the second; DMA/HDMA take the bus at the start of the cycle after the one after).
 *   (C) fields: every number of the bsnes rows with the bsnes line that defines it; the refresh publication (mid-read), the HDMA/DMA rows' publication (cycle
 *       start, through dmaEdge), no init-event delay (bsnes has none).
 *   (D) the uniform format's landing granularity per event kind and part, nested-unit charge and same-edge order, against a model of the complete dmaEdge. */
#include "snes/shapes/dma_shape.h"
#include "snes/shapes/halt_shapes.h"
#include "snes/shapes/scpu_timing.h"
#include "snes/shapes/bus_timing.h"
#include "snes/shape_model.h"
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); } } while (0)
static uint64_t rng = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(uint32_t n) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)((rng >> 11) % n); }

static const DmaShape *D(uint8_t kind) { unsigned n; const DmaShape *t = scpu_dma_shapes(SHAPE_REF_BSNES, &n); return dma_shape_find(t, n, kind); }
static const HaltShape *H(HaltRole r) { unsigned n; const HaltShape *t = scpu_halt_shapes(SHAPE_REF_BSNES, &n); return halt_shape_find(t, n, r); }

/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * The model. counter.cpu counts every clock stepped (cpu/timing.cpp stepOnce adds 2 per call); counter.dma is only added to by the DMA's own steps and
 * assigned by dmaEdge (cpu/dma.cpp:17,29,36,47; cpu/timing.cpp:184,197), never by the refresh's steps (timing.cpp:56-60 call step<6,0>/step<2,0> directly).
 * The refresh runs inside step(), after the step in which hcounter() >= dramRefreshPosition (timing.cpp:53). */
typedef struct { int dmaEnable, hdmaEnable, completed, doTransfer, indirect; unsigned mode, lineCounter, addr; uint8_t tab[96]; } Ch;
static Ch ch[8];
static uint64_t cnt_cpu, cnt_dma, line_start, refresh_pos, refresh_at;   /* refresh_at: when the refresh began (0: not yet) */
static int refresh_done, refresh_on;
static void step(unsigned n) {
  cnt_cpu += n;
  if (refresh_on && !refresh_done && cnt_cpu - line_start >= refresh_pos) { refresh_done = 1; refresh_at = cnt_cpu; cnt_cpu += 40; }   /* 5 x (6 + 2) */
}
static void chstep(unsigned n) { cnt_dma += n; step(n); }
static uint8_t readA(Ch *c) { chstep(4); chstep(4); return c->tab[c->addr % sizeof c->tab]; }   /* dma.cpp:64-69: step<4>, read, step<4> */
static int finished(unsigned i) { for (unsigned j = i + 1; j < 8; j++) if (ch[j].hdmaEnable && !ch[j].completed) return 0; return 1; }   /* dma.cpp:127-134 */
/* hdmaReload dma.cpp:151-170: the counter byte is read EVERY time, the address bytes only on a reload */
static void reload(unsigned i) {
  Ch *c = &ch[i];
  uint8_t data = readA(c);
  if ((c->lineCounter & 0x7f) == 0) {
    c->lineCounter = data; c->addr++;
    c->completed = c->lineCounter == 0; c->doTransfer = !c->completed;
    if (c->indirect) {
      readA(c); c->addr++;
      if (c->completed && finished(i)) return;
      readA(c); c->addr++;
    }
  }
}
static const unsigned lengths[8] = { 1, 2, 2, 4, 4, 4, 2, 4 };   /* dma.cpp:177 */
static unsigned s_work;   /* what the table's formulas say, accumulated beside the model (flags read from the model's own state at that moment) */
static const DmaShape *hd;
static unsigned tr_flag[8], rl_flag[8], tm_flag[8], ll_flag[8];
static void hdma_setup(void) {   /* cpu/dma.cpp:28-33, Channel::hdmaSetup 141-149 */
  cnt_dma += 8; step(8);
  s_work = 0;
  for (unsigned i = 0; i < 8; i++) ch[i].completed = 0;   /* hdmaReset, dma.cpp:24-26 and 136-139 */
  for (unsigned i = 0; i < 8; i++) {
    Ch *c = &ch[i];
    c->doTransfer = 1;
    if (!c->hdmaEnable) continue;
    c->addr = 0; c->lineCounter = 0;
    const unsigned later = !finished(i);
    const uint8_t first = c->tab[0];
    reload(i);
    s_work += dma_shape_hdma_init_work(hd, c->indirect, first == 0, later);
  }
}
static void hdma_run(void) {   /* cpu/dma.cpp:35-41, hdmaTransfer 172-182, hdmaAdvance 184-189 */
  cnt_dma += 8; step(8);
  for (unsigned i = 0; i < 8; i++) {
    Ch *c = &ch[i];
    tr_flag[i] = c->hdmaEnable && !c->completed && c->doTransfer;
    if (!(c->hdmaEnable && !c->completed) || !c->doTransfer) continue;
    for (unsigned k = 0; k < lengths[c->mode]; k++) { readA(c); c->addr++; }
  }
  for (unsigned i = 0; i < 8; i++) {
    Ch *c = &ch[i];
    rl_flag[i] = 0; tm_flag[i] = 0; ll_flag[i] = 0;
    if (!(c->hdmaEnable && !c->completed)) continue;
    c->lineCounter--; c->doTransfer = (c->lineCounter & 0x80) != 0;
    rl_flag[i] = (c->lineCounter & 0x7f) == 0;
    tm_flag[i] = rl_flag[i] && c->tab[c->addr % sizeof c->tab] == 0;
    ll_flag[i] = !finished(i);
    reload(i);
  }
}
static void random_channels(unsigned nlive) {
  memset(ch, 0, sizeof ch);
  for (unsigned i = 0; i < 8; i++) {
    for (unsigned k = 0; k < sizeof ch[i].tab; k++) ch[i].tab[k] = (uint8_t)rnd(256);
    ch[i].mode = rnd(8); ch[i].indirect = rnd(2);
    ch[i].hdmaEnable = i < nlive && rnd(4) != 0;
    /* counters: small, repeat bit random, an occasional terminator; the byte after a reload's counter is data or the next header: left random */
    for (unsigned k = 0; k < sizeof ch[i].tab; k += 1 + rnd(3)) ch[i].tab[k] = rnd(5) == 0 ? 0 : (uint8_t)(rnd(3) + 1 + (rnd(2) ? 0x80 : 0));
  }
}

/* the dmaEdge call that runs a pending HDMA with no DMA enabled (timing.cpp:179-202) */
static uint64_t hdma_edge(int init, unsigned cc) {
  const uint64_t t0 = cnt_cpu;
  cnt_dma = 8 - (cnt_cpu & 7); step((unsigned)cnt_dma);              /* step(counter.dma = 8 - dmaCounter()), timing.cpp:184 */
  if (init) hdma_setup(); else hdma_run();
  step((unsigned)(cc - cnt_dma % cc));                               /* timing.cpp:188 */
  return cnt_cpu - t0;
}
static void test_formulas(void) {
  hd = D(QM_UNIT_DMA_HDMA);
  const DmaShape *g = D(QM_UNIT_DMA_GENERAL);
  const unsigned ccs[3] = { 6, 8, 12 };
  refresh_on = 0;
  /* general DMA: dmaEdge, dmaRun (dma.cpp:16-22), Channel::dmaRun (107-121) */
  for (unsigned it = 0; it < 4000; it++) {
    const unsigned cc = ccs[rnd(3)], nch = 1 + rnd(4);
    uint32_t bytes[4]; for (unsigned c = 0; c < nch; c++) bytes[c] = rnd(8) == 0 ? 0 : 1 + rnd(40);
    cnt_cpu = 1000000 + 2 * rnd(4000); const uint64_t t0 = cnt_cpu, start = cnt_cpu;
    cnt_dma = 8 - (cnt_cpu & 7); step((unsigned)cnt_dma);
    cnt_dma += 8; step(8);
    for (unsigned c = 0; c < nch; c++) { chstep(8); for (uint32_t b = 0; b < (bytes[c] ? bytes[c] : 65536u); b++) { chstep(4); chstep(4); } }
    step((unsigned)(cc - cnt_dma % cc));
    CHECK(cnt_cpu - t0 == dma_shape_halt_clocks(g, start, dma_shape_body_clocks(g, nch, bytes), cc, NULL, NULL), "general DMA halt: start %" PRIu64 " cc %u nch %u", start, cc, nch);
  }
  /* a refresh inside the stretch adds 40 and does not count in the tail (timing.cpp:56-60 step<> calls do not touch counter.dma) */
  refresh_on = 1;
  for (unsigned it = 0; it < 4000; it++) {
    const unsigned cc = ccs[rnd(3)], nch = 1 + rnd(2);
    uint32_t bytes[2]; for (unsigned c = 0; c < nch; c++) bytes[c] = 1 + rnd(60);
    line_start = 2000000 + 4 * rnd(2) + 8 * rnd(100); refresh_pos = 538 - (line_start & 7); refresh_done = 0;
    cnt_cpu = line_start + 100 + 2 * rnd(300); const uint64_t t0 = cnt_cpu, start = cnt_cpu;
    cnt_dma = 8 - (cnt_cpu & 7); step((unsigned)cnt_dma);
    cnt_dma += 8; step(8);
    for (unsigned c = 0; c < nch; c++) { chstep(8); for (uint32_t b = 0; b < bytes[c]; b++) { chstep(4); chstep(4); } }
    step((unsigned)(cc - cnt_dma % cc));
    const uint64_t plain = dma_shape_halt_clocks(g, start, dma_shape_body_clocks(g, nch, bytes), cc, NULL, NULL);
    CHECK(cnt_cpu - t0 == plain + (refresh_done ? 40 : 0), "DMA with a refresh inside: %" PRIu64 " vs %" PRIu64 " + %d", cnt_cpu - t0, plain, refresh_done ? 40 : 0);
  }
  refresh_on = 0;
  /* HDMA init and line over random channel states: the counter read is unconditional, indirect address reads only on a reload, a terminating counter reads one
   * address byte when no later channel is live and two when one is (dma.cpp:151-170) */
  for (unsigned it = 0; it < 3000; it++) {
    const unsigned cc = ccs[rnd(3)];
    random_channels(1 + rnd(8));
    cnt_cpu = 3000000 + 2 * rnd(3000);
    const uint64_t start = cnt_cpu;
    /* init */
    uint64_t t_init = hdma_edge(1, cc);
    CHECK(t_init == dma_shape_halt_clocks(hd, start, s_work, cc, NULL, NULL), "HDMA init halt: sim %" PRIu64 " table %" PRIu64 " (work %u)", t_init, dma_shape_halt_clocks(hd, start, s_work, cc, NULL, NULL), s_work);
    /* lines */
    for (unsigned line = 0; line < 12; line++) {
      cnt_cpu += 2 * rnd(400); const uint64_t s0 = cnt_cpu;
      bool any = false; for (unsigned i = 0; i < 8; i++) if (ch[i].hdmaEnable && !ch[i].completed) any = true;
      if (!any) break;
      /* flags from the state before the line, the later-live flag as the model sees it when that channel's advance runs: computed inside hdma_run on the fly */
      Ch snap[8]; memcpy(snap, ch, sizeof ch);
      const uint64_t total = hdma_edge(0, cc);
      /* table side, from the snapshot and the recorded flags */
      unsigned work = 0;
      for (unsigned i = 0; i < 8; i++) {
        if (!(snap[i].hdmaEnable && !snap[i].completed)) continue;
        work += dma_shape_hdma_line_work(hd, snap[i].mode, snap[i].indirect, tr_flag[i], rl_flag[i], tm_flag[i], ll_flag[i]);
      }
      CHECK(total == dma_shape_halt_clocks(hd, s0, work, cc, NULL, NULL), "HDMA line halt: sim %" PRIu64 " table %" PRIu64 " (work %u)", total, dma_shape_halt_clocks(hd, s0, work, cc, NULL, NULL), work);
    }
  }
}

/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (B) landing. Check points: the end of every step. A read cycle is step<len-4> then step<4> (cpu/memory.cpp:15,20,26,31,36 and 41: the data read, then
 * step<4,0>); everything else is one step. HDMA/DMA pending is set at a check (timing.cpp:63-78; a $420B write sets dmaPending after its step, io.cpp:236),
 * the next cycle's dmaEdge makes it active, the cycle after that runs it: it takes the bus at the end of the cycle after the one that saw it. The refresh runs
 * at the check itself, before a write's bus.write. */
#define NCY 8
typedef struct { unsigned len; int rd, wr; } Cy;
static unsigned model_land(const Cy *c, unsigned n, unsigned q, int refresh, int dma_by_write, unsigned *ok) {
  unsigned e = 0;
  for (unsigned j = 0; j < n; j++) {
    const unsigned s = e; e += c[j].len;
    unsigned chk[2], nc = 0;
    if (c[j].rd) chk[nc++] = e - 4;
    chk[nc++] = e;
    (void)s;
    for (unsigned k = 0; k < nc; k++) {
      if (chk[k] < q) continue;
      if (dma_by_write && (!c[j].wr || chk[k] != e || q != e)) continue;   /* only a write cycle raises the DMA, at its end */
      if (refresh) { *ok = 1; return chk[k]; }
      if (j + 1 >= n) { *ok = 0; return 0; }
      *ok = 1; return e + c[j + 1].len;
    }
  }
  *ok = 0; return 0;
}
static unsigned table_land(const QmEdge *rows, unsigned nr, unsigned q, QmKind kind, unsigned *ok) {
  for (unsigned i = 0; i < nr; i++)
    if ((rows[i].cut_mask & QM_EVENT_BIT(kind)) && (int64_t)rows[i].offset - (int64_t)rows[i].back >= (int64_t)q) { *ok = 1; return rows[i].offset; }
  *ok = 0; return 0;
}
static void test_landing(void) {
  ShapeModel *m = shape_model_find("bsnes");
  CHECK(m != NULL, "the bsnes model exists");
  if (!m) return;
  for (unsigned it = 0; it < 6000; it++) {
    Cy c[NCY]; ShapeCyc sc[NCY];
    const unsigned n = 1 + rnd(NCY);
    unsigned total = 0;
    for (unsigned j = 0; j < n; j++) {
      const unsigned kind = rnd(3), lens[3] = { 6, 8, 12 };
      c[j].len = lens[rnd(3)]; c[j].rd = kind == 0; c[j].wr = kind == 1;   /* kind 2: internal (6 clocks in bsnes; the length is data here) */
      sc[j] = (ShapeCyc){ (uint8_t)c[j].len, (uint8_t)c[j].rd, (uint8_t)c[j].wr, 0, 1 };
      total += c[j].len;
    }
    QmEdge rows[512]; uint32_t len;
    const unsigned nr = shape_policy_edges(m, sc, n, rows, 512, &len);
    if (nr == ~0u) { CHECK(0, "edges"); continue; }
    for (unsigned q = 1; q <= total; q++) {
      unsigned mo, to;
      unsigned ml = model_land(c, n, q, 0, 0, &mo), tl = table_land(rows, nr, q, QM_EVENT_HALT_HDMA, &to);
      CHECK(mo == to && (!mo || ml == tl), "HDMA request at %u (n %u): model %u/%u, rows %u/%u", q, n, mo, ml, to, tl);
      ml = model_land(c, n, q, 1, 0, &mo); tl = table_land(rows, nr, q, QM_EVENT_HALT_REFRESH, &to);
      CHECK(mo == to && (!mo || ml == tl), "refresh point at %u (n %u): model %u/%u, rows %u/%u", q, n, mo, ml, to, tl);
    }
    unsigned e = 0;
    for (unsigned j = 0; j < n; j++) {
      e += c[j].len;
      if (!c[j].wr) continue;
      unsigned mo, to;
      const unsigned ml = model_land(c, n, e, 0, 1, &mo), tl = table_land(rows, nr, e, QM_EVENT_HALT_DMA, &to);
      CHECK(mo == to && (!mo || ml == tl), "DMA raised by the write ending at %u (n %u): model %u/%u, rows %u/%u", e, n, mo, ml, to, tl);
    }
  }
}

/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (C) the numbers and rules of the bsnes rows, each with the bsnes line that defines it */
static void test_fields(void) {
  const DmaShape *g = D(QM_UNIT_DMA_GENERAL), *h = D(QM_UNIT_DMA_HDMA);
  /* cpu/dma.cpp:17-18 and 29-30: counter.dma += 8; step<8,0>() */
  CHECK(g->setup_clocks == 8 && h->setup_clocks == 8, "set-up 8 (dma.cpp:17, 29, 36)");
  /* cpu/timing.cpp:184, 197: step(counter.dma = 8 - dmaCounter()), dmaCounter() = counter.cpu & 7 (timing.cpp:3): 1..8, a reached boundary costs 8 */
  CHECK(g->align_grid == 8 && h->align_grid == 8 && g->align_offset == 0 && h->align_offset == 0, "alignment to counter.cpu & 7 == 0 (timing.cpp:3, 184, 197)");
  /* cpu/dma.cpp:110 Channel::dmaRun step<8,0>() per channel; readA/readB 4 + 4 per byte (64-76) */
  CHECK(g->channel_clocks == 8 && g->slot_clocks == 8, "per channel 8, per byte 8 (dma.cpp:110, 64-76)");
  /* HDMA: the counter read every live line (dma.cpp:152), 8 per transferred byte */
  CHECK(h->channel_clocks == 8 && h->slot_clocks == 8, "HDMA counter read 8, per byte 8 (dma.cpp:152, 64-76)");
  CHECK(h->reload_indirect_clocks == 16 && h->terminated_reads_alone == 1 && h->terminated_reads_later == 2, "indirect address 2 x 8; terminating counter 1 read alone, 2 with a later live channel (dma.cpp:162-167)");
  /* timing.cpp:188, 199: step(clockCount - counter.dma % clockCount): 1..clockCount; refresh steps do not add to counter.dma (timing.cpp:56-60) */
  CHECK(g->end_grid_preempted == 1 && h->end_grid_preempted == 1 && g->refresh_in_resume_rounding == 0 && h->refresh_in_resume_rounding == 0, "tail to the preempted cycle's grid, refresh excluded");
  { static const uint8_t len[8] = { 1, 2, 2, 4, 4, 4, 2, 4 };   /* dma.cpp:177 */
    static const uint8_t off[8][4] = { {0,0,0,0}, {0,1,0,1}, {0,0,0,0}, {0,0,1,1}, {0,1,2,3}, {0,1,0,1}, {0,0,0,0}, {0,0,1,1} };   /* dma.cpp:89-92 */
    int ok = 1; for (unsigned i = 0; i < 8; i++) { if (g->unit_bytes[i] != len[i] || memcmp(g->b_offset[i], off[i], 4)) ok = 0; }
    CHECK(ok, "unit lengths and B-bus offsets (dma.cpp:177, 87-92)"); }
  /* the refresh: five times (6 + 2) clocks (timing.cpp:56-60); position 530 + 8 - dmaCounter() = 538 - (counter.cpu & 7) at the line start (timing.cpp:113,
   * cpu.cpp:129); once per line (timing.cpp:114) */
  const HaltShape *r = H(HALT_ROLE_REFRESH), *in = H(HALT_ROLE_HDMA_INIT), *ln = H(HALT_ROLE_HDMA_LINE), *dm = H(HALT_ROLE_DMA_START);
  CHECK(r->length_clocks == 40 && r->pos_base == 538 && r->pos_align_sign == -1 && r->pos_align_mask == 7 && r->every_line == 1, "refresh: 40 clocks at 538 - (line & 7) every line");
  /* HDMA init: 12 + dmaCounter() at line 0 (timing.cpp:106, 104); line request 1104 on visible lines (timing.cpp:117-119) */
  CHECK(in->pos_base == 12 && in->pos_align_sign == 1 && in->pos_align_mask == 7 && in->on_line_first == 0 && in->every_line == 0, "HDMA init at 12 + (line 0 & 7)");
  CHECK(ln->pos_base == 1104 && ln->every_line == 1, "HDMA line request at 1104");
  CHECK(r->line_clocks == 1364, "line 1364 (timing.cpp:128 counts 1364 per line; the PPUcounter itself is not in the copy)");
  /* seen: a request is checked at every step end; a read's last step is 4 clocks (cpu-memory.cpp:15-20, 41); a write or internal cycle is one step */
  CHECK(r->seen_check_read_lead == 4 && r->native_seen_read_lead == 4 && in->seen_check_read_lead == 4 && ln->seen_check_read_lead == 4 && in->native_seen_read_lead == 4 && ln->native_seen_read_lead == 4, "seen 4 before a read's end and at every cycle end");
  CHECK(dm->seen_check_read_lead == 0 && dm->native_seen_read_lead == 0, "a general DMA is raised by a write (io.cpp:236): seen at the write's end only");
  /* HDMA/DMA take the bus at dmaEdge(), the start of a cycle, one cycle after the one that saw them (timing.cpp:179-209); the refresh runs inside step() */
  CHECK(in->takes_bus_after_seen == 1 && ln->takes_bus_after_seen == 1 && dm->takes_bus_after_seen == 1 && r->takes_bus_after_seen == 0, "lag: HDMA/DMA after the next cycle, refresh at its check");
  /* publication: the refresh stall starts INSIDE the read's step sequence, 4 clocks before its end (timing.cpp:53-61 after step<speed-4>); HDMA, DMA take the bus at
   * the start of a cycle: a cycle boundary */
  CHECK(r->publish_rule == HALT_PUBLISH_MID_READ && r->native_publish_rule == HALT_PUBLISH_MID_READ, "refresh published 4 clocks before a read's end (D7)");
  CHECK(in->publish_rule == HALT_PUBLISH_CYCLE_END && ln->publish_rule == HALT_PUBLISH_CYCLE_END && dm->publish_rule == HALT_PUBLISH_CYCLE_END &&
        in->native_publish_rule == HALT_PUBLISH_CYCLE_END && ln->native_publish_rule == HALT_PUBLISH_CYCLE_END && dm->native_publish_rule == HALT_PUBLISH_CYCLE_END,
        "HDMA init, HDMA line, DMA start published at a cycle boundary (dmaEdge)");
  /* the publication helper follows the rule: a read's point in its first part is published 4 before the cycle's end */
  for (unsigned li = 0; li < 3; li++) {
    const unsigned len = li == 0 ? 6 : li == 1 ? 8 : 12;
    for (unsigned p = 1; p <= len; p++) {
      const uint64_t e = 100 + len, pt = 100 + p;
      CHECK(halt_shape_publish_at(r, e, len, 1, pt) == (p <= len - 4 ? e - 4 : e), "refresh published mid-read: read len %u point %u", len, p);
      CHECK(halt_shape_publish_at(r, e, len, 0, pt) == e, "refresh published at the end of a non-read cycle: len %u point %u", len, p);
    }
  }
  /* bsnes has no delay of a DMA start by an HDMA init event: HDMA pending and DMA pending are both served by one dmaEdge, HDMA first (timing.cpp:181-202) */
  CHECK(in->init_event_cycles == 0 && in->init_event_cycle_clocks == 0, "no HDMA-init delay of a DMA start in bsnes");
  for (int ev = -40; ev < 60; ev += 2) CHECK(halt_shape_dma_start_delay(in, 1000 + (uint64_t)(int64_t)ev, 1000, 1006, 1012) == 0, "start delay 0 (event %d)", ev);
}

/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (D) the three data field groups of the uniform DMA format (landing granularity per event kind per part, the nested-unit charge, the same-edge order),
 * against a model of the COMPLETE bsnes dmaEdge (cpu/timing.cpp:165-216 with hdmaRequested, cpu/dma.cpp:16-122): the nested HDMA runs after
 * `step(8 - dmaCounter())` (not counted in counter.dma), `counter.dma += 8; step<8,0>()` and its work (counted), with no tail; an HDMA request is seen
 * only at an edge where age = hcounter - position is != 0 (age >= 16 while the channel loop runs, dmaTransferring); the refresh runs inside every step(). */
static int dmaActive, dmaPending, hdmaPending, hdmaMode, dmaTransferring, hd_trig, hd_armed, dma_left;
static uint64_t hd_pos[2], hd_land_at, hd_work_at, hd_end_at;
static unsigned cc_count;
static int hdma_enable_any(void) { for (unsigned i = 0; i < 8; i++) if (ch[i].hdmaEnable) return 1; return 0; }
static int hdma_active_any(void) { for (unsigned i = 0; i < 8; i++) if (ch[i].hdmaEnable && !ch[i].completed) return 1; return 0; }
static void trig_check(void) {   /* timing.cpp:63-78, after the refresh block of step() */
  if (hd_armed && !hd_trig && cnt_cpu >= hd_pos[hdmaMode]) { hd_trig = 1; if (hdmaMode == 0 ? hdma_enable_any() : hdma_active_any()) hdmaPending = 1; }
}
static void step2(unsigned n) {   /* step<n,s>(): the refresh block, then the HDMA triggers */
  step(n); trig_check();
}
static int hdma_requested(void) {   /* timing.cpp:213-217 */
  if (!hdmaPending) return 0;
  const uint64_t age = cnt_cpu - hd_pos[hdmaMode];
  return dmaTransferring ? age >= 16 : age != 0;
}
static void dma_edge(void);
static void dchstep(unsigned n) { cnt_dma += n; step2(n); }
static void sim_dma_run(const unsigned *nb, unsigned nch) {   /* dma.cpp:16-22, Channel::dmaRun 107-122 */
  cnt_dma += 8; step2(8);
  dma_edge();
  dmaTransferring = 1;
  for (unsigned c = 0; c < nch; c++) {
    dchstep(8); dma_edge();
    for (unsigned b = 0; b < nb[c]; b++) { dchstep(4); dchstep(4); dma_edge(); }
  }
  dmaTransferring = 0;
  dma_left = 0;
}
static const unsigned *s_nb; static unsigned s_nch;
static void dma_edge(void) {   /* timing.cpp:165-206 */
  if (dmaActive) {
    if (hdma_requested()) {
      hdmaPending = 0;
      if (hdma_enable_any()) {
        hd_land_at = cnt_cpu;
        if (!dma_left) { cnt_dma = 8 - (cnt_cpu & 7); step2((unsigned)cnt_dma); }
        else step2(8 - (unsigned)(cnt_cpu & 7));
        hd_work_at = cnt_cpu;
        hdmaMode == 0 ? hdma_setup() : hdma_run();
        trig_check();
        if (!dma_left) { step2(cc_count - (unsigned)(cnt_dma % cc_count)); dmaActive = 0; }
        hd_end_at = cnt_cpu;
      } else if (!dma_left) dmaActive = 0;
    }
    if (dmaPending) {
      dmaPending = 0;
      if (dma_left) {
        cnt_dma = 8 - (cnt_cpu & 7); step2((unsigned)cnt_dma);
        sim_dma_run(s_nb, s_nch);
        step2(cc_count - (unsigned)(cnt_dma % cc_count));
        dmaActive = 0;
      }
    }
  }
  if (!dmaActive && (dmaPending || hdma_requested())) dmaActive = 1;
}
static void sim_reset(uint64_t start) {
  dmaActive = dmaPending = hdmaPending = hdmaMode = dmaTransferring = hd_trig = hd_armed = 0; dma_left = 0;
  hd_land_at = hd_work_at = hd_end_at = 0; refresh_on = 0; refresh_done = 0; refresh_at = 0; line_start = 0;
  cnt_cpu = start; cnt_dma = 0;
}
static unsigned line_work_from_flags(const Ch *snap) {
  unsigned work = 0;
  for (unsigned i = 0; i < 8; i++) {
    if (!(snap[i].hdmaEnable && !snap[i].completed)) continue;
    work += dma_shape_hdma_line_work(hd, snap[i].mode, snap[i].indirect, tr_flag[i], rl_flag[i], tm_flag[i], ll_flag[i]);
  }
  return work;
}
static void test_new_fields(void) {
  const DmaShape *g = D(QM_UNIT_DMA_GENERAL);
  hd = D(QM_UNIT_DMA_HDMA);
  const unsigned ccs[3] = { 6, 8, 12 };
  unsigned landed = 0, nolanded = 0, refl = 0, hdl = 0, same = 0;
  for (unsigned it = 0; it < 6000; it++) {
    cc_count = ccs[rnd(3)];
    const unsigned nch = 1 + rnd(3);
    unsigned nb[3]; uint32_t bytes[3]; for (unsigned c = 0; c < nch; c++) { nb[c] = 1 + rnd(14); bytes[c] = nb[c]; }
    const uint64_t start = 1000000 + 2 * rnd(4000);
    const unsigned align = 8 - (unsigned)(start & 7);
    const uint64_t body = dma_shape_body_clocks(g, nch, bytes), setup_end = align + g->setup_clocks, slots_end = setup_end + body;
    DmaLayout lay; dma_shape_layout_general(g, align, nch, bytes, cc_count, &lay);
    const int64_t p = 1 + rnd((uint32_t)(slots_end + 30));
    const int mode = rnd(3) == 0 ? 0 : 1;
    random_channels(1 + rnd(6));
    int any = 0; for (unsigned i = 0; i < 8; i++) any |= ch[i].hdmaEnable; if (!any) ch[0].hdmaEnable = 1;
    Ch snap[8]; memcpy(snap, ch, sizeof ch);
    /* HDMA request at start + p while a general DMA runs (HDMA channels are not the DMA's: no "HDMA stops the DMA") */
    sim_reset(start);
    s_nb = nb; s_nch = nch; dma_left = 1; dmaActive = dmaPending = 1;
    hd_armed = 1; hdmaMode = mode; hd_pos[mode] = start + (uint64_t)p; hd_pos[1 - mode] = ~0ull / 2;
    s_work = 0;
    dma_edge();
    const uint64_t total = cnt_cpu - start;
    const uint64_t e = dma_shape_land(g, &lay, p, QM_EVENT_HALT_HDMA);
    if (hd_land_at) {
      landed++;
      CHECK(e == hd_land_at - start, "HDMA request at %" PRId64 " (set-up end %" PRIu64 ", slots end %" PRIu64 ", mode %d): bsnes edge %" PRIu64 ", table %" PRIu64, p, setup_end, slots_end, mode, hd_land_at - start, e);
      const unsigned W = mode == 0 ? s_work : line_work_from_flags(snap);
      uint64_t counted, ntot = dma_shape_nested_clocks(hd, hd_land_at, W, &counted);
      CHECK(hd_end_at - hd_land_at == ntot, "nested HDMA length: bsnes %" PRIu64 ", table %" PRIu64 " (work %u)", hd_end_at - hd_land_at, ntot, W);
      CHECK(total == dma_shape_halt_clocks_nested(g, start, body, cc_count, ntot, counted, NULL, NULL), "DMA with a nested HDMA: bsnes %" PRIu64 ", table %" PRIu64, total,
            dma_shape_halt_clocks_nested(g, start, body, cc_count, ntot, counted, NULL, NULL));
    } else {
      nolanded++;
      CHECK(e == UINT64_MAX && total == dma_shape_halt_clocks(g, start, body, cc_count, NULL, NULL), "HDMA request at %" PRId64 ": not served inside the DMA (table edge %" PRIu64 ")", p, e);
    }
    /* a refresh at start + p: the first step end at or after it, in every part (the tail's end included), never counted in the tail */
    sim_reset(start); s_nb = nb; s_nch = nch; dma_left = 1; dmaActive = dmaPending = 1;
    refresh_on = 1; refresh_pos = start + (uint64_t)p;
    dma_edge();
    uint64_t tail_plain; (void)dma_shape_halt_clocks(g, start, body, cc_count, NULL, &tail_plain);
    dma_shape_layout_general(g, align, nch, bytes, tail_plain, &lay);
    const uint64_t er = dma_shape_land(g, &lay, p, QM_EVENT_HALT_REFRESH);
    if (refresh_done) { refl++; CHECK(er == refresh_at - start, "refresh at %" PRId64 " in a DMA: bsnes %" PRIu64 ", table %" PRIu64, p, refresh_at - start, er); }
    else CHECK(er == UINT64_MAX, "refresh at %" PRId64 " beyond the DMA: table says %" PRIu64, p, er);
    /* nested HDMA, then a refresh inside the HDMA's own steps */
    if (hd_land_at || 1) {
      sim_reset(start); s_nb = nb; s_nch = nch; dma_left = 1; dmaActive = dmaPending = 1;
      memcpy(ch, snap, sizeof ch);
      hd_armed = 1; hdmaMode = mode; hd_pos[mode] = start + (uint64_t)(setup_end + 1); hd_pos[1 - mode] = ~0ull / 2;
      dma_edge();
      if (hd_land_at) {
        const unsigned W = mode == 0 ? s_work : line_work_from_flags(snap);
        uint64_t counted, ntot = dma_shape_nested_clocks(hd, hd_land_at, W, &counted);
        DmaLayout hl; dma_shape_layout_hdma(hd, hd_work_at - hd_land_at, W, 0, &hl);
        const int64_t q = 1 + rnd((uint32_t)ntot + 8);
        const uint64_t land1 = hd_land_at;
        memcpy(ch, snap, sizeof ch);
        sim_reset(start); s_nb = nb; s_nch = nch; dma_left = 1; dmaActive = dmaPending = 1;
        hd_armed = 1; hdmaMode = mode; hd_pos[mode] = start + (uint64_t)(setup_end + 1); hd_pos[1 - mode] = ~0ull / 2;
        refresh_on = 1; refresh_pos = land1 + (uint64_t)q;
        dma_edge();
        const uint64_t eh = dma_shape_land(hd, &hl, q, QM_EVENT_HALT_REFRESH);
        if (refresh_done && hd_land_at == land1 && refresh_at >= land1 && refresh_at - land1 <= ntot) {
          hdl++;
          CHECK(eh == refresh_at - land1, "refresh at %" PRId64 " inside a nested HDMA: bsnes %" PRIu64 ", table %" PRIu64, q, refresh_at - land1, eh);
        }
      }
    }
    /* same edge: HDMA and DMA pending together at one dmaEdge: HDMA first (nested charge, discarded from the DMA's rounding), the DMA realigns */
    memcpy(ch, snap, sizeof ch);
    sim_reset(start); s_nb = nb; s_nch = nch; dma_left = 1; dmaActive = dmaPending = 1; cc_count = ccs[rnd(3)];
    hdmaPending = 1; hdmaMode = mode; hd_pos[mode] = start - 2 - 2 * rnd(20); hd_pos[1 - mode] = ~0ull / 2;
    s_work = 0;
    dma_edge();
    {
      const uint64_t st = cnt_cpu - 0; (void)st;
      const unsigned W = mode == 0 ? s_work : line_work_from_flags(snap);
      same++;
      CHECK(hd_land_at == start, "same edge: HDMA runs at the shared edge");
      const uint64_t want = dma_shape_same_edge_halt(hd, W, g, start, body, cc_count);
      CHECK(cnt_cpu - start == want, "same edge: HDMA then DMA: bsnes %" PRIu64 ", table %" PRIu64, cnt_cpu - start, want);
    }
  }
  CHECK(landed > 500 && nolanded > 200 && refl > 1000 && hdl > 200 && same == 6000, "the random cases reach every branch (landed %u not %u refresh %u hdma-refresh %u same %u)", landed, nolanded, refl, hdl, same);
  /* a standalone HDMA (no DMA) is cut by a refresh at its step ends, the tail's end included */
  unsigned sl = 0;
  for (unsigned it = 0; it < 3000; it++) {
    cc_count = ccs[rnd(3)];
    random_channels(1 + rnd(6));
    int any = 0; for (unsigned i = 0; i < 8; i++) any |= ch[i].hdmaEnable; if (!any) ch[0].hdmaEnable = 1;
    Ch snap[8]; memcpy(snap, ch, sizeof ch);
    const uint64_t start = 4000000 + 2 * rnd(4000);
    const int mode = rnd(3) == 0 ? 0 : 1;
    sim_reset(start); dmaActive = 1; hdmaPending = 1; hdmaMode = mode; hd_pos[mode] = start - 4; hd_pos[1 - mode] = ~0ull / 2; s_work = 0;
    dma_edge();
    const unsigned W = mode == 0 ? s_work : line_work_from_flags(snap);
    uint64_t su, tl; const uint64_t tot = dma_shape_halt_clocks(hd, start, W, cc_count, &su, &tl);
    CHECK(cnt_cpu - start == tot, "standalone HDMA length (old formula still right): %" PRIu64 " vs %" PRIu64, cnt_cpu - start, tot);
    DmaLayout hl; dma_shape_layout_hdma(hd, 8 - (unsigned)(start & 7), W, tl, &hl);
    const int64_t q = 1 + rnd((uint32_t)tot + 6);
    memcpy(ch, snap, sizeof ch);
    sim_reset(start); dmaActive = 1; hdmaPending = 1; hdmaMode = mode; hd_pos[mode] = start - 4; hd_pos[1 - mode] = ~0ull / 2; s_work = 0;
    refresh_on = 1; refresh_pos = start + (uint64_t)q;
    dma_edge();
    const uint64_t eh = dma_shape_land(hd, &hl, q, QM_EVENT_HALT_REFRESH);
    if (refresh_done) { sl++; CHECK(eh == refresh_at - start, "refresh at %" PRId64 " in a standalone HDMA: bsnes %" PRIu64 ", table %" PRIu64, q, refresh_at - start, eh); }
    else CHECK(eh == UINT64_MAX, "refresh beyond the standalone HDMA: %" PRIu64, eh);
  }
  CHECK(sl > 1500, "standalone HDMA refresh cases reached (%u)", sl);
}
/* the values, with the bsnes line each comes from */
static void test_new_values(void) {
  const DmaShape *g = D(QM_UNIT_DMA_GENERAL), *h = D(QM_UNIT_DMA_HDMA);
  const DmaNative *gn = &g->native, *hn = &h->native;
  /* landing: HDMA is served by a nested dmaEdge() after the set-up step<8> (dma.cpp:19; dmaTransferring not yet set: age != 0), after each channel's step<8>
   * (dma.cpp:111) and each byte (dma.cpp:117) (dmaTransferring: age >= 16, timing.cpp:213-217); never during the tail (a step(uint), no edge after it) */
  CHECK(gn->landing.land[DMA_LK_HDMA][0] == DMA_LAND_PART_END && gn->landing.land[DMA_LK_HDMA][1] == DMA_LAND_SLOT && gn->landing.land[DMA_LK_HDMA][2] == DMA_LAND_NONE, "DMA: HDMA lands at the set-up end, then slot ends, never in the tail");
  CHECK(gn->landing.min_age[DMA_LK_HDMA][0] == 1 && gn->landing.min_age[DMA_LK_HDMA][1] == 16 && gn->landing.min_age[DMA_LK_HDMA][2] == 0, "DMA: HDMA age != 0 at the set-up end, >= 16 in the channel loop (timing.cpp:216)");
  /* the refresh is checked after every step<> of the DMA: the align step, the 8-clock set-up, the 8-clock channel step, the two 4-clock halves of a byte, the tail step */
  CHECK(gn->landing.land[DMA_LK_REFRESH][0] == DMA_LAND_STEP && gn->landing.land[DMA_LK_REFRESH][1] == DMA_LAND_STEP && gn->landing.land[DMA_LK_REFRESH][2] == DMA_LAND_STEP, "DMA: refresh at every step end (timing.cpp:53)");
  CHECK(gn->landing.slot_step == 4 && gn->landing.channel_step == 8, "DMA: a byte is two 4-clock steps (dma.cpp:64-69), a channel overhead one 8-clock step (dma.cpp:110)");
  CHECK(hn->landing.land[DMA_LK_HDMA][0] == DMA_LAND_NONE && hn->landing.land[DMA_LK_HDMA][1] == DMA_LAND_NONE && hn->landing.land[DMA_LK_HDMA][2] == DMA_LAND_NONE, "HDMA: no HDMA cuts an HDMA (a pending one is served after it)");
  CHECK(hn->landing.land[DMA_LK_REFRESH][0] == DMA_LAND_STEP && hn->landing.land[DMA_LK_REFRESH][1] == DMA_LAND_STEP && hn->landing.land[DMA_LK_REFRESH][2] == DMA_LAND_STEP && hn->landing.slot_step == 4 && hn->landing.channel_step == 4,
        "HDMA: a refresh cuts it at 4-clock step ends (readA, dma.cpp:64-69), also nested");
  /* nested charge: dmaEdge() timing.cpp:173-190 (complete source: an else branch aligns with step(8 - dmaCounter()) outside counter.dma), hdmaRun dma.cpp:35-41 */
  CHECK(hn->nested.defined && hn->nested.align_grid == 8 && !hn->nested.align_counts && hn->nested.setup_counts && !hn->nested.tail, "HDMA nested: align step (8 - dmaCounter(), not in counter.dma), 8 + work counted, no tail");
  /* same edge: dmaEdge() runs the HDMA branch before the DMA branch (timing.cpp:170-195); the DMA branch assigns counter.dma again (timing.cpp:197) */
  CHECK(hn->same_edge.defined && hn->same_edge.rank < g->native.same_edge.rank && hn->same_edge.unaligned && g->native.same_edge.realign, "same edge: HDMA first with the nested charge, the DMA realigns");
}


/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (E) the auto-joypad busy window (cpu/timing.cpp:212-264, cpu/io.cpp:41, cpu/cpu.hpp:123): joypadEdge() runs every 128 clocks of counter.cpu (stepOnce, timing.cpp:11);
 * on the V-blank line (vcounter == vdisp), at a counter.cpu multiple of 256 with hcounter in 130..384, autoJoypadCounter becomes 0; every later edge counts up and
 * $4212 bit 0 is set while the counter is below 33: 33 x 128 = 4224 clocks. The counter is idle (33) otherwise. */
static void test_joypad(void) {
  const DevTable *tb = scpu_event_table(DEV_REF_BSNES), *tf = scpu_event_table(DEV_REF_FPGA);
  const DevEntry *b = dev_entry(tb, SCPU_E_AUTOJOY_BUSY);
  unsigned started = 0, none = 0;
  for (unsigned it = 0; it < 4000; it++) {
    const uint64_t vbl = 1000000 + 2 * (uint64_t)rnd(100000);   /* the V-blank line's first clock: any even counter.cpu */
    /* the model: every clock pair, counter.cpu += 2; an edge every 128 */
    unsigned counter = 33; uint64_t first = 0, last = 0;
    for (uint64_t t = vbl; t < vbl + 1364 + 4400; t += 2) {
      const uint64_t h = t - vbl;                 /* hcounter on the vblank line (and, beyond 1364, the next lines: vcounter != vdisp) */
      if ((t & 127) == 0) {
        if (h < 1364 && (t & 255) == 0 && h >= 130 && h <= 384) counter = 0; else if (counter < 33) counter++;
      }
      if (counter < 33) { if (!first) first = t; last = t; }
    }
    const uint64_t st = scpu_autojoy_start(DEV_REF_BSNES, vbl), en = scpu_autojoy_end(DEV_REF_BSNES, vbl);
    /* the window 130..384 holds 128 even clocks of every 256: a start always exists (hcounter is even) */
    started += first != 0;
    CHECK(first && st == first && en == last + 2 && en - st == 4224, "auto-joypad busy: model [%" PRIu64 ", %" PRIu64 "), table [%" PRIu64 ", %" PRIu64 ")", first, last + 2, st, en);
  }
  CHECK(started == 4000 && none == 0, "joypad cases all start (%u)", started);
  CHECK(b->length == 4224 && b->due == 130 && b->period == 256 && b->phase == 0 && b->count == 1, "bsnes autojoy_busy: 4224 from the first 256-multiple at or after clock 130 of the V-blank line, one line (timing.cpp:223, io.cpp:41)");
  CHECK(dev_entry(tf, SCPU_E_AUTOJOY_BUSY)->length == 4352 && dev_entry(tf, SCPU_E_AUTOJOY_BUSY)->count == 6, "the fpga row keeps the old core's value (not changed here)");
  const QmShapeTable *u = scpu_unit_shapes(DEV_REF_BSNES); unsigned n = 0;
  const QmEdge *e = u->edges(u->table, SCPU_U_AUTOJOY_READ, 0, &n);
  CHECK(u->length(u->table, SCPU_U_AUTOJOY_READ, 0) == 4224 && n == 17 && e[0].offset == 0 && e[1].offset == 3 * 128 && e[16].offset == 33 * 128, "bsnes read unit: 4224; the joy registers change at counter 0 (cleared) and at the odd counters 3..33 (timing.cpp:231-264)");
}

/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (F) SA-1 DMA (sa1/dma.cpp:2-47): each byte of a normal DMA is SA-1 step()s, then conflict tests evaluated after the steps so far; the ROM read is part of the step
 * (no word lead: rom.readSA1 is called after the steps); no S-CPU event cuts it (it runs inside the register write that starts it, in the writer's thread); character
 * conversion (dma.cpp:49-130) calls no step(). */
typedef struct { unsigned rom[8], bw[8], ir[8]; } CfState;   /* conflict() of each memory after n steps of this byte */
static int cf_fn(void *ctx, unsigned steps, unsigned mask) {
  const CfState *c = ctx;
  return ((mask & (1u << BUS_MEM_ROM)) && c->rom[steps]) || ((mask & (1u << BUS_MEM_BWRAM)) && c->bw[steps]) || ((mask & (1u << BUS_MEM_IRAM)) && c->ir[steps]);
}
static unsigned model_sa1_byte(unsigned kind, const CfState *c) {   /* dma.cpp:8-45 */
  unsigned n = 0;
  if (kind == 2) { n = 2; if (c->bw[n]) n++; if (c->bw[n]) n++; }                                  /* ROM -> BW-RAM */
  else if (kind == 1) { n = 1; if (c->ir[n] || c->rom[n]) n++; if (c->ir[n]) n++; }               /* ROM -> I-RAM */
  else if (kind == 4) { n = 2; if (c->bw[n] || c->ir[n]) n++; if (c->bw[n]) n++; }                /* BW-RAM -> I-RAM */
  else if (kind == 3) { n = 2; if (c->bw[n] || c->ir[n]) n++; if (c->bw[n]) n++; }                /* I-RAM -> BW-RAM */
  return n;
}
static void test_sa1_dma(void) {
  unsigned ns; const DmaShape *b = sa1_dma_shapes(SHAPE_REF_BSNES, &ns), *f = sa1_dma_shapes(SHAPE_REF_FPGA, &ns);
  const DmaShape *n = dma_shape_find(b, ns, QM_UNIT_DMA_SA1), *fn = dma_shape_find(f, ns, QM_UNIT_DMA_SA1), *cc = dma_shape_find(b, ns, QM_UNIT_DMA_SA1_CC);
  CHECK(n && fn && cc, "SA-1 DMA entries");
  for (unsigned k = 0; k < 5; k++) CHECK(n->lead_by_kind[k] == 0, "bsnes: no first-word lead of a ROM-sourced transfer (the ROM read is inside the step, dma.cpp:20,28)");
  CHECK(fn->lead_by_kind[1] == 2 && fn->lead_by_kind[2] == 2, "fpga row keeps the old core's lead");
  CHECK(n->slot_by_kind[1] == 1 && n->slot_by_kind[2] == 2 && n->slot_by_kind[3] == 2 && n->slot_by_kind[4] == 2, "bsnes slots: ROM->I-RAM 1, others 2 (dma.cpp:20,12,36,28)");
  CHECK(!memcmp(n->slot_by_kind, fn->slot_by_kind, sizeof n->slot_by_kind), "slots equal across references");
  CHECK(n->edge_granularity == DMA_EDGE_NONE && !(n->cut_setup | n->cut_slot | n->cut_end), "no event cuts an SA-1 DMA");
  CHECK((cc->flags & DMA_F_NO_BUS_CLOCKS) && cc->slot_clocks == 0, "conversion DMA calls no step() (dma.cpp:49-130)");
  unsigned reach = 0;
  for (unsigned it = 0; it < 20000; it++) {
    CfState c; for (unsigned i = 0; i < 8; i++) { c.rom[i] = rnd(3) == 0; c.bw[i] = rnd(3) == 0; c.ir[i] = rnd(3) == 0; }
    for (unsigned k = 1; k < 5; k++) {
      const unsigned want = model_sa1_byte(k, &c), got = dma_shape_sa1_slot_clocks(n, k, cf_fn, &c);
      CHECK(got == want, "SA-1 DMA byte kind %u: bsnes %u clocks, table %u", k, want, got);
      reach += want > n->slot_by_kind[k];
    }
  }
  CHECK(reach > 20000, "conflicts reached (%u)", reach);
  /* no conflict anywhere: the conflict-free slot */
  CfState z; memset(&z, 0, sizeof z);
  for (unsigned k = 1; k < 5; k++) CHECK(dma_shape_sa1_slot_clocks(n, k, cf_fn, &z) == n->slot_by_kind[k], "conflict-free slot = slot_by_kind");
  CHECK(dma_shape_sa1_slot_clocks(fn, 1, cf_fn, &z) == 1 && dma_shape_sa1_slot_clocks(fn, 1, NULL, NULL) == 1, "the fpga row has no conflict tests");
}
/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (G) Cx4 DMA (processor/hg51b/hg51b.cpp:19-23,98-114): per byte step(wait(source)) then step(wait(target)); wait = 1 + the region's wait register for the cartridge ROM or RAM,
 * 0 for any other address (the data RAM, I/O); a same-space transfer locks. Cx4 clocks at the chip's own 20 MHz. */
static void test_cx4_dma(void) {
  unsigned ns; const DmaShape *b = cx4_dma_shapes(SHAPE_REF_BSNES, &ns), *f = cx4_dma_shapes(SHAPE_REF_FPGA, &ns);
  for (unsigned it = 0; it < 4000; it++) {
    const unsigned wr = rnd(8), wa = rnd(8), src = rnd(3), dst = rnd(3);
    if (src == dst && src != DMA_SPACE_OTHER) continue;   /* wedges */
    const unsigned w[3] = { 0, 1 + wr, 1 + wa };
    CHECK(dma_shape_cx4_byte_clocks(b, src, dst, wr, wa) == w[src] + w[dst], "Cx4 DMA byte src %u dst %u waits %u/%u: bsnes %u, table %u", src, dst, wr, wa, w[src] + w[dst], dma_shape_cx4_byte_clocks(b, src, dst, wr, wa));
  }
  CHECK(b->native.device.access_other_adjust == -1 && f->native.device.access_other_adjust == 0, "bsnes: an access outside ROM and RAM costs 0 (base 1 - 1); the old core and fpga rows cost 1");
  CHECK(dma_shape_cx4_byte_clocks(f, DMA_SPACE_ROM, DMA_SPACE_OTHER, 3, 3) == 4 + 1 - 1 && dma_shape_cx4_byte_clocks(f, DMA_SPACE_RAM, DMA_SPACE_OTHER, 0, 0) == 1 + 1, "fpga row: other = 1, the source adjust for a data-RAM destination");
  CHECK(b->clock_num == 21477272 && b->clock_den == 20000000 && (b->overrides & DMA_OV_BUS_LOCK) && !(b->flags & DMA_F_HALTS_CPU) && b->edge_granularity == DMA_EDGE_NONE, "own clock, bus lock, no halt of the S-CPU, no cuts");
}

/* ------------------------------------------------------------------------------------------------------------------------------------------------
 * (H) the PPU counter and what the CPU does with it (sfc/ppu/counter/counter-inline.hpp tickScanline, sfc/cpu/timing.cpp:63-78,100-130, sfc/ppu/io.cpp:643-654):
 * line lengths, the short line, interlace, vdisp, the HDMA line bound, init and line only when HDMA is enabled / active at the trigger. */
static void test_ppu_counter(void) {
  const HaltShape *ln = H(HALT_ROLE_HDMA_LINE), *in = H(HALT_ROLE_HDMA_INIT), *rf = H(HALT_ROLE_REFRESH);
  unsigned short_seen = 0, long_frames = 0;
  for (unsigned frame = 0; frame < 40; frame++) {
    /* model of PPUcounter: time.vperiod 262, interlace captured at V=128 (a per-frame constant here), field toggles at the wrap */
    const int interlace = rnd(2), start_field = rnd(2);
    int field = start_field; unsigned vperiod = 262, vcounter = 0;
    unsigned lines = 0;
    for (;;) {
      unsigned hperiod = 1364;
      if (!interlace && field == 1 && vcounter == 240) hperiod -= 4;   /* NTSC */
      CHECK(halt_shape_native_line_clocks(ln, vcounter, field, interlace) == hperiod, "line %u field %d interlace %d: bsnes %u, table %u", vcounter, field, interlace, hperiod, halt_shape_native_line_clocks(ln, vcounter, field, interlace));
      short_seen += hperiod == 1360;
      lines++;
      if (++vcounter == 128) vperiod += interlace && !field;
      if (vcounter == vperiod) { vperiod = 262; vcounter = 0; field ^= 1; break; }
    }
    CHECK(lines == halt_shape_native_field_lines(ln, start_field, interlace), "frame lines (field %d interlace %d): bsnes %u, table %u", start_field, interlace, lines, halt_shape_native_field_lines(ln, start_field, interlace));
    long_frames += lines == 263;
  }
  CHECK(short_seen > 3 && long_frames > 3, "short lines and 263-line frames reached (%u, %u)", short_seen, long_frames);
  /* vdisp (ppu/io.cpp:654: display.vdisp = !io.overscan ? 225 : 240, updated by the $2133 write itself) */
  CHECK(halt_shape_vdisp(ln, 0) == 225 && halt_shape_vdisp(ln, 1) == 240 && ln->native.vdisp_live == 1, "vdisp 225 / 240, taken from the register as written (not latched at line 225)");
  /* HDMA triggers: CPU::scanline sets hdmaPosition only when vcounter < vdisp (timing.cpp:116-119) and step() sets the request only if hdmaActive() (timing.cpp:72-75); the init
   * only if hdmaEnable() when the setup position is reached, once per frame at V=0 (timing.cpp:64-69, 104-107) */
  unsigned on = 0, off = 0;
  for (unsigned it = 0; it < 3000; it++) {
    const unsigned v = rnd(263), vdisp = rnd(2) ? 225 : 240; const int active = rnd(2), enabled = rnd(2);
    const int want_line = v < vdisp && active;                       /* hdmaTriggered stays true on lines >= vdisp: no request */
    CHECK(halt_shape_hdma_line_on(ln, v, vdisp == 240, active) == want_line, "HDMA line at V=%u vdisp %u active %d: bsnes %d, table %d", v, vdisp, active, want_line, halt_shape_hdma_line_on(ln, v, vdisp == 240, active));
    CHECK(halt_shape_hdma_init_on(in, v, enabled) == (v == 0 && enabled), "HDMA init at V=%u enabled %d", v, enabled);
    on += want_line; off += !want_line;
  }
  CHECK(on > 300 && off > 300, "trigger cases reached");
  CHECK(ln->native.hdma_below_vdisp && ln->native.needs_active && in->native.needs_enabled && !rf->native.hdma_below_vdisp, "native flags by role");
}

int main(void) {
  test_formulas();
  test_landing();
  test_fields();
  test_new_fields();
  test_new_values();
  test_joypad();
  test_sa1_dma();
  test_cx4_dma();
  test_ppu_counter();
  if (fails) { fprintf(stderr, "dma_bsnes_source_test: %d of %d checks FAILED\n", fails, checks); return 1; }
  printf("dma_bsnes_source_test: %d checks PASS\n", checks);
  return 0;
}
