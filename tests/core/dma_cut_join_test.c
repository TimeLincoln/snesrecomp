#define _POSIX_C_SOURCE 200809L
/* The DMA family's rules between requests (designs/dma-cut-merge.md): MECHANICS. Each rule is a field of the execution model's DMA rule set (DmaFamily in
 * the general DMA's DmaNative row: ShapeScpuPoints.dma_native, else the model's own scpu DMA table rows); this file reads every value from the run's
 * EXECUTION model and checks that the board applies it, in every pair of bsnes / mesence / fpga (execution x cost). What each model's values should be,
 * with their sources, is checked by tests/shapes/exec_model_values_test.c. Tier: the interpreted path (core_scpu_step); the compiled tiers run the same
 * programs in tests/core/dma_cut_join_compiled_test.c.
 *
 * Every program is placed against one HDMA line request by calibration: two runs give the DMA's start and the clocks one delay-loop pass adds, then the
 * $420B write is swept in 2-clock steps (a row of 30 slots, j of them LDA #imm = 16 clocks, the rest NOP = 14) so the request falls before the DMA, at
 * its set-up end, at its first channel's overhead edge, after its first bytes, and (coarse steps) deep inside it.
 *
 * cut     D12: an HDMA clears the general-DMA enable of its channels (cancel_line: the line HDMA's active channels). The HDMA channel 1 is also in
 *         MDMAEN. Inside the running DMA, at the DMA unit offset P where the HDMA was inserted (the next DMA piece's offset): channel 1 cut before its
 *         overhead moves 0 bytes; at its overhead edge, keep_one_byte bytes; after byte k, k bytes; DAS = N - moved + das_residue (when a byte moved:
 *         the byte before the cut does not count down; at the edge after the channel's last byte too). A later channel not in HDMAEN moves all its
 *         bytes; channel 1 after another channel is dropped whole when the HDMA lands before it. The DMA and the HDMA are one halt. With the cut leaving
 *         no channel, the HDMA takes a tail of its own iff cut_hdma_tail. A model without the rule moves every byte.
 * join    D14: an HDMA request and a $420B write (channel 0, not in HDMAEN). E = the start of the first DMA-family halt after them. With join =
 *         DMA_JOIN_EDGE: the requests form one halt, the HDMA first and the DMA right after it (realigned, the refreshes due between), iff the later
 *         request is due by E - join_lead; else the DMA nests the HDMA (it came after the DMA's start) or two halts. Without join, never one halt with
 *         the HDMA first. With same_edge.shared_delay (one request per call): when the DMA was written before the HDMA's halt, the DMA follows it
 *         at the next call (the cost model's next HDMA edge in the resumed instruction: a gap of 1..48 clocks); an HDMA due by the DMA's call is
 *         never nested in it; a DMA halt before the HDMA's means the HDMA was requested after the DMA's start.
 * empty   D12 + D14: the HDMA channel is the DMA's only channel and the HDMA runs before its first byte, after the write: the DMA moves nothing (DAS
 *         unchanged); its halt (set-up and tail with no byte) is there iff empty_halts. Joined (bsnes): the HDMA ends the halt with a tail rounded
 *         over the carried counter (carried_counter: the previous DMA-family halt's counted clocks mod 24) plus its own set-up and work.
 * stale   D16: $420C = 0 written after the line's HDMA request was made, then $420B = 1 in the next instruction. With stale_accept the withdrawn
 *         request leaves its acceptance: the DMA lands one S-CPU cycle earlier than the same program with the $420C write before the request
 *         (lag 0: the end of the $420B write's cycle). The control: the same program with the STZ before the request (never made). Without the rule:
 *         the same landing both ways. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"
#include "core_scpu.h"
#include "shapes/dma_shape.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static const char *const k_models[3] = { "bsnes", "mesence", "fpga" };

typedef struct Asm { uint8_t b[0x800]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t adr) { e2(a, 0xa9, v); e3(a, 0x8d, adr); }   /* LDA #v STA adr (8-bit A) */

enum { EV_MAX = 1 << 15 };
typedef struct Rec { QmKind kind; uint64_t due; } Rec;
typedef struct Rig {
  const ShapeModel *em, *cm;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreSched s;
  uint8_t *rom;
  Rec rec[EV_MAX]; unsigned nrec;
} Rig;
static void tap(void *ctx, QmKind kind, uint64_t due) { Rig *r = ctx; if (r->nrec < EV_MAX) r->rec[r->nrec++] = (Rec){ kind, due }; }
static void rig_init(Rig *r, const char *exec, const char *cost, const Asm *main_code) {
  memset(r, 0, sizeof *r);
  r->em = shape_model_find(exec); r->cm = shape_model_find(cost);
  r->rom = calloc(0x10000, 1);
  memcpy(r->rom, main_code->b, main_code->n);
  r->rom[0x7fea] = 0x00; r->rom[0x7feb] = 0x90; r->rom[0x7fee] = 0x00; r->rom[0x7fef] = 0x91; r->rom[0x1000] = 0x40; r->rom[0x1100] = 0x40;
  r->b = calloc(1, sizeof *r->b); r->c = calloc(1, sizeof *r->c); r->p = calloc(1, sizeof *r->p);
  CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  CHECK(core_scpu_init_pair(r->c, &r->b->bus, r->em, r->cm)); CHECK(core_ppu_init(r->p, r->cm));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  r->b->tap = tap; r->b->tap_ctx = r;
  core_board_attach_sched(r->b, &r->s);
  core_scpu_set_pc(r->c, 0x008000); r->c->cpu->sp = 0x1ff;
}
static void rig_run(Rig *r, uint64_t until) { while (core_log_clock(&r->c->log) < until) core_scpu_step(&r->s, &r->s.member[0], r->c); }
static void rig_free(Rig *r) { core_scpu_free(r->c); core_ppu_free(r->p); core_board_free(r->b); free(r->c); free(r->p); free(r->b); free(r->rom); }

/* the run's execution model's DMA rules (the general row; the board composes the pair the same way) */
static const DmaNative *xnative(const char *exec, int hdma) {
  const ShapeScpuPoints *x = shape_model_scpu(shape_model_find(exec));
  if (x->dma_native) return &x->dma_native[hdma];
  unsigned m = 0; const DmaShape *set = scpu_dma_shapes(shape_ref_parse(exec, SHAPE_REF_BSNES), &m);   /* the set first: m is read after the call fills it */
  const DmaShape *e = dma_shape_find(set, m, hdma ? QM_UNIT_DMA_HDMA : QM_UNIT_DMA_GENERAL);
  return &e->native;
}
static DmaFamily FAM(const char *exec) { return xnative(exec, 0)->family; }
static DmaShape cost_shape(const char *cost, uint8_t kind) {
  unsigned n = 0; const DmaShape *set = scpu_dma_shapes(shape_ref_parse(cost, SHAPE_REF_BSNES), &n), *s = dma_shape_find(set, n, kind);
  return *s;
}

/* ---- the program: wait for the vblank, HDMA channel 1 (repeat entries, one byte to B $FF every line), wait for its end (the init ran), the DMA
 * registers, a delay loop of d passes, a row of 30 slots (j LDA #imm, 30 - j NOP), [$420C = 0], $420B = mdmaen, then a loop ---- */
typedef struct Cfg { uint8_t mdmaen; uint16_t n[3]; uint8_t stale; } Cfg;   /* bytes of channels 0, 1, 2; stale: STZ $420C before the $420B write */
static void build(Asm *a, const Cfg *c, unsigned d, unsigned j) {
  memset(a, 0, sizeof *a);
  e1(a, 0x18); e1(a, 0xfb); e2(a, 0xc2, 0x10);                                           /* CLC XCE REP #$10 */
  e3(a, 0xad, 0x4212); e2(a, 0x10, 0xfb);                                                 /* wait for vblank */
  static const uint16_t hregs[][2] = { { 0x4310, 0x00 }, { 0x4311, 0xff }, { 0x4312, 0x00 }, { 0x4313, 0x84 }, { 0x4314, 0x00 }, { 0x420c, 0x02 } };
  for (unsigned i = 0; i < sizeof hregs / sizeof hregs[0]; i++) sta(a, (uint8_t)hregs[i][1], hregs[i][0]);
  e3(a, 0xad, 0x4212); e2(a, 0x30, 0xfb);                                                 /* wait for its end (the init ran) */
  static const uint16_t src[3] = { 0x8a00, 0x8800, 0x8c00 };
  for (unsigned ch = 0; ch < 3; ch++) {
    if (!(c->mdmaen >> ch & 1)) continue;
    const uint16_t base = (uint16_t)(0x4300 + 0x10 * ch);
    if (ch != 1) { sta(a, 0x00, base); sta(a, 0xff, (uint16_t)(base + 1)); sta(a, 0x00, (uint16_t)(base + 4)); }   /* channel 1 shares the HDMA's DMAP/BBAD/bank */
    sta(a, (uint8_t)src[ch], (uint16_t)(base + 2)); sta(a, (uint8_t)(src[ch] >> 8), (uint16_t)(base + 3));
    sta(a, (uint8_t)c->n[ch], (uint16_t)(base + 5)); sta(a, (uint8_t)(c->n[ch] >> 8), (uint16_t)(base + 6));
  }
  e3(a, 0xa2, (uint16_t)d);
  const uint16_t dl = (uint16_t)(0x8000 + a->n);
  e1(a, 0xca); e2(a, 0xd0, (uint8_t)(dl - (0x8000 + a->n + 2)));                         /* DEX BNE */
  for (unsigned i = 0; i < 30; i++) { if (i < j) e2(a, 0xa9, 0x00); else e1(a, 0xea); }  /* j x LDA #0 (16), 30 - j x NOP (14) */
  e2(a, 0xa9, c->mdmaen);
  if (c->stale) e3(a, 0x9c, 0x420c);                                                      /* STZ $420C */
  e3(a, 0x8d, 0x420b);                                                                    /* STA $420B */
  e1(a, 0xea); e1(a, 0xea);
  e2(a, 0x80, 0xfe);
  if (a->n > 0x400) { fprintf(stderr, "program too long\n"); exit(2); }
  a->b[0x400] = 0xff; for (unsigned i = 0; i < 127; i++) a->b[0x401 + i] = 0x11;         /* $8400: 127 lines, one byte each (repeat) */
  a->b[0x480] = 0xff; for (unsigned i = 0; i < 127; i++) a->b[0x481 + i] = 0x22; a->b[0x500] = 0x00;
  for (unsigned i = 0; i < 0x200; i++) a->b[0x600 + i] = (uint8_t)(i + 1);
  a->n = 0x800;
}

/* ---- the run's facts: the $420B write's request, the halts around it ---- */
typedef struct Halt { uint64_t start, end; unsigned ng, nh; uint64_t g0, g1, h0, h1; uint64_t p_after_h; int h_before_g; } Halt;
typedef struct Facts {
  uint64_t w, h;            /* the DMA request's due; the HDMA request (its line) whose halt is the first at or after w - 1400 */
  Halt halt[4]; unsigned nhalt;
  unsigned hd, hh;          /* the halts holding the DMA's first piece and the HDMA's (nhalt: none) */
  uint32_t moved[3], das[3];
  uint64_t gap;             /* two halts: the second's start - the first's end */
} Facts;
static int fam_kind(uint8_t k) { return k == QM_UNIT_DMA_GENERAL || k == QM_UNIT_DMA_HDMA || k == QM_EVENT_HALT_REFRESH; }
static void facts(const Rig *r, const Cfg *c, Facts *f) {
  memset(f, 0, sizeof *f);
  f->w = UINT64_MAX;
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_HALT_DMA) { f->w = r->rec[i].due; break; }
  const CoreLog *l = &r->c->log;
  /* the halts with DMA-family pieces from w - 1400 on, in order (an HDMA line halt alone counts only near the DMA) */
  Halt cur; int open = 0; uint64_t prev_end = 0;
  for (size_t i = 0; i < l->count && f->nhalt < 4; i++) {
    const QmEntry *e = &l->e[i];
    if (e->start + 1400 < f->w) continue;
    if (!fam_kind(e->kind)) { if (open && (cur.ng || cur.nh)) f->halt[f->nhalt++] = cur; open = 0; continue; }
    if (!open || e->start != prev_end) { if (open && (cur.ng || cur.nh)) { if (f->nhalt < 4) f->halt[f->nhalt++] = cur; } memset(&cur, 0, sizeof cur); cur.start = e->start; open = 1; cur.p_after_h = UINT64_MAX; }
    if (e->kind == QM_UNIT_DMA_GENERAL) {
      if (!cur.ng) cur.g0 = e->start;
      cur.ng++; cur.g1 = e->start + e->length;
      if (cur.nh && cur.p_after_h == UINT64_MAX && e->start >= cur.h1) cur.p_after_h = e->unit_offset;
    }
    if (e->kind == QM_UNIT_DMA_HDMA) { if (!cur.nh) { cur.h0 = e->start; cur.h_before_g = cur.ng == 0; } cur.nh++; cur.h1 = e->start + e->length; }
    cur.end = prev_end = e->start + e->length;
  }
  f->hd = f->hh = f->nhalt;
  /* the HDMA halt of interest: the first one ending after w - 1400 that is within 3000 of w; the DMA's: the first with a general piece */
  for (unsigned i = 0; i < f->nhalt; i++) {
    if (f->hd == f->nhalt && f->halt[i].ng) f->hd = i;
    if (f->hh == f->nhalt && f->halt[i].nh && f->halt[i].h1 + 64 > f->w && f->halt[i].h0 < f->w + 3000) f->hh = i;   /* not the previous line's */
  }
  /* an HDMA halt before the DMA's and far from it is the previous line's: take the HDMA nearest the DMA */
  if (f->hh < f->nhalt && f->hd < f->nhalt && f->hh < f->hd && f->halt[f->hd].nh) f->hh = f->hd;
  if (f->hh < f->nhalt) for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_HALT_HDMA && r->rec[i].due <= f->halt[f->hh].h0) f->h = r->rec[i].due;
  static const uint16_t src[3] = { 0x8a00, 0x8800, 0x8c00 };
  for (unsigned ch = 0; ch < 3; ch++) {
    const uint8_t *g = r->b->dma[ch];
    f->moved[ch] = (uint16_t)((g[3] << 8 | g[2]) - src[ch]); f->das[ch] = (uint32_t)(g[6] << 8 | g[5]);
    if (!(c->mdmaen >> ch & 1)) f->moved[ch] = 0;
  }
  if (f->nhalt >= 2) f->gap = f->halt[1].start - f->halt[0].end;
}
static uint64_t run_one(const char *exec, const char *cost, const Cfg *c, unsigned d, unsigned j, Facts *f) {
  Asm a; build(&a, c, d, j);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a);
  rig_run(r, 262ull * 1364 + 20 * 1364 + (uint64_t)d * 40 + 9000);
  facts(r, c, f);
  rig_free(r); free(r);
  return f->hd < f->nhalt ? f->halt[f->hd].g0 : UINT64_MAX;
}
/* the delay (d) whose row of 30 slots moves the DMA's start through [target - 50, target + 10] */
typedef struct Cal { const char *exec, *cost; const Cfg *c; uint64_t s0, step; uint64_t h[8]; unsigned nh; } Cal;
static void calibrate(const char *exec, const char *cost, const Cfg *c, Cal *k) {
  Facts f0, f1;
  memset(k, 0, sizeof *k);
  k->exec = exec; k->cost = cost; k->c = c;
  k->s0 = run_one(exec, cost, c, 1, 0, &f0);
  const uint64_t s1 = run_one(exec, cost, c, 11, 0, &f1);
  k->step = (s1 - k->s0) / 10;
  /* the HDMA line requests after the first start: the board taps them as they are planned */
  Cfg live = *c; live.stale = 0;   /* the line requests (absolute times): with the HDMA left enabled */
  Asm a; build(&a, &live, 1, 0);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a);
  rig_run(r, k->s0 + 6 * 1364);
  for (unsigned i = 0; i < r->nrec && k->nh < 8; i++) if (r->rec[i].kind == QM_EVENT_HALT_HDMA && r->rec[i].due > k->s0 + 600) k->h[k->nh++] = r->rec[i].due;
  rig_free(r); free(r);
}
/* the delay whose j = 0 run starts the DMA in [target - 50, target - 50 + step) (the row then reaches past target + 10): the first guess from the calibration, then corrected by runs (the halts
 * between the calibration and the target add clocks the pass count does not see) */
static unsigned delay_for(const Cal *k, uint64_t target) {
  const uint64_t want = target > 50 ? target - 50 : 0;
  unsigned d = want > k->s0 ? (unsigned)((want - k->s0) / k->step) + 1u : 1u;
  for (unsigned it = 0; it < 8; it++) {
    Facts f; const uint64_t s = run_one(k->exec, k->cost, k->c, d, 0, &f);
    if (s == UINT64_MAX) break;
    if (getenv("DCJ_DEBUG")) fprintf(stderr, "  [place target %llu d %u: start %llu step %llu]\n", (unsigned long long)target, d, (unsigned long long)s, (unsigned long long)k->step);
    if (s < want) { d += (unsigned)((want - s + k->step - 1) / k->step); continue; }
    if (s >= want + k->step) { const unsigned back = (unsigned)((s - want) / k->step); d = d > back ? d - back : 1u; if (d == 1u) break; continue; }
    break;
  }
  return d;
}

/* ---- cut ---- */
typedef struct Cover { unsigned setup, overhead, byte, last, later, nested, joined, two, nojudge; } Cover;
static void dump(const char *what, unsigned d, unsigned j, const Facts *f);
static void judge_cut(const char *exec, const char *cost, const Cfg *c, unsigned d, unsigned j, const Facts *f, Cover *cv, unsigned *bad) {
  dump("cut", d, j, f);
  if (f->hd >= f->nhalt || f->hh != f->hd) { cv->nojudge++; return; }   /* the HDMA not inside the DMA's halt */
  const Halt *H = &f->halt[f->hd];
  if (H->h_before_g) { cv->nojudge++; return; }                         /* joined: judged by `empty` */
  if (H->p_after_h == UINT64_MAX) { cv->nojudge++; return; }
  const DmaFamily x = FAM(exec);
  const DmaShape g = cost_shape(cost, QM_UNIT_DMA_GENERAL);
  const uint64_t S = H->g0, P = H->p_after_h;
  const uint64_t align = g.align_grid ? g.align_grid - ((S + g.align_offset) & (g.align_grid - 1u)) : 0;
  const uint64_t setup_end = align + g.setup_clocks;
  const int first1 = !(c->mdmaen & 1);
  const uint64_t ch1_start = first1 ? setup_end : setup_end + g.channel_clocks + (uint64_t)c->n[0] * g.slot_clocks;
  const uint64_t ov_end = ch1_start + g.channel_clocks, bytes_end = ov_end + (uint64_t)c->n[1] * g.slot_clocks;
  uint32_t want_moved = c->n[1], want_das = 0;
  const int cut = x.defined && x.cancel_line;
  int emptied = 0;
  if (cut && P <= bytes_end) {
    if (P < ov_end) { want_moved = 0; want_das = c->n[1]; if (P == setup_end) cv->setup++; else cv->later++; }
    else if (P == ov_end) { want_moved = x.keep_one_byte; want_das = c->n[1] - want_moved + (x.das_residue && want_moved); cv->overhead++; }
    else { want_moved = (uint32_t)((P - ov_end) / g.slot_clocks); want_das = c->n[1] - want_moved + (x.das_residue ? 1u : 0u); if (P == bytes_end) cv->last++; else cv->byte++; }
    emptied = !(c->mdmaen & 4) && (first1 || P > ch1_start);   /* channel 1 the current one (an earlier channel ended) and none after it */
  } else cv->nested++;
  uint32_t want2 = c->n[2];
  const int ok = f->moved[1] == want_moved && f->das[1] == want_das && (!(c->mdmaen & 4) || f->moved[2] == want2) && (!(c->mdmaen & 1) || f->moved[0] == c->n[0]);
  /* one halt: every general piece of the DMA in the halt holding the HDMA */
  int one = 1;
  for (unsigned i = 0; i < f->nhalt; i++) if (i != f->hd && f->halt[i].ng && f->halt[i].start < H->end + 64) one = 0;
  /* the HDMA's tail when the cut left no channel: its pieces minus its set-up and line work (one byte, no reload) */
  const DmaShape hs = cost_shape(cost, QM_UNIT_DMA_HDMA);
  const uint64_t hl = H->h1 - H->h0, hwork = hs.setup_clocks + dma_shape_hdma_line_work(&hs, 0, 0, 1, 0, 0, 0);
  const int tail_ok = hl < hwork ? 0 : (emptied && x.cut_hdma_tail) ? (hl > hwork && hl <= hwork + 12) : (hl == hwork);
  if ((!ok || !one || !tail_ok) && (*bad)++ < 4)
    fprintf(stderr, "  cut (%s, %s) mdmaen %02x d %u j %u: HDMA inserted at DMA offset %llu (set-up end %llu, channel 1 overhead end %llu, bytes end %llu): "
            "ch1 moved %u DAS %u (want %u / %u), ch0 %u ch2 %u, one halt %d, HDMA %llu clocks (work %llu, tail expected %d)\n",
            exec, cost, c->mdmaen, d, j, (unsigned long long)P, (unsigned long long)setup_end, (unsigned long long)ov_end, (unsigned long long)bytes_end,
            f->moved[1], f->das[1], want_moved, want_das, f->moved[0], f->moved[2], one, (unsigned long long)hl, (unsigned long long)hwork, emptied && x.cut_hdma_tail);
}
static void test_cut(const char *exec, const char *cost, const Cfg *c, Cover *cv) {
  Cal k; calibrate(exec, cost, c, &k);
  if (k.nh < 3 || !k.step) { fprintf(stderr, "  cut (%s, %s): calibration failed\n", exec, cost); g_fail++; return; }
  /* the DMA's channel 1 starts near the request: its start is the DMA's + the earlier channel's run */
  const DmaShape g = cost_shape(cost, QM_UNIT_DMA_GENERAL);
  const uint64_t lead = (c->mdmaen & 1) ? g.channel_clocks + (uint64_t)c->n[0] * g.slot_clocks : 0;
  unsigned bad = 0;
  for (unsigned t = 0; t < 2; t++) {
    const uint64_t target = k.h[1 + t] - 16 - lead;
    const unsigned d = delay_for(&k, target);
    for (unsigned j = 0; j <= 30; j++) { Facts f; run_one(exec, cost, c, d, j, &f); judge_cut(exec, cost, c, d, j, &f, cv, &bad); }
  }
  for (unsigned dd = 2; dd < 40; dd += 6) {   /* deep: the request after many bytes */
    const unsigned d = delay_for(&k, k.h[2]) > dd ? delay_for(&k, k.h[2]) - dd : 1;
    Facts f; run_one(exec, cost, c, d, 0, &f); judge_cut(exec, cost, c, d, 0, &f, cv, &bad);
  }
  g_fail += bad != 0;
}

/* ---- join (and the shared delay) ---- */
static void dump(const char *what, unsigned d, unsigned j, const Facts *f) {
  if (!getenv("DCJ_DEBUG")) return;
  fprintf(stderr, "  [%s d %u j %u] w %llu h %llu:", what, d, j, (unsigned long long)f->w, (unsigned long long)f->h);
  for (unsigned i = 0; i < f->nhalt; i++) fprintf(stderr, " {%llu..%llu g %u %llu..%llu h %u %llu..%llu P %lld}", (unsigned long long)f->halt[i].start, (unsigned long long)f->halt[i].end,
    f->halt[i].ng, (unsigned long long)f->halt[i].g0, (unsigned long long)f->halt[i].g1, f->halt[i].nh, (unsigned long long)f->halt[i].h0, (unsigned long long)f->halt[i].h1, (long long)f->halt[i].p_after_h);
  fprintf(stderr, " hd %u hh %u moved %u/%u/%u das %u/%u/%u\n", f->hd, f->hh, f->moved[0], f->moved[1], f->moved[2], f->das[0], f->das[1], f->das[2]);
}
static void judge_join(const char *exec, const char *cost, unsigned d, unsigned j, const Facts *f, Cover *cv, unsigned *bad) {
  dump("join", d, j, f);
  if (f->hd >= f->nhalt || f->hh >= f->nhalt || !f->h || f->w == UINT64_MAX) { cv->nojudge++; return; }
  const DmaFamily x = FAM(exec);
  const DmaSameEdge se = xnative(exec, 0)->same_edge;
  const Halt *HD = &f->halt[f->hd], *HH = &f->halt[f->hh];
  const uint64_t E = HD->start < HH->start ? HD->start : HH->start, later = f->w > f->h ? f->w : f->h;
  const int joined = f->hd == f->hh && HD->h_before_g, nested = f->hd == f->hh && !HD->h_before_g;
  int ok = 1; const char *why = "";
  if (joined) cv->joined++; else if (nested) cv->nested++; else cv->two++;
  if (x.defined && x.join == DMA_JOIN_EDGE) {
    const int want = later + x.join_lead <= E;
    if (joined != want) { ok = 0; why = want ? "want one halt, the HDMA first" : "want no join"; }
    if (joined && HD->g0 < HD->h1) { ok = 0; why = "the DMA starts before the HDMA's end"; }
  } else if (joined) { ok = 0; why = "joined without the rule"; }
  if (se.shared_delay && !joined) {
    if (!nested && HH->start < HD->start && f->w < HH->start) {   /* the DMA was written before the HDMA's halt: served one call after it */
      const uint64_t gap = HD->start - HH->end;   /* the next edge of the cost model's HDMA rows after the HDMA: inside the instruction it resumes */
      if (!(gap > 0 && gap <= 48)) { ok = 0; why = "the DMA after the HDMA: want the next call (the resumed instruction's next HDMA edge)"; }
    }
    if (!nested && HD->start < HH->start && f->h <= HD->start) { ok = 0; why = "the DMA served first although the HDMA was requested before its call"; }
    if (nested && f->h <= HD->start) { ok = 0; why = "the HDMA requested by the DMA's call ran inside it (one request per call, the HDMA first)"; }
  }
  if (!ok && (*bad)++ < 4)
    fprintf(stderr, "  join (%s, %s) d %u j %u: %s: DMA due %llu, HDMA due %llu, first halt %llu; DMA halt %llu..%llu (general %llu..%llu), HDMA halt %llu..%llu (hdma %llu..%llu)\n",
            exec, cost, d, j, why, (unsigned long long)f->w, (unsigned long long)f->h, (unsigned long long)E, (unsigned long long)HD->start, (unsigned long long)HD->end,
            (unsigned long long)HD->g0, (unsigned long long)HD->g1, (unsigned long long)HH->start, (unsigned long long)HH->end, (unsigned long long)HH->h0, (unsigned long long)HH->h1);
}
static void test_join(const char *exec, const char *cost, Cover *cv) {
  const Cfg c = { 0x01, { 16, 0, 0 }, 0 };
  Cal k; calibrate(exec, cost, &c, &k);
  if (k.nh < 3 || !k.step) { fprintf(stderr, "  join (%s, %s): calibration failed\n", exec, cost); g_fail++; return; }
  unsigned bad = 0;
  for (unsigned t = 0; t < 2; t++) {
    const unsigned d = delay_for(&k, k.h[1 + t] + 10);
    for (unsigned j = 0; j <= 30; j++) { Facts f; run_one(exec, cost, &c, d, j, &f); judge_join(exec, cost, d, j, &f, cv, &bad); }
  }
  g_fail += bad != 0;
}

/* ---- empty: the HDMA's cut takes the DMA's only channel before its first byte ---- */
static void test_empty(const char *exec, const char *cost, Cover *cv) {
  const Cfg c = { 0x02, { 0, 24, 0 }, 0 };
  Cal k; calibrate(exec, cost, &c, &k);
  if (k.nh < 3 || !k.step) { fprintf(stderr, "  empty (%s, %s): calibration failed\n", exec, cost); g_fail++; return; }
  const DmaFamily x = FAM(exec);
  const DmaShape hs = cost_shape(cost, QM_UNIT_DMA_HDMA);
  unsigned bad = 0, judged = 0, carried = 0;
  for (unsigned t = 0; t < 2; t++) {
    const unsigned d = delay_for(&k, k.h[1 + t] + 10);
    for (unsigned j = 0; j <= 30; j++) {
      Facts f; run_one(exec, cost, &c, d, j, &f);
      dump("empty", d, j, &f);
      if (f.hh >= f.nhalt || f.w == UINT64_MAX) { cv->nojudge++; continue; }
      const Halt *HH = &f.halt[f.hh];
      /* the HDMA ran after the write took effect (its request armed by join_lead) and before any byte of the DMA */
      const int armed = f.w + x.join_lead <= HH->h0 && (f.hd >= f.nhalt || HH->h_before_g || f.halt[f.hd].g0 >= HH->h1);   /* the HDMA before any DMA piece */
      if (!armed || !(x.defined && x.cancel_line)) { cv->nojudge++; continue; }
      judged++;
      const int has_dma = f.hd < f.nhalt;
      int ok = f.moved[1] == 0 && f.das[1] == c.n[1] && has_dma == (x.empty_halts != 0);
      if (ok && !has_dma && HH->h_before_g && x.carried_counter) {   /* the joined HDMA ends the halt: its tail rounds the carried counter + its set-up and work */
        const uint64_t hl = HH->h1 - HH->h0, hw = hs.setup_clocks + dma_shape_hdma_line_work(&hs, 0, 0, 1, 0, 0, 0);
        int fits = 0;
        for (unsigned pre = 6; pre <= 12; pre += 2) if (hl > hw && hl - hw <= pre && (pre == 6 || pre == 8 || pre == 12)) fits = 1;
        if (!fits) ok = 0; else carried++;
      }
      if (!ok && bad++ < 4)
        fprintf(stderr, "  empty (%s, %s) d %u j %u: ch1 moved %u DAS %u (want 0 / %u), a DMA halt %d (want %d); DMA due %llu, HDMA halt %llu..%llu\n", exec, cost, d, j,
                f.moved[1], f.das[1], c.n[1], has_dma, x.empty_halts, (unsigned long long)f.w, (unsigned long long)HH->start, (unsigned long long)HH->end);
    }
  }
  if (x.defined && x.cancel_line && !judged) { fprintf(stderr, "  empty (%s, %s): no run had the HDMA between the write and the first byte\n", exec, cost); g_fail++; }
  g_fail += bad != 0;
  printf("  empty (%s, %s): %u judged (%u with the carried counter's tail), not judged %u\n", exec, cost, judged, carried, cv->nojudge);
}

/* ---- stale: $420C = 0 after the line's request, then $420B ---- */
static void test_stale(const char *exec, const char *cost, unsigned *judged_out) {
  const Cfg c = { 0x01, { 4, 0, 0 }, 1 };
  Cal k; calibrate(exec, cost, &c, &k);
  if (k.nh < 3 || !k.step) { fprintf(stderr, "  stale (%s, %s): calibration failed\n", exec, cost); g_fail++; return; }
  const DmaFamily x = FAM(exec);
  /* each run: did the line's HDMA run (no withdrawal), and the DMA's landing after its write */
  int64_t lag_kept = -1; unsigned bad = 0, judged = 0;
  int64_t lag[2][31]; int withdrawn[2][31];
  for (unsigned t = 0; t < 2; t++) {
    const unsigned d = delay_for(&k, k.h[1 + t] + 30);
    for (unsigned j = 0; j <= 30; j++) {
      Facts f; run_one(exec, cost, &c, d, j, &f);
      dump("stale", d, j, &f);
      lag[t][j] = -1; withdrawn[t][j] = 0;
      if (f.hd >= f.nhalt || f.w == UINT64_MAX) continue;
      const Halt *HD = &f.halt[f.hd];
      /* withdrawn: the request of the line holding the write was due before it and no HDMA halt ran between them */
      uint64_t hreq = 0;
      for (unsigned i = 0; i < 8 && i < k.nh; i++) if (k.h[i] <= f.w && k.h[i] + 1364 > f.w) hreq = k.h[i];
      int ran = 0; for (unsigned i = 0; i < f.nhalt; i++) if (f.halt[i].nh && f.halt[i].h0 >= hreq && f.halt[i].h0 < f.w) ran = 1;
      /* the STZ $420C write is 30 clocks before the $420B write (STA abs: 3 fetches of 8, after the STZ's I/O write of 6): after the request by more than
       * one cycle (withdrawn), or before it (never made); within a cycle of it: not judged */
      if (!hreq || ran || (hreq + 30 + 6 >= f.w && hreq + 30 < f.w + 6)) { if (hreq && !ran) continue; }
      withdrawn[t][j] = hreq && !ran && hreq + 30 + 6 < f.w;
      lag[t][j] = (int64_t)(HD->start - f.w);
      if (!withdrawn[t][j] && lag_kept < 0 && !HD->nh) lag_kept = lag[t][j];
    }
  }
  if (lag_kept < 0) { fprintf(stderr, "  stale (%s, %s): no control run\n", exec, cost); g_fail++; return; }
  for (unsigned t = 0; t < 2; t++) for (unsigned j = 0; j <= 30; j++) {
    if (lag[t][j] < 0 || !withdrawn[t][j]) continue;
    judged++;
    /* the cycle after the write: the NOP's opcode fetch (8 clocks, slow ROM) */
    const int64_t want = x.defined && x.stale_accept ? lag_kept - 8 : lag_kept;
    if (lag[t][j] != want && bad++ < 4)
      fprintf(stderr, "  stale (%s, %s) t %u j %u: the DMA lands %lld after its write (control %lld, want %lld)\n", exec, cost, t, j, (long long)lag[t][j], (long long)lag_kept, (long long)want);
  }
  *judged_out += judged;
  g_fail += bad != 0;
}

int main(int argc, char **argv) {
  shape_models_register_builtins();
  const int quick = argc > 1 && !strcmp(argv[1], "quick");
  static const Cfg cuts[3] = { { 0x02, { 0, 160, 0 }, 0 }, { 0x06, { 0, 96, 48 }, 0 }, { 0x03, { 40, 96, 0 }, 0 } };
  for (unsigned e = 0; e < 3; e++) for (unsigned co = 0; co < 3; co++) {
    if (quick && e != co) continue;
    if (getenv("DCJ_EXEC") && strcmp(getenv("DCJ_EXEC"), k_models[e])) continue;
    if (getenv("DCJ_COST") && strcmp(getenv("DCJ_COST"), k_models[co])) continue;
    const char *exec = k_models[e], *cost = k_models[co];
    const DmaFamily x = FAM(exec);
    Cover cv; memset(&cv, 0, sizeof cv);
    for (unsigned v = 0; v < 3; v++) test_cut(exec, cost, &cuts[v], &cv);
    printf("  cut (%s, %s): set-up end %u, overhead edge %u, after a byte %u, last byte %u, before a later channel %u, not cut %u, not judged %u\n",
           exec, cost, cv.setup, cv.overhead, cv.byte, cv.last, cv.later, cv.nested, cv.nojudge);
    if (x.defined && x.cancel_line && (!cv.byte || !(cv.setup + cv.later) || !cv.overhead)) { fprintf(stderr, "  cut (%s, %s): a landing kind was not covered\n", exec, cost); g_fail++; }
    Cover jv; memset(&jv, 0, sizeof jv);
    test_join(exec, cost, &jv);
    printf("  join (%s, %s): one halt HDMA first %u, nested %u, two halts %u, not judged %u\n", exec, cost, jv.joined, jv.nested, jv.two, jv.nojudge);
    if (x.defined && x.join == DMA_JOIN_EDGE && !jv.joined) { fprintf(stderr, "  join (%s, %s): no joined case\n", exec, cost); g_fail++; }
    Cover ev; memset(&ev, 0, sizeof ev);
    test_empty(exec, cost, &ev);
    unsigned sj = 0; test_stale(exec, cost, &sj);
    printf("  stale (%s, %s): %u withdrawn requests judged\n", exec, cost, sj);
    if (!sj) { fprintf(stderr, "  stale (%s, %s): no withdrawn request\n", exec, cost); g_fail++; }
  }
  if (g_fail) { fprintf(stderr, "dma cut/join: %d failures\n", g_fail); return 1; }
  printf("dma cut/join: ok\n");
  return 0;
}
