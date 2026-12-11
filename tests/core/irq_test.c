#define _POSIX_C_SOURCE 200809L
/* NMI and H/V IRQ on the plain board as scheduler events (bus-wrapper.md step 2b): the board plans each line's interrupt events one line
 * ahead from the PPU's line hook, driven by the scheduler's next-event value (the PPU's next_event = its next line start; the S-CPU step's
 * one compare runs core_sched_service). Synthetic programs (assembled here); bsnes, fpga, mesence. Every due time is checked against the
 * tables (scpu_event_table_model rows, scpu_irq_* evaluators) over the PPU's beam:
 *   - NMI enabled: one NMI event per field at the V-blank line start + the model's ShapeModel.scpu->nmi_seen; the handler runs once per field, after it;
 *   - enabling NMI while the RDNMI flag is up raises an NMI at the $4200 write's clock;
 *   - H+V IRQ (HTIME, VTIME): one event per field at scpu_irq_seen_clock(scpu_irq_match_clock(line VTIME)); the handler's $4211 read
 *     returns bit 7 and clears it (a second read returns 0); V-only: at the line start + the V-only row; H-only: one per line;
 *   - a $4200 write that enables V-only IRQ while the beam is on line VTIME raises it at the write + the poll wait (scpu_irq_poll_wait),
 *     line up there (match = that - SCPU_E_IRQ_LINE);
 *   - disabling IRQ ($4200 = 0) cancels a pending IRQ event. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }

enum { EV_MAX = 4096 };
typedef struct Rec { QmKind kind; uint64_t due; } Rec;
typedef struct Rig {
  const ShapeModel *m; ShapeRef ref; const DevTable *ev;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreSched s;
  uint8_t *rom;
  Rec rec[EV_MAX]; unsigned nrec;
} Rig;
static void tap(void *ctx, QmKind kind, uint64_t due) { Rig *r = ctx; if (r->nrec < EV_MAX) r->rec[r->nrec++] = (Rec){ kind, due }; }

/* ROM: main at $8000, NMI handler at $9000 (native vector $FFEA), IRQ handler at $9100 ($FFEE) */
static void rig_init(Rig *r, const char *model, const Asm *main_code, const Asm *nmi, const Asm *irq) {
  memset(r, 0, sizeof *r);
  r->m = shape_model_find(model); r->ref = shape_ref_parse(r->m->name, SHAPE_REF_BSNES); r->ev = scpu_event_table_model(r->ref);
  r->rom = calloc(0x10000, 1);
  memcpy(r->rom, main_code->b, main_code->n);
  if (nmi) memcpy(r->rom + 0x1000, nmi->b, nmi->n);
  if (irq) memcpy(r->rom + 0x1100, irq->b, irq->n);
  r->rom[0x7fea] = 0x00; r->rom[0x7feb] = 0x90; r->rom[0x7fee] = 0x00; r->rom[0x7fef] = 0x91;
  r->b = calloc(1, sizeof *r->b); r->c = calloc(1, sizeof *r->c); r->p = calloc(1, sizeof *r->p);
  CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  CHECK(core_scpu_init(r->c, &r->b->bus, r->m)); CHECK(core_ppu_init(r->p, r->m));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  r->b->tap = tap; r->b->tap_ctx = r;
  core_board_attach_sched(r->b, &r->s);
  core_scpu_set_pc(r->c, 0x008000); r->c->cpu->sp = 0x1ff;
}
static void rig_run(Rig *r, uint64_t until) { while (core_log_clock(&r->c->log) < until) core_scpu_step(&r->s, &r->s.member[0], r->c); }
static void rig_free(Rig *r) {
  core_scpu_free(r->c); core_ppu_free(r->p); core_board_free(r->b); free(r->c); free(r->p); free(r->b); free(r->rom);
}
/* the start of line v of the field the clock t is in (or the next field when t is past it) */
static uint64_t line_start(const Rig *r, uint64_t from, uint32_t v) {
  CoreBeam b; uint64_t t = from;
  for (;;) { core_ppu_beam_at(r->p, t, &b); if (b.v == v && b.line_start >= from) return b.line_start; t = b.line_start + b.line_len; }
}
static unsigned count_kind(const Rig *r, QmKind k) { unsigned n = 0; for (unsigned i = 0; i < r->nrec; i++) n += r->rec[i].kind == k; return n; }
/* clock after the first write cycle to `reg` (the write's clock) at or after `from` */
static uint64_t write_clock(const Rig *r, uint16_t reg, uint64_t from) {
  for (size_t i = 0; i < r->c->log.count; i++) {
    const QmEntry *e = &r->c->log.e[i];
    if (e->kind == QM_UNIT_INSN && e->reserved == CORE_ACC_WRITE && (e->arg & 0xffff) == reg && e->start >= from) return e->start + e->length;
  }
  return 0;
}

/* NMI every field */
static void test_nmi(const char *model) {
  Asm a = { { 0 }, 0 }, n = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x4200);   /* CLC XCE LDA #$80 STA $4200 */
  e2(&a, 0x80, 0xfe);                                                      /* BRA * */
  e3(&n, 0xee, 0x0010); e3(&n, 0xad, 0x4210); e1(&n, 0x40);               /* INC $0010 LDA $4210 RTI */
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, &n, NULL);
  const uint64_t field = 262ull * 1364;   /* run length only */
  rig_run(r, 2 * field + 2000);
  const uint32_t vdisp = core_ppu_vdisp(r->p);
  const uint64_t v1 = line_start(r, 0, vdisp), v2 = line_start(r, v1 + 1, vdisp), seen = (uint64_t)r->m->scpu->nmi_seen;   /* the execution model's (ShapeModel.scpu) */
  CHECK(r->b->wram[0x10] == 2);
  unsigned k = 0; uint64_t want[2] = { v1 + seen, v2 + seen };
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_NMI) { if (k < 2 && r->rec[i].due != want[k]) fprintf(stderr, "  [%s] NMI #%u due %llu want %llu\n", model, k, (unsigned long long)r->rec[i].due, (unsigned long long)want[k]); CHECK(k >= 2 || r->rec[i].due == want[k]); k++; }
  CHECK(k == 2);
  rig_free(r); free(r);
}

/* NMI enabled inside V-blank while the RDNMI flag is up: an NMI at the write */
static void test_nmi_enable(const char *model) {
  Asm a = { { 0 }, 0 }, n = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  const uint16_t w = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, (uint8_t)(w - (0x8000 + a.n + 2)));   /* wait: LDA $4212 BPL wait */
  e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x4200); e2(&a, 0x80, 0xfe);            /* LDA #$80 STA $4200 BRA * */
  e3(&n, 0xee, 0x0010); e1(&n, 0x40);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, &n, NULL);
  rig_run(r, 262ull * 1364 - 1364);
  const uint64_t wr = write_clock(r, 0x4200, 0);
  CHECK(wr != 0 && r->b->wram[0x10] == 1);
  const Rec *nr = NULL;
  for (unsigned i = 0; i < r->nrec && !nr; i++) if (r->rec[i].kind == QM_EVENT_NMI || r->rec[i].kind == QM_EVENT_NMI_ENABLE) nr = &r->rec[i];
  CHECK(nr && nr->due == wr);
  if (nr && nr->due != wr) fprintf(stderr, "  [%s] NMI enable due %llu want %llu\n", model, (unsigned long long)nr->due, (unsigned long long)wr);
  rig_free(r); free(r);
}

/* H/V IRQ: hv = 0x30 (H and V), 0x20 (V only), 0x10 (H only) */
static void test_irq(const char *model, uint8_t hv, uint16_t htime, uint16_t vtime) {
  Asm a = { { 0 }, 0 }, q = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  e2(&a, 0xa9, (uint8_t)htime); e3(&a, 0x8d, 0x4207); e2(&a, 0xa9, (uint8_t)(htime >> 8)); e3(&a, 0x8d, 0x4208);
  e2(&a, 0xa9, (uint8_t)vtime); e3(&a, 0x8d, 0x4209); e2(&a, 0xa9, (uint8_t)(vtime >> 8)); e3(&a, 0x8d, 0x420a);
  e2(&a, 0xa9, hv); e3(&a, 0x8d, 0x4200); e1(&a, 0x58); e2(&a, 0x80, 0xfe);   /* STA $4200 CLI BRA * */
  /* handler: X = $4211, store it and a second read at $7E:1000+n, $7E:1800+n; INC n (at $0010, 8-bit index) */
  e2(&q, 0xa6, 0x10); e3(&q, 0xad, 0x4211); e3(&q, 0x9d, 0x1000); e3(&q, 0xad, 0x4211); e3(&q, 0x9d, 0x1800);
  e2(&q, 0xe6, 0x10); e1(&q, 0x40);   /* LDX $10 LDA $4211 STA $1000,X LDA $4211 STA $1800,X INC $10 RTI */
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, &q);
  const uint64_t until = hv == 0x10 ? 3000ull * 1364 / 100 : 2ull * 262 * 1364;
  rig_run(r, until);
  const uint64_t en = write_clock(r, 0x4200, 0);
  CHECK(en != 0);
  unsigned k = 0, bad = 0;
  for (unsigned i = 0; i < r->nrec; i++) {
    if (r->rec[i].kind != QM_EVENT_IRQ) continue;
    /* the k-th matching line after the enable */
    CoreBeam bm; core_ppu_beam_at(r->p, r->rec[i].due, &bm);
    uint64_t ls = bm.line_start;
    CoreBeam bl; core_ppu_beam_at(r->p, ls, &bl);
    /* the match is in the line holding it or the one before (the seen delay can cross a line end) */
    uint64_t want = scpu_irq_seen_clock((DevRef)r->ref, scpu_irq_match_clock((DevRef)r->ref, ls, hv & 0x10, htime));
    if (want != r->rec[i].due) {
      CoreBeam pb; core_ppu_beam_at(r->p, ls - 1, &pb);
      ls = pb.line_start; bl = pb;
      want = scpu_irq_seen_clock((DevRef)r->ref, scpu_irq_match_clock((DevRef)r->ref, ls, hv & 0x10, htime));
    }
    const int line_ok = !(hv & 0x20) || bl.v == vtime;
    if (want != r->rec[i].due || !line_ok || r->rec[i].due < en) if (bad++ < 3) fprintf(stderr, "  [%s hv %02x] IRQ #%u due %llu (line %u) want %llu\n", model, hv, k, (unsigned long long)r->rec[i].due, bl.v, (unsigned long long)want);
    k++;
  }
  CHECK(bad == 0);
  const unsigned taken = r->b->wram[0x10];
  if (hv & 0x20) CHECK(k == 2 && taken == 2); else { if (!(k >= 25 && taken + 1 >= k)) fprintf(stderr, "  [%s hv %02x] events %u taken %u\n", model, hv, k, taken); CHECK(k >= 25 && taken + 1 >= k); }
  for (unsigned i = 0; i < taken && i < 64; i++) { CHECK((r->b->wram[0x1000 + i] & 0x80) != 0); CHECK((r->b->wram[0x1800 + i] & 0x80) == 0); }
  rig_free(r); free(r);
}

/* V-only IRQ enabled while on line VTIME: raised at the write's clock + the poll wait; then disabling cancels a pending one */
static void test_irq_reeval(const char *model) {
  Asm a = { { 0 }, 0 }, q = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e1(&a, 0x78);                                /* CLC XCE SEI */
  e2(&a, 0xa9, 20); e3(&a, 0x8d, 0x4209); e2(&a, 0xa9, 0); e3(&a, 0x8d, 0x420a);   /* VTIME 20 */
  const uint16_t w = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x2137); e3(&a, 0xad, 0x213d); e3(&a, 0xae, 0x213d); e2(&a, 0xc9, 20);   /* latch, V low (A), V high (X) CMP #20 */
  e2(&a, 0xd0, (uint8_t)(w - (0x8000 + a.n + 2)));                         /* BNE wait */
  e2(&a, 0xa9, 0x20); e3(&a, 0x8d, 0x4200);                                /* V-only IRQ on line 20 (I set: stays pending) */
  e1(&a, 0xea); e1(&a, 0xea);
  e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x4200); e1(&a, 0x58); e2(&a, 0x80, 0xfe);   /* disable, CLI, BRA * */
  e3(&q, 0xee, 0x0010); e1(&q, 0x40);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, &q);
  rig_run(r, 40ull * 1364);
  const uint64_t wr = write_clock(r, 0x4200, 0);
  CHECK(wr != 0);
  CoreBeam bm; core_ppu_beam_at(r->p, wr, &bm);
  const uint64_t at = wr + scpu_irq_poll_wait((DevRef)r->ref, (unsigned)(wr - bm.line_start));
  const uint64_t match = at - (uint64_t)dev_entry(r->ev, SCPU_E_IRQ_LINE)->due;
  CHECK(bm.v == 20);
  CHECK(count_kind(r, QM_EVENT_IRQ) == 1);
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_IRQ) {
    if (r->rec[i].due != scpu_irq_seen_clock((DevRef)r->ref, match)) fprintf(stderr, "  [%s] re-evaluated IRQ due %llu want %llu\n", model, (unsigned long long)r->rec[i].due, (unsigned long long)scpu_irq_seen_clock((DevRef)r->ref, match));
    CHECK(r->rec[i].due == scpu_irq_seen_clock((DevRef)r->ref, match));
  }
  CHECK(r->b->wram[0x10] == 0);   /* disabled before CLI: the line went down, nothing taken */
  rig_free(r); free(r);
}

/* DRAM refresh (step 3): one QM_EVENT_HALT_REFRESH per line at the refresh row's point (halt_shape_point_on_line), every line of two fields; in the
 * S-CPU log one refresh entry per line, of the halt table's length, landing at or after its point and inside the cycle that holds it
 * (the cut rules: at most one bus cycle later, or the row's read lead earlier); the S-CPU's clock is its cycles plus the refreshes. */
static void test_refresh(const char *model) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  const uint16_t l = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x2137); e3(&a, 0x8d, 0x0100); e1(&a, 0xea); e2(&a, 0x80, (uint8_t)(l - (0x8000 + a.n + 2)));   /* LDA $2137 STA $0100 NOP BRA */
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  unsigned n = 0; const HaltShape *hset = scpu_halt_shapes(r->ref, &n), *hs = halt_shape_find(hset, n, HALT_ROLE_REFRESH);
  const uint64_t until = 2ull * 262 * 1364;
  rig_run(r, until);
  unsigned planned = 0, bad = 0, lines = 0, entries = 0;
  uint64_t t = 0;
  CoreBeam bm;
  for (core_ppu_beam_at(r->p, 0, &bm); bm.line_start + bm.line_len <= until - 2000; core_ppu_beam_at(r->p, bm.line_start + bm.line_len, &bm)) {
    const uint64_t pt = halt_shape_point_on_line(hs, bm.line_start);
    lines++;
    unsigned k = 0;
    for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_HALT_REFRESH && r->rec[i].due == pt) k++;
    planned += k == 1;
    unsigned got = 0;
    for (size_t i = 0; i < r->c->log.count; i++) {
      const QmEntry *e = &r->c->log.e[i];
      if (e->kind != QM_EVENT_HALT_REFRESH || e->start < bm.line_start || e->start >= bm.line_start + bm.line_len) continue;
      got++;
      if (e->length != hs->length_clocks || e->start + hs->native_seen_read_lead < pt || e->start > pt + 12) if (bad++ < 3)
        fprintf(stderr, "  [%s] refresh on line %u at %llu len %llu, point %llu\n", model, bm.v, (unsigned long long)e->start, (unsigned long long)e->length, (unsigned long long)pt);
    }
    if (got != 1 && bad++ < 3) fprintf(stderr, "  [%s] line %u: %u refresh entries\n", model, bm.v, got);
    entries += got;
  }
  CHECK(planned == lines && bad == 0 && lines > 500);
  if (planned != lines) fprintf(stderr, "  [%s] refresh planned on %u of %u lines\n", model, planned, lines);
  /* the account: every entry follows the one before */
  unsigned gaps = 0;
  for (size_t i = 0; i < r->c->log.count; i++) { const QmEntry *e = &r->c->log.e[i]; if (e->start != t) gaps++; t = e->start + e->length; }
  CHECK(gaps == 0 && entries == lines);
  rig_free(r); free(r);
}

/* General DMA (step 4): two channels in one $420B write: ROM -> WRAM port ($2180, 400 bytes, long enough to cross refresh points) and ROM -> CGRAM
 * ($2122, 32 bytes). The data lands; the channel registers end as bsnes leaves them (count 0, A address advanced); in the S-CPU log the DMA is
 * one stretch starting at the end of the cycle after the write's (the DMA cut rule: seen at a write's end, lag 1), its length
 * dma_shape_halt_clocks(start, body, the preempted cycle) plus the refreshes that land inside it (spec 4.7 option B: refresh entries inside the
 * stretch, between DMA pieces; a refresh counts in the tail rounding where the shape says so, refresh_in_resume_rounding); each byte's B-bus write at its slot's end (the tap's clocks: first and last byte). */
static void test_dma(const char *model) {
  Asm a = { { 0 }, 0 };
  enum { N0 = 400, N1 = 32 };
  e1(&a, 0x18); e1(&a, 0xfb);
  static const struct { uint16_t reg; uint8_t v; } k_w[] = {
    { 0x2181, 0x00 }, { 0x2182, 0x20 }, { 0x2183, 0x00 }, { 0x2121, 0x00 },
    { 0x4300, 0x00 }, { 0x4301, 0x80 }, { 0x4302, 0x00 }, { 0x4303, 0x88 }, { 0x4304, 0x00 }, { 0x4305, N0 & 0xff }, { 0x4306, N0 >> 8 },
    { 0x4310, 0x00 }, { 0x4311, 0x22 }, { 0x4312, 0x00 }, { 0x4313, 0x8a }, { 0x4314, 0x00 }, { 0x4315, N1 }, { 0x4316, 0x00 },
    { 0x420b, 0x03 } };
  for (unsigned i = 0; i < sizeof k_w / sizeof k_w[0]; i++) { e2(&a, 0xa9, k_w[i].v); e3(&a, 0x8d, k_w[i].reg); }
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  for (unsigned i = 0; i < N0; i++) r->rom[0x800 + i] = (uint8_t)(i * 7 + 1);
  for (unsigned i = 0; i < N1; i++) r->rom[0xa00 + i] = (uint8_t)(i * 5 + 3);
  core_board_free(r->b); CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));   /* the rig loaded the ROM before the data: reload it */
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p); r->b->tap = tap; r->b->tap_ctx = r;
  r->nrec = 0; core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log); core_board_attach_sched(r->b, &r->s);
  rig_run(r, 12000);
  unsigned bad = 0;
  for (unsigned i = 0; i < N0; i++) if (r->b->wram[0x2000 + i] != r->rom[0x800 + i]) { if (bad++ < 2) fprintf(stderr, "  [%s] wram %u = %02x want %02x\n", model, i, r->b->wram[0x2000 + i], r->rom[0x800 + i]); }
  const uint16_t cgmask = shape_model_scpu(r->m)->ppu_cgram_15bit ? 0x7fffu : 0xffffu;   /* the execution model's CGRAM width (PPU-38) */
  for (unsigned i = 0; i < N1 / 2; i++) if (r->p->ppu->cgram[i] != (uint16_t)((r->rom[0xa00 + 2 * i] | r->rom[0xa01 + 2 * i] << 8) & cgmask)) { if (bad++ < 2) fprintf(stderr, "  [%s] cgram %u = %04x\n", model, i, r->p->ppu->cgram[i]); }
  CHECK(bad == 0);
  CHECK(r->b->dma[0][5] == 0 && r->b->dma[0][6] == 0 && r->b->dma[0][2] == (uint8_t)(N0 & 0xff) && r->b->dma[0][3] == (uint8_t)(0x88 + (N0 >> 8)));
  CHECK(r->b->dma[1][5] == 0 && r->b->dma[1][2] == N1 && r->b->dma[1][3] == 0x8a);
  /* the stretch */
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  size_t w = n, f = n, l = n;
  for (size_t i = 0; i < n; i++) if (E[i].kind == QM_UNIT_INSN && E[i].reserved == CORE_ACC_WRITE && (E[i].arg & 0xffff) == 0x420b) { w = i; break; }
  for (size_t i = w; i < n; i++) if (E[i].kind == QM_UNIT_DMA_GENERAL) { if (f == n) f = i; l = i; }
  CHECK(w < n && f < n);
  if (w >= n || f >= n) { rig_free(r); free(r); return; }
  const uint64_t S = E[f].start, end = E[l].start + E[l].length;
  size_t nx = w + 1; while (nx < n && E[nx].kind != QM_UNIT_INSN) nx++;   /* the cycle after the write's */
  CHECK(S == E[nx].start + E[nx].length);
  unsigned nref = 0; uint64_t reflen = 0, t = S;
  for (size_t i = f; i <= l; i++) { if (E[i].start != t) bad++; t = E[i].start + E[i].length; if (E[i].kind == QM_EVENT_HALT_REFRESH) { nref++; reflen += E[i].length; } else if (E[i].kind != QM_UNIT_DMA_GENERAL) bad++; }
  size_t pr = l + 1; while (pr < n && E[pr].kind != QM_UNIT_INSN) pr++;
  unsigned nd = 0; const DmaShape *dset = scpu_dma_shapes(r->ref, &nd), *ds = dma_shape_find(dset, nd, QM_UNIT_DMA_GENERAL);
  const uint32_t bytes[2] = { N0, N1 };
  const uint64_t body = dma_shape_body_clocks(ds, 2, bytes);
  uint64_t setup = 0, tail = 0;
  const uint64_t want = dma_shape_halt_clocks_nested(ds, S, body, (uint32_t)E[pr].length, 0, ds->refresh_in_resume_rounding ? reflen : 0, &setup, &tail);
  if (end - S != want + reflen || nref < 1 || bad) fprintf(stderr, "  [%s] DMA stretch %llu..%llu = %llu, want %llu + %u refreshes (%llu), bad %u\n", model, (unsigned long long)S, (unsigned long long)end, (unsigned long long)(end - S), (unsigned long long)want, nref, (unsigned long long)reflen, bad);
  CHECK(end - S == want + reflen && nref >= 1 && bad == 0);
  /* every line keeps its refresh while the DMA runs (the lines it spans are planned inside it): consecutive refreshes at most a line and a bus cycle apart */
  uint64_t prev = 0; unsigned miss = 0, nall = 0;
  for (size_t i = 0; i < n; i++) if (E[i].kind == QM_EVENT_HALT_REFRESH) { if (prev && E[i].start - prev > 1364 + 40) miss++; prev = E[i].start; nall++; }
  if (miss || nref < 2) fprintf(stderr, "  [%s] refreshes: %u in the stretch, %u in all, %u gaps over a line\n", model, nref, nall, miss);
  CHECK(miss == 0 && nref >= 2);
  /* byte clocks: the first byte's write at the end of its slot (no refresh before it) */
  uint64_t first = 0; unsigned nbytes = 0;
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_UNIT_DMA_GENERAL) { if (!nbytes) first = r->rec[i].due; nbytes++; }
  CHECK(nbytes == N0 + N1 && first == S + setup + ds->channel_clocks + ds->slot_clocks);
  rig_free(r); free(r);
}

/* HDMA (step 4): channel 0 direct, mode 0 to the WRAM port, table { $03 a, $81 d, $00 }: bsnes cpu/dma.cpp gives a on line 0 (init sets the transfer flag)
 * and d on line 3, then the channel completes. Channel 1 indirect, mode 2 to $2122 (CGRAM), table { $82 ptr } (repeat, two lines, two bytes each).
 * Checks: the data; one init halt at line 0 and one line halt on each line with a live channel (lines 0..3), each at or after its row's point
 * and in the S-CPU log of length dma_shape_halt_clocks(start, the work from the table rows, the preempted cycle) plus the refreshes inside;
 * the first transferred byte at its slot's end. */
static void test_hdma(const char *model) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  static const struct { uint16_t reg; uint8_t v; } k_w[] = {
    { 0x2181, 0x00 }, { 0x2182, 0x30 }, { 0x2183, 0x00 }, { 0x2121, 0x00 },
    { 0x4300, 0x00 }, { 0x4301, 0x80 }, { 0x4302, 0x00 }, { 0x4303, 0x88 }, { 0x4304, 0x00 },
    { 0x4310, 0x42 }, { 0x4311, 0x22 }, { 0x4312, 0x10 }, { 0x4313, 0x88 }, { 0x4314, 0x00 }, { 0x4317, 0x00 },
  };
  for (unsigned i = 0; i < sizeof k_w / sizeof k_w[0]; i++) { e2(&a, 0xa9, k_w[i].v); e3(&a, 0x8d, k_w[i].reg); }
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, 0xfb);   /* wait for vblank: $420C is written after this frame's HDMA lines, so the next frame's init starts it */
  e2(&a, 0xa9, 0x03); e3(&a, 0x8d, 0x420c);
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  static const uint8_t t0[] = { 0x03, 0x5a, 0x81, 0xd7, 0x00 }, t1[] = { 0x82, 0x00, 0x89, 0x00 }, d1[] = { 0x11, 0x22, 0x33, 0x44 };
  memcpy(r->rom + 0x800, t0, sizeof t0); memcpy(r->rom + 0x810, t1, sizeof t1); memcpy(r->rom + 0x900, d1, sizeof d1);
  core_board_free(r->b); CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p); r->b->tap = tap; r->b->tap_ctx = r;
  r->nrec = 0; core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log); core_board_attach_sched(r->b, &r->s);
  rig_run(r, 300000);
  rig_run(r, line_start(r, core_log_clock(&r->c->log), 10));
  unsigned bad = 0;
  if (r->b->wram[0x3000] != 0x5a || r->b->wram[0x3001] != 0xd7 || r->b->wram[0x3002] != 0) { bad++; fprintf(stderr, "  [%s] HDMA WRAM %02x %02x %02x\n", model, r->b->wram[0x3000], r->b->wram[0x3001], r->b->wram[0x3002]); }
  if (r->p->ppu->cgram[0] != 0x2211 || r->p->ppu->cgram[1] != 0x4433) { bad++; fprintf(stderr, "  [%s] HDMA CGRAM %04x %04x\n", model, r->p->ppu->cgram[0], r->p->ppu->cgram[1]); }
  CHECK(bad == 0);
  CHECK((r->b->hdma_done & 3) == 3);
  /* the halts in the S-CPU log: group the HDMA entries (and refreshes between them) into stretches */
  unsigned nh = 0; const HaltShape *hset = scpu_halt_shapes(r->ref, &nh);
  const HaltShape *hi = halt_shape_find(hset, nh, HALT_ROLE_HDMA_INIT), *hl = halt_shape_find(hset, nh, HALT_ROLE_HDMA_LINE);
  unsigned nd = 0; const DmaShape *dset = scpu_dma_shapes(r->ref, &nd), *ds = dma_shape_find(dset, nd, QM_UNIT_DMA_HDMA);
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  unsigned nstretch = 0, lens_bad = 0;
  uint64_t first_s = 0;
  for (size_t i = 0; i < n; i++) {
    if (E[i].kind != QM_UNIT_DMA_HDMA || (i && (E[i - 1].kind == QM_UNIT_DMA_HDMA || (E[i - 1].kind == QM_EVENT_HALT_REFRESH && i > 1 && E[i - 2].kind == QM_UNIT_DMA_HDMA)))) continue;
    const uint64_t S = E[i].start; size_t j = i; uint64_t reflen = 0, end = S;
    while (j < n && (E[j].kind == QM_UNIT_DMA_HDMA || E[j].kind == QM_EVENT_HALT_REFRESH)) { if (E[j].kind == QM_EVENT_HALT_REFRESH) reflen += E[j].length; end = E[j].start + E[j].length; j++; }
    while (j < n && E[j].kind != QM_UNIT_INSN) j++;
    CoreBeam bm; core_ppu_beam_at(r->p, S, &bm);
    const int init = nstretch == 0;
    const uint64_t pt = halt_shape_point_on_line(init ? hi : hl, bm.line_start);
    /* the work of this stretch from the rows: init: ch0 direct + ch1 indirect; lines 0..3 per bsnes's channel walk */
    static const uint32_t k_line_bytes[4][2] = { { 1, 2 }, { 0, 2 }, { 0, 0 }, { 1, 0 } };   /* transferred units per line: ch0, ch1 */
    uint64_t work;
    if (init) work = dma_shape_hdma_init_work(ds, 0, 0, 1) + dma_shape_hdma_init_work(ds, 1, 0, 0);
    else {
      const unsigned L = nstretch - 1;
      work = 0;
      if (L < 4) {
        work += k_line_bytes[L][0] * ds->slot_clocks * ds->unit_bytes[0] + (k_line_bytes[L][1] ? ds->slot_clocks * ds->unit_bytes[2] : 0);
        if (L <= 3) work += dma_shape_hdma_line_work(ds, 0, 0, 0, L == 2 || L == 3, L == 3, L == 3 ? 0 : 1);   /* ch0: counter re-read at lines 2 ($81) and 3 ($00, terminated) */
        if (L <= 1) work += dma_shape_hdma_line_work(ds, 2, 1, 0, L == 1, L == 1, 0);   /* ch1: lines 0, 1 live; reload at line 1 reads $00 */
      }
    }
    const uint64_t align = ds->align_grid ? ds->align_grid - ((S + ds->align_offset) & (ds->align_grid - 1u)) : 0;
    const uint64_t want = dma_shape_halt_clocks(ds, S, work + 0 * align, (uint32_t)E[j].length, NULL, NULL);
    if (S < pt || bm.v != (init ? 0u : nstretch - 1) || end - S != want + reflen) { lens_bad++; fprintf(stderr, "  [%s] HDMA stretch %u at %llu (line %u, point %llu): %llu, want %llu + refresh %llu\n", model, nstretch, (unsigned long long)S, bm.v, (unsigned long long)pt, (unsigned long long)(end - S), (unsigned long long)want, (unsigned long long)reflen); }
    if (nstretch == 1) first_s = S;
    nstretch++;
  }
  CHECK(nstretch == 5 && lens_bad == 0);
  uint64_t first = 0; unsigned nb = 0;
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_UNIT_DMA_HDMA) { if (!nb) first = r->rec[i].due; nb++; }
  const uint64_t a1 = ds->align_grid ? ds->align_grid - ((first_s + ds->align_offset) & (ds->align_grid - 1u)) : 0;
  CHECK(nb == 2 + 4 && first == first_s + a1 + ds->setup_clocks + ds->slot_clocks);
  rig_free(r); free(r);
}

/* An HDMA inside a general DMA (bsnes cpu/timing.cpp:173-190, dma.cpp:35-41): HDMA channel 1 (direct, mode 2 to $2122, repeat $FF) runs at each line
 * point the DMA (channel 0, 600 bytes ROM to the WRAM port, started at the top of the display) spans. Each HDMA inside is charged by the HDMA shape's
 * nested rule, the execution model's (ShapeModel.scpu->dma_native, else its own DMA table row; bsnes v115: no align step; set-up, work = two
 * slots + the counter read; no tail) and the DMA's tail rounds over the counted part
 * (dma_shape_halt_clocks_nested); refreshes inside are added. The DMA's data still lands. */
static void test_hdma_in_dma(const char *model) {
  Asm a = { { 0 }, 0 };
  enum { N0 = 600 };
  e1(&a, 0x18); e1(&a, 0xfb);
  static const struct { uint16_t reg; uint8_t v; } k_w[] = {
    { 0x2181, 0x00 }, { 0x2182, 0x40 }, { 0x2183, 0x00 }, { 0x2121, 0x00 },
    { 0x4300, 0x00 }, { 0x4301, 0x80 }, { 0x4302, 0x00 }, { 0x4303, 0x90 }, { 0x4304, 0x00 }, { 0x4305, N0 & 0xff }, { 0x4306, N0 >> 8 },
    { 0x4310, 0x02 }, { 0x4311, 0x22 }, { 0x4312, 0x00 }, { 0x4313, 0x88 }, { 0x4314, 0x00 } };
  for (unsigned i = 0; i < sizeof k_w / sizeof k_w[0]; i++) { e2(&a, 0xa9, k_w[i].v); e3(&a, 0x8d, k_w[i].reg); }
  e3(&a, 0xad, 0x4212); e2(&a, 0x10, 0xfb);   /* vblank */
  e2(&a, 0xa9, 0x02); e3(&a, 0x8d, 0x420c);
  e3(&a, 0xad, 0x4212); e2(&a, 0x30, 0xfb);   /* the display (line 0 of the next frame) */
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x420b);
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  r->rom[0x800] = 0xff; for (unsigned i = 1; i < 256; i++) r->rom[0x800 + i] = (uint8_t)i;
  for (unsigned i = 0; i < N0; i++) r->rom[0x1000 + i] = (uint8_t)(i * 3 + 7);
  core_board_free(r->b); CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p); r->b->tap = tap; r->b->tap_ctx = r;
  r->nrec = 0; core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log); core_board_attach_sched(r->b, &r->s);
  rig_run(r, 300000);
  rig_run(r, line_start(r, core_log_clock(&r->c->log), 12));
  unsigned bad = 0;
  for (unsigned i = 0; i < N0; i++) if (r->b->wram[0x4000 + i] != r->rom[0x1000 + i]) bad++;
  CHECK(bad == 0);
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  size_t f = n, l = n;
  for (size_t i = 0; i < n; i++) if (E[i].kind == QM_UNIT_DMA_GENERAL) { if (f == n) f = i; l = i; }
  CHECK(f < n);
  if (f >= n) { rig_free(r); free(r); return; }
  unsigned nd = 0; const DmaShape *dset = scpu_dma_shapes(r->ref, &nd), *gs = dma_shape_find(dset, nd, QM_UNIT_DMA_GENERAL), *hs = dma_shape_find(dset, nd, QM_UNIT_DMA_HDMA);
  const uint64_t S = E[f].start, end = E[l].start + E[l].length;
  uint64_t reflen = 0, ntotal = 0, ncounted = 0; unsigned nh = 0;
  const uint64_t work = hs->slot_clocks * hs->unit_bytes[2] + dma_shape_hdma_line_work(hs, 2, 0, 0, 0, 0, 0);
  const ShapeScpuPoints *xpt = shape_model_scpu(shape_model_find(model));
  const DmaNested *nr = xpt->dma_native ? &xpt->dma_native[1].nested : &hs->native.nested;   /* the execution model's nested rule */
  for (size_t i = f; i <= l; i++) {
    if (E[i].kind == QM_EVENT_HALT_REFRESH) { reflen += E[i].length; continue; }
    if (E[i].kind != QM_UNIT_DMA_HDMA || E[i - 1].kind == QM_UNIT_DMA_HDMA) continue;
    uint64_t hl = 0; size_t j = i; while (j <= l && (E[j].kind == QM_UNIT_DMA_HDMA || E[j].kind == QM_EVENT_HALT_REFRESH)) { if (E[j].kind == QM_UNIT_DMA_HDMA) hl += E[j].length; j++; }
    const uint64_t al = nr->align_grid ? nr->align_grid - (E[i].start & (nr->align_grid - 1u)) : 0;
    if (hl != al + hs->setup_clocks + work) { bad++; fprintf(stderr, "  [%s] nested HDMA at %llu: %llu, want %llu\n", model, (unsigned long long)E[i].start, (unsigned long long)hl, (unsigned long long)(al + hs->setup_clocks + work)); }
    ntotal += hl; ncounted += (nr->align_counts ? al : 0) + (nr->setup_counts ? hs->setup_clocks + work : 0); nh++;
  }
  size_t pr = l + 1; while (pr < n && E[pr].kind != QM_UNIT_INSN) pr++;
  const uint32_t bytes[1] = { N0 };
  const uint64_t body = dma_shape_body_clocks(gs, 1, bytes);
  const uint64_t want = nr->defined ? dma_shape_halt_clocks_nested(gs, S, body, (uint32_t)E[pr].length, ntotal, ncounted + (gs->refresh_in_resume_rounding ? reflen : 0), NULL, NULL) : 0;
  if (end - S != want + reflen || nh < 2 || bad) fprintf(stderr, "  [%s] DMA with %u HDMAs: %llu, want %llu + refresh %llu (bad %u)\n", model, nh, (unsigned long long)(end - S), (unsigned long long)want, (unsigned long long)reflen, bad);
  CHECK(!nr->defined || (end - S == want + reflen && nh >= 2 && bad == 0));
  rig_free(r); free(r);
}

/* bsnes cpu/timing.cpp aluEdge, independently: `steps` steps of a multiply (op 1) or divide (op 2) */
static void ref_alu(int op, uint16_t a, uint8_t bv, uint16_t q0, unsigned steps, uint16_t *rddiv, uint16_t *rdmpy) {   /* q0: RDDIV before a divide (its write leaves it) */
  uint32_t shift; uint16_t q, m;
  if (op == 1) { m = 0; q = (uint16_t)(bv << 8 | (a & 0xff)); shift = bv; } else { m = a; q = q0; shift = (uint32_t)bv << 16; }
  for (unsigned i = 0; i < steps && i < (op == 1 ? 8u : 16u); i++) {
    if (op == 1) { if (q & 1) m = (uint16_t)(m + shift); q >>= 1; shift <<= 1; }
    else { q = (uint16_t)(q << 1); shift >>= 1; if (m >= shift) { m = (uint16_t)(m - shift); q |= 1; } }
  }
  *rddiv = q; *rdmpy = m;
}
/* The math unit (step 5): multiplies and divides read back after n = 0..6 NOPs. A read at cycle R of an operation started by the write at cycle W sees
 * (R - W) - first steps (the unit rows: count, first step cycle; a write's step is at its start, a read's at its end), plus the credit row's
 * count per refresh the log shows between them; the value is bsnes's aluEdge after that many steps (a divide starts from the RDDIV the previous
 * operation left: io.cpp's $4206 write does not clear it). Every operation here completes before the next starts. */
static void test_math(const char *model) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  for (unsigned n = 0; n < 7; n++) {   /* multiply $D5 x $9B */
    e2(&a, 0xa9, 0x9b); e3(&a, 0x8d, 0x4202); e2(&a, 0xa9, 0xd5); e3(&a, 0x8d, 0x4203);
    for (unsigned k = 0; k < n; k++) e1(&a, 0xea);
    e3(&a, 0xad, 0x4216); e3(&a, 0x8d, (uint16_t)(0x1000 + 4 * n)); e3(&a, 0xad, 0x4217); e3(&a, 0x8d, (uint16_t)(0x1001 + 4 * n));
  }
  for (unsigned n = 0; n < 7; n++) {   /* divide $F234 / $56 */
    e2(&a, 0xa9, 0x34); e3(&a, 0x8d, 0x4204); e2(&a, 0xa9, 0xf2); e3(&a, 0x8d, 0x4205); e2(&a, 0xa9, 0x56); e3(&a, 0x8d, 0x4206);
    for (unsigned k = 0; k < n; k++) e1(&a, 0xea);
    e3(&a, 0xad, 0x4214); e3(&a, 0x8d, (uint16_t)(0x1100 + 4 * n)); e3(&a, 0xad, 0x4216); e3(&a, 0x8d, (uint16_t)(0x1101 + 4 * n));
    e3(&a, 0xad, 0x4215); e3(&a, 0x8d, (uint16_t)(0x1102 + 4 * n));
  }
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  rig_run(r, 40000);
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  const unsigned credit = dev_entry(scpu_unit_table_model(r->ref), SCPU_U_MATH_REFRESH_CREDIT)->count;
  unsigned bad = 0, nread = 0;
  /* walk the cycles: the index of every cycle, the starting writes and the reads */
  uint64_t cyc = 0, w_cyc = 0; size_t w_i = 0; int op = 0; uint16_t q0 = 0, qfin = 0, mfin;
  for (size_t i = 0; i < n; i++) {
    if (E[i].kind != QM_UNIT_INSN) continue;
    const uint16_t adr = (uint16_t)E[i].arg;
    if (E[i].reserved == CORE_ACC_WRITE && (adr == 0x4203 || adr == 0x4206)) { op = adr == 0x4203 ? 1 : 2; w_cyc = cyc; w_i = i; q0 = qfin; ref_alu(op, op == 1 ? 0x9b : 0xf234, op == 1 ? 0xd5 : 0x56, q0, 99, &qfin, &mfin); }
    if (E[i].reserved == CORE_ACC_READ && adr >= 0x4214 && adr <= 0x4217 && op) {
      unsigned nref = 0; for (size_t j = w_i; j < i; j++) if (E[j].kind == QM_EVENT_HALT_REFRESH) nref++;
      const unsigned first = scpu_math_first_step_cycle((DevRef)r->ref, op == 2);
      const uint64_t d = cyc - w_cyc;
      const unsigned steps = (unsigned)((d > first ? d - first : 0) + (uint64_t)nref * credit);
      uint16_t q, m; ref_alu(op, op == 1 ? 0x9b : 0xf234, op == 1 ? 0xd5 : 0x56, q0, steps, &q, &m);
      const uint8_t want = adr == 0x4214 ? (uint8_t)q : adr == 0x4215 ? (uint8_t)(q >> 8) : adr == 0x4216 ? (uint8_t)m : (uint8_t)(m >> 8);
      /* the value read is what the next STA stores */
      size_t k = i + 1; while (k < n && !(E[k].kind == QM_UNIT_INSN && E[k].reserved == CORE_ACC_WRITE)) k++;
      const uint16_t dst = k < n ? (uint16_t)E[k].arg : 0;
      if (k >= n || r->b->wram[dst] != want) { if (bad++ < 4) fprintf(stderr, "  [%s] math %s $%04x after %u steps: %02x want %02x\n", model, op == 1 ? "mul" : "div", adr, steps, k < n ? r->b->wram[dst] : 0, want); }
      nread++;
    }
    cyc++;
  }
  CHECK(nread == 7 * 2 + 7 * 3 && bad == 0);
  rig_free(r); free(r);
}

/* Auto-joypad (step 5): $4200 bit 0 on; the program waits for $4212 bit 0, reads $4218 at once (mid-read) and again after busy ends ($4218-$421B).
 * The mid-read value is the controller's bits shifted in by the execution model's edges (ShapeModel.scpu->joy) at the read's sample clock (edge 0 clears); the final values are the
 * controllers'; busy is seen. */
static void test_joy(const char *model) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4200);
  const uint16_t wait1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xf0, (uint8_t)(wait1 - (0x8000 + a.n + 2)));
  e3(&a, 0xad, 0x4218); e3(&a, 0x8d, 0x1000); e3(&a, 0xad, 0x4219); e3(&a, 0x8d, 0x1001);
  const uint16_t wait2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xd0, (uint8_t)(wait2 - (0x8000 + a.n + 2)));
  e3(&a, 0xad, 0x4218); e3(&a, 0x8d, 0x1010); e3(&a, 0xad, 0x4219); e3(&a, 0x8d, 0x1011);
  e3(&a, 0xad, 0x421a); e3(&a, 0x8d, 0x1012); e3(&a, 0xad, 0x421b); e3(&a, 0x8d, 0x1013);
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  r->b->ports.live[0] = 0xa5c3; r->b->ports.live[1] = 0x1234;
  rig_run(r, 400000);
  CHECK(r->b->wram[0x1010] == 0xc3 && r->b->wram[0x1011] == 0xa5 && r->b->wram[0x1012] == 0x34 && r->b->wram[0x1013] == 0x12);
  /* the mid-read: the first read of $4218 */
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  size_t i = 0; while (i < n && !(E[i].kind == QM_UNIT_INSN && E[i].reserved == CORE_ACC_READ && (uint16_t)E[i].arg == 0x4218)) i++;
  CHECK(i < n);
  if (i < n) {
    const DevTable *ev = scpu_event_table_model(r->ref);
    const uint64_t t = E[i].start + dev_entry(ev, SCPU_E_ACCESS_SAMPLE)->due;
    CoreBeam bm; core_ppu_beam_at(r->p, t, &bm);
    const uint64_t vbl = line_start(r, t - 3 * 1364, core_ppu_vdisp(r->p));
    const ShapeAutoJoy *u = &r->m->scpu->joy;
    const uint64_t S = shape_autojoy_start(u, vbl);
    unsigned k = 0; for (unsigned e = 0; e < u->nedges; e++) if (S + u->edges[e] <= t) k = e + 1;
    const unsigned bits = k ? k - 1 : 0, nb = u->nedges - 1u;
    const uint16_t want = bits >= nb ? 0xa5c3 : (uint16_t)(0xa5c3 >> (nb - bits));
    const uint8_t got = r->b->wram[0x1000];
    if (got != (uint8_t)want || t < S || bits >= nb) fprintf(stderr, "  [%s] joy mid-read at %llu (start %llu): %02x want %02x (%u bits)\n", model, (unsigned long long)t, (unsigned long long)S, got, (uint8_t)want, bits);
    CHECK(got == (uint8_t)want && t >= S && bits < nb);
  }
  rig_free(r); free(r);
}

/* The pad sample point: the read takes the controllers' buttons when the auto read's strobe falls, not at its start. The host changes the pads at a
 * clock between the read's start and that point (taken) and again after it (not taken). The expected offset from the read's start, per model:
 *   bsnes   v115 takes them at the start (latch 1 and 0 at counter 0): not run here, see tests/core/bsnes_exec_test.c autojoy;
 *   mesence InternalRegisters.cpp:82-108: strobe up at step 0, busy at step 1 (the start), strobe down at step 2 (start + 128); BaseControlDevice.cpp:67-75
 *           refreshes the state on the falling edge;
 *   fpga    MiSTer rtl/CPU.vhd:1263-1316: AUTO_JOY_STRB up with JOYRD_BUSY, down at the next 128-clock slot (facts/dma-fpga-sim.md gives the busy window only). */
static void test_joy_sample(const char *model, unsigned want_off) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x4200);
  const uint16_t wait1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xf0, (uint8_t)(wait1 - (0x8000 + a.n + 2)));
  const uint16_t wait2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e2(&a, 0x29, 0x01); e2(&a, 0xd0, (uint8_t)(wait2 - (0x8000 + a.n + 2)));
  e3(&a, 0xad, 0x4218); e3(&a, 0x8d, 0x1010); e3(&a, 0xad, 0x4219); e3(&a, 0x8d, 0x1011);
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  const uint16_t pa[2] = { 0x1111, 0 }, pb[2] = { 0xa5c3, 0 }, pc[2] = { 0x5a3c, 0 };
  core_board_set_pads(r->b, pa, 0);
  const uint64_t vbl = line_start(r, 0, core_ppu_vdisp(r->p)), S = shape_autojoy_start(&r->m->scpu->joy, vbl), P = S + want_off;
  rig_run(r, S + 1);
  const uint64_t t1 = core_log_clock(&r->c->log);
  core_board_set_pads(r->b, pb, t1);
  rig_run(r, P + 1);
  const uint64_t t2 = core_log_clock(&r->c->log);
  core_board_set_pads(r->b, pc, t2);
  rig_run(r, S + r->m->scpu->joy.busy + 2000);
  const uint16_t got = (uint16_t)(r->b->wram[0x1010] | r->b->wram[0x1011] << 8);
  if (got != 0xa5c3 || !(t1 > S && t1 < P && t2 > P)) fprintf(stderr, "  [%s] joy sample: start %llu, pads at %llu and %llu, read %04x want a5c3 (sampled at start + %u)\n", model,
      (unsigned long long)S, (unsigned long long)t1, (unsigned long long)t2, got, want_off);
  CHECK(t1 > S && t1 < P && t2 > P && got == 0xa5c3);
  rig_free(r); free(r);
}

static unsigned r_joy_sample(const char *model) { return shape_model_find(model)->scpu->joy.sample; }
int main(void) {
  shape_models_register_builtins();
  static const char *models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) {
    test_nmi(models[i]);
    test_nmi_enable(models[i]);
    test_irq(models[i], 0x30, 100, 50);
    test_irq(models[i], 0x20, 0, 10);
    test_irq(models[i], 0x10, 200, 0);
    test_irq_reeval(models[i]);
    test_refresh(models[i]);
    test_dma(models[i]);
    test_hdma(models[i]);
    test_hdma_in_dma(models[i]);
    test_math(models[i]);
    test_joy(models[i]);
    if (r_joy_sample(models[i])) test_joy_sample(models[i], r_joy_sample(models[i]));   /* bsnes v115 takes the pads at the start (0): tests/core/bsnes_exec_test.c autojoy */
  }
  if (g_fail) { fprintf(stderr, "core irq: %d failures\n", g_fail); return 1; }
  printf("core irq: ok\n"); return 0;
}
