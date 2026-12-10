#define _POSIX_C_SOURCE 200809L
/* The PPU participant (core_ppu.h; QM_PART_PPU, user 2026-12-09) and the beam registers of the plain board, against the tables:
 *   - the beam: line starts and lengths over two fields = the halt table's native line rows (halt_shape_native_line_clocks,
 *     halt_shape_native_field_lines), the short line included;
 *   - catch_up(T) renders exactly the lines that end at or before T (one log entry each) and never past T;
 *   - a synthetic program on the board reads $4212 and $4210 in a loop over more than a field: each value = the table's flags at the
 *     read's sample clock (V-blank from the first V-blank line, H-blank from scpu_hblank, RDNMI set at the V-blank line + its row and
 *     cleared by the first read after it), the open-bus bits = the MDR;
 *   - $2137 latches the beam at the read's sample clock: $213C/$213D give the table's dot (scpu_latch_dot) and line;
 *   - line 0 runs the leaf's line-0 work at the line's start (bsnes sfc/ppu-fast PPU::main -> scanline() at vcounter 0, hcounter 0, which
 *     clears io.obj.rangeOver/timeOver; the field bit flips with the counter's vcounter wrap), as the old core does (ppu_runLineState(0) at
 *     h 0, and once at boot): $213E's range-over bit set by 128 sprites on a line is clear on the next field's first lines, $213F bit 7
 *     alternates from field to field, starting as the old core's boot (line 0 run once: set in field 0).
 * bsnes, fpga, mesence. */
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

static void test_beam(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  CorePpu *p = calloc(1, sizeof *p);
  CHECK(core_ppu_init(p, m));
  const ShapeRef ref = shape_ref_parse(m->name, SHAPE_REF_BSNES);
  unsigned n; const HaltShape *hset = scpu_halt_shapes(ref, &n), *hs = halt_shape_find(hset, n, HALT_ROLE_REFRESH);
  uint64_t t = 0; unsigned bad = 0, lines = 0;
  for (int field = 0; field < 2; field++)
    for (uint32_t v = 0; v < halt_shape_native_field_lines(hs, field, 0); v++) {
      const uint32_t len = halt_shape_native_line_clocks(hs, v, field, 0);
      CoreBeam b0, b1;
      core_ppu_beam_at(p, t, &b0); core_ppu_beam_at(p, t + len - 1, &b1);
      if (b0.v != v || b0.line_start != t || b0.line_len != len || b0.field != field || b1.v != v || b1.line_start != t) if (bad++ < 3)
        fprintf(stderr, "  [%s] field %d v %u: beam v %u start %llu len %u\n", model, field, v, b0.v, (unsigned long long)b0.line_start, b0.line_len);
      t += len; lines++;
    }
  CHECK(bad == 0);
  /* catch-up: the lines ending at or before T, one entry each, the frontier at the last line end */
  CHECK(core_ppu_catch_up(p, t - 1) <= t - 1);
  CHECK(core_log_count(&p->log) == lines - 1);
  core_ppu_catch_up(p, t);
  CHECK(core_log_count(&p->log) == lines && core_log_frontier(&p->log) == t);
  core_ppu_free(p); free(p);
}

/* The line render point (user ruling 2026-12-09: from the model, SCPU_E_LINE_RENDER): a PPU register write at clock t of a displayed line v
 * reaches line v's state when t <= the line's start + the row's due, else the next line's. Observed through the leaf's write journal
 * (ppu_wlog_position: the line a write made now belongs to, = the last line whose state was taken + 1). Writes swept around the point on
 * lines 2..vdisp-2, through core_ppu_write at the write's clock. */
static void test_render_point(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  const ShapeRef ref = shape_ref_parse(m->name, SHAPE_REF_BSNES);
  const DevEntry *r = dev_entry(scpu_event_table_model(ref), SCPU_E_LINE_RENDER);
  CHECK(r && r->anchor == DEV_A_LINE_START);
  if (!r) return;
  CorePpu *p = calloc(1, sizeof *p);
  CHECK(core_ppu_init(p, m));
  const uint32_t vdisp = core_ppu_vdisp(p);
  unsigned bad = 0, n = 0;
  for (uint32_t v = 2; v + 2 < vdisp; v += 7) {   /* from line 2: line 1 is the first whose state a fresh PPU takes */
    CoreBeam b; uint64_t t = 0;
    for (;;) { core_ppu_beam_at(p, t, &b); if (b.v == v) break; t = b.line_start + b.line_len; }
    static const int k_off[] = { -40, -4, -1, 0, 1, 4, 40 };
    for (unsigned k = 0; k < sizeof k_off / sizeof k_off[0]; k++) {
      const uint64_t at = b.line_start + (uint64_t)((int64_t)r->due + k_off[k]);
      core_ppu_write(p, 0x00, 0x0f, at);
      int16_t line = 0; ppu_wlog_position(NULL, &line);
      const int want = (int)v + (k_off[k] > 0);
      n++;
      if (line != want) if (bad++ < 4) fprintf(stderr, "  [%s] write at line %u h %d (render point %d): filed on line %d, want %d\n", model, v, r->due + k_off[k], r->due, line, want);
    }
  }
  CHECK(bad == 0 && n > 100);
  core_ppu_free(p); free(p);
}

/* a tiny assembler */
typedef struct Asm { uint8_t b[128]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void e4(Asm *a, uint8_t op, uint32_t x) { e3(a, op, (uint16_t)x); e1(a, (uint8_t)(x >> 16)); }

typedef struct Rd { uint64_t clock; uint8_t val; uint16_t reg; } Rd;

static void test_registers(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  const ShapeRef ref = shape_ref_parse(m->name, SHAPE_REF_BSNES);
  const DevTable *ev = scpu_event_table_model(ref);
  const uint32_t sample = (uint32_t)dev_entry(ev, SCPU_E_ACCESS_SAMPLE)->due;
  unsigned n; const HaltShape *hset = scpu_halt_shapes(ref, &n), *hs = halt_shape_find(hset, n, HALT_ROLE_REFRESH);
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e1(&a, 0xc2); e1(&a, 0x10);   /* CLC XCE REP #$10 (16-bit X) */
  e1(&a, 0xa2); e1(&a, 0); e1(&a, 0);                          /* LDX #0 */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4212); e4(&a, 0x9f, 0x7f0000);              /* LDA $4212 STA $7F0000,X */
  e3(&a, 0xad, 0x4210); e4(&a, 0x9f, 0x7f8000);              /* LDA $4210 STA $7F8000,X */
  e3(&a, 0xad, 0x2137);                                       /* LDA $2137 (latch) */
  e3(&a, 0xad, 0x213c); e4(&a, 0x9f, 0x7e2000);              /* $213C low, high */
  e3(&a, 0xad, 0x213c); e4(&a, 0x9f, 0x7e6000);
  e3(&a, 0xad, 0x213d); e4(&a, 0x9f, 0x7ea000);              /* $213D low, high */
  e3(&a, 0xad, 0x213d); e4(&a, 0x9f, 0x7ee000);
  e3(&a, 0xad, 0x213f);                                       /* reset the flip-flops */
  e1(&a, 0xe8); e3(&a, 0x4c, loop);                           /* INX JMP loop */
  uint8_t *rom = calloc(0x10000, 1);
  memcpy(rom, a.b, a.n);
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreSched s;
  CHECK(core_board_init(b, CART_LOROM, rom, 0x10000, 0));
  CHECK(core_scpu_init(c, &b->bus, m)); CHECK(core_ppu_init(p, m));
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p);
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log); core_sched_add(&s, &p->part, &p->log);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  const uint64_t field = 262ull * 1364;   /* only the run length: the checks below take every number from the tables */
  while (core_log_clock(&c->log) < field + field / 4) core_scpu_step(&s, &s.member[0], c);
  /* the reads, in order, from the published log: each read cycle of a register, its clock at the sample point */
  Rd *rd = calloc(1 << 16, sizeof *rd); unsigned nr = 0;
  for (size_t i = 0; i < c->log.count; i++) {
    const QmEntry *e = &c->log.e[i];
    if (e->kind == QM_UNIT_INSN && e->reserved == CORE_ACC_READ && !(i && c->log.e[i - 1].kind == QM_UNIT_INSN && c->log.e[i - 1].pos == e->pos && c->log.e[i - 1].arg == e->arg) && ((e->arg & 0xffff) == 0x4212 || (e->arg & 0xffff) == 0x4210 || (e->arg & 0xffff) == 0x2137))
      rd[nr++] = (Rd){ e->start + sample, 0, (uint16_t)e->arg };
  }
  unsigned k12 = 0, k10 = 0, k37 = 0, bad = 0, vb = 0, hb = 0, nmi = 0;
  uint64_t cleared = 0;
  for (unsigned i = 0; i < nr; i++) {
    CoreBeam bm; core_ppu_beam_at(p, rd[i].clock, &bm);
    const unsigned h = (unsigned)(rd[i].clock - bm.line_start);
    const uint32_t vdisp = halt_shape_vdisp(hs, 0);
    if (rd[i].reg == 0x4212) {
      const uint8_t got = b->wram[0x10000 + k12++];
      const int want_vb = bm.v >= vdisp, want_hb = h >= (unsigned)dev_entry(ev, SCPU_E_HBLANK_ON)->due || h < (unsigned)dev_entry(ev, SCPU_E_HBLANK_OFF)->due;   /* the model's rows (scpu_hblank's formula, written out) */
      vb += want_vb; hb += want_hb;
      if (((got >> 7) & 1) != want_vb || ((got >> 6) & 1) != want_hb || (got & 0x3f) != (0x42 & 0x3e)) if (bad++ < 3)
        fprintf(stderr, "  [%s] $4212 #%u v %u h %u: %02x want vb %d hb %d\n", model, k12 - 1, bm.v, h, got, want_vb, want_hb);
    } else if (rd[i].reg == 0x4210) {
      const uint8_t got = b->wram[0x18000 + k10++];
      /* RDNMI: set at the V-blank line start + the execution model's rdnmi_set; the first read at or after it returns it and clears it */
      uint64_t vbl_start = bm.line_start;
      for (uint32_t v = vdisp; v < bm.v; v++) vbl_start -= halt_shape_native_line_clocks(hs, v, bm.field, 0);
      const uint64_t set = vbl_start + (uint64_t)shape_model_find(model)->scpu->rdnmi_set;   /* the execution model's (ShapeModel.scpu) */
      const int want = bm.v >= vdisp && rd[i].clock >= set && cleared < set;
      if (want) { cleared = rd[i].clock; nmi++; }
      if (((got >> 7) & 1) != want || (got & 0x70) != 0x40 || (got & 0x0f) != 2) if (bad++ < 3)
        fprintf(stderr, "  [%s] $4210 #%u v %u h %u: %02x want %d\n", model, k10 - 1, bm.v, h, got, want);
    } else {
      const unsigned i37 = k37++;
      const DevEntry *l1 = dev_entry(ev, SCPU_E_LATCH_DOT_LONG1), *l2 = dev_entry(ev, SCPU_E_LATCH_DOT_LONG2);   /* scpu_latch_dot's formula over the model's rows */
      const unsigned dot = bm.line_len != hs->line_clocks || h <= (unsigned)l1->due ? h >> 2 : h <= (unsigned)l2->due ? (h - l1->count) >> 2 : (h - l2->count) >> 2;
      const unsigned gh = b->wram[0x2000 + i37] | (b->wram[0x6000 + i37] & 1) << 8, gv = b->wram[0xa000 + i37] | (b->wram[0xe000 + i37] & 1) << 8;
      if (gh != dot || gv != bm.v) if (bad++ < 3) fprintf(stderr, "  [%s] latch #%u: %u,%u want %u,%u\n", model, i37, gh, gv, dot, bm.v);
    }
  }
  CHECK(bad == 0);
  if (!(k12 > 500 && k37 > 500 && vb > 10 && hb > 10 && nmi == 1)) fprintf(stderr, "  [%s] reads $4212 %u, latches %u, vblank %u, hblank %u, rdnmi %u\n", model, k12, k37, vb, hb, nmi);
  CHECK(k12 > 500 && k37 > 500 && vb > 10 && hb > 10 && nmi == 1);
  core_scpu_free(c); core_ppu_free(p); core_board_free(b); free(c); free(p); free(b); free(rom); free(rd);
}

/* line 0's work (see the header): direct register traffic on the participant */
static void test_line0(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  CorePpu *p = calloc(1, sizeof *p);
  CHECK(core_ppu_init(p, m));
  uint64_t t = 1;
  core_ppu_write(p, 0x00, 0x80, t++); core_ppu_write(p, 0x01, 0x00, t++); core_ppu_write(p, 0x02, 0x00, t++); core_ppu_write(p, 0x03, 0x00, t++);
  for (unsigned i = 0; i < 128; i++) { core_ppu_write(p, 0x04, 0x00, t++); core_ppu_write(p, 0x04, 20, t++); core_ppu_write(p, 0x04, 0, t++); core_ppu_write(p, 0x04, 0, t++); }
  for (unsigned i = 0; i < 32; i++) core_ppu_write(p, 0x04, 0x00, t++);
  core_ppu_write(p, 0x2c, 0x10, t++); core_ppu_write(p, 0x00, 0x0f, t++);
  CoreBeam b0; core_ppu_beam_at(p, 0, &b0);
  CHECK(t < b0.line_len);   /* all in line 0 of field 0 */
  uint8_t r3e[3][2], r3f[3];
  for (int f = 0; f < 3; f++) {
    CoreBeam b; uint64_t at = 0; int seen = 0;
    for (;;) { core_ppu_beam_at(p, at, &b); if (b.v == 0) seen++; if (seen == f + 1 && b.v == 10) break; at = b.line_start + b.line_len; }
    r3e[f][0] = core_ppu_read(p, 0x3e, b.line_start + 8);    /* before the sprite lines */
    for (;;) { core_ppu_beam_at(p, at, &b); if (b.v == 100) break; at = b.line_start + b.line_len; }
    r3e[f][1] = core_ppu_read(p, 0x3e, b.line_start + 8);    /* after them */
    r3f[f] = core_ppu_read(p, 0x3f, b.line_start + 16);
  }
  for (int f = 0; f < 3; f++) {
    if (!((r3e[f][1] & 0x40) && (f == 0 || !(r3e[f][0] & 0x40)))) fprintf(stderr, "  [%s] field %d: $213E line 10 %02x, line 100 %02x\n", model, f, r3e[f][0], r3e[f][1]);
    CHECK(r3e[f][1] & 0x40);
    if (f) CHECK(!(r3e[f][0] & 0x40));
  }
  if (!((r3f[0] & 0x80) && !(r3f[1] & 0x80) && (r3f[2] & 0x80))) fprintf(stderr, "  [%s] $213F fields 0-2: %02x %02x %02x\n", model, r3f[0], r3f[1], r3f[2]);
  CHECK((r3f[0] & 0x80) && !(r3f[1] & 0x80) && (r3f[2] & 0x80));
  core_ppu_free(p); free(p);
}

int main(void) {
  shape_models_register_builtins();
  static const char *models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) { test_beam(models[i]); test_registers(models[i]); test_render_point(models[i]); test_line0(models[i]); }
  if (g_fail) { fprintf(stderr, "core ppu: %d failures\n", g_fail); return 1; }
  printf("core ppu: ok\n"); return 0;
}
