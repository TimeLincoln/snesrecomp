/* core_ppu.c: see core_ppu.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_ppu.h"

extern Snes *g_snes;
extern void (*g_ppu_latch_position_hook)(uint16_t *h_dot, uint16_t *v);
extern int g_ppu_access_rule, g_ppu_hdma_vram_block, g_ppu_vram_read_gate;
extern bool (*g_ppu_beam_hook)(uint16_t adr, uint16_t *h_clock, uint16_t *v);
extern uint8_t g_ppu_wlog_src;

static uint32_t line_len(const CorePpu *p, uint32_t v, int field, int interlace) { return halt_shape_native_line_clocks(p->lines, v, field, interlace); }
static int live_interlace(const CorePpu *p) { return p->ppu && PPU_interlace(p->ppu); }
static int live_overscan(const CorePpu *p) { return p->ppu && PPU_overscan(p->ppu); }

/* the next line: a field ends after its field lines; the interlace bit is taken as it is when the beam enters the execution model's line
 * (p->interlace_line; 0: the field's start) */
static void next_line(const CorePpu *p, CoreBeam *b) {
  b->line_start += b->line_len;
  if (++b->v >= halt_shape_native_field_lines(p->lines, b->field, b->interlace)) { b->v = 0; b->field ^= 1; if (!p->interlace_line) b->interlace = (uint8_t)live_interlace(p); }
  else if (p->interlace_line && b->v == p->interlace_line) b->interlace = (uint8_t)live_interlace(p);
  b->line_len = line_len(p, b->v, b->field, b->interlace);
}
static CoreBeam origin(const CorePpu *p) { CoreBeam b = { 0, 0, 0, 0, (uint8_t)live_interlace(p) }; b.line_len = line_len(p, 0, 0, b.interlace); return b; }

void core_ppu_beam_at(const CorePpu *p, uint64_t t, CoreBeam *out) {
  CoreBeam b = t >= p->at.line_start ? p->at : origin(p);
  while (t >= b.line_start + b.line_len) next_line(p, &b);
  *out = b;
}

uint32_t core_ppu_vdisp(const CorePpu *p) {
  return p->vdisp_known ? p->vdisp : halt_shape_vdisp_for(p->lines, live_overscan(p), p->ov_line0, live_overscan(p));
}

static void set_ctx_beam(CorePpu *p, const CoreBeam *b, uint64_t t) {
  p->ctx->hPos = (uint16_t)(t - b->line_start); p->ctx->vPos = (uint16_t)b->v;
  g_snes = p->ctx; g_ppu_access_rule = p->access_rule; g_ppu_hdma_vram_block = p->hdma_vram_block;
  g_ppu_vram_read_gate = p->vram_read_gate;
}

/* the line `p->at` reaches the model's render point: the leaf takes its state (sprites, windows; pixels are the host's, PpuBeginDrawing, as in the
 * old core) for a displayed line */
static void render_line(CorePpu *p) {
  const CoreBeam b = p->at;
  p->rendered = 1;
  if (b.v < 1 || b.v >= core_ppu_vdisp(p) || !p->ppu) return;
  set_ctx_beam(p, &b, b.line_start + p->render_point);
  const uint8_t range0 = p->ppu->rangeOver, time0 = p->ppu->timeOver;
  ppu_runLineState(p->ppu, (int)b.v);
  if (p->obj_over_layer && !((p->ppu->screenEnabled[0] | p->ppu->screenEnabled[1]) & 0x10)) { p->ppu->rangeOver = range0; p->ppu->timeOver = time0; }   /* ppu_obj_over_layer: no object layer on either screen, no flag */
  if (p->obj_over_vblank) {   /* ppu_obj_over_vblank: what the line sets is held back until that line (bsnes renders the cached lines when the V-blank line starts) */
    p->pend_range |= p->ppu->rangeOver; p->pend_time |= p->ppu->timeOver;
    p->ppu->rangeOver = range0; p->ppu->timeOver = time0;
  }
  if (p->video && p->video->line) p->video->line(p->video->ctx, p->ppu, b.v);
}
/* line 0 starts (the frontier enters it, or the PPU comes out of reset at clock 0): the leaf's line-0 work (field flag flip, range/time-over clear,
 * mosaic start). bsnes sfc/ppu-fast: PPU::main calls scanline() at hcounter 0 of every line, and at vcounter 0 it clears io.obj.rangeOver/timeOver;
 * the field bit flips at the counter's vcounter wrap, the same clock. The old core runs it there too (ppu_runLineState(0) at h 0, once at boot).
 * fpga and mesence take the same point (approximate: their line-0 points are not in the tables). */
static void start_line0(CorePpu *p) {
  if (!p->ppu) return;
  set_ctx_beam(p, &p->at, p->at.line_start);
  ppu_runLineState(p->ppu, 0);
  p->pend_range = p->pend_time = 0;
}
/* the line `p->at` ends: step to the next line, run the leaf's line-start calls there */
static void end_line(CorePpu *p) {
  const CoreBeam b = p->at;
  if (!p->rendered) render_line(p);
  set_ctx_beam(p, &b, b.line_start);
  if (b.v == 0) p->ov_line0 = (uint8_t)live_overscan(p);
  QmEntry e = { b.line_start, b.line_len, 0, b.v, b.field, QM_PART_PPU, QM_PART_PPU, 0 };
  core_log_append(&p->log, &e);
  core_log_trim(&p->log);
  next_line(p, &p->at);
  p->rendered = 0;
  const uint32_t v = p->at.v;
  set_ctx_beam(p, &p->at, p->at.line_start);
  if (v == 0) { p->vdisp_known = 0; p->prev_vbl_start = p->vbl_start; p->vbl_start = UINT64_MAX; p->field_start = p->at.line_start; start_line0(p); }
  if (v == p->lines->native.vdisp_normal) {   /* the first possible V-blank line: the field's vdisp is decided here */
    p->ov_start = (uint8_t)live_overscan(p);
    if (p->ppu) ppu_checkOverscan(p->ppu);
    p->vdisp = halt_shape_vdisp_for(p->lines, live_overscan(p), p->ov_line0, p->ov_start); p->vdisp_known = 1;
  }
  if (p->vdisp_known && v == p->vdisp) {
    p->vbl_start = p->at.line_start;
    if (p->obj_over_vblank && p->ppu) { p->ppu->rangeOver |= p->pend_range; p->ppu->timeOver |= p->pend_time; }   /* ppu_obj_over_vblank: the flags the field's lines set are readable */
    if (p->video && p->video->field_end) p->video->field_end(p->video->ctx);   /* the field's displayed lines are all captured */
    if (p->ppu) ppu_handleVblank(p->ppu);
  }
  if (p->on_line) p->on_line(p->on_line_ctx, p);
}

/* A write at the render point itself still reaches the line (SCPU_E_LINE_RENDER: writes at clocks <= line start + due): the state is taken once
 * the target passes the point. */
uint64_t core_ppu_catch_up(CorePpu *p, uint64_t T) {
  for (;;) {
    if (!p->rendered && p->at.line_start + p->render_point < T) render_line(p);
    if (p->at.line_start + p->at.line_len > T) break;
    end_line(p);
  }
  core_part_sync(&p->part, &p->log);
  return core_log_frontier(&p->log);
}

/* ---- the beam the leaf asks for ---- */
/* The leaf asks the host for the beam at the access (g_ppu_beam_hook; the old runner's snes_ppu_beam): here the beam set for the access by set_ctx_beam (h in master
 * clocks into the line, V), from the execution model's line rows. It answers exactly the addresses whose rule the execution model carries:
 *   $2118 / $2119          the VRAM data-port gate (a CPU or HDMA write while the display is on and V < vdisp is dropped, the address still advances; ppu_hdma_vram_block
 *                          says whether an HDMA write is)
 *   $2116 / $2117 / $2139 / $213A   the VRAM read side (ppu_vram_read_gate 1: the prefetch / reload load 0 then)
 *   $2138 / $213B          the render-address reads (ppu_access_rule 2, MesenCE's; rule 1 is bsnes's latches, which need no beam hook; rule 0 the CPU's addresses)
 * Every other address answers "no beam", which is what the leaf did before the hook was installed. The raster journal's INIDISP dot ($2100, ppu.c ppu_write) is the
 * raster machine's: the new core arms no raster journal (ppu_rasterBegin* is called only by the old runner's beam frame driver), so no rule, hook false. */
static bool beam_hook(uint16_t adr, uint16_t *h_clock, uint16_t *v) {
  if (!g_snes) return false;
  switch (adr) {
  case 0x2118: case 0x2119: break;
  case 0x2116: case 0x2117: case 0x2139: case 0x213a: if (!g_ppu_vram_read_gate) return false; break;
  case 0x2138: case 0x213b: if (g_ppu_access_rule != 2) return false; break;
  default: return false;
  }
  *h_clock = g_snes->hPos; *v = g_snes->vPos;
  return true;
}

/* ---- registers ---- */
static CorePpu *s_latching; static uint64_t s_latch_t;
static void latch_hook(uint16_t *h_dot, uint16_t *v) {
  const CorePpu *p = s_latching;
  CoreBeam b; core_ppu_beam_at(p, s_latch_t, &b);
  const int short_line = b.line_len != p->lines->line_clocks;
  *h_dot = (uint16_t)scpu_latch_dot((DevRef)p->ref, (unsigned)(s_latch_t - b.line_start), short_line);   /* the model's latch rows */
  *v = (uint16_t)b.v;
}
uint8_t core_ppu_read(CorePpu *p, uint8_t adr, uint64_t t) {
  core_ppu_catch_up(p, t);
  CoreBeam b; core_ppu_beam_at(p, t, &b); set_ctx_beam(p, &b, t);
  if (adr == 0x37) { s_latching = p; s_latch_t = t + (uint64_t)dev_entry(p->ev, SCPU_E_SLHV_LATCH)->due; g_ppu_latch_position_hook = latch_hook; }
  if (adr == 0x3f && p->field_at_sync && b.v + 1 == halt_shape_native_field_lines(p->lines, b.field, b.interlace) && t > b.line_start) {
    p->ppu->evenFrame ^= 1;   /* ppu_field_at_sync: the PPU finishes the field's last line when the read synchronizes it, flipping its counter's field */
    const uint8_t r = ppu_read(p->ppu, adr);
    p->ppu->evenFrame ^= 1;
    return r;
  }
  return ppu_read(p->ppu, adr);
}
/* The value core_ppu_read returns at t, without its side effects (the S-CPU's decode looks ahead at a register it executes from; the access itself reads and latches at its cycle). */
uint8_t core_ppu_peek(CorePpu *p, uint8_t adr, uint64_t t) {
  core_ppu_catch_up(p, t);
  CoreBeam b; core_ppu_beam_at(p, t, &b); set_ctx_beam(p, &b, t);
  if (adr == 0x3f && p->field_at_sync && b.v + 1 == halt_shape_native_field_lines(p->lines, b.field, b.interlace) && t > b.line_start) {
    p->ppu->evenFrame ^= 1;
    const uint8_t r = ppu_peek(p->ppu, adr);
    p->ppu->evenFrame ^= 1;
    return r;
  }
  return ppu_peek(p->ppu, adr);
}
void core_ppu_latch(CorePpu *p, uint64_t t) {
  core_ppu_catch_up(p, t);
  CoreBeam b; core_ppu_beam_at(p, t, &b); set_ctx_beam(p, &b, t);
  s_latching = p; s_latch_t = t; g_ppu_latch_position_hook = latch_hook;
  (void)ppu_read(p->ppu, 0x37);   /* the leaf's latch (it latches while its latch line, WRIO bit 7, is up) */
}
void core_ppu_write(CorePpu *p, uint8_t adr, uint8_t v, uint64_t t) {
  core_ppu_catch_up(p, t);
  CoreBeam b; core_ppu_beam_at(p, t, &b); set_ctx_beam(p, &b, t);
  if (adr == 0x00 && p->inidisp_oam_reset && (p->ppu->inidisp & 0x80) && b.v == core_ppu_vdisp(p)) {   /* the OAM address reset (as at the vblank line's start) */
    p->ppu->oamAdr = p->ppu->oamaddl; p->ppu->oamInHigh = p->ppu->oamaddh & 1; p->ppu->oamSecondWrite = false;
  }
  const int cg_second = adr == 0x22 && p->ppu->cgramSecondWrite;
  const uint8_t cg_at = p->ppu->cgramPointer;
  ppu_write(p->ppu, adr, v);
  if (cg_second && p->cgram_15bit) { p->ppu->cgram[cg_at] &= 0x7fff; p->ppu->cgram[0] &= 0x7fff; }   /* PPU-38: words are 15 bits (bsnes ppu-fast/io.cpp:439-447); the busy write lands in color 0 */
}
/* an HDMA port write: the leaf tells HDMA from CPU writes by its source tag (the old runner's common_rtl.c tags the same way) */
void core_ppu_write_hdma(CorePpu *p, uint8_t adr, uint8_t v, uint64_t t) {
  const uint8_t saved = g_ppu_wlog_src;
  g_ppu_wlog_src = kPpuWlogHdma;
  core_ppu_write(p, adr, v, t);
  g_ppu_wlog_src = saved;
}

/* ---- participant ops ---- */
static void op_reset(QmParticipant *qp) {
  CorePpu *p = (CorePpu *)qp;
  if (!p->ppu) return;
  Ppu *pp = p->ppu;
  /* the memories (cgram, oam, highOam, vram: one block): bsnes clears VRAM / CGRAM / objects only at a power-on (ppu-fast/ppu.cpp:186-190), a reset keeps them */
  const size_t off = offsetof(Ppu, cgram), len = offsetof(Ppu, vram) + sizeof pp->vram - off;
  uint8_t *keep = p->keep_memories ? malloc(len) : NULL;
  if (keep) memcpy(keep, (uint8_t *)pp + off, len);
  ppu_reset(pp);
  if (keep) { memcpy((uint8_t *)pp + off, keep, len); free(keep); PpuSpriteListsInvalidate(pp); }
  pp->inidisp |= p->power_inidisp;
  pp->evenFrame = p->at.v == 0 ? !p->field_power : p->field_power;
  if (p->at.v == 0) start_line0(p);
}
/* the leaf's block, its within-frame ports and counters (the rollback residue: a core save may fall anywhere in a frame), and the beam bookkeeping
 * the clock does not give (the line the frontier is in, the field's V-blank decisions) */
static void op_saveload(QmParticipant *qp, struct SaveLoadInfo *sli) {
  CorePpu *p = (CorePpu *)qp;
  ppu_saveload(p->ppu, sli);
  PpuRollbackResidue res; memset(&res, 0, sizeof res);
  if (!sli->loading) ppu_rb_residue_get(p->ppu, &res);
  sli->func(sli, &res, sizeof res);
  if (sli->loading) ppu_rb_residue_set(p->ppu, &res);
  sli->func(sli, &p->at, sizeof p->at);
  sli->func(sli, &p->ov_line0, sizeof p->ov_line0); sli->func(sli, &p->ov_start, sizeof p->ov_start); sli->func(sli, &p->vdisp_known, sizeof p->vdisp_known);
  sli->func(sli, &p->vdisp, sizeof p->vdisp);
  sli->func(sli, &p->vbl_start, sizeof p->vbl_start); sli->func(sli, &p->prev_vbl_start, sizeof p->prev_vbl_start); sli->func(sli, &p->field_start, sizeof p->field_start);
  sli->func(sli, &p->rendered, sizeof p->rendered);
  if (p->obj_over_vblank) { sli->func(sli, &p->pend_range, sizeof p->pend_range); sli->func(sli, &p->pend_time, sizeof p->pend_time); }
}
static int op_describe(const QmBase *m, char *buf, size_t n) {
  const CorePpu *p = (const CorePpu *)m;
  return snprintf(buf, n, " v=%u field=%u frontier=%llu", p->at.v, p->at.field, (unsigned long long)core_log_frontier(&p->log));
}
static uint64_t op_catch_up(QmParticipant *qp, uint64_t target) { return core_ppu_catch_up((CorePpu *)qp, target); }
static uint8_t op_read(QmParticipant *qp, uint32_t a, uint64_t at) { return core_ppu_read((CorePpu *)qp, (uint8_t)a, at); }
static void op_write(QmParticipant *qp, uint32_t a, uint8_t v, uint64_t at) { core_ppu_write((CorePpu *)qp, (uint8_t)a, v, at); }
/* Reads catch the PPU up; the beam's events are the S-CPU's scheduled events, planned a line ahead by the line hook: with a hook, the next line
 * start is when the PPU must be caught up (the scheduler's compare), else nothing. */
static uint64_t op_next_event(const QmParticipant *qp, uint16_t what, uint64_t now) {
  (void)what; (void)now;
  const CorePpu *p = (const CorePpu *)qp;
  return p->on_line ? p->at.line_start + p->at.line_len : ANNOUNCE_NEVER;
}
const QmParticipantOps core_ppu_ops = { { qm_default_when, qm_default_end, qm_default_place, op_describe },
  op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_ppu_init(CorePpu *p, const ShapeModel *model) {
  memset(p, 0, sizeof *p);
  p->model = model ? model : shape_model_current();
  if (!p->model) return 0;
  p->ref = shape_ref_parse(p->model->name, SHAPE_REF_BSNES);
  unsigned n = 0;
  const HaltShape *hs = scpu_halt_shapes(p->ref, &n);
  p->lines = hs ? halt_shape_find(hs, n, HALT_ROLE_REFRESH) : NULL;
  p->ev = scpu_event_table_model(p->ref);
  const DevEntry *rp = p->ev ? dev_entry(p->ev, SCPU_E_LINE_RENDER) : NULL;
  if (!p->lines || !rp) { core_fail("PPU: the model has no line rows"); return 0; }
  p->render_point = (uint32_t)rp->due;
  p->ppu = ppu_init();
  p->ctx = calloc(1, sizeof *p->ctx);
  if (!p->ppu || !p->ctx) return 0;
  ppu_reset(p->ppu);
  p->ctx->ppu = p->ppu; p->ctx->ppuLatch = true;   /* WRIO's power-on value drives the latch line (the board writes it on $4201) */
  qm_part_init(&p->part, &core_ppu_ops, QM_PART_PPU);
  core_log_init(&p->log, 0);
  p->at = origin(p);
  p->vbl_start = p->prev_vbl_start = UINT64_MAX;
  start_line0(p);   /* power-on is at line 0's start */
  g_ppu_beam_hook = beam_hook;
  return 1;
}
void core_ppu_free(CorePpu *p) {
  if (g_snes == p->ctx) g_snes = NULL;
  if (g_ppu_beam_hook == beam_hook) g_ppu_beam_hook = NULL;
  if (p->ppu) ppu_free(p->ppu);
  free(p->ctx); core_log_free(&p->log); p->ppu = NULL; p->ctx = NULL;
}
#else
typedef int core_ppu_disabled;
#endif
