/* core_compiled.c: see core_compiled.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_compiled.h"
#include "insn_rules_data.h"

/* The address shape65.c's block composition (d_compose) charges every data and stack cycle at: merged mode runs only while the accesses are at
 * that address's bus speed under the timing model (an address, not a time: the speed comes from the model's bus rows). */
#define CE_NOMINAL_DATA_ADDR 0x7e0100u
#define CE_EDGE_CAP 4096u

static const char *const k_exit_names[CE_EXIT_COUNT] = { "none", "interrupt", "interpreter", "no entry", "mode", "code write", "generation", "steps", "fail" };
const char *ce_exit_name(int code) { return code >= 0 && code < CE_EXIT_COUNT ? k_exit_names[code] : "?"; }

/* ---- tracked code (designs/core-capture.md §3.3): ranges in WRAM are tracked by WRAM offset through a per-byte code bitmap (one load and one
 * test per write, G3); a write onto a tracked byte bumps the range's generation; it asks the running module for an exit at the next edge only
 * when it hits the range of the member in progress (G2: a write into another image does not stop the code running here). WRAM writes come
 * from the S-CPU's bus wrapper, or, once the board notifies them (ce_track_wram_externally: DMA, HDMA, the $2180 port, state load, G1),
 * from the board only. Ranges outside WRAM (tests: a writable synthetic "ROM") are scanned by the wrapper. ---- */
static int wram_off(uint32_t a) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (bank == 0x7e || bank == 0x7f) return (int)(a & 0x1ffffu);
  if ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && adr < 0x2000) return adr;
  return -1;
}
static int in_range(const CeCtx *x, uint32_t r, uint32_t pc24) {
  const CeRange *g = &x->mod->range[r];
  if (x->woff[r] >= 0) { const int w = wram_off(pc24); return w >= 0 && (uint32_t)w - (uint32_t)x->woff[r] < g->length; }
  return ((pc24 - g->base) & 0xffffffu) < g->length;
}
static void hit(CeCtx *x, uint32_t r) {
  x->gen[r]++;
  if (x->running && in_range(x, r, x->pc24)) { x->exit_req = 1; x->limit = 0; }
}
const uint8_t *ce_wram_code_bits(const CeCtx *x) { return x->code_bits; }
void ce_wram_written(CeCtx *x, uint32_t off) {
  for (uint32_t r = 0; r < x->mod->nrange; r++) {
    if (x->woff[r] < 0) continue;
    const CeRange *g = &x->mod->range[r];
    if (off == 0xffffffffu) { hit(x, r); continue; }
    const uint32_t i = off - (uint32_t)x->woff[r];
    if (i < g->length && !(g->live && g->live[i])) hit(x, r);
  }
}
static uint8_t trk_read(void *ctx, uint32_t a) { CeCtx *x = ctx; return x->inner.read(x->inner.ctx, a); }
static bool trk_peek(void *ctx, uint32_t a, uint8_t *o) { CeCtx *x = ctx; return x->inner.peek(x->inner.ctx, a, o); }
static void trk_write(void *ctx, uint32_t a, uint8_t v) {
  CeCtx *x = ctx;
  x->inner.write(x->inner.ctx, a, v);
  const int w = wram_off(a & 0xffffffu);
  if (w >= 0) { if (!x->wram_ext && (x->code_bits[w >> 3] >> (w & 7) & 1)) ce_wram_written(x, (uint32_t)w); return; }
  for (uint32_t r = 0; r < x->mod->nrange && x->nrom_ranges; r++) {
    const CeRange *g = &x->mod->range[r];
    if (x->woff[r] < 0 && a - g->base < g->length && !(g->live && g->live[a - g->base])) hit(x, r);
  }
}
void ce_track_wram_externally(CeCtx *x) {
  x->wram_ext = 1;
  if (!x->nrom_ranges && x->c && x->c->bus.ctx == x) x->c->bus = x->inner;   /* nothing left for the wrapper: the board's bus as it was */
}

static int range_ok(CeCtx *x, int r) {
  if (r < 0) return 1;
  if (x->gen[r] == x->gen_ok[r]) return 1;
  const CeRange *g = &x->mod->range[r];
  for (uint32_t i = 0; i < g->length; i++) {
    uint8_t b;
    if (g->live && g->live[i]) continue;
    if (!x->inner.peek(x->inner.ctx, (g->base + i) & 0xffffffu, &b) || b != g->bytes[i]) return 0;
  }
  x->gen_ok[r] = x->gen[r];
  return 1;
}

static void limit_refresh(CeCtx *x) {
  const Interp816 *c = x->cpu;
  x->limit = (c->irqWanted || c->nmiWanted || x->exit_req || x->stop) ? 0 : x->s->next;
}

/* the module's pairs, for the refusal line: "(b, t) ..." (the first few) */
static void pairs_text(const CeModule *mod, char *buf, size_t n) {
  size_t w = 0; buf[0] = 0;
  for (uint32_t i = 0; i < mod->npair && w + 1 < n; i++) {
    const int k = snprintf(buf + w, n - w, "%s(%s, %s)", i ? " " : "", mod->pair[i].behavior, mod->pair[i].timing);
    if (k < 0) break;
    w += (size_t)k;
  }
  if (!mod->npair) snprintf(buf, n, "no pair");
}
int ce_module_match(const CeModule *mod, const CoreScpu *c, char *why, size_t n) {
  const char *bn = shape65_behavior(c->table)->name, *tn = shape65_timing(c->table)->name;
  const uint64_t h = shape65_hash(c->table);
  const char *name = mod->name ? mod->name : "?";
  char have[400];
  const CePair *p = NULL;
  for (uint32_t i = 0; i < mod->npair && !p; i++) if (!strcmp(mod->pair[i].behavior, bn) && !strcmp(mod->pair[i].timing, tn)) p = &mod->pair[i];
  if (!p) {
    pairs_text(mod, have, sizeof have);
    snprintf(why, n, "compiled: bind refused for module %s: built for %s; the run is (%s, %s) table %016llx: running interpreted", name, have, bn, tn, (unsigned long long)h);
    return -1;
  }
  if (p->hash != h) {
    snprintf(why, n, "compiled: bind refused for module %s: its (%s, %s) table hash %016llx, the run's (%s, %s) table hash %016llx (the tables changed since the build): "
             "running interpreted", name, p->behavior, p->timing, (unsigned long long)p->hash, bn, tn, (unsigned long long)h);
    return -1;
  }
  int bm = -1;
  for (uint32_t i = 0; i < mod->nmodel && bm < 0; i++) if (!strcmp(mod->model[i], bn)) bm = (int)i;
  const char *ops = c->cpu && c->cpu->ops ? c->cpu->ops->name : "bsnes";
  if (bm < 0 || strcmp(mod->variant[bm], ops)) {
    snprintf(why, n, "compiled: bind refused for module %s: its behavior model %s %s; the run is (%s, %s) on the %s interpreter variant: running interpreted", name, bn,
             bm < 0 ? "has no code" : "runs another interpreter variant", bn, tn, ops);
    return -1;
  }
  {
    const InsnRules *rr = c->cpu ? interp816_rules(c->cpu) : &insn_rules_bsnes;
    if (!mod->rules || mod->rules[bm] != ir_hash(rr)) {
      snprintf(why, n, "compiled: bind refused for module %s: its instruction-behavior rows for %s (hash %016llx) are not the run's (%016llx) (the rows changed since the build): running interpreted",
               name, bn, (unsigned long long)(mod->rules ? mod->rules[bm] : 0), (unsigned long long)ir_hash(rr));
      return -1;
    }
  }
  if (mod->pin >= 0 && mod->pin != bm) {   /* a pinned build holds one model's bodies */
    snprintf(why, n, "compiled: bind refused for module %s: pinned to behavior model %s (pairs (%s, *)); the run is (%s, %s): running interpreted", name,
             (uint32_t)mod->pin < mod->nmodel ? mod->model[mod->pin] : "?", (uint32_t)mod->pin < mod->nmodel ? mod->model[mod->pin] : "?", bn, tn);
    return -1;
  }
  return bm;
}

int ce_bind(CeCtx *x, const CeModule *mod, CoreSched *s, CoreMember *m, CoreScpu *c) {
  memset(x, 0, sizeof *x);
  if (!mod || mod->abi != CE_ABI) return 0;
  char why[600];
  const int bm = ce_module_match(mod, c, why, sizeof why);
  if (bm < 0) { core_fail(why); return 0; }   /* the bind of a mismatched module is an error; the runner checks first and runs interpreted */
  x->mod = mod; x->s = s; x->mem = m; x->c = c; x->cpu = c->cpu;
  x->publish_blocks = 1;   /* blocks entered at their head publish merged (tier test: equal span by span on every pair) */
  core_bridge_init(&x->br, s, m, c);
  x->bm = bm;
  x->gen = calloc(mod->nrange + 1, sizeof *x->gen); x->gen_ok = calloc(mod->nrange + 1, sizeof *x->gen_ok);
  x->woff = calloc(mod->nrange + 1, sizeof *x->woff); x->code_bits = calloc(0x20000 / 8, 1);
  x->mrec = calloc(CE_MAX_BLOCK_MEMBERS, sizeof *x->mrec); x->mdef_member = calloc(CE_MAX_BLOCK_MEMBERS, sizeof *x->mdef_member);
  x->edge = calloc(CE_EDGE_CAP, sizeof *x->edge); x->edge_cap = CE_EDGE_CAP;
  const uint32_t nb = mod->table ? mod->table->block_count : 0;
  x->bound = calloc(2 * (size_t)nb + 1, sizeof *x->bound);
  if (!x->gen || !x->gen_ok || !x->woff || !x->code_bits || !x->mrec || !x->mdef_member || !x->edge || !x->bound) { ce_unbind(x); return 0; }
  for (uint32_t r = 0; r < mod->nrange; r++) {
    x->gen_ok[r] = ~0u;   /* not verified yet */
    const CeRange *g = &mod->range[r];
    const int w = wram_off(g->base);
    /* a range wholly inside one WRAM window (bank $7E/$7F, or the low 8 KiB at a system bank) is tracked by WRAM offset */
    x->woff[r] = w >= 0 && wram_off((g->base + (g->length ? g->length - 1 : 0)) & 0xffffffu) == w + (int)(g->length ? g->length - 1 : 0) ? w : -1;
    if (x->woff[r] < 0) { x->nrom_ranges++; continue; }
    for (uint32_t i = 0; i < g->length; i++) if (!(g->live && g->live[i])) { const uint32_t o = (uint32_t)w + i; x->code_bits[o >> 3] |= (uint8_t)(1u << (o & 7)); }
  }
  /* block bounds: the composition at every member's full runtime extras (the most cycles it can take), per MEMSEL; 0 when it cannot be composed */
  const QmShapeTable *t = qm_shape_of(&c->part, QM_SHAPE_INSN);
  for (uint32_t b = 0; b < nb; b++) {
    const QmBlockDef *d = &mod->table->block[b];
    if (d->member_count > CE_MAX_BLOCK_MEMBERS) continue;
    for (unsigned i = 0; i < d->member_count; i++) x->mdef_member[i] = (QmBlockMember){ d->member[i].shape_id | (d->member[i].rt_extras << 16), d->member[i].pc, 0 };
    QmBlockDef full = *d; full.member = x->mdef_member;
    for (int f = 0; f < 2; f++) {
      uint64_t len = 0;
      if (qm_block_compose_edges(t, &full, f, x->edge, x->edge_cap, &len, NULL) != QM_COMPOSE_FAIL) x->bound[2 * b + f] = len;
    }
  }
  x->inner = c->bus;
  c->bus = (CoreBus){ x, trk_read, trk_write, trk_peek };
  x->limit = 0;
  return 1;
}

void ce_unbind(CeCtx *x) {
  if (x->c && x->inner.read) x->c->bus = x->inner;
  free(x->gen); free(x->gen_ok); free(x->woff); free(x->code_bits); free(x->mrec); free(x->mdef_member); free(x->edge); free(x->bound);
  core_block_record_free(&x->brec);
  x->gen = x->gen_ok = NULL; x->woff = NULL; x->code_bits = NULL; x->mrec = NULL; x->mdef_member = NULL; x->edge = NULL; x->bound = NULL; x->inner.read = NULL;
}

int ce_lookup(const CeCtx *x, uint32_t pc24, int e, int m, int xf) {
  const uint32_t k = CE_ENTRY_KEY(pc24 & 0xffffffu, e, m, xf);
  uint32_t lo = 0, hi = x->mod->nentry;
  while (lo < hi) {
    const uint32_t mid = (lo + hi) / 2;
    if (x->mod->entry[mid].key < k) lo = mid + 1; else hi = mid;
  }
  return lo < x->mod->nentry && x->mod->entry[lo].key == k ? (int)x->mod->entry[lo].label : -1;
}
static uint32_t pc_of(const Interp816 *c) { return ((uint32_t)c->k << 16) | c->pc; }
static int lookup_here(const CeCtx *x) { const Interp816 *c = x->cpu; return ce_lookup(x, pc_of(c), c->e, c->mf, c->xf); }

int ce_can_enter(CeCtx *x) {
  const int l = lookup_here(x);
  return l >= 0 && range_ok(x, x->mod->label[l].range);
}

int ce_enter(CeCtx *x) {
  const int l = lookup_here(x);
  if (l < 0) { x->st.exits[CE_EXIT_NO_ENTRY]++; return CE_EXIT_NO_ENTRY; }
  if (!range_ok(x, x->mod->label[l].range)) { x->st.exits[CE_EXIT_GENERATION]++; return CE_EXIT_GENERATION; }
  x->limit = 0;   /* the first member's compare fires: its start is an instruction start like any other (service, interrupts) */
  x->exit_req = 0;   /* a request left by an exit through another path: its write was before this entry's range check */
  x->running = 1;
  const int r = x->mod->run(x, (uint32_t)l);
  x->running = 0;
  return r;
}

/* ---- publication ---- */
static void publish_rec_insn(CeCtx *x, const CeMemberRec *r) {
  CoreScpu *c = x->c;
  core_bridge_set_irq_mask(&x->br, r->i_start);
  const uint64_t end = core_bridge_publish_insn_cycles(&x->br, r->key, r->extras, r->type, r->addr, r->fast, r->n);
  c->cycles += r->n;
  if (!end) { x->stop = 1; x->exit_req = 0; x->fails_at_entry++; return; }
  if (c->variant) c->bus.read(c->bus.ctx, c->unit.cyc[c->unit.ncyc - 1].addr);   /* the idleIRQ variant's read of PC, as core_scpu_step makes it */
  x->st.insns++;
}

/* ---- the current-block record (spec 6.15): on a board whose other device reads the S-CPU's cycles, a merged block is published through it, one
 * entry per cycle with its recorded address and access kind (core_block_record_piece), so the reader's interaction rule sees the block's real
 * accesses; the entries are copies in the log, so the record is free again once the block is published. ---- */
static void rec_block_piece(QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  CeCtx *x = (CeCtx *)((char *)u - offsetof(CeCtx, blk.unit));
  core_block_record_piece(&x->brec, u, sink, from, to, at);
}
static QmUnitOps s_rec_block_ops;
static const QmUnitOps *rec_block_ops(void) {
  if (!s_rec_block_ops.piece) { s_rec_block_ops = qm_block_default_ops; s_rec_block_ops.piece = rec_block_piece; }
  return &s_rec_block_ops;
}
/* the record of members [0, count): their recorded cycles at the cost model's lengths (as each would be published alone) */
static int record_members(CeCtx *x, unsigned count) {
  CoreScpu *c = x->c;
  if (!x->brec.cyc && !core_block_record_init(&x->brec, CE_MAX_BLOCK_MEMBERS, CE_MAX_BLOCK_MEMBERS * CORE_SCPU_MAX_CYCLES)) return 0;
  core_block_record_reset(&x->brec);
  for (unsigned i = 0; i < count; i++) {
    const CeMemberRec *r = &x->mrec[i];
    uint8_t len[CORE_SCPU_MAX_CYCLES];
    for (unsigned k = 0; k < r->n; k++) len[k] = core_scpu_cycle_len(c, r->key, r->extras, r->type[k], r->addr[k], r->fast[k]);
    if (!core_block_record_add(&x->brec, r->type, r->addr, r->fast, len, r->n)) return 0;
  }
  return 1;
}

/* The members finished in merged mode, published as one block by its QmBlockDef (resolved extras static in the keys), or one by one when the
 * bridge refuses the block. */
static void publish_merged(CeCtx *x, unsigned count) {
  if (!count) return;
  CoreScpu *c = x->c;
  const QmBlockDef *d = &x->mod->table->block[x->mblock];
  unsigned ncyc = 0;
  for (unsigned i = 0; i < count; i++) { x->mdef_member[i] = (QmBlockMember){ x->mrec[i].key | ((uint32_t)x->mrec[i].extras << 16), x->mrec[i].pc24, 0 }; ncyc += x->mrec[i].n; }
  x->mdef = (QmBlockDef){ d->source, d->validate, d->validate_arg, x->mdef_member, (uint16_t)count };
  core_bridge_set_irq_mask(&x->br, x->mrec[0].i_start);
  core_bridge_set_memsel(&x->br, x->memsel_start);
  const int recorded = c->cycles_read && record_members(x, count);
  if (c->cycles_read && !recorded) { x->st.refused++; for (unsigned i = 0; i < count; i++) publish_rec_insn(x, &x->mrec[i]); return; }
  if (recorded ? core_bridge_publish_block_ops(&x->br, &x->blk, rec_block_ops(), &x->mdef, x->edge, x->edge_cap)
               : core_bridge_publish_block(&x->br, &x->blk, &x->mdef, x->edge, x->edge_cap)) {
    if (recorded) {
      x->brec.edge = x->blk.edge; x->brec.nedge = x->blk.edge_count;
      if (core_block_record_length(&x->brec) != x->blk.unit.base.length) { core_fail("compiled: a block's recorded cycles do not add up to its composition"); x->stop = 1; }
    }
    /* the bridge cuts a block at an interrupt due inside it; the members after the cut have run here already, so a cut is never right. Merged
     * mode is entered only when nothing is due within the block's bound and no line is up (ce_block_try), so this does not happen. */
    if (x->blk.def->member_count != count) { core_fail("compiled: a merged block was cut at an interrupt after all its members ran"); x->stop = 1; x->fails_at_entry++; }
    c->cycles += ncyc; x->st.blocks++; x->st.block_members += count;
    return;
  }
  x->st.refused++;
  for (unsigned i = 0; i < count; i++) publish_rec_insn(x, &x->mrec[i]);
}
static void flush_merged(CeCtx *x) {
  if (!x->merged) return;
  publish_merged(x, x->mcount);
  x->merged = 0;
}

void ce_block_try(CeCtx *x, uint32_t block) {
  if (!x->publish_blocks || x->merged) return;
  CoreScpu *c = x->c;
  const uint64_t bound = x->bound[2 * block + (c->fast != 0)];
  const Interp816 *cpu = x->cpu;
  if (!bound || cpu->irqWanted || cpu->nmiWanted || x->exit_req || x->stop || core_bridge_due(&x->br, bound)) return;
  x->merged = 1; x->mblock = block; x->mcount = 0; x->mleft = x->mtotal = x->mod->block[block].members; x->memsel_start = c->fast != 0;
  x->mhead = core_log_clock(&c->log); x->mresume = 0;
  x->nominal = shape_bus_clocks(c->model, CE_NOMINAL_DATA_ADDR, c->fast);
  c->stepping = 0;
}

/* A data access in merged mode at another speed than the composition charges: the members finished so far are published, and the member in
 * progress becomes an instruction step from here (its accesses so far are in the S-CPU's record; its step starts at the clock now). */
void ce_demote(CeCtx *x) {
  CoreScpu *c = x->c;
  publish_merged(x, x->mcount);
  x->merged = 0;
  core_scpu_step_begin(c, x->s, x->key, x->extras);
  x->st.demoted++;
  if (c->cycles_read) {   /* a cut (spec 6.15): the member in progress is a step from here; merged mode resumes after it (ce_end_slow) */
    x->mresume = 1;
    x->brec.cut_member = x->mtotal - x->mleft; x->brec.cut_cycle = c->rec.n; x->brec.resume_member = x->brec.cut_member;
    x->brec.cut_member_start = x->brec.cut_published = core_log_frontier(&c->log) - x->mhead;
    x->brec.cuts++;
  }
  limit_refresh(x);
}
/* after a cut's access: how far the prefix was published (the member's last edge at or before the access, or its start: the edge map's position
 * the block resumes from) */
static void note_cut(CeCtx *x) {
  if (!x->mresume || x->brec.cut_cycle + 1 != x->c->rec.n) return;
  x->brec.cut_published = core_log_frontier(&x->c->log) - x->mhead;
  if (x->brec.cut_published > x->brec.cut_member_start) x->brec.cuts_inside++;
}
/* merged mode again after the member a cut made a step (its unit is published): the block's next member on, when nothing is due within the
 * block's bound from here and no line is up (ce_block_try's conditions) */
static void resume_merged(CeCtx *x) {
  CoreScpu *c = x->c;
  x->mresume = 0;
  if (--x->mleft == 0) return;
  const uint64_t bound = x->bound[2 * x->mblock + (c->fast != 0)];
  const Interp816 *cpu = x->cpu;
  if (!bound || cpu->irqWanted || cpu->nmiWanted || x->exit_req || x->stop || core_bridge_due(&x->br, bound)) return;
  x->merged = 1; x->mcount = 0; x->memsel_start = c->fast != 0;
  x->nominal = shape_bus_clocks(c->model, CE_NOMINAL_DATA_ADDR, c->fast);
  c->stepping = 0;
  x->brec.resumes++;
}
/* merged mode ends before an access at another speed than the composition charges, or one another device's rules need the step's clock for
 * (CoreScpu.access_cut: a cut, spec 6.15) */
static int ends_merged(const CeCtx *x, uint32_t a) {
  const CoreScpu *c = x->c;
  return shape_bus_clocks(c->model, a, c->fast) != x->nominal || (c->access_cut && c->access_cut(c->access_cut_ctx, a));
}
uint8_t ce_rd_slow(CeCtx *x, uint32_t a) {
  CoreScpu *c = x->c;
  if (x->merged && ends_merged(x, a)) ce_demote(x);
  ce_rec(x, CORE_ACC_READ, a);
  core_scpu_before_access(c);   /* merged: stepping is off (nothing is due within the block's bound); demoted: the member's step */
  const uint8_t v = c->bus.read(c->bus.ctx, a);
  note_cut(x);
  return v;
}
void ce_wr_slow(CeCtx *x, uint32_t a, uint8_t v) {
  CoreScpu *c = x->c;
  if (x->merged && ends_merged(x, a)) ce_demote(x);
  ce_rec(x, CORE_ACC_WRITE, a);
  core_scpu_before_access(c);
  c->bus.write(c->bus.ctx, a, v);
  note_cut(x);
}

void ce_effects_slow(CeCtx *x) { core_scpu_effects_slow(x->c); }

void ce_end_slow(CeCtx *x) {
  CoreScpu *c = x->c;
  CeMemberRec r;
  CeMemberRec *rp = x->merged ? &x->mrec[x->mcount] : &r;
  rp->key = x->key; rp->pc24 = x->pc24; rp->extras = x->extras; rp->i_start = x->i_start;
  rp->n = (uint8_t)(c->rec.n < CORE_SCPU_MAX_CYCLES ? c->rec.n : CORE_SCPU_MAX_CYCLES);
  for (unsigned i = 0; i < rp->n; i++) { rp->type[i] = c->rec.cyc[i].type; rp->addr[i] = c->rec.cyc[i].addr; rp->fast[i] = c->rec.cyc[i].fast; }
  if (x->merged) {
    x->mcount++;
    if (--x->mleft == 0) { publish_merged(x, x->mcount); x->merged = 0; }
  } else {
    c->stepping = 0;
    publish_rec_insn(x, rp);
    if (x->mresume) resume_merged(x);
  }
  if (x->hook) x->hook(x->hook_ctx, CE_HOOK_END, x->pc24);   /* the begin hook is compiled into modules built with CE_EDGE_HOOK */
  limit_refresh(x);
}

/* ---- edges and exits ---- */
int ce_exit(CeCtx *x, int code, uint32_t pc24) {
  flush_merged(x);
  x->cpu->k = (uint8_t)(pc24 >> 16); x->cpu->pc = (uint16_t)pc24;
  x->st.exits[code < CE_EXIT_COUNT ? code : 0]++;
  return code;
}

/* What core_scpu_step does at an instruction start before it runs one: the scheduler's service when its value has come, then an interrupt
 * to take (handed back: the interpreter makes the entry unit) or interp816_runPending's clearing of the IRQ sample when a request is up. */
int ce_edge_slow(CeCtx *x, uint32_t pc24) {
  flush_merged(x);
  Interp816 *c = x->cpu;
  c->k = (uint8_t)(pc24 >> 16); c->pc = (uint16_t)pc24;
  if (x->fails_at_entry) return ce_exit(x, CE_EXIT_FAIL, pc24);
  if (x->stop) return ce_exit(x, CE_EXIT_STEPS, pc24);
  if (x->exit_req) { x->exit_req = 0; return ce_exit(x, CE_EXIT_CODE_WRITE, pc24); }
  if (c->waiting || c->stopped) {   /* WAI / STP: the wait steps are core_scpu_step's own (core_scpu_wait_step), taken here until the CPU wakes; the run's hook closes a field that ends in one */
    uint64_t wend;
    while ((c->waiting || c->stopped) && core_scpu_wait_step(x->s, x->mem, x->c, &wend)) {
      if (!x->hook) return ce_exit(x, CE_EXIT_STEPS, pc24);   /* no run to count fields: hand back after the one step */
      x->hook(x->hook_ctx, CE_HOOK_WAIT, pc24);
      if (x->stop) return ce_exit(x, CE_EXIT_STEPS, pc24);
    }
  }
  if (core_log_clock(&x->c->log) >= x->s->next) core_sched_service(x->s);
  if (c->nmiWanted || c->irqWanted || c->waiting || c->stopped) {
    if (c->nmiWanted) return ce_exit(x, CE_EXIT_INTERRUPT, pc24);
    const bool open = interp816_irqOpen(c);
    if (open && c->irqWanted) return ce_exit(x, CE_EXIT_INTERRUPT, pc24);
    c->irqSample = 0;
  }
  limit_refresh(x);
  return 0;
}

int ce_dyn(CeCtx *x) {
  const Interp816 *c = x->cpu;
  const uint32_t pc24 = pc_of(c);
  const int l = ce_lookup(x, pc24, c->e, c->mf, c->xf);
  if (l < 0) return -ce_exit(x, CE_EXIT_NO_ENTRY, pc24);
  if (!range_ok(x, x->mod->label[l].range)) return -ce_exit(x, CE_EXIT_GENERATION, pc24);
  return l;
}
#else
typedef int core_compiled_disabled;
#endif
