/* core_run.c: see core_run.h. Compiled only with SNESRECOMP_NEW_CORE. */
#define _POSIX_C_SOURCE 200809L
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#if defined(__unix__) || defined(__APPLE__)
#include <dlfcn.h>
#define CORE_RUN_DLOPEN 1
#endif
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "core_run.h"
#include "core_capture.h"
#include "core_board.h"
#include "core_ppu.h"
#include "core_apu.h"
#include "core_sa1.h"
#include "core_gsu.h"
#include "core_cx4.h"
#include "core_dsp1.h"
#include "core_sdd1.h"
#include "core_msu1.h"
#include "core_sched.h"
#include "core_save.h"
#include "core_reftrace.h"
#include "snes/snes.h"
#include "snes/em_frame.h"
#include "snes/dev_spec.h"   /* the stub declarations of a device an execution model lacks */
#include "snes/cart.h"
#include "snes/sa1.h"
#include "snes/joypad.h"

/* ---- the run's core_fail: the first message is kept, the run stops at the next instruction edge ---- */
static char s_fail[200];
static int s_failed;
static void on_fail(const char *m) { if (!s_failed) snprintf(s_fail, sizeof s_fail, "%s", m); s_failed = 1; }

#define FNV0 0xcbf29ce484222325ull
static uint64_t fnv(uint64_t h, const void *p, size_t n) { const uint8_t *b = p; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

/* the S-CPU log since the last call: hashed, the head kept, written to `dump` when not NULL, then trimmed (the run keeps memory bounded) */
static void drain(CoreCursor *cur, CoreLog *log, CoreRunResult *r, unsigned want_head, FILE *dump) {
  QmEntry e;
  while (core_cursor_next(cur, &e)) {
    if (r->nhead < want_head) {   /* field by field: the padding of a copied entry is whatever the producer's stack held (the head is compared with memcmp) */
      QmEntry *h = &r->head[r->nhead++]; memset(h, 0, sizeof *h);
      h->start = e.start; h->length = e.length; h->unit_offset = e.unit_offset; h->pos = e.pos; h->arg = e.arg; h->kind = e.kind; h->producer = e.producer; h->reserved = e.reserved;
    }
    if (dump) fprintf(dump, "E %llu %llu %02x %06x %u\n", (unsigned long long)e.start, (unsigned long long)e.length, (unsigned)e.kind, (unsigned)e.arg, (unsigned)e.reserved);
    const uint64_t f[5] = { e.start, e.length, e.kind, e.arg, e.reserved };
    r->log_hash = fnv(r->log_hash, f, sizeof f);
    r->log_entries++;
  }
  core_log_trim(log);
}
static void drop_all(CoreCursor *cur, CoreLog *log) { QmEntry e; while (core_cursor_next(cur, &e)) {} core_log_trim(log); }

/* what the run loop and the compiled tier's member-end hook share: the beam's line at the last step end (a field ends when it goes down) */
typedef struct RunCtx {
  const CoreRunOpts *o; CoreRunResult *r; CoreBoard *b; CoreScpu *c; CorePpu *p; CoreApu *a; CeCtx *x; CoreSched *s;
  CoreCursor *cc, *pc, *ac; unsigned want_head;
  CoreSa1 *w; CoreCursor *wc;   /* the SA-1 board's participant and its log's cursor (NULL: a plain board) */
  uint32_t prev_v; int wrapped; FILE *dump;   /* dump: the field being dumped, else NULL */
  CoreRefTrace *rt;   /* the reference trace (core_reftrace.h), NULL off */
  CoreGsu *g; CoreCursor *gc;   /* the Super FX board's participant and its log's cursor (NULL: not that board) */
  CoreCx4 *x4; CoreCursor *x4c;   /* the Cx4 board's participant and its log's cursor (NULL: not that board) */
  CoreDsp1 *dp; CoreCursor *dpc;   /* the DSP-1 board's participant and its log's cursor (NULL: not that board) */
  CoreMsu1 *mu; CoreCursor *muc;   /* the MSU-1's participant and its log's cursor (NULL: no chip) */
} RunCtx;

static FILE *dump_of(const RunCtx *k) { return k->o->dump && k->o->dump_field == k->r->frames + 1 ? k->o->dump : NULL; }
/* after every step (either tier): 1 when the beam entered the next field */
static int step_end(RunCtx *k) {
  CoreBeam bm; core_ppu_beam_at(k->p, core_log_clock(&k->c->log), &bm);
  const int wrap = bm.v < k->prev_v;
  k->prev_v = bm.v;
  return wrap;
}
/* the reference trace's field digest at the field end (core_reftrace.h) */
static void ref_field(RunCtx *k, uint64_t now) {
  CoreBeam bm; core_ppu_beam_at(k->p, now, &bm);
  const Ppu *pp = k->p->ppu; const Cart *cart = k->b->cart;
  const int sa1 = cart && cart_has_sa1(cart);
  CoreRefMem m = { k->b->wram, sizeof k->b->wram, (const uint8_t *)pp->vram, sizeof pp->vram, (const uint8_t *)pp->cgram, sizeof pp->cgram,
                   (const uint8_t *)pp->oam, sizeof pp->oam, pp->highOam, sizeof pp->highOam, cart && cart->type != CART_SUPERFX && cart->type != CART_CX4 ? cart->ram : NULL, cart && cart->type != CART_SUPERFX && cart->type != CART_CX4 ? cart->ramSize : 0,   /* the bsnes reference's digest has no Super FX RAM (its cartridge.ram is empty there) and no Cx4 save RAM (HitachiDSP::ram is not cartridge.ram) */
                   sa1 ? sa1_cpu_memory_ptr(cart->sa1, 0, 0x3000) : NULL, sa1 ? 0x800 : 0 };
  core_reftrace_field(k->rt, &m, bm.v, (unsigned)(now - bm.line_start));
}
/* a field ended: the PPU and the APU are brought along to the S-CPU's clock (not observable: a catch-up never passes the frontier; the PPU has
 * then entered the field's V-blank line, so host video has the field's picture before core_run_field returns; bsnes syncs the APU every line,
 * here it bounds the leaf's port queue), the logs drained */
static void field_end(RunCtx *k) {
  CoreRunResult *r = k->r;
  r->frames++;
  const uint64_t now = core_log_clock(&k->c->log);
  core_ppu_catch_up(k->p, now);
  CoreLinkAck ack; core_link_catch_up(&k->a->link, &k->a->part, now, &ack);
  if (k->w) { core_sa1_bring(k->w, now); drop_all(k->wc, &k->w->log); }
  if (k->g) { core_gsu_bring(k->g, now); drop_all(k->gc, &k->g->log); }
  if (k->x4) { core_cx4_bring(k->x4, now); drop_all(k->x4c, &k->x4->log); }
  if (k->dp) { core_dsp1_bring(k->dp, now); drop_all(k->dpc, &k->dp->log); }
  if (k->mu) { core_msu1_bring(k->mu, now); drop_all(k->muc, &k->mu->log); }   /* the S-CPU's log fed and released every field */
  drain(k->cc, &k->c->log, r, k->want_head, NULL); drop_all(k->pc, &k->p->log); drop_all(k->ac, &k->a->log);
  if (k->rt) ref_field(k, now);
  if (k->o->trace) fprintf(k->o->trace, "field %u entries %llu log %016llx wram %016llx\n", r->frames, (unsigned long long)r->log_entries,
                           (unsigned long long)r->log_hash, (unsigned long long)fnv(FNV0, k->b->wram, sizeof k->b->wram));
}
/* the compiled tier's member end (CeCtx.hook): counted; a field end or a core_fail stops the module at the next edge */
static void on_member(void *ctx, int phase, uint32_t pc24) {
  RunCtx *k = ctx;
  if (phase == CE_HOOK_WAIT) {   /* one wait step done inside the module: the beam may have wrapped (the run loop closes the field after the exit) */
    k->r->compiled_steps++;   /* a wait step taken in the module is counted under the tier it runs under: compiled (the run loop's interpreter step counts its own as interpreted) */
    if (step_end(k)) k->wrapped = 1;
    if (k->wrapped || s_failed) k->x->stop = 1;
    return;
  }
  if (phase != CE_HOOK_END) return;
  k->r->compiled_steps++;
  if (k->rt) core_reftrace_edge(k->rt, k->c->cpu);   /* probe: X at the compiled member end */
  if (k->dump && !k->x->merged) { fprintf(k->dump, "S c %06x\n", (unsigned)pc24); drain(k->cc, &k->c->log, k->r, k->want_head, k->dump); }
  if (step_end(k)) k->wrapped = 1;
  if (k->wrapped || s_failed) k->x->stop = 1;   /* ce_end_slow refreshes the limit after the hook: the next edge exits */
}

static void on_wram_write(void *ctx, uint32_t off, unsigned kind, uint32_t src) { (void)kind; (void)src; ce_wram_written(ctx, off); }

/* The run loop: compiled where the module has an entry, the interpreter's step elsewhere. Instantiated twice (always inlined): with the capture,
 * and without it (cap = NULL: every capture line is compiled out, the plain loop as it was; Rule 6). */
static inline __attribute__((always_inline)) void run_loop(RunCtx *kp, CoreCapture *cap, unsigned target, int *last_exit_p) {
  RunCtx *k = kp;   /* the member-end hook writes through the same context (wrapped) */
  CoreRunResult *r = k->r; CoreScpu *c = k->c; CoreSched *s = k->s;
  int last_exit = *last_exit_p;   /* the session's: a field that ends at a compiled member hands its exit to the next field's first step */
  while (r->frames < target && !s_failed) {
    k->dump = dump_of(k);
    if (k->x && ce_can_enter(k->x)) {
      k->wrapped = 0; k->x->stop = 0;
      const uint64_t before = r->compiled_steps;
      const int code = ce_enter(k->x);
      r->exits[code >= 0 && code < CE_EXIT_COUNT ? code : 0]++;
      if (cap && r->compiled_steps != before) core_capture_compiled(cap);
      last_exit = code;
      if (code == CE_EXIT_FAIL && !s_failed) on_fail("compiled: a publication failed");
      if (k->wrapped) { field_end(k); continue; }   /* the field ended at a compiled member: the module stopped at the next edge */
      if (code == CE_EXIT_STEPS || code == CE_EXIT_FAIL) continue;
      /* G7: after a hand-back that is not an interrupt or an interpreter reason (no entry, mode, generation, code write) the state may have
       * an entry of its own: look again before the interpreter steps (both tiers stop and start at instruction edges). Only after progress. */
      if (code != CE_EXIT_INTERRUPT && code != CE_EXIT_INTERP && r->compiled_steps != before) continue;
    }
    /* the interpreter's step: no compiled entry here, or a hand-back (an interrupt entry, an interpreter reason, a mode or entry miss) */
    const uint32_t pc24 = ((uint32_t)c->cpu->k << 16) | c->cpu->pc;
    if (cap) core_capture_before(cap, last_exit, r->frames + 1);
    core_scpu_step(s, &s->member[0], c);
    if (cap) core_capture_after(cap);
    last_exit = 0;
    r->interp_steps++;
    if (k->dump) { fprintf(k->dump, "S i %06x\n", (unsigned)pc24); drain(k->cc, &c->log, r, k->want_head, k->dump); }
    if (step_end(k)) field_end(k);
  }
  *last_exit_p = last_exit;
}

/* the old loader's header choice on a scratch context: map, ROM image (copier header removed, as loaded), SRAM size */
static int load_cart(const uint8_t *rom, size_t len, CoreRunResult *r, uint8_t **img, uint32_t *img_size) {
  uint8_t *ram = calloc(0x20000, 1);
  Snes *s = ram ? snes_init(ram) : NULL;
  int ok = 0;
  if (!s) snprintf(r->fail, sizeof r->fail, "out of memory");
  else if (len > 0x7fffffff || !snes_loadRom(s, rom, (int)len)) snprintf(r->fail, sizeof r->fail, "the loader refused the ROM");
  else {
    const int t = s->cart->type;
    if (t != CART_LOROM && t != CART_HIROM && t != CART_EXHIROM && t != CART_EXLOROM && t != CART_SA1 && t != CART_SUPERFX && t != CART_CX4 && t != CART_DSP1 && t != CART_DSP1_HIROM && t != CART_SDD1) snprintf(r->fail, sizeof r->fail, "not a plain, SA-1, Super FX, Cx4, DSP-1 or S-DD1 board (cartridge type %d)", t);
    else if (!(*img = malloc(s->cart->romSize))) snprintf(r->fail, sizeof r->fail, "out of memory");
    else { memcpy(*img, s->cart->rom, s->cart->romSize); *img_size = s->cart->romSize; r->cart_type = t; r->ram_size = s->cart->ramSize; ok = 1; }
  }
  if (s) snes_free(s);
  free(ram);
  return ok;
}

int core_run_rom(const uint8_t *rom, size_t len, const CoreRunOpts *o, CoreRunResult *r) { return core_run_rom_video(rom, len, o, NULL, r); }

struct CoreRunSession {
  const CoreRunOpts *o; CoreRunResult *r;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreApu *a; CoreSched *s; CoreVideo *video; uint8_t *img; uint32_t img_size;
  const CoreRunVideo *vo;
  CoreSa1 *w;                       /* the SA-1 participant (CART_SA1), else NULL */
  CoreGsu *g;                       /* the GSU participant (CART_SUPERFX), else NULL */
  CoreCx4 *x4;                      /* the Cx4 participant (CART_CX4), else NULL */
  CoreSdd1 *sd;                     /* the S-DD1 wrapper (CART_SDD1), else NULL: no timeline, no log, no cursor */
  CoreDsp1 *dp;                     /* the DSP-1 participant (CART_DSP1, CART_DSP1_HIROM), else NULL */
  CoreMsu1 *mu;                     /* the MSU-1 participant (any board with the .msu data file), else NULL */
  CoreCursor cc, pc, ac, wc, gc, x4c, dpc, muc; RunCtx k;
  const ShapeModel *m;              /* the timing model of the run's pair */
  CoreCapture *cap;                 /* NULL: off (o->capture unset) */
  uint8_t *cap_rom; size_t cap_len; /* with the capture: the ROM as given (its file names it), kept until close */
  int last_exit;                    /* run_loop's last compiled exit, across fields */
  int attached;                     /* the cursors are attached to the participants' logs */
  CoreRefTrace *rt;                 /* the reference trace (SNESRECOMP_REF_TRACE, read once at open), NULL off */
};

/* the compiled context's counts, summed over the sessions of a run (a pair switch on load rebinds it); the last cut is the record's latest */
static void add_ce_stats(CoreRunResult *r, const CeCtx *x) {
  r->blocks += x->st.blocks; r->block_members += x->st.block_members; r->demoted += x->st.demoted; r->refused += x->st.refused;
  const CoreBlockRecord *br = &x->brec;
  r->block_cuts += br->cuts; r->block_resumes += br->resumes; r->cuts_inside += br->cuts_inside;
  if (br->cuts) {
    r->cut_member = br->cut_member; r->cut_cycle = br->cut_cycle; r->resume_member = br->resume_member;
    r->cut_member_start = br->cut_member_start; r->cut_published = br->cut_published;
  }
}
/* the MSU-1 is there when "<base>.msu" exists (bsnes sfc/cartridge/load.cpp:72: msu1/data.rom) */
static int msu1_data_exists(const char *base) {
  char path[1100]; struct stat st;
  return base && *base && snprintf(path, sizeof path, "%s.msu", base) < (int)sizeof path && stat(path, &st) == 0 && S_ISREG(st.st_mode);
}
/* the participants, the board, the scheduler, the module binding and the capture: what a pair builds (session_build) */
static void session_drop(CoreRunSession *ss) {
  RunCtx *k = &ss->k; CoreRunResult *r = ss->r;
  if (ss->attached) {
    if (ss->rt) core_reftrace_detach(ss->rt);
    core_cursor_detach(&ss->cc); core_cursor_detach(&ss->pc); core_cursor_detach(&ss->ac);
    if (ss->w) core_cursor_detach(&ss->wc);
    if (ss->g) core_cursor_detach(&ss->gc);
    if (ss->x4) core_cursor_detach(&ss->x4c);
    if (ss->dp) core_cursor_detach(&ss->dpc);
    if (ss->mu) core_cursor_detach(&ss->muc);
    ss->attached = 0;
  }
  if (k->x) {
    add_ce_stats(r, k->x);
    ce_unbind(k->x); free(k->x); k->x = NULL;
  }
  if (ss->cap) { core_capture_free(ss->cap); ss->cap = NULL; }
  if (ss->w) { core_sa1_free(ss->w); free(ss->w); }
  if (ss->g) { core_gsu_free(ss->g); free(ss->g); }
  if (ss->x4) { core_cx4_free(ss->x4); free(ss->x4); }
  if (ss->dp) { core_dsp1_free(ss->dp); free(ss->dp); }
  if (ss->mu) { core_msu1_free(ss->mu); free(ss->mu); }
  if (ss->sd) { core_sdd1_free(ss->sd); free(ss->sd); }
  if (ss->a && ss->a->apu) core_apu_free(ss->a);
  if (ss->p && ss->p->ppu) core_ppu_free(ss->p);
  if (ss->c && ss->c->cpu) core_scpu_free(ss->c);
  if (ss->b) core_board_free(ss->b);
  free(ss->a); free(ss->p); free(ss->c); free(ss->b); free(ss->s);
  ss->w = NULL; ss->g = NULL; ss->x4 = NULL; ss->dp = NULL; ss->mu = NULL; ss->sd = NULL; ss->a = NULL; ss->p = NULL; ss->c = NULL; ss->b = NULL; ss->s = NULL;
}
static void session_free(CoreRunSession *ss) {
  core_set_fail_handler(NULL);
  session_drop(ss);
  free(ss->img); free(ss->cap_rom);
  core_reftrace_free(ss->rt);
  core_video_destroy(ss->video);
  free(ss);
}

/* the host video's field with the reference trace on: its picture hash, then the host's own callback */
static void ref_on_field(void *ctx, const CoreVideoFrame *f) {
  CoreRunSession *ss = ctx;
  core_reftrace_picture(ss->rt, f->pixels, f->width, f->height);
  if (ss->vo && ss->vo->on_field) ss->vo->on_field(ss->vo->on_field_ctx, f);
}
/* Build the run under a pair: bm NULL: the pair of the options (a named model is both axes; none: the switches, core_scpu_init), else (bm, tm)
 * explicitly (a state load that switches the run to the state's pair). Every participant is built for the pair: the S-CPU's table and interpreter
 * variant, the PPU, the APU and the SA-1 (its behavior variant by the run's behavior model, its lengths by the timing model), the board's event table
 * (core_board_attach_scpu); then the module is bound when it matches the pair (ce_module_match), else refused with one log line. 0: failed (r->fail). */
static int session_build(CoreRunSession *ss, const ShapeModel *bm, const ShapeModel *tm) {
  const CoreRunOpts *o = ss->o; CoreRunResult *r = ss->r; const CoreRunVideo *vo = ss->vo;
  ss->m = tm;
  CoreBoard *b = ss->b = calloc(1, sizeof *b); CoreScpu *c = ss->c = calloc(1, sizeof *c); CorePpu *p = ss->p = calloc(1, sizeof *p);
  CoreApu *a = ss->a = calloc(1, sizeof *a); CoreSched *s = ss->s = calloc(1, sizeof *s);
  CoreSa1 *w = ss->w = r->cart_type == CART_SA1 ? calloc(1, sizeof *w) : NULL;
  CoreGsu *g = ss->g = r->cart_type == CART_SUPERFX ? calloc(1, sizeof *g) : NULL;
  CoreCx4 *x4 = ss->x4 = r->cart_type == CART_CX4 ? calloc(1, sizeof *x4) : NULL;
  CoreDsp1 *dp = ss->dp = r->cart_type == CART_DSP1 || r->cart_type == CART_DSP1_HIROM ? calloc(1, sizeof *dp) : NULL;
  CoreSdd1 *sd = ss->sd = r->cart_type == CART_SDD1 ? calloc(1, sizeof *sd) : NULL;
  CoreMsu1 *mu = ss->mu = msu1_data_exists(o->msu1_base) ? calloc(1, sizeof *mu) : NULL;
  if (!b || !c || !p || !a || !s || (msu1_data_exists(o->msu1_base) && !mu) || (r->cart_type == CART_SDD1 && !sd) || (r->cart_type == CART_SA1 && !w) || (r->cart_type == CART_SUPERFX && !g) || (r->cart_type == CART_CX4 && !x4) || ((r->cart_type == CART_DSP1 || r->cart_type == CART_DSP1_HIROM) && !dp)) { snprintf(r->fail, sizeof r->fail, "out of memory"); return 0; }
  /* the board's leaves that pick a behavior variant when they are created (the SA-1's interp816, as the S-CPU's: core_scpu.c interp_for) take the
   * run's behavior model: the axis switch set for the board's creation and restored after it */
  const ShapeModel *be = bm ? bm : o->model ? tm : shape_behavior_current();
  const char *v = getenv("SNESRECOMP_EXEC_MODEL");
  char *keep = v ? strdup(v) : NULL;
  setenv("SNESRECOMP_EXEC_MODEL", be->name, 1);
  const int board_ok = core_board_init(b, r->cart_type, ss->img, ss->img_size, r->ram_size);
  if (keep) setenv("SNESRECOMP_EXEC_MODEL", keep, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  free(keep);
  const int scpu_ok = board_ok && (bm ? core_scpu_init_pair(c, &b->bus, bm, tm) : core_scpu_init(c, &b->bus, o->model ? tm : NULL));
  if (scpu_ok && ss->rt) {
    core_reftrace_wrap_bus(ss->rt, &c->bus); c->trace = ss->rt;   /* V records on the S-CPU's bus, C and X at its step ends */
    core_reftrace_in_cycle(ss->rt, shape65_behavior(c->table)->halts_in_cycle);   /* the execution model's (ShapeModel.halts_in_cycle) */
  }   /* V records on the S-CPU's bus, C and X at its step ends */
  if (!scpu_ok || !core_ppu_init(p, tm) || !core_apu_init_pair(a, (DevRef)shape_ref_parse(tm->name, SHAPE_REF_BSNES), (DevRef)shape_ref_parse(be->name, SHAPE_REF_BSNES))
      || (w && !core_sa1_init_pair(w, b->cart->sa1, &c->log, shape65_behavior(c->table), tm))
      || (g && !core_gsu_init(g, b->cart->superfx, (DevRef)shape_ref_parse(tm->name, SHAPE_REF_BSNES), (DevRef)shape_ref_parse(be->name, SHAPE_REF_BSNES)))
      || (x4 && !core_cx4_init(x4, b->cart->cx4, (DevRef)shape_ref_parse(tm->name, SHAPE_REF_BSNES), (DevRef)shape_ref_parse(be->name, SHAPE_REF_BSNES)))
      || (mu && !core_msu1_init(mu, o->msu1_base, (DevRef)shape_ref_parse(tm->name, SHAPE_REF_BSNES), (DevRef)shape_ref_parse(be->name, SHAPE_REF_BSNES)))
      || (sd && !core_sdd1_init(sd, b->cart->sdd1, b->cart, (DevRef)shape_ref_parse(tm->name, SHAPE_REF_BSNES), (DevRef)shape_ref_parse(be->name, SHAPE_REF_BSNES)))
      || (dp && !core_dsp1_init(dp, b->cart->dsp1, b->cart, (DevRef)shape_ref_parse(tm->name, SHAPE_REF_BSNES), (DevRef)shape_ref_parse(be->name, SHAPE_REF_BSNES)))) {
    snprintf(r->fail, sizeof r->fail, "the board could not be built%s%s", s_failed ? ": " : "", s_fail);
    return 0;
  }
  snprintf(r->behavior, sizeof r->behavior, "%s", shape65_behavior(c->table)->name);
  snprintf(r->timing, sizeof r->timing, "%s", shape65_timing(c->table)->name);
  snprintf(r->interp, sizeof r->interp, "%s", c->cpu->ops ? c->cpu->ops->name : "(none)");
  /* the S-CPU came out of reset on the board's bus (interp816_reset read the vector) */
  core_sched_init(s);
  core_sched_add(s, &c->part, &c->log); core_sched_add(s, &p->part, &p->log); core_sched_add_linked(s, &a->part, &a->log, &a->link);
  if (w) { core_sched_add_linked(s, &w->part, &w->log, &w->link); core_sa1_attach_sched(w, s); core_board_attach_sa1(b, w); }
  if (g) { core_sched_add_linked(s, &g->part, &g->log, &g->link); core_gsu_attach_sched(g, s); core_board_attach_gsu(b, g); }
  if (x4) { core_sched_add_linked(s, &x4->part, &x4->log, &x4->link); core_cx4_attach_sched(x4, s); core_board_attach_cx4(b, x4); }
  if (dp) { core_sched_add(s, &dp->part, &dp->log); core_board_attach_dsp1(b, dp); }
  if (sd) core_board_attach_sdd1(b, sd);
  if (mu) { core_sched_add(s, &mu->part, &mu->log); core_board_attach_msu1(b, mu); r->msu1 = 1; }
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_apu(b, a); core_board_attach_sched(b, s);
  if (ss->video) {
    if (ss->rt) core_video_on_field(ss->video, ref_on_field, ss);   /* the trace's picture, then the host's callback */
    else core_video_on_field(ss->video, vo->on_field, vo->on_field_ctx);
    core_video_set_drawer(ss->video, vo ? vo->drawer : NULL);
    if (vo && vo->dump_frame && vo->dump_path) core_video_dump_at(ss->video, vo->dump_frame, vo->dump_path);
    p->video = core_video_sink(ss->video);
  }
  core_cursor_attach(&ss->cc, &c->log); core_cursor_attach(&ss->pc, &p->log); core_cursor_attach(&ss->ac, &a->log);
  if (w) core_cursor_attach(&ss->wc, &w->log);
  if (g) core_cursor_attach(&ss->gc, &g->log);
  if (x4) core_cursor_attach(&ss->x4c, &x4->log);
  if (dp) core_cursor_attach(&ss->dpc, &dp->log);
  if (mu) core_cursor_attach(&ss->muc, &mu->log);
  if (ss->rt) core_reftrace_attach(ss->rt, &c->log);   /* its own cursor on the S-CPU's log: the C records */
  ss->attached = 1;
  ss->k = (RunCtx){ o, r, b, c, p, a, NULL, s, &ss->cc, &ss->pc, &ss->ac, o->log_head < CORE_RUN_MAX_HEAD ? o->log_head : CORE_RUN_MAX_HEAD, w, w ? &ss->wc : NULL, 0, 0, NULL, ss->rt, g, g ? &ss->gc : NULL, x4, x4 ? &ss->x4c : NULL, dp, dp ? &ss->dpc : NULL, mu, mu ? &ss->muc : NULL };
  RunCtx *k = &ss->k;
  step_end(k);
  char why[600];
  r->module_refused[0] = 0;
  if (o->module && ce_module_match(o->module, c, why, sizeof why) < 0) {   /* spec 6.9, 6.14: a module of another pair, or of other tables, is never bound */
    core_info(why); snprintf(r->module_refused, sizeof r->module_refused, "%s", why);
  } else if (o->module) {   /* the compiled tier: bound to the S-CPU (its bus wrapped for write tracking; the bridge on the S-CPU's member) */
    k->x = calloc(1, sizeof *k->x);
    if (!k->x || !ce_bind(k->x, o->module, s, &s->member[0], c)) { free(k->x); k->x = NULL; on_fail("compiled: the module could not be bound"); }
    else {
      k->x->publish_blocks = o->merged != 0; k->x->hook = on_member; k->x->hook_ctx = k;
      /* tracked code in WRAM: every WRAM write path of the board notifies (DMA, HDMA, the $2180 port, state load: designs/core-capture.md G1) */
      core_board_watch_wram(b, ce_wram_code_bits(k->x), on_wram_write, k->x);
      ce_track_wram_externally(k->x);
    }
  }
  if (o->capture && ss->cap_rom) {   /* the capture (core_capture.h): every WRAM write watched and recorded, then passed on to the tracking */
    if (!(ss->cap = core_capture_new(b, c, k->x))) on_fail("capture: out of memory");
    else core_board_watch_wram(b, core_capture_all_bits(), core_capture_on_wram, ss->cap);
  }
  return 1;
}

CoreRunSession *core_run_open(const uint8_t *rom, size_t len, const CoreRunOpts *o, const CoreRunVideo *vo, CoreRunResult *r) {
  memset(r, 0, sizeof *r);
  /* the pair: --model names both halves; --exec-model / --cost-model name one half each (the other half: --model, else the switches) */
  const ShapeModel *m = o->model ? shape_model_find(o->model) : shape_model_current(), *bm = NULL;
  if (!m) { snprintf(r->fail, sizeof r->fail, "unknown model"); return NULL; }
  if (o->exec_model || o->cost_model) {
    const char *en = o->exec_model ? o->exec_model : o->model, *cn = o->cost_model ? o->cost_model : o->model;
    bm = en ? shape_model_find(en) : shape_behavior_current();
    m = cn ? shape_model_find(cn) : shape_model_current();
    if (!bm) { snprintf(r->fail, sizeof r->fail, "unknown execution model"); return NULL; }
    if (!m) { snprintf(r->fail, sizeof r->fail, "unknown cost model"); return NULL; }
  }
  uint8_t *img = NULL; uint32_t img_size = 0;
  if (!load_cart(rom, len, r, &img, &img_size)) return NULL;
  {   /* a device the execution model declares unsupported (dev_spec.h EmStub) is refused at open, for the devices this run has */
    const ShapeModel *xm = bm ? bm : m;
    const EmDevice used[11] = { EM_DEV_SCPU, EM_DEV_DMA, EM_DEV_REFRESH, EM_DEV_PPU, EM_DEV_APU, EM_DEV_SA1, EM_DEV_SFX, EM_DEV_CX4, EM_DEV_DSP1, EM_DEV_SDD1, EM_DEV_MSU1 };
    for (unsigned i = 0; i < 11u; i++) {
      if ((i == 5 && r->cart_type != CART_SA1) || (i == 6 && r->cart_type != CART_SUPERFX) || (i == 7 && r->cart_type != CART_CX4) || (i == 8 && r->cart_type != CART_DSP1 && r->cart_type != CART_DSP1_HIROM) || (i == 9 && r->cart_type != CART_SDD1) || (i == 10 && !msu1_data_exists(o->msu1_base))) continue;
      const DevExecUnit *u = em_exec_unit(used[i], xm);
      if (u && u->stub == EM_STUB_UNSUPPORTED) { snprintf(r->fail, sizeof r->fail, "execution model %s does not support the %s device", xm->name, em_device_name(used[i])); free(img); return NULL; }
    }
  }
  CoreRunSession *ss = calloc(1, sizeof *ss);
  if (!ss) { free(img); snprintf(r->fail, sizeof r->fail, "out of memory"); return NULL; }
  ss->o = o; ss->r = r; ss->img = img; ss->img_size = img_size; ss->m = m; ss->vo = vo;
  /* host video: only when something wants pictures */
  char rerr[200];
  ss->rt = core_reftrace_from_env(rerr, sizeof rerr);   /* the reference trace's switch: read here, once per session */
  if (!ss->rt && rerr[0]) { snprintf(r->fail, sizeof r->fail, "%s", rerr); free(img); free(ss); return NULL; }
  ss->video = (vo && (vo->dump_frame || vo->verify || vo->on_field || vo->drawer)) || ss->rt ? core_video_create(vo && vo->verify) : NULL;
  s_failed = 0; s_fail[0] = 0;
  core_set_fail_handler(on_fail);
  r->log_hash = FNV0;
  if (o->capture && (!(ss->cap_rom = malloc(len ? len : 1)))) on_fail("capture: out of memory");
  else if (o->capture) { memcpy(ss->cap_rom, rom, len); ss->cap_len = len; }
  if (!session_build(ss, bm, m)) { session_free(ss); return NULL; }
  {   /* the port setup: the options', else the reference trace's script header, else a pad on both */
    unsigned none[2] = { 0, 0 };
    if (o->port[0] || o->port[1]) { if (!core_run_set_ports(ss, o->port[0], o->port[1])) { snprintf(r->fail, sizeof r->fail, "ports: each port is pad or none"); session_free(ss); return NULL; } }
    else if (ss->rt && core_reftrace_ports(ss->rt, none)) core_board_set_ports(ss->b, none[0], none[1]);
  }
  if (ss->rt) {   /* the run's pair, then the power-on images before the first instruction */
    char h[200];
    snprintf(h, sizeof h, "snesrecomp-newcore exec_model=%s cost_model=%s interpreter=%s cart=%d sa1=%d", r->behavior, r->timing, r->interp, r->cart_type, ss->w != NULL);
    core_reftrace_note(ss->rt, h);
    Cart *cart = ss->b->cart; const int sa1 = cart && cart_has_sa1(cart);
    core_reftrace_poweron(ss->rt, ss->b->wram, sizeof ss->b->wram, cart ? cart->ram : NULL, cart ? cart->ramSize : 0,
                          sa1 ? sa1_cpu_memory_ptr(cart->sa1, 0, 0x3000) : NULL, sa1 ? 0x800 : 0, sa1);
  }
  /* the S-CPU's reset entry (the execution model's), after the power-on images: the first instruction follows it, in either tier. A state load
   * (core_run_load_state) replaces everything it did. The reference trace starts at its end (the references' anchor). */
  if (!core_scpu_reset_entry(ss->s, &ss->s->member[0], ss->c) || s_failed) {
    snprintf(r->fail, sizeof r->fail, "the reset entry failed%s%s", s_failed ? ": " : "", s_fail); session_free(ss); return NULL;
  }
  step_end(&ss->k);
  if (ss->rt) {
    CoreBeam bm; core_ppu_beam_at(ss->p, core_log_clock(&ss->c->log), &bm);
    core_reftrace_anchor(ss->rt, ss->c->cpu, bm.v, (unsigned)(core_log_clock(&ss->c->log) - bm.line_start));
  }
  return ss;
}

/* ---- save states (spec I10, 6.14): the pair block, then the scheduler's walk ---- */
static void pair_of(const CoreRunSession *ss, CoreStatePair *sp) {
  memset(sp, 0, sizeof *sp);
  snprintf(sp->behavior, sizeof sp->behavior, "%s", shape65_behavior(ss->c->table)->name);
  snprintf(sp->timing, sizeof sp->timing, "%s", shape65_timing(ss->c->table)->name);
  if (ss->w) snprintf(sp->sa1_behavior, sizeof sp->sa1_behavior, "%s", shape_ref_name(ss->w->behavior));
  sp->insn_hash = shape65_hash(ss->c->table);
  sp->tables_hash = core_sched_tables_hash(ss->s);
}
int core_run_save_state(CoreRunSession *ss, SaveLoadInfo *sli) {
  if (!ss || s_failed) return 0;
  CoreStatePair sp; pair_of(ss, &sp);
  return core_state_pair_saveload(&sp, sli) && core_sched_saveload(ss->s, sli);
}
int core_run_load_state(CoreRunSession *ss, SaveLoadInfo *sli) {
  if (!ss || s_failed) return 0;
  CoreStatePair want, have;
  if (!core_state_pair_saveload(&want, sli)) return 0;
  const ShapeModel *bm = shape_model_find(want.behavior), *tm = shape_model_find(want.timing);
  if (!bm || !tm) {
    char msg[200]; snprintf(msg, sizeof msg, "save state: its pair (%s, %s) is not in this build", want.behavior, want.timing);
    core_fail(msg); return 0;
  }
  pair_of(ss, &have);
  char line[400];
  if (strcmp(want.behavior, have.behavior) || strcmp(want.timing, have.timing) || strcmp(want.sa1_behavior, have.sa1_behavior)) {
    /* not an error (§13 Q2): the run restarts under the state's pair, with that pair's tables, and the module bound only if it matches it */
    snprintf(line, sizeof line, "save state: saved under (%s, %s), the run is (%s, %s): the run continues under (%s, %s)", want.behavior, want.timing,
             have.behavior, have.timing, want.behavior, want.timing);
    core_info(line);
    session_drop(ss);
    if (!session_build(ss, bm, tm)) { if (!s_failed) on_fail(ss->r->fail[0] ? ss->r->fail : "save state: the run could not be rebuilt under the state's pair"); return 0; }
    pair_of(ss, &have);
  }
  if (want.insn_hash != have.insn_hash || want.tables_hash != have.tables_hash) {
    snprintf(line, sizeof line, "save state: the tables of (%s, %s) changed since the save (65816 table %016llx, now %016llx; all tables %016llx, now %016llx)",
             want.behavior, want.timing, (unsigned long long)want.insn_hash, (unsigned long long)have.insn_hash, (unsigned long long)want.tables_hash,
             (unsigned long long)have.tables_hash);
    core_info(line);
  }
  if (!core_sched_saveload(ss->s, sli)) return 0;
  step_end(&ss->k);   /* the beam line at the loaded clock: the next field ends when it goes down */
  ss->last_exit = 0;
  if (ss->rt) core_reftrace_loaded(ss->rt);
  return !s_failed;
}

int core_run_soft_reset(CoreRunSession *ss) {
  CoreRunResult *r = ss->r;
  const ShapeModel *bm = shape65_behavior(ss->c->table), *tm = ss->m;
  const int keep = shape_model_scpu(bm)->reset_keeps_memories;
  if (ss->rt) core_reftrace_unanchor(ss->rt);   /* the entry's records belong to the field the reset is pressed in */
  /* the memories the execution model's reset_keeps_memories row names (bsnes: WRAM, the PPU's CGRAM / OAM / VRAM, ARAM, the DSP registers and clocks, cartridge RAM) */
  uint8_t *wram = NULL, *ppum = NULL, *cram = NULL, *aram = NULL, *dram = NULL; DspClock dclk;
  const size_t poff = offsetof(Ppu, cgram), plen = offsetof(Ppu, vram) + sizeof ss->p->ppu->vram - poff;
  const uint32_t cn = ss->b->cart ? ss->b->cart->ramSize : 0;
  if (keep) {
    wram = malloc(sizeof ss->b->wram); ppum = malloc(plen); aram = malloc(sizeof ss->a->apu->ram); dram = malloc(sizeof ss->a->apu->dsp->ram); cram = malloc(cn ? cn : 1);
    if (!wram || !ppum || !aram || !dram || !cram) { free(wram); free(ppum); free(aram); free(dram); free(cram); on_fail("soft reset: out of memory"); return 0; }
    memcpy(wram, ss->b->wram, sizeof ss->b->wram); memcpy(ppum, (uint8_t *)ss->p->ppu + poff, plen);
    memcpy(aram, ss->a->apu->ram, sizeof ss->a->apu->ram); memcpy(dram, ss->a->apu->dsp->ram, sizeof ss->a->apu->dsp->ram); dclk = ss->a->apu->dsp->clk;
    if (cn) memcpy(cram, ss->b->cart->ram, cn);
  }
  session_drop(ss);
  int ok = session_build(ss, bm, tm);
  if (ok && keep) {
    memcpy(ss->b->wram, wram, sizeof ss->b->wram); memcpy((uint8_t *)ss->p->ppu + poff, ppum, plen); PpuSpriteListsInvalidate(ss->p->ppu);
    memcpy(ss->a->apu->ram, aram, sizeof ss->a->apu->ram); memcpy(ss->a->apu->dsp->ram, dram, sizeof ss->a->apu->dsp->ram);
    /* SPC_DSP::soft_reset (dsp/SPC_DSP.cpp:863-881), as apu_resetWith: FLG = $E0, the noise / echo / phase state re-initialised, the rest stays */
    DspClock *k = &ss->a->apu->dsp->clk; *k = dclk;
    k->regs[0x6c] = 0xe0; k->noise = 0x4000; k->echoHistPos = 0; k->everyOther = 1; k->echoOff = 0; k->step = 0; k->counter = 0;
    ss->a->apu->dsp->ram[0x6c] = 0xe0;
    if (cn && ss->b->cart->ramSize == cn) memcpy(ss->b->cart->ram, cram, cn);
  }
  free(wram); free(ppum); free(aram); free(dram); free(cram);
  if (!ok) return 0;
  if (!core_scpu_reset_entry(ss->s, &ss->s->member[0], ss->c) || s_failed) {
    snprintf(r->fail, sizeof r->fail, "the reset entry failed%s%s", s_failed ? ": " : "", s_fail); return 0;
  }
  step_end(&ss->k);
  if (ss->rt) {
    CoreBeam bb; core_ppu_beam_at(ss->p, core_log_clock(&ss->c->log), &bb);
    core_reftrace_anchor(ss->rt, ss->c->cpu, bb.v, (unsigned)(core_log_clock(&ss->c->log) - bb.line_start));
  }
  ss->last_exit = 0;
  return !s_failed;
}

int core_run_field(CoreRunSession *ss) {
  RunCtx *k = &ss->k; CoreRunResult *r = ss->r;
  const unsigned target = r->frames + 1;
  uint32_t word;
  if (ss->rt && core_reftrace_input(ss->rt, &word)) core_run_set_input(ss, word);   /* the script's word for this field (game-frame clock) */
  /* the capturing loop, or the plain one (the capture's code compiled out of it) */
  if (ss->cap) run_loop(k, ss->cap, target, &ss->last_exit); else run_loop(k, NULL, target, &ss->last_exit);
  r->steps = r->compiled_steps + r->interp_steps;
  return !s_failed;
}

static int port_kind(const char *n) { return !n || !strcmp(n, "pad") ? 0 : !strcmp(n, "none") ? 1 : -1; }
int core_run_set_ports(CoreRunSession *ss, const char *port1, const char *port2) {
  const int a = port_kind(port1), b = port_kind(port2);
  if (a < 0 || b < 0) return 0;
  core_board_set_ports(ss->b, (unsigned)a, (unsigned)b);
  return 1;
}
void core_run_set_input(CoreRunSession *ss, uint32_t inputs) {
  const uint16_t w[2] = { joypad_auto_read_word((uint16_t)(inputs & 0xfff)), joypad_auto_read_word((uint16_t)(inputs >> 12 & 0xfff)) };
  core_board_set_pads(ss->b, w, core_log_clock(&ss->c->log));
}

struct Dsp *core_run_audio(CoreRunSession *ss) { return ss->a->apu->dsp; }
struct CoreApu *core_run_apu(CoreRunSession *ss) { return ss->a; }
struct CoreScpu *core_run_scpu(CoreRunSession *ss) { return ss->c; }
struct CoreBoard *core_run_board(CoreRunSession *ss) { return ss->b; }
uint8_t *core_run_cart_ram(CoreRunSession *ss, uint32_t *size) {
  Cart *cart = ss->b->cart;
  if (!s_failed && ss->w) core_sa1_bring(ss->w, core_log_clock(&ss->c->log));
  if (!s_failed && ss->g) core_gsu_bring(ss->g, core_log_clock(&ss->c->log));
  if (!s_failed && ss->x4) core_cx4_bring(ss->x4, core_log_clock(&ss->c->log));   /* BW-RAM writes the SA-1 still owes */
  if (!s_failed && ss->dp) core_dsp1_bring(ss->dp, core_log_clock(&ss->c->log));   /* BW-RAM writes the SA-1 still owes */
  if (!cart || !cart->ram || cart->ramSize <= 0) { if (size) *size = 0; return NULL; }
  if (size) *size = (uint32_t)cart->ramSize;
  return cart->ram;
}
void core_run_set_audio_lock(CoreRunSession *ss, void (*lock)(int enter)) { ss->a->host_lock = lock; }

void core_run_close(CoreRunSession *ss) {
  if (!ss) return;
  RunCtx *k = &ss->k; CoreRunResult *r = ss->r; CoreBoard *b = ss->b; CoreScpu *c = ss->c; CorePpu *p = ss->p; CoreApu *a = ss->a; CoreSa1 *w = ss->w;
  r->steps = r->compiled_steps + r->interp_steps;
  if (ss->cap) {
    const CoreRunOpts *o = ss->o;
    FILE *cf = fopen(o->capture, "w");
    CoreStatePair sp; pair_of(ss, &sp);   /* what the capture is valid for (spec 6.14) */
    if (!cf || !core_capture_write(ss->cap, cf, ss->cap_rom, ss->cap_len, o->module ? o->module->name : NULL, &sp, k->x != NULL, r->frames, r->compiled_steps, r->interp_steps))
      on_fail("capture: the file could not be written");
    if (cf) fclose(cf);
    r->capture_classes[0] = 0;
    for (unsigned i = 0; i < CAP_C_COUNT && i < CORE_RUN_CAPTURE_CLASSES; i++) r->capture_classes[i] = core_capture_class(ss->cap, i);
    core_capture_free(ss->cap); ss->cap = NULL;
  }
  if (k->x) {
    add_ce_stats(r, k->x);
    ce_unbind(k->x); free(k->x); k->x = NULL;
  }
  const uint64_t end = core_log_clock(&c->log);
  if (!s_failed) {
    core_ppu_catch_up(p, end);
    CoreLinkAck ack; core_link_catch_up(&a->link, &a->part, end, &ack);
    if (w) core_sa1_bring(w, end);
  }
  drain(&ss->cc, &c->log, r, k->want_head, NULL);
  if (ss->rt) core_reftrace_detach(ss->rt);
  core_cursor_detach(&ss->cc); core_cursor_detach(&ss->pc); core_cursor_detach(&ss->ac);
  if (w) core_cursor_detach(&ss->wc);
  if (ss->g) core_cursor_detach(&ss->gc);
  if (ss->x4) core_cursor_detach(&ss->x4c);
  if (ss->dp) core_cursor_detach(&ss->dpc);
  if (ss->mu) core_cursor_detach(&ss->muc);
  ss->attached = 0;
  r->clock = end; r->pc = ((uint32_t)c->cpu->k << 16) | c->cpu->pc;
  if (ss->mu) { r->msu1_frames = ss->mu->stream_frames; r->msu1_hash = ss->mu->stream_hash; r->msu1_ticks = ss->mu->ticks; }
  if (w) { r->sa1_instructions = sa1_instructions_executed(w->sa1); r->sa1_clock = core_sa1_clock(w); r->sa1_catch_ups = w->catch_ups; r->sa1_accesses = w->accesses; r->sa1_writes_early = w->writes_early; }
  memcpy(r->wram, b->wram, sizeof r->wram); memcpy(r->cgram, p->ppu->cgram, sizeof r->cgram);
  r->wram_hash = fnv(FNV0, b->wram, sizeof b->wram);
  uint64_t h = fnv(FNV0, p->ppu->vram, sizeof p->ppu->vram);
  h = fnv(h, p->ppu->cgram, sizeof p->ppu->cgram); h = fnv(h, p->ppu->oam, sizeof p->ppu->oam); h = fnv(h, p->ppu->highOam, sizeof p->ppu->highOam);
  r->ppu_hash = h;
  r->frame_hash = fnv(r->wram_hash, &r->ppu_hash, sizeof r->ppu_hash);
  if (ss->video) {
    CoreVideoStats vs; core_video_stats(ss->video, &vs);
    r->fields_drawn = vs.drawn; r->picture_hash = vs.picture_hash; r->dumped = vs.dumped;
    r->verify_lines = vs.verify_lines; r->verify_mismatch_lines = vs.verify_mismatch_lines;
    r->verify_first_field = vs.verify_first_field; r->verify_first_line = vs.verify_first_line;
    r->drawer_fields = vs.drawer_fields; r->drawer_failed = vs.drawer_failed;
    r->drawer_verify_lines = vs.drawer_verify_lines; r->drawer_mismatch_lines = vs.drawer_mismatch_lines;
    r->drawer_first_field = vs.drawer_first_field; r->drawer_first_line = vs.drawer_first_line; r->drawer_first_x = vs.drawer_first_x;
    r->drawer_first_software = vs.drawer_first_software; r->drawer_first_drawer = vs.drawer_first_drawer;
  }
  r->ok = !s_failed && r->frames >= ss->o->frames;
  if (s_failed) snprintf(r->fail, sizeof r->fail, "%s", s_fail);
  session_free(ss);
}

int core_run_rom_video(const uint8_t *rom, size_t len, const CoreRunOpts *o, const CoreRunVideo *vo, CoreRunResult *r) {
  CoreRunSession *s = core_run_open(rom, len, o, vo, r);
  if (!s) return 0;
  while (r->frames < o->frames && core_run_field(s)) {}
  core_run_close(s);
  return 1;
}

#ifdef SNESRECOMP_GPU_PPU
#include "gpu_ppu.h"
static int gpu_draw(void *ctx, const Ppu *origin, SnesRasterImageReadLine *read, const void *rctx, unsigned rows, const uint8_t *force_sw, uint32_t *out) {
  return gpu_ppu_draw(ctx, origin, read, rctx, rows, force_sw, out);
}
#endif

const CeModule *core_run_load_module(const char *spec, void **handle, char *err, size_t errn) {
  *handle = NULL;
#ifdef CORE_RUN_DLOPEN
  char file[1024]; const char *sym = "ce_module";   /* PATH[:SYMBOL] (default ce_module, tools/newcore_build.py's) */
  snprintf(file, sizeof file, "%s", spec);
  char *colon = strrchr(file, ':');
  if (colon && !strchr(colon, '/')) { *colon = 0; sym = colon + 1; }
  void *dl = dlopen(file, RTLD_NOW | RTLD_LOCAL);
  if (!dl) { snprintf(err, errn, "cannot load the module: %s", dlerror()); return NULL; }
  const CeModule *m = dlsym(dl, sym);
  if (!m || m->abi != CE_ABI) { snprintf(err, errn, "the module has no %s of ABI %u", sym, CE_ABI); dlclose(dl); return NULL; }
  *handle = dl;
  return m;
#else
  (void)spec; snprintf(err, errn, "--module needs dlopen (not on this host)"); return NULL;
#endif
}
void core_run_unload_module(void *handle) {
#ifdef CORE_RUN_DLOPEN
  if (handle) dlclose(handle);
#else
  (void)handle;
#endif
}

static const char *map_name(int t) { return t == CART_LOROM ? "LoROM" : t == CART_HIROM ? "HiROM" : t == CART_EXHIROM ? "ExHiROM" : t == CART_EXLOROM ? "ExLoROM" : t == CART_SA1 ? "SA-1" : t == CART_SUPERFX ? "Super FX" : t == CART_CX4 ? "Cx4" : t == CART_DSP1 ? "LoROM+DSP" : t == CART_DSP1_HIROM ? "HiROM+DSP" : t == CART_SDD1 ? "S-DD1" : "?"; }
static unsigned env_uint(const char *name, unsigned dflt) { const char *v = getenv(name); return v && *v ? (unsigned)strtoul(v, NULL, 10) : dflt; }

int core_run_main(int argc, char **argv, FILE *out) {
  if (!out) out = stdout;
  CoreRunOpts o = { .frames = env_uint("SNESRECOMP_NEW_CORE_FRAMES", 60), .log_head = env_uint("SNESRECOMP_NEW_CORE_LOG_HEAD", 16) };
  const char *path = getenv("SNESRECOMP_NEW_CORE_ROM");
  const char *module = NULL, *dump_path = NULL;
  o.capture = getenv("SNESRECOMP_CAPTURE") && *getenv("SNESRECOMP_CAPTURE") ? getenv("SNESRECOMP_CAPTURE") : NULL;
  CoreRunVideo vo = { env_uint("SNESRECOMP_NEW_CORE_DUMP_FRAME", 0), getenv("SNESRECOMP_NEW_CORE_DUMP_OUT"), 0, NULL, NULL, NULL };
  const char *gpu_mode = getenv("SNESRECOMP_GPU_PPU");
  int gpu_arg = 0;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--new-core-run") || !strcmp(argv[i], "--headless")) continue;
    if (!strcmp(argv[i], "--frames") && i + 1 < argc) o.frames = (unsigned)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(argv[i], "--log-head") && i + 1 < argc) o.log_head = (unsigned)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(argv[i], "--model") && i + 1 < argc) o.model = argv[++i];
    else if (!strcmp(argv[i], "--exec-model") && i + 1 < argc) o.exec_model = argv[++i];
    else if (!strcmp(argv[i], "--cost-model") && i + 1 < argc) o.cost_model = argv[++i];
    else if (!strcmp(argv[i], "--module") && i + 1 < argc) module = argv[++i];
    else if (!strcmp(argv[i], "--ports") && i + 2 < argc) { o.port[0] = argv[++i]; o.port[1] = argv[++i]; }
    else if (!strcmp(argv[i], "--blocks") && i + 1 < argc) o.merged = atoi(argv[++i]) != 0;
    else if (!strcmp(argv[i], "--trace")) o.trace = out;
    else if (!strcmp(argv[i], "--capture") && i + 1 < argc) o.capture = argv[++i];
    else if (!strcmp(argv[i], "--dump-field") && i + 2 < argc) { o.dump_field = (unsigned)strtoul(argv[++i], NULL, 10); dump_path = argv[++i]; }
    else if (!strcmp(argv[i], "--dump-frame") && i + 1 < argc) vo.dump_frame = (unsigned)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(argv[i], "--dump-out") && i + 1 < argc) vo.dump_path = argv[++i];
    else if (!strcmp(argv[i], "--gpu-ppu") && i + 1 < argc) { gpu_mode = argv[++i]; gpu_arg = 1; }
    else if (argv[i][0] != '-') path = argv[i];
    else { fprintf(out, "core run: unknown argument %s\n", argv[i]); return 2; }
  }
  if (vo.dump_frame && (!vo.dump_path || !*vo.dump_path)) { fprintf(out, "core run: --dump-frame needs --dump-out PATH\n"); return 2; }
  const int gpu = !gpu_mode || !*gpu_mode || !strcmp(gpu_mode, "off") ? 0 : !strcmp(gpu_mode, "on") ? 1 : !strcmp(gpu_mode, "verify") ? 2 : -1;
  if (gpu < 0) { fprintf(out, "core run: --gpu-ppu takes off, on or verify\n"); return 2; }
#ifndef SNESRECOMP_GPU_PPU
  if (gpu && gpu_arg) { fprintf(out, "core run: --gpu-ppu: this build has no GPU PPU (SNESRECOMP_GPU_PPU)\n"); return 2; }
  if (gpu) fprintf(out, "core run: SNESRECOMP_GPU_PPU ignored: this build has no GPU PPU\n");
#endif
  (void)gpu_arg;
  if (!path || !*path) { fprintf(out, "core run: no ROM (give a path or SNESRECOMP_NEW_CORE_ROM)\n"); return 2; }
  void *dl = NULL;
  if (module) {
    char err[512];
    if (!(o.module = core_run_load_module(module, &dl, err, sizeof err))) { fprintf(out, "core run: %s\n", err); return 2; }
  }
  FILE *dump = NULL;
  if (dump_path && !(dump = fopen(dump_path, "w"))) { fprintf(out, "core run: cannot write the dump\n"); return 2; }
  o.dump = dump;
  FILE *f = fopen(path, "rb");
  if (!f) { fprintf(out, "core run: cannot open the ROM\n"); return 2; }
  fseek(f, 0, SEEK_END); const long n = ftell(f); fseek(f, 0, SEEK_SET);
  uint8_t *rom = n > 0 ? malloc((size_t)n) : NULL;
  const int got = rom && fread(rom, 1, (size_t)n, f) == (size_t)n;
  fclose(f);
  if (!got) { free(rom); if (dump) fclose(dump); fprintf(out, "core run: cannot read the ROM\n"); return 2; }
  CoreRunResult *r = calloc(1, sizeof *r);
  if (!r) { free(rom); if (dump) fclose(dump); return 2; }
#ifdef SNESRECOMP_GPU_PPU
  GpuPpu *gp = NULL; CoreVideoDrawer drawer = { gpu_draw, NULL, gpu == 2 };
  if (gpu) {
    char why[256] = "";
    if ((gp = gpu_ppu_create(GPU_PPU_PREFER_GPU, why, sizeof why))) { drawer.ctx = gp; vo.drawer = &drawer; }
    else fprintf(out, "gpu ppu: unavailable: %s; the software drawer draws\n", why);
  }
#endif
  char msu1_base[1024];   /* the MSU-1: "<ROM path without its extension>.msu" beside the ROM turns the chip on (bsnes: sfc/cartridge/load.cpp:72) */
  if (!o.msu1_base && strlen(path) < sizeof msu1_base) {
    snprintf(msu1_base, sizeof msu1_base, "%s", path);
    char *dot = strrchr(msu1_base, '.'), *sep = strrchr(msu1_base, '/');
    if (dot && (!sep || dot > sep)) *dot = 0;
    if (msu1_data_exists(msu1_base)) o.msu1_base = msu1_base;
  }
  const int ran = core_run_rom_video(rom, (size_t)n, &o, &vo, r);
  free(rom);
  int status = 2;
  if (!ran) fprintf(out, "core run: refused: %s\n", r->fail);
  else {
    /* the S-CPU's execution-model unit and cost-table hashes (spec 6.8; log text only, in no pinned hash) */
    const ShapeModel *bm = shape_model_find(r->behavior), *tm = shape_model_find(r->timing);
    fprintf(out, "core run: %ld bytes, %s, SRAM %u, execution model %s, cost model %s, interpreter %s, S-CPU unit %016llx, S-CPU cost table %016llx\n", n, map_name(r->cart_type), (unsigned)r->ram_size, r->behavior, r->timing, r->interp,
            (unsigned long long)em_unit_hash(em_exec_unit(EM_DEV_SCPU, bm)), (unsigned long long)em_cost_hash(em_cost_table(EM_DEV_SCPU, tm)));
    for (unsigned d = 0; bm && d < EM_DEV_COUNT; d++) {   /* a device this run has that the execution model borrows (dev_spec.h EmStub): marked and named */
      if (d == EM_DEV_FX3 || (d == EM_DEV_SA1 && r->cart_type != CART_SA1) || (d == EM_DEV_SFX && r->cart_type != CART_SUPERFX) || (d == EM_DEV_CX4 && r->cart_type != CART_CX4) || (d == EM_DEV_DSP1 && r->cart_type != CART_DSP1 && r->cart_type != CART_DSP1_HIROM) || (d == EM_DEV_SDD1 && r->cart_type != CART_SDD1) || (d == EM_DEV_MSU1 && !r->msu1)) continue;   /* boards without these devices */
      const DevExecUnit *u = em_exec_unit((EmDevice)d, bm);
      if (u && u->stub == EM_STUB_BORROWED) fprintf(out, "core run: device %s borrowed from the %s execution model (execution model %s has none of its own)\n", em_device_name((EmDevice)d), u->stub_from, r->behavior);
    }
    if (r->msu1) fprintf(out, "msu1: stream frames %llu hash %016llx ticks %llu\n", (unsigned long long)r->msu1_frames, (unsigned long long)r->msu1_hash, (unsigned long long)r->msu1_ticks);
    fprintf(out, "frames %u clock %llu steps %llu\n", r->frames, (unsigned long long)r->clock, (unsigned long long)r->steps);
    fprintf(out, "frame %016llx wram %016llx ppu %016llx log %016llx entries %llu\n", (unsigned long long)r->frame_hash, (unsigned long long)r->wram_hash,
            (unsigned long long)r->ppu_hash, (unsigned long long)r->log_hash, (unsigned long long)r->log_entries);
    for (unsigned i = 0; i < r->nhead; i++) {
      const QmEntry *e = &r->head[i];
      fprintf(out, "head %u: %llu %llu %02x %06x %u\n", i, (unsigned long long)e->start, (unsigned long long)e->length, (unsigned)e->kind, (unsigned)e->arg, (unsigned)e->reserved);
    }
    if (o.module) {
      fprintf(out, "compiled steps %llu interpreted %llu share %.2f%%\n", (unsigned long long)r->compiled_steps, (unsigned long long)r->interp_steps,
              r->steps ? 100.0 * (double)r->compiled_steps / (double)r->steps : 0.0);
      fprintf(out, "exits");
      for (int i = 1; i < CE_EXIT_COUNT; i++) fprintf(out, " %s=%llu", ce_exit_name(i), (unsigned long long)r->exits[i]);
      fprintf(out, "\nmerged blocks %llu members %llu demoted %llu refused %llu cuts %llu (inside %llu) resumes %llu\n", (unsigned long long)r->blocks,
              (unsigned long long)r->block_members, (unsigned long long)r->demoted, (unsigned long long)r->refused, (unsigned long long)r->block_cuts,
              (unsigned long long)r->cuts_inside, (unsigned long long)r->block_resumes);
    }
    if (o.capture) {
      static const char *const cn[] = { "interrupt", "wait", "ram", "no_entry", "entry_miss", "interp_reason", "other" };
      fprintf(out, "capture %s:", o.capture);
      for (unsigned i = 0; i < sizeof cn / sizeof *cn; i++) fprintf(out, " %s=%llu", cn[i], (unsigned long long)r->capture_classes[i]);
      fprintf(out, "\n");
    }
    if (r->cart_type == CART_SA1)
      fprintf(out, "sa1 instructions %llu clock %llu catch-ups %llu accesses %llu writes-early %llu\n", (unsigned long long)r->sa1_instructions, (unsigned long long)r->sa1_clock,
              (unsigned long long)r->sa1_catch_ups, (unsigned long long)r->sa1_accesses, (unsigned long long)r->sa1_writes_early);
    if (vo.dump_frame)
      fprintf(out, "dump %u %s: %s picture %016llx\n", vo.dump_frame, vo.dump_path, r->dumped > 0 ? "written" : r->dumped < 0 ? "failed" : "not reached",
              (unsigned long long)r->picture_hash);
#ifdef SNESRECOMP_GPU_PPU
    if (gp) {
      gpu_ppu_print_stats(gp, out);
      fprintf(out, "gpu verify: %s fields %u failed %u lines %llu mismatching %llu", gpu == 2 ? "on" : "off", r->drawer_fields, r->drawer_failed,
              (unsigned long long)r->drawer_verify_lines, (unsigned long long)r->drawer_mismatch_lines);
      if (r->drawer_mismatch_lines) fprintf(out, " first field %u line %u x %u software %06x gpu %06x", r->drawer_first_field, r->drawer_first_line, r->drawer_first_x,
                                            (unsigned)r->drawer_first_software, (unsigned)r->drawer_first_drawer);
      fprintf(out, "\n");
      if ((r->drawer_mismatch_lines || r->drawer_failed) && r->ok) { r->ok = 0; snprintf(r->fail, sizeof r->fail, "the GPU PPU's picture differs from the software drawer's, or it could not draw"); }
    }
#endif
    if (!r->ok) fprintf(out, "failed: %s at clock %llu pc %06x\n", r->fail[0] ? r->fail : "frames not reached", (unsigned long long)r->clock, (unsigned)r->pc);
    status = r->ok ? 0 : 1;
  }
  free(r);
  if (dump) fclose(dump);
#ifdef SNESRECOMP_GPU_PPU
  gpu_ppu_destroy(gp);
#endif
  core_run_unload_module(dl);
  return status;
}

static int has_arg(int argc, char **argv, const char *a) { for (int i = 1; i < argc; i++) if (!strcmp(argv[i], a)) return 1; return 0; }

int core_run_if_asked(int argc, char **argv) {
  const int run = has_arg(argc, argv, "--new-core-run");
  if (run && !has_arg(argc, argv, "--headless")) return -1;   /* a session (core_run_session_args) */
  const int asked = run || (getenv("SNESRECOMP_NEW_CORE_ROM") && *getenv("SNESRECOMP_NEW_CORE_ROM"));
  return asked ? core_run_main(argc, argv, stdout) : -1;
}

int core_run_session_args(int *argc, char **argv, CoreRunHostArgs *a) {
  memset(a, 0, sizeof *a);
  if (!has_arg(*argc, argv, "--new-core-run") || has_arg(*argc, argv, "--headless")) return 0;
  int n = 1;
  for (int i = 1; i < *argc; i++) {
    if (!strcmp(argv[i], "--new-core-run")) continue;
    if (!strcmp(argv[i], "--model") && i + 1 < *argc) a->model = argv[++i];
    else if (!strcmp(argv[i], "--exec-model") && i + 1 < *argc) a->exec_model = argv[++i];
    else if (!strcmp(argv[i], "--cost-model") && i + 1 < *argc) a->cost_model = argv[++i];
    else if (!strcmp(argv[i], "--module") && i + 1 < *argc) a->module = argv[++i];
    else if (!strcmp(argv[i], "--ports") && i + 2 < *argc) { a->port[0] = argv[++i]; a->port[1] = argv[++i]; }
    else if (!strcmp(argv[i], "--blocks") && i + 1 < *argc) a->merged = atoi(argv[++i]) != 0;
    else argv[n++] = argv[i];
  }
  if (n < *argc) argv[n] = NULL;
  *argc = n;
  return 1;
}
#else
typedef int core_run_disabled;
#endif
