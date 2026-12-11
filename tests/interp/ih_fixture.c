/* ih_fixture.c: see ih_fixture.h. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "behavior_variant.h"
#include "ih_fixture.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }   /* the runner's hook, not part of the harness */

#define IH_MAX_EVENTS 64
typedef struct MemSlot { uint32_t key; uint8_t val, used; } MemSlot;

struct Ih {
  CoreSched s;
  CoreScpu c;
  CoreBus bus;
  const ShapeModel *behavior, *timing;
  /* synthetic memory */
  MemSlot *slot; size_t cap, n;
  int bg_mode; uint32_t bg;
  /* recordings */
  IhEntry *ent; size_t nent, entcap, ent_conv;   /* converted log entries (ent_conv: how many log entries have been converted) */
  IhBus *rec; size_t nrec, reccap;
  IhPoint *pt; size_t npt, ptcap;
  uint32_t *step_first; size_t nstep_first;
  /* scripted events */
  CoreInterruptEvent irq[IH_MAX_EVENTS]; unsigned nirq;
  CoreHaltEvent halt[IH_MAX_EVENTS]; unsigned nhalt;
  /* a step made by another tier (ih_step_begin / ih_step_end) */
  uint32_t step_pc24; unsigned step_nerr;
};

/* ---- failure handler: the core's fail hook records instead of aborting ---- */
static char g_err[256]; static unsigned g_nerr;
static void on_fail(const char *msg) { snprintf(g_err, sizeof g_err, "%s", msg); g_nerr++; }
static void on_info(const char *msg) { (void)msg; }
static char g_new_err[400];
const char *ih_new_error(void) { return g_new_err; }

/* ---- memory ---- */
static uint8_t bg_byte(const Ih *h, uint32_t a) {
  if (h->bg_mode == IH_BG_FILL) return (uint8_t)h->bg;
  uint32_t x = (a + h->bg) * 2654435761u; x ^= x >> 15; x *= 2246822519u; x ^= x >> 13;
  return (uint8_t)x;
}
static MemSlot *find(const Ih *h, uint32_t a, int create) {
  if (!h->cap) return NULL;
  size_t i = (a * 2654435761u) & (h->cap - 1);
  for (;;) {
    MemSlot *s = &h->slot[i];
    if (!s->used) return create ? s : NULL;
    if (s->key == a) return s;
    i = (i + 1) & (h->cap - 1);
  }
}
static void mem_put(Ih *h, uint32_t a, uint8_t v) {
  a &= 0xffffffu;
  if ((h->n + 1) * 2 > h->cap) {
    MemSlot *old = h->slot; const size_t oc = h->cap;
    h->cap = oc ? oc * 2 : 1024; h->slot = calloc(h->cap, sizeof *h->slot); h->n = 0;
    for (size_t i = 0; i < oc; i++) if (old[i].used) { MemSlot *s = find(h, old[i].key, 1); *s = old[i]; h->n++; }
    free(old);
  }
  MemSlot *s = find(h, a, 1);
  if (!s->used) { s->used = 1; s->key = a; h->n++; }
  s->val = v;
}
static uint8_t mem_get(const Ih *h, uint32_t a) {
  a &= 0xffffffu;
  const MemSlot *s = find(h, a, 0);
  return s ? s->val : bg_byte(h, a);
}
static void rec_add(Ih *h, uint8_t type, uint32_t a, uint8_t v) {
  if (h->nrec == h->reccap) { h->reccap = h->reccap ? h->reccap * 2 : 4096; h->rec = realloc(h->rec, h->reccap * sizeof *h->rec); }
  h->rec[h->nrec++] = (IhBus){ type, a & 0xffffffu, v };
}
static uint8_t bus_read(void *ctx, uint32_t a) { Ih *h = ctx; const uint8_t v = mem_get(h, a); rec_add(h, IH_EV_R, a, v); return v; }
static void bus_write(void *ctx, uint32_t a, uint8_t v) { Ih *h = ctx; mem_put(h, a, v); rec_add(h, IH_EV_W, a, v); }
static bool bus_peek(void *ctx, uint32_t a, uint8_t *out) { *out = mem_get(ctx, a); return true; }

/* ---- construction ---- */
Ih *ih_new(const char *behavior, const char *timing) {
  g_new_err[0] = 0;
  shape_models_register_builtins();
  if (!behavior) behavior = "bsnes";
  if (!timing) timing = "bsnes";
  const ShapeModel *bm = shape_model_find(behavior), *tm = shape_model_find(timing);
  if (!bm || !tm) { snprintf(g_new_err, sizeof g_new_err, "unknown model \"%s\"", bm ? timing : behavior); return NULL; }
  Ih *h = calloc(1, sizeof *h);
  if (!h) return NULL;
  /* the resolver the runner uses: the axis switches, then core_scpu_init with no model (the selected pair). The previous values are restored. */
  char *sb = getenv("SNESRECOMP_EXEC_MODEL"), *st = getenv("SNESRECOMP_COST_MODEL"), *sr = getenv("SNESRECOMP_TIMING_REF");
  char *kb = sb ? strdup(sb) : NULL, *kt = st ? strdup(st) : NULL, *kr = sr ? strdup(sr) : NULL;
  setenv("SNESRECOMP_EXEC_MODEL", behavior, 1); setenv("SNESRECOMP_COST_MODEL", timing, 1); unsetenv("SNESRECOMP_TIMING_REF");
  shape_model_select(NULL);
  h->bus = (CoreBus){ h, bus_read, bus_write, bus_peek };
  core_set_fail_handler(on_fail); core_set_info_handler(on_info);
  const int ok = core_scpu_init(&h->c, &h->bus, NULL);
  if (kb) setenv("SNESRECOMP_EXEC_MODEL", kb, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  if (kt) setenv("SNESRECOMP_COST_MODEL", kt, 1); else unsetenv("SNESRECOMP_COST_MODEL");
  if (kr) setenv("SNESRECOMP_TIMING_REF", kr, 1); else unsetenv("SNESRECOMP_TIMING_REF");
  free(kb); free(kt); free(kr);
  if (!ok) { snprintf(g_new_err, sizeof g_new_err, "core_scpu_init failed for behavior=%s timing=%s: %s", behavior, timing, g_err); free(h); return NULL; }
  h->behavior = bm; h->timing = h->c.model;
  ih_reset(h);
  return h;
}
void ih_free(Ih *h) {
  if (!h) return;
  core_scpu_free(&h->c);
  free(h->slot); free(h->ent); free(h->rec); free(h->pt); free(h->step_first); free(h);
}
const char *ih_behavior(const Ih *h) { return h->behavior->name; }
const char *ih_timing(const Ih *h) { return h->timing->name; }
const char *ih_error(const Ih *h) { (void)h; return g_nerr ? g_err : ""; }

int ih_have_mesence_behavior(void) { return BV_HAVE_MESENCE; }   /* the engine's rows and variant are in this build (a build pinned to bsnes has none) */

void ih_reset(Ih *h) {
  memset(h->slot, 0, h->cap * sizeof *h->slot); h->n = 0;
  h->bg_mode = IH_BG_HASH; h->bg = 0;
  h->nent = h->ent_conv = 0; h->nrec = 0; h->npt = 0; h->nirq = h->nhalt = 0;
  g_nerr = 0; g_err[0] = 0;
  core_log_restart(&h->c.log, 0);
  core_sched_init(&h->s); core_sched_add(&h->s, &h->c.part, &h->c.log);
  h->c.prev_cycle_len = 0; h->c.idle_armed = 0; h->c.variant = 0; h->c.fast = 0; h->c.rec.n = 0;
  Interp816 *cpu = h->c.cpu;
  cpu->irqWanted = cpu->nmiWanted = false; cpu->waiting = cpu->stopped = false; cpu->irqSample = 0;
  IhRegs r = { 0 }; r.e = true; r.mf = r.xf = true; r.sp = 0x1ff; r.k = 0x80; r.pc = 0x8000;
  ih_set_regs(h, &r);
}
void ih_mem_background(Ih *h, int mode, uint32_t seed_or_byte) { h->bg_mode = mode; h->bg = seed_or_byte; }
void ih_poke(Ih *h, uint32_t a, uint8_t v) { mem_put(h, a, v); }
void ih_load(Ih *h, uint32_t a, const uint8_t *b, unsigned n) { for (unsigned i = 0; i < n; i++) mem_put(h, a + i, b[i]); }
uint8_t ih_peek(const Ih *h, uint32_t a) { return mem_get(h, a); }

/* ---- state ---- */
static void snap(Ih *h, uint32_t pc24) {
  if (h->npt == h->ptcap) { h->ptcap = h->ptcap ? h->ptcap * 2 : 1024; h->pt = realloc(h->pt, h->ptcap * sizeof *h->pt); }
  IhPoint *p = &h->pt[h->npt++];
  p->regs = ih_regs(h); p->clock = core_log_clock(&h->c.log); p->nentries = (unsigned)h->c.log.count; p->nbus = (unsigned)h->nrec;
  p->pc24 = pc24; p->key = h->c.last_key; p->extras = h->c.last_extras; p->variant = h->c.variant;
  p->irq_wanted = h->c.cpu->irqWanted; p->nmi_wanted = h->c.cpu->nmiWanted; p->partial = 0;
}
IhRegs ih_regs(const Ih *h) {
  const Interp816 *c = h->c.cpu;
  return (IhRegs){ c->a, c->x, c->y, c->sp, c->pc, c->dp, c->k, c->db, c->c, c->z, c->v, c->n, c->i, c->d, c->xf, c->mf, c->e };
}
void ih_set_regs(Ih *h, const IhRegs *r) {
  Interp816 *c = h->c.cpu;
  c->a = r->a; c->x = r->x; c->y = r->y; c->sp = r->sp; c->pc = r->pc; c->dp = r->dp; c->k = r->k; c->db = r->db;
  c->c = r->c; c->z = r->z; c->v = r->v; c->n = r->n; c->i = r->i; c->d = r->d; c->xf = r->xf; c->mf = r->mf; c->e = r->e;
  h->npt = 0; snap(h, 0);   /* point 0 */
  h->npt = 1;
}
void ih_set_fast(Ih *h, int f) { h->c.fast = f != 0; }
void ih_line_irq(Ih *h, int level) { h->c.cpu->irqWanted = level != 0; h->pt[0].irq_wanted = (uint8_t)(level != 0); }
void ih_line_nmi(Ih *h, int level) { h->c.cpu->nmiWanted = level != 0; h->pt[0].nmi_wanted = (uint8_t)(level != 0); }

int ih_script_irq(Ih *h, uint64_t due, int level) {
  if (h->nirq >= IH_MAX_EVENTS) return 0;
  CoreInterruptEvent *e = &h->irq[h->nirq++];
  core_scpu_irq_init(e, &h->c, QM_EVENT_IRQ, due, (uint8_t)(level != 0));
  return core_sched_schedule(&h->s, &e->irq.ev);
}
int ih_script_nmi(Ih *h, uint64_t due, int level) {
  if (h->nirq >= IH_MAX_EVENTS) return 0;
  CoreInterruptEvent *e = &h->irq[h->nirq++];
  core_scpu_irq_init(e, &h->c, QM_EVENT_NMI, due, (uint8_t)(level != 0));
  return core_sched_schedule(&h->s, &e->irq.ev);
}
int ih_script_halt(Ih *h, IhHalt kind, uint64_t due, unsigned work) {
  if (h->nhalt >= IH_MAX_EVENTS) return 0;
  CoreHaltEvent *e = &h->halt[h->nhalt++];
  switch (kind) {
  case IH_HALT_REFRESH: core_halt_init(e, QM_EVENT_HALT_REFRESH, &h->c.part, due, 0, HALT_ROLE_REFRESH, 0); break;
  case IH_HALT_HDMA_LINE: core_halt_init(e, QM_EVENT_HALT_HDMA, &h->c.part, due, 0, HALT_ROLE_HDMA_LINE, work); break;
  case IH_HALT_HDMA_INIT: core_halt_init(e, QM_EVENT_HALT_HDMA, &h->c.part, due, 0, HALT_ROLE_HDMA_INIT, work); break;
  case IH_HALT_DMA: core_halt_init(e, QM_EVENT_HALT_DMA, &h->c.part, due, 0, HALT_ROLE_DMA_START, work); break;
  }
  core_halt_lock_from_model(e, h->timing);
  return core_sched_schedule(&h->s, &e->h.ev);
}

/* ---- running ---- */
static void convert_new(Ih *h) {
  const CoreLog *l = &h->c.log;
  for (size_t i = h->ent_conv; i < l->count; i++) {
    const QmEntry *e = &l->e[i];
    if (h->nent == h->entcap) { h->entcap = h->entcap ? h->entcap * 2 : 4096; h->ent = realloc(h->ent, h->entcap * sizeof *h->ent); }
    IhEntry *o = &h->ent[h->nent++];
    o->start = e->start; o->length = e->length; o->addr = e->arg; o->kind = (uint16_t)e->kind;
    o->event = e->kind >= QM_EVENT_FIRST; o->type = o->event ? 0 : (uint8_t)e->reserved; o->step = (uint32_t)(h->npt - 1);
  }
  h->ent_conv = l->count;
}
void ih_step_begin(Ih *h) {
  h->step_nerr = g_nerr;
  const uint32_t first = (uint32_t)h->c.log.count;
  if (h->npt > h->nstep_first) { h->nstep_first = h->npt + 1024; h->step_first = realloc(h->step_first, h->nstep_first * sizeof *h->step_first); }
  h->step_first[h->npt - 1] = first;
  h->step_pc24 = ((uint32_t)h->c.cpu->k << 16) | h->c.cpu->pc;
}
int ih_step_end(Ih *h) {
  convert_new(h);
  snap(h, h->step_pc24);
  return g_nerr == h->step_nerr;
}
int ih_step(Ih *h) {
  ih_step_begin(h);
  core_scpu_step(&h->s, &h->s.member[0], &h->c);
  return ih_step_end(h);
}
CoreSched *ih_sched(Ih *h) { return &h->s; }
CoreScpu *ih_scpu(Ih *h) { return &h->c; }
CoreMember *ih_member(Ih *h) { return &h->s.member[0]; }
void ih_sync_log(Ih *h) { convert_new(h); }
void ih_mark_partial(Ih *h) { if (h->npt) h->pt[h->npt - 1].partial = 1; }
int ih_run(Ih *h, unsigned n) { for (unsigned i = 0; i < n; i++) if (!ih_step(h)) return 0; return 1; }
int ih_run_until(Ih *h, uint64_t clock) { while (core_log_clock(&h->c.log) < clock) if (!ih_step(h)) return 0; return 1; }

unsigned ih_nentries(const Ih *h) { return (unsigned)h->nent; }
const IhEntry *ih_entries(const Ih *h) { return h->ent; }
unsigned ih_nbus(const Ih *h) { return (unsigned)h->nrec; }
const IhBus *ih_bus(const Ih *h) { return h->rec; }
unsigned ih_nsteps(const Ih *h) { return (unsigned)(h->npt - 1); }
const IhPoint *ih_point(const Ih *h, unsigned i) { return i < h->npt ? &h->pt[i] : NULL; }
uint64_t ih_clock(const Ih *h) { return core_log_clock(&h->c.log); }
unsigned ih_step_first_entry(const Ih *h, unsigned step) { return step + 1 < h->npt ? (unsigned)h->step_first[step] : (unsigned)h->nent; }
