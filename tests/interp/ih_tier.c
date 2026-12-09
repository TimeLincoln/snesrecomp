/* ih_tier.c: see ih_tier.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ih_tier.h"

void ih_trace_free(IhTrace *t) { free(t->entry); free(t->bus); free(t->point); memset(t, 0, sizeof *t); }

static int interp_run(const IhTierBackend *self, const IhProgram *p, IhTrace *out) {
  (void)self;
  memset(out, 0, sizeof *out);
  Ih *h = ih_new(p->behavior, p->timing);
  if (!h) { snprintf(out->err, sizeof out->err, "cannot make the pair: %s", ih_new_error()); return 0; }
  ih_reset(h);
  ih_mem_background(h, p->bg_fill ? IH_BG_FILL : IH_BG_HASH, p->bg);
  ih_load(h, p->load_addr, p->code, p->ncode);
  ih_set_regs(h, &p->regs); ih_set_fast(h, p->fast);
  for (unsigned i = 0; i < p->nev; i++) {
    switch (p->ev[i].kind) {
    case IH_EVT_IRQ: ih_script_irq(h, p->ev[i].due, 1); break;
    case IH_EVT_NMI: ih_script_nmi(h, p->ev[i].due, 1); break;
    case IH_EVT_REFRESH: ih_script_halt(h, IH_HALT_REFRESH, p->ev[i].due, 0); break;
    case IH_EVT_HDMA: ih_script_halt(h, IH_HALT_HDMA_LINE, p->ev[i].due, 8); break;
    }
  }
  ih_run(h, p->nsteps);
  snprintf(out->err, sizeof out->err, "%s", ih_error(h));
  out->nentry = ih_nentries(h); out->entry = malloc((out->nentry + 1) * sizeof *out->entry); memcpy(out->entry, ih_entries(h), out->nentry * sizeof *out->entry);
  out->nbus = ih_nbus(h); out->bus = malloc((out->nbus + 1) * sizeof *out->bus); memcpy(out->bus, ih_bus(h), out->nbus * sizeof *out->bus);
  out->npoint = ih_nsteps(h) + 1; out->point = malloc(out->npoint * sizeof *out->point);
  for (unsigned i = 0; i < out->npoint; i++) out->point[i] = *ih_point(h, i);
  ih_free(h);
  return 1;
}
static const IhTierBackend k_interpreted = { "interpreted", 0, interp_run };
const IhTierBackend *ih_backend_interpreted(void) { return &k_interpreted; }

int ih_tier_compare(const IhTrace *a, const IhTrace *b, IhDiff *d) {
  memset(d, 0, sizeof *d);
#define DIFF(...) do { d->differs = 1; snprintf(d->what, sizeof d->what, __VA_ARGS__); return 1; } while (0)
  if (strcmp(a->err, b->err)) DIFF("core failure differs: \"%s\" vs \"%s\"", a->err, b->err);
  const unsigned n = a->nentry < b->nentry ? a->nentry : b->nentry;
  for (unsigned i = 0; i < n; i++) {
    const IhEntry *x = &a->entry[i], *y = &b->entry[i];
    d->entry = i;
    if (x->start != y->start) DIFF("entry %u start %llu vs %llu", i, (unsigned long long)x->start, (unsigned long long)y->start);
    if (x->length != y->length) DIFF("entry %u length %llu vs %llu", i, (unsigned long long)x->length, (unsigned long long)y->length);
    if (x->addr != y->addr) DIFF("entry %u address %06x vs %06x", i, x->addr, y->addr);
    if (x->type != y->type) DIFF("entry %u access type %u vs %u", i, x->type, y->type);
    if (x->event != y->event || x->kind != y->kind) DIFF("entry %u kind %u/%u vs %u/%u", i, x->event, x->kind, y->event, y->kind);
  }
  if (a->nentry != b->nentry) { d->entry = n; DIFF("log has %u entries vs %u", a->nentry, b->nentry); }
  const unsigned nb = a->nbus < b->nbus ? a->nbus : b->nbus;
  for (unsigned i = 0; i < nb; i++) {
    d->entry = i;
    if (a->bus[i].type != b->bus[i].type || a->bus[i].addr != b->bus[i].addr) DIFF("bus access %u %u %06x vs %u %06x", i, a->bus[i].type, a->bus[i].addr, b->bus[i].type, b->bus[i].addr);
    if (a->bus[i].value != b->bus[i].value) DIFF("bus access %u value %02x vs %02x", i, a->bus[i].value, b->bus[i].value);
  }
  if (a->nbus != b->nbus) { d->entry = nb; DIFF("bus has %u accesses vs %u", a->nbus, b->nbus); }
  const unsigned np = a->npoint < b->npoint ? a->npoint : b->npoint;
  for (unsigned i = 0; i < np; i++) {
    const IhPoint *x = &a->point[i], *y = &b->point[i];
    d->point = i;
#define REG(f) if (x->regs.f != y->regs.f) DIFF("edge %u register " #f " %x vs %x", i, (unsigned)x->regs.f, (unsigned)y->regs.f);
    REG(a) REG(x) REG(y) REG(sp) REG(pc) REG(dp) REG(k) REG(db) REG(c) REG(z) REG(v) REG(n) REG(i) REG(d) REG(xf) REG(mf) REG(e)
#undef REG
    if (x->clock != y->clock) DIFF("edge %u clock %llu vs %llu", i, (unsigned long long)x->clock, (unsigned long long)y->clock);
    if (x->nentries != y->nentries || x->nbus != y->nbus) DIFF("edge %u logged %u/%u entries/accesses vs %u/%u", i, x->nentries, x->nbus, y->nentries, y->nbus);
    if (x->key != y->key || x->extras != y->extras || x->variant != y->variant) DIFF("edge %u shape entry %x+%x v%u vs %x+%x v%u", i, x->key, x->extras, x->variant, y->key, y->extras, y->variant);
    if (x->pc24 != y->pc24 || x->irq_wanted != y->irq_wanted || x->nmi_wanted != y->nmi_wanted) DIFF("edge %u instruction at %06x lines %u%u vs %06x lines %u%u", i, x->pc24, x->irq_wanted, x->nmi_wanted, y->pc24, y->irq_wanted, y->nmi_wanted);
  }
  if (a->npoint != b->npoint) { d->point = np; DIFF("%u instruction edges vs %u", a->npoint, b->npoint); }
#undef DIFF
  return 0;
}

/* field by field: IhRegs has padding (bool members), whose bytes are whatever the stack held where a point was recorded */
static int regs_equal(const IhRegs *p, const IhRegs *q) {
  return p->a == q->a && p->x == q->x && p->y == q->y && p->sp == q->sp && p->pc == q->pc && p->dp == q->dp && p->k == q->k && p->db == q->db &&
         p->c == q->c && p->z == q->z && p->v == q->v && p->n == q->n && p->i == q->i && p->d == q->d && p->xf == q->xf && p->mf == q->mf && p->e == q->e;
}
int ih_tier_compare_spans(const IhTrace *a, const IhTrace *b, IhDiff *d) {
  memset(d, 0, sizeof *d);
#define DIFF(...) do { d->differs = 1; snprintf(d->what, sizeof d->what, __VA_ARGS__); return 1; } while (0)
  if (strcmp(a->err, b->err)) DIFF("core failure differs: \"%s\" vs \"%s\"", a->err, b->err);
  const unsigned nb = a->nbus < b->nbus ? a->nbus : b->nbus;
  for (unsigned i = 0; i < nb; i++) {
    d->entry = i;
    if (a->bus[i].type != b->bus[i].type || a->bus[i].addr != b->bus[i].addr || a->bus[i].value != b->bus[i].value)
      DIFF("bus access %u %u %06x=%02x vs %u %06x=%02x", i, a->bus[i].type, a->bus[i].addr, a->bus[i].value, b->bus[i].type, b->bus[i].addr, b->bus[i].value);
  }
  if (a->nbus != b->nbus) DIFF("bus has %u accesses vs %u", a->nbus, b->nbus);
  const unsigned np = a->npoint < b->npoint ? a->npoint : b->npoint;
  for (unsigned i = 0; i < np; i++) {
    const IhPoint *x = &a->point[i], *y = &b->point[i];
    d->point = i;
    if (!regs_equal(&x->regs, &y->regs)) DIFF("edge %u registers differ (pc %04x vs %04x, a %04x vs %04x)", i, x->regs.pc, y->regs.pc, x->regs.a, y->regs.a);
    if (x->pc24 != y->pc24 || x->irq_wanted != y->irq_wanted || x->nmi_wanted != y->nmi_wanted) DIFF("edge %u instruction at %06x lines %u%u vs %06x lines %u%u", i, x->pc24, x->irq_wanted, x->nmi_wanted, y->pc24, y->irq_wanted, y->nmi_wanted);
    if (!y->partial && x->clock != y->clock) DIFF("edge %u (published) clock %llu vs %llu", i, (unsigned long long)x->clock, (unsigned long long)y->clock);
  }
  if (a->npoint != b->npoint) DIFF("%u instruction edges vs %u", a->npoint, b->npoint);
  unsigned ia = 0, ib = 0; uint64_t ca = 0, cb = 0, ea = 0, eb = 0;
  for (;;) {
    while (ia < a->nentry && !a->entry[ia].event) { ca += a->entry[ia].length; ia++; }
    while (ib < b->nentry && !b->entry[ib].event) { cb += b->entry[ib].length; ib++; }
    if (ia >= a->nentry || ib >= b->nentry) break;
    const IhEntry *x = &a->entry[ia], *y = &b->entry[ib];
    d->entry = ia;
    if (x->start != y->start || x->length != y->length || x->kind != y->kind)
      DIFF("event entry %u: %llu+%llu kind %u vs %llu+%llu kind %u", ia, (unsigned long long)x->start, (unsigned long long)x->length, x->kind, (unsigned long long)y->start, (unsigned long long)y->length, y->kind);
    ia++; ib++;
  }
  if (ia < a->nentry || ib < b->nentry) DIFF("event entries: one log has more");
  for (unsigned i = 0; i < a->nentry; i++) if (a->entry[i].start + a->entry[i].length > ea) ea = a->entry[i].start + a->entry[i].length;
  for (unsigned i = 0; i < b->nentry; i++) if (b->entry[i].start + b->entry[i].length > eb) eb = b->entry[i].start + b->entry[i].length;
  if (ea != eb) DIFF("log ends at %llu vs %llu", (unsigned long long)ea, (unsigned long long)eb);
  if (ca != cb) DIFF("instruction time %llu vs %llu", (unsigned long long)ca, (unsigned long long)cb);
#undef DIFF
  return 0;
}

/* ---- planted differences ---- */
static const char *const k_plant_names[IH_PLANT_COUNT] = { "none", "a cycle one clock longer", "a cycle starting one clock late", "a wrong bus address", "a wrong access type",
  "a dropped cycle", "an extra cycle", "a wrong register", "a wrong flag", "a wrong clock at an edge", "a wrong value on the bus", "a wrong idleIRQ variant flag" };
const char *ih_plant_name(IhPlantKind k) { return k < IH_PLANT_COUNT ? k_plant_names[k] : "?"; }
static int planted_run(const IhTierBackend *self, const IhProgram *prog, IhTrace *out) {
  const IhPlanted *p = (const IhPlanted *)self;
  const int ok = p->inner->run(p->inner, prog, out);
  if (!ok || !out->nentry) return ok;
  const unsigned ie = p->index < out->nentry ? p->index : out->nentry - 1;
  const unsigned ip = p->index < out->npoint ? p->index : out->npoint - 1;
  const unsigned ib = out->nbus ? (p->index < out->nbus ? p->index : out->nbus - 1) : 0;
  switch (p->kind) {
  case IH_PLANT_LENGTH: out->entry[ie].length++; break;
  case IH_PLANT_START: out->entry[ie].start++; break;
  case IH_PLANT_ADDR: out->entry[ie].addr ^= 1; break;
  case IH_PLANT_TYPE: out->entry[ie].type = out->entry[ie].type == IH_EV_I ? IH_EV_R : IH_EV_I; break;
  case IH_PLANT_DROP: memmove(&out->entry[ie], &out->entry[ie + 1], (out->nentry - ie - 1) * sizeof *out->entry); out->nentry--; break;
  case IH_PLANT_EXTRA: out->entry = realloc(out->entry, (out->nentry + 1) * sizeof *out->entry);
                       memmove(&out->entry[ie + 1], &out->entry[ie], (out->nentry - ie) * sizeof *out->entry); out->nentry++; break;
  case IH_PLANT_REG: out->point[ip].regs.a ^= 0x100; break;
  case IH_PLANT_FLAG: out->point[ip].regs.z = !out->point[ip].regs.z; break;
  case IH_PLANT_POINT_CLOCK: out->point[ip].clock++; break;
  case IH_PLANT_BUSVALUE: if (out->nbus) out->bus[ib].value ^= 0x80; break;
  case IH_PLANT_VARIANT: out->point[ip].variant = !out->point[ip].variant; break;
  default: break;
  }
  return ok;
}
void ih_plant(IhPlanted *p, const IhTierBackend *inner, IhPlantKind kind, unsigned index) {
  p->base = (IhTierBackend){ "planted", inner->is_stub, planted_run }; p->inner = inner; p->kind = kind; p->index = index;
}
