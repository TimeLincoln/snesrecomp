/* See shape65.h. */
#include "shape65.h"
#include "interp816.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const S65Extra s65_extras[3] = {
  { "DL", S65_X_DL, true, "D.l != 0: an extra internal cycle on every direct page mode" },
  { "CROSS", S65_X_CROSS, true, "index page cross on abs,X / abs,Y / (dp),Y reads (and any read when the index is 16-bit: then static)" },
  { "TAKEN", S65_X_TAKEN, true, "conditional branch taken (BRA is always taken: its own shape); static when the compiler resolved the branch" },
};

#define NINSN (256u * AOT_MODES * S65_X_COUNT)
#define NIDXV (NINSN + (S65_CLS_COUNT - 1u) * AOT_MODES)   /* the idleIRQ variants (extra S65_X_IRQ): one entry per opcode and mode */
#define NIDX (NIDXV + 256u * AOT_MODES)

/* The dense index of a key. The S65_X_IRQ bit selects the variant region (an entry per opcode and mode; for an opcode without the variant it holds
 * the plain shape: sid_of drops the bit for those). */
static unsigned s65_index(uint32_t key, unsigned extras) {
  const unsigned op = key & 0xff, mode = (key >> 8) & 7, cls = (key >> 11) & 7, xs = ((key >> 16) & 15) | extras;
  if (mode >= AOT_MODES || cls >= S65_CLS_COUNT) return ~0u;
  if (cls == S65_CLS_INSN) {
    if (xs & S65_X_IRQ) return NIDXV + op * AOT_MODES + mode;
    return (op * AOT_MODES + mode) * S65_X_COUNT + (xs & 7);
  }
  return NINSN + (cls - 1) * AOT_MODES + mode;
}

struct Shape65Base {
  uint16_t index[NIDX];
  S65Shape *shapes; unsigned nshapes;
  uint8_t mask[256][AOT_MODES];
  uint8_t irq_inside[256][AOT_MODES], irq_end[256][AOT_MODES], irq_idle_read[256][AOT_MODES];
  int8_t irq_idle_cycle[256][AOT_MODES];   /* the cycle of the variant that reads PC (-1: none) */
  unsigned cap;                            /* capacity of `shapes` (private copies) */
};
static Shape65Base *s_base;   /* shared by every model's table */

struct Shape65Table {
  const ShapeModel *model;      /* the TIMING model: bus rows, cut rules */
  const ShapeModel *behavior;   /* the BEHAVIOR model: the access sequences (overrides); == model for a pure pair */
  bool mixed;                   /* behavior != timing */
  const Shape65Base *base;
  Shape65Base *own;          /* the private copy a model with overrides builds on (base points at it); NULL: the shared base */
  const QmEdge **edges;      /* per shape id (interned lists) */
  uint16_t *nedges;
  uint32_t *len;             /* nominal length per shape id */
  uint64_t hash;
  unsigned nlists;
  QmShapeTable desc;
};

/* ---- the probe bus ---- */
enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t type, grp, hi; uint32_t addr; } Ev;
typedef struct Pr {
  Ev ev[64]; unsigned n; bool overflow;
  int pending; bool hi_first;
  uint8_t code[4]; uint32_t pc;
  Interp816 *cpu;
  int raise_at; bool raise_irq, raise_nmi;
  unsigned halts;
  uint8_t mem_a, mem_b;      /* the bytes unknown memory reads back (even/odd address) */
} Pr;
#define PPC 0x9000u
#define PPB 0x80u
#define PSP 0x1f0u

static void pr_add(Pr *p, uint8_t type, uint32_t adr) {
  if ((int)p->n == p->raise_at) { if (p->raise_irq) p->cpu->irqWanted = true; if (p->raise_nmi) p->cpu->nmiWanted = true; p->halts++; }
  if (p->n >= 64) { p->overflow = true; return; }
  Ev *e = &p->ev[p->n++];
  e->type = type; e->addr = adr; e->grp = 0; e->hi = 0;
  if (type != EV_I && p->pending > 0) {
    e->grp = (uint8_t)(3 - p->pending);
    e->hi = (e->grp == 2 ? !p->hi_first : p->hi_first) ? 1 : 0;
    p->pending--;
  }
}
static uint8_t pr_read(void *m, uint32_t adr) {
  Pr *p = m; pr_add(p, EV_R, adr);
  if ((adr >> 16) == PPB && ((adr - p->pc) & 0xffffu) < 4u) return p->code[(adr - p->pc) & 3u];
  return (adr & 1u) ? p->mem_b : p->mem_a;
}
static void pr_write(void *m, uint32_t adr, uint8_t v) { (void)v; pr_add(m, EV_W, adr); }
static void pr_idle(void *m) { pr_add(m, EV_I, 0); }
static bool pr_rw(void *m, uint32_t l, uint32_t h, uint16_t *o) { Pr *p = m; (void)l; (void)h; (void)o; p->pending = 2; p->hi_first = false; return false; }
static bool pr_ww(void *m, uint32_t l, uint32_t h, uint16_t v, bool rev) { Pr *p = m; (void)l; (void)h; (void)v; p->pending = 2; p->hi_first = rev; return false; }

typedef struct St {
  bool dl, idx;            /* D.l != 0; index 2 (crosses a page on the probe pointers) */
  unsigned flags;          /* N V Z C */
  uint16_t pc; uint8_t code1;
  uint16_t a, sp; uint8_t db, mem_a, mem_b;
  bool use_run, irq, nmi, waiting, stopped, iflag;
} St;
static St st_base(void) {
  St s; memset(&s, 0, sizeof s);
  s.pc = PPC; s.code1 = 0xfe; s.a = 0x1234; s.sp = PSP; s.db = 0x40; s.mem_a = 0xfe; s.mem_b = 0x12;
  return s;
}
/* Run one opcode (or the interrupt entry / idle) once; returns the interpreter's cycle count. */
static int pr_run(Interp816 *cpu, Pr *p, unsigned op, unsigned mode, const St *s, int raise_at, bool raise_irq, bool raise_nmi) {
  memset(p, 0, sizeof *p);
  p->code[0] = (uint8_t)op; p->code[1] = s->code1; p->code[2] = 0x12; p->code[3] = 0x41;
  p->mem_a = s->mem_a; p->mem_b = s->mem_b; p->pc = s->pc;
  p->cpu = cpu; p->raise_at = raise_at; p->raise_irq = raise_irq; p->raise_nmi = raise_nmi;
  const Interp816Ops *ops = cpu->ops;   /* the variant interp816 picks on first use is kept across the clears: the environment is read once per CPU, not once per probe */
  memset(cpu, 0, sizeof *cpu);
  cpu->ops = ops;
  cpu->mem = p; cpu->read = pr_read; cpu->write = pr_write; cpu->idle = pr_idle; cpu->read_word = pr_rw; cpu->write_word = pr_ww;
  cpu->brkHookEnabled = false;
  cpu->e = mode == 0; cpu->mf = mode <= 2; cpu->xf = mode == 0 || mode == 1 || mode == 3;
  cpu->a = s->a; cpu->x = cpu->y = s->idx ? 2 : 0;
  cpu->sp = s->sp; cpu->pc = s->pc; cpu->k = PPB; cpu->db = s->db; cpu->dp = s->dl ? 2 : 0;
  cpu->n = s->flags & 1; cpu->v = (s->flags >> 1) & 1; cpu->z = (s->flags >> 2) & 1; cpu->c = (s->flags >> 3) & 1;
  cpu->i = s->iflag;
  cpu->irqWanted = s->irq; cpu->nmiWanted = s->nmi; cpu->waiting = s->waiting; cpu->stopped = s->stopped;
  return s->use_run ? interp816_runOpcode(cpu) : interp816_replayOpcode(cpu);
}
static uint64_t pr_fp(const Pr *p) {   /* the bus sequence's types, in order */
  uint64_t h = 1469598103934665603ull;
  for (unsigned i = 0; i < p->n; i++) { h ^= p->ev[i].type + 1u; h *= 1099511628211ull; }
  h ^= p->n; h *= 1099511628211ull;
  return h;
}
static uint64_t shape_fp(const AotShape *s) {
  uint64_t h = 1469598103934665603ull;
  for (unsigned i = 0; i < s->n; i++) {
    const unsigned k = s->c[i].kind;
    const unsigned t = k == AOT_CY_INTERNAL ? EV_I : (k == AOT_CY_DATA_WRITE || k == AOT_CY_STACK_WRITE) ? EV_W : EV_R;
    h ^= t + 1u; h *= 1099511628211ull;
  }
  h ^= s->n; h *= 1099511628211ull;
  return h;
}

static bool in_fetch(uint32_t a) { return (a >> 16) == PPB && ((a - PPC) & 0xffffu) < 4u; }
static bool in_stack(uint32_t a) { return a >= PSP - 4u && a <= PSP + 4u; }
/* Classify a probe run's events as a shape (same rules as aot_cycle_shapes' probe). */
static bool pr_shape(const Pr *p, AotShape *out) {
  if (p->overflow || p->n > AOT_SHAPE_MAX_CYCLES) return false;
  memset(out, 0, sizeof *out);
  unsigned nd = 0, ns = 0;
  for (unsigned i = 0; i < p->n; i++) {
    const Ev *e = &p->ev[i]; AotCycle *c = &out->c[i];
    if (e->type == EV_I) { c->kind = AOT_CY_INTERNAL; continue; }
    const bool rd = e->type == EV_R;
    if (in_fetch(e->addr)) {
      const unsigned off = (unsigned)((e->addr - PPC) & 0xffffu);
      c->kind = off == 0 ? AOT_CY_FETCH_OP : AOT_CY_FETCH_OPERAND; c->idx = (uint8_t)off;
      if (off + 1u > out->len) out->len = (uint8_t)(off + 1u);
      continue;
    }
    const bool stack = in_stack(e->addr);
    c->kind = stack ? (rd ? AOT_CY_STACK_READ : AOT_CY_STACK_WRITE) : (rd ? AOT_CY_DATA_READ : AOT_CY_DATA_WRITE);
    unsigned *ord = stack ? &ns : &nd;
    if (e->grp == 2) c->idx = (uint8_t)(*ord - 1u); else c->idx = (uint8_t)(*ord)++;
    if (e->grp) { c->word = 1; c->hi = e->hi; }
  }
  out->n = (uint8_t)p->n; out->n_data = (uint8_t)nd; out->n_stack = (uint8_t)ns;
  return true;
}

static unsigned base_intern(Shape65Base *b, unsigned *cap, const S65Shape *s) {
  for (unsigned i = 0; i < b->nshapes; i++) if (!memcmp(&b->shapes[i], s, sizeof *s)) return i;
  if (b->nshapes == *cap) { *cap = *cap ? *cap * 2 : 256; b->shapes = realloc(b->shapes, *cap * sizeof *b->shapes); if (!b->shapes) abort(); }
  b->shapes[b->nshapes] = *s;
  return b->nshapes++;
}

static void die(const char *what, unsigned op, unsigned mode) {
  fprintf(stderr, "shape65: %s (opcode %02x mode %u): the generator's assumptions are stale\n", what, op, mode);
  abort();
}

static Shape65Base *base_build(void) {
  Shape65Base *b = calloc(1, sizeof *b);
  if (!b) abort();
  unsigned cap = 0;
  AotShapeTable *old = aot_shape_table_build();   /* the instruction cycle lists: interp816 on the probe bus */
  Pr *p = calloc(1, sizeof *p);
  Interp816 *cpu = calloc(1, sizeof *cpu);
  if (!p || !cpu) abort();
  for (unsigned op = 0; op < 256; op++)
  for (unsigned mode = 0; mode < AOT_MODES; mode++) {
    for (unsigned x = 0; x < S65_X_COUNT; x++) {
      const AotShape *src = &old->shapes[old->index[op][mode][x]];
      S65Shape s; memset(&s, 0, sizeof s); s.sh = *src; s.used = src->n;
      b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, 0), x)] = (uint16_t)base_intern(b, &cap, &s);
    }
    b->mask[op][mode] = old->mask[op][mode];

    /* Every dynamic input is varied, one axis at a time: the bus sequence must be one the table has for this opcode, and an axis may
     * change it only if it is a named extra whose mask bit this opcode has. */
    uint64_t known[S65_X_COUNT]; unsigned nk = 0;
    for (unsigned x = 0; x < S65_X_COUNT; x++) known[nk++] = shape_fp(&old->shapes[old->index[op][mode][x]]);
    St base = st_base();
    pr_run(cpu, p, op, mode, &base, -1, false, false);
    const uint64_t fp0 = pr_fp(p);
    unsigned changed = 0;   /* bit per axis: 1 dl, 2 idx, 4 flags, 8 pc/code, 16 a, 32 sp, 64 db, 128 memory */
    for (unsigned axis = 0; axis < 8; axis++) {
      for (unsigned v = 1; v < 16; v++) {
        St s = base;
        switch (axis) {
        case 0: if (v > 1) continue; s.dl = true; break;
        case 1: if (v > 1) continue; s.idx = true; break;
        case 2: s.flags = v; break;
        case 3: if (v > 5) continue; s.pc = (uint16_t)(v & 1 ? 0x90fe : 0x90ff); s.code1 = (uint8_t)(v < 3 ? 0x40 : v < 5 ? 0x80 : 0x7f); break;
        case 4: if (v > 3) continue; s.a = (uint16_t)(v == 1 ? 0 : v == 2 ? 0xffff : 0x00ff); break;
        case 5: if (v > 3) continue; s.sp = (uint16_t)(v == 1 ? 0x100 : v == 2 ? 0x1ff : 0x17f); break;
        case 6: if (v > 2) continue; s.db = (uint8_t)(v == 1 ? 0x00 : 0x7e); break;
        default: if (v > 3) continue; s.mem_a = (uint8_t)(v == 1 ? 0x00 : v == 2 ? 0xff : 0x80); s.mem_b = (uint8_t)(v == 1 ? 0x00 : v == 2 ? 0xff : 0x80); break;
        }
        pr_run(cpu, p, op, mode, &s, -1, false, false);
        const uint64_t fp = pr_fp(p);
        bool known_fp = false;
        for (unsigned k = 0; k < nk; k++) if (known[k] == fp) known_fp = true;
        if (!known_fp) die("an input changes the bus sequence to one the table does not have", op, mode);
        if (fp != fp0) changed |= 1u << axis;
      }
    }
    if ((changed & 8u) && !(old->mask[op][mode] & (S65_X_TAKEN | S65_X_CROSS))) die("branch placement changes the sequence but is no named extra", op, mode);
    if ((changed & 0xf0u)) die("A, S, DB or memory changes the bus sequence (unnamed extra)", op, mode);
    if ((changed & 1u) && !(old->mask[op][mode] & S65_X_DL)) die("D.l changes the sequence but the mask lacks DL", op, mode);
    if ((changed & 4u) && !(old->mask[op][mode] & S65_X_TAKEN)) die("flags change the sequence but the mask lacks TAKEN", op, mode);

    /* Interrupts: raised at every cycle boundary of the instruction (inside the callback of cycle k) they are not taken inside, the
     * bus sequence is unchanged, and an interrupt wanted when the next instruction starts is taken there (the entry sequence). */
    St sr = base; sr.use_run = true;
    St s0 = sr;
    pr_run(cpu, p, op, mode, &s0, -1, false, false);
    const unsigned n0 = p->n; Ev ref[64]; memcpy(ref, p->ev, sizeof ref);
    bool inside = false, idle_irq = false;
    unsigned idle_k = 0;
    for (unsigned k = 0; k < n0; k++) {
      const bool flags_i = k & 1;   /* IRQ on odd, NMI on even boundaries; both are checked at the sample points */
      pr_run(cpu, p, op, mode, &s0, (int)k, flags_i, !flags_i);
      if (p->n != n0) inside = true;                                                 /* the sequence changed length: taken inside */
      else for (unsigned i = 0; i < n0; i++) {
        if (!memcmp(&p->ev[i], &ref[i], sizeof ref[0])) continue;
        /* bsnes's idleIRQ: the internal cycle that ends a 2-cycle implied opcode is a read of PC when an interrupt is pending in that
         * cycle (the same cycle, the same length of sequence; nothing is taken). Observed, not a key: no caller raises mid-instruction. */
        if (i == n0 - 1 && ref[i].type == EV_I && p->ev[i].type == EV_R && p->ev[i].addr == ((PPB << 16) | ((p->pc + 1u) & 0xffffu))) { idle_irq = true; idle_k = k; continue; }
        inside = true;                                                               /* any other change: taken inside */
      }
      if (!(cpu->irqWanted || cpu->nmiWanted)) inside = true;                       /* consumed inside */
    }
    St se = sr; se.irq = true; se.iflag = false;
    pr_run(cpu, p, op, mode, &se, -1, false, false);
    const bool at_end = !cpu->irqWanted && cpu->i && p->n >= 7 && p->n <= 8;   /* the entry (read PC, internal, pushes, vector), not the opcode: it consumed the request and set I */
    b->irq_inside[op][mode] = inside; b->irq_end[op][mode] = at_end; b->irq_idle_read[op][mode] = idle_irq;
    if (inside) die("a pending interrupt was taken inside an instruction", op, mode);
    /* The variant entry: the shape the probe sees with the interrupt pending in the last cycle (the opcode's own entry otherwise). */
    {
      S65Shape var = b->shapes[b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, 0), 0)]];
      if (idle_irq) {
        const bool irq_side = idle_k & 1;
        pr_run(cpu, p, op, mode, &s0, (int)idle_k, irq_side, !irq_side);
        if (!pr_shape(p, &var.sh) || p->n != n0) die("the idleIRQ variant does not fit a shape", op, mode);
        var.used = var.sh.n;
        if (b->mask[op][mode]) die("an idleIRQ opcode has a table extra", op, mode);
      }
      b->irq_idle_cycle[op][mode] = idle_irq ? (int8_t)(n0 - 1) : (int8_t)-1;
      b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, S65_X_IRQ), 0)] = (uint16_t)base_intern(b, &cap, &var);
    }
  }
  /* The interrupt entries, and the WAI/STP idle entries, as their own shapes. */
  for (unsigned cls = S65_CLS_IRQ; cls < S65_CLS_COUNT; cls++)
  for (unsigned mode = 0; mode < AOT_MODES; mode++) {
    St s = st_base(); s.use_run = true;
    if (cls == S65_CLS_IRQ) s.irq = true; else if (cls == S65_CLS_NMI) s.nmi = true;
    else if (cls == S65_CLS_WAI_IDLE) s.waiting = true; else s.stopped = true;
    const int used = pr_run(cpu, p, 0xea, mode, &s, -1, false, false);
    S65Shape sh; memset(&sh, 0, sizeof sh);
    if (!pr_shape(p, &sh.sh)) die("entry does not fit a shape", cls, mode);
    sh.used = (uint8_t)used;
    if (cls == S65_CLS_WAI_IDLE || cls == S65_CLS_STP_IDLE) {
      /* A waiting or stopped slot: interp816 reports `used` cycles (one) and makes no bus access. bsnes's wait is a run of internal cycles, `L idle()` per
       * pass (processor/wdc65816/instructions-other.cpp instructionWait/instructionStop), so the entry is that many internal cycles: a wait is published one
       * cycle at a time with the model's rows for an internal cycle (where halts land, where the wake is sampled). */
      if (sh.sh.n || used < 1 || used > AOT_SHAPE_MAX_CYCLES) die("a wait slot made a bus access", cls, mode);
      sh.sh.n = (uint8_t)used;
      for (unsigned i = 0; i < sh.sh.n; i++) { sh.sh.c[i].kind = AOT_CY_INTERNAL; sh.sh.c[i].idx = 0; }
    }
    b->index[s65_index(S65_KEY(0, mode, cls, 0), 0)] = (uint16_t)base_intern(b, &cap, &sh);
  }
  free(p); free(cpu);
  aot_shape_table_free(old);
  return b;
}

/* ---- the interned edge lists (shared by every model's table: equal lists are stored once) ---- */
typedef struct EdgeList { uint32_t n; uint64_t h; QmEdge *e; struct EdgeList *next; } EdgeList;
static EdgeList *s_lists[1024];
static unsigned s_nlists_global;
static const QmEdge *intern_edges(const QmEdge *e, unsigned n, bool *fresh) {
  uint64_t h = 1469598103934665603ull ^ n;
  for (unsigned i = 0; i < n; i++) { h = (h ^ e[i].offset) * 1099511628211ull; h = (h ^ e[i].cut_mask) * 1099511628211ull; h = (h ^ e[i].back) * 1099511628211ull; h = (h ^ e[i].flags) * 1099511628211ull; }
  EdgeList **slot = &s_lists[h & 1023];
  for (EdgeList *l = *slot; l; l = l->next) if (l->h == h && l->n == n && !memcmp(l->e, e, n * sizeof *e)) { *fresh = false; return l->e; }
  EdgeList *l = calloc(1, sizeof *l);
  l->n = n; l->h = h; l->e = malloc((n ? n : 1) * sizeof *e); memcpy(l->e, e, n * sizeof *e);
  l->next = *slot; *slot = l; s_nlists_global++;
  *fresh = true;
  return l->e;
}

static int edge_row_cmp(const void *a, const void *b) {
  const QmEdge *x = a, *y = b;
  if (x->offset != y->offset) return x->offset < y->offset ? -1 : 1;
  if (x->back != y->back) return x->back < y->back ? -1 : 1;
  if (x->flags != y->flags) return x->flags < y->flags ? -1 : 1;
  return 0;
}
static void cyc_of(const ShapeModel *bm, const AotShape *s, ShapeCyc *c, const uint8_t *len) {
  for (unsigned i = 0; i < s->n; i++) {
    const unsigned k = s->c[i].kind;
    c[i].len = len[i];
    c[i].is_read = k == AOT_CY_FETCH_OP || k == AOT_CY_FETCH_OPERAND || k == AOT_CY_DATA_READ || k == AOT_CY_STACK_READ;
    c[i].is_write = k == AOT_CY_DATA_WRITE || k == AOT_CY_STACK_WRITE;
    c[i].member_end = 0;
    c[i].starts = (k == AOT_CY_DATA_WRITE && s->c[i].idx == S65_DUMMY_IDX && bm->dummy_write_starts) ? bm->dummy_write_starts : 1;
  }
}
static void nominal_len(const ShapeModel *m, const AotShape *s, uint8_t *len) {
  const uint8_t d = (uint8_t)shape_bus_clocks(m, 0x7e0100u, 0);
  for (unsigned i = 0; i < s->n; i++) len[i] = s->c[i].kind == AOT_CY_INTERNAL ? m->internal_clocks : d;
}
/* The timing model as it applies to a stopped step (S65Shape.stop): its internal cycle is stop_clocks long and the rules of the kinds that never land while stopped
 * are left out. `tmp` and `rules` hold the copy. */
static const ShapeModel *stopped_model(const ShapeModel *m, ShapeModel *tmp, ShapeCutRule *rules, unsigned cap) {
  *tmp = *m;
  if (m->stop_clocks) tmp->internal_clocks = m->stop_clocks;
  unsigned k = 0;
  for (unsigned i = 0; i < m->nrules && k < cap; i++) if (!(m->stop_blocked & QM_EVENT_BIT(m->rules[i].event_kind))) rules[k++] = m->rules[i];
  tmp->rules = rules; tmp->nrules = k;
  return tmp;
}
#define STOP_RULES_MAX 32
/* A mixed pair (spec 6.2f): the cycles in `mask` (only the behavior model has them) are timed by the behavior model. */
static void nominal_len_pair(const ShapeModel *tm, const ShapeModel *bm, const AotShape *s, uint32_t mask, uint8_t *len) {
  nominal_len(tm, s, len);
  if (!mask) return;
  uint8_t bl[AOT_SHAPE_MAX_CYCLES]; nominal_len(bm, s, bl);
  for (unsigned i = 0; i < s->n; i++) if (mask >> i & 1u) len[i] = bl[i];
}
/* Edge rows of a mixed entry: the timing model's rows, except strictly inside a borrowed cycle, where they are the behavior model's. */
static unsigned policy_edges_pair(const ShapeModel *tm, const ShapeModel *bm, uint32_t mask, const ShapeCyc *cy, unsigned n, QmEdge *out, unsigned cap, uint32_t *length) {
  const unsigned nt = shape_policy_edges(tm, cy, n, out, cap, length);
  if (!mask || nt == ~0u) return nt;
  QmEdge bq[1024]; uint32_t bl;
  const unsigned nbq = shape_policy_edges(bm, cy, n, bq, 1024, &bl);
  if (nbq == ~0u) return ~0u;
  uint32_t lo[AOT_SHAPE_MAX_CYCLES], hi[AOT_SHAPE_MAX_CYCLES]; uint32_t t = 0;
  for (unsigned i = 0; i < n; i++) { lo[i] = t; t += cy[i].len; hi[i] = t; }
  QmEdge tmp[2048]; unsigned k = 0;
  for (unsigned pass = 0; pass < 2; pass++) {
    const QmEdge *src = pass ? bq : out; const unsigned ns = pass ? nbq : nt;
    for (unsigned j = 0; j < ns; j++) {
      unsigned inside = 0;
      for (unsigned c = 0; c < n; c++) if ((mask >> c & 1u) && src[j].offset > lo[c] && src[j].offset < hi[c]) inside = 1;
      if (inside == pass) { if (k >= 2048) return ~0u; tmp[k++] = src[j]; }
    }
  }
  qsort(tmp, k, sizeof tmp[0], edge_row_cmp);
  unsigned o = 0;
  for (unsigned i = 0; i < k; i++) {
    if (o && tmp[o - 1].offset == tmp[i].offset && tmp[o - 1].back == tmp[i].back && tmp[o - 1].flags == tmp[i].flags) { tmp[o - 1].cut_mask |= tmp[i].cut_mask; continue; }
    tmp[o++] = tmp[i];
  }
  if (o > cap) return ~0u;
  memcpy(out, tmp, o * sizeof *out);
  return o;
}


/* ---- a model's named overrides, applied to a private copy of the base ---- */
static unsigned ov_shape(Shape65Base *b, const S65Shape *s) { unsigned cap = b->cap; const unsigned r = base_intern(b, &cap, s); b->cap = cap; return r; }
static void ov_set_kinds(S65Shape *s, const char *kinds) {
  memset(s, 0, sizeof *s);
  unsigned n = 0, nd = 0, ns = 0, nop = 0;
  for (const char *c = kinds; *c; c++, n++) {
    AotCycle *a = &s->sh.c[n];
    switch (*c) {
    case 'F': a->kind = AOT_CY_FETCH_OP; a->idx = 0; if (s->sh.len < 1) s->sh.len = 1; break;
    case 'O': a->kind = AOT_CY_FETCH_OPERAND; a->idx = (uint8_t)++nop; if (s->sh.len < nop + 1u) s->sh.len = (uint8_t)(nop + 1u); break;
    case 'R': a->kind = AOT_CY_DATA_READ; a->idx = (uint8_t)nd++; break;
    case 'W': a->kind = AOT_CY_DATA_WRITE; a->idx = (uint8_t)nd++; break;
    case 's': a->kind = AOT_CY_STACK_READ; a->idx = (uint8_t)ns++; break;
    case 'p': a->kind = AOT_CY_STACK_WRITE; a->idx = (uint8_t)ns++; break;
    default: a->kind = AOT_CY_INTERNAL; break;
    }
  }
  s->sh.n = (uint8_t)n; s->sh.n_data = (uint8_t)nd; s->sh.n_stack = (uint8_t)ns; s->used = (uint8_t)n;
}
static void ov_apply(Shape65Base *b, const S65Override *o) {
  for (unsigned i = 0; i < o->nops; i++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
    if (!(o->modes & (1u << mode))) continue;
    const unsigned op = o->ops[i];
    for (unsigned x = 0; x < S65_X_COUNT; x++) {
      uint16_t *slot = &b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, 0), x)];
      S65Shape s = b->shapes[*slot];
      if (o->kind == S65_OVK_REPLACE) ov_set_kinds(&s, o->kinds);
      else if (o->kind == S65_OVK_DUMMY_WRITE) {
        for (int c = (int)s.sh.n - 2; c >= 0; c--)
          if (s.sh.c[c].kind == AOT_CY_INTERNAL && s.sh.c[c + 1].kind == AOT_CY_DATA_WRITE) { s.sh.c[c].kind = AOT_CY_DATA_WRITE; s.sh.c[c].idx = S65_DUMMY_IDX; break; }
      } else continue;
      *slot = (uint16_t)ov_shape(b, &s);
    }
    uint16_t *vs = &b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, S65_X_IRQ), 0)];
    if (o->kind == S65_OVK_REPLACE || o->kind == S65_OVK_DUMMY_WRITE) *vs = b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, 0), 0)];
    if (o->kind == S65_OVK_IRQ_IDLE_AT) {
      S65Shape v = b->shapes[b->index[s65_index(S65_KEY(op, mode, S65_CLS_INSN, 0), 0)]];
      if (o->cycle < v.sh.n && v.sh.c[o->cycle].kind == AOT_CY_INTERNAL) {
        v.sh.c[o->cycle].kind = AOT_CY_FETCH_OPERAND; v.sh.c[o->cycle].idx = 1; if (v.sh.len < 2) v.sh.len = 2;
        *vs = (uint16_t)ov_shape(b, &v);
        b->irq_idle_read[op][mode] = 1; b->irq_idle_cycle[op][mode] = (int8_t)o->cycle;
      }
    }
  }
}
static Shape65Base *base_clone(const Shape65Base *src, const ShapeModel *m) {
  Shape65Base *b = malloc(sizeof *b);
  if (!b) abort();
  memcpy(b, src, sizeof *b);
  b->cap = src->nshapes + 64u;
  b->shapes = malloc(b->cap * sizeof *b->shapes);
  if (!b->shapes) abort();
  memcpy(b->shapes, src->shapes, src->nshapes * sizeof *b->shapes);
  for (unsigned i = 0; i < m->n_insn_overrides; i++) ov_apply(b, &m->insn_overrides[i]);
  return b;
}

static int model_has_override(const ShapeModel *m, const char *name) {
  for (unsigned i = 0; i < m->n_insn_overrides; i++) if (!strcmp(m->insn_overrides[i].name, name)) return 1;
  return 0;
}
/* Marks, in the behavior model's private base, the cycles each entry has only through an override the timing model lacks (matched by name): S65Shape.borrowed, one bit per
 * cycle. Marked shapes are interned apart from equal unmarked ones, so a key's mark never leaks to another key with the same cycle list. */
static void borrow_mark(Shape65Base *b, const ShapeModel *bm, const ShapeModel *tm) {
  for (unsigned i = 0; i < bm->n_insn_overrides; i++) {
    const S65Override *o = &bm->insn_overrides[i];
    if (model_has_override(tm, o->name)) continue;
    for (unsigned k = 0; k < o->nops; k++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
      if (!(o->modes & (1u << mode))) continue;
      const unsigned op = o->ops[k];
      for (unsigned x = 0; x <= S65_X_COUNT; x++) {   /* x == S65_X_COUNT: the idleIRQ variant slot */
        const unsigned idx = x == S65_X_COUNT ? s65_index(S65_KEY(op, mode, S65_CLS_INSN, S65_X_IRQ), 0) : s65_index(S65_KEY(op, mode, S65_CLS_INSN, 0), x);
        S65Shape s = b->shapes[b->index[idx]];
        uint32_t cm = 0;
        if (o->kind == S65_OVK_REPLACE) cm = (1u << s.sh.n) - 1u;
        else if (o->kind == S65_OVK_DUMMY_WRITE) { for (unsigned c = 0; c < s.sh.n; c++) if (s.sh.c[c].kind == AOT_CY_DATA_WRITE && s.sh.c[c].idx == S65_DUMMY_IDX) cm |= 1u << c; }
        else if (o->kind == S65_OVK_IRQ_IDLE_AT && x == S65_X_COUNT && o->cycle < s.sh.n) cm = 1u << o->cycle;
        if (!cm) continue;
        s.borrowed |= cm;
        b->index[idx] = (uint16_t)ov_shape(b, &s);
      }
    }
  }
}

Shape65Table *shape65_build(const ShapeModel *m) { return shape65_build_pair(m, m); }
/* The timing model has a stopped-step row: the STP_IDLE entries become their own shapes (S65Shape.stop), timed by it (stopped_model). */
static int model_has_stop(const ShapeModel *m) { return m->stop_clocks || m->stop_blocked; }
static void stop_mark(Shape65Base *b) {
  for (unsigned mode = 0; mode < AOT_MODES; mode++) {
    uint16_t *slot = &b->index[s65_index(S65_KEY(0, mode, S65_CLS_STP_IDLE, 0), 0)];
    S65Shape s = b->shapes[*slot]; s.stop = 1;
    *slot = (uint16_t)ov_shape(b, &s);
  }
}
Shape65Table *shape65_build_pair(const ShapeModel *bm, const ShapeModel *m) {
  if (!s_base) s_base = base_build();
  Shape65Base *own = bm->n_insn_overrides || model_has_stop(m) ? base_clone(s_base, bm) : NULL;
  if (own && model_has_stop(m)) stop_mark(own);
  const Shape65Base *b = own ? own : s_base;
  Shape65Table *t = calloc(1, sizeof *t);
  t->model = m; t->behavior = bm; t->base = b; t->own = own;
  t->mixed = bm != m;
  if (own && t->mixed) borrow_mark(own, bm, m);
  t->edges = calloc(b->nshapes, sizeof *t->edges); t->nedges = calloc(b->nshapes, sizeof *t->nedges); t->len = calloc(b->nshapes, sizeof *t->len);
  for (unsigned i = 0; i < b->nshapes; i++) {
    const AotShape *s = &b->shapes[i].sh;
    uint8_t len[AOT_SHAPE_MAX_CYCLES]; ShapeCyc cy[AOT_SHAPE_MAX_CYCLES]; QmEdge rows[256];
    const uint32_t bmk = b->shapes[i].borrowed;
    ShapeModel sm; ShapeCutRule sr[STOP_RULES_MAX];
    const ShapeModel *tm = b->shapes[i].stop ? stopped_model(m, &sm, sr, STOP_RULES_MAX) : m;
    nominal_len_pair(tm, bm, s, bmk, len); cyc_of(bm, s, cy, len);
    uint32_t total = 0;
    const unsigned ne = policy_edges_pair(tm, bm, bmk, cy, s->n, rows, 256, &total);
    if (ne == ~0u) abort();
    bool fresh;
    t->edges[i] = intern_edges(rows, ne, &fresh);
    t->nedges[i] = (uint16_t)ne; t->len[i] = total;
  }
  /* hash: the model's rules, every dense key's cycles and edges */
  uint64_t h = 1469598103934665603ull;
#define MIX(v) do { h ^= (uint64_t)(uint8_t)(v); h *= 1099511628211ull; } while (0)
#define MIX32(v) do { uint32_t _v = (uint32_t)(v); MIX(_v); MIX(_v >> 8); MIX(_v >> 16); MIX(_v >> 24); } while (0)
  for (const char *c = m->name; *c; c++) MIX(*c);
  MIX(m->internal_clocks);
  for (unsigned i = 0; i < m->nbus; i++) { const ShapeBusRule *r = &m->bus[i]; MIX(r->bank_lo); MIX(r->bank_hi); MIX32(r->adr_lo); MIX32(r->adr_hi); MIX(r->slow); MIX(r->fast); }
  for (unsigned i = 0; i < m->nrules; i++) { MIX(m->rules[i].event_kind); MIX(m->rules[i].checks); MIX(m->rules[i].lag); if (m->rules[i].checks >> 16) MIX32(m->rules[i].checks >> 16); }
  if (bm->dummy_write_starts) MIX(bm->dummy_write_starts);
  if (model_has_stop(m)) { MIX(m->stop_clocks); MIX32(m->stop_blocked); MIX32(m->stop_blocked >> 32); }
  for (unsigned idx = 0; idx < NIDX; idx++) {
    const unsigned sid = b->index[idx];
    const S65Shape *s = &b->shapes[sid];
    MIX(s->sh.n); MIX(s->used); MIX(s->sh.n_data); MIX(s->sh.n_stack); MIX(s->sh.len);
    if (s->stop) MIX(s->stop);
    for (unsigned c = 0; c < s->sh.n; c++) { MIX(s->sh.c[c].kind); MIX(s->sh.c[c].idx); MIX(s->sh.c[c].word); MIX(s->sh.c[c].hi); }
    MIX32(t->len[sid]); MIX32(t->nedges[sid]);
    for (unsigned e = 0; e < t->nedges[sid]; e++) { const QmEdge *q = &t->edges[sid][e]; MIX32(q->offset); MIX32(q->cut_mask); MIX32(q->cut_mask >> 32); MIX32(q->back); MIX32(q->flags); }
  }
  {   /* a mixed pair with borrowed cycles is its own table; without any it is the timing model's table (same hash) */
    int any = 0; for (unsigned i = 0; i < b->nshapes; i++) any |= b->shapes[i].borrowed != 0;
    if (any) { for (const char *c = bm->name; *c; c++) MIX(*c); for (unsigned i = 0; i < b->nshapes; i++) if (b->shapes[i].borrowed) { MIX32(i); MIX32(b->shapes[i].borrowed); } }
  }
  t->hash = h;
  unsigned nl = 0; { for (unsigned i = 0; i < b->nshapes; i++) { bool dup = false; for (unsigned j = 0; j < i; j++) if (t->edges[j] == t->edges[i]) { dup = true; break; } if (!dup) nl++; } }
  t->nlists = nl;
  t->desc = (QmShapeTable){ .name = "65816", .cls = QM_SHAPE_INSN, .count = NIDX, .hash = h, .table = t };
  return t;
}
void shape65_free(Shape65Table *t) { if (t) { if (t->own) { free(t->own->shapes); free(t->own); } free(t->edges); free(t->nedges); free(t->len); free(t); } }
const Shape65Table *shape65_for(const ShapeModel *m) {
  if (!m->built) ((ShapeModel *)m)->built = shape65_build(m);
  return m->built;
}
static int sid_of(const Shape65Table *t, uint32_t key, unsigned extras);
/* Mixed pairs are cached by (behavior, timing). */
const Shape65Table *shape65_for_pair(const ShapeModel *bm, const ShapeModel *tm) {
  if (bm == tm) return shape65_for(tm);
  static struct { const ShapeModel *b, *t; Shape65Table *tab; } cache[8];
  for (unsigned i = 0; i < 8; i++) if (cache[i].tab && cache[i].b == bm && cache[i].t == tm) return cache[i].tab;
  for (unsigned i = 0; i < 8; i++) if (!cache[i].tab) { cache[i].b = bm; cache[i].t = tm; return cache[i].tab = shape65_build_pair(bm, tm); }
  return NULL;
}
const ShapeModel *shape65_behavior(const Shape65Table *t) { return t->behavior; }
const ShapeModel *shape65_timing(const Shape65Table *t) { return t->model; }
const char *shape65_timing_borrowed(const Shape65Table *t, uint32_t key, unsigned extras) {
  const int s = sid_of(t, key, extras);
  return s >= 0 && t->base->shapes[s].borrowed ? t->behavior->name : NULL;
}
ShapeSource shape65_entry_source(const Shape65Table *t, uint32_t key, unsigned extras) {
  ShapeSource r = { shape_model_ref(t->behavior), shape_model_ref(t->model), SHAPE_SRC_NATIVE };
  if (shape65_timing_borrowed(t, key, extras)) { r.timing = r.behavior; r.kind = SHAPE_SRC_CYCLE_BORROWED; }
  return r;
}
unsigned shape65_count_borrowed(const Shape65Table *t) {
  unsigned n = 0;
  for (unsigned i = 0; i < NIDX; i++) n += t->base->shapes[t->base->index[i]].borrowed != 0;
  return n;
}
int shape65_describe_entry(const Shape65Table *t, uint32_t key, unsigned extras, char *buf, size_t n) {
  const S65Shape *s = shape65_lookup(t, key, extras);
  if (!s) return snprintf(buf, n, "no entry");
  const char *bo = shape65_timing_borrowed(t, key, extras);
  return bo ? snprintf(buf, n, "%u cycles, %u clocks, behavior=%s timing=%s, timing borrowed from %s", s->sh.n, shape65_length(t, key, extras), t->behavior->name, t->behavior->name, bo)
            : snprintf(buf, n, "%u cycles, %u clocks", s->sh.n, shape65_length(t, key, extras));
}
const Shape65Base *shape65_base(const Shape65Table *t) { return t->base; }
const void *shape65_shared_storage(const Shape65Table *t) { return t->base->shapes; }
uint64_t shape65_hash(const Shape65Table *t) { return t->hash; }
uint32_t shape65_nkeys(const Shape65Table *t) { (void)t; return NIDX; }
uint32_t shape65_ndistinct(const Shape65Table *t) { return t->base->nshapes; }
uint32_t shape65_edge_lists(const Shape65Table *t) { return t->nlists; }
unsigned shape65_extras_mask(const Shape65Table *t, uint8_t op, unsigned mode) { return t->base->mask[op][mode]; }
bool shape65_irq_taken_inside(const Shape65Table *t, uint8_t op, unsigned mode) { return t->base->irq_inside[op][mode]; }
bool shape65_irq_taken_at_end(const Shape65Table *t, uint8_t op, unsigned mode) { return t->base->irq_end[op][mode]; }
int shape65_irq_idle_cycle(const Shape65Table *t, uint8_t op, unsigned mode) { return t->base->irq_idle_cycle[op][mode]; }
bool shape65_irq_idle_reads_pc(const Shape65Table *t, uint8_t op, unsigned mode) { return t->base->irq_idle_read[op][mode]; }

static int sid_of(const Shape65Table *t, uint32_t key, unsigned extras) {
  /* S65_X_IRQ only means something to the opcodes that have the variant: for any other it is ignored */
  if ((((key >> 16) & 15) | extras) & S65_X_IRQ) {
    const unsigned op = key & 0xff, mode = (key >> 8) & 7;
    if (((key >> 11) & 7) != S65_CLS_INSN || mode >= AOT_MODES || !t->base->irq_idle_read[op][mode]) { key &= ~((uint32_t)S65_X_IRQ << 16); extras &= ~(unsigned)S65_X_IRQ; }
  }
  const unsigned i = s65_index(key, extras);
  return i == ~0u ? -1 : (int)t->base->index[i];
}
const S65Shape *shape65_lookup(const Shape65Table *t, uint32_t key, unsigned extras) { const int s = sid_of(t, key, extras); return s < 0 ? NULL : &t->base->shapes[s]; }
const QmEdge *shape65_edges(const Shape65Table *t, uint32_t key, unsigned extras, unsigned *n) {
  const int s = sid_of(t, key, extras); if (s < 0) { *n = 0; return NULL; }
  *n = t->nedges[s]; return t->edges[s];
}
uint32_t shape65_length(const Shape65Table *t, uint32_t key, unsigned extras) { const int s = sid_of(t, key, extras); return s < 0 ? 0 : t->len[s]; }
unsigned shape65_used(const Shape65Table *t, uint32_t key, unsigned extras) { const S65Shape *s = shape65_lookup(t, key, extras); return s ? s->used : 0; }

unsigned shape65_edges_at(const Shape65Table *t, uint32_t key, unsigned extras, const uint8_t *len, QmEdge *out, unsigned cap, uint32_t *length) {
  const S65Shape *s = shape65_lookup(t, key, extras);
  if (!s) return ~0u;
  ShapeCyc cy[AOT_SHAPE_MAX_CYCLES]; cyc_of(t->behavior, &s->sh, cy, len);
  const int sid = sid_of(t, key, extras);
  ShapeModel sm; ShapeCutRule sr[STOP_RULES_MAX];
  const ShapeModel *tm = s->stop ? stopped_model(t->model, &sm, sr, STOP_RULES_MAX) : t->model;
  return policy_edges_pair(tm, t->behavior, sid >= 0 ? t->base->shapes[sid].borrowed : 0, cy, s->sh.n, out, cap, length);
}
/* ---- the edge cache (shape65.h) ---- */
#define EC_MAX_EDGES 2048
typedef struct { uint64_t h; uint32_t sid, length; uint16_t ne; uint8_t n, used; uint8_t len[AOT_SHAPE_MAX_CYCLES]; QmEdge *edges; } EcEntry;
static uint64_t g_ec_checked, g_ec_mismatches;   /* check mode, all caches of the process */
void shape65_edge_cache_global_check(uint64_t *checked, uint64_t *mismatches) { *checked = g_ec_checked; *mismatches = g_ec_mismatches; }
struct Shape65EdgeCache {
  const Shape65Table *table;
  EcEntry *slot; uint32_t cap, count;   /* open addressing, power of two, load <= 1/2 */
  int check; uint64_t calls, hits, checked, mismatches;
};
Shape65EdgeCache *shape65_edge_cache_new(void) {
  Shape65EdgeCache *ec = calloc(1, sizeof *ec);
  if (!ec) return NULL;
  const char *e = getenv("SNESRECOMP_EDGE_CACHE_CHECK");
  ec->check = e && *e && *e != '0';
  return ec;
}
void shape65_edge_cache_flush(Shape65EdgeCache *ec) {
  if (!ec) return;
  for (uint32_t i = 0; i < ec->cap; i++) if (ec->slot[i].used) free(ec->slot[i].edges);
  free(ec->slot); ec->slot = NULL; ec->cap = ec->count = 0; ec->table = NULL;
}
void shape65_edge_cache_free(Shape65EdgeCache *ec) { if (ec) { if (ec->check) fprintf(stderr, "edge cache check: calls=%llu hits=%llu entries=%u checked=%llu mismatches=%llu\n", (unsigned long long)ec->calls, (unsigned long long)ec->hits, ec->count, (unsigned long long)ec->checked, (unsigned long long)ec->mismatches); shape65_edge_cache_flush(ec); free(ec); } }
void shape65_edge_cache_set_check(Shape65EdgeCache *ec, int on) { if (ec) ec->check = on != 0; }
void shape65_edge_cache_stats(const Shape65EdgeCache *ec, uint64_t *calls, uint64_t *hits, uint64_t *entries, uint64_t *checked, uint64_t *mismatches) {
  if (calls) *calls = ec->calls;
  if (hits) *hits = ec->hits;
  if (entries) *entries = ec->count;
  if (checked) *checked = ec->checked;
  if (mismatches) *mismatches = ec->mismatches;
}
static uint64_t ec_hash(uint32_t sid, unsigned n, const uint8_t *len) {
  uint64_t h = 0xcbf29ce484222325ull ^ sid;
  for (unsigned i = 0; i < n; i++) h = (h ^ len[i]) * 0x100000001b3ull;
  h ^= h >> 29; h *= 0xbf58476d1ce4e5b9ull; h ^= h >> 32;
  return h;
}
static int ec_grow(Shape65EdgeCache *ec) {
  const uint32_t ncap = ec->cap ? ec->cap * 2 : 1024;
  if (ncap > (1u << 18)) return 0;
  EcEntry *ns = calloc(ncap, sizeof *ns);
  if (!ns) return 0;
  for (uint32_t i = 0; i < ec->cap; i++) if (ec->slot[i].used) { uint32_t j = (uint32_t)ec->slot[i].h & (ncap - 1); while (ns[j].used) j = (j + 1) & (ncap - 1); ns[j] = ec->slot[i]; }
  free(ec->slot); ec->slot = ns; ec->cap = ncap;
  return 1;
}
unsigned shape65_edges_cached(Shape65EdgeCache *ec, const Shape65Table *t, uint32_t key, unsigned extras, const uint8_t *len, QmEdge *out, unsigned cap, uint32_t *length) {
  if (!ec) return shape65_edges_at(t, key, extras, len, out, cap, length);
  if (ec->table != t) { shape65_edge_cache_flush(ec); ec->table = t; }
  ec->calls++;
  const int sid = sid_of(t, key, extras);
  if (sid < 0) return ~0u;
  const unsigned n = t->base->shapes[sid].sh.n;
  unsigned ne = ~0u; uint32_t tl = 0; int have = 0;
  const uint64_t h = ec_hash((uint32_t)sid, n, len);
  if (ec->cap) {
    for (uint32_t j = (uint32_t)h & (ec->cap - 1); ec->slot[j].used; j = (j + 1) & (ec->cap - 1)) {
      EcEntry *e = &ec->slot[j];
      if (e->h == h && e->sid == (uint32_t)sid && e->n == n && !memcmp(e->len, len, n)) {
        ne = e->ne; tl = e->length; have = 1; ec->hits++;
        if (ne <= cap) { memcpy(out, e->edges, ne * sizeof *out); *length = tl; }
        else ne = ~0u;
        break;
      }
    }
  }
  if (!have) {
    QmEdge tmp[EC_MAX_EDGES];
    const unsigned r = shape65_edges_at(t, key, extras, len, tmp, EC_MAX_EDGES, &tl);
    if (r != ~0u && n <= AOT_SHAPE_MAX_CYCLES && (ec->count * 2 < ec->cap || ec_grow(ec))) {
      uint32_t j = (uint32_t)h & (ec->cap - 1);
      while (ec->slot[j].used) j = (j + 1) & (ec->cap - 1);
      EcEntry *e = &ec->slot[j];
      e->edges = malloc((r ? r : 1) * sizeof *e->edges);
      if (e->edges) { memcpy(e->edges, tmp, r * sizeof *tmp); e->h = h; e->sid = (uint32_t)sid; e->n = (uint8_t)n; e->ne = (uint16_t)r; e->length = tl; e->used = 1; memcpy(e->len, len, n); ec->count++; }
    }
    if (r == ~0u || r > cap) ne = ~0u; else { ne = r; memcpy(out, tmp, r * sizeof *out); *length = tl; }
  }
  if (ec->check) {   /* debug: the fresh edges beside the cached ones */
    QmEdge fr[EC_MAX_EDGES]; uint32_t fl = 0;
    const unsigned fn = shape65_edges_at(t, key, extras, len, fr, cap < EC_MAX_EDGES ? cap : EC_MAX_EDGES, &fl);
    ec->checked++; g_ec_checked++;
    int bad = fn != ne;
    if (!bad && ne != ~0u) {   /* field by field: QmEdge has padding */
      bad = fl != *length;
      for (unsigned i = 0; i < ne && !bad; i++) bad = fr[i].offset != out[i].offset || fr[i].cut_mask != out[i].cut_mask || fr[i].back != out[i].back || fr[i].flags != out[i].flags;
    }
    if (bad) { g_ec_mismatches++; if (ec->mismatches++ < 8) fprintf(stderr, "edge cache: mismatch key=%08x extras=%u sid=%d ne %u vs fresh %u\n", key, extras, sid, ne, fn); }
  }
  return ne;
}
unsigned shape65_internal_clocks(const Shape65Table *t, uint32_t key, unsigned extras) {
  const S65Shape *s = shape65_lookup(t, key, extras);
  return s && s->stop && t->model->stop_clocks ? t->model->stop_clocks : t->model->internal_clocks;
}

/* ---- the QmShapeTable descriptor ---- */
static const void *d_lookup(const void *tb, uint32_t key, unsigned extras) { return shape65_lookup(tb, key, extras); }
static const QmEdge *d_edges(const void *tb, uint32_t key, unsigned extras, unsigned *n) { return shape65_edges(tb, key, extras, n); }
static uint32_t d_length(const void *tb, uint32_t key, unsigned extras) { return shape65_length(tb, key, extras); }

/* The block composition: the members' cycles in sequence with their real fetch addresses at the bus state `memsel` (the run-time MEMSEL, the same input
 * per-instruction publication reads: CoreScpu.fast), data and stack
 * at the nominal WRAM speed, then the model's cut rules over the whole sequence: member boundaries come out as rows, a lagged event
 * that sees its check in a member's last cycle lands in the next member's first cycle, interrupts are only at the block's end.
 * Members with runtime extras are composed at extras 0; every row from the start of the first such member on is marked RUNTIME. */
static unsigned d_compose(const void *tb, const QmBlockMember *m, unsigned n, int memsel, QmEdge *out, unsigned cap, uint64_t *length, QmBlockLayout *lay) {
  const Shape65Table *t = tb;
  ShapeCyc cy[512]; unsigned nc = 0;
  uint32_t clk = 0, first_rt = ~0u;
  for (unsigned i = 0; i < n; i++) {
    const S65Shape *s = shape65_lookup(t, m[i].shape_id, 0);
    if (!s || nc + s->sh.n > 512) return QM_COMPOSE_FAIL;
    uint8_t len[AOT_SHAPE_MAX_CYCLES];
    for (unsigned c = 0; c < s->sh.n; c++) {
      const AotCycle *ac = &s->sh.c[c];
      if (ac->kind == AOT_CY_FETCH_OP || ac->kind == AOT_CY_FETCH_OPERAND)
        len[c] = (uint8_t)shape_bus_clocks(t->model, (m[i].pc & 0xff0000u) | ((m[i].pc + ac->idx) & 0xffffu), memsel);
      else if (ac->kind == AOT_CY_INTERNAL) len[c] = t->model->internal_clocks;
      else len[c] = (uint8_t)shape_bus_clocks(t->model, 0x7e0100u, memsel);
    }
    cyc_of(t->behavior, &s->sh, &cy[nc], len);
    if (lay) { lay[i].first_cycle = nc; lay[i].clock_offset = clk; lay[i].ncycles = s->sh.n; lay[i].runtime = m[i].rt_extras != 0; }
    if (m[i].rt_extras && first_rt == ~0u) first_rt = clk;
    for (unsigned c = 0; c < s->sh.n; c++) clk += len[c];
    if (s->sh.n) cy[nc + s->sh.n - 1].member_end = 1;
    nc += s->sh.n;
  }
  uint32_t total;
  QmEdge tmp[2048];
  const unsigned ne = shape_policy_edges(t->model, cy, nc, tmp, 2048, &total);
  if (ne == ~0u || ne > cap) return QM_COMPOSE_FAIL;
  for (unsigned i = 0; i < ne; i++) { out[i] = tmp[i]; if (first_rt != ~0u && out[i].offset > first_rt) out[i].flags |= QM_EDGE_RUNTIME; }
  *length = total;
  return ne;
}

const QmShapeTable *shape65_desc(const Shape65Table *t) {
  Shape65Table *w = (Shape65Table *)t;
  w->desc.lookup = d_lookup; w->desc.edges = d_edges; w->desc.length = d_length; w->desc.compose = d_compose;
  return &w->desc;
}
