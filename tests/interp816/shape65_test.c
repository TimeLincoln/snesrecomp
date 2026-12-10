#define _POSIX_C_SOURCE 200809L
/*
 * shape65: the 65816 shape table with edges, one per timing model.
 *
 *  - the table equals interp816 on random state, under every registered reference (cycle lists, extras, interrupt entries, WAI/STP);
 *  - the hash of each reference's table is pinned;
 *  - edges: observed boundaries and the model's cut rules give the rows; bsnes and fpga differ where their rules differ;
 *  - the registry: a third model registers and is selected without touching shared code;
 *  - block composition from the table (QmBlockDef), runtime members marked;
 *  - the hand-written cycle models (snes_cycles.h, the bus-timing copies, the interrupt-entry formula) against the table: the
 *    disagreements are listed, nothing is changed.
 * Environment: SHAPE65_LIST=1 prints the full lists of disagreements.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "interp816.h"
#include "shape65.h"
#include "snes_cycles.h"
#include "queue/qm_unit.h"
#include "queue/qm_participant.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

#define GOLDEN_BSNES 0xd43f0132abef46e1ull   /* pinned below: update only when interp816's cycle sequences or the model's rules change on purpose */
#define GOLDEN_FPGA  0x758ab88619279621ull   /* re-pinned 2026-12-09 (was 0x198a531e4030c7c2): FPGA_WAI_THREE_INTERNALS, WAI = fetch + three internal cycles (user decision) */

static unsigned g_fail;
#define CHECK(c) do { if (!(c)) { g_fail++; if (g_fail <= 40) printf("    FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static uint64_t rng_s = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }
static uint32_t rr(uint32_t lo, uint32_t hi) { return lo + rnd() % (hi - lo + 1u); }

enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t type; uint32_t adr; } Ev;
typedef struct { Ev ev[64]; unsigned n; uint32_t pc24; uint8_t code[4]; uint32_t seed; } Run;
static uint8_t mem_byte(uint32_t seed, uint32_t adr) { uint32_t h = (adr + seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; return (uint8_t)h; }
static uint8_t run_read(void *m, uint32_t adr) {
    Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_R, adr};
    if ((adr >> 16) == (r->pc24 >> 16) && ((adr - r->pc24) & 0xffffu) < 4u) return r->code[(adr - r->pc24) & 3u];
    return mem_byte(r->seed, adr);
}
static void run_write(void *m, uint32_t adr, uint8_t v) { (void)v; Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_W, adr}; }
static void run_idle(void *m) { Run *r = m; if (r->n < 64) r->ev[r->n++] = (Ev){EV_I, 0}; }
static bool is_branch(unsigned op) { return (op & 0x1f) == 0x10; }

static unsigned kind_type(unsigned k) { return k == AOT_CY_INTERNAL ? EV_I : (k == AOT_CY_DATA_WRITE || k == AOT_CY_STACK_WRITE) ? EV_W : EV_R; }

/* Random trials of every (opcode, mode) against the table. */
static unsigned check_table(const Shape65Table *t, unsigned trials) {
    unsigned checks = 0;
    Interp816 *cpu = interp816_init(NULL, run_read, run_write);
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++)
    for (unsigned trial = 0; trial < trials; trial++) {
        Run r; memset(&r, 0, sizeof r);
        const bool e = mode == 0, m = mode <= 2, x = mode == 1 || mode == 3 || mode == 0;
        const uint32_t pc16 = (rnd() % 8 == 0) ? rr(0xfff0, 0xffff) : rr(0xc000, 0xc0ff);
        r.pc24 = (0x80u << 16) | pc16; r.seed = rnd();
        r.code[0] = (uint8_t)op; r.code[1] = (uint8_t)rr(0x10, 0x7e); r.code[2] = (uint8_t)rr(0x20, 0x7f); r.code[3] = (uint8_t)rr(0x10, 0x7e);
        memset(cpu, 0, sizeof *cpu);
        cpu->mem = &r; cpu->read = run_read; cpu->write = run_write; cpu->idle = run_idle; cpu->brkHookEnabled = false;
        cpu->e = e; cpu->mf = m; cpu->xf = x; cpu->a = (uint16_t)rnd();
        const unsigned xmax = (rnd() % 3 == 0) ? 4 : (rnd() % 2) ? 0x100 : 0x400;
        cpu->x = (uint16_t)(rnd() % xmax); cpu->y = (uint16_t)(rnd() % xmax);
        if (x) { cpu->x &= 0xff; cpu->y &= 0xff; }
        uint16_t dp = (uint16_t)rr(0x4000, 0x7eff);
        dp = (rnd() & 1) ? (uint16_t)((dp & 0xff00) | rr(1, 255)) : (uint16_t)(dp & 0xff00);
        cpu->dp = dp;
        const uint16_t sp0 = e ? (uint16_t)(0x100 | rr(0x10, 0xef)) : (uint16_t)rr(0x200, 0x1f00);
        cpu->sp = sp0; cpu->db = (uint8_t)rr(0x10, 0x7e); cpu->k = 0x80; cpu->pc = pc16;
        cpu->n = rnd() & 1; cpu->v = rnd() & 1; cpu->z = rnd() & 1; cpu->c = rnd() & 1; cpu->d = rnd() & 1;
        const uint16_t x_in = cpu->x, y_in = cpu->y;
        const int used = interp816_replayOpcode(cpu);
        const unsigned mask = shape65_extras_mask(t, (uint8_t)op, mode);
        unsigned extras = 0;
        if (dp & 0xff) extras |= S65_X_DL;
        if (is_branch(op) && (uint16_t)cpu->pc != (uint16_t)(pc16 + 2u)) extras |= S65_X_TAKEN;
        if (is_branch(op) || op == 0x80) {
            /* E mode: a taken branch whose target is on another page has one more cycle (bsnes idle6); the extra is CROSS */
            if (op == 0x80 || (is_branch(op) && (uint16_t)cpu->pc != (uint16_t)(pc16 + 2u))) { if ((uint16_t)(pc16 + 2u) >> 8 != (uint16_t)cpu->pc >> 8 && mode == 0) extras |= S65_X_CROSS; }
        } else if (mask & S65_X_CROSS) {
            int base, idx;
            if ((op & 0x1f) == 0x11) { const uint16_t pa = (uint16_t)(dp + r.code[1]); base = mem_byte(r.seed, pa) | (mem_byte(r.seed, (uint16_t)(pa + 1u)) << 8); idx = y_in; }
            else { base = r.code[1] | (r.code[2] << 8); idx = ((op & 0x1f) == 0x19 || op == 0xbe) ? y_in : x_in; }
            if ((base >> 8) != ((base + idx) >> 8)) extras |= S65_X_CROSS;
        }
        checks++;
        const S65Shape *s = shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), extras);
        if (op == 0xcb && s && t == shape65_for(shape_model_find("fpga"))) {
            /* fpga WAI (FPGA_WAI_THREE_INTERNALS, user decision 2026-12-09): the table has one internal cycle more than interp816 records (fetch, two idles); the core
             * pads it (core_scpu_step), the mirror of mesence's drop. The recorded cycles are the table's first ones; the padded one is internal. */
            if ((unsigned)used != r.n || s->used != r.n + 1u || s->sh.c[r.n].kind != AOT_CY_INTERNAL) { CHECK(!"count"); continue; }
            for (unsigned i = 0; i < r.n; i++) if (kind_type(s->sh.c[i].kind) != r.ev[i].type) { CHECK(!"cycle type"); break; }
            continue;
        }
        if (!s || s->sh.n != r.n || (unsigned)used != r.n || s->used != r.n) { CHECK(!"count"); continue; }
        for (unsigned i = 0; i < s->sh.n; i++) if (kind_type(s->sh.c[i].kind) != r.ev[i].type) { CHECK(!"cycle type"); break; }
        AotAccess data[AOT_SHAPE_MAX_CYCLES], stack[AOT_SHAPE_MAX_CYCLES]; memset(data, 0, sizeof data); memset(stack, 0, sizeof stack);
        for (unsigned i = 0; i < s->sh.n; i++) {
            const AotCycle *c = &s->sh.c[i];
            const bool fetch = c->kind == AOT_CY_FETCH_OP || c->kind == AOT_CY_FETCH_OPERAND;
            if (fetch) { if (r.ev[i].adr != ((r.pc24 & 0xff0000u) | ((pc16 + c->idx) & 0xffffu))) { CHECK(!"fetch address"); break; } continue; }
            if (c->kind == AOT_CY_INTERNAL) continue;
            const bool stk = c->kind == AOT_CY_STACK_READ || c->kind == AOT_CY_STACK_WRITE;
            const bool in_stack = r.ev[i].adr + 4u >= sp0 && r.ev[i].adr <= (uint32_t)sp0 + 4u;
            if (stk != in_stack) { CHECK(!"stack classification"); break; }
        }
    }
    interp816_free(cpu);
    return checks;
}

/* The interrupt entries and the idle entries against interp816 run by runOpcode. */
static void check_special(const Shape65Table *t) {
    Interp816 *cpu = interp816_init(NULL, run_read, run_write);
    for (unsigned cls = S65_CLS_IRQ; cls < S65_CLS_COUNT; cls++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++)
    for (unsigned trial = 0; trial < 8; trial++) {
        Run r; memset(&r, 0, sizeof r); r.pc24 = 0x80c000; r.seed = rnd();
        memset(cpu, 0, sizeof *cpu);
        cpu->mem = &r; cpu->read = run_read; cpu->write = run_write; cpu->idle = run_idle; cpu->brkHookEnabled = false;
        cpu->e = mode == 0; cpu->mf = mode <= 2; cpu->xf = mode == 0 || mode == 1 || mode == 3;
        cpu->sp = (uint16_t)rr(0x200, 0x1f00); cpu->k = 0x80; cpu->pc = 0xc000; cpu->i = false;
        cpu->irqWanted = cls == S65_CLS_IRQ; cpu->nmiWanted = cls == S65_CLS_NMI; cpu->waiting = cls == S65_CLS_WAI_IDLE; cpu->stopped = cls == S65_CLS_STP_IDLE;
        const int used = interp816_runOpcode(cpu);
        const S65Shape *s = shape65_lookup(t, S65_KEY(0, mode, cls, 0), 0);
        if (cls == S65_CLS_WAI_IDLE || cls == S65_CLS_STP_IDLE) {
            /* a waiting or stopped slot: interp816 reports one cycle and makes no bus access (bsnes instructionWait/Stop: each loop pass is `L idle()`); the entry
             * is that cycle, internal, so a wait is published one cycle at a time with the model's rows for it */
            CHECK(s && r.n == 0 && used == 1 && s->used == 1 && s->sh.n == 1 && s->sh.c[0].kind == AOT_CY_INTERNAL);
            continue;
        }
        CHECK(s && s->sh.n == r.n && s->used == (unsigned)used);
        for (unsigned i = 0; s && i < s->sh.n && i < r.n; i++) CHECK(kind_type(s->sh.c[i].kind) == r.ev[i].type);
    }
    interp816_free(cpu);
}

/* ---- the observations of the generator, asserted ---- */
static void check_observations(const Shape65Table *t) {
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        if (shape65_irq_taken_inside(t, (uint8_t)op, mode)) CHECK(!"interrupt taken inside an instruction");
        if (!shape65_irq_taken_at_end(t, (uint8_t)op, mode)) CHECK(!"interrupt not taken at the instruction end");
    }
}

static unsigned row_find(const QmEdge *e, unsigned n, uint32_t off, uint64_t bit, uint32_t back) {
    for (unsigned i = 0; i < n; i++) if (e[i].offset == off && (e[i].cut_mask & bit) && e[i].back == back) return 1;
    return 0;
}
static unsigned any_row(const QmEdge *e, unsigned n, uint64_t bit) { for (unsigned i = 0; i < n; i++) if (e[i].cut_mask & bit) return 1; return 0; }

#define BIT_HDMA QM_EVENT_BIT(QM_EVENT_HALT_HDMA)
#define BIT_REF QM_EVENT_BIT(QM_EVENT_HALT_REFRESH)
#define BIT_DMA QM_EVENT_BIT(QM_EVENT_HALT_DMA)
#define BIT_IRQ QM_EVENT_BIT(QM_EVENT_IRQ)
#define BIT_NMI QM_EVENT_BIT(QM_EVENT_NMI)

static void check_edges(const Shape65Table *tb, const Shape65Table *tf) {
    /* STA abs (native M1): fetch fetch fetch write, nominal 8 clocks each: ends 8 16 24 32 */
    const uint32_t k = S65_KEY(0x8d, 1, S65_CLS_INSN, 0);
    unsigned nb, nf; const QmEdge *eb = shape65_edges(tb, k, 0, &nb), *ef = shape65_edges(tf, k, 0, &nf);
    CHECK(shape65_length(tb, k, 0) == 32 && shape65_length(tf, k, 0) == 32);
    /* HDMA: seen at the end of cycle j (read: also 4 before), taken at the end of the next cycle (lag 1, back = that cycle) */
    CHECK(row_find(eb, nb, 16, BIT_HDMA, 8) && row_find(eb, nb, 24, BIT_HDMA, 8) && row_find(eb, nb, 32, BIT_HDMA, 8));
    /* an event seen before the unit's first cycle (in the previous unit's last cycle, at offset 0) takes the bus at the end of this unit's first cycle:
     * the row {8, back 8} serves due times up to offset 0. Without it a unit published alone lands the halt one cycle later than a composed block. */
    CHECK(row_find(eb, nb, 8, BIT_HDMA, 8));
    /* fpga: HDMA is seen at cycle start + 3 only: one row per cycle with a successor, serving requests up to the cycle's clock 2 (back = distance - 2) */
    CHECK(row_find(ef, nf, 16, BIT_HDMA, 14) && row_find(ef, nf, 24, BIT_HDMA, 14) && row_find(ef, nf, 32, BIT_HDMA, 14) && !row_find(ef, nf, 24, BIT_HDMA, 8));
    { unsigned prev = 0; for (unsigned i = 0; i < nf; i++) if ((ef[i].cut_mask & BIT_HDMA) && ef[i].offset == 8) { prev += (ef[i].flags & QM_EDGE_PREV_CYCLE) && (ef[i].flags >> 8) == 2 && ef[i].back == 8; } CHECK(prev == 1); }   /* the previous unit's last cycle: needs its length */
    /* DMA: only a write cycle starts one; the write is the last cycle (lands in the next unit): the one row is the carried one at the first cycle's end */
    CHECK(row_find(eb, nb, 8, BIT_DMA, 8) && row_find(ef, nf, 8, BIT_DMA, 8));
    { unsigned dma_rows = 0; for (unsigned i = 0; i < nb; i++) dma_rows += (eb[i].cut_mask & BIT_DMA) != 0; CHECK(dma_rows == 1); }
    /* refresh: bsnes at the end of each cycle and 4 before the end of each read; before the write's access at the end of the write */
    CHECK(row_find(eb, nb, 4, BIT_REF, 0) && row_find(eb, nb, 12, BIT_REF, 0) && row_find(eb, nb, 20, BIT_REF, 0) && !row_find(eb, nb, 28, BIT_REF, 0));
    CHECK(row_find(eb, nb, 8, BIT_REF, 0) && row_find(eb, nb, 32, BIT_REF, 0));
    /* fpga: cycle ends only */
    CHECK(!row_find(ef, nf, 4, BIT_REF, 0) && row_find(ef, nf, 8, BIT_REF, 0) && row_find(ef, nf, 32, BIT_REF, 0));
    /* interrupts only at the end, seen at the sample point of the last cycle (8 clocks): bsnes at its start (back 8), fpga 4 clocks after it for an IRQ (back 4) and 1 before it for an NMI (back 9) */
    CHECK(row_find(eb, nb, 32, BIT_IRQ, 8) && row_find(eb, nb, 32, BIT_NMI, 8) && row_find(ef, nf, 32, BIT_IRQ, 4) && row_find(ef, nf, 32, BIT_NMI, 9));
    for (unsigned i = 0; i < nb; i++) if ((eb[i].cut_mask & (BIT_IRQ | BIT_NMI)) && eb[i].offset != 32) CHECK(!"interrupt row inside");
    /* a write cycle: STA dp is F F W (+ DL extra): DMA rows land after the write's successor */
    const uint32_t kw = S65_KEY(0x48, 1, S65_CLS_INSN, 0);   /* PHA: fetch, internal, write */
    unsigned nw; const QmEdge *ew = shape65_edges(tb, kw, 0, &nw);
    CHECK(shape65_length(tb, kw, 0) == 8 + 6 + 8);
    { unsigned dr = 0; for (unsigned i = 0; i < nw; i++) dr += (ew[i].cut_mask & BIT_DMA) != 0; CHECK(dr == 1 && row_find(ew, nw, 8, BIT_DMA, 8)); }   /* the write is the last cycle: only the carried row */
    const uint32_t kj = S65_KEY(0x20, 1, S65_CLS_INSN, 0);   /* JSR abs: write cycles in the middle */
    unsigned nj; const QmEdge *ej = shape65_edges(tb, kj, 0, &nj);
    CHECK(any_row(ej, nj, BIT_DMA));
    /* the refresh at a write's end carries the before-access flag, only under bsnes */
    unsigned fl = 0; for (unsigned i = 0; i < nb; i++) if (eb[i].offset == 32 && (eb[i].cut_mask & BIT_REF) && (eb[i].flags & QM_EDGE_BEFORE_ACCESS)) fl = 1;
    CHECK(fl);
    /* the two references differ in the table's rules and in fpga's own behavior overrides (FPGA_WAI_THREE_INTERNALS: WAI is FIII; user decision 2026-12-09): the
     * hashes differ; the cycle lists are bsnes's except at the override keys, and fpga has the one shape more (FIII) */
    CHECK(shape65_hash(tb) != shape65_hash(tf));
    {
      const ShapeModel *mf = shape_model_find("fpga");
      unsigned ovk = 0, diff = 0;
      for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        int ov = 0;
        for (unsigned i = 0; i < mf->n_insn_overrides; i++) { const S65Override *o = &mf->insn_overrides[i];
          if (o->axis == S65_OV_BEHAVIOR && (o->modes >> mode & 1u)) for (unsigned k = 0; k < o->nops; k++) ov |= o->ops[k] == op; }
        for (unsigned xs = 0; xs < 8; xs++) {
          const S65Shape *x = shape65_lookup(tb, S65_KEY(op, mode, S65_CLS_INSN, 0), xs), *y = shape65_lookup(tf, S65_KEY(op, mode, S65_CLS_INSN, 0), xs);
          const int same = x->sh.n == y->sh.n && x->used == y->used && !memcmp(x->sh.c, y->sh.c, sizeof(AotCycle) * x->sh.n);
          if (ov) ovk++; else diff += !same;
        }
      }
      CHECK(ovk == 5 * 8 && diff == 0);
      CHECK(shape65_shared_storage(tb) != shape65_shared_storage(tf));   /* fpga's overrides are applied to its own copy */
      CHECK(shape65_ndistinct(tf) == shape65_ndistinct(tb) + 1);
    }
    /* the interrupt entries are entries of their own, WAI/STP idle entries are one internal cycle (one wait cycle) */
    CHECK(shape65_lookup(tb, S65_KEY(0, 1, S65_CLS_IRQ, 0), 0)->sh.n == 8 && shape65_lookup(tb, S65_KEY(0, 1, S65_CLS_WAI_IDLE, 0), 0)->sh.n == 1);
    {   /* a wait cycle has the model's rows of an internal cycle: an interrupt end row (sampled at its start under bsnes) and the refresh at its end */
        unsigned nw; const QmEdge *ew = shape65_edges(tb, S65_KEY(0, 1, S65_CLS_WAI_IDLE, 0), 0, &nw);
        int irq_row = 0, ref_row = 0;
        for (unsigned i = 0; i < nw; i++) { if (ew[i].offset == 6 && (ew[i].cut_mask & QM_EVENT_BIT(QM_EVENT_IRQ)) && ew[i].back == 6) irq_row = 1; if (ew[i].offset == 6 && (ew[i].cut_mask & QM_EVENT_BIT(QM_EVENT_HALT_REFRESH))) ref_row = 1; }
        CHECK(shape65_length(tb, S65_KEY(0, 1, S65_CLS_WAI_IDLE, 0), 0) == 6 && irq_row && ref_row);
    }
    /* extras: an index crossing adds the internal cycle to LDA abs,X; DL to LDA dp */
    const unsigned a = shape65_lookup(tb, S65_KEY(0xbd, 1, S65_CLS_INSN, 0), 0)->sh.n, b = shape65_lookup(tb, S65_KEY(0xbd, 1, S65_CLS_INSN, 0), S65_X_CROSS)->sh.n;
    CHECK(b == a + 1);
    CHECK(shape65_lookup(tb, S65_KEY(0xa5, 1, S65_CLS_INSN, 0), S65_X_DL)->sh.n == shape65_lookup(tb, S65_KEY(0xa5, 1, S65_CLS_INSN, 0), 0)->sh.n + 1);
    /* a static extra in the key resolves the same as the lookup extra */
    CHECK(shape65_lookup(tb, S65_KEY(0xbd, 1, S65_CLS_INSN, S65_X_CROSS), 0) == shape65_lookup(tb, S65_KEY(0xbd, 1, S65_CLS_INSN, 0), S65_X_CROSS));
    /* exact edges with real lengths: a fetch at 6 clocks moves the rows */
    uint8_t len[4] = { 6, 6, 6, 8 }; QmEdge ex[64]; uint32_t tot;
    const unsigned ne = shape65_edges_at(tb, k, 0, len, ex, 64, &tot);
    CHECK(tot == 26 && ne != ~0u && row_find(ex, ne, 12, BIT_HDMA, 6) && row_find(ex, ne, 18, BIT_HDMA, 6) && row_find(ex, ne, 26, BIT_HDMA, 8));
}

/* ---- the entries the interpreter conformance step changed (fix/interp-bsnes): E-mode branch cross, interrupt entry shapes ---- */
static void check_conformance_entries(const Shape65Table *t) {
    static const uint8_t brs[] = { 0x10, 0x30, 0x50, 0x70, 0x80, 0x90, 0xb0, 0xd0, 0xf0 };
    for (unsigned bi = 0; bi < sizeof brs; bi++) {
        const unsigned op = brs[bi];
        const unsigned tk = op == 0x80 ? 0 : S65_X_TAKEN;   /* BRA is always taken */
        /* E mode: CROSS is a named extra of the branch, a taken branch across a page has one more (internal) cycle */
        CHECK(shape65_extras_mask(t, (uint8_t)op, 0) & S65_X_CROSS);
        const S65Shape *plain = shape65_lookup(t, S65_KEY(op, 0, S65_CLS_INSN, 0), tk), *cross = shape65_lookup(t, S65_KEY(op, 0, S65_CLS_INSN, 0), tk | S65_X_CROSS);
        CHECK(cross->sh.n == plain->sh.n + 1 && cross->used == plain->used + 1 && cross->sh.c[cross->sh.n - 1].kind == AOT_CY_INTERNAL);
        /* a branch not taken does not cross */
        if (tk) CHECK(shape65_lookup(t, S65_KEY(op, 0, S65_CLS_INSN, 0), S65_X_CROSS)->sh.n == 2);
        /* a static CROSS in the key resolves like the lookup extra */
        CHECK(shape65_lookup(t, S65_KEY(op, 0, S65_CLS_INSN, S65_X_CROSS | tk), 0) == cross);
        /* native modes: no such bit */
        for (unsigned mode = 1; mode < AOT_MODES; mode++) {
            CHECK(!(shape65_extras_mask(t, (uint8_t)op, mode) & S65_X_CROSS));
            CHECK(shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), tk | S65_X_CROSS) == shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), tk));
        }
    }
    /* IRQ and NMI entries: read(PC), internal, [PB], PCh, PCl, P, vector lo, vector hi: 7 cycles in E mode (no PB), 8 native */
    for (unsigned cls = S65_CLS_IRQ; cls <= S65_CLS_NMI; cls++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        const S65Shape *s = shape65_lookup(t, S65_KEY(0, mode, cls, 0), 0);
        const unsigned want = mode == 0 ? 7 : 8;
        CHECK(s->sh.n == want && s->used == want);
        CHECK(s->sh.c[0].kind == AOT_CY_FETCH_OP && s->sh.c[1].kind == AOT_CY_INTERNAL);
        unsigned pushes = 0, vec = 0;
        for (unsigned i = 2; i < s->sh.n; i++) { if (s->sh.c[i].kind == AOT_CY_STACK_WRITE) pushes++; else if (s->sh.c[i].kind == AOT_CY_DATA_READ) vec++; }
        CHECK(pushes == (mode == 0 ? 3u : 4u) && vec == 2);
    }
    /* the idleIRQ substitution is observed for exactly the 2-cycle implied opcodes (a read of PC in the last cycle), in every mode */
    CHECK(shape65_irq_idle_reads_pc(t, 0xea, 1) && shape65_irq_idle_reads_pc(t, 0x0a, 0) && !shape65_irq_idle_reads_pc(t, 0xad, 1));
    /* ... and the variant entry (S65_X_IRQ) is that cycle as a read of PC (operand fetch index 1, PC not moved); the other opcodes ignore the extra */
    static const uint8_t idle_ops[] = { 0x18, 0x38, 0x58, 0x78, 0xb8, 0xd8, 0xf8, 0xaa, 0xa8, 0x8a, 0x9b, 0x98, 0xbb, 0x5b, 0x1b, 0x7b, 0x3b, 0xba, 0x9a, 0x1a, 0x3a, 0xe8, 0xc8, 0xca, 0x88, 0x0a, 0x4a, 0x2a, 0x6a, 0xea, 0xfb };
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        int is_idle = 0; for (unsigned q = 0; q < sizeof idle_ops; q++) if (idle_ops[q] == op) is_idle = 1;
        const S65Shape *plain = shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), 0), *var = shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), S65_X_IRQ);
        CHECK(plain && var && shape65_irq_idle_reads_pc(t, (uint8_t)op, mode) == (bool)is_idle);
        if (!plain || !var) continue;
        if (is_idle) {
            CHECK(plain->sh.n == 2 && var->sh.n == 2 && plain->sh.c[1].kind == AOT_CY_INTERNAL && var->sh.c[0].kind == AOT_CY_FETCH_OP);
            CHECK(var->sh.c[1].kind == AOT_CY_FETCH_OPERAND && var->sh.c[1].idx == 1);
            CHECK(shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, S65_X_IRQ), 0) == var);   /* the key's static extras say the same */
        } else CHECK(var == plain);
    }
}

/* ---- the registry ---- */
static const ShapeCutRule k_fake_rules[] = {
    { QM_EVENT_HALT_HDMA, SHP_CHK_END, 0, "fake: lands at every cycle end" },
    { QM_EVENT_HALT_REFRESH, SHP_CHK_END | SHP_CHK_READ_PRE, 2, "fake: lag 2" },
    { QM_EVENT_IRQ, SHP_CHK_UNIT_END, 0, "fake" },
};
static const ShapeBusRule k_fake_bus[] = { { 0x00, 0xff, 0x0000, 0xffff, 10, 10 } };
static ShapeModel k_fake = { .name = "fake3", .bus = k_fake_bus, .nbus = 1, .internal_clocks = 4, .rules = k_fake_rules, .nrules = 3,
                             .notes = "a third, cycle-accurate fake model with its own tables" };

static void check_registry(void) {
    ShapeModel *b = shape_model_find("bsnes"), *f = shape_model_find("fpga");
    CHECK(b && f && b != f && !strcmp(b->name, "bsnes") && !strcmp(f->name, "fpga"));
    shape_model_select(NULL);
    unsetenv("SNESRECOMP_TIMING_REF");
    CHECK(shape_model_current() == b);                       /* default */
    setenv("SNESRECOMP_TIMING_REF", "fpga", 1); CHECK(shape_model_current() == f);
    setenv("SNESRECOMP_TIMING_REF", "nonsense", 1); CHECK(shape_model_current() == b);   /* as timing_ref.h: any other value is the default */
    unsetenv("SNESRECOMP_TIMING_REF");
    /* the three switches of spec 6.2b through the one resolver: the timing axis picks the model; the behavior axis alone does not */
    setenv("SNESRECOMP_COST_MODEL", "fpga", 1); CHECK(shape_model_current() == f && shape_behavior_current() == b);
    setenv("SNESRECOMP_TIMING_REF", "fpga", 1); setenv("SNESRECOMP_COST_MODEL", "bsnes", 1);
    CHECK(shape_model_current() == b && shape_behavior_current() == f);   /* the axis switch overrides the combined one */
    unsetenv("SNESRECOMP_COST_MODEL"); setenv("SNESRECOMP_EXEC_MODEL", "bsnes", 1);
    CHECK(shape_model_current() == f && shape_behavior_current() == b);
    unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_TIMING_REF");
    CHECK(shape_model_find("fake3") == NULL);
    CHECK(shape_model_register(&k_fake) == 1 && shape_model_register(&k_fake) == 0);
    CHECK(shape_model_find("fake3") == &k_fake);
    setenv("SNESRECOMP_TIMING_REF", "fake3", 1);
    CHECK(shape_model_current() == &k_fake);
    unsetenv("SNESRECOMP_TIMING_REF");
    shape_model_select("fake3");
    const Shape65Table *tf = shape65_for(shape_model_current());
    const QmShapeTable *d = shape65_desc(tf);
    CHECK(!strcmp(d->name, "65816") && d->cls == QM_SHAPE_INSN && d->count == shape65_nkeys(tf) && d->hash == shape65_hash(tf) && d->lookup && d->edges && d->length);
    const Shape65Table *tb = shape65_for(b);
    CHECK(shape65_hash(tf) != shape65_hash(tb) && shape65_shared_storage(tf) == shape65_shared_storage(tb));
    /* its own bus rules and cut rules take effect: STA abs = 3 fetches + write at 10, 10, 10, 10 (internal 4) */
    const uint32_t k = S65_KEY(0x8d, 1, S65_CLS_INSN, 0);
    CHECK(shape65_length(tf, k, 0) == 40);
    unsigned n; const QmEdge *e = shape65_edges(tf, k, 0, &n);
    CHECK(row_find(e, n, 10, BIT_HDMA, 0) && row_find(e, n, 40, BIT_HDMA, 0));
    CHECK(row_find(e, n, 30, BIT_REF, 20) && row_find(e, n, 40, BIT_REF, 20));
    CHECK(row_find(e, n, 20, BIT_REF, 20));   /* lag 2: seen before the first cycle (offset 0), lands at the end of the second */
    shape_model_select(NULL);
    CHECK(shape_model_current() == b);
    /* the built-in models are unchanged by the registration */
    CHECK(shape65_hash(shape65_for(b)) == shape65_hash(tb));
}

/* ---- block composition ---- */
static const QmShapeTable *g_blk_tab;
static void blk_noop(QmParticipant *p) { (void)p; }
static void check_blocks(const Shape65Table *tb) {
    QmBlockMember m[4] = {
        { S65_KEY(0xa9, 1, S65_CLS_INSN, 0), 0x808000, 0 },   /* LDA #  (F F) */
        { S65_KEY(0xaa, 1, S65_CLS_INSN, 0), 0x808002, 0 },   /* TAX    (F I) */
        { S65_KEY(0xe8, 1, S65_CLS_INSN, 0), 0x808003, 0 },   /* INX    (F I) */
        { S65_KEY(0xa5, 1, S65_CLS_INSN, 0), 0x808004, S65_X_DL },   /* LDA dp (F F R) with a runtime DL extra */
    };
    const QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_ROM_MAPPING, 9, m, 4 };
    QmEdge out[128]; QmBlockLayout lay[4]; uint64_t len;
    const QmShapeTable *d = shape65_desc(tb);
    const unsigned ne = qm_block_compose_edges(d, &def, 0, out, 128, &len, lay);
    CHECK(ne != QM_COMPOSE_FAIL && len == 16 + 14 + 14 + 24);
    CHECK(lay[0].first_cycle == 0 && lay[1].first_cycle == 2 && lay[2].first_cycle == 4 && lay[3].first_cycle == 6 && lay[1].clock_offset == 16 && lay[3].clock_offset == 44 && lay[3].runtime && !lay[0].runtime);
    /* member ends are rows */
    unsigned mem = 0; for (unsigned i = 0; i < ne; i++) if (out[i].flags & QM_EDGE_MEMBER_END) mem++;
    CHECK(mem == 4);
    /* interrupts at every member's end (a block's edges are its members' edges, spec 5.4), seen by the start of that member's last cycle (back = its length); the rows from the runtime member on are marked */
    { unsigned irq_rows = 0; for (unsigned i = 0; i < ne; i++) irq_rows += (out[i].cut_mask & BIT_IRQ) != 0;
      CHECK(irq_rows == 4 && row_find(out, ne, 16, BIT_IRQ, 8) && row_find(out, ne, 30, BIT_IRQ, 6) && row_find(out, ne, 44, BIT_IRQ, 6) && row_find(out, ne, 68, BIT_IRQ, 8)); }
    for (unsigned i = 0; i < ne; i++) { if (out[i].offset > 44) CHECK(out[i].flags & QM_EDGE_RUNTIME); else CHECK(!(out[i].flags & QM_EDGE_RUNTIME)); }
    /* a lagged event seen in a member's last cycle lands in the next member's first cycle: HDMA seen at 14 (end of cycle 1 = member 0? ) */
    CHECK(row_find(out, ne, 16 + 8, BIT_HDMA, 8));   /* seen at the end of member 0 (16), lands at the end of member 1's first fetch (24) */
    /* equals the members' own rows concatenated, except rows that cross a member boundary and the interrupt rows */
    unsigned cmp = 0, diff = 0; uint32_t off = 0;
    for (unsigned i = 0; i < 4; i++) {
        unsigned n1; const QmEdge *e1 = shape65_edges(tb, m[i].shape_id, 0, &n1);
        for (unsigned j = 0; j < n1; j++) {
            if (e1[j].cut_mask & (BIT_IRQ | BIT_NMI)) continue;
            cmp++;
            if (!row_find(out, ne, off + e1[j].offset, e1[j].cut_mask & (BIT_HDMA | BIT_REF | BIT_DMA), e1[j].back)) diff++;
        }
        off += shape65_length(tb, m[i].shape_id, 0);
        (void)off;
    }
    /* the members' own lengths here use WRAM nominal for fetches (8): the same as the block's slow ROM fetches */
    CHECK(cmp > 0 && diff == 0);
    /* a block unit on a device whose class points at this table */
    QmParticipant dev; static QmParticipantOps ops; (void)blk_noop;
    memset(&ops, 0, sizeof ops);
    qm_part_init(&dev, &ops, QM_PART_SCPU); dev.shapes[QM_SHAPE_INSN] = d; g_blk_tab = d;
    QmBlockUnit bu; QmEdge buf[128];
    CHECK(qm_block_init(&bu, &qm_block_default_ops, &dev, 1000, &def, 0, buf, 128) && bu.unit.base.length == len && bu.def == &def);
    /* every definition source is the same struct: a RAM-image block with the same members composes the same */
    const QmBlockDef rdef = { QM_BLK_RAM_IMAGE, QM_BLKV_BYTES_COMPARE, 9, m, 4 };
    QmEdge buf2[128]; QmBlockUnit bu2;
    CHECK(qm_block_init(&bu2, &qm_block_default_ops, &dev, 0, &rdef, 0, buf2, 128) && bu2.edge_count == bu.edge_count);
    for (unsigned i = 0; i < bu.edge_count && i < bu2.edge_count; i++) CHECK(buf[i].offset == buf2[i].offset && buf[i].cut_mask == buf2[i].cut_mask && buf[i].back == buf2[i].back && buf[i].flags == buf2[i].flags);
    /* find_edge through the composed rows: an HDMA due inside member 0 lands after member 1's first cycle */
    CHECK(qm_unit_find_edge(&bu.unit, 1000 + 10, QM_EVENT_HALT_HDMA) == 1000 + 24);
    /* an unknown shape id is refused */
    QmBlockMember bad[1] = {{ S65_KEY(0, 7, 0, 0), 0, 0 }}; const QmBlockDef bdef = { QM_BLK_L2_CACHE, QM_BLKV_NO_WRITE_SEEN, 0, bad, 1 };
    CHECK(!qm_block_init(&bu, &qm_block_default_ops, &dev, 0, &bdef, 0, buf, 128));
}

/* ---- the bus timing rule against its copies ---- */
static unsigned bsnes_oracle(uint32_t a, int fast) {   /* cpu-memory.cpp read(): the decode, transcribed */
    if (a & 0x408000) return ((a & 0x800000) && fast) ? 6 : 8;
    if ((a + 0x6000) & 0x4000) return 8;
    if ((a - 0x4000) & 0x7e00) return 6;
    return 12;
}
extern uint32_t cpu_region_speed(uint32_t adr);
extern int g_memsel;
static void check_bus(const ShapeModel *m) {
    unsigned bad_o = 0, bad_a = 0, bad_h = 0, bad_c = 0;
    for (uint32_t a = 0; a < 0x1000000u; a += 0x101u) {   /* every bank, every page of the offset space, and the region edges below */
        for (int fast = 0; fast < 2; fast++) {
            const unsigned s = shape_bus_clocks(m, a, fast);
            if (s != bsnes_oracle(a, fast)) bad_o++;
            if (s != aot_region_speed_for(a, fast)) bad_a++;
            if (s != (unsigned)snes_region_speed(a, fast)) bad_h++;
            g_memsel = fast;
            if (s != cpu_region_speed(a)) bad_c++;
        }
    }
    static const uint16_t edges[] = { 0, 0x1fff, 0x2000, 0x3fff, 0x4000, 0x41ff, 0x4200, 0x5fff, 0x6000, 0x7fff, 0x8000, 0xffff };
    for (unsigned b = 0; b < 256; b++) for (unsigned i = 0; i < sizeof edges / sizeof edges[0]; i++) for (int fast = 0; fast < 2; fast++) {
        const uint32_t a = ((uint32_t)b << 16) | edges[i];
        const unsigned s = shape_bus_clocks(m, a, fast);
        if (s != bsnes_oracle(a, fast)) bad_o++;
        if (s != aot_region_speed_for(a, fast)) bad_a++;
        if (s != (unsigned)snes_region_speed(a, fast)) bad_h++;
        g_memsel = fast; if (s != cpu_region_speed(a)) bad_c++;
    }
    printf("  bus rule (%s) vs bsnes cpu-memory.cpp: %u differences; aot_region_speed_for: %u; snes_cycles.h snes_region_speed: %u; cpu_state.c cpu_region_speed: %u\n", m->name, bad_o, bad_a, bad_h, bad_c);
    CHECK(bad_o == 0 && bad_a == 0 && bad_h == 0 && bad_c == 0);
}

/* ---- the hand-written models against the table (listed, nothing changed) ---- */
static void compare_models(const Shape65Table *t) {
    const bool list = getenv("SHAPE65_LIST") != NULL;
    unsigned dis = 0, total = 0, bpage = 0;
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) for (unsigned x = 0; x < S65_X_COUNT; x++) {
        const unsigned mask = shape65_extras_mask(t, (uint8_t)op, mode);
        if (x & ~mask) continue;    /* an extra this opcode does not have */
        const int e = mode == 0, mm = mode <= 2, xx = mode == 0 || mode == 1 || mode == 3;
        if (op == 0x44 || op == 0x54) continue;   /* the block moves: the model's 7 is per byte, the table's one iteration */
        const unsigned n = shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), x)->sh.n;
        const unsigned h = (unsigned)snes_instr_cpu_cycles((uint8_t)op, mm, xx, e, !!(x & S65_X_DL), !!(x & S65_X_CROSS), !!(x & S65_X_TAKEN), 0);
        total++;
        if (h != n) { dis++; if (list) printf("    snes_cycles.h:snes_instr_cpu_cycles op %02x mode %u extras %u: model %u, table %u\n", op, mode, x, h, n); }
    }
    /* the page-crossing branch in emulation mode (model: +1 when taken and the target is on another page; interp816: no such charge) */
    static const uint8_t brs[] = { 0x10, 0x30, 0x50, 0x70, 0x80, 0x90, 0xb0, 0xd0, 0xf0 };
    for (unsigned bi = 0; bi < sizeof brs; bi++) {
        const unsigned op = brs[bi];
        const unsigned xs = op == 0x80 ? 0 : S65_X_TAKEN;
        const unsigned n = shape65_lookup(t, S65_KEY(op, 0, S65_CLS_INSN, 0), xs)->sh.n;
        const unsigned hp = (unsigned)snes_instr_cpu_cycles((uint8_t)op, 1, 1, 1, 0, 0, 1, 1);
        if (hp != n) { bpage++; if (list) printf("    snes_cycles.h branch page cross in E op %02x: model %u, table %u (table: CROSS extra)\n", op, hp, n); }
    }
    printf("  snes_cycles.h vs table: %u of %u keys disagree; branch taken+page cross in E (table CROSS extra vs model): %u opcodes\n", dis, total, bpage);
    /* the interrupt entry formula (cpu_state.h cpu_interrupt_entry_clocks): opcode-address read, 6 clocks internal, 3 (E) or 4 (native) pushes, 2 vector bytes */
    for (unsigned mode = 0; mode < AOT_MODES; mode += 1) {
        const unsigned formula = 1 + 1 + (mode == 0 ? 3 : 4) + 2;
        const S65Shape *s = shape65_lookup(t, S65_KEY(0, mode, S65_CLS_IRQ, 0), 0);
        if (mode <= 1) printf("  interrupt entry %s: formula %u cycles (PC read, internal, %u pushes, 2 vector), interp816 %u bus cycles, reports %u\n", mode == 0 ? "emulation" : "native", formula, mode == 0 ? 3 : 4, s->sh.n, s->used);
    }
}

int main(void) {
    int models = 0;
    printf("shape65: the 65816 shape table with edges, per timing model\n");
    ShapeModel *mb = shape_model_find("bsnes"), *mf = shape_model_find("fpga");
    const Shape65Table *tb = shape65_for(mb), *tf = shape65_for(mf);
    for (unsigned i = 0; i < shape_model_count(); i++) models++;
    printf("  models registered: %d\n", models);
    for (unsigned i = 0; i < 2; i++) {
        const ShapeModel *m = i ? mf : mb; const Shape65Table *t = i ? tf : tb;
        printf("  %-5s keys %u distinct shapes %u edge lists %u hash %016llx\n", m->name, shape65_nkeys(t), shape65_ndistinct(t), shape65_edge_lists(t), (unsigned long long)shape65_hash(t));
    }
    printf("table vs interp816, random state, both references\n");
    for (unsigned i = 0; i < 2; i++) {
        const Shape65Table *t = i ? tf : tb;
        const unsigned before = g_fail; const unsigned c = check_table(t, 48); check_special(t);
        printf("  %s: %u runs, %u failures\n", i ? "fpga" : "bsnes", c, g_fail - before);
    }
    printf("observations (interrupts taken only at an instruction end)\n"); check_observations(tb);
    printf("rebuild is identical\n");
    { Shape65Table *t2 = shape65_build(mb); CHECK(shape65_hash(t2) == shape65_hash(tb)); shape65_free(t2); }
    printf("hash pinned per reference\n");
    if (GOLDEN_BSNES) CHECK(shape65_hash(tb) == GOLDEN_BSNES);
    if (GOLDEN_FPGA) CHECK(shape65_hash(tf) == GOLDEN_FPGA);
    printf("conformance entries (E-mode branch cross, interrupt entry shapes)\n"); check_conformance_entries(tb); check_conformance_entries(tf);
    printf("edges\n"); check_edges(tb, tf);
    printf("bus timing rule\n"); check_bus(mb); check_bus(mf);
    printf("block composition\n"); check_blocks(tb);
    printf("hand-written models vs table (listed, nothing changed)\n"); compare_models(tb);
    printf("registry\n"); check_registry();
    if (g_fail) { printf("shape65: FAILURES %u\n", g_fail); return 1; }
    printf("shape65: all passed\n");
    return 0;
}
