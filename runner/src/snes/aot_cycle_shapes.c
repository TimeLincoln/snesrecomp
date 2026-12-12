/* See aot_cycle_shapes.h. The table is derived from interp816 by probing, never written by hand. */
#include "aot_cycle_shapes.h"
#include "interp816.h"
#include <stdlib.h>
#include <string.h>

enum { EV_READ, EV_WRITE, EV_IDLE };
typedef struct { uint8_t type, grp; uint32_t addr; } ProbeEv;   /* grp: 0 byte access, 1/2 first/second byte of a word */
typedef struct {
    ProbeEv ev[64];
    unsigned n;
    bool overflow;
    int pending;            /* bytes left of a word access announced by the word hook */
    bool hi_first, cur_hi_first;
    uint8_t code[4];
    unsigned hi_flags[64];  /* per event: which byte of a word this is (1 = high) */
} Probe;

#define PROBE_PC   0x9000u
#define PROBE_PB   0x80u
#define PROBE_SP   0x1f0u

static void probe_add(Probe *p, uint8_t type, uint32_t adr) {
    if (p->n >= 64) { p->overflow = true; return; }
    ProbeEv *e = &p->ev[p->n];
    e->type = type; e->addr = adr;
    e->grp = 0;
    p->hi_flags[p->n] = 0;
    if (type != EV_IDLE && p->pending > 0) {
        e->grp = (uint8_t)(3 - p->pending);   /* 2 left -> first (1), 1 left -> second (2) */
        const bool second = e->grp == 2;
        p->hi_flags[p->n] = (second ? !p->hi_first : p->hi_first) ? 1u : 0u;
        p->pending--;
    }
    p->n++;
}
/* Memory the probe reads back: the instruction bytes, else bytes that make every pointer 0x12fe (even address low,
 * odd high) so an indexed access by 2 crosses a page and by 0 does not. */
static uint8_t probe_read(void *mem, uint32_t adr) {
    Probe *p = mem;
    probe_add(p, EV_READ, adr);
    if ((adr >> 16) == PROBE_PB && ((adr - PROBE_PC) & 0xffffu) < 4u) return p->code[(adr - PROBE_PC) & 3u];
    return (adr & 1u) ? 0x12 : 0xfe;
}
static void probe_write(void *mem, uint32_t adr, uint8_t v) { (void)v; probe_add(mem, EV_WRITE, adr); }
static void probe_idle(void *mem) { probe_add(mem, EV_IDLE, 0); }
static bool probe_read_word(void *mem, uint32_t l, uint32_t h, uint16_t *out) {
    Probe *p = mem; (void)l; (void)h; (void)out;
    p->pending = 2; p->hi_first = false;
    return false;   /* no access made: interp816 does the two byte reads */
}
static bool probe_write_word(void *mem, uint32_t l, uint32_t h, uint16_t v, bool reversed) {
    Probe *p = mem; (void)l; (void)h; (void)v;
    p->pending = 2; p->hi_first = reversed;
    return false;
}

static bool in_fetch(uint32_t adr) { return (adr >> 16) == PROBE_PB && ((adr - PROBE_PC) & 0xffffu) < 4u; }
static bool in_stack(uint32_t adr) { return adr >= PROBE_SP - 4u && adr <= PROBE_SP + 4u; }

/* Run `opcode` once and turn its events into a shape. */
static bool probe_shape(Interp816 *cpu, Probe *p, uint8_t opcode, unsigned mode, bool dl, bool cross, unsigned flags,
                        AotShape *out, bool *taken_out) {
    memset(p, 0, sizeof *p);
    p->code[0] = opcode; p->code[1] = 0xfe; p->code[2] = 0x12; p->code[3] = 0x41;
    /* A short branch: with `cross` its target is on the previous page (-3 from the next instruction's address 0x9002 is
     * 0x8fff), else on the same page (-2); a taken branch in emulation mode costs one more cycle when it crosses. */
    if ((opcode & 0x1fu) == 0x10u || opcode == 0x80u) p->code[1] = cross ? 0xfd : 0xfe;
    const Interp816Ops *ops = cpu->ops;   /* the variant interp816 picks on first use is kept across the clears: the environment is read once per CPU, not once per probe */
    memset(cpu, 0, sizeof *cpu);
    cpu->ops = ops;
    cpu->mem = p; cpu->read = probe_read; cpu->write = probe_write; cpu->idle = probe_idle;
    cpu->read_word = probe_read_word; cpu->write_word = probe_write_word;
    cpu->brkHookEnabled = false;
    cpu->e = mode == 0;
    cpu->mf = mode == 0 || mode == 1 || mode == 2;
    cpu->xf = mode == 0 || mode == 1 || mode == 3;
    cpu->a = 0x1234; cpu->x = cpu->y = cross ? 2 : 0;
    cpu->sp = PROBE_SP; cpu->pc = PROBE_PC; cpu->k = PROBE_PB; cpu->db = 0x40;
    cpu->dp = dl ? 2 : 0;
    cpu->n = flags & 1; cpu->v = (flags >> 1) & 1; cpu->z = (flags >> 2) & 1; cpu->c = (flags >> 3) & 1;
    const int used = interp816_replayOpcode(cpu);
    *taken_out = (uint16_t)(cpu->pc) != (uint16_t)(PROBE_PC + 2u);
    if (p->overflow || p->n == 0 || p->n > AOT_SHAPE_MAX_CYCLES || (unsigned)used != p->n) return false;
    memset(out, 0, sizeof *out);
    unsigned nd = 0, ns = 0;
    for (unsigned i = 0; i < p->n; i++) {
        const ProbeEv *e = &p->ev[i];
        AotCycle *c = &out->c[i];
        if (e->type == EV_IDLE) { c->kind = AOT_CY_INTERNAL; continue; }
        const bool rd = e->type == EV_READ;
        if (in_fetch(e->addr)) {
            const unsigned off = (unsigned)((e->addr - PROBE_PC) & 0xffffu);
            c->kind = off == 0 ? AOT_CY_FETCH_OP : AOT_CY_FETCH_OPERAND;
            c->idx = (uint8_t)off;
            if (off + 1u > out->len) out->len = (uint8_t)(off + 1u);
            continue;
        }
        const bool stack = in_stack(e->addr);
        c->kind = stack ? (rd ? AOT_CY_STACK_READ : AOT_CY_STACK_WRITE) : (rd ? AOT_CY_DATA_READ : AOT_CY_DATA_WRITE);
        unsigned *ord = stack ? &ns : &nd;
        if (e->grp == 2) { c->idx = (uint8_t)(*ord - 1u); }
        else c->idx = (uint8_t)(*ord)++;
        if (e->grp) { c->word = 1; c->hi = (uint8_t)p->hi_flags[i]; }
    }
    out->n = (uint8_t)p->n; out->n_data = (uint8_t)nd; out->n_stack = (uint8_t)ns;
    return true;
}

static unsigned shape_intern(AotShapeTable *t, unsigned *cap, const AotShape *s) {
    for (unsigned i = 0; i < t->nshapes; i++) if (!memcmp(&t->shapes[i], s, sizeof *s)) return i;
    if (t->nshapes == *cap) {
        *cap = *cap ? *cap * 2u : 256u;
        t->shapes = realloc(t->shapes, *cap * sizeof *t->shapes);
        if (!t->shapes) abort();
    }
    t->shapes[t->nshapes] = *s;
    return t->nshapes++;
}

AotShapeTable *aot_shape_table_build(void) {
    AotShapeTable *t = calloc(1, sizeof *t);
    Probe *p = calloc(1, sizeof *p);
    Interp816 cpu; cpu.ops = NULL;
    unsigned cap = 0;
    if (!t || !p) abort();
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++)
    for (unsigned x = 0; x < AOT_X_COUNT; x++) {
        const bool dl = x & AOT_X_DL, cross = x & AOT_X_CROSS, want_taken = x & AOT_X_TAKEN;
        /* Whether a branch is taken depends on the flags: try all 16 and take the longest (taken) or shortest. */
        AotShape best, s;
        bool have = false;
        for (unsigned f = 0; f < 16; f++) {
            bool tk;
            if (!probe_shape(&cpu, p, (uint8_t)op, mode, dl, cross, f, &s, &tk)) abort();
            if (!have || (want_taken ? s.n > best.n : s.n < best.n)) { best = s; have = true; }
        }
        t->index[op][mode][x] = (uint16_t)shape_intern(t, &cap, &best);
    }
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        unsigned m = 0;
        for (unsigned x = 0; x < AOT_X_COUNT; x++)
            for (unsigned b = 1; b < AOT_X_COUNT; b <<= 1)
                if (t->index[op][mode][x] != t->index[op][mode][x ^ b]) m |= b;
        t->mask[op][mode] = (uint8_t)m;
    }
    free(p);
    return t;
}

void aot_shape_table_free(AotShapeTable *t) { if (t) { free(t->shapes); free(t); } }

uint64_t aot_shape_table_hash(const AotShapeTable *t) {
    uint64_t h = 1469598103934665603ull;
#define MIX(v) do { h ^= (uint64_t)(uint8_t)(v); h *= 1099511628211ull; } while (0)
    for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++)
    for (unsigned x = 0; x < AOT_X_COUNT; x++) {
        const AotShape *s = &t->shapes[t->index[op][mode][x]];
        MIX(s->n); MIX(s->n_data); MIX(s->n_stack); MIX(s->len);
        for (unsigned i = 0; i < s->n; i++) { MIX(s->c[i].kind); MIX(s->c[i].idx); MIX(s->c[i].word); MIX(s->c[i].hi); }
    }
#undef MIX
    return h;
}

const AotShape *aot_shape_table_lookup(const AotShapeTable *t, uint8_t opcode, bool e, bool m, bool x, unsigned extras) {
    return &t->shapes[t->index[opcode][aot_shape_mode(e, m, x)][extras & (AOT_X_COUNT - 1u)]];
}

static AotShapeTable *s_table;
void aot_cycle_shapes_init(void) { if (!s_table) s_table = aot_shape_table_build(); }
const AotShape *aot_cycle_shape(uint8_t opcode, bool e, bool m, bool x, unsigned extras) {
    aot_cycle_shapes_init();
    return aot_shape_table_lookup(s_table, opcode, e, m, x, extras);
}
unsigned aot_cycle_shape_extras_mask(uint8_t opcode, bool e, bool m, bool x) {
    aot_cycle_shapes_init();
    return s_table->mask[opcode][aot_shape_mode(e, m, x)];
}

unsigned aot_shape_expand(const AotShape *s, uint32_t pc24, const AotAccess *data, const AotAccess *stack,
                          AotBusCycle out[AOT_SHAPE_MAX_CYCLES]) {
    uint32_t prev = pc24;
    for (unsigned i = 0; i < s->n; i++) {
        const AotCycle *c = &s->c[i];
        AotBusCycle *o = &out[i];
        o->kind = c->kind;
        switch (c->kind) {
        case AOT_CY_FETCH_OP: case AOT_CY_FETCH_OPERAND:
            o->read = true; o->addr = (pc24 & 0xff0000u) | ((pc24 + c->idx) & 0xffffu); break;
        case AOT_CY_DATA_READ: case AOT_CY_DATA_WRITE: {
            const AotAccess *a = &data[c->idx];
            o->read = c->kind == AOT_CY_DATA_READ; o->addr = c->hi ? a->hi : a->lo; break; }
        case AOT_CY_STACK_READ: case AOT_CY_STACK_WRITE: {
            const AotAccess *a = &stack[c->idx];
            o->read = c->kind == AOT_CY_STACK_READ; o->addr = c->hi ? a->hi : a->lo; break; }
        default:
            o->read = false; o->addr = prev; break;
        }
        prev = o->addr;
    }
    return s->n;
}

/* The dynamic extras the emitted code charged (D.l != 0, branch taken, page cross), from the record: the part of the
 * expansion that picks the shape. False with *why set when the record does not fit the opcode. */
bool aot_record_extras(const AotRecord *r, uint8_t opcode, unsigned *extras_out, int *why) {
    const bool e = r->e, m = r->m, x = r->x;
    *why = AOT_REC_OK;
    if (!r->charges) { *why = AOT_REC_BAD_CHARGES; return false; }
    if (r->n > AOT_REC_MAX_ACCESSES) { *why = AOT_REC_OVERFLOW; return false; }
    /* The extras the emitted code charged: D.l first (known from the register), the rest is the one other extra
     * this opcode has (a branch's taken, an index page cross). */
    const unsigned mask = aot_cycle_shape_extras_mask(opcode, e, m, x);
    unsigned extras = 0, left = (unsigned)r->charges - 1u;
    if ((mask & AOT_X_DL) && r->dl && left) { extras |= AOT_X_DL; left--; }
    if (left) {
        if (mask & AOT_X_TAKEN) extras |= AOT_X_TAKEN;
        else if (mask & AOT_X_CROSS) extras |= AOT_X_CROSS;
        left--;
    } else if (mask & AOT_X_TAKEN) {
        /* no dynamic charge: a branch the compiler resolved statically as taken folded its cycle into the precharge.
         * Taken_hint (from the precharge's clocks) decides; without it the next pc (a branch to the next instruction
         * is the one case it cannot tell) */
        const AotShape *s0 = aot_cycle_shape(opcode, e, m, x, 0);
        if (r->taken_hint) { if (r->taken_hint == 2) extras |= AOT_X_TAKEN; }
        else if (s0 && (uint16_t)r->next_pc24 != (uint16_t)(r->pc24 + s0->len)) extras |= AOT_X_TAKEN;
    }
    if (left) { *why = AOT_REC_BAD_EXTRAS; return false; }
    *extras_out = extras;
    return true;
}

static unsigned aot_record_expand_impl(const AotRecord *r, uint8_t opcode, AotBusCycle out[AOT_SHAPE_MAX_CYCLES], int *why, bool prefix) {
    const bool e = r->e, m = r->m, x = r->x;
    unsigned extras = 0;
    *why = AOT_REC_OK;
    if (!r->charges && prefix) return 0;
    if (!aot_record_extras(r, opcode, &extras, why)) return 0;
    const AotShape *s = aot_cycle_shape(opcode, e, m, x, extras);
    if (!s) { *why = AOT_REC_BAD_EXTRAS; return 0; }
    /* The captured accesses are in program order, which is the order of the shape's first touches. The shape counts a
     * stack push or pull as single bytes (a word push is two accesses, high byte first) and a data word as one
     * access; the helpers report one access per call (a byte, or a word's two bytes low first). A byte of the shape
     * takes the next byte of the record: a pushed word's high byte first, as interp816 pushes. */
    AotAccess data[16], stack[16];
    memset(data, 0, sizeof data); memset(stack, 0, sizeof stack);
    unsigned k = 0, sub = 0;
    uint16_t seen_d = 0, seen_s = 0;
    unsigned upto = s->n;   /* prefix: cycles through the last assigned access */
    for (unsigned i = 0; i < s->n; i++) {
        const AotCycle *c = &s->c[i];
        const bool is_d = c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_DATA_WRITE;
        const bool is_s = c->kind == AOT_CY_STACK_READ || c->kind == AOT_CY_STACK_WRITE;
        if (!is_d && !is_s) continue;
        uint16_t *seen = is_d ? &seen_d : &seen_s;
        if (*seen & (1u << c->idx)) continue;
        if (prefix && k >= r->n) { upto = i; break; }   /* the access this cycle makes is not captured yet */
        *seen |= (uint16_t)(1u << c->idx);
        const bool wr = c->kind == AOT_CY_DATA_WRITE || c->kind == AOT_CY_STACK_WRITE;
        AotAccess *dst = is_d ? &data[c->idx] : &stack[c->idx];
        if (k >= r->n || r->acc[k].write != wr) { *why = AOT_REC_BAD_ACCESSES; return 0; }
        const AotRecAccess *a = &r->acc[k];
        const uint32_t lo = a->addr, hi = (a->addr & 0xff0000u) | ((a->addr + 1u) & 0xffffu);
        if (c->word) {
            if (a->width != 2 || sub) { *why = AOT_REC_BAD_ACCESSES; return 0; }
            dst->lo = lo; dst->hi = hi; k++;
        } else if (a->width == 1) {
            if (sub) { *why = AOT_REC_BAD_ACCESSES; return 0; }
            dst->lo = lo; k++;
        } else {
            dst->lo = (wr && is_s) == !sub ? hi : lo;   /* a push: the high byte, then the low */
            if (++sub == 2) { sub = 0; k++; }
        }
    }
    if (prefix) {
        /* through the last cycle that touches a captured access: the cycles after it (internal ones) wait for the next */
        unsigned last = 0;
        for (unsigned i = 0; i < upto; i++) {
            const AotCycle *c = &s->c[i];
            if (c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_DATA_WRITE || c->kind == AOT_CY_STACK_READ || c->kind == AOT_CY_STACK_WRITE)
                last = i + 1;
        }
        if (!last) return 0;
        AotBusCycle full[AOT_SHAPE_MAX_CYCLES];
        aot_shape_expand(s, r->pc24, data, stack, full);
        memcpy(out, full, last * sizeof out[0]);
        return last;
    }
    if (k != r->n || sub) { *why = AOT_REC_BAD_ACCESSES; return 0; }
    return aot_shape_expand(s, r->pc24, data, stack, out);
}

unsigned aot_record_expand(const AotRecord *r, uint8_t opcode, AotBusCycle out[AOT_SHAPE_MAX_CYCLES], int *why) {
    return aot_record_expand_impl(r, opcode, out, why, false);
}

unsigned aot_record_expand_prefix(const AotRecord *r, uint8_t opcode, AotBusCycle out[AOT_SHAPE_MAX_CYCLES], int *why) {
    return aot_record_expand_impl(r, opcode, out, why, true);
}

/* ---- Pattern locks (see aot_cycle_shapes.h) ---- */
unsigned aot_lock_mem_class(uint32_t cpu) {
    /* sa1.c: sa1_rom_address, then BW-RAM (the S-CPU's views), then I-RAM */
    if ((cpu & 0x408000u) == 0x008000u || (cpu & 0xc00000u) == 0xc00000u) return AOT_MEM_ROM;
    if ((cpu & 0x40e000u) == 0x006000u || (cpu & 0xf00000u) == 0x400000u) return AOT_MEM_BWRAM;
    if ((cpu & 0x40f800u) == 0x003000u) return AOT_MEM_IRAM;
    return AOT_MEM_OTHER;
}

/* cpu_state.c cpu_region_speed with MEMSEL as a parameter. */
unsigned aot_region_speed_for(uint32_t adr, bool fast) {
    const uint8_t bank = (uint8_t)(adr >> 16);
    const uint16_t a = (uint16_t)adr;
    if (bank >= 0x40 && bank <= 0x7f) return 8;
    if (bank >= 0xc0) return fast ? 6 : 8;
    if (a >= 0x8000) {
        if (bank <= 0x3f) return 8;
        return fast ? 6 : 8;
    }
    if (a < 0x2000) return 8;
    if (a < 0x4000) return 6;
    if (a < 0x4200) return 12;
    if (a < 0x6000) return 6;
    return 8;
}

bool aot_lock_from_cycles(const AotBusCycle *c, unsigned n, bool fast, AotLockCycles *out) {
    if (!n || n > AOT_LOCK_MAX) return false;
    out->n = (uint8_t)n; out->own = 0;
    uint8_t mem = AOT_MEM_OTHER;
    uint32_t last = c[0].addr;
    for (unsigned i = 0; i < n; i++) {
        if (c[i].kind == AOT_CY_INTERNAL) out->len[i] = 6;
        else {
            out->len[i] = (uint8_t)aot_region_speed_for(c[i].addr, fast);
            mem = (uint8_t)aot_lock_mem_class(c[i].addr);
            last = c[i].addr & 0xffffffu;
        }
        out->mem[i] = mem;
        out->own = (uint16_t)(out->own + out->len[i]);
    }
    out->first_addr = c[0].addr & 0xffffffu;
    out->last_addr = last;
    return true;
}

typedef struct { uint32_t pc24; uint16_t key; AotLockCycles v; bool valid; } LockCacheEnt;
enum { LOCK_CACHE = 1024 };
static LockCacheEnt s_lock_cache[LOCK_CACHE];

bool aot_lock_from_record(const AotRecord *r, uint8_t opcode, bool fast, AotLockCycles *out, int *why) {
    unsigned extras;
    if (!aot_record_extras(r, opcode, &extras, why)) return false;
    const AotShape *s = aot_cycle_shape(opcode, r->e, r->m, r->x, extras);
    if (!s) { *why = AOT_REC_BAD_EXTRAS; return false; }
    if (!s->n_data && !s->n_stack) {
        /* every cycle is a fetch or internal: the pc and the shape say it all */
        const uint16_t key = (uint16_t)(opcode | (aot_shape_mode(r->e, r->m, r->x) << 8) | (extras << 11) | ((fast ? 1u : 0u) << 15));
        LockCacheEnt *ce = &s_lock_cache[((r->pc24 * 2654435761u) >> 8 ^ key) % LOCK_CACHE];
        if (ce->valid && ce->pc24 == r->pc24 && ce->key == key) { *out = ce->v; return true; }
        AotBusCycle cy[AOT_SHAPE_MAX_CYCLES];
        AotAccess none[1] = {{0, 0}};
        aot_shape_expand(s, r->pc24, none, none, cy);
        if (!aot_lock_from_cycles(cy, s->n, fast, out)) { *why = AOT_REC_BAD_ACCESSES; return false; }
        ce->pc24 = r->pc24; ce->key = key; ce->v = *out; ce->valid = true;
        return true;
    }
    AotBusCycle cy[AOT_SHAPE_MAX_CYCLES];
    const unsigned n = aot_record_expand(r, opcode, cy, why);
    if (!n) return false;
    return aot_lock_from_cycles(cy, n, fast, out);
}

bool aot_block_shape_compose(const AotBlockInsn *insns, unsigned ninsn, AotBlockShape *out) {
    out->n = 0;
    uint8_t prev_mem = 0xff;   /* the previous cycle's memory, 0xff: not static */
    for (unsigned k = 0; k < ninsn; k++) {
        const AotBlockInsn *in = &insns[k];
        const AotShape *s = aot_cycle_shape(in->opcode, in->e, in->m, in->x, in->extras);
        if (!s || out->n + s->n > AOT_BLOCK_MAX_CYCLES) return false;
        for (unsigned i = 0; i < s->n; i++) {
            const AotCycle *c = &s->c[i];
            AotBlockCycle *o = &out->c[out->n++];
            o->kind = c->kind;
            o->dyn = c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_DATA_WRITE || c->kind == AOT_CY_STACK_READ ||
                     c->kind == AOT_CY_STACK_WRITE;
            if (c->kind == AOT_CY_FETCH_OP || c->kind == AOT_CY_FETCH_OPERAND) {
                const uint32_t a = (in->pc24 & 0xff0000u) | ((in->pc24 + c->idx) & 0xffffu);
                o->mem = prev_mem = (uint8_t)aot_lock_mem_class(a);
                o->len_slow = (uint8_t)aot_region_speed_for(a, false);
                o->len_fast = (uint8_t)aot_region_speed_for(a, true);
            } else if (o->dyn) {
                o->mem = 0xff; o->len_slow = o->len_fast = 0; prev_mem = 0xff;
            } else {   /* internal */
                o->mem = prev_mem; o->len_slow = o->len_fast = 6;
            }
        }
    }
    return true;
}
