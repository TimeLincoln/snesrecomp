/*
 * Compiled SA-1 code: the runtime half (designs/sa1-compile.md, sections 1 and 4). Included by sa1.c, after sa1_step_end and
 * before sa1_sync_timed, because it uses the file-static machinery of the SA-1 model (sa1_access, sa1_event, loop_read,
 * sa1_bus_write_raw, sa1_step_end, ...): a compiled instruction is made by the same functions the interpreter makes it with,
 * so the two tiers cannot disagree about waits, the ROM controller, the loop template, the timer or the interrupt poll.
 *
 * One compiled instruction (sa1c_step):
 *   1. the body (generated) runs on a CpuState copy: values by peeks, accesses recorded, writes buffered, extras set;
 *   2. the shape table (aot_cycle_shapes, probed from interp816) turns the instruction + extras + recorded addresses into
 *      its bus cycles in order; each cycle is timed by sa1_access / sa1_event, the calls the interpreter's bus makes;
 *   3. if no access reaches the catch-up target the writes and registers are committed and sa1_step_end ends the step as it
 *      ends an interpreted one; otherwise nothing has changed (the ROM controller is restored) and sa1_step makes the
 *      instruction, with its partial/replay rules.
 */

#if defined(__GNUC__) || defined(__clang__)
#define SA1C_WEAK __attribute__((weak))
#else
#define SA1C_WEAK
#endif

#include "aot_cycle_shapes.h"

/* Weak: a link without aot_cycle_shapes.c (unit tests of the plain SA-1) simply has no compiled tier. */
extern const AotShape *aot_cycle_shape(uint8_t opcode, bool e, bool m, bool x, unsigned extras) SA1C_WEAK;
extern unsigned aot_shape_expand(const AotShape *s, uint32_t pc24, const AotAccess *data, const AotAccess *stack,
                                 AotBusCycle out[AOT_SHAPE_MAX_CYCLES]) SA1C_WEAK;
extern void aot_cycle_shapes_init(void) SA1C_WEAK;
const Sa1cTable *sa1c_generated_table(void) SA1C_WEAK;
const Sa1cTable *sa1c_generated_table(void) { return NULL; }

_Static_assert((int)SA1C_X_DL == (int)AOT_X_DL && (int)SA1C_X_CROSS == (int)AOT_X_CROSS && (int)SA1C_X_TAKEN == (int)AOT_X_TAKEN, "extras bits");

static inline Sa1C *sa1c_S(CpuState *cpu) { return (Sa1C *)(void *)cpu; }

/* ---- Side-effect-free memory peek (the sa1_bus_read_raw map without open bus, extra_cycles and register effects) ---------- */

static uint8_t sa1c_peek_raw(Sa1 *sa1, uint32_t address, uint8_t open_bus, bool *effect) {
  const uint8_t bank = (uint8_t)(address >> 16), canonical = bank & 0x7f;
  const uint16_t lo = (uint16_t)address;
  *effect = false;
  if (sa1_vector_address(sa1, address)) { *effect = true; return 0; }
  if (canonical < 0x40 && lo >= 0x2200 && lo < 0x2400) {
    if (lo == 0x2302 || lo == 0x230c || lo == 0x230d) { *effect = true; return 0; }   /* latch, variable-length port */
    return io_read_sa1(sa1, lo);
  }
  if (canonical < 0x40 && (lo < 0x0800 || (lo >= 0x3000 && lo < 0x3800))) return iram_read(sa1, lo);
  if (canonical < 0x40 && lo >= 0x6000 && lo < 0x8000) return bwram_read_sa1_window(sa1, lo);
  if (bank >= 0x40 && bank < 0x60) return bwram_read_raw(sa1, ((uint32_t)(bank - 0x40) << 16) | lo);
  if (bank >= 0x60 && bank < 0x70) return bwram_read_bitmap(sa1, ((uint32_t)(bank - 0x60) << 16) | lo);
  return rom_cpu_read(sa1, bank, lo, open_bus);
}

static inline void sa1c_record(Sa1C *S, uint32_t addr, uint8_t width, uint8_t write, uint16_t val) {
  if (S->nacc >= SA1C_MAX_ACC) { S->bad = 1; return; }
  S->acc[S->nacc++] = (Sa1cAcc){addr, width, write, val};
}

static inline uint32_t sa1c_addr(uint8_t bank, uint16_t addr) { return ((uint32_t)bank << 16) | addr; }
/* the high byte of a word access wraps inside its bank, as the S-CPU emitter's cpu_read16 does */
static inline uint32_t sa1c_hi_addr(uint32_t a) { return (a & 0xff0000u) | ((a + 1u) & 0xffffu); }

static uint8_t sa1c_rd_one(Sa1C *S, uint32_t a) {
  for (unsigned i = 0; i < S->nwr; i++) if (S->wr[i].addr == a) { S->bad = 1; return 0; }   /* read after write: the interpreter */
  bool effect;
  const uint8_t v = sa1c_peek_raw(S->sa1, a, S->ob, &effect);
  if (effect) { S->bad = 1; return 0; }
  S->ob = v;
  return v;
}

uint8_t sa1c_rd8(CpuState *cpu, uint8_t bank, uint16_t addr) {
  Sa1C *S = sa1c_S(cpu);
  const uint32_t a = sa1c_addr(bank, addr);
  const uint8_t v = sa1c_rd_one(S, a);
  sa1c_record(S, a, 1, 0, v);
  return v;
}

uint16_t sa1c_rd16(CpuState *cpu, uint8_t bank, uint16_t addr) {
  Sa1C *S = sa1c_S(cpu);
  const uint32_t a = sa1c_addr(bank, addr);
  const uint8_t lo = sa1c_rd_one(S, a);
  const uint8_t hi = sa1c_rd_one(S, sa1c_hi_addr(a));
  const uint16_t v = (uint16_t)(lo | (hi << 8));
  sa1c_record(S, a, 2, 0, v);
  return v;
}

static void sa1c_write_one(Sa1C *S, uint32_t a, uint8_t v) {
  if (S->nwr >= SA1C_MAX_WR) { S->bad = 1; return; }
  S->wr[S->nwr++] = (Sa1cWr){a, v};
  S->ob = v;
}

/* A write to the address (and width) the instruction just read is the write-back of a read-modify-write: one record, as the shape has one data index for both. */
static void sa1c_record_write(Sa1C *S, uint32_t a, uint8_t width, uint16_t v) {
  if (S->nacc && S->acc[S->nacc - 1].addr == a && S->acc[S->nacc - 1].width == width && S->acc[S->nacc - 1].write == 0) {
    S->acc[S->nacc - 1].write = 2;
    S->acc[S->nacc - 1].val = v;
    return;
  }
  sa1c_record(S, a, width, 1, v);
}

void sa1c_wr8(CpuState *cpu, uint8_t bank, uint16_t addr, uint8_t value) {
  Sa1C *S = sa1c_S(cpu);
  const uint32_t a = sa1c_addr(bank, addr);
  sa1c_record_write(S, a, 1, value);
  sa1c_write_one(S, a, value);
}

void sa1c_wr16(CpuState *cpu, uint8_t bank, uint16_t addr, uint16_t value) {
  Sa1C *S = sa1c_S(cpu);
  const uint32_t a = sa1c_addr(bank, addr);
  sa1c_record_write(S, a, 2, value);
  sa1c_write_one(S, a, (uint8_t)value);
  sa1c_write_one(S, sa1c_hi_addr(a), (uint8_t)(value >> 8));
}

uint16_t sa1c_peek16(Sa1C *S, uint8_t bank, uint16_t addr) {
  bool effect;
  const uint32_t a = sa1c_addr(bank, addr);
  const uint8_t lo = sa1c_peek_raw(S->sa1, a, S->ob, &effect);
  const uint8_t hi = sa1c_peek_raw(S->sa1, sa1c_hi_addr(a), S->ob, &effect);
  return (uint16_t)(lo | (hi << 8));
}

/* ---- Register conversion Interp816 <-> CpuState ------------------------------------------------------------------------- */

static void sa1c_load(Sa1C *S, const Interp816 *c) {
  CpuState *w = &S->w;
  w->A = c->a; w->X = c->x; w->Y = c->y; w->S = c->sp; w->D = c->dp; w->DB = c->db; w->PB = c->k;
  w->m_flag = c->mf; w->x_flag = c->xf; w->emulation = c->e;
  w->_flag_C = c->c; w->_flag_Z = c->z; w->_flag_I = c->i; w->_flag_D = c->d; w->_flag_V = c->v; w->_flag_N = c->n;
  cpu_mirrors_to_p(w);
}

static void sa1c_store(const Sa1C *S, Interp816 *c, uint32_t next_pc24) {
  const CpuState *w = &S->w;
  c->a = w->A; c->x = w->X; c->y = w->Y; c->sp = w->S; c->dp = w->D; c->db = w->DB;
  c->mf = w->m_flag; c->xf = w->x_flag; c->e = w->emulation;
  c->c = w->_flag_C; c->z = w->_flag_Z; c->i = w->_flag_I; c->d = w->_flag_D; c->v = w->_flag_V; c->n = w->_flag_N;
  c->k = (uint8_t)(next_pc24 >> 16);
  c->pc = (uint16_t)next_pc24;
}

/* ---- The timing pass ------------------------------------------------------------------------------------------------------ */

/* Assign the recorded accesses (program order) to the shape's data and stack slots (first appearance of each (class, index) in bus order). */
static bool sa1c_partition(const AotShape *sh, const Sa1C *S, AotAccess *data, AotAccess *stack) {
  unsigned next = 0;
  uint8_t seen_d = 0, seen_s = 0;
  for (unsigned i = 0; i < sh->n; i++) {
    const AotCycle *c = &sh->c[i];
    const bool is_d = c->kind == AOT_CY_DATA_READ || c->kind == AOT_CY_DATA_WRITE;
    const bool is_s = c->kind == AOT_CY_STACK_READ || c->kind == AOT_CY_STACK_WRITE;
    if (!is_d && !is_s) continue;
    if (c->idx >= 8) return false;
    uint8_t *seen = is_d ? &seen_d : &seen_s;
    if (*seen & (1u << c->idx)) continue;
    *seen |= (uint8_t)(1u << c->idx);
    if (next >= S->nacc) return false;
    const Sa1cAcc *a = &S->acc[next++];
    if ((a->width == 2) != (c->word != 0)) return false;
    AotAccess *dst = (is_d ? data : stack) + c->idx;
    dst->lo = a->addr;
    dst->hi = a->width == 2 ? sa1c_hi_addr(a->addr) : a->addr;
  }
  return next == S->nacc;
}

/* The value on the bus in the last cycle that had one: what the interpreter leaves in open_bus. */
static uint8_t sa1c_last_bus_value(Sa1 *sa1, Sa1C *S, const AotBusCycle *cy, unsigned n) {
  for (unsigned i = n; i-- > 0;) {
    if (cy[i].kind == AOT_CY_INTERNAL) continue;
    if (!cy[i].read) {
      for (unsigned k = S->nwr; k-- > 0;) if (S->wr[k].addr == cy[i].addr) return S->wr[k].val;
      return sa1->open_bus;
    }
    bool effect;
    return sa1c_peek_raw(sa1, cy[i].addr, sa1->open_bus, &effect);
  }
  return sa1->open_bus;
}

static SA1_INLINE void sa1c_begin(Sa1 *sa1, uint64_t target) {
  sa1->step.interrupt = false;
  sa1->step.asleep = false;
  sa1->step.vector_kind = 0;
  sa1->step.start = sa1->master_clock;
  sa1->step.count = 0;
  sa1->tpl_ok = true;
  sa1->step.fetch = sa1->step.fetch_resume = sa1->fetch;
  sa1->interrupt_vector_kind = 0;
  sa1->ev_index = 0;
  sa1->ev_events = 0;
  sa1->ev_clock = sa1->step.start;
  sa1->ev_target = target;
  sa1->ev_stopped = false;
  sa1->first_read_seen = false;
  sa1->ev_resumed = false;
  sa1->ev_running = true;
}

/* Make one compiled instruction. True: made (state advanced). False: left to sa1_step, nothing changed. */
static bool sa1c_step(Sa1 *sa1, Sa1C *S, const Sa1cEntry *e, uint64_t target, uint8_t pending) {
  Interp816 *c = sa1->cpu;
  S->extras = 0; S->bad = 0; S->nacc = 0; S->nwr = 0; S->ob = sa1->open_bus;
  sa1c_load(S, c);
  const uint32_t next = e->fn(S);
  if (S->bad) { S->not_made_bad++; return false; }
  const AotShape *sh = aot_cycle_shape(e->opcode, false, e->m != 0, e->x != 0, S->extras);
  AotAccess data[8], stack[8];
  AotBusCycle cy[AOT_SHAPE_MAX_CYCLES];
  memset(data, 0, sizeof data);
  memset(stack, 0, sizeof stack);
  if (!sh || !sa1c_partition(sh, S, data, stack) || aot_shape_expand(sh, e->pc24, data, stack, cy) != sh->n) {
    S->not_made_bad++;
    return false;
  }
  /* timing pass: the calls the interpreter's bus and idle handler make, in the order of the shape */
  const Sa1RomPrefetch fetch_before = sa1->fetch;
  sa1c_begin(sa1, target);
  bool stopped = false;
  for (unsigned i = 0; i < sh->n && !stopped; i++) {
    int r = 0;
    switch (cy[i].kind) {
    case AOT_CY_FETCH_OP: case AOT_CY_FETCH_OPERAND:
    case AOT_CY_DATA_READ: case AOT_CY_STACK_READ: {
      const bool fetch = cy[i].kind == AOT_CY_FETCH_OP || cy[i].kind == AOT_CY_FETCH_OPERAND;
      loop_read(sa1, cy[i].addr);
      r = sa1_access(sa1, cy[i].addr, fetch, true);
      if (r == 0) {   /* the value the interpreter's bus keeps for a replay (saved state bytes equal in both tiers) */
        bool effect;
        sa1->step.value[sa1->ev_index - 1] = sa1c_peek_raw(sa1, cy[i].addr, sa1->open_bus, &effect);
      }
      break;
    }
    case AOT_CY_DATA_WRITE: case AOT_CY_STACK_WRITE:
      r = sa1_access(sa1, cy[i].addr, false, true);
      break;
    default:
      r = sa1_event(sa1, 1, false);
      break;
    }
    if (r == 2) stopped = true;
  }
  sa1->ev_running = false;
  if (stopped) {
    sa1->fetch = fetch_before;
    S->not_made_target++;
    return false;
  }
  /* made: what sa1_step does before the opcode, then the commit, then the shared end */
  sa1->cpu->nmiWanted = false;
  sa1->cpu->irqWanted = false;
  if (!sa1->step.pending_polled) sa1->step.pending = pending;
  sa1->step.snapshot = *c;   /* the interpreter keeps the CPU at the instruction's start (it is in the saved state) */
  const bool i_before = c->i;
  const uint8_t open_bus = sa1c_last_bus_value(sa1, S, cy, sh->n);
  for (unsigned i = 0; i < S->nwr; i++) {
    sa1->writes++;
    sa1_bus_write_raw(sa1, S->wr[i].addr, S->wr[i].val);
  }
  sa1->open_bus = open_bus;
  sa1->first_read = e->opcode;
  sa1->first_read_seen = true;
  sa1c_store(S, c, next);
  sa1_step_end(sa1, false, (int)sh->n, e->pc24, (uint8_t)((e->m << 1) | e->x), 0, target, i_before);
  S->made++;
  if (S->after_made) S->after_made(S->after_made_ctx, e->pc24);
  return true;
}

/* ---- Dispatch ------------------------------------------------------------------------------------------------------------ */

static inline uint32_t sa1c_hash(uint32_t pc24, uint8_t m, uint8_t x) {
  return (pc24 * 2654435761u) ^ ((uint32_t)(m * 2 + x) * 40503u);
}

/* The entry's bytes are where the live Super MMC state puts them. */
static bool sa1c_entry_valid(Sa1 *sa1, const Sa1cEntry *e) {
  for (unsigned i = 0; i < e->len; i++) {
    const uint32_t a = (e->pc24 & 0xff0000u) | ((e->pc24 + i) & 0xffffu);
    const uint8_t *p = rom_cpu_ptr(sa1, (uint8_t)(a >> 16), (uint16_t)a);
    if (!p || (uint32_t)(p - sa1->rom) != e->rom_off + i) return false;
  }
  return true;
}

static void sa1c_rebuild(Sa1 *sa1, Sa1C *S) {
  free((void *)S->hash);
  S->hash = NULL;
  S->hash_mask = 0;
  if (!S->table || !S->table->count || !sa1->rom) return;
  uint32_t size = 16;
  while (size < S->table->count * 2u) size <<= 1;
  const Sa1cEntry **h = (const Sa1cEntry **)calloc(size, sizeof *h);
  if (!h) return;
  for (uint32_t i = 0; i < S->table->count; i++) {
    const Sa1cEntry *e = &S->table->entries[i];
    if (!sa1c_entry_valid(sa1, e)) continue;
    uint32_t k = sa1c_hash(e->pc24, e->m, e->x) & (size - 1);
    while (h[k]) k = (k + 1) & (size - 1);
    h[k] = e;
  }
  S->hash = h;
  S->hash_mask = size - 1;
  S->remaps++;
}

static void sa1c_map_refresh(Sa1 *sa1, Sa1C *S) {
  uint8_t sel[4], mode[4];
  for (int i = 0; i < 4; i++) { sel[i] = sa1->io.bank_select[i]; mode[i] = sa1->io.bank_mode[i]; }
  if (S->map_valid && !memcmp(sel, S->map_select, 4) && !memcmp(mode, S->map_mode, 4)) return;
  memcpy(S->map_select, sel, 4);
  memcpy(S->map_mode, mode, 4);
  S->map_valid = true;
  sa1c_rebuild(sa1, S);
}

static inline const Sa1cEntry *sa1c_lookup(const Sa1C *S, uint32_t pc24, uint8_t m, uint8_t x) {
  if (!S->hash) return NULL;
  uint32_t k = sa1c_hash(pc24, m, x) & S->hash_mask;
  for (const Sa1cEntry *e; (e = S->hash[k]) != NULL; k = (k + 1) & S->hash_mask)
    if (e->pc24 == pc24 && e->m == m && e->x == x) return e;
  return NULL;
}

/* What must hold for compiled code to run at all this sync (constant across it except where the loop re-checks). */
static bool sa1c_ready(const Sa1 *sa1, const Sa1C *S) {
  if (!S->on || !S->hash) return false;
  if (!aot_cycle_shape || !aot_shape_expand) return false;
  if (sa1_timing() == SA1_TIMING_HYBRID) return false;
  if (sa1->observer || g_tier2_capture_active || g_sa1_p0 || sa1->step.partial) return false;
  return true;
}

uint32_t sa1c_run_to(Sa1 *sa1, uint64_t target) {
  Sa1C *S = sa1 ? sa1->comp : NULL;
  if (!S) return 0;
  sa1c_map_refresh(sa1, S);
  if (!sa1c_ready(sa1, S)) return 0;
  uint32_t made = 0;
  while (sa1->master_clock < target) {
    Interp816 *c = sa1->cpu;
    if (sa1->io.sa1_reset || sa1->io.sa1_ready || c->waiting || c->stopped) break;
    if (c->e) { S->emu++; break; }
    if (sa1->dma.kind) { S->dma++; break; }
    /* the interrupt poll sa1_step makes at the start of an instruction: any pending entry is the interpreter's */
    sa1_request_interrupt(sa1);
    const uint8_t pending = sa1->step.pending_polled ? sa1->step.pending : poll_interrupt(sa1, c->i);
    if (pending) { S->irq++; break; }
    const uint32_t pc24 = ((uint32_t)c->k << 16) | c->pc;
    const Sa1cEntry *e = sa1c_lookup(S, pc24, c->mf, c->xf);
    if (!e) { S->no_entry++; break; }
    if (!sa1c_step(sa1, S, e, target, pending)) break;
    made++;
  }
  return made;
}

/* ---- Attach, switches, counters -------------------------------------------------------------------------------------------- */

Sa1C *sa1c_of(Sa1 *sa1) { return sa1 ? sa1->comp : NULL; }

static Sa1C *sa1c_make(Sa1 *sa1) {
  if (sa1->comp) return sa1->comp;
  Sa1C *S = (Sa1C *)calloc(1, sizeof *S);
  if (!S) return NULL;
  S->sa1 = sa1;
  sa1->comp = S;
  return S;
}

void sa1c_set_table(Sa1 *sa1, const Sa1cTable *table) {
  if (!sa1) return;
  Sa1C *S = sa1c_make(sa1);
  if (!S) return;
  S->table = table && table->abi == SA1C_ABI ? table : NULL;
  S->map_valid = false;
  const char *env = getenv("SNESRECOMP_SA1_COMPILED");
  S->on = S->table != NULL && !(env && env[0] == '0');
  if (aot_cycle_shapes_init) aot_cycle_shapes_init();
}

void sa1c_set_enabled(Sa1 *sa1, bool on) {
  Sa1C *S = sa1 ? sa1->comp : NULL;
  if (S) S->on = on && S->table != NULL;
}

void sa1c_attach(Sa1 *sa1) {
  const Sa1cTable *t = sa1c_generated_table();
  if (t) sa1c_set_table(sa1, t);
}

void sa1c_stats(const Sa1 *sa1, uint64_t out[9]) {
  const Sa1C *S = sa1 ? sa1->comp : NULL;
  memset(out, 0, 9 * sizeof *out);
  if (!S) return;
  out[0] = S->made; out[1] = S->not_made_target; out[2] = S->not_made_bad; out[3] = S->no_entry; out[4] = S->irq;
  out[5] = S->dma; out[6] = S->partial; out[7] = S->emu; out[8] = S->remaps;
}

static void sa1c_free(Sa1 *sa1) {
  Sa1C *S = sa1->comp;
  if (!S) return;
  if (getenv("SNESRECOMP_SA1_COMPILED_STATS"))
    fprintf(stderr, "[sa1c] made=%llu abort_target=%llu bad=%llu no_entry=%llu irq=%llu dma=%llu partial=%llu emu=%llu remaps=%llu\n",
            (unsigned long long)S->made, (unsigned long long)S->not_made_target, (unsigned long long)S->not_made_bad,
            (unsigned long long)S->no_entry, (unsigned long long)S->irq, (unsigned long long)S->dma,
            (unsigned long long)S->partial, (unsigned long long)S->emu, (unsigned long long)S->remaps);
  free((void *)S->hash);
  free(S);
  sa1->comp = NULL;
}
