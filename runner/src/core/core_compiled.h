/* core_compiled.h: the run-time glue the new emitter's generated code links against (designs/new-emitter.md; spec 1.4, I6, I8, 5.4, 7.5, 8).
 *
 * A generated module (recompiler/newcore/emit.py) is one C function over labels, one per compiled member, plus tables: the entry table
 * ((pc24, E, M, X) -> label, every member edge: the resume rows), the block table (QmBlockDefs), per block its first label, the tracked code
 * ranges (RAM images; in tests the synthetic "ROM") and the behavior model list of the shape-table facts. The module never holds a timing
 * number (I1): it names shape keys and publishes through the tier bridge (core_bridge.h); clocks come from the tables at run time.
 *
 * The protocol of one member (instruction publication):
 *     CE_EDGE          the one compare: log clock >= x->limit -> ce_edge_slow (scheduler service, interrupt take = hand back, exit requests)
 *     ce_begin         the S-CPU wrapper's step context (so the board's core_scpu_access_clock serves compiled accesses as interpreted ones)
 *     ce_fetch/ce_rd/ce_wr/ce_idle   the accesses in interp816's order, recorded and made through CoreScpu.bus (the board's CoreBus); before each,
 *                      a halt with bus effects landing before it is published first (core_scpu_before_access, as the interpreter's recording bus)
 *     ce_end           core_bridge_set_irq_mask (the I flag it started with) + core_bridge_publish_insn_cycles; the cycle count; the idleIRQ read
 * A block entered at its head may run merged instead (ce_block_try): no publication between its members, one core_bridge_publish_block at its
 * end; a data access at another bus speed than the composition assumes ends merged mode before it (ce_demote). Every exit is at an
 * instruction edge with the machine state in the interpreter's register file (the module works on it directly), so the interpreter
 * (core_scpu_step) continues exactly there.
 *
 * Compiled only with SNESRECOMP_NEW_CORE (the header is safe to include anywhere). */
#ifndef CORE_COMPILED_H
#define CORE_COMPILED_H
#include <stdint.h>
#include "core_bridge.h"
#include "core_block_table.h"
#include "core_block_record.h"

#define CE_ABI 5u

enum {
  CE_EXIT_NONE = 0,
  CE_EXIT_INTERRUPT,   /* an interrupt entry is to be taken at this edge: the interpreter takes it */
  CE_EXIT_INTERP,      /* the next instruction is not compiled (an interpreter reason, WAI, STP, BRK, COP) */
  CE_EXIT_NO_ENTRY,    /* a transfer to a (pc24, E, M, X) the module has no entry for (an unproven call's return elsewhere, dispatch, data) */
  CE_EXIT_MODE,        /* a static successor reached with other E/M/X than it was compiled for (after PLP, RTI) */
  CE_EXIT_CODE_WRITE,  /* a store onto tracked code: at the next edge (spec 8.2) */
  CE_EXIT_GENERATION,  /* a tracked range's bytes are not the compiled ones (spec 8.2): the interpreter runs it */
  CE_EXIT_STEPS,       /* a caller's step budget (tests) */
  CE_EXIT_FAIL,        /* a core failure (core_fail was called) */
  CE_EXIT_COUNT
};
const char *ce_exit_name(int code);

typedef struct CeEntry { uint32_t key; uint32_t label; } CeEntry;              /* key = CE_ENTRY_KEY(pc24, e, m, x); sorted by key */
#define CE_ENTRY_KEY(pc24, e, m, x) (((uint32_t)(pc24) << 3) | ((uint32_t)((e) != 0) << 2) | ((uint32_t)((m) != 0) << 1) | (uint32_t)((x) != 0))
typedef struct CeBlock { uint32_t first_label; uint16_t members; int16_t range; } CeBlock;   /* per block of the module's block table */
/* tracked code: base is a 24-bit address. live (NULL: none): per byte, nonzero for a live operand byte (C42, cfg live_operand/mod_operand): the
 * program rewrites it and the compiled code reads it at run time, so it is neither checked nor a code write */
typedef struct CeRange { uint32_t base; uint32_t length; const uint8_t *bytes; const uint8_t *live; } CeRange;
typedef struct CeLabel { uint32_t pc24; int16_t range; uint16_t block_member; } CeLabel;   /* per label */

/* A (behavior, timing) pair the module was compiled for (spec 6.9, 6.14): the models' names and the hash of the pair's 65816 table (shape65_hash of
 * shape65_for_pair; today's table hash, the shape facts' PAIR rows). */
typedef struct CePair { const char *behavior, *timing; uint64_t hash; } CePair;

struct CeCtx;
typedef struct CeModule {
  uint32_t abi;                       /* CE_ABI */
  const char *name;
  int (*run)(struct CeCtx *x, uint32_t label);
  const CeEntry *entry; uint32_t nentry;
  const CeLabel *label; uint32_t nlabel;
  const QmBlockTable *table;
  const CeBlock *block;               /* table->block_count of them */
  const CeRange *range; uint32_t nrange;
  const char *const *model;           /* the behavior models of the facts, in their order (flagged members' group vectors index it) */
  const char *const *variant;         /* per model: the interpreter variant it runs (Interp816Ops name); models with the same one share bodies */
  uint32_t nmodel;
  int32_t pin;                        /* built with -DCE_PIN_BEHAVIOR: the index of the one model whose bodies it holds; -1 not pinned */
  const CePair *pair; uint32_t npair; /* every pair it was compiled for: it binds only under one of them, with the same table hash */
  const uint64_t *rules;              /* per model: ir_hash of the instruction-behavior rows (insn_rules.h) it was built under; it binds only under the same rows */
} CeModule;

#define CE_MAX_BLOCK_MEMBERS CORE_BRIDGE_MAX_MEMBERS
typedef struct CeMemberRec { uint32_t key, pc24; uint8_t extras, n, i_start; uint8_t type[CORE_SCPU_MAX_CYCLES], fast[CORE_SCPU_MAX_CYCLES]; uint32_t addr[CORE_SCPU_MAX_CYCLES]; } CeMemberRec;

enum { CE_HOOK_BEGIN = 0, CE_HOOK_END = 1, CE_HOOK_WAIT = 2 };   /* WAIT: after one wait step of a waiting or stopped S-CPU (ce_edge_slow) */
typedef struct CeStats { uint64_t insns, blocks, block_members, demoted, refused, exits[CE_EXIT_COUNT]; } CeStats;

typedef struct CeCtx {
  CoreBridge br;
  CoreSched *s; CoreMember *mem; CoreScpu *c; Interp816 *cpu;
  const CeModule *mod;
  int bm;                             /* the index in mod->model of the S-CPU's behavior model (ce_module_match) */
  uint64_t limit;                     /* what the one compare reads: the scheduler's next value, or 0 when the next edge must look */
  int publish_blocks;                 /* 1 (default): blocks entered at their head may run merged; 0: every member is published as an instruction */
  /* the member in progress */
  uint32_t key, pc24; uint8_t extras, i_start;
  /* merged mode */
  int merged; uint32_t mblock; unsigned mcount, mleft; int memsel_start; unsigned nominal;
  CeMemberRec *mrec;                  /* CE_MAX_BLOCK_MEMBERS */
  QmBlockMember *mdef_member; QmBlockDef mdef; QmBlockUnit blk; QmEdge *edge; unsigned edge_cap;
  uint64_t *bound;                    /* per block x MEMSEL: the composition at full runtime extras (0: never merged) */
  /* tracked code */
  CoreBus inner;                      /* the S-CPU's bus before ce_bind wrapped it */
  uint32_t *gen, *gen_ok;             /* per range: write generation, and the generation the bytes were last verified at */
  int32_t *woff;                      /* per range: its WRAM offset (tracked through code_bits), or -1 (scanned by the bus wrapper) */
  uint8_t *code_bits;                 /* one bit per WRAM byte of a tracked range (live operand bytes excluded) */
  uint32_t nrom_ranges;               /* ranges outside WRAM */
  int wram_ext;                       /* WRAM writes are notified by the board (ce_track_wram_externally), not seen by the wrapper */
  int running;                        /* the module is running (a store onto tracked code requests an exit) */
  int exit_req;
  /* hooks (tests): called at every member's begin and end when the module is built with CE_EDGE_HOOK; stop = exit at the next edge */
  void (*hook)(void *ctx, int phase, uint32_t pc24); void *hook_ctx; int stop;
  unsigned fails_at_entry;
  CeStats st;
  /* the S-CPU's current-block record (spec 6.15; only when another device's rules read its cycles, CoreScpu.cycles_read): the merged members' cycles,
   * published through it, and the last cut and resume */
  CoreBlockRecord brec;
  uint64_t mhead;                     /* the clock the merged block (or its first part before a cut) started at */
  unsigned mtotal;                    /* the block's members */
  int mresume;                        /* a cut made the member in progress a step: merged mode resumes after it */
} CeCtx;

/* The module's model for the S-CPU `c` (spec 6.9, 6.14: by pair and table hash, never by interp816's variant name): the module must list the pair
 * of the S-CPU's table (its behavior and timing models' names) with the hash that table has in this build, hold the behavior model in its model
 * list (a pinned build: as its pinned model) and run it on the interpreter variant the S-CPU runs. Returns the model's index (CeCtx.bm), or -1 with
 * one line in `why` naming the module's pair(s) and the run's. */
int ce_module_match(const CeModule *mod, const CoreScpu *c, char *why, size_t n);
/* Bind a module to the S-CPU `c` on scheduler `s` (member `m`): the bridge, the behavior model (ce_module_match), the bus wrapper that tracks writes
 * into the module's ranges, the block bounds. 0 on failure (ABI, a pair the module was not built for (core_fail with ce_module_match's line), no
 * memory). The runner checks ce_module_match first and runs interpreted on a mismatch (core_run.h). */
int ce_bind(CeCtx *x, const CeModule *mod, CoreSched *s, CoreMember *m, CoreScpu *c);
void ce_unbind(CeCtx *x);
/* Tracked code in WRAM (designs/core-capture.md §3.3): the bitmap of tracked WRAM bytes, and the notify for a write onto one (off: the WRAM
 * offset, or 0xffffffff: every range, a state load). A write bumps the hit ranges' generations; while the module runs it asks for an exit at the
 * next edge only when it hits the range of the member in progress. ce_track_wram_externally: the board calls ce_wram_written for every WRAM
 * write path (core_board_watch_wram); the bus wrapper stops looking at WRAM (and is removed when no range lies outside WRAM). */
const uint8_t *ce_wram_code_bits(const CeCtx *x);
void ce_wram_written(CeCtx *x, uint32_t off);
void ce_track_wram_externally(CeCtx *x);
/* The label of (pc24, e, m, x), or -1. */
int ce_lookup(const CeCtx *x, uint32_t pc24, int e, int m, int xf);
/* Whether the machine's state has an entry (and its range's bytes are the compiled ones: verified on demand). */
int ce_can_enter(CeCtx *x);
/* Run the module from the machine's state until it hands back; returns the exit code (CE_EXIT_NO_ENTRY when there is no entry here). */
int ce_enter(CeCtx *x);

/* ---- used by generated code ---- */
int ce_edge_slow(CeCtx *x, uint32_t pc24);
int ce_exit(CeCtx *x, int code, uint32_t pc24);           /* set PB:PC, flush a merged prefix, return code */
int ce_dyn(CeCtx *x);                                      /* the label for the machine's PB:PC and E/M/X after a dynamic transfer, or -(exit code) */
void ce_block_try(CeCtx *x, uint32_t block);
void ce_demote(CeCtx *x);
void ce_end_slow(CeCtx *x);
uint8_t ce_rd_slow(CeCtx *x, uint32_t a);
void ce_wr_slow(CeCtx *x, uint32_t a, uint8_t v);
void ce_effects_slow(CeCtx *x);                            /* core_scpu_effects_slow for the module */

#ifdef SNESRECOMP_NEW_CORE
static inline uint64_t ce_clock(const CeCtx *x) { return core_log_clock(&x->c->log); }
static inline void ce_rec(CeCtx *x, uint8_t type, uint32_t a) { core_dev_rec_add(&x->c->rec, type, a); }   /* the shared recording (core_dev_cpu.h) */
/* An opcode or operand fetch: its address is the member's own (static), and the block composition charges it exactly. */
/* before an access: a halt with bus effects landing before it is published first (core_scpu_before_access; the module links only ce_* glue) */
static inline void ce_before_access(CeCtx *x) { if (__builtin_expect(x->c->stepping && x->s->next <= x->c->effects_until, 0)) ce_effects_slow(x); }
static inline uint8_t ce_fetch(CeCtx *x, uint32_t a) { a &= 0xffffffu; ce_rec(x, CORE_ACC_READ, a); ce_before_access(x); return x->c->bus.read(x->c->bus.ctx, a); }
/* A data or stack access: in merged mode it must be at the nominal data speed the composition assumes, else merged mode ends before it. */
static inline uint8_t ce_rd(CeCtx *x, uint32_t a) {
  a &= 0xffffffu;
  if (__builtin_expect(x->merged, 0)) return ce_rd_slow(x, a);
  ce_rec(x, CORE_ACC_READ, a); ce_before_access(x); return x->c->bus.read(x->c->bus.ctx, a);
}
static inline void ce_wr(CeCtx *x, uint32_t a, uint8_t v) {
  a &= 0xffffffu;
  if (__builtin_expect(x->merged, 0)) { ce_wr_slow(x, a, v); return; }
  ce_rec(x, CORE_ACC_WRITE, a); ce_before_access(x); x->c->bus.write(x->c->bus.ctx, a, v);
}
static inline void ce_idle(CeCtx *x) { ce_rec(x, CORE_ACC_IDLE, 0); }

static inline void ce_begin(CeCtx *x, uint32_t key, unsigned extras, uint32_t pc24) {
#ifdef CE_EDGE_HOOK
  if (x->hook) x->hook(x->hook_ctx, CE_HOOK_BEGIN, pc24);
#endif
  CoreScpu *c = x->c;
  x->key = key; x->extras = (uint8_t)extras; x->pc24 = pc24; x->i_start = x->cpu->i;
  c->rec.n = 0; c->nacc = 0; c->npred = 0; c->last_pc24 = pc24;   /* as core_scpu_step's step start: the access clocks' halt predictions are per step */
  if (!x->merged) core_scpu_step_begin(c, x->s, key, extras);
}
/* An extra known only after an access of the member (the (dp),Y page cross after its pointer read). */
static inline void ce_extras_or(CeCtx *x, unsigned e) { x->extras |= (uint8_t)e; x->c->step_extras |= e; }
static inline void ce_end(CeCtx *x) { ce_end_slow(x); }
#define CE_EDGE(x, pc24, r) do { if (__builtin_expect(ce_clock(x) >= (x)->limit, 0)) { const int r_ = ce_edge_slow((x), (pc24)); if (r_) return r_; } } while (0)
#endif
#endif
