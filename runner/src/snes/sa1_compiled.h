/*
 * Compiled SA-1 code: the runtime ABI shared by sa1.c (sa1_compiled.inc) and the generated units
 * (recompiler/v2/sa1_target.py). Design: ~/Projects/snesrecomp-ci/designs/sa1-compile.md.
 *
 * A generated SA-1 function (one per entry point, basic blocks inside, one variant per M/X) works directly on the register
 * state in S->w (a CpuState the run loop loads once per compiled run, not per instruction) and carries the instruction
 * timing inline: every bus cycle of the instruction, in shape order (aot_cycle_shapes), adds its length to S->clk. A cycle
 * on a shared memory (ROM, BW-RAM, I-RAM) is ONE compare, `end <= S->lim[mem]`: lim is min(the pattern-lock grant, the last
 * clock an instruction may end at before the next event or the catch-up target). A miss calls the out-of-line slow path,
 * which applies the S-CPU priority wait exactly as sa1.c does (free_cycle / free_pair through cpu_busy_until) and refreshes
 * lim. An instruction that would end at or after the limit is not made: the slow path returns false, the function restores
 * what the instruction had changed and returns `pc | SA1C_STOP`; the interpreter makes that instruction (rule 4: stop exactly
 * at an instruction edge).
 */
#ifndef SNESRECOMP_SA1_COMPILED_H
#define SNESRECOMP_SA1_COMPILED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cpu_state.h"
#include "sa1.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SA1C_ABI 3u
#define SA1C_STOP 0x80000000u          /* a return value: hand the instruction at pc24 to the interpreter */
#define SA1C_LOOP 0x40000000u          /* a return value flag: the edge at pc24 is a backward flow into a wait-loop candidate (hand-off to the loop engine) */
#define SA1C_CONT 0x20000000u          /* sa1c_iedge: nothing to do (or the interrupt was taken and returned normally), continue in this function */
#define SA1C_KEY(pc24, m, x) ((uint32_t)(pc24) | ((uint32_t)(m) << 24) | ((uint32_t)(x) << 25))
#define SA1C_KEY_PC(key) ((key) & 0xffffffu)

/* Shared memory ids (sa1.c SA1_MEM_*). */
enum { SA1C_M_OTHER = 0, SA1C_M_ROM = 1, SA1C_M_BWRAM = 2, SA1C_M_IRAM = 3 };

typedef struct Sa1C Sa1C;
typedef uint32_t (*Sa1cFn)(Sa1C *S, uint32_t key);   /* run from `key` (an instruction edge of this function); returns the next pc24 or pc24|SA1C_STOP */

/* One instruction edge of a function: where the run loop may enter. Sorted by (pc24, m, x). */
typedef struct Sa1cEntry {
  uint32_t pc24;
  uint32_t rom_off;      /* file offset of the instruction's first byte under the mapping it was compiled for */
  uint8_t m, x, opcode, len;
  Sa1cFn fn;
} Sa1cEntry;

typedef struct Sa1cTable {
  uint32_t abi, count;
  const Sa1cEntry *entries;
} Sa1cTable;

/* Weak: a build without compiled SA-1 code (an --interpreted build) defines none. */
const Sa1cTable *sa1c_generated_table(void);

/* The ROM controller's state: the same layout as sa1.c's Sa1RomPrefetch (the runtime asserts it); generated code reads it inline. */
typedef struct Sa1cWord { uint32_t word; uint64_t start, ready; bool valid; } Sa1cWord;
typedef struct Sa1cPf { Sa1cWord current, next; uint64_t branch_read; bool branch; } Sa1cPf;

struct Sa1C {
  CpuState w;                    /* MUST be first (generated code reaches S from `cpu` by cast) */
  Sa1 *sa1;
  uint64_t clk;                  /* the SA-1's master clock, advanced by the inline timing */
  uint64_t clk0;                 /* the clock the run was entered at */
  uint64_t t0;                   /* the clock at the start of the instruction being made (restored on a stop) */
  uint64_t lim[4];               /* per memory id: the latest clock an access may end at (grant, event, target) */
  uint64_t lim_time;             /* the same without the grant: events and target */
  uint64_t due;                  /* block head compare: events pull it to now */
  uint64_t ldue;                 /* the compare at a backward flow into a wait-loop candidate: 0 while the hand-off is on, else due */
  uint64_t target;               /* the catch-up target of this run (an in-place interrupt entry runs the interpreter's step to it) */
  uint64_t dev_clk;              /* the clock the timer / devices have been brought to */
  uint64_t pfu_t0;               /* the instruction (t0) the saved ROM controller state belongs to */
  Sa1cPf pfu;                    /* ROM controller state at that instruction's start */
  Sa1cPf *pf;                    /* the live one (sa1->fetch) */
  const uint64_t *gfrom;         /* sa1->grant_from */
  uint32_t nins, nwr, nins_edge;            /* instructions made and memory writes done since the last leave */
  uint32_t why_entry;            /* SNESRECOMP_SA1_WHY: the entry pc24 of the function being run (debug) */
  uint8_t ob, ob0;               /* open bus, and its value at the start of the instruction (restored when the instruction is aborted) */
  uint8_t on;
  uint8_t rti_seen;              /* set by a compiled RTI: the run loop checks the return against the interrupt entry it made */
  /* dispatch (hash of the table entries valid under the live Super MMC state) */
  const Sa1cTable *table;
  const Sa1cEntry **hash;
  uint32_t hash_mask;
  uint8_t map_select[4], map_mode[4];
  bool map_valid;
  /* wait-loop hand-off (designs/sa1-compile.md section 7) */
  uint8_t lh_on, lh_active;
  uint32_t lh_head, lh_from;     /* the head the engine was handed, and the branch that flowed back into it */
  uint64_t lh_ins0, lh_off_until;
  /* I-bit change points (sa1c_iedge): the interrupt poll result the interpreter would have stored at the instruction's end */
  uint8_t ipend, ipend_valid;
  uint32_t nest;                 /* in-place interrupt handlers running nested */
  /* the interrupt entry the run loop just made (RTI check) */
  uint32_t irq_ret_pc24, irq_depth;
  uint16_t irq_ret_sp;
  uint8_t irq_ret_mx;
  /* counters */
  uint64_t stops, no_entry, irq_entries, rti_normal, rti_diverted, not_ready, slow_acc, slow_fetch, remaps;
  uint64_t insns;
  uint64_t loop_handoffs, loop_giveups, iedges, inplace, inplace_normal, inplace_diverted;
  /* test hooks */
  void (*edge_hook)(void *ctx, uint32_t pc24, uint64_t clk);   /* per instruction edge, only in a unit built with SA1C_EDGE_HOOK */
  void *edge_ctx;
};

/* ---- Inline timing (what generated code calls) ---------------------------------------------------------------------------- */

/* The memory a SA-1 bus address is on (sa1.c sa1_rom_address / sa1_bwram_address / sa1_iram_address, same order). */
static inline unsigned sa1c_mem(uint32_t a) {
  if ((a & 0x408000u) == 0x008000u || (a & 0xc00000u) == 0xc00000u) return SA1C_M_ROM;
  if ((a & 0x40e000u) == 0x006000u || (a & 0xe00000u) == 0x400000u || (a & 0xf00000u) == 0x600000u) return SA1C_M_BWRAM;
  if ((a & 0x40f800u) == 0x000000u || (a & 0x40f800u) == 0x003000u) return SA1C_M_IRAM;
  return SA1C_M_OTHER;
}
/* Bus clocks of one access on a memory: ROM/I-RAM/other one SA-1 cycle, BW-RAM two (sa1.c access_cycles_with). */
static inline unsigned sa1c_clocks(unsigned mem) { return mem == SA1C_M_BWRAM ? 4u : 2u; }

/* Slow paths (sa1_compiled.inc). All return false when the access would end past the limit: the instruction is not made. */
bool sa1c_acc_slow(Sa1C *S, uint32_t a);
bool sa1c_fetch_slow(Sa1C *S, uint32_t a);
void sa1c_pf_save(Sa1C *S);
void sa1c_undo(Sa1C *S);
uint32_t sa1c_iedge(Sa1C *S, uint8_t i_before, uint32_t next24, int mx_ok);   /* after CLI/SEI/PLP/REP/SEP of I: SA1C_CONT or the value to return */
uint16_t sa1c_peek16(Sa1C *S, uint8_t bank, uint16_t addr);   /* untimed, effect-free: what an extras computation needs */
uint8_t sa1c_load8(Sa1C *S, uint32_t a);
void sa1c_store8(Sa1C *S, uint32_t a, uint8_t v);
uint8_t sa1c_reg_load8(Sa1C *S, uint32_t a);
void sa1c_reg_store8(Sa1C *S, uint32_t a, uint8_t v);
#ifdef SA1C_EDGE_HOOK
void sa1c_edge(Sa1C *S, uint32_t pc24);
#endif

#define SA1C_LIKELY(x) __builtin_expect(!!(x), 1)

/* The timing of one data/stack access at `a` (a read or a write; the effect is separate). */
static inline bool sa1c_time_acc(Sa1C *S, uint32_t a) {
  const unsigned m = sa1c_mem(a);
  const uint64_t end = S->clk + sa1c_clocks(m);
  if (SA1C_LIKELY(end <= S->lim[m])) { S->clk = end; return true; }
  return sa1c_acc_slow(S, a);
}

/* An internal cycle: time alone, no limit (sa1_idle). */
static inline void sa1c_internal(Sa1C *S) { S->clk += 2; }

/* A program fetch at ROM address `a` whose byte is `b`. Fast: the odd byte of a word the controller holds (no ROM read), or the
 * even byte of the word it prefetched when ROM is free for the read (sa1.c fetch_cycles). Anything else: the slow path. */
static inline bool sa1c_fetch(Sa1C *S, uint32_t a, uint8_t b) {
  Sa1cPf *pf = S->pf;
  const uint64_t t = S->clk;
  const uint32_t w = a & 0xfffffeu;
  S->ob = b;
  if (a & 1u) {
    if (pf->current.valid && pf->current.word == w && pf->current.ready <= t + 2 && t + 2 <= S->lim[SA1C_M_OTHER]) {
      if (pf->branch) { sa1c_pf_save(S); pf->branch = false; }
      S->clk = t + 2;
      return true;
    }
  } else if (pf->next.valid && pf->next.word == w) {
    const uint64_t from = pf->next.start, ready = from + 4;
    if (from >= S->gfrom[SA1C_M_ROM] && ready <= S->lim[SA1C_M_ROM]) {
      const uint64_t done = ready > t + 2 ? ready : t + 2;
      if (done <= S->lim[SA1C_M_OTHER]) {
        sa1c_pf_save(S);
        pf->current = (Sa1cWord){w, from, ready, true};
        const uint64_t start = ready > t ? ready : t;
        pf->next = (Sa1cWord){(w & 0xff0000u) | ((w + 2u) & 0xfffeu), start, 0, true};
        pf->branch = false;
        S->clk = done;
        return true;
      }
    }
    return sa1c_fetch_slow(S, a);
  }
  /* A word the controller neither holds nor prefetched (the first fetch after a flow, an odd byte of a word not held): it is read
   * now, or from the branch's last cycle after a taken branch (fetch_cycles). With ROM free for the read's two cycles (the grant)
   * and no event inside, it is the same read as the slow path's, made here. */
  if (!(a & 1u) || !(pf->current.valid && pf->current.word == w)) {
    const uint64_t from = pf->branch && pf->branch_read < t ? pf->branch_read : t, ready = from + 4;
    if (!(pf->next.valid && pf->next.word == w) && from >= S->gfrom[SA1C_M_ROM] && ready <= S->lim[SA1C_M_ROM]) {
      const uint64_t done = ready > t + 2 ? ready : t + 2;
      if (done <= S->lim[SA1C_M_OTHER]) {
        sa1c_pf_save(S);
        pf->current = (Sa1cWord){w, from, ready, true};
        const uint64_t start = ready > t ? ready : t;
        pf->next = (Sa1cWord){(w & 0xff0000u) | ((w + 2u) & 0xfffeu), start, 0, true};
        pf->branch = false;
        S->clk = done;
        return true;
      }
    }
  }
  return sa1c_fetch_slow(S, a);
}

/* The flow rules of sa1_step_end after a jump, call, return or taken branch: the controller re-reads the target. */
static inline void sa1c_flow(Sa1C *S) { sa1c_pf_save(S); S->pf->current.valid = false; S->pf->next.valid = false; }
static inline void sa1c_taken(Sa1C *S, uint64_t last_cycle_start) {
  sa1c_pf_save(S);
  S->pf->current.valid = false; S->pf->next.valid = false;
  S->pf->branch = true; S->pf->branch_read = last_cycle_start;
}

/* Values: the effect of an access, after its timing. Registers and everything with a side effect go through sa1.c. */
static inline uint8_t sa1c_rd(Sa1C *S, uint32_t a) {
  const uint8_t v = sa1c_load8(S, a);
  S->ob = v;
  return v;
}
static inline void sa1c_wr(Sa1C *S, uint32_t a, uint8_t v) { sa1c_store8(S, a, v); S->ob = v; }

/* ---- The runner's side ----------------------------------------------------------------------------------------------------- */

void sa1c_attach(Sa1 *sa1);                         /* from sa1_create: reads SNESRECOMP_SA1_COMPILED, finds the table */
Sa1C *sa1c_of(Sa1 *sa1);
void sa1c_set_table(Sa1 *sa1, const Sa1cTable *table);   /* tests and hosts: another table (NULL: none) */
void sa1c_set_enabled(Sa1 *sa1, bool on);
/* Run compiled code from the SA-1's current pc while instructions end before `target`. Returns the instructions made. */
uint32_t sa1c_run_to(Sa1 *sa1, uint64_t target);

#ifdef __cplusplus
}
#endif
#endif
