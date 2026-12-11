/*
 * Nintendo SA-1 coprocessor for SNESRecomp.
 *
 * The instruction engine is interp816 (LakeSnes, MIT). The surrounding SA-1
 * memory map and peripheral behavior are a C adaptation of ares' SA-1 core:
 *
 *   Copyright (c) 2004-2025 ares team, Near et al
 *   ISC license; see THIRD_PARTY_ATTRIBUTION.md.
 *
 * This file deliberately models the chip, not Super Mario RPG. No title
 * addresses or command shortcuts live here.
 */
#include "ram_probe.h"
#include "../ram_code_track.h"
#include "sa1.h"

#include "sa1_compiled.h"
#include "announce.h"
#include "desync.h"
#include "interp816.h"
#include "tier2_capture.h"

#include <limits.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Kept out of the hot paths they hang off (the DMA's: most accesses never see one). */
#if defined(__GNUC__) || defined(__clang__)
#define SA1_COLD __attribute__((noinline, cold))
#elif defined(_MSC_VER)
#define SA1_COLD __declspec(noinline)
#else
#define SA1_COLD
#endif
/* For the access-timing code made twice, with and without a DMA's checks (`dma` a constant). */
#if defined(__GNUC__) || defined(__clang__)
#define SA1_INLINE inline __attribute__((always_inline))
#elif defined(_MSC_VER)
#define SA1_INLINE __forceinline
#else
#define SA1_INLINE inline
#endif

enum {
  SA1_IRAM_SIZE = 2048,
  SA1_MASTER_CLOCKS_PER_CPU_CYCLE = 2,
  SA1_EVENT_LOG = 16,
  SA1_CPU_RING = 1024,      /* S-CPU cycles kept for the conflict checks: a few scanlines; the SA-1 is caught up before an
                             * append would overwrite one it may still need (lazy catch-up) */
  SA1_CPU_RING_REACH = 512, /* clocks a logged cycle is trusted to say what the S-CPU does on */
  SA1_CPU_RING_SKEW = 64,   /* clocks an entry's end may lie before an earlier entry's (a cycle inside a refresh) */
  SA1_IDLE_SPANS = 8,       /* S-CPU waits (WAI) kept for the conflict checks */
  SA1_WAIT_LIMIT = 64,      /* SA-1 cycles one access waits at most */
};

/* Memory the SA-1 and the S-CPU contend for. */
enum { SA1_MEM_OTHER, SA1_MEM_ROM, SA1_MEM_BWRAM, SA1_MEM_IRAM };

typedef struct Sa1CpuCycle {
  uint64_t start;
  uint64_t end;               /* start + length */
  uint32_t length;
  uint32_t address;
  uint8_t kind;               /* Sa1CpuCycleKind */
  uint8_t memory;             /* SA1_MEM_* the address is on, worked out once */
  uint8_t predicted;          /* a NEXT cycle: replaced by the next instruction's own */
  uint8_t hole;               /* it starts after the end of the entry before it (ring_fix) */
  /* Pattern lock (kind SA1_CPU_CYCLE_PATTERN, designs/sa1-pattern-locks.md): `pk` back-to-back iterations of the `pn` cycles
   * whose lengths and memories are pl[] and pm[], `pL` clocks per iteration; end = start + pk * pL. For such an entry `length`,
   * `memory` and `address` are those of its LAST cycle (what "the S-CPU goes on with cycles like the latest" needs). For
   * every entry `pmask` has a bit (1 << SA1_MEM_*) for each memory a cycle of it is on. */
  uint8_t pmask;
  uint8_t pn;
  uint32_t pL, pk;
  uint8_t pl[SA1_PATTERN_MAX], pm[SA1_PATTERN_MAX];
  /* Entries before this one, in the ring's order: on each memory (SA1_MEM_*) and with a hole before them. Only the
   * differences mean anything (the oldest entry's counts are not zero). */
  uint32_t before[5];
} Sa1CpuCycle;

/* A stretch in which the S-CPU uses no bus but idles on the address of its last cycle (WAI): one entry
 * from the start of the wait to the wake clock, open (`open`) until the wake; its cycles are `length`
 * clocks from `start`, never written out. */
typedef struct Sa1IdleSpan {
  uint64_t start, end;
  uint32_t length;
  uint8_t memory;
  bool open;
} Sa1IdleSpan;

static int g_why_on;                 /* SNESRECOMP_SA1_WHY=1: debug counters of the compiled tier's slow paths and catch-up runs (sa1_compiled.inc) */
static uint8_t s_qu_why, s_qu_kind, s_qu_mem;   /* the last loop_quiet_until's reason (debug) */
static uint64_t g_why_pub[8][3];     /* published entries by kind: calls, cycles, instructions' worth (debug) */
static uint64_t g_why_skip[2];       /* instructions the loop engine skipped (closed form) or replayed, counted as made (debug) */
static uint8_t g_why_stop;           /* why the compiled run ended: what the interpreter's next steps are for (debug; sa1_compiled.inc) */
static uint8_t g_gm_out, g_qz_why;   /* grant audit (debug): what grant_make did last (0 not called, 1 made, 2 until inside the window, 3 no bound known, 4 grants off, 5 made inside an open wait), and why loop_quiet_until gave 0 */
static uint8_t s_cu_why;
int g_sa1_dma_read __attribute__((weak));   /* the S-CPU's DMA is making this read (dma.c) */
#define s_dma_read g_sa1_dma_read
static uint64_t s_cu_count[16];   /* catch-ups made, by who asked (s_cu_why): the S-CPU's register and memory reads are 4 and 5, its writes 12 and 13 */             /* who asked for a catch-up (debug) */
typedef struct Sa1RomWord {
  uint32_t word;              /* address of the word's even byte */
  uint64_t start;             /* master clock its read may start */
  uint64_t ready;             /* master clock its read ends (`current` only) */
  bool valid;
} Sa1RomWord;
typedef struct Sa1RomPrefetch {
  Sa1RomWord current, next;
  uint64_t branch_read;
  bool branch;
} Sa1RomPrefetch;

/* A shared-memory access the SA-1 CPU made while a DMA ran (accurate model). */
typedef struct Sa1Claim {
  uint64_t start, end;
  uint8_t memory;
} Sa1Claim;

/* The kinds of normal DMA the accurate model runs as a bus master of its own. */
enum { SA1_DMA_NONE, SA1_DMA_ROM_IRAM, SA1_DMA_ROM_BWRAM, SA1_DMA_IRAM_BWRAM, SA1_DMA_BWRAM_IRAM };
enum { SA1_DMA_CLAIMS = 16 };

/* Normal DMA (accurate model). It moves its bytes beside the SA-1 CPU, each in a slot of its own
 * (dma_slot); a byte is made once the SA-1 has been brought past its slot's end. */
typedef struct Sa1Dma {
  uint8_t kind;               /* SA1_DMA_*: the transfer running or the latest one */
  bool active;                /* bytes left to move */
  uint32_t left;
  uint64_t start;             /* clock it started (the end of the register write) */
  uint64_t clock;             /* the end of the latest byte: the next one starts no earlier */
  uint64_t end;               /* the end of its last byte (or the clock it was stopped) */
  /* ROM source: the 16-bit word read latest, when its read ends, and the clock the read of the
   * next may start (as soon as the transfer starts on this one). */
  uint32_t rom_word;
  bool rom_valid;
  uint64_t rom_ready, rom_next;
  /* The CPU's accesses to I-RAM and BW-RAM while it ran, which a byte's slot avoids. */
  Sa1Claim claims[SA1_DMA_CLAIMS];
  uint32_t claim_count;
} Sa1Dma;

typedef struct Sa1Io {
  /* $2200-$220f: CPU control and interrupt communication. */
  bool sa1_irq, sa1_ready, sa1_reset, sa1_nmi;
  uint8_t smeg;
  bool cpu_irq_enable, chdma_irq_enable;
  uint16_t reset_vector, nmi_vector, irq_vector;
  bool cpu_irq, cpu_irq_vector_switch, cpu_nmi_vector_switch;
  uint8_t cmeg;
  bool sa1_irq_enable, timer_irq_enable, dma_irq_enable, sa1_nmi_enable;
  uint16_t snes_nmi_vector, snes_irq_vector;

  /* Timer. */
  bool timer_linear, timer_v_enable, timer_h_enable;
  uint16_t h_count_target, v_count_target;

  /* Super MMC and write protection. */
  bool bank_mode[4];
  uint8_t bank_select[4];
  uint8_t snes_bwram_page;
  bool bwram_bitmap_window;
  uint8_t sa1_bwram_page;
  bool snes_bwram_write_enable, sa1_bwram_write_enable;
  uint8_t bwram_protect;
  uint8_t snes_iram_write_mask, sa1_iram_write_mask;

  /* DMA and character conversion. */
  bool dma_enable, dma_priority, char_conversion_enable;
  bool char_conversion_select, dma_dest_bwram;
  uint8_t dma_source;
  bool char_dma_end;
  uint8_t char_dma_size, char_dma_bpp;
  uint32_t dma_source_address, dma_dest_address;
  uint16_t dma_count;
  bool bitmap_2bpp;
  uint8_t bitmap_registers[16];

  /* Arithmetic and variable-bit reader. */
  bool arithmetic_accumulate, arithmetic_divide;
  uint16_t arithmetic_a, arithmetic_b;
  uint64_t arithmetic_result;
  bool arithmetic_overflow;
  bool variable_auto_increment;
  uint8_t variable_length, variable_bit;
  uint32_t variable_address;

  /* Flag registers. */
  bool cpu_irq_flag, chdma_irq_flag;
  bool sa1_irq_flag, timer_irq_flag, dma_irq_flag, sa1_nmi_flag;
  uint16_t latched_h_count, latched_v_count;
} Sa1Io;

/* Wait-loop detector (sa1_loop_note): the SA-1's state at each visit of a loop head, to find a period after which
 * everything repeats; see the comment at loop_skip. */
enum {
  SA1_LOOP_VISITS = 40,       /* visits of the head kept */
  SA1_LOOP_MAXM = 16,         /* visits in the longest period tried */
  SA1_LOOP_RECS = 256,        /* instructions kept (a period is at most this many) */
#ifdef SA1_LOOP_MARGIN_CLOCKS
  SA1_LOOP_MARGIN = SA1_LOOP_MARGIN_CLOCKS,
#else
  SA1_LOOP_MARGIN = 16,       /* clocks of slack around the lookups of an iteration */
#endif
  SA1_LOOP_TAIL = 32,         /* clocks kept before the target besides a period */
  SA1_LOOP_READS = 8,         /* I-RAM bytes the loop's reads are kept by */
  SA1_CERT_SLACK = 64,        /* clocks past the S-CPU's the SA-1's last instruction may end (timer match) */
  SA1_LOOP_EVS = 1024,        /* bus/internal cycles kept for the instructions in SA1_LOOP_RECS (the iteration template) */
  SA1_REPLAY_MAXI = 32,       /* instructions in the longest iteration replayed */
  SA1_REPLAY_MAXE = 128,      /* cycles in it */
};
typedef struct Sa1LoopKey {   /* the machine at a visit, times relative to it; zeroed first, compared as bytes */
  uint16_t a, x, y, sp, pc, dp, flags;
  uint8_t k, db, pending, pending_polled, open_bus, cur_valid, next_valid, branch, nmi_source, irq_source, io_flags;
  uint32_t cur_word, next_word;
  int64_t cur_start, cur_ready, next_start, branch_read;
} Sa1LoopKey;
typedef struct Sa1LoopVisit {
  uint64_t clock, instructions;
  uint8_t mem;                /* the memories looked up since the visit before */
  uint32_t rec;               /* instructions recorded so far */
  Sa1LoopKey key;
} Sa1LoopVisit;
/* One cycle of an instruction as the model timed it: an internal cycle (k 0, `a` its clocks), a data access (1) or a program
 * fetch (2) at address `a`, or one the template cannot replay (3: made beside a DMA). */
typedef struct Sa1TplEv { uint32_t a; uint8_t k; uint16_t off, len; } Sa1TplEv;   /* off, len: where the cycle starts in its instruction and how long it was (loop_sleep_lim) */
enum { SA1_REC_FLOW = 1, SA1_REC_BRANCH = 2, SA1_REC_TPL = 4 };
typedef struct Sa1LoopRec { uint32_t pc; uint16_t clocks; uint8_t cycles, flags, nev; uint32_t e0; } Sa1LoopRec;
typedef struct Sa1Loop {
  uint32_t head;              /* target of the latest backward flow */
  bool head_valid;
  uint8_t sleep_backoff;      /* attempts to skip after a sleep that failed because the verified iteration itself was held */
  uint32_t visits;            /* visits of the head since the history was cleared */
  uint32_t rec_n;
  uint32_t writes_seen, ext_seen;
  uint64_t last_visit_ins;
  /* The read ledger: what the instructions since the history was cleared read from the memory the S-CPU can write: I-RAM
   * offsets (up to SA1_LOOP_READS, then all of it) and BW-RAM (any). An S-CPU write elsewhere changes nothing the loop sees. */
  uint16_t rd_iram[SA1_LOOP_READS];
  uint8_t rd_n;
  bool rd_iram_all, rd_bw;
  /* The history is a verified period (the head visit `cert_vi`: its registers equal the ones `cert_m` and 2 * cert_m visits
   * before) and every instruction since ran as the period's next one (`cert_i` of `cert_len`, from record `cert_base`). */
  bool cert;
  uint32_t cert_vi, cert_m, cert_base, cert_len, cert_i;
  Sa1LoopVisit visit[SA1_LOOP_VISITS];
  Sa1LoopRec rec[SA1_LOOP_RECS];
  uint32_t ev_n;              /* cycles kept so far (evs is a ring) */
  Sa1TplEv evs[SA1_LOOP_EVS];
} Sa1Loop;

struct Sa1 {
  /* The S-CPU's input queue (two-way queue, stage 3): the cartridge's appends are stored here and replayed in order, through the same
   * bookkeeping as before, when the SA-1 is next asked anything (q_drain: every public entry that can look at the log). The SA-1's
   * deferral state changes only in those entries, which drain first, so a replayed entry sees exactly the state its admission saw. */
  struct Sa1QItem *q;
  struct Sa1QPat *qp;
  uint32_t q_head, q_count, q_max, q_cap, qp_head, qp_count, qp_max, qp_cap;
  bool q_draining;
  /* The S-CPU's value entries: its writes to I-RAM and BW-RAM while the SA-1 is behind, with the value, applied by the SA-1 when its clock reaches
   * the write's clock (sa1_sync_now). The SA-1 sees the old value until then; every S-CPU look at the SA-1's memory or registers catches it up first. */
  struct Sa1QWrite *wq;
  uint32_t wq_head, wq_count, wq_max;
  uint64_t wq_appended;
  struct AnnounceChannel *link;   /* the cartridge's chip -> S-CPU queue (cart_load), NULL with SNESRECOMP_TWO_WAY=0 */
  uint8_t *rom;
  uint32_t rom_size;
  uint8_t *bwram;
  uint32_t bwram_size;
  uint8_t iram[SA1_IRAM_SIZE];
  Interp816 *cpu;
  Sa1Io io;

  uint64_t master_clock;
  uint64_t instructions;
  uint32_t h_counter;
  uint16_t v_counter;
  uint8_t char_dma_line;
  bool bwram_char_dma;
  uint8_t open_bus;
  uint8_t interrupt_vector_kind; /* 1=NMI, 2=IRQ */
  bool entry_read;               /* the instruction run is an interrupt entry: interp816 begins it with a read of the program counter */
  uint32_t extra_cycles;
  uint32_t cpu_bus_address;
  uint8_t cpu_bus_memory;    /* cpu_memory(cpu_bus_address) */
  /* The S-CPU's cycles as its interpreter, DRAM refresh and DMA ran them (accurate model):
   * where each starts, how long it is and the address on the bus. The S-CPU takes memory it
   * shares with the SA-1 for the high phase of SYSCLK, the last 4 clocks of a cycle; see
   * cpu_holds(). Not saved: where the ring does not reach, the address above stands. */
  Sa1CpuCycle cpu_ring[SA1_CPU_RING];
  uint32_t cpu_ring_count;
  uint32_t cpu_ring_first;     /* index of the oldest cycle the ring still holds */
  uint32_t cpu_ring_on[4];   /* the cycles in the ring on each memory (SA1_MEM_*) */
  uint32_t cpu_ring_before_end[5];   /* the counts Sa1CpuCycle.before has for an entry after the last */
  /* Lookup aids for cpu_holds(): the log index of the latest BUS cycle (-1: none) and where the
   * last lookup's search ended (the SA-1 asks for clocks that move on slowly). */
  int64_t cpu_ring_last_bus;
  /* Grants (designs/sa1-pattern-locks.md): per memory the clock range [grant_from, grant_until) in which the published log holds the
   * memory at no clock: a query for a window inside it answers 0 with one compare. Empty (0, 0) when unknown. */
  uint64_t grant_from[4], grant_until[4];
  uint8_t grant_why[4], grant_kind[4], grant_mem[4];   /* SNESRECOMP_SA1_WHY (debug): what ended the grant: 1 log end, 2 own entry (kind, memory), 3 hole, 4 predicted */
  uint32_t cpu_ring_hint_q[4];   /* per memory: the SA-1 asks for clocks that move on, per memory they only move forward */
  bool has_predicted;                 /* a predicted NEXT cycle is in the log (a few entries from its end) */
  uint8_t run_until;                  /* sa1_run_until: the stop conditions of the run in progress (SA1_UNTIL_*), 0 = a plain run */
  bool run_stopped;                   /* a stop condition fired: the run ends at the instruction boundary */
  Sa1Watch watch[SA1_WATCH_MAX];      /* SA1_UNTIL_WRITE: the memory ranges whose SA-1 writes stop the run and are announced (ANN_SA1W) */
  uint8_t watch_n;
  uint32_t watch_hits;       /* writes into the watched ranges since sa1_watch_set (counted whether or not a run stops at them) */
  Sa1IdleSpan idle[SA1_IDLE_SPANS];   /* the latest waits, in time order */
  uint32_t idle_count;
  uint8_t idle_memories;              /* bit per memory (SA1_MEM_*) of the spans kept */
  /* The SA-1's ROM controller (accurate model): it reads the ROM a 16-bit word at a time, in
   * two SA-1 cycles, and holds the word the program is running from (`current`) and the one
   * after it (`next`), which it starts to read as soon as the program starts on the current
   * one. `branch_read` is the start of a taken branch's last cycle, in which it already reads
   * the branch target. Part of the instruction snapshot; saved from v15 (an older state reads
   * again). */
  Sa1RomPrefetch fetch;
  /* Timed models (accurate, fast): the instruction in progress. A sync that
   * reaches the S-CPU's clock part-way through it stops before the first bus
   * access that has not happened yet by then; the instruction is rewound and
   * later run again from its start, the accesses already made replayed from
   * this log (reads return what they read, writes are not repeated). Saved. */
  struct {
    bool partial;
    bool interrupt;            /* the instruction is an interrupt entry */
    bool asleep;
    uint8_t vector_kind;
    uint8_t count;             /* events already done */
    uint64_t start;            /* master clock at the instruction's start */
    uint16_t end[SA1_EVENT_LOG];  /* each event's end, clocks from start */
    uint8_t value[SA1_EVENT_LOG]; /* each read's value */
    /* The interrupt to take before the next instruction, as polled at the
     * start of the last cycle of the one before (0 none, 1 NMI, 2 IRQ), and
     * whether that poll has happened yet (it is due at or after the clock a
     * sync stopped at, then it is made when the SA-1 next runs). */
    uint8_t pending;
    bool pending_polled;
    Interp816 snapshot;        /* the CPU at the instruction's start */
    Sa1RomPrefetch fetch;      /* the ROM controller there */
    Sa1RomPrefetch fetch_resume; /* and after the events already made */
  } step;
  /* Per run of an instruction (not saved). */
  uint32_t ev_index;
  uint64_t ev_clock;
  uint64_t ev_target;
  bool ev_stopped;
  bool ev_resumed;             /* the ROM controller is past the replayed events */
  bool ev_running;             /* an instruction is being run (ev_* describe it) */
  bool timer_base_set;         /* the new core's wrapper runs an instruction: the timer counters (h_counter, v_counter) are those of timer_base (the instruction's, or its resume's, start); master_clock is the access's end (not saved) */
  uint64_t timer_base;
  bool ev_blocked;             /* the access waits on a DMA that outlasts ev_target */
  uint32_t ev_events;          /* bus and internal cycles, for the self-check */
  uint32_t tpl_a[SA1_EVENT_LOG];   /* the instruction's cycles as timed (the iteration template; not saved) */
  uint8_t tpl_k[SA1_EVENT_LOG];
  bool tpl_ok;                 /* they are all recorded (the instruction started in this run, not in a loaded state) */
  uint64_t ev_last_start;      /* start of the latest bus or internal cycle */
  uint8_t first_read;
  bool first_read_seen;
  Sa1Observer observer;
  void *observer_context;
  uint32_t observer_addresses[4];
  size_t observer_count;
  /* Normal DMA in progress (accurate model). Saved (v15). */
  Sa1Dma dma;
  /* The clock of the latest sync: the S-CPU's when it writes a register. Saved (v15). */
  uint64_t sync_clock;
  /* Lazy catch-up (accurate and fast models): while the S-CPU runs on logged cycles the SA-1 is not run at each of its
   * instruction boundaries; sync_clock (the latest clock asked for) is what it is brought to at the next point where
   * something observes it (sa1_catch_up). Not saved: the state is caught up first. */
  bool deferred;
  bool deferred_bus_valid;     /* the latest deferred call went by a verified loop (loop_defer_ok): its bus address is set at the catch-up */
  uint32_t deferred_bus;
  bool nodeferloop;            /* never defer for a verified loop (SNESRECOMP_SA1_NODEFERLOOP=1, tests) */
  bool eager;                  /* never defer (SNESRECOMP_SA1_EAGER=1, tests) */
  uint64_t gap_end;            /* start of the cycle after it */
  bool gap_pending;            /* a cycle was logged after a stretch with none: lookups in it want the state at the next sync call */
  /* Wait-loop skip. Not saved. */
  bool noskip;                 /* never skip (SNESRECOMP_SA1_NOSKIP=1, tests) */
  uint8_t loop_mem;            /* memories (bit per SA1_MEM_*) the conflict lookups were made on since the loop head's last visit */
  uint32_t ext_writes;         /* the S-CPU's accesses that may have changed what the SA-1 sees (sa1_cpu_write, memory pointers) */
  uint32_t writes;             /* memory writes and register reads with effects the SA-1 made */
  uint64_t loop_skips, loop_clocks;   /* skips made and the clocks in them */
  bool noreplay;               /* never replay iterations (SNESRECOMP_SA1_NOREPLAY=1, tests) */
  bool noclosed;               /* never skip in closed form (SNESRECOMP_SA1_NOCLOSED=1, tests: replay alone) */
  uint64_t replay_runs, replay_iters, replay_instr, replay_clocks;   /* iterations run from the template, see loop_replay */
  Sa1Loop loop;
  /* Compiled SA-1 code (sa1_compiled.inc, designs/sa1-compile.md): NULL when none is linked. Not saved. */
  Sa1C *comp;
  uint8_t vec_bank0_only;  /* the execution model's sa1_vector_override_bank0_only (sa1_dev_set_vector_override_bank0_only) */
  uint8_t hcr_at_read;   /* the execution model's sa1_hcr_at_read (sa1_dev_set_hcr_at_read); 0: $2302 latches the counters of the instruction's start */
  uint8_t bwram_narrow;  /* the execution model's sa1_bwram_banks = 0 (sa1_dev_set_bwram_banks): the SA-1's linear BW-RAM window is banks $40-$4F, not $40-$5F */
  uint8_t reset_keeps;  /* the execution model's sa1_reset_regs = 0 (sa1_dev_set_reset_regs): a release of the reset sets only PC and the program bank; power-on S = $01FF */
  uint8_t bwram_open;   /* the execution model's sa1_bwram_protect = 0 (sa1_dev_set_bwram_protect): every BW-RAM write lands */
  uint8_t iram_open;   /* the execution model's sa1_iram_protect = 0 (set by the new core only: sa1_dev_set_iram_protect); 0 = SIWP / CIWP gate the writes */
#ifdef SNESRECOMP_NEW_CORE
  /* The new core's device interface (sa1_dev.h): the behavior variant chosen by core_sa1 and the state only a non-bsnes variant keeps (saved by
   * sa1_dev_saveload). The default build has no such member. */
  const struct Sa1DevOps *dev_ops;
  struct { uint64_t math_start; uint8_t math_pending; uint8_t behavior; } dev;   /* behavior: the SnesBehaviorRef selected */
#endif
};

static uint8_t sa1_bus_read(void *opaque, uint32_t address);
static void sa1_bus_write(void *opaque, uint32_t address, uint8_t data);
static bool loop_cert(Sa1 *sa1, uint64_t T);

/* The history is cleared: so is what it read. */
static inline void loop_restart(Sa1Loop *L) {
  L->visits = 0;
  L->cert = false;
  L->rd_n = 0;
  L->rd_iram_all = L->rd_bw = false;
}

/* The SA-1 read `address`: remember it if it is I-RAM or BW-RAM (what the S-CPU's writes can change). */
static inline void loop_read(Sa1 *sa1, uint32_t address) {
  if ((address & 0x408000u) == 0x008000u || (address & 0xc00000u) == 0xc00000u) return;   /* ROM: the S-CPU cannot write it */
  const uint16_t lo = (uint16_t)address;
  const uint8_t bank = (uint8_t)(address >> 16), canonical = bank & 0x7f;
  Sa1Loop *L = &sa1->loop;
  if (canonical < 0x40 && (lo < 0x800 || (lo >= 0x3000 && lo < 0x3800))) {
    const uint16_t off = lo & 0x7ff;
    for (uint32_t i = 0; i < L->rd_n; i++) if (L->rd_iram[i] == off) return;
    if (L->rd_n < SA1_LOOP_READS) L->rd_iram[L->rd_n++] = off; else L->rd_iram_all = true;
  } else if ((canonical < 0x40 && lo >= 0x6000 && lo < 0x8000) || (bank >= 0x40 && bank < 0x70)) {
    L->rd_bw = true;
  }
}

/* The S-CPU wrote (or took a pointer to) `address`: does it change what the loop's history read? Registers always do
 * (interrupt flags, the memory mapping, the write protection). */
static inline bool loop_scpu_hits(const Sa1 *sa1, uint8_t bank, uint16_t address, bool pointer) {
  const Sa1Loop *L = &sa1->loop;
  const uint8_t canonical = bank & 0x7f;
  if (canonical < 0x40 && address >= 0x2200 && address < 0x2400) return true;
  if (canonical < 0x40 && address >= 0x3000 && address < 0x3800) {
    if (pointer || L->rd_iram_all) return L->rd_n || L->rd_iram_all;
    for (uint32_t i = 0; i < L->rd_n; i++) if (L->rd_iram[i] == (address & 0x7ffu)) return true;
    return false;
  }
  if ((canonical < 0x40 && address >= 0x6000 && address < 0x8000) || (bank >= 0x40 && bank < 0x50)) return L->rd_bw;
  return false;
}

/* SA-1 timing model, chosen by SNESRECOMP_SA1_TIMING:
 *   accurate (default): as hardware / bsnes. Each bus cycle is timed where it
 *     happens in the instruction: one SA-1 cycle (2 master clocks), BW-RAM
 *     two; an access waits one more cycle (ROM) or two (BW-RAM, I-RAM) while
 *     the S-CPU is on the same memory; a jump, call or return into ROM (and a
 *     taken branch to an odd ROM address) costs a cycle at its end; the S-CPU
 *     sees an SA-1 access only once the access's bus cycle is over.
 *   fast: bsnes' delayed-sync coprocessor mode (BizHawk's FastCoprocessors):
 *     as accurate, without the waits for the S-CPU.
 *   hybrid: the earlier model: whole instructions at the 65816 cycle count,
 *     BW-RAM +1, ROM +1 while the S-CPU is on ROM. */
typedef enum { SA1_TIMING_ACCURATE, SA1_TIMING_FAST, SA1_TIMING_HYBRID } Sa1Timing;

static Sa1Timing sa1_timing(void) {
  static int mode = -1;
  if (mode < 0) {
    const char *v = getenv("SNESRECOMP_SA1_TIMING");
    mode = SA1_TIMING_ACCURATE;
    if (v && !strcmp(v, "fast")) mode = SA1_TIMING_FAST;
    else if (v && !strcmp(v, "hybrid")) mode = SA1_TIMING_HYBRID;
  }
  return (Sa1Timing)mode;
}

bool sa1_timing_is_hybrid(void) { return sa1_timing() == SA1_TIMING_HYBRID; }
bool sa1_timing_is_accurate(void) { return sa1_timing() == SA1_TIMING_ACCURATE; }

static bool sa1_rom_address(uint32_t address) {
  return (address & 0x408000u) == 0x008000u ||
         (address & 0xc00000u) == 0xc00000u;
}

static bool sa1_bwram_address(uint32_t address) {
  return (address & 0x40e000u) == 0x006000u ||
         (address & 0xe00000u) == 0x400000u ||
         (address & 0xf00000u) == 0x600000u;
}

static bool sa1_iram_address(uint32_t address) {
  return (address & 0x40f800u) == 0x000000u ||
         (address & 0x40f800u) == 0x003000u;
}

/* Which shared memory an S-CPU bus address is on. */
static int cpu_memory(uint32_t cpu) {
  if (sa1_rom_address(cpu)) return SA1_MEM_ROM;
  if ((cpu & 0x40e000u) == 0x006000u || (cpu & 0xf00000u) == 0x400000u) return SA1_MEM_BWRAM;
  if ((cpu & 0x40f800u) == 0x003000u) return SA1_MEM_IRAM;
  return SA1_MEM_OTHER;
}

#define RING(i) (&sa1->cpu_ring[(i) % SA1_CPU_RING])

/* An entry that stands for S-CPU bus cycles (the latest of them says what the S-CPU goes on with). */
static inline bool ring_buslike(const Sa1CpuCycle *c) { return c->kind == SA1_CPU_CYCLE_BUS || c->kind == SA1_CPU_CYCLE_PATTERN; }
/* The counts of entries on each memory (an entry is on every memory one of its cycles is on). */
static inline void ring_on_add(Sa1 *sa1, const Sa1CpuCycle *c, int delta) {
  for (int m = 0; m < 4; m++) if (c->pmask >> m & 1) sa1->cpu_ring_on[m] += (uint32_t)delta;
}

static inline void grant_reset(Sa1 *sa1) { memset(sa1->grant_from, 0, sizeof sa1->grant_from); memset(sa1->grant_until, 0, sizeof sa1->grant_until); }
static uint64_t s_late_clamps;
/* An entry appended below the end of a grant on a memory it uses: with entries appended in start order and a grant ending at the
 * published log's end or at a predicted fetch this does not happen; counted (SA1ANSWERHASH line) and made safe by lowering the grant. */
static void grant_clamp(Sa1 *sa1, uint8_t pmask, uint64_t start) {
  for (int m = 1; m < 4; m++) {
    if (!(pmask >> m & 1) || !sa1->grant_until[m] || start >= sa1->grant_until[m]) continue;
    if (start <= sa1->grant_from[m]) sa1->grant_from[m] = sa1->grant_until[m] = 0; else sa1->grant_until[m] = start;
    s_late_clamps++;
  }
}

/* Measurement hooks (sa1_p0.h, env SNESRECOMP_SA1_P0_STATS / SNESRECOMP_SA1_TRACE_HASH; default off). */
static unsigned g_sa1_p0;
static void p0_note_access(uint32_t address);
static void p0_loop_detected(const Sa1 *sa1, uint32_t from, uint32_t to);
static void p0_loop_skipped(const Sa1 *sa1, uint32_t from, uint32_t to, uint64_t k, uint64_t span);
static void p0_trace_skipped(uint32_t ninstr, uint64_t k, uint64_t period);
static void p0_init(void);
static uint64_t g_p0_waits;
static uint64_t g_p0_cpu_cycles[4], g_p0_cpu_clocks[4];   /* the S-CPU's logged BUS cycles by memory */
static int g_p0_why;   /* why loop_skip refused (P0_V_*) */
static void p0_visit(int outcome);
static void p0_reset(int why, uint32_t visits);
enum { P0_X_INTERRUPT, P0_X_SA1_WRITE, P0_X_SCPU_WRITE, P0_X_NEW_HEAD, P0_X_NOT_SKIPPABLE, P0_X_N };
enum { P0_V_WARM, P0_V_SKIPPED, P0_V_TIMER0, P0_V_NOENV, P0_V_ENVSHORT, P0_V_NOROOM, P0_V_RETRY, P0_V_N };

/* The log invariants, checked as cycles are logged when SNESRECOMP_SA1_LOG_CHECK is set: in time
 * order, and one owner of the bus at a time (no cycle starts before the one before it ends). A
 * violation is counted by the kinds of the two cycles and the first few are printed at exit. */
static uint64_t s_log_checked, s_log_unordered, s_log_overlap[4][4], s_log_overlap_clocks[4][4];
static void log_check_report(void) {
  fprintf(stderr, "SA1LOG checked=%llu unordered=%llu\n", (unsigned long long)s_log_checked,
          (unsigned long long)s_log_unordered);
  for (int a = 0; a < 4; a++)
    for (int b = 0; b < 4; b++)
      if (s_log_overlap[a][b])
        fprintf(stderr, "SA1LOG overlap kinds %d then %d: %llu cycles, %llu clocks\n", a, b,
                (unsigned long long)s_log_overlap[a][b], (unsigned long long)s_log_overlap_clocks[a][b]);
}
static int log_check_on(void) {
  static int on = -1;
  if (on < 0) {
    on = getenv("SNESRECOMP_SA1_LOG_CHECK") != NULL;
    if (on) atexit(log_check_report);
  }
  return on;
}
SA1_COLD static void log_check(const Sa1 *sa1, uint32_t index) {
  const Sa1CpuCycle *c = RING(index);
  const uint32_t oldest = sa1->cpu_ring_first;
  s_log_checked++;
  if (index > oldest) {
    const Sa1CpuCycle *p = RING(index - 1);
    if (p->start > c->start) s_log_unordered++;
    if (p->end > c->start) {
      const unsigned pk = p->kind == SA1_CPU_CYCLE_PATTERN ? 0u : p->kind, ck = c->kind == SA1_CPU_CYCLE_PATTERN ? 0u : c->kind;   /* a pattern lock counts as a bus cycle */
      s_log_overlap[pk][ck]++;
      s_log_overlap_clocks[pk][ck] += (p->end < c->end ? p->end : c->end) - c->start;
    }
  }
}

#if DESYNC_CHECK_BUILD
/* Audit mode: the two cycles and the ring's tail, with the common context. */
static void sa1_audit_report(enum DesyncKind k, const Sa1 *sa1, uint32_t j, const Sa1CpuCycle *p, const Sa1CpuCycle *c) {
  if (!desync_audit_report(k)) return;
  FILE *out = desync_audit_file();
  fprintf(out, "SA1LOG %s: ring index %u of %u: cycle kind %d start=%llu end=%llu address=%06x follows kind %d start=%llu end=%llu address=%06x\n",
          desync_name((int)k), j, sa1->cpu_ring_count, c->kind, (unsigned long long)c->start, (unsigned long long)c->end, c->address, p->kind,
          (unsigned long long)p->start, (unsigned long long)p->end, p->address);
  for (uint32_t i = j >= 6 && j - 6 > sa1->cpu_ring_first ? j - 6 : sa1->cpu_ring_first; i < j + 3 && i < sa1->cpu_ring_count; i++) {
    const Sa1CpuCycle *e = RING(i);
    fprintf(out, "  ring %u: kind %d start=%llu end=%llu address=%06x predicted=%d\n", i, e->kind, (unsigned long long)e->start,
            (unsigned long long)e->end, e->address, e->predicted);
  }
  if (rtl_timing_audit_context) rtl_timing_audit_context(out, desync_name((int)k));
}
#define SA1_AUDIT_REPORT(k, sa1, j, p, c) do { if (desync_audit()) sa1_audit_report(k, sa1, j, p, c); } while (0)
#else
#define SA1_AUDIT_REPORT(k, sa1, j, p, c) ((void)0)
#endif

/* The hole flags and the counts before each entry, from entry `from` (at least the oldest) to the end of the log, after the
 * log changed there: an entry put in or taken out, or entries moved. */
static void ring_fix(Sa1 *sa1, uint32_t from) {
  const uint32_t n = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
  if (from < first) from = first;
  uint32_t acc[5] = {0, 0, 0, 0, 0};
  if (from > first) {
    const Sa1CpuCycle *p = RING(from - 1);
    memcpy(acc, p->before, sizeof acc);
    for (int m = 0; m < 4; m++) acc[m] += p->pmask >> m & 1;
    acc[4] += p->hole;
  }
  for (uint32_t i = from; i < n; i++) {
    Sa1CpuCycle *c = RING(i);
    c->hole = i > first && c->start > RING(i - 1)->end;
    memcpy(c->before, acc, sizeof acc);
    for (int m = 0; m < 4; m++) acc[m] += c->pmask >> m & 1;
    acc[4] += c->hole;
  }
  memcpy(sa1->cpu_ring_before_end, acc, sizeof acc);
}

/* A cycle that no longer is the S-CPU's next: the predicted NEXT cycle goes (`index`: it is at the end
 * of the log, or a few entries before it when a general DMA's slots were logged after it). */
static void ring_remove_impl(Sa1 *sa1, uint32_t index, bool catch_up) {
  if (catch_up && sa1->deferred) { s_cu_why = 1; sa1_catch_up(sa1); }   /* the SA-1 is run on the log as the deferred calls saw it */
  const uint32_t n = sa1->cpu_ring_count, oldest = sa1->cpu_ring_first;
  ring_on_add(sa1, RING(index), -1);
  for (uint32_t i = index; i + 1 < n; i++) *RING(i) = *RING(i + 1);
  sa1->cpu_ring_count = n - 1;
  ring_fix(sa1, index);
  if (sa1->cpu_ring_last_bus >= (int64_t)index) {
    int64_t i = (int64_t)n - 2;
    while (i >= (int64_t)oldest && !ring_buslike(RING((uint32_t)i))) i--;
    sa1->cpu_ring_last_bus = i >= (int64_t)oldest ? i : -1;
  }
}
static uint64_t s_pred_cut;   /* predicted fetches cut by a cycle that is not their repeat */
static void ring_remove(Sa1 *sa1, uint32_t index) { ring_remove_impl(sa1, index, true); }
static void ring_pop(Sa1 *sa1) { ring_remove(sa1, sa1->cpu_ring_count - 1); }

static void idle_close(Sa1 *sa1, uint64_t at) {
  if (!sa1->idle_count) return;
  Sa1IdleSpan *s = &sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS];
  if (!s->open) return;
  s->open = false;
  s->end = at > s->start ? at : s->start;
  /* a grant given inside the wait (grant_make) ends where the wait does: what follows is the log's, or a hole's */
  for (int m = 1; m < 4; m++) {
    if (!sa1->grant_until[m] || sa1->grant_until[m] <= s->end) continue;
    if (s->end <= sa1->grant_from[m]) sa1->grant_from[m] = sa1->grant_until[m] = 0; else sa1->grant_until[m] = s->end;
  }
}

/* The S-CPU waits from `start`: its latest cycle is the last it ran (a predicted next fetch is not),
 * and it goes on idling on that address. */
static void idle_open(Sa1 *sa1, uint64_t start, uint32_t length) {
  idle_close(sa1, start);
  if (sa1->cpu_ring_count > sa1->cpu_ring_first && RING(sa1->cpu_ring_count - 1)->predicted) ring_pop(sa1);
  sa1->has_predicted = false;
  const uint32_t address = sa1->cpu_ring_last_bus >= (int64_t)sa1->cpu_ring_first
                               ? RING((uint32_t)sa1->cpu_ring_last_bus)->address : sa1->cpu_bus_address;
  Sa1IdleSpan *s = &sa1->idle[sa1->idle_count++ % SA1_IDLE_SPANS];
  s->start = start;
  s->end = UINT64_MAX;
  s->length = length ? length : 6;
  s->memory = (uint8_t)cpu_memory(address);
  s->open = true;
  sa1->idle_memories = 0;
  for (uint32_t i = sa1->idle_count > SA1_IDLE_SPANS ? sa1->idle_count - SA1_IDLE_SPANS : 0; i < sa1->idle_count; i++)
    sa1->idle_memories |= (uint8_t)(1u << sa1->idle[i % SA1_IDLE_SPANS].memory);
}

/* A hole in the log before `until`: the lookups there (no logged cycle overlaps) go by the state at the S-CPU's sync
 * calls, so those calls run the SA-1 at once until it is past `until` (sa1_sync_at).
 * Rule 1a: DMA/HDMA set-up, tail, halt and the refresh inside a long DMA are stretches of the ownership timeline now, so a
 * running log has no holes and nothing is noted for them (SNESRECOMP_SA1_GAPSTAT still counts any that appear, by site).
 * What stays, and why it cannot go yet: the first cycle after boot or a state load (the log has no past to fill it, the
 * lookups before it answer from the S-CPU's address at the call) and the first cycle after a wait (the S-CPU's idle
 * cycles are an IDLE span, not log entries, until a later change logs them as stretches). */
/* SNESRECOMP_SA1_GAPSTAT=1: the holes in the log, counted where one appears (note_gap, for those that stay), by site, by what the S-CPU
 * was doing (idle wait open / just ended, ring empty after boot or a state load, other) and by size; and for a cycle appended
 * after a hole, by its kind and the kind of the entry before it. With every S-CPU cycle logged (compiled or interpreted) the
 * J7 note expected only boot, state load and waits; the DMA/HDMA setup and end clocks are holes too (design 12.13). */
static uint64_t s_gapc[5][4][5], s_gapk[8][8];
/* The holes that stay: counted when the oldest entry leaves the log, in the state every consumer saw. Those at a moment of
 * appending (above) include the ones a later entry fills (the S-CPU's next fetch is logged after the stretches of a halt that
 * came before it); these are the final ones, by the kinds around them and by whether a wait covers them. */
static uint64_t s_gapfin[8][8][2], s_gapfin_dropped;
static unsigned s_gapfin_shown;
static void gapstat_report(void) {
  static const char *const site[5] = {"halt-moved", "dma-merge", "append-first", "append-after-gap", "next-entry-later"};
  static const char *const cls[4] = {"ring-empty(boot/load)", "after-idle(wait)", "other", "idle-open(wait)"};
  static const char *const bkt[5] = {"0", "<=8", "<=64", "<=512", ">512"};
  static const char *const kind[8] = {"BUS", "REFRESH", "DMA", "NEXT", "HALT", "IDLE", "IDLE_END", "?"};
  for (int a = 0; a < 5; a++) for (int c = 0; c < 4; c++) for (int b = 0; b < 5; b++)
    if (s_gapc[a][c][b]) fprintf(stderr, "GAPSTAT site=%s class=%s gap=%s n=%llu\n", site[a], cls[c], bkt[b], (unsigned long long)s_gapc[a][c][b]);
  for (int a = 0; a < 8; a++) for (int b = 0; b < 8; b++)
    if (s_gapk[a][b]) fprintf(stderr, "GAPSTAT append-after-gap new=%s after=%s n=%llu\n", kind[a], kind[b], (unsigned long long)s_gapk[a][b]);
  fprintf(stderr, "GAPSTAT final: %llu entries left the log\n", (unsigned long long)s_gapfin_dropped);
  for (int a = 0; a < 8; a++) for (int b = 0; b < 8; b++)
    if (s_gapfin[a][b][0] || s_gapfin[a][b][1])
      fprintf(stderr, "GAPSTAT final-hole %s then %s: in a wait %llu, not in a wait %llu\n", kind[a], kind[b],
              (unsigned long long)s_gapfin[a][b][0], (unsigned long long)s_gapfin[a][b][1]);
}
static bool gapstat_on(void) {
  static int on = -1;
  if (on < 0) { on = getenv("SNESRECOMP_SA1_GAPSTAT") != NULL; if (on) atexit(gapstat_report); }
  return on;
}
static void gapstat(const Sa1 *sa1, int site, uint64_t start, uint64_t gap, bool ring_empty, int new_kind) {
  if (!gapstat_on()) return;
  int c = ring_empty ? 0 : 2;
  if (!ring_empty && sa1->idle_count) {
    const Sa1IdleSpan *l = &sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS];
    if (l->open) c = 3; else if (l->end == start) c = 1;
  }
  s_gapc[site][c][gap == 0 ? 0 : gap <= 8 ? 1 : gap <= 64 ? 2 : gap <= 512 ? 3 : 4]++;
  if (site == 3) s_gapk[new_kind & 7][sa1->cpu_ring_count > sa1->cpu_ring_first ? RING(sa1->cpu_ring_count - 1)->kind & 7 : 7]++;
}
static void gapstat_final(const Sa1 *sa1) {
  s_gapfin_dropped++;
  if (sa1->cpu_ring_count <= sa1->cpu_ring_first + 1) return;
  const Sa1CpuCycle *e0 = RING(sa1->cpu_ring_first), *e1 = RING(sa1->cpu_ring_first + 1);
  if (e1->start <= e0->end) return;
  bool wait = false;   /* a wait's idle cycles are not entries: the hole is theirs */
  for (uint32_t q = 0; q < sa1->idle_count && q < SA1_IDLE_SPANS; q++) {
    const Sa1IdleSpan *sp = &sa1->idle[(sa1->idle_count - 1 - q) % SA1_IDLE_SPANS];
    if (sp->start < e1->start && (sp->open || sp->end > e0->end)) wait = true;
  }
  s_gapfin[e0->kind & 7][e1->kind & 7][wait ? 0 : 1]++;
  if (!wait && s_gapfin_shown < 8) {
    s_gapfin_shown++;
    fprintf(stderr, "GAPSTAT final-hole example: %llu clocks after kind %d at %llu+%u, before kind %d at %llu\n",
            (unsigned long long)(e1->start - e0->end), e0->kind, (unsigned long long)e0->start, e0->length, e1->kind,
            (unsigned long long)e1->start);
  }
}
static void note_gap(Sa1 *sa1, uint64_t until) {
  if (!sa1->gap_pending || until > sa1->gap_end) sa1->gap_end = until;
  sa1->gap_pending = true;
}

/* Put an entry in the log at index j (the log is in order of start). */
static void ring_put(Sa1 *sa1, uint32_t j, uint64_t start, uint32_t length, uint32_t address, uint8_t kind, uint8_t predicted,
                     const Sa1Pattern *pat, uint32_t reps) {
  const uint32_t n = sa1->cpu_ring_count;
  for (uint32_t i = n; i > j; --i) *RING(i) = *RING(i - 1);
  if (sa1->cpu_ring_last_bus >= (int64_t)j) sa1->cpu_ring_last_bus++;
  sa1->cpu_ring_count = n + 1;
  Sa1CpuCycle *c = RING(j);
  c->start = start;
  c->length = length;
  c->end = start + length;
  c->address = address & 0xffffffu;
  c->memory = (uint8_t)cpu_memory(c->address);
  c->kind = kind;
  c->predicted = predicted;
  c->pmask = (uint8_t)(1u << c->memory);
  c->pn = 0; c->pL = 0; c->pk = 0;
  if (pat) {   /* a pattern lock: `length` is its last cycle's, the entry spans one iteration so far */
    c->pn = pat->n; c->pL = pat->own; c->pk = reps;
    c->end = start + (uint64_t)pat->own * reps;
    c->length = pat->len[pat->n - 1];
    c->memory = pat->mem[pat->n - 1];
    c->pmask = 0;
    for (unsigned i = 0; i < pat->n; i++) { c->pl[i] = pat->len[i]; c->pm[i] = pat->mem[i]; c->pmask |= (uint8_t)(1u << pat->mem[i]); }
  }
  ring_on_add(sa1, c, 1);
  grant_clamp(sa1, c->pmask, start);
  if (g_sa1_p0 && ring_buslike(c)) { g_p0_cpu_cycles[c->memory]++; g_p0_cpu_clocks[c->memory] += length; }
  ring_fix(sa1, j);
  if (ring_buslike(c) && sa1->cpu_ring_last_bus < (int64_t)j) sa1->cpu_ring_last_bus = j;
  if (j > sa1->cpu_ring_first) {   /* the log_check rules, counted in release builds as well */
    const Sa1CpuCycle *p = RING(j - 1);
    if (__builtin_expect(p->start > c->start, 0)) { desync_note(DESYNC_SA1_UNORDERED); SA1_AUDIT_REPORT(DESYNC_SA1_UNORDERED, sa1, j, p, c); }
    else if (__builtin_expect(p->end > c->start, 0)) { desync_note(DESYNC_SA1_OVERLAP); SA1_AUDIT_REPORT(DESYNC_SA1_OVERLAP, sa1, j, p, c); }
  }
  if (log_check_on()) { log_check(sa1, j); if (j + 1 < n + 1) log_check(sa1, j + 1); }
}


/* ---- the S-CPU's input queue of this SA-1 (see struct Sa1): append is a pure store, consumption replays ---- */
/* Two FIFOs in append order: the plain entries (24 bytes) and, for a compiled instruction or block, its pattern (an entry of kind PATTERN
 * stands for the next pattern in the second FIFO). Sizes: a DMA publishes one entry per slot and runs inside one S-CPU instruction,
 * where no sync point can consume, so the entry queue holds a whole 64 KB transfer plus refreshes (131072); the S-CPU's sync points
 * check the fill against the high mark (3/4) and consume past it. An append never finds either full (an assertion that reports
 * the sizes and the high-water marks). */
typedef struct Sa1QItem { uint64_t start; uint32_t length, address; uint8_t kind; } Sa1QItem;
typedef struct Sa1QPat { Sa1Pattern pat; uint32_t addr[SA1_PATTERN_MAX]; bool has_addr; uint32_t reps; uint64_t start; } Sa1QPat;
#define SA1_Q_CAP 131072u
#define SA1_Q_HIGH (SA1_Q_CAP / 4 * 3)
#define SA1_QP_CAP 8192u
#define SA1_QP_HIGH (SA1_QP_CAP / 4 * 3)
typedef struct Sa1QWrite { uint64_t time; uint16_t address; uint8_t bank, data; } Sa1QWrite;
static void sa1_wq_apply(Sa1 *sa1, const Sa1QWrite *w);
/* A restart of the timeline drops what the SA-1 had not reached: the writes it holds are made now, in order (they are the S-CPU's). */
static void sa1_wq_flush_direct(Sa1 *sa1) {
  while (sa1->wq_count) {
    const Sa1QWrite w = sa1->wq[sa1->wq_head];
    sa1->wq_head = (sa1->wq_head + 1) % SA1_Q_CAP; sa1->wq_count--;
    sa1_wq_apply(sa1, &w);
  }
  sa1->wq_head = 0;
}
static uint64_t s_q_full_asserts, s_q_replayed;
static void sa1_note_cpu_pattern_rep_now(Sa1 *sa1, uint64_t start, const Sa1Pattern *pat, uint32_t reps);
static void sa1_note_cpu_cycle_now(Sa1 *sa1, uint64_t start, uint32_t length, uint32_t address, Sa1CpuCycleKind kind);
void sa1_queue_enable(Sa1 *sa1) {
  if (!sa1 || sa1->q) return;
  sa1->q = (Sa1QItem *)calloc(SA1_Q_CAP, sizeof(Sa1QItem));
  sa1->qp = (Sa1QPat *)calloc(SA1_QP_CAP, sizeof(Sa1QPat));
  if (!sa1->q || !sa1->qp) { free(sa1->q); free(sa1->qp); sa1->q = NULL; sa1->qp = NULL; return; }
  sa1->q_cap = SA1_Q_CAP; sa1->qp_cap = SA1_QP_CAP;
  if (!getenv("SNESRECOMP_SA1_WRITEQ_OFF")) sa1->wq = (Sa1QWrite *)calloc(SA1_Q_CAP, sizeof(Sa1QWrite));
}
bool sa1_queue_high(const Sa1 *sa1) { return sa1 && (sa1->q_count >= SA1_Q_HIGH || sa1->qp_count >= SA1_QP_HIGH || sa1->wq_count >= SA1_Q_HIGH); }
void sa1_catch_up_stats(uint64_t out[16]) { memcpy(out, s_cu_count, sizeof s_cu_count); }
void sa1_queue_stats(const Sa1 *sa1, uint64_t out[6]) { out[4] = sa1 ? sa1->wq_appended : 0; out[5] = sa1 ? sa1->wq_max : 0; out[0] = sa1 ? sa1->q_max : 0; out[1] = s_q_replayed; out[2] = s_q_full_asserts; out[3] = sa1 ? sa1->qp_max : 0; }
static void sa1_q_full(const Sa1 *sa1, const char *which) {
  s_q_full_asserts++;
  fprintf(stderr, "[sa1q] %s queue full on append: entries %u (high mark %u, high-water %u), patterns %u (high mark %u, high-water %u)\n", which,
          sa1->q_cap, SA1_Q_HIGH, sa1->q_max, sa1->qp_cap, SA1_QP_HIGH, sa1->qp_max);
  abort();
}
/* Consume every queued entry in order, with the bookkeeping the append used to do. An entry may catch the SA-1 up (a cut under what a
 * deferred call saw): that run does not consume more (the later entries are not yet the log). */
static void sa1_q_drain(Sa1 *sa1) {
  if (!sa1->q_count || sa1->q_draining) return;
  sa1->q_draining = true;
  while (sa1->q_count) {
    const Sa1QItem it = sa1->q[sa1->q_head];
    sa1->q_head = (sa1->q_head + 1) % sa1->q_cap; sa1->q_count--;
    if (it.kind == SA1_CPU_CYCLE_PATTERN) {
      Sa1QPat *qp = &sa1->qp[sa1->qp_head];
      Sa1Pattern p = qp->pat;
      p.addr = qp->has_addr ? qp->addr : NULL;
      const uint64_t start = qp->start;
      sa1->qp_head = (sa1->qp_head + 1) % sa1->qp_cap; sa1->qp_count--;
      sa1_note_cpu_pattern_rep_now(sa1, start, &p, qp->reps);
    } else {
      sa1_note_cpu_cycle_now(sa1, it.start, it.length, it.address, (Sa1CpuCycleKind)it.kind);
    }
    s_q_replayed++;
  }
  sa1->q_head = 0; sa1->qp_head = 0; sa1->qp_count = 0;
  sa1->q_draining = false;
}
void sa1_note_cpu_pattern(Sa1 *sa1, uint64_t start, const Sa1Pattern *pat) { sa1_note_cpu_pattern_rep(sa1, start, pat, 1); }
/* `reps` back-to-back iterations of the pattern as one entry (cart_note_cpu_pattern_rep): queued like a pattern, replayed with its count. */
void sa1_note_cpu_pattern_rep(Sa1 *sa1, uint64_t start, const Sa1Pattern *pat, uint32_t reps) {
  if (!sa1 || !sa1->q || sa1->q_draining) { sa1_note_cpu_pattern_rep_now(sa1, start, pat, reps); return; }
  if (sa1->q_count >= sa1->q_cap) sa1_q_full(sa1, "entry");
  if (sa1->qp_count >= sa1->qp_cap) sa1_q_full(sa1, "pattern");
  Sa1QItem *it = &sa1->q[(sa1->q_head + sa1->q_count++) % sa1->q_cap];
  it->start = start; it->kind = SA1_CPU_CYCLE_PATTERN;
  Sa1QPat *qp = &sa1->qp[(sa1->qp_head + sa1->qp_count++) % sa1->qp_cap];
  qp->start = start; qp->reps = reps; qp->pat = *pat; qp->has_addr = pat->addr != NULL;
  if (pat->addr) memcpy(qp->addr, pat->addr, (size_t)(pat->n > SA1_PATTERN_MAX ? SA1_PATTERN_MAX : pat->n) * sizeof(uint32_t));
  if (sa1->q_count > sa1->q_max) sa1->q_max = sa1->q_count;
  if (sa1->qp_count > sa1->qp_max) sa1->qp_max = sa1->qp_count;
}
void sa1_note_cpu_cycle(Sa1 *sa1, uint64_t start, uint32_t length, uint32_t address, Sa1CpuCycleKind kind) {
  if (!sa1 || !sa1->q || sa1->q_draining) { sa1_note_cpu_cycle_now(sa1, start, length, address, kind); return; }
  if (sa1->q_count >= sa1->q_cap) sa1_q_full(sa1, "entry");
  Sa1QItem *it = &sa1->q[(sa1->q_head + sa1->q_count++) % sa1->q_cap];
  it->start = start; it->length = length; it->address = address; it->kind = (uint8_t)kind;
  if (sa1->q_count > sa1->q_max) sa1->q_max = sa1->q_count;
}

/* One compiled instruction's cycles as one entry: the same log as noting each cycle with sa1_note_cpu_cycle(BUS), stored once. The
 * entry is appended where the log ends (start order, cpu_log.h). Where the log ends in a predicted fetch that is the instruction's
 * own first cycle, that cycle is the predicted entry confirmed and the entry holds the cycles after it; a different prediction is
 * cut as for a plain cycle. */
/* The tail of a pattern note: the entry (`reps` back-to-back iterations of `pat`, or one plain BUS cycle for one iteration of one
 * cycle) appended where the log ends. */
static void pattern_put(Sa1 *sa1, uint64_t start, const Sa1Pattern *pat, uint32_t reps) {
  uint32_t n = sa1->cpu_ring_count;   /* the log goes back only through cpu_log_restart */
  const uint32_t j = n;   /* appended in start order: the entry goes at the end */
  if (sa1->deferred && n > sa1->cpu_ring_first && start < RING(n - 1)->end) { s_cu_why = 2; sa1_catch_up(sa1); }
  if (n - sa1->cpu_ring_first >= SA1_CPU_RING) {
    if (gapstat_on()) gapstat_final(sa1);
    ring_on_add(sa1, RING(sa1->cpu_ring_first), -1);
    sa1->cpu_ring_first++;
  }
  if (j == sa1->cpu_ring_first || start > RING(j - 1)->end) {
    const bool first = j == sa1->cpu_ring_first;
    gapstat(sa1, first ? 2 : 3, start, first ? 0 : start - RING(j - 1)->end, first, SA1_CPU_CYCLE_BUS);
    if (first || (sa1->idle_count && sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS].end == start))
      note_gap(sa1, start);
  }
  if (pat->n == 1 && reps == 1) ring_put(sa1, j, start, pat->len[0], pat->last_addr, SA1_CPU_CYCLE_BUS, 0, NULL, 0);
  else ring_put(sa1, j, start, pat->len[pat->n - 1], pat->last_addr, SA1_CPU_CYCLE_PATTERN, 0, pat, reps);
}

/* `reps` back-to-back iterations of the pattern as ONE entry (the repeat entry of skipped laps of a wait loop: cart_note_cpu_pattern_rep).
 * The same log as `reps` calls of sa1_note_cpu_pattern one iteration after the other. A predicted fetch that is the first cycle of the
 * first iteration is confirmed, so the first iteration is the pattern's cycles after it, and the rest is one entry of the whole
 * pattern. */
static void sa1_note_cpu_pattern_rep_now(Sa1 *sa1, uint64_t start, const Sa1Pattern *pat, uint32_t reps) {
  if (g_why_on) { g_why_pub[7][0]++; g_why_pub[7][1] += pat ? (uint64_t)pat->n * reps : 0; }
  if (!sa1 || !pat || !pat->n || pat->n > SA1_PATTERN_MAX || !pat->own || !reps) return;
  if (sa1->deferred && sa1->cpu_ring_count - sa1->cpu_ring_first >= SA1_CPU_RING - 4 &&
      RING(sa1->cpu_ring_first)->end + 2 * SA1_CPU_RING_REACH >= (sa1->step.partial ? sa1->step.start : sa1->master_clock)) {
    s_cu_why = 3; sa1_catch_up(sa1);
  }
  idle_close(sa1, start);   /* the S-CPU runs again */
  const Sa1Pattern *full = pat;
  Sa1Pattern rest;
  bool skip = false;
  if (sa1->has_predicted) {
    sa1->has_predicted = false;
    const uint32_t count = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
    for (uint32_t i = count; i > first; --i) {
      Sa1CpuCycle *p = RING(i - 1);
      if (p->predicted) {
        if (start < p->end) {
          if (start == p->start && pat->len[0] == p->length && (pat->first_addr & 0xffffffu) == p->address) {
            p->predicted = false;   /* the prediction was right: its cycle is the entry's first */
            skip = true;
          } else {
            s_pred_cut++;
            ring_remove(sa1, i - 1);
          }
        }
        break;
      }
    }
  }
  if (skip) {
    const uint64_t first_end = start + pat->len[0];
    if (pat->n > 1) {
      rest.n = (uint8_t)(pat->n - 1);
      rest.own = (uint16_t)(pat->own - pat->len[0]);
      memcpy(rest.len, pat->len + 1, rest.n);
      memcpy(rest.mem, pat->mem + 1, rest.n);
      rest.first_addr = 0;
      rest.last_addr = pat->last_addr;
      rest.addr = NULL;
      pattern_put(sa1, first_end, &rest, 1);
    }
    if (reps > 1) pattern_put(sa1, start + pat->own, full, reps - 1);
    return;
  }
  pattern_put(sa1, start, full, reps);
}

static void sa1_note_cpu_cycle_now(Sa1 *sa1, uint64_t start, uint32_t length, uint32_t address,
                                   Sa1CpuCycleKind kind) {
  if (!sa1) return;
  if (g_why_on) { g_why_pub[kind & 7][0]++; g_why_pub[kind & 7][1]++; }
  /* The oldest cycles go when the ring is full: the SA-1 is caught up first if it may still look at the one that does
   * (it looks back no more than the reach, and a rewound instruction from its start). */
  if (sa1->deferred && sa1->cpu_ring_count - sa1->cpu_ring_first >= SA1_CPU_RING - 4 &&
      RING(sa1->cpu_ring_first)->end + 2 * SA1_CPU_RING_REACH >= (sa1->step.partial ? sa1->step.start : sa1->master_clock)) {
    s_cu_why = 3; sa1_catch_up(sa1);
  }
  if (kind == SA1_CPU_CYCLE_IDLE) { idle_open(sa1, start, length); return; }
  if (kind == SA1_CPU_CYCLE_IDLE_END) { idle_close(sa1, start); return; }
  if (kind == SA1_CPU_CYCLE_BUS || kind == SA1_CPU_CYCLE_NEXT) idle_close(sa1, start);   /* the S-CPU runs again */
  /* A halt is a note for the producers (the cycles behind it are published after its stretches): no entry, nothing moves. */
  if (kind == SA1_CPU_CYCLE_HALT) return;
  if (!length) return;
  bool predicted = false;
  if (kind == SA1_CPU_CYCLE_NEXT) {
    kind = SA1_CPU_CYCLE_BUS;
    predicted = true;
    sa1->has_predicted = true;
  } else if (sa1->has_predicted && kind != SA1_CPU_CYCLE_DMA) {
    /* The instruction's own first cycle (or what comes before it) is where the S-CPU's next was
     * taken to be. */
    sa1->has_predicted = false;
    const uint32_t count = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
    /* The prediction is followed by the entries of a DMA that began after it (set-up, runs, refreshes, tail: a long one has
     * many), so it is looked for through the whole log. */
    for (uint32_t i = count; i > first; --i) {
      const Sa1CpuCycle *p = RING(i - 1);
      if (p->predicted) {
        if (start < p->end) {
          Sa1CpuCycle *q = RING(i - 1);
          if (kind == SA1_CPU_CYCLE_BUS && start == q->start && length == q->length && (address & 0xffffffu) == q->address) {
            q->predicted = false;   /* the prediction was right: the cycle is the entry (deferred calls saw it as it is) */
            return;
          }
          /* The prediction is cut by this cycle (an interrupt entry, a different fetch): its effective end is this start. */
          s_pred_cut++;
          ring_remove(sa1, i - 1);
        } else if (kind == SA1_CPU_CYCLE_REFRESH) {
          sa1->has_predicted = true;   /* a refresh inside a DMA that follows it: the next fetch is still the prediction's */
        }
        break;
      }
    }
  }
  uint32_t n = sa1->cpu_ring_count;   /* the log only goes back through cpu_log_restart (a state load, a reset) */
  const uint32_t oldest = n - sa1->cpu_ring_first >= SA1_CPU_RING ? sa1->cpu_ring_first + 1 : sa1->cpu_ring_first;
  const uint32_t j = n;   /* the log is appended to in start order (cpu_log.h): the cycle goes at the end */
  /* One refresh point is one refresh. A general DMA logs the ones its slots cross; the instruction that follows it logs the one
   * its own first cycle passes: when both are the same point (its stall is charged once), the first one logged stays. */
  if (kind == SA1_CPU_CYCLE_REFRESH) {
    for (uint32_t k = j > oldest ? j - 1 : j; k <= j && k < n; k++) {
      const Sa1CpuCycle *r = RING(k);
      if (r->kind == SA1_CPU_CYCLE_REFRESH && r->start < start + length && start < r->end) return;
    }
  }
  /* Only a cycle that starts where the log ends leaves what the deferred calls looked at as it was. */
  if (sa1->deferred && (j < n || (n > sa1->cpu_ring_first && start < RING(n - 1)->end))) { s_cu_why = 2; sa1_catch_up(sa1); }
  /* A DMA's run of slots on one memory is one entry (a transfer outlasts the ring). */
  if (kind == SA1_CPU_CYCLE_DMA && j > oldest) {
    Sa1CpuCycle *last = RING(j - 1);
    if (last->kind == SA1_CPU_CYCLE_DMA && last->end >= start && last->memory == cpu_memory(address) &&
        (last->end - start) % 8 == 0) {   /* the slots go on in the run's phase, or lie over the last ones */
      if (start + length > last->end) {
        last->length += (uint32_t)(start + length - last->end);
        last->end = start + length;
      }
      if (j < n && RING(j)->start > last->end) gapstat(sa1, 1, start, RING(j)->start - last->end, false, 0);
      if (j < n) ring_fix(sa1, j);
      if (log_check_on() && j < n && last->end > RING(j)->start) { s_log_overlap[2][RING(j)->kind]++; s_log_overlap_clocks[2][RING(j)->kind] += last->end - RING(j)->start; }
      return;
    }
  }
  if (n - sa1->cpu_ring_first >= SA1_CPU_RING) {   /* the oldest cycle's slot is taken */
    if (gapstat_on()) gapstat_final(sa1);
    ring_on_add(sa1, RING(sa1->cpu_ring_first), -1);
    sa1->cpu_ring_first++;
  }
  if (j == sa1->cpu_ring_first || start > RING(j - 1)->end) {
    const bool first = j == sa1->cpu_ring_first;
    gapstat(sa1, first ? 2 : 3, start, first ? 0 : start - RING(j - 1)->end, first, kind);
    /* Only the holes the stretches cannot close: the log's start (boot, state load) and the end of a wait. */
    if (first || (sa1->idle_count && sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS].end == start))
      note_gap(sa1, start);
  }
  if (j < n && RING(j)->start > start + length) gapstat(sa1, 4, start, RING(j)->start - start - length, false, 0);
  ring_put(sa1, j, start, length, address, (uint8_t)kind, predicted, NULL, 0);
}

/* Whether S-CPU cycle `c` holds `memory` at some clock in [t0, t1). The S-CPU has I-RAM while
 * SYSCLK is high, the last 4 clocks of its cycle (hardware: an 8-clock DMA cycle on I-RAM
 * leaves the SA-1 two of its four cycles, a 6-clock S-CPU cycle one of three). ROM and BW-RAM
 * go to the SA-1 for the first 4 clocks of each S-CPU cycle, time for one ROM word or BW-RAM
 * access, and to the S-CPU for the rest (logic-analyzer captures of ROM sharing; MiSTer SA1.vhd
 * WINDOW), whenever the S-CPU's address is on them, a read or not. DRAM refresh runs SYSCLK as
 * five 8-clock cycles, in which the SA-1 reads ROM only in the first half (captures of the
 * speed test); I-RAM is free then. */
/* A pattern lock: the first cycle of its unrolled cycles, in time order, that holds `memory` somewhere in [t0, t1), by the
 * rule of a BUS entry; the answer is that cycle's end. Starts at the cycle t0 falls in (iteration from the clock, cycle from
 * the lengths of one iteration): nothing is expanded and the work is the few cycles the window covers. */
static uint64_t pat_busy_end(const Sa1CpuCycle *c, int memory, uint64_t t0, uint64_t t1) {
  if (!(c->pmask >> memory & 1)) return 0;
  const uint64_t lo = t0 > c->start ? t0 : c->start;
  if (lo >= c->end) return 0;
  const uint64_t d = lo - c->start;
  uint64_t it = d / c->pL;
  uint32_t within = (uint32_t)(d - it * c->pL), i = 0, cum = 0;
  while (i + 1 < c->pn && cum + c->pl[i] <= within) cum += c->pl[i++];
  uint64_t cs = c->start + it * c->pL + cum;
  for (;;) {
    for (; i < c->pn; i++) {
      const uint64_t ce = cs + c->pl[i];
      if (cs >= t1) return 0;
      if (c->pm[i] == memory) {
        const uint64_t from = c->pl[i] <= 4 ? cs : memory == SA1_MEM_IRAM ? ce - 4 : cs + 4;
        if (from < t1 && t0 < ce) return ce;
      }
      cs = ce;
    }
    if (++it >= c->pk) return 0;
    i = 0;
  }
}
static uint64_t cycle_busy_end(const Sa1CpuCycle *c, int memory, uint64_t t0, uint64_t t1) {
  if (c->kind == SA1_CPU_CYCLE_PATTERN) return pat_busy_end(c, memory, t0, t1);
  if (c->memory != memory) return 0;
  const uint64_t end = c->end;
  if (c->kind == SA1_CPU_CYCLE_BUS) {
    const uint64_t from = c->length <= 4 ? c->start : memory == SA1_MEM_IRAM ? end - 4 : c->start + 4;
    return from < t1 && t0 < end ? end : 0;
  }
  if (c->kind == SA1_CPU_CYCLE_REFRESH && memory == SA1_MEM_IRAM) return 0;
  uint64_t slot = c->start;
  if (t0 > slot) slot += (t0 - slot) / 8 * 8;
  for (; slot < end && slot < t1; slot += 8) {
    const uint64_t from = slot + 4, to = slot + 8 < end ? slot + 8 : end;
    if (from < t1 && t0 < to) return to;
  }
  return 0;
}
static inline bool cycle_holds(const Sa1CpuCycle *c, int memory, uint64_t t0, uint64_t t1) {
  return cycle_busy_end(c, memory, t0, t1) != 0;
}

/* The answer where no logged cycle overlaps [t0, t1): from the latest BUS cycle seen (or NULL). */
static bool cpu_holds_unlogged(const Sa1 *sa1, int memory, uint64_t t0, uint64_t t1,
                               const Sa1CpuCycle *latest) {
  /* In a wait the S-CPU's idle cycles are known exactly: `length` clocks from the wait's start. */
  for (uint32_t i = sa1->idle_count, n = 0; i > 0 && n < SA1_IDLE_SPANS; --i, ++n) {
    const Sa1IdleSpan *s = &sa1->idle[(i - 1) % SA1_IDLE_SPANS];
    if (t0 < s->start) continue;
    if (t0 >= s->end) break;
    if (s->memory != memory) return false;
    for (uint64_t c = s->start + (t0 - s->start) / s->length * s->length; c < t1 && c < s->end; c += s->length) {
      const Sa1CpuCycle cycle = {.start = c, .end = c + s->length, .length = s->length,
                                 .memory = s->memory, .kind = SA1_CPU_CYCLE_BUS};
      if (cycle_holds(&cycle, memory, t0, t1)) return true;
    }
    return false;
  }
  if (latest && t0 >= latest->end) {
    if (latest->memory != memory) return false;
    const uint64_t length = latest->length, end = latest->end;
    const uint64_t first = end + (t0 - end) / length * length;
    for (uint64_t c = first; c < t1; c += length)
      if (c + length - 4 < t1 && t0 < c + length) return true;
    return false;
  }
  if (cpu_memory(sa1->cpu_bus_address) != memory) return false;
  for (uint64_t t = t0; t < t1; t += 2)
    if ((t & 7u) >= 4u) return true;
  return false;
}


/* Whether the S-CPU holds `memory` at some clock in [t0, t1). Past the latest logged cycle,
 * the S-CPU is taken to go on with cycles like it; where nothing is logged (unlogged code, a
 * wait) its latest address stands, as 8-clock cycles. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((unused))
#endif
static bool cpu_holds_scan(const Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) {
  const uint32_t n = sa1->cpu_ring_count;
  const uint32_t oldest = sa1->cpu_ring_first;
  bool logged = false;
  const Sa1CpuCycle *latest = NULL;
  for (uint32_t i = n; i > oldest; --i) {
    const Sa1CpuCycle *c = &sa1->cpu_ring[(i - 1) % SA1_CPU_RING];
    const uint64_t end = c->end;
    if (ring_buslike(c) && (!latest || end > latest->end))
      latest = c;
    if (end + SA1_CPU_RING_REACH < t0) break;
    if (c->start >= t1 || end <= t0) continue;
    logged = true;
    if (cycle_holds(c, memory, t0, t1)) return true;
  }
  if (logged) return false;
  return cpu_holds_unlogged(sa1, memory, t0, t1, latest);
}

/* Built with -DSA1_LOG_DIFF, every lookup is checked against the plain scan of the log and the
 * mismatches are counted (printed at exit): the scan is the definition the cursor must equal. */
#ifdef SA1_LOG_DIFF
static bool cpu_holds_fast(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1);
static uint64_t s_dcalls, s_dmis, s_dbeyond;
static void dmis_report(void) { fprintf(stderr, "SA1DIFF calls=%llu mismatches=%llu beyond_committed=%llu\n", (unsigned long long)s_dcalls, (unsigned long long)s_dmis, (unsigned long long)s_dbeyond); }
static bool cpu_holds(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) {
  static int on;
  if (!on) { on = 1; atexit(dmis_report); }
  const bool r = cpu_holds_fast(sa1, memory, t0, t1);
  s_dcalls++;
  if (sa1->cpu_ring_count && t0 >= sa1->cpu_ring[(sa1->cpu_ring_count - 1) % SA1_CPU_RING].end) s_dbeyond++;   /* asks past the committed log */
  if (r != cpu_holds_scan(sa1, memory, t0, t1) && s_dmis++ < 4) {
    fprintf(stderr, "DMIS mem%d %llu-%llu fast=%d n=%u\n", memory, (unsigned long long)t0, (unsigned long long)t1, r, sa1->cpu_ring_count);
    for (uint32_t i = sa1->cpu_ring_count > 12 ? sa1->cpu_ring_count - 12 : 0; i < sa1->cpu_ring_count; i++) { const Sa1CpuCycle *c = &sa1->cpu_ring[i % SA1_CPU_RING]; fprintf(stderr, "  %u %llu-%llu k%d m%d\n", i, (unsigned long long)c->start, (unsigned long long)c->end, c->kind, c->memory); }
  }
  return r;
}
#else
#define cpu_holds_fast cpu_holds
#endif
/* ---- The bus ownership timeline (design: designs/bus-ownership.md) ---------------------------------------------------
 * The S-CPU's log (cpu_ring, with the WAI spans and, past the log, the latest cycle's pattern) is the ownership timeline of
 * ROM, BW-RAM and I-RAM: time-ordered stretches in which the S-CPU, DRAM refresh or a DMA holds a memory. The interface a
 * competing device uses is two queries per memory id (SA1_MEM_*), both on the same log:
 *   cpu_busy_until(memory, t0, t1): 0 when `memory` is free for the whole window [t0, t1); otherwise a clock e > t0 such that
 *     every window of the same length starting in [t0, e) is held too (the end of the busy stretch the window runs into; where
 *     the answer comes from the unlogged tail's pattern, one clock past t0: the pattern is not a stretch);
 *   own_next_free(memory, at, length, ...): the first clock on the grid at + j * step whose window of `length` is free,
 *     found by jumping from busy stretch to busy stretch (free_cycle_from / free_pair).
 * Values never travel here: what a write changes goes through the log's replay and the read ledger. */
static uint64_t cpu_busy_until_impl(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) {
  sa1->loop_mem |= (uint8_t)(1u << memory);
  /* No logged cycle is on `memory`, so none holds it, and what stands past the log (the latest
   * BUS cycle's memory, or the address on the bus) is not it either. */
  if (!sa1->cpu_ring_on[memory] && sa1->cpu_bus_memory != memory && !(sa1->idle_memories >> memory & 1)) return 0;
  /* The log is in time order (sa1_note_cpu_cycle), so the cycles that end after t0 and start
   * before t1 are a run, found from where the last lookup ended: the SA-1 asks for clocks that
   * move on, a rewind takes it back by a few cycles. */
  const uint32_t n = sa1->cpu_ring_count;
  const uint32_t oldest = sa1->cpu_ring_first;
  if (n > oldest && RING(n - 1)->end + SA1_CPU_RING_SKEW > t0) {
    uint32_t q = sa1->cpu_ring_hint_q[memory];   /* this memory's cursor: its queries move on, whatever the others ask */
    if (q < oldest || q > n) q = oldest;
    while (q < n && RING(q)->end + SA1_CPU_RING_SKEW <= t0) q++;
    while (q > oldest && RING(q - 1)->end + SA1_CPU_RING_SKEW > t0) q--;
    sa1->cpu_ring_hint_q[memory] = q;
    bool logged = false;
    for (; q < n; q++) {
      const Sa1CpuCycle *c = RING(q);
      if (c->start >= t1) break;
      if (c->end <= t0) continue;
      const uint64_t e = cycle_busy_end(c, memory, t0, t1);
      if (e) return e;
      logged = true;
    }
    if (logged) return 0;
  }
  /* Nothing logged overlaps: the latest BUS cycle the scan sees, the last one unless a cycle that
   * ended more than the reach before t0 follows it. */
  const Sa1CpuCycle *latest = NULL;
  if (sa1->cpu_ring_last_bus >= (int64_t)oldest) {
    const uint32_t next = (uint32_t)sa1->cpu_ring_last_bus + 1;
    if (next >= n || RING(next)->end + SA1_CPU_RING_REACH >= t0) latest = RING((uint32_t)sa1->cpu_ring_last_bus);
  }
  return cpu_holds_unlogged(sa1, memory, t0, t1, latest) ? t0 + 1 : 0;
}
/* ---- Grants ----
 * Per memory, how far the S-CPU's published log holds it at no clock: a query that found `memory` free for [t0, t1) takes from the
 * log's per-memory counts how far that goes (loop_quiet_until: to the next entry on the memory, a hole, a predicted fetch, at most
 * the end of the published log, the frontier) and keeps [t0, until). A later query inside it answers 0 with one compare, no lookup.
 * Entries are appended in start order (cpu_log.h), at or after the latest entry's start, and a predicted fetch is where the grant
 * stops, so what is appended later starts at or after `until` and a grant is never invalidated; a state load or reset clears them
 * (the only resets). Values never come through here: the S-CPU's writes reach the SA-1 through the log's replay and the read
 * ledger, which no grant touches. */
static uint64_t s_gr_access, s_gr_hit, s_gr_query;
void sa1_grant_stats(uint64_t out[3]) { out[0] = s_gr_access; out[1] = s_gr_hit; out[2] = s_gr_query; }
/* Wait-loop sleeps (designs/sa1-loop-sleep.md): jumps of whole iterations made in one step, the iterations in them, ownership queries
 * made while the history was a verified loop (loop.cert), and S-CPU accesses whose catch-up was deferred for a verified loop. */
static uint64_t s_ls_sleeps, s_ls_iters, s_ls_queries, s_ls_deferred;
void sa1_loop_sleep_stats(uint64_t out[4]) { out[0] = s_ls_sleeps; out[1] = s_ls_iters; out[2] = s_ls_queries; out[3] = s_ls_deferred; }
static uint64_t loop_quiet_until(const Sa1 *sa1, uint64_t w0, unsigned mem, uint64_t cap);
static int s_grant_want;   /* a compiled slow path is asking: the query it makes also makes the grant (the interpreter's queries make none) */
static int s_grants_on = -1;   /* SNESRECOMP_SA1_GRANTS=1 turns grants on: measured, they cost more instructions than the lookups they save, so off by default */
static void grant_make(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) {
  if (s_grants_on < 0) { const char *e = getenv("SNESRECOMP_SA1_GRANTS"); s_grants_on = e && e[0] == '1'; }
  if (!s_grants_on) { g_gm_out = 4; return; }
  g_qz_why = 0;
  uint64_t until = loop_quiet_until(sa1, t0, 1u << memory, UINT64_MAX);
  g_gm_out = 1;
  if (until <= t1) {
    /* In an open S-CPU wait on another memory the answer is "free" at every clock from the wait's start (cpu_holds_unlogged) past
     * the log's end, until the wait ends (idle_close lowers the grant) or an entry on this memory is appended (grant_clamp). */
    g_gm_out = until ? 2 : 3;
    if (!sa1->idle_count || sa1->has_predicted) return;
    const Sa1IdleSpan *sp = &sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS];
    if (!sp->open || sp->memory == memory || t0 < sp->start) return;
    if (sa1->cpu_ring_count > sa1->cpu_ring_first && RING(sa1->cpu_ring_count - 1)->end > t0) return;
    until = UINT64_MAX;
    g_gm_out = 5;
    if (g_why_on) { s_qu_why = 1; s_qu_kind = 0; s_qu_mem = 0; }
  }
  /* A grant that overlaps or touches the one held is joined with it (both are free stretches, so is their union): a window that
   * starts before this query's (the ROM controller's re-read after a branch) is still covered. */
  uint64_t from = t0;
  if (sa1->grant_until[memory] && sa1->grant_from[memory] <= until && sa1->grant_until[memory] >= t0) {
    if (sa1->grant_from[memory] < from) from = sa1->grant_from[memory];
    if (sa1->grant_until[memory] > until) until = sa1->grant_until[memory];
  }
  sa1->grant_from[memory] = from;
  sa1->grant_until[memory] = until;
  if (g_why_on) { sa1->grant_why[memory] = s_qu_why; sa1->grant_kind[memory] = s_qu_kind; sa1->grant_mem[memory] = s_qu_mem; }
}
/* Built with -DSA1_ANSWER_HASH: FNV-1a over every answer of the ownership timeline's question (memory, window, answer), printed at
 * exit as "SA1ANSWERHASH hash=... count=...". The SA-1 asks what its own run needs, which depends on the answers, so two runs
 * with equal hashes were answered equally at every t asked (grants on or off, pattern locks on or off). */
#ifdef SA1_ANSWER_HASH
static uint64_t s_ans_hash = 1469598103934665603ULL, s_ans_count, s_gr_mismatch;
static void ans_report(void) {
  fprintf(stderr, "SA1ANSWERHASH hash=%016llx count=%llu grant_mismatch=%llu late_clamps=%llu\n", (unsigned long long)s_ans_hash, (unsigned long long)s_ans_count,
          (unsigned long long)s_gr_mismatch, (unsigned long long)s_late_clamps);
}
static void ans_note(int memory, uint64_t t0, uint64_t t1, uint64_t r) {
  static int once;
  if (!once) { once = 1; atexit(ans_report); }
  const uint64_t v[4] = {(uint64_t)memory, t0, t1, r};
  for (int i = 0; i < 4; i++) for (int b = 0; b < 8; b++) { s_ans_hash ^= (v[i] >> (8 * b)) & 0xffu; s_ans_hash *= 1099511628211ULL; }
  s_ans_count++;
}
#endif
/* The published log's entries as single cycles, newest first: what a pattern entry stands for, expanded in the reader's own scratch
 * (the log is never expanded in place). */
static unsigned ent_expand(const Sa1CpuCycle *e, uint32_t iteration, Sa1CpuCycle out[SA1_PATTERN_MAX]) {
  if (e->kind != SA1_CPU_CYCLE_PATTERN) { out[0] = *e; return 1; }
  uint64_t t = e->start + (uint64_t)iteration * e->pL;   /* an entry with a repeat count stands for pk iterations back to back */
  for (unsigned i = 0; i < e->pn; i++) {
    memset(&out[i], 0, sizeof out[i]);
    out[i].start = t; out[i].length = e->pl[i]; out[i].end = t + e->pl[i]; out[i].memory = e->pm[i]; out[i].kind = SA1_CPU_CYCLE_BUS;
    out[i].address = i + 1 == e->pn ? e->address : 0;
    t += e->pl[i];
  }
  return e->pn;
}
/* SNESRECOMP_SA1_QUERY_CHECK=1 (debug): every ownership query is answered twice, by the fast path (grants, cursors, pattern arithmetic)
 * and by expanding the same published log into single cycles from the newest entry back, with nothing cached. They must agree on
 * whether the window is free; on the first difference both answers and the entries around the window are printed and the run
 * aborts. A difference is a consumer bug; none, with a result that differs from the reference, means the published log differs. */
static bool cpu_holds_expanded(const Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) {
  bool logged = false;
  const Sa1CpuCycle *latest = NULL;
  Sa1CpuCycle lat;
  for (uint32_t i = sa1->cpu_ring_count; i > sa1->cpu_ring_first; --i) {
    const Sa1CpuCycle *ent = RING(i - 1);
    for (uint32_t it = ent->kind == SA1_CPU_CYCLE_PATTERN ? ent->pk : 1u; it > 0; --it) {
      Sa1CpuCycle cy[SA1_PATTERN_MAX];
      for (unsigned q = ent_expand(ent, it - 1u, cy); q > 0; --q) {
        const Sa1CpuCycle *c = &cy[q - 1];
        if (c->kind == SA1_CPU_CYCLE_BUS && (!latest || c->end > latest->end)) { lat = *c; latest = &lat; }
        if (c->end + SA1_CPU_RING_REACH < t0) goto done;
        if (c->start >= t1 || c->end <= t0) continue;
        logged = true;
        if (cycle_holds(c, memory, t0, t1)) return true;
      }
    }
  }
done:
  if (logged) return false;
  return cpu_holds_unlogged(sa1, memory, t0, t1, latest);
}
static int s_qc_on = -1;   /* -1: not read yet; the hot path tests it inline */
static void query_check_run(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1, uint64_t fast) {
  if (s_qc_on < 0) s_qc_on = getenv("SNESRECOMP_SA1_QUERY_CHECK") != NULL;
  if (!s_qc_on) return;
  const bool ref = cpu_holds_expanded(sa1, memory, t0, t1);
  if (ref == (fast != 0)) return;
  fprintf(stderr, "SA1 QUERY_CHECK mismatch: mem %d window %llu-%llu fast=%llu expanded=%d count=%u first=%u\n", memory, (unsigned long long)t0,
          (unsigned long long)t1, (unsigned long long)fast, (int)ref, sa1->cpu_ring_count, sa1->cpu_ring_first);
  for (uint32_t i = sa1->cpu_ring_first; i < sa1->cpu_ring_count; i++) {
    const Sa1CpuCycle *c = RING(i);
    if (c->end + 40 < t0 || c->start > t1 + 40) continue;
    fprintf(stderr, "  [%u] %llu+%u k%d mem%d pred%d pn%u pL%u\n", i, (unsigned long long)c->start, c->length, c->kind, c->memory, c->predicted, c->pn, c->pL);
  }
  fprintf(stderr, "  grant mem%d [%llu,%llu)\n", memory, (unsigned long long)sa1->grant_from[memory], (unsigned long long)sa1->grant_until[memory]);
  abort();
}
#define query_check(sa1, memory, t0, t1, fast) do { if (__builtin_expect(s_qc_on != 0, 0)) query_check_run(sa1, memory, t0, t1, fast); } while (0)
/* A compiled slow path's query may answer "free" several times (one per window it steps through); the grant is made once per memory,
 * from the last of those answers, when the query is done (grant_flush). */
static uint64_t s_gw_t0[4], s_gw_t1[4];
static uint8_t s_gw_has;
static void grant_flush(Sa1 *sa1) {
  while (s_gw_has) {
    const int m = __builtin_ctz(s_gw_has);
    s_gw_has &= (uint8_t)(s_gw_has - 1u);
    grant_make(sa1, m, s_gw_t0[m], s_gw_t1[m]);
  }
}
static uint64_t cpu_busy_until(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) {
  if (t0 >= sa1->grant_from[memory] && t1 <= sa1->grant_until[memory] && sa1->grant_until[memory]) {   /* granted: free for the whole window */
    s_gr_hit++;
    sa1->loop_mem |= (uint8_t)(1u << memory);
#ifdef SA1_ANSWER_HASH
    ans_note(memory, t0, t1, 0);   /* the answer a query would give is hashed too, and checked against it */
    if (cpu_busy_until_impl(sa1, memory, t0, t1) != 0) s_gr_mismatch++;
#endif
    query_check(sa1, memory, t0, t1, 0);
    return 0;
  }
  s_gr_query++;
  if (sa1->loop.cert) s_ls_queries++;
  const uint64_t r = cpu_busy_until_impl(sa1, memory, t0, t1);
#ifdef SA1_ANSWER_HASH
  ans_note(memory, t0, t1, r);
#endif
  query_check(sa1, memory, t0, t1, r);
  if (!r && s_grant_want) { s_gw_t0[memory] = t0; s_gw_t1[memory] = t1; s_gw_has |= (uint8_t)(1u << memory); }   /* the grant is made once, at the query's last free answer */
  return r;
}
static bool cpu_holds_fast(Sa1 *sa1, int memory, uint64_t t0, uint64_t t1) { return cpu_busy_until(sa1, memory, t0, t1) != 0; }


/* The first SA-1 cycle start at or after `at` whose cycle the S-CPU leaves `memory` free. */
static uint64_t free_cycle_from(Sa1 *sa1, int memory, uint64_t at, bool held_first) {
  const uint64_t step = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  for (int n = 0; n < SA1_WAIT_LIMIT;) {
    uint64_t adv = 1;   /* SA-1 cycles to the first start the busy stretch does not cover */
    if (!(n == 0 && held_first)) {
      const uint64_t e = cpu_busy_until(sa1, memory, at, at + step);
      if (!e) break;
      adv = (e - at + step - 1) / step;
    }
    if (adv > (uint64_t)(SA1_WAIT_LIMIT - n)) adv = (uint64_t)(SA1_WAIT_LIMIT - n);
    if (g_sa1_p0) g_p0_waits += adv;
    at += adv * step;
    n += (int)adv;
  }
  return at;
}

static uint64_t free_cycle(Sa1 *sa1, int memory, uint64_t at) { return free_cycle_from(sa1, memory, at, false); }

/* The first SA-1 clock at or after `at` from which the S-CPU leaves `memory` free for two SA-1
 * cycles in a row. */
static uint64_t free_pair(Sa1 *sa1, int memory, uint64_t at) {
  const uint64_t step = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  bool held = false;   /* the S-CPU is known to hold the cycle at `at` */
  for (int n = 0; n < SA1_WAIT_LIMIT; n++) {
    at = free_cycle_from(sa1, memory, at, held);
    if (!cpu_holds(sa1, memory, at + step, at + 2 * step)) break;
    if (g_sa1_p0) g_p0_waits++;
    at += step;
    held = true;
  }
  return at;
}

SA1_COLD static uint64_t dma_cpu_wait(Sa1 *sa1, int memory, uint64_t at, uint64_t clocks);

/* The first clock at or after `at` from which a normal DMA leaves `memory` to the CPU for an
 * access of `clocks` (dma_cpu_wait); at once without `dma` (no transfer to mind: sa1_access) or
 * when none runs and the latest one ended by `at`. */
static SA1_INLINE uint64_t dma_cpu_free(Sa1 *sa1, bool dma, int memory, uint64_t at,
                                        uint64_t clocks) {
  if (!dma || (!sa1->dma.active && at >= sa1->dma.end)) return at;
  return dma_cpu_wait(sa1, memory, at, clocks);
}

/* Whether a DMA from ROM started between a ROM word's read (from `read`) and its use at `at`:
 * the transfer reads through the ROM controller, which loses the words it held for the CPU. */
static SA1_INLINE bool dma_took_rom(const Sa1 *sa1, bool dma, uint64_t read, uint64_t at) {
  const uint8_t kind = sa1->dma.kind;
  return dma && read < sa1->dma.start && sa1->dma.start <= at &&
         (kind == SA1_DMA_ROM_IRAM || kind == SA1_DMA_ROM_BWRAM);
}

/* The end of a ROM word read that starts no earlier than `at`: two SA-1 cycles in a row. */
static SA1_INLINE uint64_t rom_read_end(Sa1 *sa1, bool dma, uint64_t at) {
  const uint64_t clocks = 2 * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  return free_pair(sa1, SA1_MEM_ROM, dma_cpu_free(sa1, dma, SA1_MEM_ROM, at, clocks)) + clocks;
}

static uint32_t rom_next_word(uint32_t word) {
  return (word & 0xff0000u) | ((word + 2u) & 0xfffeu);
}

/* SA-1 cycles a program fetch of the ROM byte at `address` takes from `at` (accurate model):
 * one when its word has been read by then, else until its read ends. The even byte of a word
 * comes with its read; the odd byte is kept for a later fetch. A word not held is read now
 * (after a taken branch: from the branch's last cycle); the next word's read starts as soon
 * as the program starts on a word. Hardware (logic-analyzer captures, MiSTer issue 350):
 * a jump to an even address costs one cycle and to an odd one two, a taken branch nothing to
 * an even address and one to an odd one (bsnes charges one cycle for every jump, and for a
 * branch to an odd address). */
static SA1_INLINE uint32_t fetch_cycles(Sa1 *sa1, bool dma, uint32_t address, uint64_t at) {
  const uint64_t step = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  Sa1RomPrefetch *rom = &sa1->fetch;
  const uint32_t word = address & 0xfffffeu;
  if (!(address & 1u) || !rom->current.valid || rom->current.word != word ||
      dma_took_rom(sa1, dma, rom->current.start, at)) {
    uint64_t from = rom->branch && rom->branch_read < at ? rom->branch_read : at;
    if (rom->next.valid && rom->next.word == word) from = rom->next.start;
    if (dma_took_rom(sa1, dma, from, at)) from = at;
    rom->current = (Sa1RomWord){word, from, rom_read_end(sa1, dma, from), true};
    const uint64_t start = rom->current.ready > at ? rom->current.ready : at;
    rom->next = (Sa1RomWord){rom_next_word(word), start, 0, true};
  }
  rom->branch = false;
  const uint64_t done = rom->current.ready > at + step ? rom->current.ready : at + step;
  return (uint32_t)((done - at) / step);
}

/* SA-1 cycles a bus access at `address` takes, waits for the S-CPU included, for an access
 * that begins at the SA-1 clock `at`. Accurate model (hardware; MiSTer SA1.vhd for the
 * arbitration): an I-RAM access takes one SA-1 cycle the S-CPU leaves I-RAM free, a BW-RAM
 * access two such cycles in a row, a ROM data access one, a program fetch from ROM goes
 * through the ROM controller (fetch_cycles). `fetch` marks a program fetch. A normal DMA keeps
 * some memories from the CPU until its end (dma_cpu_free; `dma`: a transfer may be running). */
static SA1_INLINE uint32_t access_cycles_with(Sa1 *sa1, bool dma, uint32_t address, uint64_t at,
                                              bool fetch) {
  const uint64_t step = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  if (sa1_timing() != SA1_TIMING_ACCURATE) {
    if (sa1_bwram_address(address)) return 2;
    return 1;
  }
  if (sa1_rom_address(address) || sa1_bwram_address(address) || sa1_iram_address(address)) s_gr_access++;
  if (sa1_rom_address(address)) {
    if (fetch) return fetch_cycles(sa1, dma, address, at);
    const uint64_t from = dma_cpu_free(sa1, dma, SA1_MEM_ROM, at, step);
    return (uint32_t)((free_cycle(sa1, SA1_MEM_ROM, from) - at) / step) + 1;
  }
  if (sa1_bwram_address(address)) {
    const uint64_t from = dma_cpu_free(sa1, dma, SA1_MEM_BWRAM, at, 2 * step);
    return (uint32_t)((free_pair(sa1, SA1_MEM_BWRAM, from) - at) / step) + 2;
  }
  if (sa1_iram_address(address)) {
    const uint64_t from = dma_cpu_free(sa1, dma, SA1_MEM_IRAM, at, step);
    return (uint32_t)((free_cycle(sa1, SA1_MEM_IRAM, from) - at) / step) + 1;
  }
  return 1;
}

static uint32_t access_cycles_at(Sa1 *sa1, uint32_t address, uint64_t at, bool fetch) {
  return access_cycles_with(sa1, false, address, at, fetch);
}

/* Whether a read at `address` is a program fetch of the instruction being run: one of the
 * bytes from its start to the program counter (interp816 advances it past an opcode or operand
 * byte before reading it, past both bytes of an immediate operand before either). */
static bool program_fetch(const Sa1 *sa1, uint32_t address) {
  const Interp816 *cpu = sa1->cpu, *start = &sa1->step.snapshot;
  if ((address >> 16) != cpu->k || start->k != cpu->k) return false;
  return (uint16_t)((uint16_t)address - start->pc) < (uint16_t)(cpu->pc - start->pc);
}

static uint32_t access_cycles(Sa1 *sa1, uint32_t address, uint64_t at) {
  return access_cycles_at(sa1, address, at, false);
}

static int sa1_event(Sa1 *sa1, uint32_t cycles, bool access);
SA1_COLD static int sa1_access_dma(Sa1 *sa1, uint32_t address, bool fetch, bool access);
SA1_COLD static void dma_advance(Sa1 *sa1, uint64_t limit);
static void dma_claim(Sa1 *sa1, uint32_t address);

/* sa1_access beside a normal DMA (accurate model). The transfer's bytes up to the access are made
 * first: the access sees them, and they had the memories before it; the access, once made, is
 * one the transfer's later bytes avoid. */
SA1_COLD static int sa1_access_dma(Sa1 *sa1, uint32_t address, bool fetch, bool access) {
  if (sa1->dma.active) dma_advance(sa1, sa1->ev_clock);
  const Sa1RomPrefetch before = sa1->fetch;
  const uint32_t cycles = access_cycles_with(sa1, true, address, sa1->ev_clock, fetch);
  int made;
  if (sa1->ev_blocked) {
    /* Waits on the transfer past the clock the SA-1 is brought up to: stopped like an access
     * that would end there (even one that does not stop for it, as the interrupt entry's). */
    sa1->ev_blocked = false;
    sa1->ev_stopped = true;
    made = 2;
  } else {
    made = sa1_event(sa1, cycles, access);
    if (made == 0) sa1->tpl_k[sa1->ev_index - 1] = 3;   /* timed beside a DMA: not replayable */
  }
  if (made == 2) sa1->fetch = before;
  else if (sa1->dma.active) dma_claim(sa1, address);
  return made;
}

/* A bus access of the instruction being run, as sa1_event. Its cycles are worked out, and the
 * ROM controller moved on, only when it is made: not when a rerun of the instruction replays
 * it, nor when it has to wait. */
static int sa1_access(Sa1 *sa1, uint32_t address, bool fetch, bool access) {
  if (sa1->ev_stopped) return 2;
  if (g_sa1_p0 & 1u) p0_note_access(address);
  if (sa1->ev_index < sa1->step.count) return sa1_event(sa1, 0, access);
  if (!sa1->ev_resumed) {
    sa1->fetch = sa1->step.fetch_resume;
    sa1->ev_resumed = true;
  }
  if (sa1->dma.kind) return sa1_access_dma(sa1, address, fetch, access);
  const Sa1RomPrefetch before = sa1->fetch;
  const int made = sa1_event(sa1, access_cycles_at(sa1, address, sa1->ev_clock, fetch), access);
  if (made == 2) sa1->fetch = before;
  else if (made == 0) { sa1->tpl_k[sa1->ev_index - 1] = fetch ? 2 : 1; sa1->tpl_a[sa1->ev_index - 1] = address & 0xffffffu; }
  return made;
}

/* One bus or internal cycle of the instruction being run (timed models).
 * Returns 0 to make the access now, 1 when it was made by an earlier run of
 * this instruction (replay), 2 when it has to wait: it would end at or after
 * the clock the SA-1 is being brought up to, so the S-CPU acts first. Only
 * bus accesses wait; internal cycles are time alone. */
static int sa1_event(Sa1 *sa1, uint32_t cycles, bool access) {
  if (sa1->ev_stopped) return 2;
  uint32_t i = sa1->ev_index++;
  sa1->ev_events++;
  if (i < sa1->step.count) {
    sa1->ev_last_start = sa1->ev_clock;
    sa1->ev_clock = sa1->step.start + sa1->step.end[i];
    return 1;
  }
  sa1->ev_last_start = sa1->ev_clock;
  uint64_t end = sa1->ev_clock + (uint64_t)cycles * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  if ((access && end >= sa1->ev_target) || i >= SA1_EVENT_LOG) {
    sa1->ev_stopped = true;
    return 2;
  }
  sa1->ev_clock = end;
  sa1->step.value[i] = 0;   /* only a read has a value: not what an earlier instruction left here (a save holds the array) */
  sa1->tpl_k[i] = 0;
  sa1->tpl_a[i] = cycles * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  sa1->step.end[i] = (uint16_t)(end - sa1->step.start);
  sa1->step.count = (uint8_t)(i + 1);
  return 0;
}

static void sa1_idle(void *opaque) {
  Sa1 *sa1 = (Sa1 *)opaque;
  if (sa1_timing() != SA1_TIMING_HYBRID) sa1_event(sa1, 1, false);
}

static bool cpu_bus_owns_rom(const Sa1 *sa1) {
  uint32_t address = sa1->cpu_bus_address;
  return (address & 0x408000u) == 0x008000u ||
         (address & 0xc00000u) == 0xc00000u;
}

static uint32_t mirror_offset(uint32_t address, uint32_t size) {
  if (!size) return 0;
  if ((size & (size - 1)) == 0) return address & (size - 1);
  return address % size;
}

static uint8_t bwram_read_raw(Sa1 *sa1, uint32_t address) {
  if (!sa1->bwram || !sa1->bwram_size) return sa1->open_bus;
  return sa1->bwram[mirror_offset(address, sa1->bwram_size)];
}

static int s_rp_bwk __attribute__((unused)) = RK_SCPU_STORE;
static void bwram_write_raw(Sa1 *sa1, uint32_t address, uint8_t data, int rct_path) {
  if (!sa1->bwram || !sa1->bwram_size) return;
  rct_write(RCT_BWRAM, sa1->bwram, mirror_offset(address, sa1->bwram_size), 1, data, rct_path);
  sa1->bwram[mirror_offset(address, sa1->bwram_size)] = data;
  if (g_rp_on) { rp_sa1_mem(sa1->iram, SA1_IRAM_SIZE, sa1->bwram, sa1->bwram_size); rp_write(RP_BWRAM, mirror_offset(address, sa1->bwram_size), data, s_rp_bwk); }
}

static bool bwram_write_allowed(const Sa1 *sa1, uint32_t address) {
  if (sa1->bwram_open) return true;
  if (sa1->io.snes_bwram_write_enable || sa1->io.sa1_bwram_write_enable)
    return true;
  uint32_t protected_size = 0x100u << sa1->io.bwram_protect;
  return (address & 0x3ffffu) >= protected_size;
}

static uint8_t bwram_read_bitmap(Sa1 *sa1, uint32_t address) {
  if (!sa1->io.bitmap_2bpp) {
    uint8_t value = bwram_read_raw(sa1, address >> 1);
    return (uint8_t)((value >> ((address & 1u) * 4u)) & 0x0f);
  }
  uint8_t value = bwram_read_raw(sa1, address >> 2);
  return (uint8_t)((value >> ((address & 3u) * 2u)) & 0x03);
}

static void bwram_write_bitmap(Sa1 *sa1, uint32_t address, uint8_t data) {
  uint32_t physical;
  unsigned shift;
  uint8_t mask;
  if (!sa1->io.bitmap_2bpp) {
    physical = address >> 1;
    shift = (address & 1u) * 4u;
    mask = 0x0f;
  } else {
    physical = address >> 2;
    shift = (address & 3u) * 2u;
    mask = 0x03;
  }
  if (!bwram_write_allowed(sa1, physical)) return;
  uint8_t value = bwram_read_raw(sa1, physical);
  value = (uint8_t)((value & ~(mask << shift)) | ((data & mask) << shift));
  bwram_write_raw(sa1, physical, value, RCT_P_SA1_STORE);
}

/* Convert a CPU-visible ROM address into the logical 0-4 MiB Super MMC
 * address before applying the four one-megabyte bank selectors. */
static bool rom_logical_offset(uint8_t bank, uint16_t address,
                               uint32_t *offset, bool *low_window) {
  uint8_t canonical = bank & 0x7f;
  if (address >= 0x8000 && canonical < 0x40) {
    uint32_t high_half = (bank & 0x80) ? 0x200000u : 0;
    *offset = high_half | ((uint32_t)canonical << 15)
            | (address & 0x7fffu);
    *low_window = true;
    return true;
  }
  if (bank >= 0xc0) {
    *offset = ((uint32_t)(bank - 0xc0) << 16) | address;
    *low_window = false;
    return true;
  }
  return false;
}

static uint32_t rom_mmc_offset(const Sa1 *sa1, uint32_t logical,
                               bool low_window) {
  unsigned segment = (logical >> 20) & 3u;
  if (low_window && !sa1->io.bank_mode[segment])
    return mirror_offset(logical, sa1->rom_size);
  uint32_t selected = (uint32_t)(sa1->io.bank_select[segment] & 7u) << 20;
  return mirror_offset(selected | (logical & 0x0fffffu), sa1->rom_size);
}

static bool cpu_vector_override(const Sa1 *sa1, uint8_t bank,
                                uint16_t address, uint8_t *value) {
  if ((sa1->vec_bank0_only ? bank != 0 : (bank & 0x7f) != 0) || address < 0xffe0 || address >= 0xfff0)
    return false;
  if (sa1->io.cpu_nmi_vector_switch &&
      (address == 0xffea || address == 0xffeb)) {
    *value = (uint8_t)(sa1->io.snes_nmi_vector >>
                       ((address & 1u) * 8u));
    return true;
  }
  if (sa1->io.cpu_irq_vector_switch &&
      (address == 0xffee || address == 0xffef)) {
    *value = (uint8_t)(sa1->io.snes_irq_vector >>
                       ((address & 1u) * 8u));
    return true;
  }
  return false;
}

static uint8_t rom_cpu_read(Sa1 *sa1, uint8_t bank, uint16_t address,
                            uint8_t open_bus) {
  uint8_t vector;
  if (cpu_vector_override(sa1, bank, address, &vector)) return vector;
  uint32_t logical;
  bool low_window;
  if (!sa1->rom || !sa1->rom_size ||
      !rom_logical_offset(bank, address, &logical, &low_window))
    return open_bus;
  return sa1->rom[rom_mmc_offset(sa1, logical, low_window)];
}

static uint8_t *rom_cpu_ptr(Sa1 *sa1, uint8_t bank, uint16_t address) {
  uint8_t ignored;
  if (cpu_vector_override(sa1, bank, address, &ignored)) return NULL;
  uint32_t logical;
  bool low_window;
  if (!sa1->rom || !sa1->rom_size ||
      !rom_logical_offset(bank, address, &logical, &low_window))
    return NULL;
  return &sa1->rom[rom_mmc_offset(sa1, logical, low_window)];
}

static uint8_t iram_read(Sa1 *sa1, uint32_t address) {
  return sa1->iram[address & (SA1_IRAM_SIZE - 1)];
}

static void iram_write(Sa1 *sa1, uint32_t address, uint8_t data,
                       bool from_sa1) {
  unsigned page = (address >> 8) & 7u;
  uint8_t mask = from_sa1 ? sa1->io.sa1_iram_write_mask
                          : sa1->io.snes_iram_write_mask;
  if (sa1->iram_open || (mask & (1u << page)))   /* iram_open: the execution model's sa1_iram_protect = 0 (bsnes v115 sa1/iram.cpp:15-37: SIWP / CIWP stored, never read) */
    { rct_write(RCT_IRAM, sa1->iram, address & (SA1_IRAM_SIZE - 1), 1, data, from_sa1 ? RCT_P_SA1_STORE : RCT_P_SCPU_SA1MEM);
      sa1->iram[address & (SA1_IRAM_SIZE - 1)] = data; if (g_rp_on) rp_write(RP_IRAM, address & (SA1_IRAM_SIZE - 1), data, from_sa1 ? RK_SA1_STORE : RK_SCPU_STORE); }
}

static uint8_t variable_read(Sa1 *sa1, uint32_t address) {
  uint8_t bank = (uint8_t)(address >> 16);
  uint16_t lo = (uint16_t)address;
  uint32_t logical;
  bool low_window;
  if (rom_logical_offset(bank, lo, &logical, &low_window))
    return sa1->rom[rom_mmc_offset(sa1, logical, low_window)];
  if (((bank & 0x7f) < 0x40) && lo >= 0x6000 && lo < 0x8000) {
    uint32_t offset = (uint32_t)sa1->io.snes_bwram_page * 0x2000u
                    + (lo & 0x1fffu);
    return bwram_read_raw(sa1, offset);
  }
  if (bank >= 0x40 && bank < 0x50)
    return bwram_read_raw(sa1, ((uint32_t)(bank - 0x40) << 16) | lo);
  if (((bank & 0x7f) < 0x40) &&
      (lo < 0x0800 || (lo >= 0x3000 && lo < 0x3800)))
    return iram_read(sa1, lo);
  return 0xff;
}

static uint8_t variable_port(Sa1 *sa1, bool high) {
  uint32_t bits = (uint32_t)variable_read(sa1, sa1->io.variable_address)
                | ((uint32_t)variable_read(sa1,
                    (sa1->io.variable_address + 1) & 0xffffffu) << 8)
                | ((uint32_t)variable_read(sa1,
                    (sa1->io.variable_address + 2) & 0xffffffu) << 16);
  bits >>= sa1->io.variable_bit;
  uint8_t result = (uint8_t)(bits >> (high ? 8 : 0));
  if (high && sa1->io.variable_auto_increment) {
    unsigned advance = sa1->io.variable_bit + sa1->io.variable_length;
    sa1->io.variable_address =
        (sa1->io.variable_address + (advance >> 3)) & 0xffffffu;
    sa1->io.variable_bit = (uint8_t)(advance & 7u);
  }
  return result;
}

static uint64_t sa1_now(const Sa1 *sa1);
static void watch_note(Sa1 *sa1, unsigned space, uint32_t lo, uint32_t n, uint8_t data, bool cpu_store);
/* The S-CPU's IRQ line from the SA-1 changed (a flag raised by the SA-1, a flag cleared or an enable written by the S-CPU): the SA-1
 * announces the new level at its own clock on its link (announce.h ANN_IRQ). The line itself stays derived (sa1_cpu_irq_pending), which
 * avoids stealing the SNES timer IRQ latch from the base console model. */
static void update_snes_irq(Sa1 *sa1) {
  if (!sa1->link) return;
  const uint32_t line = (sa1->io.cpu_irq_enable && sa1->io.cpu_irq_flag) || (sa1->io.chdma_irq_enable && sa1->io.chdma_irq_flag);
  const uint32_t c0 = sa1->link->count;
  announce_publish_level(sa1->link, ANN_DEV_SA1, ANN_IRQ, line, sa1_now(sa1));
  if (__builtin_expect(sa1->run_until, 0) && line && sa1->link->count > c0 && (sa1->run_until & SA1_UNTIL_RAISE)) sa1->run_stopped = true;
}

static uint8_t io_read_cpu(Sa1 *sa1, uint16_t address, uint8_t open_bus) {
  if (address == 0x2300) {
    return (uint8_t)((sa1->io.cmeg & 0x0f)
        | (sa1->io.cpu_nmi_vector_switch ? 0x10 : 0)
        | (sa1->io.chdma_irq_flag ? 0x20 : 0)
        | (sa1->io.cpu_irq_vector_switch ? 0x40 : 0)
        | (sa1->io.cpu_irq_flag ? 0x80 : 0));
  }
  return open_bus;
}

static uint8_t io_read_sa1(Sa1 *sa1, uint16_t address) {
  switch (address) {
    case 0x2301:
      return (uint8_t)((sa1->io.smeg & 0x0f)
          | (sa1->io.sa1_nmi_flag ? 0x10 : 0)
          | (sa1->io.dma_irq_flag ? 0x20 : 0)
          | (sa1->io.timer_irq_flag ? 0x40 : 0)
          | (sa1->io.sa1_irq_flag ? 0x80 : 0));
    case 0x2302:
      sa1->writes++;
      {   /* the counters at the read's cycle (bsnes sa1/io.cpp:44-49, memory.cpp read(): the cycle's step(), then readIOSA1): the timer is advanced
           * per instruction, so a read inside one adds the clocks the instruction has run to the end of this access */
        const uint64_t ahead = !sa1->hcr_at_read || sa1_timing() == SA1_TIMING_HYBRID ? 0
                             : sa1->ev_running ? sa1->ev_clock - sa1->step.start
                             : sa1->timer_base_set && sa1->master_clock > sa1->timer_base ? sa1->master_clock - sa1->timer_base : 0;
        const uint64_t hp = sa1->io.timer_linear ? 2048 : 1364, vp = sa1->io.timer_linear ? 512 : 262, total = sa1->h_counter + ahead;
        sa1->io.latched_h_count = (uint16_t)((total % hp) >> 2);
        sa1->io.latched_v_count = (uint16_t)((sa1->v_counter + total / hp) % vp);
      }
      return (uint8_t)sa1->io.latched_h_count;
    case 0x2303: return (uint8_t)(sa1->io.latched_h_count >> 8);
    case 0x2304: return (uint8_t)sa1->io.latched_v_count;
    case 0x2305: return (uint8_t)(sa1->io.latched_v_count >> 8);
    case 0x2306: return (uint8_t)(sa1->io.arithmetic_result >> 0);
    case 0x2307: return (uint8_t)(sa1->io.arithmetic_result >> 8);
    case 0x2308: return (uint8_t)(sa1->io.arithmetic_result >> 16);
    case 0x2309: return (uint8_t)(sa1->io.arithmetic_result >> 24);
    case 0x230a: return (uint8_t)(sa1->io.arithmetic_result >> 32);
    case 0x230b: return sa1->io.arithmetic_overflow ? 0x80 : 0;
    case 0x230c: sa1->writes++; return variable_port(sa1, false);
    case 0x230d: sa1->writes++; return variable_port(sa1, true);
    default: return 0xff;
  }
}

#ifndef SNESRECOMP_SA1_TIMER_NATIVE
#define SNESRECOMP_SA1_TIMER_NATIVE 0
#endif

#if !SNESRECOMP_SA1_TIMER_NATIVE || defined(SNESRECOMP_SA1_TIMER_TEST)
static void timer_advance_reference(Sa1 *sa1, uint32_t clocks) {
  while (clocks--) {
    if (!sa1->io.timer_linear) {
      if (++sa1->h_counter >= 1364) {
        sa1->h_counter = 0;
        if (++sa1->v_counter >= 262) sa1->v_counter = 0;
      }
    } else {
      if (++sa1->h_counter >= 2048) {
        sa1->h_counter = 0;
        sa1->v_counter = (uint16_t)((sa1->v_counter + 1) & 0x01ff);
      }
    }
    bool match = false;
    if (sa1->io.timer_h_enable && sa1->io.timer_v_enable)
      match = sa1->h_counter == ((uint32_t)sa1->io.h_count_target << 2)
           && sa1->v_counter == sa1->io.v_count_target;
    else if (sa1->io.timer_h_enable)
      match = sa1->h_counter == ((uint32_t)sa1->io.h_count_target << 2);
    else if (sa1->io.timer_v_enable)
      match = sa1->h_counter == 0
           && sa1->v_counter == sa1->io.v_count_target;
    if (match) sa1->io.timer_irq_flag = true;
  }
}
#endif

#if SNESRECOMP_SA1_TIMER_NATIVE || defined(SNESRECOMP_SA1_TIMER_TEST)
/* No timer observer runs between ticks: IRQ is sticky, and the CPU checks it
 * only after the instruction's entire charge. Locate the first match and
 * compute the final counters instead of visiting every master clock. */
static inline void timer_advance_span(Sa1 *sa1, uint32_t clocks,
                                     uint32_t h_period, uint32_t v_period) {
  if (!clocks) return;
  uint32_t h = sa1->h_counter;
  uint16_t v = sa1->v_counter;
  const uint32_t target_h = sa1->io.timer_h_enable
      ? (uint32_t)sa1->io.h_count_target << 2 : 0;

  /* A mode write does not reset counters. The next scalar increment can
   * discard an H counter outside the new period (not reduce it modulo that
   * period). Keep even uint32 wrap and uint16 V wrap identical to the floor. */
  if (h >= h_period) {
    if (++h >= h_period) {
      h = 0;
      v = (uint16_t)(v + 1u);
      if (sa1->io.timer_linear) v &= 0x01ffu;
      else if (v >= v_period) v = 0;
    }
    if ((sa1->io.timer_h_enable || sa1->io.timer_v_enable) &&
        h == target_h &&
        (!sa1->io.timer_v_enable || v == sa1->io.v_count_target))
      sa1->io.timer_irq_flag = true;
    if (!--clocks) {
      sa1->h_counter = h;
      sa1->v_counter = v;
      return;
    }
  }

  const uint64_t total = (uint64_t)h + clocks;
  /* Most instruction charges stay within one row. In that case neither
   * division nor V normalization is necessary; H-only/both comparators can
   * match once in the open-left, closed-right interval. A V-only comparator
   * needs H=0, which is reached only by the wrap path below. */
  if (total < h_period) {
    sa1->h_counter = (uint32_t)total;
    sa1->v_counter = v;
    if (!sa1->io.timer_irq_flag && sa1->io.timer_h_enable &&
        (!sa1->io.timer_v_enable || v == sa1->io.v_count_target) &&
        target_h > h && target_h <= total)
      sa1->io.timer_irq_flag = true;
    return;
  }
  const uint32_t rows = (uint32_t)(total / h_period);
  const uint32_t next_v = sa1->io.timer_linear
      ? (uint16_t)(v + 1u) & 0x01ffu
      : ((uint16_t)(v + 1u) >= v_period ? 0 : (uint16_t)(v + 1u));

  if (!sa1->io.timer_irq_flag &&
      (sa1->io.timer_h_enable || sa1->io.timer_v_enable) &&
      target_h < h_period) {
    if (!sa1->io.timer_v_enable) {
      uint32_t distance = target_h > h ? target_h - h
                                     : h_period - h + target_h;
      if (distance <= clocks) sa1->io.timer_irq_flag = true;
    } else {
      /* V can remain outside the new period until the first H wrap. Such a
       * value may legitimately match an H comparator within this first row. */
      if (v == sa1->io.v_count_target && target_h > h &&
          target_h - h <= clocks)
        sa1->io.timer_irq_flag = true;
      if (rows && sa1->io.v_count_target < v_period) {
        uint32_t row_distance = (sa1->io.v_count_target + v_period - next_v)
                              % v_period;
        uint64_t distance = (uint64_t)(h_period - h)
                          + (uint64_t)row_distance * h_period + target_h;
        if (distance <= clocks) sa1->io.timer_irq_flag = true;
      }
    }
  }
  sa1->h_counter = (uint32_t)(total % h_period);
  if (rows) sa1->v_counter = (uint16_t)((next_v + rows - 1u) % v_period);
  else sa1->v_counter = v;
}

static void timer_advance_native(Sa1 *sa1, uint32_t clocks) {
  if (sa1->io.timer_linear) timer_advance_span(sa1, clocks, 2048, 512);
  else timer_advance_span(sa1, clocks, 1364, 262);
}
#endif

static void timer_advance(Sa1 *sa1, uint32_t clocks) {
#if SNESRECOMP_SA1_TIMER_NATIVE
  timer_advance_native(sa1, clocks);
#else
  timer_advance_reference(sa1, clocks);
#endif
}

static void dma_finish(Sa1 *sa1) {
  sa1->io.dma_irq_flag = true;
}

static uint8_t dma_source_read(Sa1 *sa1, uint32_t address) {
  if (sa1->io.dma_source == 0) {
    uint8_t bank = (uint8_t)(address >> 16);
    return rom_cpu_read(sa1, bank, (uint16_t)address, sa1->open_bus);
  }
  if (sa1->io.dma_source == 1) return bwram_read_raw(sa1, address);
  if (sa1->io.dma_source == 2) return iram_read(sa1, address);
  return sa1->open_bus;
}

/* Normal DMA as a bus master beside the SA-1 CPU (accurate model). Hardware (the speed test's
 * SA-1 DMA results; MiSTer SA1.vhd and its issue 350 for the bus): ROM to I-RAM moves a byte per
 * SA-1 cycle, reading the ROM a 16-bit word per two cycles ahead of use; every transfer with
 * BW-RAM a byte per BW-RAM access (two cycles), using I-RAM in one of them. The S-CPU always has
 * the memories first (cpu_holds). The SA-1 CPU gets no ROM while ROM is the source; with the
 * priority bit (DPRIO) it waits for the end on BW-RAM, and on I-RAM when the transfer writes it
 * every cycle; without it, its access goes first and the transfer slips past (dma_claim). The CPU
 * shares I-RAM with a BW-RAM transfer: it has the cycle the transfer does not use (hardware: the
 * CPU's loop on I-RAM runs at full speed through an I-RAM/BW-RAM DMA, DPRIO or not, and the DMA
 * no slower than ROM to BW-RAM). */
static int dma_kind_of(const Sa1Io *io) {
  if (io->dma_source == 0) return io->dma_dest_bwram ? SA1_DMA_ROM_BWRAM : SA1_DMA_ROM_IRAM;
  if (io->dma_source == 1 && !io->dma_dest_bwram) return SA1_DMA_BWRAM_IRAM;
  if (io->dma_source == 2 && io->dma_dest_bwram) return SA1_DMA_IRAM_BWRAM;
  return SA1_DMA_NONE;
}

static bool dma_uses(int kind, int memory) {
  switch (memory) {
  case SA1_MEM_ROM: return kind == SA1_DMA_ROM_IRAM || kind == SA1_DMA_ROM_BWRAM;
  case SA1_MEM_BWRAM: return kind != SA1_DMA_NONE && kind != SA1_DMA_ROM_IRAM;
  case SA1_MEM_IRAM: return kind != SA1_DMA_NONE && kind != SA1_DMA_ROM_BWRAM;
  default: return false;
  }
}

/* Whether the transfer keeps `memory` from the SA-1 CPU until its end. */
static bool dma_holds_for_cpu(const Sa1 *sa1, int memory) {
  const int kind = sa1->dma.kind;
  if (memory == SA1_MEM_ROM) return dma_uses(kind, memory);
  if (!sa1->io.dma_priority) return false;
  if (memory == SA1_MEM_BWRAM) return dma_uses(kind, memory);
  return memory == SA1_MEM_IRAM && kind == SA1_DMA_ROM_IRAM;
}

static bool dma_claimed(const Sa1Dma *d, int memory, uint64_t t0, uint64_t t1) {
  const uint32_t n = d->claim_count < SA1_DMA_CLAIMS ? d->claim_count : SA1_DMA_CLAIMS;
  for (uint32_t i = 0; i < n; i++) {
    const Sa1Claim *c = &d->claims[i];
    if (c->memory == memory && c->start < t1 && t0 < c->end) return true;
  }
  return false;
}

/* The CPU access just made at `address` (it ended at ev_clock), for the transfer to avoid. */
static void dma_claim(Sa1 *sa1, uint32_t address) {
  Sa1Dma *d = &sa1->dma;
  int memory;
  uint64_t clocks;
  if (sa1_iram_address(address)) memory = SA1_MEM_IRAM, clocks = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  else if (sa1_bwram_address(address)) memory = SA1_MEM_BWRAM, clocks = 2 * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  else return;
  if (!dma_uses(d->kind, memory) || sa1->ev_clock <= d->clock) return;
  Sa1Claim *c = &d->claims[d->claim_count++ % SA1_DMA_CLAIMS];
  c->start = sa1->ev_clock - clocks;
  c->end = sa1->ev_clock;
  c->memory = (uint8_t)memory;
}

/* Whether the transfer may not use I-RAM for the SA-1 cycle at `t` / BW-RAM for the two. */
static bool dma_iram_busy(Sa1 *sa1, uint64_t t) {
  const uint64_t t1 = t + SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  return cpu_holds(sa1, SA1_MEM_IRAM, t, t1) || dma_claimed(&sa1->dma, SA1_MEM_IRAM, t, t1);
}
static bool dma_bwram_busy(Sa1 *sa1, uint64_t t) {
  const uint64_t t1 = t + 2 * SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  return cpu_holds(sa1, SA1_MEM_BWRAM, t, t1) || dma_claimed(&sa1->dma, SA1_MEM_BWRAM, t, t1);
}

/* The slot of the transfer's next byte, as things stand. */
typedef struct Sa1DmaSlot {
  uint64_t start, end;
  uint64_t rom_ready;         /* ROM source: the end of its word's read */
  uint32_t word;
  bool new_word;              /* the word is read for this byte */
} Sa1DmaSlot;

static Sa1DmaSlot dma_slot(Sa1 *sa1) {
  const Sa1Dma *d = &sa1->dma;
  const uint64_t step = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  Sa1DmaSlot s = {0};
  uint64_t t = d->clock;
  if (dma_uses(d->kind, SA1_MEM_ROM)) {
    s.word = sa1->io.dma_source_address & 0xfffffeu;
    if (d->rom_valid && d->rom_word == s.word) {
      s.rom_ready = d->rom_ready;
    } else {
      s.new_word = true;
      s.rom_ready = free_pair(sa1, SA1_MEM_ROM, d->rom_next) + 2 * step;
    }
    if (t < s.rom_ready) t = s.rom_ready;
  }
  for (int n = 0; n < 4 * SA1_WAIT_LIMIT; n++, t += step) {
    if (d->kind == SA1_DMA_ROM_IRAM) {
      if (!dma_iram_busy(sa1, t)) break;
      continue;
    }
    if (dma_bwram_busy(sa1, t)) continue;
    if (d->kind == SA1_DMA_ROM_BWRAM || !dma_iram_busy(sa1, t) || !dma_iram_busy(sa1, t + step))
      break;
  }
  s.start = t;
  s.end = t + (d->kind == SA1_DMA_ROM_IRAM ? step : 2 * step);
  return s;
}

/* Move the next byte in its slot `s`. */
static void dma_byte(Sa1 *sa1, const Sa1DmaSlot *s) {
  Sa1Dma *d = &sa1->dma;
  const uint32_t source = sa1->io.dma_source_address;
  uint8_t data;
  if (dma_uses(d->kind, SA1_MEM_ROM))
    data = rom_cpu_read(sa1, (uint8_t)(source >> 16), (uint16_t)source, sa1->open_bus);
  else if (d->kind == SA1_DMA_BWRAM_IRAM) data = bwram_read_raw(sa1, source);
  else data = iram_read(sa1, source);
  if (dma_uses(d->kind, SA1_MEM_BWRAM)) {
    if (bwram_write_allowed(sa1, sa1->io.dma_dest_address)) { s_rp_bwk = RK_SA1_DMA; bwram_write_raw(sa1, sa1->io.dma_dest_address, data, RCT_P_SA1_DMA); s_rp_bwk = RK_SCPU_STORE; }
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_BWRAM, mirror_offset(sa1->io.dma_dest_address, sa1->bwram_size), 1, data, false);
  } else {
    { rct_write(RCT_IRAM, sa1->iram, sa1->io.dma_dest_address & 0x07ff, 1, data, RCT_P_SA1_DMA); sa1->iram[sa1->io.dma_dest_address & 0x07ff] = data; if (g_rp_on) rp_write(RP_IRAM, sa1->io.dma_dest_address & 0x07ff, data, RK_SA1_DMA); }   /* DMA is not subject to CIWP. */
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_IRAM, sa1->io.dma_dest_address & 0x07ffu, 1, data, false);
  }
  if (s->new_word) {
    d->rom_word = s->word;
    d->rom_valid = true;
    d->rom_ready = s->rom_ready;
    d->rom_next = s->start;
  }
  sa1->io.dma_source_address = (sa1->io.dma_source_address + 1u) & 0xffffffu;
  sa1->io.dma_dest_address = (sa1->io.dma_dest_address + 1u) & 0xffffffu;
  d->left--;
  sa1->io.dma_count = (uint16_t)d->left;
  d->clock = s->end;
  if (!d->left) {
    d->active = false;
    d->end = s->end;
    dma_finish(sa1);
  }
}

/* Make the transfer's bytes whose slots end by `limit`. Every CPU access before then has been
 * made (a byte's slot avoids them), so later calls do not change these bytes. */
SA1_COLD static void dma_advance(Sa1 *sa1, uint64_t limit) {
  Sa1Dma *d = &sa1->dma;
  while (d->active && d->clock + SA1_MASTER_CLOCKS_PER_CPU_CYCLE <= limit) {
    const Sa1DmaSlot s = dma_slot(sa1);
    if (s.end > limit) break;
    dma_byte(sa1, &s);
  }
}

/* dma_cpu_free with a transfer running or ended after `at`. When the transfer holds `memory` past
 * the clock the SA-1 is being brought up to, the access is not made yet (ev_blocked): the CPU
 * waits, so the transfer's bytes up to there are made now. */
SA1_COLD static uint64_t dma_cpu_wait(Sa1 *sa1, int memory, uint64_t at, uint64_t clocks) {
  Sa1Dma *d = &sa1->dma;
  if (d->kind == SA1_DMA_NONE || at + clocks <= d->start || !dma_holds_for_cpu(sa1, memory))
    return at;
  if (d->active) {
    dma_advance(sa1, sa1->ev_target);
    if (d->active) {
      sa1->ev_blocked = true;
      return at;
    }
  }
  return at < d->end ? d->end : at;
}

/* The clock a register write happens at: the end of the SA-1's write cycle, or the S-CPU's. */
static uint64_t sa1_now(const Sa1 *sa1) {
  return sa1->ev_running ? sa1->ev_clock : sa1->sync_clock;
}

/* Forget a transfer the CPU is past (an instruction of its ended at or after the transfer's end):
 * it no longer changes any access, and the words a ROM source took from the controller are
 * dropped now. The accesses then take the fast way (sa1_access). */
SA1_COLD static void dma_retire(Sa1 *sa1) {
  Sa1Dma *d = &sa1->dma;
  Sa1RomPrefetch *rom = &sa1->fetch;
  if (dma_uses(d->kind, SA1_MEM_ROM)) {
    if (rom->current.start < d->start) rom->current.valid = false;
    if (rom->next.start < d->start) rom->next.valid = false;
  }
  d->kind = SA1_DMA_NONE;
}

static void dma_start(Sa1 *sa1) {
  Sa1Dma *d = &sa1->dma;
  const uint64_t now = sa1_now(sa1);
  dma_advance(sa1, now);
  memset(d, 0, sizeof(*d));
  d->kind = (uint8_t)dma_kind_of(&sa1->io);
  d->active = true;
  d->left = sa1->io.dma_count ? sa1->io.dma_count : 0x10000u;
  d->start = d->clock = d->rom_next = now;
}

static void dma_normal(Sa1 *sa1) {
  uint32_t count = sa1->io.dma_count ? sa1->io.dma_count : 0x10000u;
  /* ares' cycle-level core charges these clocks inside dmaNormal(). They are
   * in addition to the instruction that completed the DMA register write. */
  uint32_t cycles_per_byte =
      sa1->io.dma_source == 0 && !sa1->io.dma_dest_bwram ? 1u : 2u;
  while (count--) {
    uint8_t data = dma_source_read(sa1, sa1->io.dma_source_address++);
    if (sa1->io.dma_dest_bwram) {
      if (bwram_write_allowed(sa1, sa1->io.dma_dest_address)) { s_rp_bwk = RK_SA1_DMA; bwram_write_raw(sa1, sa1->io.dma_dest_address, data, RCT_P_SA1_DMA); s_rp_bwk = RK_SCPU_STORE; }
      if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_BWRAM, mirror_offset(sa1->io.dma_dest_address, sa1->bwram_size), 1, data, false);
    } else {
      /* DMA is not subject to CIWP. */
      { rct_write(RCT_IRAM, sa1->iram, sa1->io.dma_dest_address & 0x07ff, 1, data, RCT_P_SA1_DMA); sa1->iram[sa1->io.dma_dest_address & 0x07ff] = data; if (g_rp_on) rp_write(RP_IRAM, sa1->io.dma_dest_address & 0x07ff, data, RK_SA1_DMA); }
      if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_IRAM, sa1->io.dma_dest_address & 0x07ffu, 1, data, false);
    }
    sa1->io.dma_source_address &= 0xffffffu;
    sa1->io.dma_dest_address =
        (sa1->io.dma_dest_address + 1u) & 0xffffffu;
    sa1->extra_cycles += cycles_per_byte;
  }
  sa1->io.dma_count = 0;
  dma_finish(sa1);
}

/* A normal DMA's start: as a bus master of its own in the accurate model (the other kinds,
 * I-RAM to I-RAM and BW-RAM to BW-RAM, and the other models move everything at once). */
static void dma_begin(Sa1 *sa1) {
  if (sa1_timing() == SA1_TIMING_ACCURATE && dma_kind_of(&sa1->io) != SA1_DMA_NONE) dma_start(sa1);
  else dma_normal(sa1);
}

static void dma_cc1_begin(Sa1 *sa1) {
  sa1->bwram_char_dma = true;
  sa1->io.chdma_irq_flag = true;
  update_snes_irq(sa1);
}

static uint8_t dma_cc1_read(Sa1 *sa1, uint32_t address) {
  unsigned char_bytes = 1u << (6u - sa1->io.char_dma_bpp);
  unsigned char_mask = char_bytes - 1u;
  if ((address & char_mask) == 0) {
    unsigned bpp = 2u << (2u - sa1->io.char_dma_bpp);
    unsigned bytes_per_line =
        (8u << sa1->io.char_dma_size) >> sa1->io.char_dma_bpp;
    uint32_t tile = mirror_offset(address - sa1->io.dma_source_address,
                                  sa1->bwram_size) >> (6u - sa1->io.char_dma_bpp);
    uint32_t tile_y = tile >> sa1->io.char_dma_size;
    uint32_t tile_x = tile & ((1u << sa1->io.char_dma_size) - 1u);
    uint32_t source = sa1->io.dma_source_address
                    + tile_y * 8u * bytes_per_line + tile_x * bpp;
    for (unsigned y = 0; y < 8; y++) {
      uint64_t packed = 0;
      for (unsigned byte = 0; byte < bpp; byte++)
        packed |= (uint64_t)bwram_read_raw(sa1, source + byte) << (byte * 8u);
      source += bytes_per_line;
      uint8_t planar[8] = {0};
      for (unsigned x = 0; x < 8; x++) {
        for (unsigned plane = 0; plane < bpp; plane++) {
          planar[plane] |= (uint8_t)((packed & 1u) << (7u - x));
          packed >>= 1;
        }
      }
      for (unsigned byte = 0; byte < bpp; byte++) {
        uint32_t target = sa1->io.dma_dest_address + y * 2u
                        + ((byte & 6u) << 3) + (byte & 1u);
        { rct_write(RCT_IRAM, sa1->iram, target & 0x07ff, 1, planar[byte], RCT_P_SA1_DMA); sa1->iram[target & 0x07ff] = planar[byte]; if (g_rp_on) rp_write(RP_IRAM, target & 0x07ff, planar[byte], RK_SA1_DMA); }
        if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_IRAM, target & 0x07ffu, 1, planar[byte], false);
      }
    }
  }
  return iram_read(sa1, sa1->io.dma_dest_address + (address & char_mask));
}

static void dma_cc2_line(Sa1 *sa1) {
  const uint8_t *source =
      &sa1->io.bitmap_registers[(sa1->char_dma_line & 1u) << 3];
  unsigned bpp = 2u << (2u - sa1->io.char_dma_bpp);
  uint32_t address = sa1->io.dma_dest_address & 0x07ffu;
  address &= ~((1u << (7u - sa1->io.char_dma_bpp)) - 1u);
  address += (sa1->char_dma_line & 8u) * bpp;
  address += (sa1->char_dma_line & 7u) * 2u;
  for (unsigned plane = 0; plane < bpp; plane++) {
    uint8_t output = 0;
    for (unsigned bit = 0; bit < 8; bit++)
      output |= (uint8_t)(((source[bit] >> plane) & 1u) << (7u - bit));
    { rct_write(RCT_IRAM, sa1->iram, (address + ((plane & 6u) << 3) + (plane & 1u)) & 0x07ff, 1, output, RCT_P_SA1_DMA); sa1->iram[(address + ((plane & 6u) << 3) + (plane & 1u)) & 0x07ff] = output; if (g_rp_on) rp_write(RP_IRAM, (address + ((plane & 6u) << 3) + (plane & 1u)) & 0x07ff, output, RK_SA1_DMA); }
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_IRAM, (address + ((plane & 6u) << 3) + (plane & 1u)) & 0x07ffu, 1, output, false);
  }
  sa1->char_dma_line = (uint8_t)((sa1->char_dma_line + 1) & 15);
}

static void io_write_shared(Sa1 *sa1, uint16_t address, uint8_t data) {
  switch (address) {
    case 0x2231:
      sa1->io.char_dma_bpp = data & 3u;
      if (sa1->io.char_dma_bpp > 2) sa1->io.char_dma_bpp = 2;
      sa1->io.char_dma_size = (data >> 2) & 7u;
      if (sa1->io.char_dma_size > 5) sa1->io.char_dma_size = 5;
      sa1->io.char_dma_end = (data & 0x80) != 0;
      if (sa1->io.char_dma_end) sa1->bwram_char_dma = false;
      break;
    case 0x2232:
      sa1->io.dma_source_address =
          (sa1->io.dma_source_address & 0xffff00u) | data;
      break;
    case 0x2233:
      sa1->io.dma_source_address =
          (sa1->io.dma_source_address & 0xff00ffu) | ((uint32_t)data << 8);
      break;
    case 0x2234:
      sa1->io.dma_source_address =
          (sa1->io.dma_source_address & 0x00ffffu) | ((uint32_t)data << 16);
      break;
    case 0x2235:
      sa1->io.dma_dest_address =
          (sa1->io.dma_dest_address & 0xffff00u) | data;
      break;
    case 0x2236:
      sa1->io.dma_dest_address =
          (sa1->io.dma_dest_address & 0xff00ffu) | ((uint32_t)data << 8);
      if (sa1->io.dma_enable) {
        if (!sa1->io.char_conversion_enable &&
            !sa1->io.dma_dest_bwram) dma_begin(sa1);
        else if (sa1->io.char_conversion_enable &&
                 sa1->io.char_conversion_select) dma_cc1_begin(sa1);
      }
      break;
    case 0x2237:
      sa1->io.dma_dest_address =
          (sa1->io.dma_dest_address & 0x00ffffu) | ((uint32_t)data << 16);
      if (sa1->io.dma_enable && !sa1->io.char_conversion_enable &&
          sa1->io.dma_dest_bwram) dma_begin(sa1);
      break;
  }
}

static void io_write_cpu(Sa1 *sa1, uint16_t address, uint8_t data) {
  switch (address) {
    case 0x2200: {
      bool was_reset = sa1->io.sa1_reset;
      bool reset = (data & 0x20) != 0;
      if (was_reset && !reset) {
        if (sa1->reset_keeps) {   /* bsnes sa1/io.cpp:109-113: r.pc.d = crv, nothing else */
          sa1->cpu->pc = sa1->io.reset_vector;
          sa1->cpu->k = 0;
        } else {
          interp816_reset(sa1->cpu);
          sa1->cpu->pc = sa1->io.reset_vector;
          sa1->cpu->k = 0;
          sa1->cpu->db = 0;
          sa1->cpu->stopped = false;
          sa1->cpu->waiting = false;
        }
        sa1->io.sa1_iram_write_mask = 0;
      }
      sa1->io.smeg = data & 0x0f;
      sa1->io.sa1_nmi = (data & 0x10) != 0;
      sa1->io.sa1_reset = reset;
      sa1->io.sa1_ready = (data & 0x40) != 0;
      sa1->io.sa1_irq = (data & 0x80) != 0;
      if (sa1->io.sa1_irq) sa1->io.sa1_irq_flag = true;
      if (sa1->io.sa1_nmi) sa1->io.sa1_nmi_flag = true;
      break;
    }
    case 0x2201:
      sa1->io.chdma_irq_enable = (data & 0x20) != 0;
      sa1->io.cpu_irq_enable = (data & 0x80) != 0;
      update_snes_irq(sa1);
      break;
    case 0x2202:
      if (data & 0x20) sa1->io.chdma_irq_flag = false;
      if (data & 0x80) sa1->io.cpu_irq_flag = false;
      update_snes_irq(sa1);
      break;
    case 0x2203:
      sa1->io.reset_vector = (sa1->io.reset_vector & 0xff00) | data; break;
    case 0x2204:
      sa1->io.reset_vector = (sa1->io.reset_vector & 0x00ff)
                           | ((uint16_t)data << 8); break;
    case 0x2205:
      sa1->io.nmi_vector = (sa1->io.nmi_vector & 0xff00) | data; break;
    case 0x2206:
      sa1->io.nmi_vector = (sa1->io.nmi_vector & 0x00ff)
                         | ((uint16_t)data << 8); break;
    case 0x2207:
      sa1->io.irq_vector = (sa1->io.irq_vector & 0xff00) | data; break;
    case 0x2208:
      sa1->io.irq_vector = (sa1->io.irq_vector & 0x00ff)
                         | ((uint16_t)data << 8); break;
    case 0x2220: case 0x2221: case 0x2222: case 0x2223: {
      unsigned slot = address - 0x2220;
      sa1->io.bank_select[slot] = data & 7u;
      sa1->io.bank_mode[slot] = (data & 0x80) != 0;
      break;
    }
    case 0x2224: sa1->io.snes_bwram_page = data & 0x1f; break;
    case 0x2226: sa1->io.snes_bwram_write_enable = (data & 0x80) != 0; break;
    case 0x2228: sa1->io.bwram_protect = data & 0x0f; break;
    case 0x2229: sa1->io.snes_iram_write_mask = data; break;
    case 0x2231: case 0x2232: case 0x2233: case 0x2234:
    case 0x2235: case 0x2236: case 0x2237:
      io_write_shared(sa1, address, data); break;
  }
}

static int16_t signed_remainder(int16_t dividend, uint16_t divisor) {
  int32_t rem = dividend % (int32_t)divisor;
  if (rem < 0) rem += divisor;
  return (int16_t)rem;
}

static void arithmetic_execute(Sa1 *sa1) {
  if (!sa1->io.arithmetic_accumulate) {
    if (!sa1->io.arithmetic_divide) {
      int32_t product = (int16_t)sa1->io.arithmetic_a
                      * (int16_t)sa1->io.arithmetic_b;
      sa1->io.arithmetic_result = (uint32_t)product;
      sa1->io.arithmetic_b = 0;
    } else {
      uint16_t divisor = sa1->io.arithmetic_b;
      if (!divisor) {
        sa1->io.arithmetic_result = 0;
      } else {
        int16_t dividend = (int16_t)sa1->io.arithmetic_a;
        uint16_t remainder = (uint16_t)signed_remainder(dividend, divisor);
        int16_t quotient = (int16_t)((dividend - (int32_t)remainder) /
                                     (int32_t)divisor);
        sa1->io.arithmetic_result =
            ((uint32_t)remainder << 16) | (uint16_t)quotient;
      }
      sa1->io.arithmetic_a = 0;
      sa1->io.arithmetic_b = 0;
    }
  } else {
    int64_t add = (int16_t)sa1->io.arithmetic_a
                * (int16_t)sa1->io.arithmetic_b;
    uint64_t result = sa1->io.arithmetic_result + add;
    sa1->io.arithmetic_overflow = (result & ~UINT64_C(0xffffffffff)) != 0;
    sa1->io.arithmetic_result = result & UINT64_C(0xffffffffff);
    sa1->io.arithmetic_b = 0;
  }
}

static void io_write_sa1(Sa1 *sa1, uint16_t address, uint8_t data) {
  switch (address) {
    case 0x2209:
      sa1->io.cmeg = data & 0x0f;
      sa1->io.cpu_nmi_vector_switch = (data & 0x10) != 0;
      sa1->io.cpu_irq_vector_switch = (data & 0x40) != 0;
      sa1->io.cpu_irq = (data & 0x80) != 0;
      if (sa1->io.cpu_irq) sa1->io.cpu_irq_flag = true;
      update_snes_irq(sa1);
      break;
    case 0x220a:
      sa1->io.sa1_nmi_enable = (data & 0x10) != 0;
      sa1->io.dma_irq_enable = (data & 0x20) != 0;
      sa1->io.timer_irq_enable = (data & 0x40) != 0;
      sa1->io.sa1_irq_enable = (data & 0x80) != 0;
      break;
    case 0x220b:
      if (data & 0x10) sa1->io.sa1_nmi_flag = false;
      if (data & 0x20) sa1->io.dma_irq_flag = false;
      if (data & 0x40) sa1->io.timer_irq_flag = false;
      if (data & 0x80) sa1->io.sa1_irq_flag = false;
      break;
    case 0x220c:
      sa1->io.snes_nmi_vector = (sa1->io.snes_nmi_vector & 0xff00) | data; break;
    case 0x220d:
      sa1->io.snes_nmi_vector = (sa1->io.snes_nmi_vector & 0x00ff)
                              | ((uint16_t)data << 8); break;
    case 0x220e:
      sa1->io.snes_irq_vector = (sa1->io.snes_irq_vector & 0xff00) | data; break;
    case 0x220f:
      sa1->io.snes_irq_vector = (sa1->io.snes_irq_vector & 0x00ff)
                              | ((uint16_t)data << 8); break;
    case 0x2210:
      sa1->io.timer_h_enable = (data & 1) != 0;
      sa1->io.timer_v_enable = (data & 2) != 0;
      sa1->io.timer_linear = (data & 0x80) != 0;
      break;
    case 0x2211: sa1->h_counter = sa1->v_counter = 0; break;
    case 0x2212:
      sa1->io.h_count_target = (sa1->io.h_count_target & 0xff00) | data; break;
    case 0x2213:
      sa1->io.h_count_target = (sa1->io.h_count_target & 0x00ff)
                             | ((uint16_t)data << 8); break;
    case 0x2214:
      sa1->io.v_count_target = (sa1->io.v_count_target & 0xff00) | data; break;
    case 0x2215:
      sa1->io.v_count_target = (sa1->io.v_count_target & 0x00ff)
                             | ((uint16_t)data << 8); break;
    case 0x2225:
      sa1->io.sa1_bwram_page = data & 0x7f;
      sa1->io.bwram_bitmap_window = (data & 0x80) != 0;
      break;
    case 0x2227: sa1->io.sa1_bwram_write_enable = (data & 0x80) != 0; break;
    case 0x222a: sa1->io.sa1_iram_write_mask = data; break;
    case 0x2230:
      if (sa1->dma.active) {
        /* The bytes before the write; clearing the enable stops the transfer (no interrupt). */
        dma_advance(sa1, sa1_now(sa1));
        if (!(data & 0x80) && sa1->dma.active) {
          sa1->dma.active = false;
          sa1->dma.end = sa1_now(sa1);
        }
      }
      sa1->io.dma_source = data & 3u;
      sa1->io.dma_dest_bwram = (data & 4) != 0;
      sa1->io.char_conversion_select = (data & 0x10) != 0;
      sa1->io.char_conversion_enable = (data & 0x20) != 0;
      sa1->io.dma_priority = (data & 0x40) != 0;
      sa1->io.dma_enable = (data & 0x80) != 0;
      if (!sa1->io.dma_enable) sa1->char_dma_line = 0;
      break;
    case 0x2231: case 0x2232: case 0x2233: case 0x2234:
    case 0x2235: case 0x2236: case 0x2237:
      io_write_shared(sa1, address, data); break;
    case 0x2238:
      sa1->io.dma_count = (sa1->io.dma_count & 0xff00) | data; break;
    case 0x2239:
      sa1->io.dma_count = (sa1->io.dma_count & 0x00ff)
                        | ((uint16_t)data << 8); break;
    case 0x223f: sa1->io.bitmap_2bpp = (data & 0x80) != 0; break;
    case 0x2250:
      sa1->io.arithmetic_divide = (data & 1) != 0;
      sa1->io.arithmetic_accumulate = (data & 2) != 0;
      if (sa1->io.arithmetic_accumulate) sa1->io.arithmetic_result = 0;
      break;
    case 0x2251:
      sa1->io.arithmetic_a = (sa1->io.arithmetic_a & 0xff00) | data; break;
    case 0x2252:
      sa1->io.arithmetic_a = (sa1->io.arithmetic_a & 0x00ff)
                           | ((uint16_t)data << 8); break;
    case 0x2253:
      sa1->io.arithmetic_b = (sa1->io.arithmetic_b & 0xff00) | data; break;
    case 0x2254:
      sa1->io.arithmetic_b = (sa1->io.arithmetic_b & 0x00ff)
                           | ((uint16_t)data << 8);
      arithmetic_execute(sa1);
      break;
    case 0x2258: {
      sa1->io.variable_length = data & 0x0f;
      if (!sa1->io.variable_length) sa1->io.variable_length = 16;
      sa1->io.variable_auto_increment = (data & 0x80) != 0;
      if (!sa1->io.variable_auto_increment) {
        unsigned advance = sa1->io.variable_bit + sa1->io.variable_length;
        sa1->io.variable_address =
            (sa1->io.variable_address + (advance >> 3)) & 0xffffffu;
        sa1->io.variable_bit = (uint8_t)(advance & 7u);
      }
      break;
    }
    case 0x2259:
      sa1->io.variable_address =
          (sa1->io.variable_address & 0xffff00u) | data; break;
    case 0x225a:
      sa1->io.variable_address =
          (sa1->io.variable_address & 0xff00ffu) | ((uint32_t)data << 8); break;
    case 0x225b:
      sa1->io.variable_address =
          (sa1->io.variable_address & 0x00ffffu) | ((uint32_t)data << 16);
      sa1->io.variable_bit = 0;
      break;
    default:
      if (address >= 0x2240 && address <= 0x224f) {
        unsigned index = address - 0x2240;
        sa1->io.bitmap_registers[index] = data;
        if ((index == 7 || index == 15) && sa1->io.dma_enable &&
            sa1->io.char_conversion_enable &&
            !sa1->io.char_conversion_select) dma_cc2_line(sa1);
      }
      break;
  }
}

static uint8_t bwram_read_cpu(Sa1 *sa1, uint8_t bank, uint16_t address) {
  uint32_t offset;
  if (((bank & 0x7f) < 0x40) && address >= 0x6000 && address < 0x8000)
    offset = (uint32_t)sa1->io.snes_bwram_page * 0x2000u
           + (address & 0x1fffu);
  else
    offset = ((uint32_t)(bank & 0x0f) << 16) | address;
  return sa1->bwram_char_dma ? dma_cc1_read(sa1, offset)
                             : bwram_read_raw(sa1, offset);
}

static void bwram_write_cpu(Sa1 *sa1, uint8_t bank, uint16_t address,
                            uint8_t data) {
  uint32_t offset;
  if (((bank & 0x7f) < 0x40) && address >= 0x6000 && address < 0x8000)
    offset = (uint32_t)sa1->io.snes_bwram_page * 0x2000u
           + (address & 0x1fffu);
  else
    offset = ((uint32_t)(bank & 0x0f) << 16) | address;
  if (bwram_write_allowed(sa1, offset)) bwram_write_raw(sa1, offset, data, RCT_P_SCPU_SA1MEM);
}

static uint8_t bwram_read_sa1_window(Sa1 *sa1, uint16_t address) {
  uint32_t offset = (uint32_t)sa1->io.sa1_bwram_page * 0x2000u
                  + (address & 0x1fffu);
  return sa1->io.bwram_bitmap_window
      ? bwram_read_bitmap(sa1, offset) : bwram_read_raw(sa1, offset);
}

static void bwram_write_sa1_window(Sa1 *sa1, uint16_t address, uint8_t data) {
  uint32_t offset = (uint32_t)sa1->io.sa1_bwram_page * 0x2000u
                  + (address & 0x1fffu);
  if (sa1->io.bwram_bitmap_window) bwram_write_bitmap(sa1, offset, data);
  else if (bwram_write_allowed(sa1, offset)) { s_rp_bwk = RK_SA1_STORE; bwram_write_raw(sa1, offset, data, RCT_P_SA1_STORE); s_rp_bwk = RK_SCPU_STORE; }
}

static uint8_t sa1_cpu_read_impl(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t open_bus) {
  if (sa1) sa1_q_drain(sa1);
  if (!sa1) return open_bus;
  sa1->open_bus = open_bus;
  uint8_t canonical = bank & 0x7f;
  uint8_t result = open_bus;
  if (sa1->deferred) {
    const bool reg = canonical < 0x40 && address >= 0x2200 && address < 0x2400;
    const bool mem = (canonical < 0x40 && ((address >= 0x3000 && address < 0x3800) || (address >= 0x6000 && address < 0x8000))) || (bank >= 0x40 && bank < 0x50);
    /* a verified loop writes no memory: what the S-CPU reads there is the same whatever the SA-1 has run */
    if (reg || (mem && (sa1->wq_count || !loop_cert(sa1, sa1->sync_clock)))) { s_cu_why = reg ? 4 : (s_dma_read ? 14 : 5); desync_poll_catchup(4, ((uint32_t)bank << 16) | address, 0); sa1_catch_up(sa1); }
  }
  if (canonical < 0x40 && address >= 0x2200 && address < 0x2400)
    result = io_read_cpu(sa1, address, open_bus);
  else if (canonical < 0x40 && address >= 0x3000 && address < 0x3800)
    result = iram_read(sa1, address);
  else if ((canonical < 0x40 && address >= 0x6000 && address < 0x8000) ||
           (bank >= 0x40 && bank < 0x50))
    result = bwram_read_cpu(sa1, bank, address);
  else
    result = rom_cpu_read(sa1, bank, address, open_bus);
  sa1->open_bus = result;
  return result;
}

/* SNESRECOMP_SA1_READ_PROF=1 (debug, off by default): the S-CPU's reads of the SA-1's space by the PC of the reading instruction and the
 * address, with how many forced a catch-up of the SA-1; the top entries are printed at exit. */
#pragma weak interp_bridge_current_pc24
extern uint32_t interp_bridge_current_pc24(void);
#pragma weak interp_bridge_debug_peek
extern uint8_t interp_bridge_debug_peek(uint32_t adr);
typedef struct { uint32_t pc, adr; uint64_t n, forced; uint8_t code[12]; } ReadProf;
static ReadProf s_rp[8192];
static int s_rp_on = -1;
static void rp_report(void) {
  for (int k = 0; k < 40; k++) {
    int best = -1;
    for (int i = 0; i < 8192; i++) if (s_rp[i].n && (best < 0 || s_rp[i].n > s_rp[best].n)) best = i;
    if (best < 0) break;
    fprintf(stderr, "SA1READPROF pc=%06x adr=%06x n=%llu forced=%llu code=", s_rp[best].pc, s_rp[best].adr, (unsigned long long)s_rp[best].n, (unsigned long long)s_rp[best].forced);
    for (int j = 0; j < 12; j++) fprintf(stderr, "%02x", s_rp[best].code[j]);
    fputc(10, stderr);
    s_rp[best].n = 0;
  }
}
static ReadProf *rp_at(uint32_t pc, uint32_t adr) {
  uint32_t h = (pc * 2654435761u ^ adr * 40503u) & 8191u;
  for (int i = 0; i < 8192; i++, h = (h + 1) & 8191u) {
    ReadProf *e = &s_rp[h];
    if (!e->n && !e->pc && !e->adr) {
      e->pc = pc; e->adr = adr;
      if (interp_bridge_debug_peek) for (int j = 0; j < 12; j++) e->code[j] = interp_bridge_debug_peek((pc & 0xff0000u) | (uint16_t)(pc + j));
      return e;
    }
    if (e->pc == pc && e->adr == adr) return e;
  }
  return &s_rp[0];
}

/* The value the S-CPU's last read of each watched-kind byte returned (small direct-mapped table): the poll skip must find the byte unchanged
 * since: a write the SA-1 made after that read, before the skip began (a sync ran it), is one the skipped laps would have seen. */
static struct { uint8_t space, valid; uint32_t lo; uint8_t value; } s_last_read[16];
static inline void last_read_note(const Sa1Watch *w, uint8_t value) {
  const unsigned k = (w->lo ^ (w->lo >> 4) ^ w->space) & 15u;
  s_last_read[k].space = w->space; s_last_read[k].lo = w->lo; s_last_read[k].value = value; s_last_read[k].valid = 1;
}
bool sa1_watch_unchanged(const Sa1 *sa1, const Sa1Watch *w) {
  if (!sa1 || w->hi != w->lo + 1u) return false;
  const unsigned k = (w->lo ^ (w->lo >> 4) ^ w->space) & 15u;
  if (!s_last_read[k].valid || s_last_read[k].space != w->space || s_last_read[k].lo != w->lo) return false;
  const uint8_t now = w->space == SA1_WATCH_IRAM ? sa1->iram[w->lo & 0x7ffu]
                    : (sa1->bwram && w->lo < sa1->bwram_size ? sa1->bwram[w->lo] : 0);
  return w->space != SA1_WATCH_REG && now == s_last_read[k].value;
}

uint8_t sa1_cpu_read(Sa1 *sa1, uint8_t bank, uint16_t address,
                     uint8_t open_bus) {
  ReadProf *rp = NULL;
  uint64_t cu0 = 0;
  if (s_rp_on < 0) { s_rp_on = getenv("SNESRECOMP_SA1_READ_PROF") != NULL; if (s_rp_on) atexit(rp_report); }
  if (__builtin_expect(s_rp_on, 0) && sa1 && interp_bridge_current_pc24) {
    const uint8_t cn = bank & 0x7f;
    if ((cn < 0x40 && ((address >= 0x2200 && address < 0x2400) || (address >= 0x3000 && address < 0x3800) || (address >= 0x6000 && address < 0x8000))) || (bank >= 0x40 && bank < 0x50)) {
      rp = rp_at(interp_bridge_current_pc24(), ((uint32_t)bank << 16) | address);
      rp->n++;
      for (int i = 0; i < 16; i++) cu0 += s_cu_count[i];
    }
  }
  const uint8_t rv = sa1_cpu_read_impl(sa1, bank, address, open_bus);
  { Sa1Watch lw; if (sa1 && sa1_watch_for_cpu_read(sa1, bank, address, 1, &lw)) last_read_note(&lw, rv); }
  if (rp) { uint64_t cu1 = 0; for (int i = 0; i < 16; i++) cu1 += s_cu_count[i]; if (cu1 > cu0) rp->forced++; }
  return rv;
}

void sa1_cpu_write(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t data) {
  if (!sa1) return;
  sa1_q_drain(sa1);
  const uint8_t old_open_bus = sa1->open_bus;
  sa1->open_bus = data;
  if (sa1->deferred) {
    const uint8_t canonical = bank & 0x7f;
    const bool reg = canonical < 0x40 && address >= 0x2200 && address < 0x2400;
    const bool mem = (canonical < 0x40 && ((address >= 0x3000 && address < 0x3800) || (address >= 0x6000 && address < 0x8000))) || (bank >= 0x40 && bank < 0x50);
    /* a write the loop's reads do not see, with the loop certain to go on to this clock: the SA-1 need not be there yet */
    if (mem && sa1->wq && !reg && !loop_scpu_hits(sa1, bank, address, false) && !sa1->deferred_bus_valid &&
        (sa1->wq_count || !loop_cert(sa1, sa1->sync_clock))) {
      /* a value entry: the SA-1 applies it when its clock reaches this one; until then it sees the old value */
      if (sa1->wq_count >= SA1_Q_CAP) { s_q_full_asserts++; fprintf(stderr, "[sa1q] value queue full on append: %u entries\n", SA1_Q_CAP); abort(); }
      Sa1QWrite *w = &sa1->wq[(sa1->wq_head + sa1->wq_count++) % SA1_Q_CAP];
      w->time = sa1->sync_clock; w->bank = bank; w->address = address; w->data = data;
      sa1->open_bus = old_open_bus;   /* the SA-1 gets it when it reaches the entry */
      sa1->wq_appended++;
      if (sa1->wq_count > sa1->wq_max) sa1->wq_max = sa1->wq_count;
      return;
    }
    if (reg || (mem && (loop_scpu_hits(sa1, bank, address, false) || !loop_cert(sa1, sa1->sync_clock)))) { s_cu_why = reg ? 12 : 13; desync_poll_catchup(4, ((uint32_t)bank << 16) | address, 1); sa1_catch_up(sa1); }
  }
  if (loop_scpu_hits(sa1, bank, address, false)) { sa1->loop.cert = false; sa1->ext_writes++; }   /* after the catch-up: the SA-1 instructions before the write ran before it */
  uint8_t canonical = bank & 0x7f;
  if (canonical < 0x40 && address >= 0x2200 && address < 0x2400)
    io_write_cpu(sa1, address, data);
  else if (canonical < 0x40 && address >= 0x3000 && address < 0x3800)
    iram_write(sa1, address, data, false);
  else if ((canonical < 0x40 && address >= 0x6000 && address < 0x8000) ||
           (bank >= 0x40 && bank < 0x50))
    bwram_write_cpu(sa1, bank, address, data);
}

static bool sa1_vector_address(const Sa1 *sa1, uint32_t address) {
  uint16_t lo = (uint16_t)address;
  return (address >> 16) == 0 && sa1->interrupt_vector_kind &&
      (lo == 0xffea || lo == 0xffeb || lo == 0xffee || lo == 0xffef ||
       lo == 0xfffa || lo == 0xfffb || lo == 0xfffe || lo == 0xffff);
}

static uint8_t sa1_bus_read_raw(Sa1 *sa1, uint32_t address) {
  uint8_t bank = (uint8_t)(address >> 16);
  uint16_t lo = (uint16_t)address;
  uint8_t canonical = bank & 0x7f;
  uint8_t result = sa1->open_bus;

  if (bank == 0 && sa1->interrupt_vector_kind &&
      (lo == 0xffea || lo == 0xffeb || lo == 0xffee || lo == 0xffef ||
       lo == 0xfffa || lo == 0xfffb || lo == 0xfffe || lo == 0xffff)) {
    uint16_t vector = sa1->interrupt_vector_kind == 1
                    ? sa1->io.nmi_vector : sa1->io.irq_vector;
    result = (uint8_t)(vector >> ((lo & 1u) * 8u));
  } else if (canonical < 0x40 && lo >= 0x2200 && lo < 0x2400) {
    result = io_read_sa1(sa1, lo);
  } else if ((canonical < 0x40) &&
             (lo < 0x0800 || (lo >= 0x3000 && lo < 0x3800))) {
    result = iram_read(sa1, lo);
  } else if (canonical < 0x40 && lo >= 0x6000 && lo < 0x8000) {
    sa1->extra_cycles++;
    result = bwram_read_sa1_window(sa1, lo);
  } else if (bank >= 0x40 && bank < (sa1->bwram_narrow ? 0x50 : 0x60)) {
    sa1->extra_cycles++;
    result = bwram_read_raw(sa1, ((uint32_t)(bank - 0x40) << 16) | lo);
  } else if (bank >= 0x60 && bank < 0x70) {
    sa1->extra_cycles++;
    result = bwram_read_bitmap(sa1, ((uint32_t)(bank - 0x60) << 16) | lo);
  } else {
    if (cpu_bus_owns_rom(sa1)) sa1->extra_cycles++;
    result = rom_cpu_read(sa1, bank, lo, sa1->open_bus);
  }
  sa1->open_bus = result;
  return result;
}

/* SA1_UNTIL_WRITE (designs/central-queue.md, "SA-1 write announcements"): a run with the watch on stops at the instruction boundary
 * after the first SA-1 write that touches a watched range, and announces it on the link: ANN_SA1W, value = the byte, aux = the
 * address (the range's space in bits 24+), time = the SA-1's clock at the write. Every place the SA-1 writes memory or an S-CPU
 * visible register calls this, one compare on `watch_n` when no watch is set. A run that has stopped announces nothing more. */
static void watch_note(Sa1 *sa1, unsigned space, uint32_t lo, uint32_t n, uint8_t data, bool cpu_store) {
  (void)cpu_store;   /* the time of a write is the end of the storing instruction (what a read synced there sees) */
  if (!sa1->watch_n) return;
  for (unsigned i = 0; i < sa1->watch_n; i++) {
    const Sa1Watch *w = &sa1->watch[i];
    if (w->space != space || lo >= w->hi || lo + n <= w->lo) continue;
    sa1->watch_hits++;
    if (!(sa1->run_until & SA1_UNTIL_WRITE) || sa1->run_stopped || !sa1->link) return;
    if (sa1->link->count + 2u > ANNOUNCE_RING) return;   /* the consumer has not taken the last ones: never overflow the ring */
    /* time: the start of the instruction that writes (or the clock of a DMA byte): an S-CPU read synced to a clock after it sees the write */
    ann_push(sa1->link, ANN_DEV_SA1, ANN_SA1W, data, sa1_now(sa1));
    ann_at(sa1->link, sa1->link->count - 1)->aux = ((uint64_t)space << 24) | lo;
    sa1->run_stopped = true;
    return;
  }
}
/* The watch for what an S-CPU read of `width` bytes at bank:address sees of this chip, or false (not memory the SA-1 alone writes: the
 * caller refuses the loop). I-RAM at $3000-$37FF; BW-RAM through the S-CPU's window $6000-$7FFF (its page) and banks $40-$4F. */
bool sa1_watch_for_cpu_read(const Sa1 *sa1, uint8_t bank, uint16_t address, unsigned width, Sa1Watch *out) {
  if (!sa1 || !width || width > 2) return false;
  const uint8_t canonical = bank & 0x7f;
  if (canonical < 0x40 && address >= 0x3000 && address + width <= 0x3800) {
    out->space = SA1_WATCH_IRAM; out->lo = address & 0x7ffu; out->hi = out->lo + width;
    return true;
  }
  uint32_t offset;
  if (canonical < 0x40 && address >= 0x6000 && address + width <= 0x8000)
    offset = (uint32_t)sa1->io.snes_bwram_page * 0x2000u + (address & 0x1fffu);
  else if (bank >= 0x40 && bank < 0x50)
    offset = ((uint32_t)(bank & 0x0f) << 16) | address;
  else return false;
  if (!sa1->bwram || !sa1->bwram_size) return false;
  const uint32_t lo = mirror_offset(offset, sa1->bwram_size);
  if (lo + width > sa1->bwram_size) return false;   /* a read across the image's wrap: refused */
  out->space = SA1_WATCH_BWRAM; out->lo = lo; out->hi = lo + width;
  return true;
}
void sa1_watch_set(Sa1 *sa1, const Sa1Watch *w, unsigned n) {
  if (!sa1) return;
  if (n > SA1_WATCH_MAX) n = SA1_WATCH_MAX;
  for (unsigned i = 0; i < n; i++) sa1->watch[i] = w[i];
  sa1->watch_n = (uint8_t)n;
  sa1->watch_hits = 0;
}
uint32_t sa1_watch_hits(const Sa1 *sa1) { return sa1 ? sa1->watch_hits : 0; }

static void sa1_bus_write_raw(Sa1 *sa1, uint32_t address, uint8_t data) {
  uint8_t bank = (uint8_t)(address >> 16);
  uint16_t lo = (uint16_t)address;
  uint8_t canonical = bank & 0x7f;
  sa1->open_bus = data;
  if (canonical < 0x40 && lo >= 0x2200 && lo < 0x2400) {
    io_write_sa1(sa1, lo, data);
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_REG, lo, 1, data, true);
  } else if ((canonical < 0x40) &&
           (lo < 0x0800 || (lo >= 0x3000 && lo < 0x3800))) {
    iram_write(sa1, lo, data, true);
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_IRAM, lo & 0x7ffu, 1, data, true);
  } else if (canonical < 0x40 && lo >= 0x6000 && lo < 0x8000) {
    sa1->extra_cycles++;
    bwram_write_sa1_window(sa1, lo, data);
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_BWRAM, mirror_offset((uint32_t)sa1->io.sa1_bwram_page * 0x2000u + (lo & 0x1fffu), sa1->bwram_size), 1, data, true);
  } else if (bank >= 0x40 && bank < (sa1->bwram_narrow ? 0x50 : 0x60)) {
    sa1->extra_cycles++;
    uint32_t offset = ((uint32_t)(bank - 0x40) << 16) | lo;
    if (bwram_write_allowed(sa1, offset)) { s_rp_bwk = RK_SA1_STORE; bwram_write_raw(sa1, offset, data, RCT_P_SA1_STORE); s_rp_bwk = RK_SCPU_STORE; }
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_BWRAM, mirror_offset(offset, sa1->bwram_size), 1, data, true);
  } else if (bank >= 0x60 && bank < 0x70) {
    sa1->extra_cycles++;
    bwram_write_bitmap(sa1, ((uint32_t)(bank - 0x60) << 16) | lo, data);
    if (__builtin_expect(sa1->watch_n, 0)) watch_note(sa1, SA1_WATCH_BWRAM, 0, sa1->bwram_size, data, true);   /* a bitmap store: any byte may change */
  } else if ((address & 0x408000u) == 0x008000u ||
             (address & 0xc00000u) == 0xc00000u) {
    if (cpu_bus_owns_rom(sa1)) sa1->extra_cycles++;
  }
}

static uint8_t sa1_bus_read(void *opaque, uint32_t address) {
  Sa1 *sa1 = (Sa1 *)opaque;
  uint8_t value;
  /* An interrupt entry's first cycle: interp816 reads the program counter's byte (bsnes does too). It is timed as a
   * program fetch that never makes the chip wait (access false), and has no other effect: no value taken, no open bus. */
  if (sa1->entry_read && address == (((uint32_t)sa1->cpu->k << 16) | sa1->cpu->pc)) {
    sa1->entry_read = false;
    if (sa1_timing() != SA1_TIMING_HYBRID) sa1_access(sa1, address, true, false);
    return sa1->open_bus;
  }
  /* The interrupt vector comes from SA-1 registers: no bus access. On hardware each of its two
   * bytes still takes a cycle (logic-analyzer capture of an SA-1 IRQ: 8 cycles from the
   * entry's first to the handler's first fetch); bsnes takes none. */
  if (sa1_timing() == SA1_TIMING_HYBRID || sa1_vector_address(sa1, address)) {
    if (sa1_timing() == SA1_TIMING_ACCURATE && sa1_vector_address(sa1, address))
      sa1_event(sa1, 1, false);
    value = sa1_bus_read_raw(sa1, address);
  } else {
    const bool fetch = program_fetch(sa1, address);
    loop_read(sa1, address);
    switch (sa1_access(sa1, address, fetch, true)) {
    case 0:
      value = sa1_bus_read_raw(sa1, address);
      sa1->step.value[sa1->ev_index - 1] = value;
      break;
    case 1:
      value = sa1->open_bus = sa1->step.value[sa1->ev_index - 1];
      break;
    default:
      return sa1->open_bus;   /* not made; the instruction is rewound */
    }
  }
  if (!sa1->first_read_seen) {
    sa1->first_read_seen = true;
    sa1->first_read = value;
  }
  return value;
}

static void sa1_bus_write(void *opaque, uint32_t address, uint8_t data) {
  Sa1 *sa1 = (Sa1 *)opaque;
  if (sa1_timing() == SA1_TIMING_HYBRID) {
    sa1_bus_write_raw(sa1, address, data);
    return;
  }
  switch (sa1_access(sa1, address, false, true)) {
  case 0: sa1->writes++; sa1_bus_write_raw(sa1, address, data); break;
  case 1: sa1->open_bus = data; break;
  default: break;
  }
}

/* Whether an opcode always moves the program elsewhere: jumps, calls, returns, BRK, COP. */
static bool changes_flow(uint8_t op) {
  switch (op) {
  case 0x4c: case 0x5c: case 0x6c: case 0x7c: case 0xdc:  /* JMP, JML */
  case 0x20: case 0x22: case 0xfc:                        /* JSR, JSL */
  case 0x40: case 0x60: case 0x6b:                        /* RTI, RTS, RTL */
  case 0x00: case 0x02:                                   /* BRK, COP */
    return true;
  default:
    return false;
  }
}

/* Whether the instruction just run is a taken branch (Bxx, BRA, BRL), which ends with an
 * internal cycle. */
static bool ends_in_taken_branch(const Sa1 *sa1, int cycles_run) {
  switch (sa1->first_read) {
  case 0x10: case 0x30: case 0x50: case 0x70: case 0x80:
  case 0x90: case 0xb0: case 0xd0: case 0xf0:
    return cycles_run > 2;
  case 0x82:
    return true;
  default:
    return false;
  }
}

/* Whether the instruction just run ends with bsnes' SA-1 ROM penalty cycle:
 * a jump, call or return, or a taken branch to an odd address, when the new
 * PC is in ROM. The SA-1's own interrupt entry (vector from its registers)
 * has no such cycle. */
static bool ends_in_rom_jump(const Sa1 *sa1, bool interrupt, int cycles_run) {
  const Interp816 *cpu = sa1->cpu;
  uint32_t pc = ((uint32_t)cpu->k << 16) | cpu->pc;
  bool jumped = false;
  if (!interrupt) {
    switch (sa1->first_read) {
    case 0x4c: case 0x5c: case 0x6c: case 0x7c: case 0xdc:  /* JMP, JML */
    case 0x20: case 0x22: case 0xfc:                        /* JSR, JSL */
    case 0x40: case 0x60: case 0x6b:                        /* RTI, RTS, RTL */
      jumped = true;
      break;
    case 0x10: case 0x30: case 0x50: case 0x70: case 0x80:
    case 0x90: case 0xb0: case 0xd0: case 0xf0:             /* branch taken */
      jumped = cycles_run > 2 && (pc & 1);
      break;
    case 0x82:                                              /* BRL */
      jumped = (pc & 1) != 0;
      break;
    default:
      break;
    }
  }
  return jumped && sa1_rom_address(pc);
}

static void sa1_request_interrupt(Sa1 *sa1) {
  sa1->interrupt_vector_kind = 0;
  if (sa1->io.sa1_nmi_enable && sa1->io.sa1_nmi_flag) {
    sa1->interrupt_vector_kind = 1;
    sa1->cpu->nmiWanted = true;
    return;
  }
  bool irq = (sa1->io.timer_irq_enable && sa1->io.timer_irq_flag)
          || (sa1->io.dma_irq_enable && sa1->io.dma_irq_flag)
          || (sa1->io.sa1_irq_enable && sa1->io.sa1_irq_flag);
  /* IRQ is a level: the request follows the sources. A request raised while
   * the handler runs with I set must drop once the handler acknowledges the
   * source ($220B); left pending, it fires after the handler's CLI with no
   * source and so without the CIV vector override, i.e. through the ROM
   * header's $FFEE. */
  sa1->cpu->irqWanted = irq;
  if (irq) sa1->interrupt_vector_kind = 2;
}

static void sa1_edge_trace_init(void);
static void sa1c_free(Sa1 *sa1);
static void sa1c_restart(Sa1 *sa1);   /* reset / state load / log restart: what the compiled tier keeps between runs (sa1_compiled.inc) */

Sa1 *sa1_create(uint8_t *rom, uint32_t rom_size,
                uint8_t *bwram, uint32_t bwram_size) {
  Sa1 *sa1 = (Sa1 *)calloc(1, sizeof(*sa1));
  if (!sa1) return NULL;
  sa1->rom = rom;
  sa1->rom_size = rom_size;
  sa1->bwram = bwram;
  sa1->bwram_size = bwram_size;
  rct_set_memory(RCT_IRAM, sa1->iram, SA1_IRAM_SIZE);       /* image bytes are verified against the live memory (ram_images.c) */
  rct_set_memory(RCT_BWRAM, sa1->bwram, sa1->bwram_size);
  sa1->cpu = interp816_init(sa1, sa1_bus_read, sa1_bus_write);
  if (!sa1->cpu) {
    free(sa1);
    return NULL;
  }
  sa1->eager = getenv("SNESRECOMP_SA1_EAGER") != NULL;
  sa1->noskip = getenv("SNESRECOMP_SA1_NOSKIP") != NULL;
  sa1->nodeferloop = getenv("SNESRECOMP_SA1_NODEFERLOOP") != NULL;
  sa1->noreplay = getenv("SNESRECOMP_SA1_NOREPLAY") != NULL;
  sa1->noclosed = getenv("SNESRECOMP_SA1_NOCLOSED") != NULL;
  p0_init();
  sa1_edge_trace_init();
  sa1c_attach(sa1);
  interp816_set_brk_hook_enabled(sa1->cpu, false);
  interp816_set_idle_handler(sa1->cpu, sa1_idle);
  sa1_reset(sa1);
  return sa1;
}

void sa1_destroy(Sa1 *sa1) {
  if (!sa1) return;
  sa1c_free(sa1);
  interp816_free(sa1->cpu);
  free(sa1->q);
  free(sa1->qp);
  free(sa1->wq);
  free(sa1);
}

/* The S-CPU log restarts (cpu_log_restart): the ring, the idle spans, the predicted fetch, the lookup hints and what the deferred calls
 * looked at. The SA-1's own machine state is the loaded state's. */
void sa1_cpu_log_reset(Sa1 *sa1) {
  if (!sa1) return;
  sa1->q_head = sa1->q_count = sa1->qp_head = sa1->qp_count = sa1->wq_head = sa1->wq_count = 0;   /* what the old timeline appended and nobody consumed is gone */
  memset(sa1->cpu_ring_on, 0, sizeof sa1->cpu_ring_on);
  memset(sa1->cpu_ring_before_end, 0, sizeof sa1->cpu_ring_before_end);
  sa1->cpu_ring_count = 0;
  sa1->cpu_ring_first = 0;
  sa1->cpu_ring_last_bus = -1;
  memset(sa1->cpu_ring_hint_q, 0, sizeof sa1->cpu_ring_hint_q);
  grant_reset(sa1);
  sa1->has_predicted = false;
  sa1->idle_count = 0;
  sa1->idle_memories = 0;
  sa1_wq_flush_direct(sa1);
  sa1->deferred = false;
  sa1->deferred_bus_valid = false;
  sa1c_restart(sa1);
}

void sa1_reset(Sa1 *sa1) {
  if (!sa1) return;
  memset(&sa1->io, 0, sizeof(sa1->io));
  memset(sa1->iram, 0, sizeof(sa1->iram));
  rct_bump_all();
  interp816_reset(sa1->cpu);
  if (sa1->reset_keeps) sa1->cpu->sp = 0x1ff;   /* WDC65816::power() */
  interp816_set_brk_hook_enabled(sa1->cpu, false);
  sa1->step.partial = false;
  sa1->step.count = 0;
  sa1->step.pending = 0;
  sa1->step.pending_polled = false;
  sa1->io.sa1_reset = true;
  sa1->io.bank_select[0] = 0;
  sa1->io.bank_select[1] = 1;
  sa1->io.bank_select[2] = 2;
  sa1->io.bank_select[3] = 3;
  sa1->io.bwram_protect = 0x0f;
  sa1->io.variable_length = 16;
  sa1->master_clock = 0;
  sa1->instructions = 0;
  sa1->h_counter = 0;
  sa1->v_counter = 0;
  sa1->char_dma_line = 0;
  sa1->bwram_char_dma = false;
  sa1->open_bus = 0xff;
  sa1->interrupt_vector_kind = 0;
  sa1->extra_cycles = 0;
  sa1->cpu_bus_address = 0;
  sa1->cpu_bus_memory = SA1_MEM_OTHER;
  memset(sa1->cpu_ring_on, 0, sizeof sa1->cpu_ring_on);
  memset(sa1->cpu_ring_before_end, 0, sizeof sa1->cpu_ring_before_end);
  sa1->loop_mem = 0;
  sa1->cpu_ring_count = 0;
  sa1->cpu_ring_first = 0;
  sa1->cpu_ring_last_bus = -1;
  memset(sa1->cpu_ring_hint_q, 0, sizeof sa1->cpu_ring_hint_q);
  grant_reset(sa1);
  sa1->has_predicted = false;
  sa1->idle_count = 0;
  sa1->idle_memories = 0;
  memset(&sa1->fetch, 0, sizeof(sa1->fetch));
  memset(&sa1->dma, 0, sizeof(sa1->dma));
  sa1->sync_clock = 0;
  sa1_wq_flush_direct(sa1);
  sa1->deferred = false;
  sa1->deferred_bus_valid = false;
  sa1->gap_pending = false;
  memset(&sa1->loop, 0, offsetof(Sa1Loop, visit));
  sa1c_restart(sa1);
}

void sa1_set_link(Sa1 *sa1, struct AnnounceChannel *link) { if (sa1) sa1->link = link; }
uint64_t sa1_frontier(const Sa1 *sa1) { return sa1->step.partial ? sa1->step.start : sa1->master_clock; }
bool sa1_deferred(const Sa1 *sa1) { return sa1->deferred; }
bool sa1_irq_line_now(const Sa1 *sa1) {
  return (sa1->io.cpu_irq_enable && sa1->io.cpu_irq_flag) || (sa1->io.chdma_irq_enable && sa1->io.chdma_irq_flag);
}
/* The quiet horizon an ack carries: the SA-1's own (a verified loop, no enable, or the timer's match); 0 when it must be run. */
uint64_t sa1_ack_horizon(const Sa1 *sa1) { return sa1_cpu_irq_quiet_until(sa1, sa1_frontier(sa1)); }
void sa1_set_cpu_bus_address(Sa1 *sa1, uint32_t address) {
  if (!sa1) return;
  sa1->cpu_bus_address = address & 0xffffffu;
  sa1->cpu_bus_memory = (uint8_t)cpu_memory(sa1->cpu_bus_address);
}

bool sa1_set_observer(Sa1 *sa1, const uint32_t *addresses, size_t count,
                     Sa1Observer observer, void *context) {
  if (!sa1 || count > 4 || (observer && (!addresses || !count))) return false;
  for (size_t i = 0; observer && i < count; ++i)
    if (addresses[i] > 0xffffff) return false;
  if (observer) memcpy(sa1->observer_addresses, addresses, count * sizeof(*addresses));
  sa1->observer_count = observer ? count : 0;
  sa1->observer_context = observer ? context : NULL;
  sa1->observer = observer;
  return true;
}

static void observe_instruction(Sa1 *sa1) {
  const Interp816 *cpu = sa1->cpu;
  if (cpu->stopped || (cpu->waiting && !cpu->nmiWanted && !cpu->irqWanted) ||
      cpu->nmiWanted || (!cpu->i && cpu->irqWanted)) return;
  uint32_t pc = ((uint32_t)cpu->k << 16) | cpu->pc;
  for (size_t i = 0; i < sa1->observer_count; ++i) {
    if (pc != sa1->observer_addresses[i]) continue;
    Sa1Observation observation = {pc, sa1->master_clock, sa1->iram, sa1->bwram,
                                  sizeof(sa1->iram), sa1->bwram_size, cpu->x};
    sa1->observer(sa1->observer_context, &observation);
    break;
  }
}

/* Self-check of the timed models (SNESRECOMP_SA1_CYCLE_CHECK): an
 * instruction's bus and internal cycles must add up to its 65816 count.
 * Instructions checked and mismatches found, for tests. */
static uint64_t s_cycle_checks, s_cycle_mismatches;
static void check_cycles(const Sa1 *sa1, bool interrupt, int cycles) {
  static int on = -1, reports;
  if (on < 0) on = getenv("SNESRECOMP_SA1_CYCLE_CHECK") ? 1 : 0;
  if (!on) return;
  /* An interrupt entry reads no vector from the bus (2 cycles; the accurate model takes a
   * cycle for each byte all the same). */
  int expected = interrupt && sa1_timing() != SA1_TIMING_ACCURATE ? cycles - 2 : cycles;
  s_cycle_checks++;
  if ((int)sa1->ev_events == expected) return;
  s_cycle_mismatches++;
  if (reports >= 64) return;
  reports++;
  fprintf(stderr, "[sa1-cycles] op=%02X interrupt=%d events=%u expected=%d m=%d x=%d e=%d\n",
          sa1->first_read, (int)interrupt, (unsigned)sa1->ev_events, expected,
          (int)sa1->cpu->mf, (int)sa1->cpu->xf, (int)sa1->cpu->e);
}

uint32_t snes_saveload_get_version(void);

/* The interrupt the SA-1 takes next, with I the interrupt-disable flag it
 * is polled with: 0 none, 1 NMI, 2 IRQ. */
static uint8_t poll_interrupt(const Sa1 *sa1, bool i) {
  if (sa1->io.sa1_nmi_enable && sa1->io.sa1_nmi_flag) return 1;
  bool irq = (sa1->io.timer_irq_enable && sa1->io.timer_irq_flag)
          || (sa1->io.dma_irq_enable && sa1->io.dma_irq_flag)
          || (sa1->io.sa1_irq_enable && sa1->io.sa1_irq_flag);
  return irq && !i ? 2 : 0;
}


/* ---- Wait-loop skip --------------------------------------------------------------------------------------------------
 * A loop the SA-1 spends most of its time in (a poll of a flag the S-CPU sets) repeats exactly while nothing changes:
 * the instructions' values are the same (memory only changes at the S-CPU's writes, which catch the SA-1 up first, so
 * not inside one sync), the timer raises no flag, no DMA runs, and the S-CPU's logged cycles, which the SA-1's waits
 * depend on, repeat with the period. At each visit of the loop head the SA-1's whole state (registers, interrupt poll,
 * ROM controller with its times relative to the visit) is kept; when it equals the state one period and two periods
 * before, with the same clocks and instructions between, the machine is at a fixed point of the period, and a run of
 * whole periods is skipped (clock, counters, timer, ROM controller times moved in one step) as far as the log keeps
 * its pattern, the timer its match and the target its distance. The iterations before and after, and the one a
 * target falls in, are run by the model itself. */

/* Clocks from now to the first match of the timer (UINT64_MAX: none), 0 when the counters are outside their period. */
static uint64_t timer_clocks_to_match(const Sa1 *sa1) {
  const bool linear = sa1->io.timer_linear;
  const uint64_t hp = linear ? 2048 : 1364, vp = linear ? 512 : 262;
  if (sa1->h_counter >= hp || sa1->v_counter >= vp) return 0;
  if (sa1->io.timer_irq_flag || (!sa1->io.timer_h_enable && !sa1->io.timer_v_enable)) return UINT64_MAX;
  const uint64_t h = sa1->h_counter, v = sa1->v_counter;
  const uint64_t th = sa1->io.timer_h_enable ? (uint64_t)sa1->io.h_count_target << 2 : 0;
  if (th >= hp) return UINT64_MAX;
  const uint64_t dh = th > h ? th - h : hp - h + th;    /* clocks until H reads th again */
  if (!sa1->io.timer_v_enable) return dh;
  const uint64_t tv = sa1->io.v_count_target;
  if (tv >= vp) return UINT64_MAX;
  const uint64_t vv = th > h ? v : (v + 1) % vp;       /* V then */
  return dh + ((tv + vp - vv) % vp) * hp;
}

/* The timer `clocks` on, when timer_clocks_to_match says it has no match in them. */
static void timer_skip(Sa1 *sa1, uint64_t clocks) {
  const bool linear = sa1->io.timer_linear;
  const uint64_t hp = linear ? 2048 : 1364, vp = linear ? 512 : 262;
  const uint64_t total = sa1->h_counter + clocks;
  sa1->h_counter = (uint32_t)(total % hp);
  sa1->v_counter = (uint16_t)((sa1->v_counter + total / hp) % vp);
}

/* Two entries with the same cycles (a pattern lock: the same lengths and memories in the same order). */
static inline bool ent_same_shape(const Sa1CpuCycle *e, const Sa1CpuCycle *f) {
  return e->pn == f->pn && e->pL == f->pL && e->pk == f->pk && !memcmp(e->pl, f->pl, e->pn) && !memcmp(e->pm, f->pm, e->pn);
}

/* Up to which clock the S-CPU's log, as the SA-1's lookups see it, repeats with the period `p` from `w0` on (0: not at
 * all): a wait (WAI) that has its cycles `length` apart, a period of a multiple of that; or logged cycles that equal the
 * ones `p` earlier, one after the other with no hole (a lookup in a hole goes by what the S-CPU did last). */
static uint64_t loop_env_until(const Sa1 *sa1, uint64_t w0, uint64_t p, uint64_t cap, bool *retry, int *regime) {
  const uint32_t n = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
  uint64_t lim = cap;
  const Sa1IdleSpan *in = NULL;
  for (uint32_t i = sa1->idle_count, c = 0; i > 0 && c < SA1_IDLE_SPANS; --i, ++c) {
    const Sa1IdleSpan *s = &sa1->idle[(i - 1) % SA1_IDLE_SPANS];
    if (s->start <= w0 && w0 < s->end) { in = s; break; }
    if (s->start > w0 && s->start < lim) lim = s->start;
  }
  if (in) {
    *regime = in->memory == SA1_MEM_OTHER ? 1 : 2;
    if (in->memory != SA1_MEM_OTHER && p % in->length) { *retry = true; return 0; }   /* a longer period may fit it */
    if (in->end < lim) lim = in->end;
    for (uint32_t i = n; i > first; --i) {   /* a cycle logged inside the wait (a DMA slot) ends the stretch */
      const Sa1CpuCycle *c = RING(i - 1);
      if (c->end + SA1_CPU_RING_SKEW <= w0) break;
      if (c->end <= w0) continue;
      if (c->start <= w0) return 0;
      if (c->start < lim) lim = c->start;
    }
    return lim > w0 ? lim : 0;
  }
  *regime = 3;
  uint32_t jt = n;
  while (jt > first && RING(jt - 1)->end + SA1_CPU_RING_SKEW > w0) jt--;
  while (jt < n && RING(jt)->end <= w0) jt++;
  if (jt >= n || RING(jt)->start > w0) return 0;
  uint32_t j2 = jt + 1;
  while (j2 < n && RING(j2)->start < RING(jt)->start + p) j2++;
  if (j2 >= n || RING(j2)->start != RING(jt)->start + p) return 0;
  const uint32_t c = j2 - jt;
  uint32_t j = jt;
  for (; j + c < n; j++) {
    const Sa1CpuCycle *e = RING(j), *f = RING(j + c);
    if (e->predicted || f->predicted || f->start != e->start + p || f->end != e->end + p || f->kind != e->kind ||
        f->memory != e->memory || f->length != e->length || RING(j + 1)->start > e->end || !ent_same_shape(e, f))
      break;
  }
  if (j == jt) return 0;
  const uint64_t end = RING(j + c - 1)->start;
  if (end < lim) lim = end;
  return lim > w0 ? lim : 0;
}

/* Up to which clock every lookup of the loop, on the memories `mem` (bit per SA1_MEM_*), from `w0` on answers "free", whatever
 * the S-CPU runs there (0: not known to). The lookups are decided by the entries of the log that overlap their window
 * (cycle_holds is false for one on another memory), as far as the log has no hole (a lookup in a hole goes by what the
 * S-CPU did last) and no predicted cycle (replaced later); so: from the entry the window starts in, a run of entries with no
 * hole, none on `mem`, and before the first predicted one. The first entry on `mem` or after a hole is found in the counts the
 * log keeps (Sa1CpuCycle.before) by a binary search, as is the entry `w0` falls in. Then every iteration waits as with no
 * S-CPU activity, and equal states one period apart stay equal. */
static uint64_t loop_quiet_until(const Sa1 *sa1, uint64_t w0, unsigned mem, uint64_t cap) {
  const uint32_t n = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
  if (n <= first) { g_qz_why = 1; return 0; }
  uint32_t lo = first, hi = n;   /* the first entry that ends (less the skew) after w0 */
  while (lo < hi) {
    const uint32_t mid = lo + (hi - lo) / 2;
    if (RING(mid)->end + SA1_CPU_RING_SKEW > w0) hi = mid; else lo = mid + 1;
  }
  uint32_t a = lo;
  while (a < n && RING(a)->end + SA1_CPU_RING_SKEW <= w0) a++;
  while (a > first && RING(a - 1)->end + SA1_CPU_RING_SKEW > w0) a--;
  while (a < n && RING(a)->end <= w0) a++;   /* the entries that matter end after w0 */
  if (a >= n || RING(a)->start > w0 || RING(a)->end <= w0) { g_qz_why = a >= n ? 2 : RING(a)->start > w0 ? 3 : 5; return 0; }
#define BEFORE(k, m) ((k) < n ? RING(k)->before[m] : sa1->cpu_ring_before_end[m])
  /* the first entry from a on that is on `mem` (the counts of those memories rise past it) or has a hole before it (from a+1) */
  uint32_t e = n, e0 = n;
  for (int pass = 0; pass < 2; pass++) {
    uint32_t l = a + pass, h = e;
    while (l < h) {
      const uint32_t mid = l + (h - l) / 2;   /* does the count rise within [a + pass, mid]? */
      uint32_t d = 0;
      if (pass) d = BEFORE(mid + 1, 4) - BEFORE(a + 1, 4);
      else for (int m = 1; m < 4; m++) if (mem >> m & 1) d += BEFORE(mid + 1, m) - BEFORE(a, m);
      if (d) h = mid; else l = mid + 1;
    }
    e = l;
    if (e <= a) { g_qz_why = 4; return 0; }
    if (pass == 0) e0 = e;
  }
#undef BEFORE
  if (sa1->has_predicted)
    for (uint32_t i = n; i > e && i + 8 > n; --i)
      if (RING(i - 1)->predicted && i - 1 < e) e = i - 1;
  if (e <= a) { g_qz_why = 4; return 0; }
  if (g_why_on) {
    s_qu_kind = 0; s_qu_mem = 0;
    if (e < n && RING(e)->predicted) s_qu_why = 4;             /* the predicted next fetch */
    else if (e < e0) s_qu_why = 3;                             /* a hole before the entry */
    else if (e >= n) s_qu_why = 1;                             /* the log's end */
    else { s_qu_why = 2; s_qu_kind = (uint8_t)RING(e)->kind; s_qu_mem = (uint8_t)RING(e)->memory; }
  }
  uint64_t end = RING(e - 1)->end;
  if (e < n && RING(e)->start < end) end = RING(e)->start;
  if (end > cap) end = cap;
  return end > w0 ? end : 0;
}

static struct { uint64_t visits, tries, skips, clocks, instructions, no_env, no_room, no_env_quiet, by_regime[5], sleep_tries, sleep_ok; } s_loop_stat;
static const Sa1 *s_loop_sa1;
static int s_sl_last;
static uint64_t s_sl_why[9];   /* why loop_sleep_lim answered 0, by site (stats) */
static void loop_stat_report(void) {
  const uint64_t total = s_loop_sa1 ? s_loop_sa1->master_clock : 0;
  fprintf(stderr, "SA1LOOP skipped clocks by log: no model (fast) %llu, wait on no shared memory %llu, wait on shared memory %llu, repeating cycles %llu, S-CPU off the loop's memories %llu\n",
          (unsigned long long)s_loop_stat.by_regime[0], (unsigned long long)s_loop_stat.by_regime[1], (unsigned long long)s_loop_stat.by_regime[2],
          (unsigned long long)s_loop_stat.by_regime[3], (unsigned long long)s_loop_stat.by_regime[4]);
  if (s_loop_sa1)
    fprintf(stderr, "SA1LOOP replay runs=%llu iterations=%llu instructions=%llu clocks=%llu (closed-form skipped instructions %llu, all %llu)\n",
            (unsigned long long)s_loop_sa1->replay_runs, (unsigned long long)s_loop_sa1->replay_iters, (unsigned long long)s_loop_sa1->replay_instr,
            (unsigned long long)s_loop_sa1->replay_clocks, (unsigned long long)s_loop_stat.instructions, (unsigned long long)s_loop_sa1->instructions);
  fprintf(stderr, "SA1LOOP sleep tries=%llu ok=%llu; no windows %llu, no complete stretch %llu, stretch ends before the horizon %llu, S-CPU wait %llu, no room before target %llu, verified iteration held %llu, first iteration held %llu, slept %llu\n", (unsigned long long)s_loop_stat.sleep_tries, (unsigned long long)s_loop_stat.sleep_ok, (unsigned long long)s_sl_why[1], (unsigned long long)s_sl_why[2], (unsigned long long)s_sl_why[3], (unsigned long long)s_sl_why[4], (unsigned long long)s_sl_why[5], (unsigned long long)s_sl_why[6], (unsigned long long)s_sl_why[7], (unsigned long long)s_sl_why[8]);
  fprintf(stderr, "SA1LOOP visits=%llu tries=%llu skips=%llu skipped_clocks=%llu skipped_instructions=%llu no_env=%llu no_room=%llu no_env_without_shared_cycles=%llu sa1_clocks=%llu share=%.4f\n",
          (unsigned long long)s_loop_stat.visits, (unsigned long long)s_loop_stat.tries, (unsigned long long)s_loop_stat.skips,
          (unsigned long long)s_loop_stat.clocks, (unsigned long long)s_loop_stat.instructions,
          (unsigned long long)s_loop_stat.no_env, (unsigned long long)s_loop_stat.no_room, (unsigned long long)s_loop_stat.no_env_quiet, (unsigned long long)total,
          total ? (double)s_loop_stat.clocks / (double)total : 0.0);
}
static bool loop_stat_on(void) {
  static int on = -1;
  if (on < 0) {
    on = getenv("SNESRECOMP_SA1_LOOP_STATS") != NULL;
    if (on) atexit(loop_stat_report);
  }
  return on;
}

/* ---- Loop sleep: how many whole iterations of a verified loop nothing in the log can change ----
 * The verified period (records u->rec .. v->rec) has, for each of its bus cycles, a start and a length relative to the period's
 * start (Sa1TplEv.off/len and the records' clocks): the lookups the model made for the cycle lie in a window around it. A window
 * is [cycle start - 4, cycle end + 4) for an access on I-RAM, BW-RAM or ROM data (the lookups are [start, end)), and for a ROM
 * program fetch [start of the fetch two ROM fetches before - back, end + fwd) (the ROM controller's read of a word starts no
 * earlier than the latest word it had to read, back and fwd being the margins of loop_skip). Iteration j of the loop (j = 0 the
 * verified one) has them `j * p` later. A lookup answers "free" unless an entry of the log holds that memory in its window
 * (cycle_busy_end), so while no entry holds a memory in any window of iteration j, the iteration takes what the verified one took
 * (the same accesses, none waits). The sleep is the first iteration some entry holds a window of: the loop is jumped to before
 * it in one step, and run by the model from there, across the event. Entries are looked at once each, not once per iteration:
 * a plain cycle by arithmetic on its hold interval, a pattern by the bitmap of the clocks it holds modulo its period (the first
 * iteration whose window meets a held clock is found over at most pL / gcd(p, pL) iterations, as the residues repeat after that).
 * What is not an entry of the log (an S-CPU wait, a hole, a predicted fetch, a window the log does not
 * cover) is not decided here: loop_quiet_until bounds the stretch (holes, anticipated fetch, frontier) and a wait refuses. */
enum { SA1_SLEEP_WINS = 64, SA1_SLEEP_PL = 256, SA1_SLEEP_WORK = 20000 };
typedef struct Sa1SleepWin { int64_t w0, w1; uint8_t mem; } Sa1SleepWin;   /* a window, in clocks from the verified iteration's start */

static inline int64_t sleep_floor_div(int64_t a, int64_t b) { int64_t q = a / b; return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q; }
static inline uint8_t sleep_mem_of(uint32_t address) {
  return sa1_rom_address(address) ? SA1_MEM_ROM : sa1_bwram_address(address) ? SA1_MEM_BWRAM : sa1_iram_address(address) ? SA1_MEM_IRAM : SA1_MEM_OTHER;
}

/* The windows of the period `u`..`v` (the verified iteration starts at u->clock). Returns their number, 0 when they cannot all be
 * known (a record without its cycles, a cycle made beside a DMA, too many). */
static unsigned sleep_windows(const Sa1Loop *L, const Sa1LoopVisit *u, const Sa1LoopVisit *v, uint64_t p, int64_t back, int64_t fwd, Sa1SleepWin *w) {
  int64_t fs[SA1_SLEEP_WINS];   /* starts of the ROM program fetches, in order */
  unsigned nw = 0, nf = 0;
  int64_t ioff = 0;
  for (uint32_t r = u->rec; r != v->rec; r++) {
    const Sa1LoopRec *rec = &L->rec[r % SA1_LOOP_RECS];
    if (!(rec->flags & SA1_REC_TPL) || rec->clocks == 0xffffu || L->ev_n - rec->e0 > SA1_LOOP_EVS) return 0;
    for (uint32_t j = 0; j < rec->nev; j++) {
      const Sa1TplEv *e = &L->evs[(rec->e0 + j) % SA1_LOOP_EVS];
      if (e->k == 3) return 0;
      if (!e->k) continue;
      const uint8_t mem = sleep_mem_of(e->a);
      if (mem == SA1_MEM_OTHER) continue;
      if (nw >= SA1_SLEEP_WINS) return 0;
      const int64_t s = ioff + e->off;
      w[nw].mem = mem;
      w[nw].w0 = s - 4;
      w[nw].w1 = s + e->len + 4;
      if (mem == SA1_MEM_ROM && e->k == 2) { w[nw].w0 = INT64_MIN; fs[nf++] = s; }   /* worked out below */
      nw++;
    }
    ioff += rec->clocks;
  }
  if ((uint64_t)ioff != p) return 0;
  unsigned f = 0;
  for (unsigned i = 0; i < nw; i++) {
    if (w[i].w0 != INT64_MIN) continue;
    int64_t idx = (int64_t)f - 2, periods = 0;
    while (idx < 0) { idx += nf; periods++; }
    const int64_t prev = fs[idx] - periods * (int64_t)p;
    w[i].w0 = prev - back;
    w[i].w1 += fwd - 4;   /* the cycle's end plus fwd */
    f++;
  }
  return nw;
}

/* Does any clock of the cyclic bitmap `bm` (period `pl` clocks) in [x, x + wd) (x any, taken modulo pl) have its bit set? */
static bool sleep_bits_any(const uint64_t *bm, uint32_t pl, int64_t x, int64_t wd) {
  if (wd >= (int64_t)pl) return true;   /* callers only ask when the bitmap is not empty */
  uint32_t a = (uint32_t)(((x % (int64_t)pl) + (int64_t)pl) % (int64_t)pl);
  uint32_t left = (uint32_t)wd;
  while (left) {
    uint32_t n = pl - a < left ? pl - a : left;
    for (uint32_t i = a; i < a + n;) {
      const uint32_t word = i >> 6, bit = i & 63u, take = 64 - bit < a + n - i ? 64 - bit : a + n - i;
      const uint64_t mask = (take == 64 ? ~0ull : ((1ull << take) - 1)) << bit;
      if (bm[word] & mask) return true;
      i += take;
    }
    left -= n;
    a = 0;
  }
  return false;
}

static inline unsigned sleep_gcd(unsigned a, unsigned b) { while (b) { unsigned t = a % b; a = b; b = t; } return a; }

/* The first iteration j >= 0 (relative to the verified one at `base`) in whose windows entry `c` (seen up to `lim`) holds a memory:
 * INT64_MAX when none up to `jmax`; `work` is the budget left (counted down; at 0 the entry is taken as holding from j). */
static int64_t sleep_entry_first(const Sa1CpuCycle *c, uint64_t lim, uint64_t base, uint64_t p, const Sa1SleepWin *w, unsigned nw, int64_t jmax, unsigned *work) {
  const int64_t B = (int64_t)base, P = (int64_t)p;
  int64_t first = INT64_MAX;
  if (c->kind != SA1_CPU_CYCLE_PATTERN) {
    for (unsigned i = 0; i < nw; i++) {
      const int m = w[i].mem;
      if (!(c->pmask >> m & 1)) continue;
      int64_t hs = (int64_t)c->start;
      const int64_t he = (int64_t)c->end;
      if (c->kind == SA1_CPU_CYCLE_BUS) hs = c->length <= 4 ? hs : m == SA1_MEM_IRAM ? he - 4 : hs + 4;
      else if (c->kind == SA1_CPU_CYCLE_REFRESH && m == SA1_MEM_IRAM) continue;
      int64_t j = sleep_floor_div(hs - B - w[i].w1, P) + 1;
      if (j < 0) j = 0;
      if (j * P < he - B - w[i].w0 && j < first) first = j;
    }
    return first;
  }
  /* a pattern: the clocks it holds, per memory, modulo its period */
  const uint32_t pl = c->pL;
  if (pl == 0 || pl > SA1_SLEEP_PL) return 0;   /* not analyzed: held from the start */
  uint64_t bm[4][SA1_SLEEP_PL / 64];
  memset(bm, 0, sizeof bm);
  uint32_t off = 0;
  for (uint32_t k = 0; k < c->pn; k++) {
    const uint32_t len = c->pl[k], m = c->pm[k];
    const uint32_t from = len <= 4 ? 0 : m == SA1_MEM_IRAM ? len - 4 : 4;
    for (uint32_t t = off + from; t < off + len && t < pl; t++) bm[m & 3][t >> 6] |= 1ull << (t & 63);
    off += len;
  }
  const int64_t S = (int64_t)c->start, E = (int64_t)(lim < c->end ? lim : c->end);
  const unsigned period = pl / sleep_gcd(pl, (unsigned)(p % pl ? p % pl : pl));
  for (unsigned i = 0; i < nw; i++) {
    const int m = w[i].mem;
    if (!(c->pmask >> m & 1)) continue;
    const int64_t wd = w[i].w1 - w[i].w0;
    /* the iterations whose window meets [S, E): B + jP + w1 > S and B + jP + w0 < E */
    int64_t j0 = sleep_floor_div(S - B - w[i].w1, P) + 1;
    if (j0 < 0) j0 = 0;
    for (unsigned n = 0; n < period; n++) {
      const int64_t j = j0 + n;
      if (j > jmax || j >= first || B + j * P + w[i].w0 >= E) break;
      if (*work == 0) { if (j < first) first = j; break; }
      (*work)--;
      if (sleep_bits_any(bm[m], pl, B + j * P + w[i].w0 - S, wd)) { first = j; break; }
    }
  }
  return first;
}

/* At the loop's head visit `v` (the period began at `u`): the clock the last iteration that can be skipped ends at (the iterations
 * from the visit on, whole ones, none held by an entry of the log), 0 when none, or when it is not known. `cap` is the clock the
 * skipped iterations must end by (target, timer). */
static uint64_t loop_sleep_lim(Sa1 *sa1, const Sa1LoopVisit *u, const Sa1LoopVisit *v, uint64_t p, int64_t back, int64_t fwd, uint64_t cap) {
  s_sl_last = 0;
  const Sa1Loop *L = &sa1->loop;
  Sa1SleepWin w[SA1_SLEEP_WINS];
  const unsigned nw = sleep_windows(L, u, v, p, back, fwd, w);
  if (!nw) { s_sl_why[1]++; return 0; }
  int64_t wmin = 0, wmax = 0;
  for (unsigned i = 0; i < nw; i++) { if (w[i].w0 < wmin) wmin = w[i].w0; if (w[i].w1 > wmax) wmax = w[i].w1; }
  const uint64_t base = u->clock, w0 = base > (uint64_t)-wmin ? base - (uint64_t)-wmin : 0;
  /* the stretch the log is complete in (no hole, no anticipated cycle, not past the frontier) from the first window on */
  const uint64_t hard = loop_quiet_until(sa1, w0, 0u, UINT64_MAX);
  if (!hard) { s_sl_why[2]++; return 0; }
  if (hard < base + (uint64_t)wmax + p) { s_sl_why[3]++; return 0; }
  /* an S-CPU wait is answered from the wait, not from entries */
  for (uint32_t i = sa1->idle_count, n = 0; i > 0 && n < SA1_IDLE_SPANS; --i, ++n) {
    const Sa1IdleSpan *s = &sa1->idle[(i - 1) % SA1_IDLE_SPANS];
    if (s->end > w0 && s->start < hard) { s_sl_why[4]++; return 0; }
  }
  /* iterations j = 1..jmax are the skipped ones: the last window must end by `hard` and the iteration by `cap` */
  int64_t jmax = (int64_t)((hard - base - (uint64_t)wmax) / p);
  if (cap >= base + 2 * p) { const int64_t jc = (int64_t)((cap - base) / p) - 1; if (jc < jmax) jmax = jc; } else { s_sl_why[5]++; return 0; }   /* iteration j ends at base + (j + 1) p */
  if (jmax < 1) { s_sl_why[5]++; return 0; }
  const uint32_t n = sa1->cpu_ring_count, first = sa1->cpu_ring_first;
  uint32_t lo = first, hi = n;
  while (lo < hi) { const uint32_t mid = lo + (hi - lo) / 2; if (RING(mid)->end + SA1_CPU_RING_SKEW > w0) hi = mid; else lo = mid + 1; }
  uint32_t a = lo;
  int64_t conflict = INT64_MAX;
  unsigned work = SA1_SLEEP_WORK;
  const uint64_t last_clock = base + (uint64_t)jmax * p + (uint64_t)wmax;   /* the last clock any window reaches */
  for (uint32_t i = a; i < n; i++) {
    const Sa1CpuCycle *c = RING(i);
    if (c->start >= last_clock) break;
    if (!(c->pmask & 0xeu)) continue;   /* on no shared memory */
    const int64_t j = sleep_entry_first(c, c->end, base, p, w, nw, jmax, &work);
    if (j < conflict) conflict = j;
    if (conflict <= 0) { s_sl_why[6]++; s_sl_last = 6; return 0; }   /* the verified iteration itself was held: its timing is not the base one */
  }
  /* iterations 1..conflict-1 are free; the conflicting one is run by the model */
  const int64_t free_to = conflict == INT64_MAX ? jmax : (conflict - 1 < jmax ? conflict - 1 : jmax);
  if (free_to < 1) { s_sl_why[7]++; return 0; }
  s_sl_why[8]++;
  return base + (uint64_t)(free_to + 1) * p;   /* the clock the last skipped iteration ends at */
}

/* The state at visit `vi` equals the ones `m` and `2m` visits before: skip whole periods ahead if the log, the timer
 * and `target` allow. */
static int loop_skip(Sa1 *sa1, uint32_t vi, uint32_t m, uint64_t target) {
  Sa1Loop *L = &sa1->loop;
  const Sa1LoopVisit *v = &L->visit[vi % SA1_LOOP_VISITS], *u = &L->visit[(vi - m) % SA1_LOOP_VISITS];
  const uint64_t t = v->clock, p = t - u->clock, ninstr = v->instructions - u->instructions;
  if (!p || v->rec - u->rec != ninstr || ninstr > SA1_LOOP_RECS) return 0;
  if (g_sa1_p0 & 1u) p0_loop_detected(sa1, u->rec, v->rec);
  const bool stats = loop_stat_on();
  if (stats) s_loop_stat.tries++;
  /* The last skipped iteration ends at least a period and a few cycles before the target: the one the target falls in is
   * run by the model, with one before it. A longer period only reaches less far. */
  uint64_t lim = target > p + SA1_LOOP_TAIL ? target - p - SA1_LOOP_TAIL : 0;
  const uint64_t tm = timer_clocks_to_match(sa1);
  if (!tm) { g_p0_why = P0_V_TIMER0; return -1; }
  if (tm != UINT64_MAX) {   /* no match in the skipped stretch, nor in the iteration after it */
    const uint64_t room = tm > p + 8 ? tm - p - 8 : 0;
    if (t + room < lim) lim = t + room;
  }
  int regime = 0;
  if (sa1_timing() == SA1_TIMING_ACCURATE) {
    /* The log is looked at over [t' - back, t'' + fwd] for an iteration from t' to t'': the ROM controller's times (in
     * the key, relative to the visit) say how far back, and no lookup reaches past the end of the instruction making it. */
    const Sa1LoopKey *k = &v->key;
    int64_t lo = 0, hi = 0;
    if (k->cur_valid) { if (k->cur_start < lo) lo = k->cur_start; if (k->cur_ready > hi) hi = k->cur_ready; }
    if (k->next_valid) { if (k->next_start < lo) lo = k->next_start; if (k->next_start > hi) hi = k->next_start; }
    if (k->branch && k->branch_read < lo) lo = k->branch_read;
    const uint64_t back = SA1_LOOP_MARGIN + (uint64_t)-lo, fwd = SA1_LOOP_MARGIN + (uint64_t)hi;
    const uint64_t w0 = t > p + back ? t - p - back : 0;
    bool retry = false;
    uint64_t env = loop_env_until(sa1, w0, p, lim + fwd, &retry, &regime);
    if (!env && !retry) {   /* the S-CPU runs, but not on anything the loop looks at */
      unsigned mem = 0;
      for (uint32_t i = 0; i < m; i++) mem |= L->visit[(vi - i) % SA1_LOOP_VISITS].mem;
      env = loop_quiet_until(sa1, w0, mem ? mem : 0xeu, lim + fwd);
      if (env) regime = 4;
    }
    if (!env && !retry) {   /* entries on what the loop looks at, none in a window of the iterations: sleep to the first that is */
      uint64_t sl = 0;
      if (L->sleep_backoff) L->sleep_backoff--;
      else {
        sl = loop_sleep_lim(sa1, u, v, p, (int64_t)back, (int64_t)fwd, lim);
        if (!sl && s_sl_last == 6) L->sleep_backoff = 31;   /* the same S-CPU entry holds the window for a while: do not look again at once */
      }
      if (stats) { s_loop_stat.sleep_tries++; if (sl) s_loop_stat.sleep_ok++; }
      if (sl) { env = sl + fwd; regime = 4; }
    }
    if (stats && !env) {   /* how many of them had no S-CPU cycle on ROM, I-RAM or BW-RAM in the window (not used) */
      s_loop_stat.no_env++;
      bool shared = false;
      for (uint32_t i = sa1->cpu_ring_count; i > sa1->cpu_ring_first && !shared; --i) {
        const Sa1CpuCycle *c = RING(i - 1);
        if (c->end + SA1_CPU_RING_SKEW <= w0) break;
        shared = c->end > w0 && c->start < lim + fwd && c->memory != SA1_MEM_OTHER;
      }
      if (!shared) s_loop_stat.no_env_quiet++;
    }
    if (!env) { g_p0_why = P0_V_NOENV; return retry ? 0 : -1; }
    if (env <= fwd) { g_p0_why = P0_V_ENVSHORT; return -1; }
    if (env - fwd < lim) lim = env - fwd;
  }
  if (lim <= t + p) { if (stats) s_loop_stat.no_room++; g_p0_why = P0_V_NOROOM; return -1; }
  const uint64_t k = (lim - t) / p, span = k * p;
  uint64_t cycles = 0;
  for (uint32_t r = u->rec; r != v->rec; r++) {
    const Sa1LoopRec *rec = &L->rec[r % SA1_LOOP_RECS];
    interp816_tally_skipped(rec->pc, rec->cycles, k);
    cycles += rec->clocks / SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  }
  interp816_account_n(INTERP816_DOMAIN_SA1, cycles * k, ninstr * k);
  sa1->master_clock += span;
  sa1->instructions += k * ninstr;
  g_why_skip[0] += k * ninstr;
  if (sa1->fetch.current.valid) { sa1->fetch.current.start += span; sa1->fetch.current.ready += span; }
  if (sa1->fetch.next.valid) sa1->fetch.next.start += span;
  if (sa1->fetch.branch) sa1->fetch.branch_read += span;
  timer_skip(sa1, span);
  if (stats) { s_loop_stat.by_regime[regime] += span; s_loop_stat.skips++; s_loop_stat.clocks += span; s_loop_stat.instructions += k * ninstr; }
  if (g_sa1_p0 & 1u) p0_loop_skipped(sa1, u->rec, v->rec, k, span);
  if (g_sa1_p0 & 2u) p0_trace_skipped((uint32_t)ninstr, k, p);
  sa1->loop_skips++;
  sa1->loop_clocks += span;
  s_ls_sleeps++;
  s_ls_iters += k;
  /* The visits kept go on as if the periods had been run: the machine is at a state like the latest visit's, `span` later. */
  for (uint32_t i = L->visits > SA1_LOOP_VISITS ? L->visits - SA1_LOOP_VISITS : 0; i < L->visits; i++) {
    L->visit[i % SA1_LOOP_VISITS].clock += span;
    L->visit[i % SA1_LOOP_VISITS].instructions += k * ninstr;
  }
  L->last_visit_ins += k * ninstr;
  return 1;
}

/* At head visit `vi`: whether the machine repeats exactly (the state, with the ROM controller's times, equal to the ones m and 2m
 * visits before, for some m) and the log and the target allow skipping whole periods (loop_skip). 1: skipped. */
static int loop_try_skip(Sa1 *sa1, uint32_t vi, uint64_t target, int *p0o) {
  Sa1Loop *L = &sa1->loop;
  const Sa1LoopVisit *v = &L->visit[vi % SA1_LOOP_VISITS];
  for (uint32_t m = 1; !sa1->noclosed && m <= SA1_LOOP_MAXM && 2 * m <= vi; m++) {
    const Sa1LoopVisit *u = &L->visit[(vi - m) % SA1_LOOP_VISITS], *w = &L->visit[(vi - 2 * m) % SA1_LOOP_VISITS];
    if (v->clock - u->clock != u->clock - w->clock || v->instructions - u->instructions != u->instructions - w->instructions) continue;
    if (memcmp(&v->key, &u->key, sizeof v->key) || memcmp(&u->key, &w->key, sizeof v->key)) continue;
    if (v->rec - u->rec <= SA1_LOOP_RECS / 2) {
      L->cert = true;
      L->cert_vi = vi; L->cert_m = m; L->cert_base = u->rec; L->cert_len = v->rec - u->rec; L->cert_i = 0;
    }
    const int made = loop_skip(sa1, vi, m, target);
    *p0o = made > 0 ? P0_V_SKIPPED : made < 0 ? g_p0_why : P0_V_RETRY;
    if (made > 0) return 1;
    if (made < 0) break;
  }
  return 0;
}

/* Whether the SA-1, run to the S-CPU's clock `T` now, would end in a state the S-CPU cannot tell from the present one: it is
 * in a loop whose period was seen to repeat (the registers, the interrupt state and the open bus equal at the head visits one
 * and two periods apart, no write by the SA-1, none by the S-CPU to what the loop read), the loop does not end before `T` (the
 * timer has no match in the stretch; a write by the S-CPU to the loop's data, or to a register, first catches the SA-1 up)
 * and nothing else runs (no DMA). The log does not matter: it decides how long each iteration takes, not what the iteration
 * does, and the run to `T` happens later on the log as it stands then, which is what the earlier calls would have made.
 * An observer of what such a loop does not change (the interrupt line, I-RAM and BW-RAM bytes) is answered at once. */
static uint64_t s_cert_ok, s_cert_no;
static bool loop_cert(Sa1 *sa1, uint64_t T) {
  const Sa1Loop *L = &sa1->loop;
  bool ok = L->cert && sa1_timing() != SA1_TIMING_HYBRID && !sa1->eager && !sa1->dma.kind && !sa1->dma.active && !sa1->observer &&
            !g_tier2_capture_active && !sa1->step.asleep && !sa1->io.sa1_reset && !sa1->io.sa1_ready && !sa1->cpu->waiting &&
            !sa1->cpu->stopped && T > sa1->master_clock;
  if (ok) {
    const uint64_t tm = timer_clocks_to_match(sa1);   /* an instruction that starts before T may end a little after it */
    ok = tm == UINT64_MAX || tm > (T - sa1->master_clock) + SA1_CERT_SLACK;
  }
  if (ok) s_cert_ok++; else s_cert_no++;
  return ok;
}

/* The registers, interrupt state and open bus of two head visits (not the ROM controller's times, which only say how long). */
static inline bool key_core_equal(const Sa1LoopKey *x, const Sa1LoopKey *y) {
  return x->a == y->a && x->x == y->x && x->y == y->y && x->sp == y->sp && x->pc == y->pc && x->dp == y->dp && x->flags == y->flags &&
         x->k == y->k && x->db == y->db && x->pending == y->pending && x->pending_polled == y->pending_polled &&
         x->open_bus == y->open_bus && x->nmi_source == y->nmi_source && x->irq_source == y->irq_source && x->io_flags == y->io_flags;
}

/* Iteration replay: a loop whose registers, instructions and cycles (the template: addresses and kinds of every bus and internal
 * cycle) repeat over two periods does the same each iteration whatever the S-CPU does; only how long each cycle takes depends
 * on who holds the memory, which is the ownership timeline's answer (cpu_busy_until through access_cycles_at). So an iteration
 * is run from the template: each cycle's length asked of the same timing functions the instruction would have asked, in the same
 * order, with the ROM controller moved on the same way, but without running the 65816 or the bus. It stops before the first
 * iteration that would end at or after `target` (the real model stops inside an access there), or reach a timer match.
 * Not replayed: interrupt entries, DMA, writes (they reset the history), anything made without a template. The registers, the
 * flags and the memory are what they were at the head (nothing in the loop writes), the ROM controller, the clock, the
 * instruction count, the timer, the statistics and the trace hash are where stepping would have put them. */
static void p0_trace_replay(uint32_t ninstr, const uint64_t *starts, const uint64_t *ends);
static int loop_replay(Sa1 *sa1, uint32_t vi, uint64_t target) {
  Sa1Loop *L = &sa1->loop;
  if (sa1->noreplay || sa1_timing() != SA1_TIMING_ACCURATE || sa1->dma.kind) return 0;
  const Sa1LoopVisit *v = &L->visit[vi % SA1_LOOP_VISITS];
  const Sa1LoopKey *kv = &v->key;
  if (kv->irq_source || kv->nmi_source || kv->pending || !kv->pending_polled) return 0;
  uint32_t m = 0, ninstr = 0;
  const Sa1LoopVisit *u = NULL, *w = NULL;
  for (uint32_t mm = 1; mm <= 4 && 2 * mm <= vi; mm++) {
    const Sa1LoopVisit *uu = &L->visit[(vi - mm) % SA1_LOOP_VISITS], *ww = &L->visit[(vi - 2 * mm) % SA1_LOOP_VISITS];
    const uint64_t n = v->instructions - uu->instructions;
    if (!n || n > SA1_REPLAY_MAXI || n != uu->instructions - ww->instructions || v->rec - uu->rec != n || uu->rec - ww->rec != n) continue;
    if (!key_core_equal(&v->key, &uu->key) || !key_core_equal(&uu->key, &ww->key)) continue;
    m = mm; ninstr = (uint32_t)n; u = uu; w = ww;
    break;
  }
  if (!m) return 0;
  const uint64_t clock0 = sa1->master_clock;
  if (clock0 + (v->clock - u->clock) + 16 >= target) return 0;   /* not even one more iteration like the last fits */
  const uint64_t tm = timer_clocks_to_match(sa1);
  if (!tm) return 0;
  /* the template: the period's instructions, the same twice in a row, each with its cycles */
  uint32_t pc[SA1_REPLAY_MAXI], e0[SA1_REPLAY_MAXI + 1];
  uint8_t flags[SA1_REPLAY_MAXI], nev[SA1_REPLAY_MAXI], cyc[SA1_REPLAY_MAXI];
  const Sa1LoopKey key0 = v->key;   /* the ring of visits is written over as the run goes on */
  const uint64_t v_rec = v->rec, u_rec = u->rec;
  Sa1TplEv ev[SA1_REPLAY_MAXE];
  uint16_t eo[SA1_REPLAY_MAXE], el[SA1_REPLAY_MAXE];   /* where each cycle of the latest iteration started in its instruction, and its length */
  uint32_t total = 0;
  for (uint32_t i = 0; i < ninstr; i++) {
    const Sa1LoopRec *r = &L->rec[(u->rec + i) % SA1_LOOP_RECS], *q = &L->rec[(w->rec + i) % SA1_LOOP_RECS];
    if (!(r->flags & q->flags & SA1_REC_TPL) || r->pc != q->pc || r->flags != q->flags || r->nev != q->nev || total + r->nev > SA1_REPLAY_MAXE) return 0;
    if (L->ev_n - r->e0 > SA1_LOOP_EVS || L->ev_n - q->e0 > SA1_LOOP_EVS) return 0;
    for (uint32_t j = 0; j < r->nev; j++) {
      const Sa1TplEv a = L->evs[(r->e0 + j) % SA1_LOOP_EVS], b = L->evs[(q->e0 + j) % SA1_LOOP_EVS];
      if (a.a != b.a || a.k != b.k || a.k == 3) return 0;
      ev[total + j] = a;
    }
    pc[i] = r->pc; flags[i] = r->flags; nev[i] = r->nev; cyc[i] = r->cycles; e0[i] = total;
    total += r->nev;
  }
  e0[ninstr] = total;
  const uint64_t step = SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
  uint64_t clock = clock0, iters = 0, timer_done = clock0, rclocks = 0;
  uint64_t next_try = 0;   /* a refusal by the log or the timer is not asked again for a few iterations */
  uint64_t starts[SA1_REPLAY_MAXI], ends[SA1_REPLAY_MAXI], icl[SA1_REPLAY_MAXI] = {0};
  while (1) {
    const Sa1RomPrefetch saved = sa1->fetch;
    const uint64_t it0 = clock;
    for (uint32_t i = 0; i < ninstr; i++) {
      starts[i] = clock;
      uint64_t last = clock;
      for (uint32_t j = e0[i]; j < e0[i + 1]; j++) {
        last = clock;
        eo[j] = (uint16_t)(clock - starts[i]);
        clock += ev[j].k ? (uint64_t)access_cycles_at(sa1, ev[j].a, clock, ev[j].k == 2) * step : ev[j].a;
        el[j] = (uint16_t)(clock - last);
      }
      if (flags[i] & (SA1_REC_FLOW | SA1_REC_BRANCH)) { sa1->fetch.current.valid = false; sa1->fetch.next.valid = false; }
      if (flags[i] & SA1_REC_BRANCH) { sa1->fetch.branch = true; sa1->fetch.branch_read = last; }
      ends[i] = clock;
    }
    if (clock >= target || (tm != UINT64_MAX && clock - clock0 + 16 >= tm)) {   /* this iteration is the real model's */
      sa1->fetch = saved;
      sa1->loop_mem = 0;
      clock = it0;
      break;
    }
    /* committed: the statistics, the trace, the history as if stepped (a visit and the instructions' records) */
    for (uint32_t i = 0; i < ninstr; i++) icl[i] += ends[i] - starts[i];
    if (g_sa1_p0 & 2u) p0_trace_replay(ninstr, starts, ends);
    sa1->instructions += ninstr;
    g_why_skip[1] += ninstr;
    sa1->master_clock = clock;
    for (uint32_t i = 0; i < ninstr; i++) {
      Sa1LoopRec *r = &L->rec[L->rec_n++ % SA1_LOOP_RECS];
      r->pc = pc[i]; r->clocks = (uint16_t)(ends[i] - starts[i]); r->cycles = cyc[i];
      r->flags = flags[i]; r->nev = nev[i]; r->e0 = L->ev_n;
      for (uint32_t j = e0[i]; j < e0[i + 1]; j++) {
        L->evs[L->ev_n++ % SA1_LOOP_EVS] = ev[j];
        L->evs[(L->ev_n - 1) % SA1_LOOP_EVS].off = eo[j];
        L->evs[(L->ev_n - 1) % SA1_LOOP_EVS].len = el[j];
      }
    }
    {
      const uint32_t vn = L->visits++;
      Sa1LoopVisit *nv = &L->visit[vn % SA1_LOOP_VISITS];
      nv->clock = clock;
      nv->instructions = sa1->instructions;
      nv->mem = sa1->loop_mem;
      sa1->loop_mem = 0;
      nv->rec = L->rec_n;
      nv->key = key0;
      Sa1LoopKey *k = &nv->key;
      k->cur_valid = k->next_valid = k->branch = 0;
      k->cur_word = k->next_word = 0;
      k->cur_start = k->cur_ready = k->next_start = k->branch_read = 0;
      const Sa1RomPrefetch *f = &sa1->fetch;
      if (f->current.valid) { k->cur_valid = 1; k->cur_word = f->current.word; k->cur_start = (int64_t)(f->current.start - clock); k->cur_ready = (int64_t)(f->current.ready - clock); }
      if (f->next.valid) { k->next_valid = 1; k->next_word = f->next.word; k->next_start = (int64_t)(f->next.start - clock); }
      if (f->branch) { k->branch = 1; k->branch_read = (int64_t)(f->branch_read - clock); }
    }
    iters++;
    rclocks += clock - it0;
    /* the loop repeats exactly: whole periods in closed form where the log allows (an iteration is cheaper than skipping only
     * while it varies) */
    if (iters >= 8 && !sa1->noclosed && clock >= next_try) {
      int p0o = P0_V_WARM;
      timer_skip(sa1, clock - timer_done);
      timer_done = clock;
      if (loop_try_skip(sa1, L->visits - 1, target, &p0o)) { clock = sa1->master_clock; timer_done = clock; }
      if (p0o >= P0_V_TIMER0 && p0o != P0_V_RETRY) next_try = clock + 8 * (clock - it0);   /* the log or the timer refused (not: the machine did not repeat, or a longer period may fit) */
    }
  }
  if (!iters) return 0;
  sa1->master_clock = clock;
  uint64_t cycles = 0;
  for (uint32_t i = 0; i < ninstr; i++) {
    interp816_tally_skipped(pc[i], cyc[i], iters);
    cycles += icl[i] / step;
  }
  interp816_account_n(INTERP816_DOMAIN_SA1, cycles, (uint64_t)ninstr * iters);
  timer_skip(sa1, clock - timer_done);
  L->last_visit_ins = sa1->instructions;
  if (L->cert) {   /* the iterations replayed were the period's: the verification goes on from the last head visit */
    L->cert_vi = L->visits - 1; L->cert_base = L->rec_n - ninstr; L->cert_len = ninstr; L->cert_i = 0;
  }
  sa1->loop_mem = 0;
  if (g_sa1_p0 & 1u) p0_loop_skipped(sa1, (uint32_t)u_rec, (uint32_t)v_rec, iters, rclocks);
  sa1->replay_runs++;
  sa1->replay_iters += iters;
  sa1->replay_instr += iters * ninstr;
  sa1->replay_clocks += rclocks;
  return 1;
}

static void loop_visit(Sa1 *sa1, uint64_t target);
/* An instruction `pc0` just ran (`clocks` long, `cycles` of the 65816's) and left the program at `pc1`. */
static void loop_note(Sa1 *sa1, uint32_t pc0, uint32_t pc1, int cycles, uint32_t clocks, bool interrupt, uint64_t target) {
  Sa1Loop *L = &sa1->loop;
  Sa1LoopRec *r = &L->rec[L->rec_n++ % SA1_LOOP_RECS];
  r->pc = pc0;
  r->clocks = clocks > 0xffffu ? 0xffffu : (uint16_t)clocks;
  r->cycles = (uint8_t)cycles;
  r->flags = 0;
  r->nev = 0;
  if (L->head_valid && !interrupt && sa1->tpl_ok && sa1->step.count <= SA1_EVENT_LOG) {   /* the iteration template */
    r->flags = (uint8_t)(SA1_REC_TPL | (changes_flow(sa1->first_read) ? SA1_REC_FLOW : 0) | (ends_in_taken_branch(sa1, cycles) ? SA1_REC_BRANCH : 0));
    r->nev = sa1->step.count;
    r->e0 = L->ev_n;
    for (uint32_t i = 0; i < sa1->step.count; i++) {
      const uint16_t from = i ? sa1->step.end[i - 1] : 0;
      L->evs[L->ev_n++ % SA1_LOOP_EVS] = (Sa1TplEv){sa1->tpl_a[i], sa1->tpl_k[i], from, (uint16_t)(sa1->step.end[i] - from)};
    }
  }
  if (L->cert) {   /* the instruction is the period's next one, or the verification is gone */
    if (interrupt || L->cert_i >= L->cert_len || L->rec[(L->cert_base + L->cert_i) % SA1_LOOP_RECS].pc != pc0) L->cert = false;
    else L->cert_i++;
  }
  if (interrupt || sa1->writes != L->writes_seen || sa1->ext_writes != L->ext_seen) {
    if (g_sa1_p0 & 1u) p0_reset(interrupt ? P0_X_INTERRUPT : sa1->writes != L->writes_seen ? P0_X_SA1_WRITE : P0_X_SCPU_WRITE, L->visits);
    L->writes_seen = sa1->writes;
    L->ext_seen = sa1->ext_writes;
    loop_restart(L);
  }
  if (pc1 <= pc0 && ((pc1 ^ pc0) >> 16) == 0 && (!L->head_valid || (pc1 != L->head && sa1->instructions - L->last_visit_ins > 64))) {
    if (g_sa1_p0 & 1u) p0_reset(P0_X_NEW_HEAD, L->visits);
    L->head = pc1;
    L->head_valid = true;
    loop_restart(L);
    L->last_visit_ins = sa1->instructions;
  }
  if (!L->head_valid || pc1 != L->head) return;
  loop_visit(sa1, target);
}

/* The SA-1 is at the loop head after an instruction (the interpreter's loop_note, or the compiled tier's hand-off at a backward
 * flow into a wait-loop candidate, sa1_compiled.inc): record the visit and try to skip. */
static void loop_visit(Sa1 *sa1, uint64_t target) {
  Sa1Loop *L = &sa1->loop;
  const Interp816 *c = sa1->cpu;
  L->last_visit_ins = sa1->instructions;
  if (c->waiting || c->stopped || sa1->dma.kind || sa1->observer || g_tier2_capture_active || sa1->noskip) {
    if (g_sa1_p0 & 1u) p0_reset(P0_X_NOT_SKIPPABLE, L->visits);
    loop_restart(L);
    return;
  }
  const uint32_t vi = L->visits++;
  Sa1LoopVisit *v = &L->visit[vi % SA1_LOOP_VISITS];
  const uint64_t t = sa1->master_clock;
  v->clock = t;
  v->instructions = sa1->instructions;
  v->mem = sa1->loop_mem;
  sa1->loop_mem = 0;
  v->rec = L->rec_n;
  Sa1LoopKey *k = &v->key;
  memset(k, 0, sizeof *k);
  k->a = c->a; k->x = c->x; k->y = c->y; k->sp = c->sp; k->pc = c->pc; k->dp = c->dp; k->k = c->k; k->db = c->db;
  k->flags = (uint16_t)(c->c | c->z << 1 | c->v << 2 | c->n << 3 | c->i << 4 | c->d << 5 | c->xf << 6 | c->mf << 7 | c->e << 8 |
                        c->irqWanted << 9 | c->nmiWanted << 10);
  k->pending = sa1->step.pending;
  k->pending_polled = sa1->step.pending_polled;
  k->open_bus = sa1->open_bus;
  k->nmi_source = sa1->io.sa1_nmi_enable && sa1->io.sa1_nmi_flag;   /* what the next poll will see */
  k->irq_source = (sa1->io.timer_irq_enable && sa1->io.timer_irq_flag) || (sa1->io.dma_irq_enable && sa1->io.dma_irq_flag) ||
                  (sa1->io.sa1_irq_enable && sa1->io.sa1_irq_flag);
  k->io_flags = (uint8_t)(sa1->io.sa1_nmi_flag | sa1->io.dma_irq_flag << 1 | sa1->io.timer_irq_flag << 2 | sa1->io.sa1_irq_flag << 3 |
                          sa1->io.cpu_irq_flag << 4 | sa1->io.chdma_irq_flag << 5);   /* readable at $2300/$2301 */
  const Sa1RomPrefetch *f = &sa1->fetch;
  if (f->current.valid) { k->cur_valid = 1; k->cur_word = f->current.word; k->cur_start = (int64_t)(f->current.start - t); k->cur_ready = (int64_t)(f->current.ready - t); }
  if (f->next.valid) { k->next_valid = 1; k->next_word = f->next.word; k->next_start = (int64_t)(f->next.start - t); }
  if (f->branch) { k->branch = 1; k->branch_read = (int64_t)(f->branch_read - t); }
  if (loop_stat_on()) { s_loop_stat.visits++; s_loop_sa1 = sa1; }
  int p0o = P0_V_WARM;
  L->cert = false;
  if (loop_try_skip(sa1, vi, target, &p0o)) { if (g_sa1_p0 & 1u) p0_visit(p0o); return; }
  if (!L->cert) {   /* no full period (timing included): the registers alone repeating is enough to know what the loop does */
    for (uint32_t m = 1; m <= 4 && 2 * m <= vi; m++) {
      const Sa1LoopVisit *u = &L->visit[(vi - m) % SA1_LOOP_VISITS], *w = &L->visit[(vi - 2 * m) % SA1_LOOP_VISITS];
      if (v->instructions - u->instructions != u->instructions - w->instructions || v->rec - u->rec > SA1_LOOP_RECS / 2) continue;
      if (!key_core_equal(&v->key, &u->key) || !key_core_equal(&u->key, &w->key)) continue;
      L->cert = true;
      L->cert_vi = vi; L->cert_m = m; L->cert_base = u->rec; L->cert_len = v->rec - u->rec; L->cert_i = 0;
      break;
    }
  }
  if (vi >= 2 && !(g_sa1_p0 & 4u)) loop_replay(sa1, vi, target);
  if (g_sa1_p0 & 1u) p0_visit(p0o);
}

/* RAM probe: where an SA-1 pc lives, if in I-RAM or BW-RAM */
static bool __attribute__((unused)) rp_sa1_loc(const Sa1 *sa1, uint32_t pc, int *space, uint32_t *off) {
  const uint8_t bank = (uint8_t)(pc >> 16), canon = bank & 0x7f; const uint16_t lo = (uint16_t)pc;
  if (canon < 0x40 && (lo < 0x800 || (lo >= 0x3000 && lo < 0x3800))) { *space = RP_IRAM; *off = lo & 0x7ffu; return true; }
  if (!sa1->bwram || !sa1->bwram_size) return false;
  if (canon < 0x40 && lo >= 0x6000 && lo < 0x8000) { *space = RP_BWRAM; *off = mirror_offset((uint32_t)sa1->io.sa1_bwram_page * 0x2000u + (lo & 0x1fffu), sa1->bwram_size); return true; }
  if (bank >= 0x40 && bank < 0x50) { *space = RP_BWRAM; *off = mirror_offset(((uint32_t)(bank - 0x40) << 16) | lo, sa1->bwram_size); return true; }
  return false;
}
static void __attribute__((unused)) rp_sa1_commit(const Sa1 *sa1, uint32_t pc, uint8_t mx, uint32_t clocks) {
  int sp; uint32_t off;
  if (!rp_sa1_loc(sa1, pc, &sp, &off)) { rp_sa1_other(clocks, pc); return; }
  uint8_t b[4];
  for (unsigned i = 0; i < 4; i++) b[i] = sp == RP_IRAM ? sa1->iram[(off + i) & 0x7ff] : sa1->bwram[mirror_offset(off + i, sa1->bwram_size)];
  rp_sa1_mem((uint8_t *)sa1->iram, SA1_IRAM_SIZE, sa1->bwram, sa1->bwram_size);
  rp_sa1_end(sp, off, b, (mx >> 1) & 1, mx & 1, clocks, pc);
}
#include "sa1_p0.h"

#include "sa1_edge_trace.h"

/* The end of a step that made its instruction (or interrupt entry): everything after the opcode ran. Shared by the
 * interpreter (sa1_step) and by compiled instructions (sa1_compiled.inc), so the two tiers leave the same state at every
 * instruction edge (rule 1; designs/sa1-compile.md). `i_before`: the I flag at the instruction's start. */
static SA1_INLINE void sa1_step_end(Sa1 *sa1, bool interrupt, int cycles, uint32_t capture_pc, uint8_t capture_mx,
                                    uint8_t capture_e, uint64_t master_clock, bool i_before) {
    if (cycles < 1) cycles = 1;
    check_cycles(sa1, interrupt, cycles);
    /* Poll for the next instruction at this one's last cycle, with the I flag
     * as it was then (CLI, SEI, PLP, REP and SEP change it after the poll; an
     * interrupt entry does not poll). */
    if (interrupt) {
      sa1->step.pending = 0;
      sa1->step.pending_polled = true;
    } else if (sa1->ev_last_start < master_clock) {
      if (sa1->dma.active) dma_advance(sa1, sa1->ev_last_start);
      uint8_t op = sa1->first_read;
      bool i = (op == 0x58 || op == 0x78 || op == 0x28 || op == 0xc2 || op == 0xe2)
             ? i_before : sa1->cpu->i;
      sa1->step.pending = poll_interrupt(sa1, i);
      sa1->step.pending_polled = true;
    } else {
      sa1->step.pending_polled = false;
    }
    if (!sa1->ev_resumed) sa1->fetch = sa1->step.fetch_resume;
    if (sa1_timing() == SA1_TIMING_ACCURATE) {
      /* The ROM controller reads the target of a jump, call, return, interrupt or taken
       * branch again, even a word it holds (hardware: a jump to the next instruction costs as
       * much as any other); a taken branch reads it from its last cycle on. */
      const bool branch = !interrupt && ends_in_taken_branch(sa1, cycles);
      if (interrupt || branch || changes_flow(sa1->first_read)) {
        sa1->fetch.current.valid = false;
        sa1->fetch.next.valid = false;
      }
      if (branch) {
        sa1->fetch.branch = true;
        sa1->fetch.branch_read = sa1->ev_last_start;
      }
    } else if (ends_in_rom_jump(sa1, interrupt, cycles)) {
      sa1_event(sa1, access_cycles(sa1, ((uint32_t)sa1->cpu->k << 16) | sa1->cpu->pc, sa1->ev_clock), false);
    }
    sa1->step.partial = false;
    if (g_tier2_capture_active)
      tier2_capture_cpu_instruction(1, capture_pc, capture_mx, capture_e, (unsigned)cycles);
    uint32_t clocks = (uint32_t)(sa1->ev_clock - sa1->step.start);
    sa1->master_clock = sa1->ev_clock;
    if (sa1->dma.kind && !sa1->dma.active && sa1->master_clock >= sa1->dma.end) dma_retire(sa1);
    timer_advance(sa1, clocks);
    interp816_account(INTERP816_DOMAIN_SA1,
                      clocks / SA1_MASTER_CLOCKS_PER_CPU_CYCLE);
    sa1->instructions++;
    sa1->interrupt_vector_kind = 0;
    if (g_sa1_p0) p0_commit(sa1, capture_pc, capture_mx, capture_e, interrupt, cycles, clocks, master_clock);
    if (__builtin_expect(g_rp_on, 0)) rp_sa1_commit(sa1, capture_pc, capture_e ? 3 : capture_mx, clocks);
    loop_note(sa1, capture_pc, ((uint32_t)sa1->cpu->k << 16) | sa1->cpu->pc, cycles, clocks, interrupt, master_clock);
  if (__builtin_expect(g_sa1_edge_trace != NULL, 0)) sa1_edge_trace_line(sa1, capture_pc);
}

/* One step of the timed models: an instruction, or an idle cycle, brought to `master_clock` at most. True: the sync ends
 * here (an access reached the clock; the instruction is rewound). The body is a do-while(0), so `continue` ends the step. */
static bool sa1_step(Sa1 *sa1, uint64_t master_clock);
static bool sa1_step_for_why(Sa1 *sa1, uint64_t master_clock);
static SA1_INLINE bool sa1_step_raw(Sa1 *sa1, uint64_t master_clock) {
  do {
    if (!sa1->step.partial && (sa1->io.sa1_reset || sa1->io.sa1_ready)) {
      if (g_sa1_p0) p0.held_clocks += SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
      sa1->master_clock += SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
      timer_advance(sa1, SA1_MASTER_CLOCKS_PER_CPU_CYCLE);
      continue;
    }
    if (!sa1->step.partial) {
      /* A DMA's bytes up to the next instruction (or WAI cycle): it polls the end interrupt. */
      if (sa1->dma.active) dma_advance(sa1, sa1->master_clock);
      sa1_request_interrupt(sa1);
      if (!sa1->cpu->waiting && !sa1->cpu->stopped) {
        /* As the 65816 (bsnes' lastCycle): the interrupt was polled at the
         * start of the previous instruction's last cycle; one raised later
         * waits for the next instruction. A WAI wakes as before. */
        if (!sa1->step.pending_polled)
          sa1->step.pending = poll_interrupt(sa1, sa1->cpu->i);
        sa1->cpu->nmiWanted = sa1->step.pending != 0;  /* taken whatever I is now */
        sa1->cpu->irqWanted = false;
        sa1->interrupt_vector_kind = sa1->step.pending;
      }
      const Interp816 *c = sa1->cpu;
      sa1->step.interrupt = !c->stopped && (c->nmiWanted || (!c->i && c->irqWanted));
      sa1->step.asleep = c->stopped || (c->waiting && !c->nmiWanted && !c->irqWanted);
      sa1->step.vector_kind = sa1->interrupt_vector_kind;
      sa1->step.start = sa1->master_clock;
      sa1->step.count = 0;
      sa1->tpl_ok = true;
      sa1->step.snapshot = *sa1->cpu;
      /* An interrupt entry does not take the branch target read before it (capture). */
      if (sa1->step.interrupt) sa1->fetch.branch = false;
      sa1->step.fetch = sa1->step.fetch_resume = sa1->fetch;
      if (g_sa1_p0) p0.imask = 0;
      if (sa1->observer) observe_instruction(sa1);
    }
    sa1->interrupt_vector_kind = sa1->step.vector_kind;
    if (sa1->step.asleep) {   /* WAI / STP: one idle cycle at a time */
      if (g_sa1_p0) p0.idle_clocks += SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
      sa1->master_clock += SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
      timer_advance(sa1, SA1_MASTER_CLOCKS_PER_CPU_CYCLE);
      continue;
    }
    sa1->ev_index = 0;
    sa1->ev_events = 0;
    sa1->ev_clock = sa1->step.start;
    sa1->ev_target = master_clock;
    sa1->ev_stopped = false;
    sa1->first_read_seen = false;
    bool interrupt = sa1->step.interrupt;
    uint32_t capture_pc = ((uint32_t)sa1->cpu->k << 16) | sa1->cpu->pc;
    uint8_t capture_mx = ((uint8_t)sa1->cpu->mf << 1) | (uint8_t)sa1->cpu->xf;
    uint8_t capture_e = sa1->cpu->e;
    if (__builtin_expect(g_rp_on, 0)) rp_sa1_begin();
#if SNESRECOMP_LOG_CHECK || SNESRECOMP_TRACE
    g_rct_sa1_pc = capture_pc;   /* RAM write log: the SA-1 writer pc */
#endif
    sa1->ev_resumed = false;
    sa1->ev_running = true;
    /* The entry's first two cycles, the read of the program counter's byte and an internal cycle, are made by interp816
     * (sa1_bus_read, sa1_idle). */
    sa1->entry_read = interrupt;
    int cycles = interp816_runOpcode(sa1->cpu);
    sa1->entry_read = false;
    sa1->ev_running = false;
    if (sa1->ev_stopped) {
      /* Reached the S-CPU's clock: rewind to the instruction's start and
       * finish it at a later sync. A DMA runs up to the access not made. */
      *sa1->cpu = sa1->step.snapshot;
      if (sa1->ev_resumed) sa1->step.fetch_resume = sa1->fetch;
      sa1->step.partial = true;
      if (sa1->dma.active) dma_advance(sa1, sa1->ev_clock < master_clock ? sa1->ev_clock : master_clock);
      return true;
    }
    sa1_step_end(sa1, interrupt, cycles, capture_pc, capture_mx, capture_e, master_clock, sa1->step.snapshot.i);
  } while (0);
  return false;
}

/* The same step, in a function of its own per class of the instruction, so that a profiler attributes the host cost of
 * the instructions in wait loops apart from the others (SNESRECOMP_SA1_P0_SPLIT with SNESRECOMP_SA1_P0_LOOPPCS). */
#if defined(__GNUC__) || defined(__clang__)
#define SA1_P0_NOINLINE __attribute__((noinline))
#else
#define SA1_P0_NOINLINE
#endif
#define SA1_P0_STEP(name) SA1_P0_NOINLINE static bool name(Sa1 *sa1, uint64_t t) { return sa1_step(sa1, t); }
SA1_P0_STEP(p0_step_work)
SA1_P0_STEP(p0_step_detected_loop)
SA1_P0_STEP(p0_step_skipped_loop)

#include "sa1_compiled.inc"

/* sa1_step with the WHY accounting of what the interpreter made (sa1_compiled.inc) */
static bool sa1_step(Sa1 *sa1, uint64_t master_clock) {
  if (__builtin_expect(g_why_on, 0)) return sa1c_why_step(sa1, master_clock);
  return sa1_step_raw(sa1, master_clock);
}
static bool sa1_step_for_why(Sa1 *sa1, uint64_t master_clock) { return sa1_step_raw(sa1, master_clock); }

/* The timed models (accurate, fast). */
static void sa1_sync_timed_impl(Sa1 *sa1, uint64_t master_clock) {
  const uint64_t p0_begin = g_sa1_p0 ? p0_sync_begin() : 0;
  while (sa1->master_clock < master_clock) {
    bool stop;
    if (g_why_on) g_why_stop = 0;
    if (sa1->comp) {   /* compiled instructions up to the target; the interpreter makes the one that cannot be (rule 2: any edge switches) */
      sa1c_run_to(sa1, master_clock);
      if (sa1->master_clock >= master_clock || sa1->run_stopped) break;
    }
    if (__builtin_expect(g_sa1_p0 & 4u, 0)) {
      const int cls = (sa1->step.partial || sa1->step.asleep || sa1->io.sa1_reset || sa1->io.sa1_ready) ? 0 : p0_split_class(sa1);
      stop = cls == P0_CLS_SKIPPED ? p0_step_skipped_loop(sa1, master_clock)
           : cls == P0_CLS_DETECTED ? p0_step_detected_loop(sa1, master_clock) : p0_step_work(sa1, master_clock);
    } else {
      stop = sa1_step(sa1, master_clock);
    }
    if (stop) { if (g_sa1_p0) p0_sync_end(p0_begin); return; }
    if (__builtin_expect(sa1->run_stopped, 0)) { if (g_sa1_p0) p0_sync_end(p0_begin); return; }   /* sa1_run_until: the instruction boundary at/after the stop condition */
  }
  if (sa1->dma.active) dma_advance(sa1, master_clock);
  if (g_sa1_p0) p0_sync_end(p0_begin);
}

static void sa1c_why_run(Sa1 *sa1, uint64_t clk0, uint64_t target, uint8_t why, uint64_t ins0, uint64_t cins0);
static uint64_t sa1c_why_cins(const Sa1 *sa1);
static void sa1_sync_timed(Sa1 *sa1, uint64_t master_clock) {
  if (__builtin_expect(g_why_on, 0)) {
    const uint64_t clk0 = sa1->master_clock, ins0 = sa1->instructions, cins0 = sa1c_why_cins(sa1);
    const uint8_t why = s_cu_why;
    s_cu_why = 0;
    sa1_sync_timed_impl(sa1, master_clock);
    sa1c_why_run(sa1, clk0, master_clock, why, ins0, cins0);
    return;
  }
  sa1_sync_timed_impl(sa1, master_clock);
}

static void sa1_sync_now_raw(Sa1 *sa1, uint64_t master_clock) {
  if (!sa1) return;
  if (master_clock > sa1->sync_clock) sa1->sync_clock = master_clock;
  if (master_clock <= sa1->master_clock) {
    /* The SA-1 is past this clock; a DMA catches up to it. */
    if (sa1->dma.active && !sa1->step.partial) dma_advance(sa1, master_clock);
    return;
  }
  if (sa1_timing() != SA1_TIMING_HYBRID) {
    sa1_sync_timed(sa1, master_clock);
    return;
  }
  while (sa1->master_clock < master_clock) {
    if (sa1->io.sa1_reset || sa1->io.sa1_ready) {
      sa1->master_clock += SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
      timer_advance(sa1, SA1_MASTER_CLOCKS_PER_CPU_CYCLE);
      continue;
    }
    sa1_request_interrupt(sa1);
    sa1->extra_cycles = 0;
    if (sa1->observer) observe_instruction(sa1);
    uint32_t capture_pc = ((uint32_t)sa1->cpu->k << 16) | sa1->cpu->pc;
    uint8_t capture_mx = ((uint8_t)sa1->cpu->mf << 1) | (uint8_t)sa1->cpu->xf;
    uint8_t capture_e = sa1->cpu->e;
    {
      const Interp816 *c = sa1->cpu;
      sa1->entry_read = !c->stopped && (c->nmiWanted || (!c->i && c->irqWanted));
    }
    int cycles = interp816_runOpcode(sa1->cpu);
    sa1->entry_read = false;
    if (cycles < 1) cycles = 1;
    if (g_tier2_capture_active)
      tier2_capture_cpu_instruction(1, capture_pc, capture_mx, capture_e, (unsigned)cycles);
    uint32_t clocks =
        ((uint32_t)cycles + sa1->extra_cycles) *
        SA1_MASTER_CLOCKS_PER_CPU_CYCLE;
    sa1->master_clock += clocks;
    timer_advance(sa1, clocks);
    interp816_account(INTERP816_DOMAIN_SA1,
                      (uint64_t)cycles + sa1->extra_cycles);
    sa1->instructions++;
    sa1->interrupt_vector_kind = 0;
  }
}

/* The SA-1 at `master_clock`: the S-CPU's value entries are applied in order, each when the SA-1 has run to the clock it was written at
 * (what a catch-up before the write did). */
static void sa1_sync_now(Sa1 *sa1, uint64_t master_clock) {
  if (!sa1) return;
  while (sa1->wq_count) {
    const Sa1QWrite w = sa1->wq[sa1->wq_head];
    sa1->wq_head = (sa1->wq_head + 1) % SA1_Q_CAP; sa1->wq_count--;
    sa1->open_bus = w.data;   /* the catch-up before the write ran with the value on the bus */
    sa1_sync_now_raw(sa1, w.time);
    sa1_wq_apply(sa1, &w);
  }
  sa1->wq_head = 0;
  sa1_sync_now_raw(sa1, master_clock);
}
static void sa1_wq_apply(Sa1 *sa1, const Sa1QWrite *w) {
  const uint8_t canonical = w->bank & 0x7f;
  sa1->open_bus = w->data;
  if (canonical < 0x40 && w->address >= 0x3000 && w->address < 0x3800) iram_write(sa1, w->address, w->data, false);
  else bwram_write_cpu(sa1, w->bank, w->address, w->data);
}

/* Bring the SA-1 to the latest clock the S-CPU asked for (what a sync at every instruction boundary would have done). */
void sa1_catch_up(Sa1 *sa1) {
  if (sa1) sa1_q_drain(sa1);
  if (!sa1 || !sa1->deferred) { s_cu_why = 0; desync_note(DESYNC_CATCHUP_EMPTY); return; }
  s_cu_count[s_cu_why & 15]++;
  desync_note_if(DESYNC_CATCHUP_NOOP, !sa1->wq_count && sa1->sync_clock <= sa1->master_clock);
  sa1->deferred = false;
  if (sa1->deferred_bus_valid) { sa1->deferred_bus_valid = false; sa1_set_cpu_bus_address(sa1, sa1->deferred_bus); }
  sa1_sync_now(sa1, sa1->sync_clock);
}

/* The S-CPU is at `master_clock` with `bus_address` on its bus. While it runs on logged cycles (the clock is inside the
 * log and no wait is open) the SA-1 is left behind (deferred) and brought to the clock later, by sa1_catch_up, at the
 * first point where something looks at it, or before the log changes under what the deferred calls looked at.
 *
 * What the SA-1 does up to a call's clock depends on the log as the call has it: an SA-1 access that starts before the
 * clock asks cpu_holds about windows that reach a little past it. A deferred call is exact (the same as running the SA-1
 * at the call) if later answers for those windows are the same:
 *  - the windows lie inside the log (the call is SA1_LAZY_MARGIN clocks before the end of the log, the reach of an
 *    access the clock cuts: the ROM controller reads a word in two SA-1 cycles); what the log later gets after its end
 *    changes nothing there;
 *  - nothing logged is changed afterwards. A cycle that starts where the log ends only adds; a predicted next fetch that
 *    the next instruction's first cycle repeats (same start, length and address) only becomes real. Every other change
 *    (a predicted fetch that is not repeated, a halt that moves cycles, a cycle inserted before the end or overlapping
 *    it, a predicted fetch dropped when the S-CPU waits) first brings the SA-1 up to date on the log as it is.
 * Where no logged cycle overlaps a window the answer comes from the latest bus cycle and the address on the bus at the
 * call, and lookups of an open wait are answered from the wait: calls over a gap in the log and calls in a wait run the
 * SA-1 at once. */
#ifndef SA1_LAZY_MARGIN
#define SA1_LAZY_MARGIN 4u
#endif
/* An S-CPU access at clock `T` on `bus_address` that the log cannot vouch for (no entry covers T plus the margin, a wait is open, or a
 * hole is being crossed) is left to the next look at the SA-1 when the SA-1 is in a verified loop and all of this holds:
 *  1. loop_cert at T: the loop's registers, interrupt state and open bus repeat, it writes nothing, nothing else runs (no DMA, no
 *     observer), and the timer has no match up to T;
 *  2. the access is not in the loop's read set (loop_scpu_hits): it changes nothing the loop sees, and a write to it is caught up
 *     before it as always (sa1_cpu_write);
 *  3. what the immediate run would answer for the stretch the log does not cover is "free" for every memory the loop looked up (the
 *     memory of the access, of the bus address the SA-1 holds, of an S-CPU wait in the last spans and of the latest logged cycle are
 *     not in the loop's memories).
 * The bus address is set at the catch-up (the latest one), as a sync at every call would have left it. */
static bool loop_defer_ok(Sa1 *sa1, uint64_t T, uint32_t bus_address) {
  const Sa1Loop *L = &sa1->loop;
  if (!L->cert || !L->visits || !L->cert_m || sa1->eager || sa1->noskip || sa1->nodeferloop || sa1->wq_count) return false;
  if (loop_scpu_hits(sa1, (uint8_t)(bus_address >> 16), (uint16_t)bus_address, true)) return false;
  uint8_t M = sa1->loop_mem;
  for (uint32_t i = 0; i < L->cert_m && i < L->visits && i < SA1_LOOP_VISITS; i++) M |= L->visit[(L->visits - 1 - i) % SA1_LOOP_VISITS].mem;
  uint8_t guess = (uint8_t)((1u << cpu_memory(bus_address & 0xffffffu)) | (1u << sa1->cpu_bus_memory) | sa1->idle_memories);
  if (sa1->cpu_ring_last_bus >= (int64_t)sa1->cpu_ring_first) guess |= (uint8_t)(1u << RING((uint32_t)sa1->cpu_ring_last_bus)->memory);
  if (M & guess & 0xeu) return false;
  return loop_cert(sa1, T);
}
void sa1_sync_at(Sa1 *sa1, uint64_t master_clock, uint32_t bus_address) {
  if (!sa1) return;
  sa1_q_drain(sa1);
  if (sa1_timing() != SA1_TIMING_HYBRID) {
    const uint32_t n = sa1->cpu_ring_count;
    const bool open_wait = sa1->idle_count && sa1->idle[(sa1->idle_count - 1) % SA1_IDLE_SPANS].open;
    if (n > sa1->cpu_ring_first && master_clock + SA1_LAZY_MARGIN <= RING(n - 1)->end && !open_wait && !sa1->gap_pending && !sa1->eager) {
      if (master_clock > sa1->sync_clock) sa1->sync_clock = master_clock;
      sa1->deferred = true;
      return;
    }
    if (loop_defer_ok(sa1, master_clock, bus_address)) {   /* a verified loop: see loop_defer_ok */
      if (master_clock > sa1->sync_clock) sa1->sync_clock = master_clock;
      sa1->deferred = true;
      sa1->deferred_bus = bus_address & 0xffffffu;
      sa1->deferred_bus_valid = true;
      s_ls_deferred++;
      return;
    }
    s_cu_why = 10; sa1_catch_up(sa1);
  }
  s_cu_why = 10;
  sa1_set_cpu_bus_address(sa1, bus_address);
  sa1_sync_now(sa1, master_clock);
  /* lookups in the stretch before a cycle logged after a gap go on until the SA-1 is past it (an access that waited is
   * looked at again at the next call): those calls run it at once */
  if (sa1->gap_pending && (sa1->step.partial ? sa1->step.start : sa1->master_clock) >= sa1->gap_end + 16) sa1->gap_pending = false;
}

/* The SA-1 at `master_clock` now (no deferring). */
void sa1_sync(Sa1 *sa1, uint64_t master_clock) {
  if (!sa1) return;
  s_cu_why = 11;
  sa1_catch_up(sa1);
  s_cu_why = 11;
  sa1_sync_now(sa1, master_clock);
}

/* The SA-1 run mode "run until X" (designs/central-queue.md, 2026-12-08): the SA-1 runs to `target` as sa1_sync does, but stops at the
 * instruction boundary at or after the first of the conditions in `until` (SA1_UNTIL_*). Each condition is one test at the single place
 * the SA-1 makes that change (SA1_UNTIL_RAISE: update_snes_irq, the S-CPU IRQ line rising); a watched-write condition adds a bit and a
 * test in the write path in the same way. The caller has caught the SA-1 up first (sa1_catch_up, S-CPU value entries applied), so the run
 * starts from the state an eager sync would have. Returns the stop condition that fired (0: the run reached the target). */
uint64_t sa1_sync_clock(const Sa1 *sa1) { return sa1->sync_clock; }
void sa1_set_sync_clock(Sa1 *sa1, uint64_t clock) { sa1->sync_clock = clock; }
bool sa1_queue_pending_writes(const Sa1 *sa1) { return sa1 && sa1->wq_count; }
uint8_t sa1_run_until(Sa1 *sa1, uint64_t target, uint8_t until) {
  if (!sa1) return 0;
  sa1->run_until = until;
  sa1->run_stopped = false;
  sa1_sync(sa1, target);
  const bool stopped = sa1->run_stopped;
  sa1->run_until = 0;
  sa1->run_stopped = false;
  return stopped ? until : 0;
}

/* Cut the S-CPU log copy back to the entry that starts at `start` (the predicted fetch of the instruction that does not run): the
 * entries after it are popped, which no consumer has read past, and the entry is the anticipated fetch again. False when no entry
 * starts there (nothing is changed). */
bool sa1_log_cut_after(Sa1 *sa1, uint64_t start) {
  if (!sa1) return false;
  sa1_q_drain(sa1);
  const uint32_t first = sa1->cpu_ring_first;
  uint32_t i = sa1->cpu_ring_count;
  while (i > first && RING(i - 1)->start > start) i--;
  if (i == first || RING(i - 1)->start != start) return false;
  while (sa1->cpu_ring_count > i) ring_remove_impl(sa1, sa1->cpu_ring_count - 1, false);
  Sa1CpuCycle *c = RING(i - 1);
  c->predicted = 1;
  sa1->has_predicted = true;
  grant_clamp(sa1, 0x0eu, start);   /* a grant the SA-1 was given over the popped entries ends at the anticipated fetch */
  return true;
}

/* Cut the log copy back to before the entry that starts at `start` (and every later one): the log as it was before that cycle was published,
 * where nothing was anticipated at `start` (the S-CPU poll skip, a repeat entry published without an open anticipated fetch). False when
 * no entry starts there (nothing is changed). */
bool sa1_log_cut_from(Sa1 *sa1, uint64_t start) {
  if (!sa1) return false;
  sa1_q_drain(sa1);
  const uint32_t first = sa1->cpu_ring_first;
  uint32_t i = sa1->cpu_ring_count;
  while (i > first && RING(i - 1)->start >= start) i--;
  if (i == sa1->cpu_ring_count || RING(i)->start != start) return false;
  while (sa1->cpu_ring_count > i) ring_remove_impl(sa1, sa1->cpu_ring_count - 1, false);
  sa1->has_predicted = false;
  for (uint32_t k = i; k > first && k + 8 > i; k--) if (RING(k - 1)->predicted) { sa1->has_predicted = true; break; }
  grant_clamp(sa1, 0x0eu, start);
  return true;
}

uint8_t *sa1_cpu_memory_ptr(Sa1 *sa1, uint8_t bank, uint16_t address) {
  if (!sa1) return NULL;
  sa1_q_drain(sa1);
  uint8_t canonical = bank & 0x7f;
  if (sa1->deferred && ((canonical < 0x40 && ((address >= 0x3000 && address < 0x3800) || (address >= 0x6000 && address < 0x8000))) ||
                        (bank >= 0x40 && bank < 0x50))) {
    s_cu_why = 6; sa1_catch_up(sa1);
  }
  if (loop_scpu_hits(sa1, bank, address, true)) { sa1->loop.cert = false; sa1->ext_writes++; }   /* a pointer into ROM (or elsewhere) changes nothing the loop sees */
  if (canonical < 0x40 && address >= 0x3000 && address < 0x3800)
    return &sa1->iram[address & 0x07ff];
  if (canonical < 0x40 && address >= 0x6000 && address < 0x8000) {
    uint32_t offset = (uint32_t)sa1->io.snes_bwram_page * 0x2000u
                    + (address & 0x1fffu);
    return sa1->bwram && sa1->bwram_size
        ? &sa1->bwram[mirror_offset(offset, sa1->bwram_size)] : NULL;
  }
  if (bank >= 0x40 && bank < 0x50) {
    uint32_t offset = ((uint32_t)(bank - 0x40) << 16) | address;
    return sa1->bwram && sa1->bwram_size
        ? &sa1->bwram[mirror_offset(offset, sa1->bwram_size)] : NULL;
  }
  return rom_cpu_ptr(sa1, bank, address);
}

/* The SA-1 side of cart_coproc_quiet_until. Held by the S-CPU (reset or wait
 * bit) the CPU runs nothing; asleep it runs nothing either until an interrupt
 * source fires, and the sources are the timer, a DMA and the flags the S-CPU
 * sets by writing. A deferred (lazy) sync means the state is behind, so only
 * the held state, which only an S-CPU write changes, counts then. */
bool sa1_quiescent(const Sa1 *sa1) {
  if (!sa1) return true;
  if (sa1->dma.active || sa1->dma.kind) return false;
  if ((sa1->io.cpu_irq_enable && sa1->io.cpu_irq_flag) ||
      (sa1->io.chdma_irq_enable && sa1->io.chdma_irq_flag)) return false;
  if (sa1->io.sa1_reset || sa1->io.sa1_ready) return true;
  if (sa1->deferred || sa1->step.partial) return false;
  const Interp816 *c = sa1->cpu;
  if (!c) return false;
  if (c->stopped) return true;
  if (!c->waiting || c->nmiWanted || c->irqWanted) return false;
  if (sa1->io.timer_h_enable || sa1->io.timer_v_enable) return false;
  if (poll_interrupt(sa1, false)) return false;
  return true;
}

/* The S-CPU's view of the SA-1's IRQ can ever be up: an enable is set (SIE). Both clear: the line stays low however the SA-1 runs,
 * until the S-CPU writes an enable (a register access of its own). */
bool sa1_cpu_irq_enabled(const Sa1 *sa1) {
  return sa1 && (sa1->io.cpu_irq_enable || sa1->io.chdma_irq_enable);
}

/* The quiet horizon of the S-CPU's IRQ line (design: the SA-1 announces its line changes as entries, plus "cannot change before T").
 * Exact, with no SA-1 running: the line already high is no horizon (`now`); an enable clear holds it low until an S-CPU write; the
 * SA-1 in a verified loop (loop_cert: it writes nothing, no DMA, no observer) cannot raise it until an S-CPU write it watches
 * (those catch the SA-1 up first, sa1_cpu_write) or the timer matches, so the horizon is the timer's match (UINT64_MAX when none).
 * Anything else: 0, the SA-1 must be run (announce: "run the publisher to min(limit, next change)"). */
static uint64_t s_iq[6];   /* disabled, line high, held, not in a certified loop, timer bound, unbounded */
void sa1_irq_quiet_stats(uint64_t out[6]) { for (int i = 0; i < 6; i++) out[i] = s_iq[i]; }
uint64_t sa1_cpu_irq_quiet_until(const Sa1 *sa1_in, uint64_t now) {
  Sa1 *sa1 = (Sa1 *)sa1_in;
  if (!sa1 || !sa1_cpu_irq_enabled(sa1)) { s_iq[0]++; return UINT64_MAX; }
  if ((sa1->io.cpu_irq_enable && sa1->io.cpu_irq_flag) || (sa1->io.chdma_irq_enable && sa1->io.chdma_irq_flag)) { s_iq[1]++; return now; }
  if (sa1->io.sa1_reset || sa1->io.sa1_ready) { s_iq[2]++; return UINT64_MAX; }
  if (sa1->wq_count || !loop_cert(sa1, sa1->master_clock + 1)) { s_iq[3]++; return 0; }
  const uint64_t tm = timer_clocks_to_match(sa1);
  if (tm == UINT64_MAX) { s_iq[5]++; return UINT64_MAX; }
  s_iq[4]++;
  const uint64_t slack = SA1_CERT_SLACK;
  return tm > slack ? sa1->master_clock + tm - slack : now;
}

bool sa1_cpu_irq_pending(const Sa1 *sa1) {
  if (sa1) sa1_q_drain((Sa1 *)sa1);
  /* The line can only change with the SA-1 running, and it is only seen through the enables, which the S-CPU sets. */
  if (sa1 && sa1->deferred && (sa1->io.cpu_irq_enable || sa1->io.chdma_irq_enable) && !loop_cert((Sa1 *)sa1, sa1->sync_clock)) {
    s_cu_why = 7; sa1_catch_up((Sa1 *)sa1);
  }
  return sa1 &&
      ((sa1->io.cpu_irq_enable && sa1->io.cpu_irq_flag) ||
       (sa1->io.chdma_irq_enable && sa1->io.chdma_irq_flag));
}

uint64_t sa1_instructions_executed(const Sa1 *sa1) {
  s_cu_why = 8;
  sa1_catch_up((Sa1 *)sa1);
  return sa1 ? sa1->instructions : 0;
}

uint64_t sa1_master_clock(const Sa1 *sa1) {
  s_cu_why = 8;
  sa1_catch_up((Sa1 *)sa1);
  return sa1 ? sa1->master_clock : 0;
}

void sa1_saveload(Sa1 *sa1, SaveLoadInfo *sli) {
  s_cu_why = 9;
  sa1_catch_up(sa1);
  if (!sa1 || !sli) return;
  /* A save must not touch execution: the engine's caches (grants, loop engine, recorded instruction) are dropped on a load only,
   * which the caller says (SaveLoadInfo.loading). */
  interp816_saveload(sa1->cpu, sli);
  sli->func(sli, &sa1->io, sizeof(sa1->io));
  sli->func(sli, sa1->iram, sizeof(sa1->iram));
  sli->func(sli, &sa1->master_clock, sizeof(sa1->master_clock));
  sli->func(sli, &sa1->instructions, sizeof(sa1->instructions));
  sli->func(sli, &sa1->h_counter, sizeof(sa1->h_counter));
  sli->func(sli, &sa1->v_counter, sizeof(sa1->v_counter));
  sli->func(sli, &sa1->char_dma_line, sizeof(sa1->char_dma_line));
  sli->func(sli, &sa1->bwram_char_dma, sizeof(sa1->bwram_char_dma));
  sli->func(sli, &sa1->open_bus, sizeof(sa1->open_bus));
  sli->func(sli, &sa1->interrupt_vector_kind,
            sizeof(sa1->interrupt_vector_kind));
  /* extra_cycles counts the waits of the instruction being run (zeroed where the next one starts, and only the hybrid model
   * reads it, right after that instruction): between instructions it is a leftover that also depends on which bus address
   * the lazy sync had learned when the SA-1 read ROM (cpu_bus_owns_rom). Not machine state: a state holds 0. */
  { uint32_t extra = 0; sli->func(sli, &extra, sizeof(extra)); if (sli->loading) sa1->extra_cycles = 0; }
  sli->func(sli, &sa1->cpu_bus_address, sizeof(sa1->cpu_bus_address));
  sa1->cpu_bus_memory = (uint8_t)cpu_memory(sa1->cpu_bus_address);
  /* v13: an instruction a sync stopped part-way (timed SA-1 models). */
  if (snes_saveload_get_version() >= 13) {
    sli->func(sli, &sa1->step.partial, sizeof(sa1->step.partial));
    sli->func(sli, &sa1->step.interrupt, sizeof(sa1->step.interrupt));
    sli->func(sli, &sa1->step.asleep, sizeof(sa1->step.asleep));
    sli->func(sli, &sa1->step.vector_kind, sizeof(sa1->step.vector_kind));
    sli->func(sli, &sa1->step.count, sizeof(sa1->step.count));
    sli->func(sli, &sa1->step.start, sizeof(sa1->step.start));
    /* Only the events already made mean anything: past `count` the arrays hold what an earlier instruction left there (the compiled
     * tier does not record events), so a save holds zeros. */
    {
      uint16_t end[SA1_EVENT_LOG];
      uint8_t value[SA1_EVENT_LOG];
      memcpy(end, sa1->step.end, sizeof end);
      memcpy(value, sa1->step.value, sizeof value);
      if (!sli->loading)
        for (uint32_t i = sa1->step.count < SA1_EVENT_LOG ? sa1->step.count : SA1_EVENT_LOG; i < SA1_EVENT_LOG; i++) end[i] = 0, value[i] = 0;
      sli->func(sli, end, sizeof end);
      sli->func(sli, value, sizeof value);
      if (sli->loading) { memcpy(sa1->step.end, end, sizeof end); memcpy(sa1->step.value, value, sizeof value); }
    }
    sli->func(sli, &sa1->step.pending, sizeof(sa1->step.pending));
    sli->func(sli, &sa1->step.pending_polled, sizeof(sa1->step.pending_polled));
    Interp816 snapshot = *sa1->cpu;   /* host fields (bus handlers) from the live CPU */
    memcpy(&snapshot.a, &sa1->step.snapshot.a,
           offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a));
    sli->func(sli, &snapshot.a, offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a));
    sa1->step.snapshot = snapshot;
  } else {
    sa1->step.partial = false;
    sa1->step.count = 0;
  }
  /* v15: a normal DMA in progress (accurate model; older states made a DMA at once) and the ROM
   * controller's words (older states read them again). */
  if (snes_saveload_get_version() >= 15) {
    sli->func(sli, &sa1->dma, sizeof(sa1->dma));
    sli->func(sli, &sa1->sync_clock, sizeof(sa1->sync_clock));
    sli->func(sli, &sa1->fetch, sizeof(sa1->fetch));
    sli->func(sli, &sa1->step.fetch, sizeof(sa1->step.fetch));
    sli->func(sli, &sa1->step.fetch_resume, sizeof(sa1->step.fetch_resume));
  } else {
    memset(&sa1->dma, 0, sizeof(sa1->dma));
    sa1->sync_clock = sa1->master_clock;
  }
  if (sli->loading) {
    grant_reset(sa1);
    memset(&sa1->loop, 0, offsetof(Sa1Loop, visit));
    sa1->tpl_ok = false;   /* a loaded instruction in progress has no recorded cycles */
    sa1c_restart(sa1);     /* rule 5: nothing compiled-specific is saved; on a load what the compiled tier keeps between runs starts over (never on a save) */
  }
}

void sa1_dev_set_hcr_at_read(Sa1 *sa1, int on) { sa1->hcr_at_read = on ? 1 : 0; }
void sa1_dev_set_timer_base(Sa1 *sa1, uint64_t clock, int set) { sa1->timer_base = clock; sa1->timer_base_set = set != 0; }
void sa1_dev_set_vector_override_bank0_only(Sa1 *sa1, int on) { sa1->vec_bank0_only = on ? 1 : 0; }
#ifdef SNESRECOMP_NEW_CORE
/* ---- the device interface of the new core (sa1_dev.h): thin wrappers over the functions above; compiled only with the new core ---- */
#include "sa1_dev.h"
_Static_assert((int)SA1_DEV_DMA_ROM_IRAM == (int)SA1_DMA_ROM_IRAM && (int)SA1_DEV_DMA_ROM_BWRAM == (int)SA1_DMA_ROM_BWRAM && (int)SA1_DEV_DMA_IRAM_BWRAM == (int)SA1_DMA_IRAM_BWRAM && (int)SA1_DEV_DMA_BWRAM_IRAM == (int)SA1_DMA_BWRAM_IRAM, "sa1_dev.h DMA kinds");
#include "behavior_variant.h"
#include "shapes/sa1_timing.h"
#include "shapes/sa1_mesence.h"
/* The behavior variants (spec 6.2i, behavior_variant.h): sa1_behavior_<variant>.inc holds what differs between execution models (a non-bsnes variant
 * overrides only what differs; the rest is the bsnes definition, included after it). core_sa1 selects one per device (sa1_dev_select_behavior). */
typedef struct Sa1DevOps {
  const char *name;
  void (*write)(Sa1 *sa1, uint32_t a24, uint8_t v);
  uint8_t (*read)(Sa1 *sa1, uint32_t a24);
  void (*timer_advance)(Sa1 *sa1, uint32_t clocks);
  uint64_t (*timer_to_match)(const Sa1 *sa1);
  unsigned (*jump_extra)(const Sa1 *sa1, uint8_t op, bool entry, bool taken, uint32_t target, unsigned *conflict);
  void (*cpu_write)(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t v);   /* the S-CPU's write */
} Sa1DevOps;
/* A normal DMA between the same memory (I-RAM -> I-RAM, BW-RAM -> BW-RAM; source 3) started by a $2236 / $2237 write from either side: bsnes dmaNormal
 * (dma.cpp:2-45) has no branch for it and MesenCE RunDma (Sa1.cpp:601-650) none either: no byte is copied and no clock taken; the addresses step on
 * by the count as bsnes's loop steps them, and the transfer ends at once (its interrupt flag). Behavior (user decision 2026-12-09, measured on MesenCE,
 * source on bsnes); the leaf copies (dma_normal). True when the write was this. */
static bool dev_dma_same_memory(Sa1 *sa1, uint32_t a24, uint8_t v) {
  if ((a24 & 0x40fffeu) != 0x002236u) return false;
  Sa1Io *io = &sa1->io;
  const bool dest_write = (a24 & 1u) ? io->dma_dest_bwram : !io->dma_dest_bwram;
  if (!io->dma_enable || io->char_conversion_enable || !dest_write || dma_kind_of(io) != SA1_DMA_NONE) return false;
  sa1->open_bus = v;
  if (a24 & 1u) io->dma_dest_address = (io->dma_dest_address & 0x00ffffu) | ((uint32_t)v << 16);
  else io->dma_dest_address = (io->dma_dest_address & 0xff00ffu) | ((uint32_t)v << 8);
  io->dma_source_address = (io->dma_source_address + io->dma_count) & 0xffffffu;
  io->dma_dest_address = (io->dma_dest_address + io->dma_count) & 0xffffffu;
  io->dma_count = 0;
  dma_finish(sa1);
  return true;
}
/* the address classes the jump costs test (bsnes memory.cpp:8-9; MesenCE: the PRG ROM memory type, the same ranges) */
static bool dev_rom_address(uint32_t a24) { return (a24 & 0x408000u) == 0x008000u || (a24 & 0xc00000u) == 0xc00000u; }
#if BV_HAVE_BSNES
#define SA1_V(n) sa1_dev_##n##_bsnes
#include "sa1_behavior_bsnes.inc"
#undef SA1_V
static const Sa1DevOps s_sa1_dev_bsnes = { "bsnes", sa1_dev_write_bsnes, sa1_dev_read_bsnes, sa1_dev_timer_advance_bsnes, sa1_dev_timer_to_match_bsnes, sa1_dev_jump_extra_bsnes, sa1_dev_cpu_write_bsnes };
#endif
#if BV_HAVE_MESENCE
#define SA1_V(n) sa1_dev_##n##_mesence
#include "sa1_behavior_mesence.inc"
#include "sa1_behavior_bsnes.inc"
#undef SA1_V
static const Sa1DevOps s_sa1_dev_mesence = { "mesence", sa1_dev_write_mesence, sa1_dev_read_mesence, sa1_dev_timer_advance_mesence, sa1_dev_timer_to_match_mesence, sa1_dev_jump_extra_mesence, sa1_dev_cpu_write_mesence };
#endif
const char *sa1_dev_select_behavior(Sa1 *sa1, SnesBehaviorRef want) {
  sa1->dev.behavior = (uint8_t)want;
#if BV_HAVE_BSNES && BV_HAVE_MESENCE
  sa1->dev_ops = want == SNES_BEHAVIOR_MESENCE ? &s_sa1_dev_mesence : &s_sa1_dev_bsnes;
#elif BV_HAVE_MESENCE
  bv_note_pinned("sa1", want);
  sa1->dev_ops = &s_sa1_dev_mesence;
#else
  bv_note_pinned("sa1", want);
  sa1->dev_ops = &s_sa1_dev_bsnes;
#endif
  return sa1->dev_ops->name;
}
static const Sa1DevOps *dev_ops(const Sa1 *sa1) {
#if BV_HAVE_BSNES
  return sa1->dev_ops ? sa1->dev_ops : &s_sa1_dev_bsnes;
#else
  return sa1->dev_ops ? sa1->dev_ops : &s_sa1_dev_mesence;
#endif
}
void sa1_dev_saveload(Sa1 *sa1, SaveLoadInfo *sli) {
  sli->func(sli, &sa1->dev.math_start, sizeof sa1->dev.math_start);
  sli->func(sli, &sa1->dev.math_pending, sizeof sa1->dev.math_pending);
}
struct Interp816 *sa1_dev_cpu(Sa1 *sa1) { return sa1->cpu; }
void sa1_dev_set_iram_protect(Sa1 *sa1, int protect) { sa1->iram_open = protect ? 0 : 1; }
void sa1_dev_set_bwram_protect(Sa1 *sa1, int protect) { sa1->bwram_open = protect ? 0 : 1; }
void sa1_dev_set_bwram_banks(Sa1 *sa1, int wide) { sa1->bwram_narrow = wide ? 0 : 1; }
void sa1_dev_set_reset_regs(Sa1 *sa1, int reset) { sa1->reset_keeps = reset ? 0 : 1; if (sa1->reset_keeps && sa1->cpu && sa1->io.sa1_reset) sa1->cpu->sp = 0x1ff; }
unsigned sa1_dev_jump_extra(const Sa1 *sa1, uint8_t op, bool entry, bool taken, uint32_t target, unsigned *conflict) {
  *conflict = 0;
  return dev_ops(sa1)->jump_extra(sa1, op, entry, taken, target & 0xffffffu, conflict);
}
uint8_t sa1_dev_read(Sa1 *sa1, uint32_t a24) { return dev_ops(sa1)->read(sa1, a24 & 0xffffffu); }
void sa1_dev_write(Sa1 *sa1, uint32_t a24, uint8_t v) { dev_ops(sa1)->write(sa1, a24 & 0xffffffu, v); }
void sa1_dev_cpu_write(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t v) { dev_ops(sa1)->cpu_write(sa1, bank, address, v); }
uint64_t sa1_dev_clock(const Sa1 *sa1) { return sa1->master_clock; }
void sa1_dev_set_clock(Sa1 *sa1, uint64_t clock) { sa1->master_clock = clock; sa1->sync_clock = clock; }   /* sa1_now: the sync clock while no leaf step runs */
uint64_t sa1_dev_instructions(const Sa1 *sa1) { return sa1->instructions; }
void sa1_dev_count_instruction(Sa1 *sa1, uint32_t pc24) {
  sa1->instructions++;
  if (__builtin_expect(g_sa1_edge_trace != NULL, 0)) sa1_edge_trace_line(sa1, pc24);
}
bool sa1_dev_held(const Sa1 *sa1) { return sa1->io.sa1_reset || sa1->io.sa1_ready; }
void sa1_dev_raise_lines(Sa1 *sa1) { sa1_request_interrupt(sa1); }
uint8_t sa1_dev_poll(const Sa1 *sa1, bool i) { return poll_interrupt(sa1, i); }
uint8_t sa1_dev_poll_state(const Sa1 *sa1) { return (uint8_t)(poll_interrupt(sa1, true) | (poll_interrupt(sa1, false) ? 2u : 0u)); }
uint8_t sa1_dev_poll_from(uint8_t state, bool i) { return (state & 1u) ? 1 : (state & 2u) && !i ? 2 : 0; }
void sa1_dev_set_vector_kind(Sa1 *sa1, uint8_t kind) { sa1->interrupt_vector_kind = kind; }
bool sa1_dev_dma_active(const Sa1 *sa1) { return sa1->dma.active; }
unsigned sa1_dev_dma_kind(const Sa1 *sa1) { return sa1->dma.kind; }
uint32_t sa1_dev_dma_left(const Sa1 *sa1) { return sa1->dma.active ? sa1->dma.left : 0; }
void sa1_dev_dma_byte(Sa1 *sa1, uint64_t end) {
  if (!sa1->dma.active) return;
  const Sa1DmaSlot s = { sa1->dma.clock, end, 0, 0, false };   /* the ROM word bookkeeping is the old model's timing: not kept */
  dma_byte(sa1, &s);
}
uint64_t sa1_dev_dma_clock(const Sa1 *sa1, bool *first) { if (first) *first = sa1->dma.clock == sa1->dma.start; return sa1->dma.clock; }
bool sa1_dev_peek(Sa1 *sa1, uint32_t a24, uint8_t *out) {
  a24 &= 0xffffffu;
  const uint8_t cb = (uint8_t)((a24 >> 16) & 0x7f); const uint16_t lo = (uint16_t)a24;
  if (cb < 0x40 && lo >= 0x2200 && lo < 0x2400) return false;   /* registers: a read has effects */
  const uint8_t ob = sa1->open_bus; const uint32_t ec = sa1->extra_cycles; const uint8_t vk = sa1->interrupt_vector_kind;
  sa1->interrupt_vector_kind = 0;
  *out = sa1_bus_read_raw(sa1, a24);
  sa1->open_bus = ob; sa1->extra_cycles = ec; sa1->interrupt_vector_kind = vk;
  return true;
}
void sa1_dev_timer_advance(Sa1 *sa1, uint32_t clocks) { dev_ops(sa1)->timer_advance(sa1, clocks); }
uint64_t sa1_dev_timer_to_match(const Sa1 *sa1) { return dev_ops(sa1)->timer_to_match(sa1); }
#endif
