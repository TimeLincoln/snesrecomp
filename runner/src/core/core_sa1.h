/* core_sa1.h: the SA-1 as a participant of the new core on its link (spec 3.2, 4.6, 7.4a; designs/central-queue.md, DECIDED 2026-12-09: the SA-1
 * joins the execution model like the S-CPU).
 *
 * The leaf (snes/sa1.c) keeps the SA-1's state and devices; the wrapper drives them through the device interface (snes/sa1_dev.h) and owns the
 * SA-1's stepping and timing, the way core_scpu owns the S-CPU's:
 *   - one step = one instruction (or interrupt entry) of the leaf's interp816, run on a recording bus over the device interface's untimed
 *     accesses. Its cycle list is known before it runs (main's ruling Q2): the shape key and extras from interp816_decodeStart over a
 *     side-effect-free peek, the cycles from the SA-1 instruction table of the BEHAVIOR model (shapes/sa1_insn_shapes.h), their addresses from
 *     the decode (aot_shape_expand; interrupt entries, BRK/COP and WAI/STP from the shape and the stack pointer). After the run the recorded
 *     accesses must equal the prediction (core_fail otherwise).
 *   - cycle lengths come ONLY from the SA-1 bus row of the TIMING model (shapes/bus_timing.h), by its conflict_model field (data, not a model
 *     name), through one call site (core_sa1.c cycle_clocks; bus contention becomes execution-model behavior later, user decision 2026-12-09):
 *     BUS_CONFLICT_WINDOWS: waits for the S-CPU's holds (bus_sa1_entry_holds over the S-CPU's CoreLog); BUS_CONFLICT_CPU_ADDRESS:
 *     bus_sa1_access_clocks over the S-CPU's cycles from the cursor; BUS_CONFLICT_SAMPLED: bus_sa1_sampled_clocks. No prefetch or word read
 *     (no row has one). The jump costs past the cycle list are execution-model behavior (sa1_dev_jump_extra), their conflict test the timing model's.
 *   - catch_up(T) runs whole instructions that end at or before T and never past the S-CPU's published frontier (spec 4.6): an instruction whose
 *     predicted end would pass either is not run (no rerun, nothing undone). Each is published into the SA-1's CoreLog through the segment
 *     driver (the SA-1's own scheduler); a held or sleeping SA-1 publishes its idle time, bounded by its next event (the timer's match, the next
 *     DMA byte).
 *   - the S-CPU's side (registers $2200-$23FF, I-RAM, BW-RAM, ROM through the MMC, the switched vectors): the SA-1 is caught up to the access's
 *     clock (as far as the frontier allows), then the leaf makes the access (sa1_cpu_read/write).
 *   - the SA-1's S-CPU IRQ line: the leaf announces each change at its own clock on an AnnounceChannel; the wrapper posts it as a TO_CPU LINE
 *     entry (LEVEL | RAISES) on the link; the board ORs it into the S-CPU's IRQ line.
 * The SA-1's normal DMA is SEQUENTIAL (user decision 2026-12-09): it stalls the CPU (bsnes dmaNormal); each byte is a unit in the SA-1's log,
 * costing the timing model's sa1_dma_shapes row (slot_by_kind, its conflict tests by the same conflict model, the first byte's lead_by_kind).
 * Under fpga this is BORROWED (fpga's parallel transfer is a later execution-model design). */
#ifndef CORE_SA1_H
#define CORE_SA1_H
#include "core_dev_cpu.h"
#include "core_link.h"
#include "core_log.h"
#include "core_sched.h"
#include "snes/sa1.h"
#include "snes/announce.h"
#include "snes/shapes/bus_timing.h"
#include "snes/shapes/dma_shape.h"
#include "snes/shapes/shape_ref.h"

struct CoreSched;
struct ShapeModel;
enum { CORE_SA1_TO_CPU_IRQ = 0,      /* route id: the SA-1's S-CPU IRQ line */
       CORE_SA1_TO_CHIP_WRITE = 1 };  /* route id: an S-CPU write into the SA-1's space (registers, I-RAM, BW-RAM); aux = the address, value = the byte */
#define CORE_SA1_MAX_CYCLES CORE_DEV_MAX_CYCLES
#define CORE_SA1_SCYC 8192           /* S-CPU cycles held for the SA-1's cost lookups */

/* what the timing of one instruction changes besides the clock (snapshot before a prediction, put back when it does not fit) */
typedef struct CoreSa1Timing {
  uint8_t prev_class;           /* SAMPLED: the class of the SA-1's previous access (BUS_MEM_*) */
} CoreSa1Timing;

typedef CoreDevUnit CoreSa1Unit;   /* the shared unit (core_dev_cpu.h) */

typedef struct CoreSa1 {
  QmParticipant part;
  CoreLog log;
  CoreLink link;
  Sa1 *sa1;                   /* borrowed from the cart */
  struct Interp816 *cpu;      /* the leaf's CPU, on the wrapper's recording bus */
  AnnounceChannel ann;        /* the leaf's line announcements */
  CoreLog *cpu_log;           /* the S-CPU's log (the cursor reads it) */
  CoreCursor cursor;
  /* the models: the cycle lists by behavior, every length by timing (spec 6.2f) */
  ShapeRef behavior, timing;
  const Sa1BusTiming *bus;
  const DmaShape *dma;
  uint32_t mpc;               /* master clocks per SA-1 clock (the bus row's master_per_clock) */
  /* the S-CPU's cycles from the cursor (start order): what the SA-1's costs look at */
  BusCpuCycle sc[CORE_SA1_SCYC];
  uint8_t sc_entry[CORE_SA1_SCYC], sc_mem[CORE_SA1_SCYC];
  uint16_t sc_pos[CORE_SA1_SCYC];
  unsigned nsc;
  uint32_t sc_mar;            /* the S-CPU's address before sc[0] */
  uint32_t last_addr;         /* the address of the S-CPU's last bus access fed */
  uint64_t fed;               /* the S-CPU's published frontier (the SA-1 runs no further; the bsnes conflict model: its last synchronization, see feed_until) */
  /* bsnes synchronizes the coprocessors at every scanline start too (cpu/timing.cpp:96-100 scanline()): `line_after(ctx, t)` is the first line start at or after t (the board's
   * PPU); the wrapper puts a synchronization (a BusCpuCycle of kind 3) in the S-CPU's cycle list at each. NULL: none (the SA-1 then runs to the S-CPU's frontier). */
  uint64_t (*line_after)(void *ctx, uint64_t t); void *line_ctx;
  uint64_t sync_line; uint8_t sync_init;   /* the next line start not in the list yet; 0 = look it up at the next feed */
  QmEntry *pend; uint32_t npend, pend_at;   /* the S-CPU's entries a loaded state carried (published, not fed when it was saved) */
  /* the step */
  CoreSa1Timing tm;
  uint8_t pending, polled;    /* the interrupt the CPU's last cycle polled (SA1_DEV_IRQ_*) and whether it was polled */
  uint64_t access_at;         /* the S-CPU's access being served (a read cut at its access point is a cycle the list holds only to there) */
  uint8_t poll_last;          /* the execution-model row sa1_irq_poll_at_last_cycle */
  int16_t early_poll;         /* the poll taken before the instruction's last access (-1: none yet) */
  uint8_t pre_state; uint64_t pre_time;   /* the poll state before the earliest S-CPU write applied ahead of the SA-1's clock, and that write's time */
  uint8_t cur_op, cur_ibefore;
  uint8_t stepping, in_entry; /* inside interp816_runOpcode; running an interrupt entry */
  /* the execution-model row sa1_catchup_edge (dev_sa1.h SA1_EDGE_*): 1 = a catch-up that lands inside an instruction carries out the cycles that end by its limit and publishes them as a prefix
   * (the cut, core_dev_cpu.h); the rest resumes at the next catch-up before anything else, the instruction run again from its start registers with the accesses made so far replayed
   * (pred, plen[0..cut_k), rec.val and step_start are held for it). 0: an instruction runs only when it ends by the limit. */
  uint8_t cut_ok;
  unsigned cut_k;             /* the cycles of the instruction in flight that are carried out and published; 0: no instruction is cut */
  uint32_t cut_key; unsigned cut_extras; uint8_t cut_entry, cut_op0; unsigned cut_scls, cut_sclk;   /* what the resume needs of the instruction's start (its key, whether it is an interrupt entry, the S-CPU sample SAMPLED costs read) */
  CoreDevPred pred[CORE_SA1_MAX_CYCLES];
  uint32_t plen[CORE_SA1_MAX_CYCLES];   /* master clocks of each predicted cycle */
  unsigned npred;
  CoreDevRec rec;                 /* the recording bus (core_dev_cpu.h) */
  CoreBus io;                 /* the leaf's accessors behind it */
  unsigned unrecorded;        /* recorded accesses are rec.n; reads the behavior's cycle list has no cycle for (bsnes: the entry's vector) */
  uint64_t step_start;
  CoreSa1Unit unit;
  CoreSched sched;            /* the SA-1's own scheduler: its log's member, the segment driver's events */
  /* link */
  uint64_t posted;            /* the time of the last TO_CPU entry */
  uint64_t release_at;        /* a write that released the SA-1 from reset/ready took effect here: the SA-1 stays held (idle) up to it */
  struct CoreSched *cpu_sched;/* a posted line change pulls the S-CPU's next-event value */
  void (*on_irq)(void *ctx, int level); void *on_irq_ctx;   /* the board: the S-CPU's IRQ line from the SA-1 */
  /* statistics (not state) */
  uint64_t accesses, catch_ups, instructions, declined, mismatches, idle_clocks, dma_bytes, cuts;
  uint64_t writes_early;      /* S-CPU writes applied before the SA-1 reached their clock (the S-CPU observed the SA-1 first, the SA-1 within one instruction of the frontier) */
} CoreSa1;

/* `sa1`: the cart's SA-1 (Cart.sa1); `cpu_log`: the S-CPU's log; `timing`: the timing model (the behavior is snes_behavior_ref()). 0 on failure. */
int core_sa1_init(CoreSa1 *w, Sa1 *sa1, CoreLog *cpu_log, const struct ShapeModel *timing);   /* timing NULL: the current timing model */
/* The same with the behavior model named (NULL: snes_behavior_ref(), as core_sa1_init): the runner's pair (core_run.h). */
int core_sa1_init_pair(CoreSa1 *w, Sa1 *sa1, CoreLog *cpu_log, const struct ShapeModel *behavior, const struct ShapeModel *timing);
void core_sa1_free(CoreSa1 *w);
void core_sa1_attach_sched(CoreSa1 *w, struct CoreSched *s);
/* the S-CPU's side: an access to the SA-1's space at clock t (the access's clock). A write takes effect at t: a TO_CHIP link entry the SA-1 applies when it
 * reaches t (a release from reset/ready ends the hold there); a read and a catch-up apply the writes due by their clock first, so the S-CPU sees its own writes. */
uint8_t core_sa1_cpu_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus, uint64_t t);
void core_sa1_cpu_write(CoreSa1 *w, uint32_t a24, uint8_t v, uint64_t t);
int core_sa1_cpu_peek(CoreSa1 *w, uint32_t a24, uint8_t *out);   /* no side effects; 0 where nothing can be given (registers) */
/* is the address the SA-1's (the S-CPU's view; WRAM and the S-CPU's own I/O excluded) */
int core_sa1_space(uint32_t a24);
/* does an access need the SA-1 at its clock: registers, I-RAM, BW-RAM and the S-CPU's switched NMI/IRQ vectors. ROM elsewhere depends only on the
 * MMC registers, which the S-CPU's own writes set at once: read without a clock (core_sa1_rom_read). */
int core_sa1_timed(uint32_t a24);
uint8_t core_sa1_rom_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus);
uint64_t core_sa1_catch_up(CoreSa1 *w, uint64_t target);
/* The owner's periodic call (a field end): the SA-1 run toward `t` (as far as the S-CPU's frontier allows), its ack taken. */
void core_sa1_bring(CoreSa1 *w, uint64_t t);
/* The S-CPU's poll edge `limit` (core_scpu.h chip_poll[]; the row sa1_line_at_poll): the SA-1 caught up to it (the cycles that end by it, the one in flight cut: sa1_catchup_edge) from the S-CPU's published
 * cycles, which the caller has published up to the poll; then its line read: raised by `limit` and not yet consumed by the S-CPU = 1 and the raise's time, else 0. */
int core_sa1_catch_up_to_poll(CoreSa1 *w, uint64_t limit, uint64_t *due);
static inline uint64_t core_sa1_clock(const CoreSa1 *w) { return core_log_clock(&w->log); }
void core_sa1_feed(CoreSa1 *w);   /* the S-CPU's cycles from the cursor (tests; catch-ups do it themselves) */
extern const QmParticipantOps core_sa1_ops;
#endif
