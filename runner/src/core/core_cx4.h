/* core_cx4.h: the Cx4 (Hitachi HG51B169) as a participant of the new core on its link (designs/device-cpu-unify.md; designs/central-queue.md, DECIDED 2026-12-11: every device
 * on the same CPU-style model, the SA-1's wrapper methodology).
 *
 * The leaf (snes/cx4.c, cx4_core.inc) keeps the processor's registers and instruction behavior; the wrapper owns its time, the way core_sa1.c and core_gsu.c own theirs:
 *   - the leaf charges no time: at each point where the processor spends it, it names the KIND of step (shapes/cx4_cost.h CX4_K_*) and the wrapper's hook takes the length from the
 *     ENGINE'S COST TABLE (cx4_cost_rows), advances the processor's clock and records the step; the S-CPU's catch-ups drive it (no timeline of its own);
 *   - the bsnes timing reference yields to the S-CPU after every step (HitachiDSP::step, hitachidsp.cpp:16-19): the leaf stops where the budget is spent (cx4_nc_sync: after the
 *     fetch step of an instruction, in the last step of a page load or a suspend, in every step of a DMA) and resumes there at the next catch-up (row cx4_catchup_edge);
 *   - the S-CPU's side (data RAM and IO $6000-$7FFF, program ROM $8000-$FFFF): the processor is brought to the access's clock, then the leaf makes the access;
 *   - the processor's S-CPU IRQ line: the leaf announces each change; the wrapper posts it as a TO_CPU LINE entry (LEVEL | RAISES) on the link, and the S-CPU's poll hook
 *     (core_scpu_add_chip_poll, rows cx4_line_sync / cx4_line_at_poll) brings the processor to the poll edge. */
#ifndef CORE_CX4_H
#define CORE_CX4_H
#include "core_dev_cpu.h"
#include "core_link.h"
#include "core_log.h"
#include "core_sched.h"
#include "snes/cx4.h"
#include "snes/announce.h"
#include "snes/shapes/cx4_cost.h"
#include "snes/shapes/shape_ref.h"
#include "shapes/dev_shape.h"

enum { CORE_CX4_TO_CPU_IRQ = 0 };   /* route id: the Cx4's S-CPU IRQ line */

typedef struct CoreCx4 {
  QmParticipant part;
  CoreLog log;
  CoreLink link;
  Cx4 *cx;                    /* borrowed from the cart */
  AnnounceChannel ann;        /* the leaf's line announcements */
  Cx4Time time;               /* the leaf's seam (the hooks below) */
  uint8_t len[CX4_K_COUNT];   /* the engine's cost table by kind */
  const Cx4CostRow *rows;     /* the cost table's rows (names and cites) */
  const Cx4ClockRatio *clk;   /* the processor's clock against the master clock (the cost table's header) */
  uint64_t at;                /* the S-CPU's access being served (its clock), else 0 */
  uint64_t g;                 /* the processor's clocks since power (its position in the log's units is g * master / cx4) */
  uint64_t mc;                /* the master clock the processor has been run to */
  int64_t x;                  /* the clock ratio's remainder: -clock of the reference simulator, in 1/master units (what the processor is behind the S-CPU) */
  DevRef cost, exec;
  QmEntry held;               /* the run of idle clocks not yet in the log */
  /* the call in progress (device-CPU block data): its step list predicted before it ran (the leaf's decode-ahead), the unit built from it, and where the recorded steps are */
  Cx4StepPred pred[CX4_PRED_MAX];
  int npred;                  /* runs predicted: -1 not predictable (checked no further), -2 none (before the first call, or the last one ended or yielded) */
  unsigned pi, pk;            /* the run the next recorded step is checked against, and the steps of it done */
  CoreDevUnit unit, idle_unit;   /* the unit being published (the steps recorded since the last publication: one cycle per step, its length in the log's clocks, one edge row per step start) and the run of idle clocks */
  CoreSched sched;            /* the publishing context core_publish_unit needs (as the SA-1's): this processor the only member; the S-CPU's catch-ups drive it, it has no timeline of its own */
  CoreDevPred dp[CORE_DEV_MAX_CYCLES]; uint32_t dplen[CORE_DEV_MAX_CYCLES];   /* the recorded steps (type, kind) and their lengths in the log's clocks */
  unsigned ndp;               /* steps recorded and not yet published */
  uint64_t win_g;             /* the processor's clock at the first of them */
  uint8_t inst, win_first;    /* a unit is in progress (not an idle stretch); the recorded steps start it */
  uint8_t resumed;            /* the instruction in progress yielded after its fetch step: the next call is its body (not a new unit) */
  uint64_t units, decoded, unpredicted;   /* statistics */
  uint64_t posted;            /* the time of the last TO_CPU entry */
  struct CoreSched *cpu_sched;
  void (*on_irq)(void *ctx, int level); void *on_irq_ctx;   /* the board: the S-CPU's IRQ line from the Cx4 */
  /* statistics (not state) */
  uint64_t accesses, catch_ups, steps, instructions, kind_steps[CX4_K_COUNT];
} CoreCx4;

/* `cx`: the cart's Cx4; `cost`: the engine whose cost table charges every step; `exec`: the behavior variant. 0 on failure. */
int core_cx4_init(CoreCx4 *w, Cx4 *cx, DevRef cost, DevRef exec);
void core_cx4_free(CoreCx4 *w);
void core_cx4_attach_sched(CoreCx4 *w, struct CoreSched *s);
/* is the address the Cx4 board's (everything the S-CPU's system and WRAM do not own: the board maps data RAM, IO and ROM; the rest is open bus) */
int core_cx4_space(uint32_t a24);
/* does the access need the processor at its clock now: its window always; ROM while the processor is not idle */
int core_cx4_timed(const CoreCx4 *w, uint32_t a24);
uint8_t core_cx4_cpu_read(CoreCx4 *w, uint32_t a24, uint8_t open_bus, uint64_t t);
void core_cx4_cpu_write(CoreCx4 *w, uint32_t a24, uint8_t v, uint64_t t);
int core_cx4_cpu_peek(CoreCx4 *w, uint32_t a24, uint8_t *out);   /* no side effects; 0 where nothing can be given */
uint64_t core_cx4_catch_up(CoreCx4 *w, uint64_t target);
void core_cx4_bring(CoreCx4 *w, uint64_t t);
/* the S-CPU's poll edge `limit` (core_scpu.h chip_poll[]): the processor caught up to it, then its line read: raised by `limit` and not yet consumed by the S-CPU = 1 and the raise's time, else 0 */
int core_cx4_catch_up_to_poll(CoreCx4 *w, uint64_t limit, uint64_t *due);
static inline uint64_t core_cx4_clock(const CoreCx4 *w) { return core_log_clock(&w->log); }
extern const QmParticipantOps core_cx4_ops;
#endif
