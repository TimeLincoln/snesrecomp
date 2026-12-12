/* core_gsu.h: the Super FX (GSU) as a participant of the new core on its link (designs/device-cpu-unify.md; designs/central-queue.md, DECIDED 2026-12-11: every device
 * on the same CPU-style model).
 *
 * The leaf (snes/superfx.c, superfx_core.inc) keeps the GSU's registers and instruction behavior; the wrapper owns its time, the way core_sa1.c owns the SA-1's:
 *   - the leaf charges no time: at each point where the processor spends it, it names the KIND of step (shapes/gsu_cost.h SFX_K_*) and the wrapper's hook takes the
 *     length from the ENGINE'S COST TABLE (sfx_cost_rows: bsnes, fpga, mesence), advances the processor's clock and publishes the step into the GSU's CoreLog;
 *   - the bsnes timing reference cuts at every step (SuperFX::step yields to the S-CPU after each one, timing.cpp:1-19): the leaf stops the instruction at the step
 *     that spends the budget (its in-flight state, SuperFxFlight, is the cut and replay of the recording bus) and resumes it at the next catch-up; the hardware (fpga)
 *     numbering runs whole instructions;
 *   - the S-CPU's side (I/O $3000-$32FF, Game Pak RAM, ROM): the GSU is caught up to the access's clock, then the leaf makes the access;
 *   - the GSU's S-CPU IRQ line: the leaf announces each change; the wrapper posts it as a TO_CPU LINE entry (LEVEL | RAISES) on the link. */
#ifndef CORE_GSU_H
#define CORE_GSU_H
#include "core_dev_cpu.h"
#include "core_link.h"
#include "core_log.h"
#include "core_sched.h"
#include "snes/superfx.h"
#include "snes/announce.h"
#include "snes/shapes/gsu_cost.h"
#include "snes/shapes/shape_ref.h"
#include "shapes/dev_shape.h"

enum { CORE_GSU_TO_CPU_IRQ = 0 };   /* route id: the GSU's S-CPU IRQ line */

typedef struct CoreGsu {
  QmParticipant part;
  CoreLog log;
  CoreLink link;
  SuperFx *fx;                /* borrowed from the cart */
  AnnounceChannel ann;        /* the leaf's line announcements */
  SuperFxTime time;           /* the leaf's seam (the hooks below) */
  uint8_t len[SFX_K_COUNT][2];   /* the engine's cost table by kind and CLSR */
  const SfxCostRow *rows;     /* the cost table's rows (names and cites) */
  const SfxClockRatio *clk;   /* the processor's clock against the master clock (the cost table's header) */
  uint64_t at;                /* the S-CPU's access being served (its clock), else 0 */
  uint64_t g;                 /* the processor's clocks since power (its position in the log's units is g * master / gsu) */
  int64_t x;                  /* the clock ratio's remainder: -clock of the reference simulator, in 1/master units (what the processor is behind the S-CPU) */
  DevRef cost, exec;
  QmEntry held;               /* the step (or run of idle steps) not yet in the log: the log takes it when the next step is not its continuation or at the end of a catch-up */
  /* the instruction in progress (device-CPU block data): its step list predicted before it ran (the leaf's decode-ahead), the unit built from it, and where the recorded steps are */
  SfxStepPred pred[SFX_PRED_MAX];
  int npred;                  /* steps predicted: -1 not predictable (checked no further), -2 none (before the first instruction, or the last one ended) */
  unsigned kpred;             /* steps recorded of the instruction (a cut one keeps counting after its resume) */
  CoreDevUnit unit, idle_unit;   /* the unit being published (the steps recorded since the last publication: one cycle per step, its length in the log's clocks, one edge row per step start) and the run of idle quanta */
  CoreSched sched;            /* the publishing context core_publish_unit needs (as the SA-1's): this processor the only member; the S-CPU's catch-ups drive it, it has no timeline of its own */
  CoreDevPred dp[CORE_DEV_MAX_CYCLES]; uint32_t dplen[CORE_DEV_MAX_CYCLES];   /* the recorded steps (type, kind) and their lengths in the log's clocks */
  unsigned ndp;               /* steps recorded and not yet published */
  uint64_t win_g;             /* the processor's clock at the first of them */
  uint8_t inst, win_first;    /* an instruction is in progress (not an idle quantum); the recorded steps start it */
  uint64_t units, decoded, unpredicted;   /* statistics */
  uint64_t posted;            /* the time of the last TO_CPU entry */
  struct CoreSched *cpu_sched;
  void (*on_irq)(void *ctx, int level); void *on_irq_ctx;   /* the board: the S-CPU's IRQ line from the GSU */
  /* statistics (not state) */
  uint64_t accesses, catch_ups, steps, instructions, kind_steps[SFX_K_COUNT];
} CoreGsu;

/* `fx`: the cart's GSU; `cost`: the engine whose cost table charges every step; `exec`: the behavior variant (chosen when the leaf was created). 0 on failure. */
int core_gsu_init(CoreGsu *w, SuperFx *fx, DevRef cost, DevRef exec);
void core_gsu_free(CoreGsu *w);
void core_gsu_attach_sched(CoreGsu *w, struct CoreSched *s);
/* is the address the GSU's (the S-CPU's view of the Game Pak: I/O, RAM, ROM; WRAM and the S-CPU's own I/O excluded) */
int core_gsu_space(uint32_t a24);
/* does the access need the GSU at its clock now: registers always; RAM while the GSU runs or has an access in flight; ROM while the GSU owns it */
int core_gsu_timed(const CoreGsu *w, uint32_t a24);
uint8_t core_gsu_cpu_read(CoreGsu *w, uint32_t a24, uint8_t open_bus, uint64_t t);
void core_gsu_cpu_write(CoreGsu *w, uint32_t a24, uint8_t v, uint64_t t);
int core_gsu_cpu_peek(CoreGsu *w, uint32_t a24, uint8_t *out);   /* no side effects; 0 where nothing can be given (registers) */
uint64_t core_gsu_catch_up(CoreGsu *w, uint64_t target);
void core_gsu_bring(CoreGsu *w, uint64_t t);
/* the S-CPU's poll edge `limit` (core_scpu.h chip_poll[]): the processor caught up to it, then its line read: raised by `limit` and not yet consumed by the S-CPU = 1 and the raise's time, else 0 */
int core_gsu_catch_up_to_poll(CoreGsu *w, uint64_t limit, uint64_t *due);
static inline uint64_t core_gsu_clock(const CoreGsu *w) { return core_log_clock(&w->log); }
extern const QmParticipantOps core_gsu_ops;
#endif
