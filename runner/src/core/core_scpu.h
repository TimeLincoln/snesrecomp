/* core_scpu.h: the S-CPU participant on interp816 through a wrapper (spec.md section 9.1: interp816 is unchanged; the core adapts).
 *
 * An S-CPU step: decode the next instruction's shape key and extras from interp816 itself (interp816_decodeStart: the cycles known
 * before it runs) or take an interrupt entry key when one is pending and not masked; run the opcode on a recording bus, which gives
 * the access list in bus order; give each cycle its clocks from the timing model's bus rows (shape_model.h, data) and expand the
 * unit's edges from the device's 65816 shape table (shape65_edges_at: the model's cut rules over these cycles); publish the unit
 * through the scheduler (core_publish_unit) so events due inside it cut it at its edges. Effects of the instruction on machine state
 * happen when it is decoded and run. A halt with bus effects (general DMA, HDMA) whose edge comes before one of the instruction's accesses is
 * published for real before that access is made (spec 4.2: publish_upto(edge), insert(event), then the access; the rest of the unit is
 * published at its end, resumed from that prefix), so every access after a halt's edge sees what the halt did, in both tiers. (Option C of
 * spec 4.6, an SA-1 board's beam points inside an instruction, is not modeled here: TODO(chips/DMA agents).)
 *
 * The S-CPU's one time account is its log's (core_log.h); the participant header's clock and frontier mirror it (core_part_sync). */
#ifndef CORE_SCPU_H
#define CORE_SCPU_H
#include "core_bus.h"
#include "core_dev_cpu.h"
#include "core_events.h"
#include "core_segment.h"
#include "interp816.h"
#include "shape65.h"
#include "shapes/device_shapes.h"
#include "shapes/dma_shape.h"
#include "shapes/halt_shapes.h"
#include "shapes/bus_timing.h"
#include "shapes/scpu_timing.h"

#define CORE_SCPU_MAX_CYCLES CORE_DEV_MAX_CYCLES
#define CORE_SCPU_MAX_EDGES CORE_DEV_MAX_EDGES

/* the shared unit (core_dev_cpu.h): unit.shape = the device's table, unit.shape_key/extras the entry; owner = the S-CPU whose step it is (check builds compare its predicted halts at insertion) */
typedef CoreDevUnit CoreInsnUnit;

typedef struct CoreScpu {
  QmParticipant part;
  CoreLog log;
  Interp816 *cpu;
  CoreBus bus;
  const ShapeModel *model;
  const Shape65Table *table;
  Shape65EdgeCache *ecache;                  /* shape65_edges_cached: the unit edges memoized by (entry, cycle lengths); flushed when the table changes */
  uint32_t prev_cycle_len;                   /* clocks of the last bus cycle published (0 unknown): edge rows of start-relative checks use it */
  int fast;                                  /* MEMSEL: fast banks run at their fast speed */
  uint32_t last_pc24;                        /* PB:PC of the last instruction run (debug/trace) */
  CoreDevRec rec;                                /* the recording bus of the opcode being run (core_dev_cpu.h); fast = MEMSEL as the access starts */
  uint32_t last_key; unsigned last_extras;    /* shape entry of the last published unit (the compiled tier replays it by id) */
  uint8_t idle_armed, idle_irq_open;         /* the unit made last may become the idleIRQ variant at publication (core_scpu_idle_arm); an IRQ counts only when unmasked */
  uint8_t variant;                           /* the unit published last was re-formed as the variant (its cycle variant_cycle a read of PC) */
  uint8_t variant_cycle;                     /* the first cycle where the table's variant entry differs from the nominal one (the read of PC) */
  uint64_t wake_due[2];                      /* due of the IRQ [0] / NMI [1] that became wanted last (wai_after places its sample) */
  uint8_t wake_left;                         /* WAI: the wake was sampled; one more wait cycle, then the instruction or the entry (bsnes: the idle() after the loop) */
  CoreInsnUnit unit;                         /* the unit of the step in progress (one at a time per S-CPU) */
  /* the step in progress, for core_scpu_access_clock: its scheduler, start clock and shape entry (stepping: inside interp816_runOpcode) */
  CoreSched *step_sched; uint64_t step_start; uint32_t step_key; unsigned step_extras; uint8_t stepping;
  struct { uint32_t cycle, point; uint64_t clock; } acc[CORE_SCPU_MAX_CYCLES];   /* the clocks handed out in this step (checked after publication) */
  unsigned nacc;
  /* check builds: the halts the access clock predicted in this step (kind and due: the halt; edge, length) and whether publication placed each so.
   * A halt is named by what it is, not by its event object: a board plans a line's events into pooled objects (the first free slot), and the
   * walk's dry apply and publication can plan the lines a halt spans in another order (a DMA's bus effects catch the PPU up), so one line's halt
   * can sit in another object */
  struct { uint8_t kind; uint64_t due, edge, len; uint8_t placed; } pred[8];
  unsigned npred;
  uint64_t halts_checked[QM_EVENT_HALT_LAST - QM_EVENT_HALT_HDMA + 1];   /* predictions confirmed at placement, per halt kind (statistic) */
  /* check builds (statistic): the access clock's predictions through the owner's dry hook, [0] taking no event, [1] taking one or more; the
   * snapshots (dry_hook begin) they took; an FNV hash over the clocks the ones taking events handed out */
  uint64_t dry_calls[2], dry_snaps[2], dry_event_hash;
  CoreInsnUnit prov;                         /* scratch: the provisional unit of core_scpu_access_clock */
  /* the prefix of the step in progress published before an access (a halt with bus effects landed before it): `unit` holds it (its cycles up to
   * the access exact, the later ones placeholders until core_scpu_make_unit_speeds fills them and the publication resumes it) */
  uint8_t prefix;
  size_t step_first;                         /* the log's entry count at the step's start (the access-clock check reads the prefix too) */
  uint64_t effects_until;                    /* the guard of core_scpu_before_access: an event due at or before it may land before an access of the step */
  uint8_t wai_cycles, stp_cycles;            /* the cycles the execution model's unit gives WAI / STP (em_scpu_replace_len), 0: the interpreter's own sequence */
  uint32_t unit_bound;                       /* the most clocks one instruction unit can take under the model: CORE_SCPU_MAX_CYCLES of its slowest bus row */
  uint64_t cycles;                           /* S-CPU cycles of the units published (the math unit steps once per cycle) */
  void (*save_hook)(void *ctx, struct SaveLoadInfo *sli); void *save_ctx;   /* the board's block, after the S-CPU's own (bus-wrapper.md save layout) */
  void (*entry_hook)(void *ctx, unsigned cls); void *entry_ctx;
  /* optional (a board): around the access clock's walk, begin (1) saves the owner's state and the scheduler and turns bus effects off, end (0)
   * puts them back; the walk then applies the halts it places, so their lengths are publication's */
  void (*dry_hook)(void *ctx, int begin); void *dry_ctx;   /* after an interrupt entry unit is published (cls: S65_CLS_IRQ / _NMI): a level line still up re-raises */
  /* every chip with a line to the S-CPU that its execution-model row (gsu_line_at_poll, sa1_line_at_poll) enables: the board registers it with its catch-up function only (core_scpu_add_chip_poll).
   * At an instruction's own poll edge `limit` (chip_line_limit_of) each is caught up to it, then its line read: raised by `limit` and not yet consumed = 1 (and the raise's time), else 0.
   * in_log 0: the chip needs nothing of the S-CPU's cycles (the Super FX), called before the unit is published; 1: its costs read the S-CPU's published cycles (the SA-1's contention): called from
   * the idleIRQ choice, with the unit published up to its last cycle's start (the poll edge, the unit's edge map), the limit taken from the halts placed so far */
  struct CoreChipPoll { int (*catch_up)(void *chip, uint64_t limit, uint64_t *due); void *chip; uint8_t in_log; } chip_poll[2]; unsigned nchip_poll;
  uint8_t chip_peek; uint64_t chip_peek_due;   /* for the unit being published: the line is up at the instruction's own poll (the idleIRQ variant takes it) */
  uint64_t (*chip_line_at)(void *ctx, uint64_t t); void *chip_line_ctx;   /* a chip the S-CPU is also synchronized with at every scanline start (the row gsu_line_sync): the start of the scanline holding t; NULL: no such chip */
  /* the board: another device's interaction rules read the S-CPU's cycles (an SA-1: its contention reads the S-CPU's addresses). Blocks the compiled
   * tier runs merged then keep a current-block record and publish its cycles (spec 6.15, core_block_record.h), and an access for which
   * access_cut says so (the SA-1's space) cuts the block there: the members before are published, the member in progress becomes a step (published
   * up to its last edge at or before the access, core_scpu_publish_to_access), and merged mode resumes after it. */
  uint8_t cycles_read;
  int (*access_cut)(void *ctx, uint32_t a24); void *access_cut_ctx;
  /* the reference trace (core_reftrace.h): NULL off (the step tests this pointer once, at its end); set by the runner when its session opens */
  struct CoreRefTrace *trace;
} CoreScpu;

/* The index of the S-CPU cycle running now: inside a step the access being made (its place in the unit), else the next cycle. */
static inline uint64_t core_scpu_cycle_now(const CoreScpu *c) { return c->cycles + (c->stepping && c->rec.n ? c->rec.n - 1u : 0u); }
/* Create the S-CPU on `bus` under `model` (NULL: the selected model). Registers nothing. 0 on failure. */
int core_scpu_init(CoreScpu *c, const CoreBus *bus, const ShapeModel *model);
/* The same under an explicit (behavior, timing) pair (a state load that switches the run to the state's pair, core_run.h). */
int core_scpu_init_pair(CoreScpu *c, const CoreBus *bus, const ShapeModel *behavior, const ShapeModel *timing);
void core_scpu_free(CoreScpu *c);
/* Set registers for a test or a reset: PB:PC. */
void core_scpu_set_pc(CoreScpu *c, uint32_t pc24);
/* Build the unit of one execution from its shape entry and per-cycle access types (CORE_ACC_*) and addresses; 0 on failure. Every cycle takes
 * MEMSEL as it is now (c->fast). */
int core_scpu_make_unit(CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, const uint32_t *addr, unsigned n);
/* The same with MEMSEL per cycle (`fast[i]`, as the access started): a $420D write inside an instruction changes the speed of the accesses after
 * it only (bsnes sfc/cpu/memory.cpp: a cycle's speed is decided before its bus write). The interpreter step records it per access. */
int core_scpu_make_unit_speeds(CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, const uint32_t *addr, const uint8_t *fast, unsigned n);
/* The clocks of one recorded cycle of the entry key/extras (CORE_ACC_* type, address, MEMSEL as it started), from the cost model's rows: what a unit
 * charges it (core_scpu_make_unit_speeds) and a block record records (core_block_record.h). */
/* the length of the wait cycle the S-CPU's next step publishes (WAI, STP: the table's WAI_IDLE / STP_IDLE entry), 0 when its next step is not a wait cycle */
uint8_t core_scpu_wait_len(const CoreScpu *c);
uint8_t core_scpu_cycle_len(const CoreScpu *c, uint32_t key, unsigned extras, uint8_t type, uint32_t addr, int fast);
/* The access type (CORE_ACC_*) of a shape cycle kind (AOT_CY_*). */
static inline uint8_t core_scpu_kind_type(unsigned kind) {
  return kind == AOT_CY_INTERNAL ? CORE_ACC_IDLE : (kind == AOT_CY_DATA_WRITE || kind == AOT_CY_STACK_WRITE) ? CORE_ACC_WRITE : CORE_ACC_READ;
}
/* Whether recorded accesses `type[0..n)` are the entry's cycles: each the entry's access type, or, at a cycle where the entry's idleIRQ variant
 * (S65_X_IRQ) has a read, a read (interp816 reads PC there when an interrupt is pending as it runs the opcode). */
int core_scpu_cycles_valid(const CoreScpu *c, uint32_t key, unsigned extras, const uint8_t *type, unsigned n);
/* After an instruction unit is published (interpreted or compiled): bsnes decides an IRQ pending at the last cycle of SEI, CLI, PLP, REP and SEP by the I
 * flag from BEFORE the instruction changes it (lastCycle() runs before the flag's step: instructionSetFlag/ClearFlag, PullP, ResetP, SetP). interp816
 * records that flag for the next slot (Interp816.irqSample) only when the IRQ was already pending as it ran the opcode; an IRQ that is an event served
 * at the unit's end raises the line after the opcode ran. When the line is up after the unit, this records the flag the instruction started with
 * (`irq_open_start`: 1 open, 0 masked, -1 not known: nothing recorded) for the slot interp816 runs next (`next_pc24`, the instruction's successor), as
 * interp816_irqOpen reads it. */
void core_scpu_irq_sample_start(CoreScpu *c, uint32_t key, int irq_open_start, uint32_t next_pc24);
void core_scpu_add_chip_poll(CoreScpu *c, int (*catch_up)(void *chip, uint64_t limit, uint64_t *due), void *chip, int in_log);
int core_scpu_samples_i_before(unsigned op);   /* SEI CLI PLP REP SEP: the five opcodes of that rule */
/* Publish the unit made last; returns the clock after it. */
uint64_t core_scpu_publish(CoreSched *s, CoreMember *m, CoreScpu *c);
/* One instruction (or interrupt entry) published through the scheduler; returns the clock after it. */
uint64_t core_scpu_step(CoreSched *s, CoreMember *m, CoreScpu *c);
/* The scheduler's service at an instruction edge: the one compare, with the chip poll limit (core_scpu_step's; the compiled tier's edge calls it too). */
void core_scpu_service(CoreSched *s, CoreScpu *c);
int core_scpu_wait_step(CoreSched *s, CoreMember *m, CoreScpu *c, uint64_t *end);   /* one STP/WAI wait step (0: not waiting) */
/* The reset entry of the run's execution model (ShapeModel.reset): published before the first instruction (core_run_open), its cycles' lengths the cost
 * model's; leaves the registers as the model's reset does (S, P, E, D, DB, PB, PC). A model without one: nothing (the run starts at clock 0). 0: failed. */
int core_scpu_reset_entry(CoreSched *s, CoreMember *m, CoreScpu *c);
/* Step until the clock reaches `until`; returns the clock. The one compare per step is against the scheduler's next value. */
uint64_t core_scpu_run(CoreSched *s, CoreMember *m, CoreScpu *c, uint64_t until);
/* bsnes's idleIRQ (spec 5.3 cut rules; shape65.h S65_X_IRQ). Arm the unit made last (core_scpu_make_unit, nominal entry `key`/`extras`) when the instruction is one of the
 * opcodes whose internal last cycle becomes a read of PC under an interrupt pending at the sample point AND the model does it (SHP_IDLE_READS_PC in an interrupt
 * cut rule); `irq_open`: an IRQ counts only unmasked. Nothing is decided here: core_scpu_publish places every pending halt first (the ones landing before the last
 * cycle move its start, a locking one at it cancels an IRQ's sample), then takes the variant when an interrupt event is served at the unit's end as it then stands
 * (qm_unit_interrupt_taken: the model's sample point, locks, the end shifted by the halts placed) and re-forms the last cycle as a read of PC. Per instruction and in
 * composed blocks the choice is the same (a block that pending halts and interrupts could not both cut exactly is published member by member: core_bridge.h). */
void core_scpu_idle_arm(CoreScpu *c, uint32_t key, unsigned extras, int irq_open);
/* The clock of the bus access being made now (called from inside the bus during a step), at `point` clocks into its bus cycle: the step's
 * start + the cycles recorded so far + the lengths of the scheduled halts that publication will place at an allowed edge at or before that
 * point (spec 3.2 / bus-wrapper.md Q1: the same find_edge, on a provisional unit whose cycles after the access take placeholder lengths:
 * edges up to the access depend only on the cycles before it). An access outside a step gets the log clock + point. In check builds
 * the published log is compared after publication (core_fail on a difference), and every halt predicted here must be placed by the
 * publication at the predicted edge with the predicted length (core_fail otherwise; CoreScpu.halts_checked counts the confirmations). The caller says which point matters (a read's sample
 * point from its event table, 0 for a cycle start); no timing number lives here. */
uint64_t core_scpu_access_clock(CoreScpu *c, uint32_t point);
/* The same, and the step is published up to the access's point (spec 4.2's prefix: the events landing before it placed as publication places them, the
 * unit's cycles up to the point; the rest at the step's end, resumed from it). For a read another participant answers as of that clock (an S-CPU read of
 * SA-1 space, option A of spec 4.6, user 2026-12-09): the participant may then run to it. Outside a step: core_scpu_access_clock. */
uint64_t core_scpu_publish_to_access(CoreScpu *c, uint32_t point);
/* 1 when the access being made (nrec - 1 of the step) is the step's next-to-last cycle: the cycle after it is the instruction's last */
int core_scpu_access_next_to_last(const CoreScpu *c);
int core_scpu_access_is_last(const CoreScpu *c);   /* the access being made is the instruction's last cycle */
/* Before access nrec-1 of a step (interpreted: the recording bus; compiled: ce_fetch/ce_rd/ce_wr) is made: every pending halt with bus effects
 * (general DMA, HDMA; a refresh has none) that publication lands at an edge at or before the access's cycle start is published there for real, in
 * time order with the events before it (spec 4.2). The guard is one compare against the scheduler's next value; the slow path finds nothing to do
 * unless such a halt is due by the access's cycle start. core_scpu_access_clock does the same at its sample point. */
void core_scpu_effects_slow(CoreScpu *c);
static inline void core_scpu_before_access(CoreScpu *c) {
  if (__builtin_expect(c->stepping && c->step_sched->next <= c->effects_until, 0)) core_scpu_effects_slow(c);
}
/* The step's start for the access clock and the access hooks (core_scpu_step and the compiled tier's ce_begin/ce_demote; inline: a module links only ce_* glue).
 * A prefix left unpublished by the step before is caught where the next unit is made (another shape entry or other cycles: core_fail). */
static inline void core_scpu_step_begin(CoreScpu *c, CoreSched *s, uint32_t key, unsigned extras) {
  c->step_sched = s; c->step_start = core_log_clock(&c->log); c->step_key = key; c->step_extras = extras; c->stepping = 1;
  c->step_first = c->log.first_seq + c->log.count;
  c->effects_until = c->step_start + c->unit_bound;
}
/* Interrupt events whose take callback raises the line in interp816 (taken at the next instruction edge by the entry unit). */
void core_scpu_irq_init(CoreInterruptEvent *e, CoreScpu *c, QmKind kind, uint64_t due, uint8_t level);
extern const QmParticipantOps core_scpu_ops;
#endif
