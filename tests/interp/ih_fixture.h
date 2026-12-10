/* ih_fixture.h: the interp harness fixture, the one way the harness makes an S-CPU (spec.md 10.2 smoke tier; tests/interp).
 *
 * The S-CPU is created only through core_scpu_init (which makes the interp816 instance itself), with the timing model chosen BY NAME through the model
 * registry: a behavior model and a timing model (spec 6.2a, 6.2b, 6.2f; "bsnes", "fpga", "mesence"), mixed pairs included. The fixture runs the same
 * resolver the runner does (SNESRECOMP_EXEC_MODEL / SNESRECOMP_COST_MODEL, shape_model_current / shape_behavior_current) so a pair is exactly what a run
 * with those switches would build; the switches are restored afterwards.
 *
 * Synthetic memory: a sparse overlay (pokes and writes) over a background that is either a hash of (seed, address) or one fill byte. Nothing is mapped:
 * every address of the 24-bit space reads. Writes land in the overlay and are recorded with their value, in bus order.
 * Scripted events: IRQ and NMI line changes and halts (refresh, HDMA, DMA) at given master clocks, scheduled before the step that publishes them (the
 * lookahead cap, spec I4). Observation: the published log (units, cycles, events), the bus accesses with values, and the CPU state at every instruction
 * edge (point 0 = before the first step, point i = after step i).
 *
 * One instance is reusable: ih_reset() empties everything but the model. A core failure (core_fail) does not abort: the step returns 0 and
 * ih_error() has the message. */
#ifndef IH_FIXTURE_H
#define IH_FIXTURE_H
#include <stddef.h>
#include <stdint.h>
#include "ih_types.h"
#include "core_scpu.h"

typedef struct Ih Ih;

typedef struct IhEntry {      /* one published log entry */
  uint64_t start, length;
  uint32_t addr;              /* the bus address of a cycle entry */
  uint8_t type;               /* IH_EV_R / IH_EV_W / IH_EV_I for a cycle; 0 for an event entry (halt) */
  uint8_t event;              /* nonzero: an event entry (a halt), not a cycle of the instruction stream */
  uint16_t kind;              /* QmKind of the entry as published */
  uint32_t step;              /* the step (instruction or entry) that published it; a halt is the step it landed in */
} IhEntry;
typedef struct IhBus { uint8_t type; uint32_t addr; uint8_t value; } IhBus;   /* a read or write that reached the bus (internal cycles do not) */
typedef struct IhPoint {      /* the CPU at an instruction edge */
  IhRegs regs;
  uint64_t clock;             /* log clock */
  unsigned nentries, nbus;    /* log and bus-record sizes at this point */
  uint32_t pc24;              /* PB:PC of the instruction that ran to reach this point (0 at point 0) */
  uint32_t key; unsigned extras;   /* the shape entry that unit used (core_scpu last_key / last_extras) */
  uint8_t variant;            /* the unit was re-formed as the idleIRQ variant */
  uint8_t irq_wanted, nmi_wanted;  /* the lines at the CPU after the step */
  uint8_t partial;            /* a member inside a block published merged, before the block's publication: clock and log sizes are not the edge's */
} IhPoint;

typedef enum IhHalt { IH_HALT_REFRESH = 0, IH_HALT_HDMA_LINE, IH_HALT_HDMA_INIT, IH_HALT_DMA } IhHalt;
enum { IH_BG_HASH = 0, IH_BG_FILL = 1 };

/* behavior / timing: model names in the registry; NULL = bsnes. NULL result: unknown name, or not available in this build (ih_new_error()). */
Ih *ih_new(const char *behavior, const char *timing);
const char *ih_new_error(void);
void ih_free(Ih *h);
const char *ih_behavior(const Ih *h);
const char *ih_timing(const Ih *h);
const char *ih_error(const Ih *h);         /* the last core failure, "" none */
/* Build-time: does this build's interp816 have the mesence behavior variant (feat/interp-mesence)? */
int ih_have_mesence_behavior(void);

void ih_reset(Ih *h);                      /* empty log, no scripted events, memory cleared (hash background, seed 0), registers zero in E mode */
void ih_mem_background(Ih *h, int mode, uint32_t seed_or_byte);
void ih_poke(Ih *h, uint32_t addr24, uint8_t v);
void ih_load(Ih *h, uint32_t addr24, const uint8_t *bytes, unsigned n);
uint8_t ih_peek(const Ih *h, uint32_t addr24);

void ih_set_regs(Ih *h, const IhRegs *r);  /* also point 0 */
IhRegs ih_regs(const Ih *h);
void ih_set_fast(Ih *h, int memsel_fast);
void ih_line_irq(Ih *h, int level);        /* the line is high at the CPU before the next step (no event) */
void ih_line_nmi(Ih *h, int level);

int ih_script_irq(Ih *h, uint64_t due, int level);   /* the IRQ line changes at master clock `due` (a scheduler event) */
int ih_script_nmi(Ih *h, uint64_t due, int level);
int ih_script_halt(Ih *h, IhHalt kind, uint64_t due, unsigned work);   /* work: clocks of DMA work for an HDMA line */

int ih_step(Ih *h);                        /* one instruction or interrupt entry, published through the scheduler; 0 on a core failure */
int ih_run(Ih *h, unsigned nsteps);
/* A step made by another tier (the compiled one, tests/interp/ih_compiled.c): ih_step_begin at the instruction's start (its first log entry and
 * PB:PC), ih_step_end after its publication (the log converted, the edge's point taken); 0 on a core failure since the begin. ih_step is
 * begin + core_scpu_step + end. The core objects, for a backend that drives them itself: */
void ih_step_begin(Ih *h);
int ih_step_end(Ih *h);
CoreSched *ih_sched(Ih *h);
CoreScpu *ih_scpu(Ih *h);
CoreMember *ih_member(Ih *h);
void ih_mark_partial(Ih *h);
void ih_sync_log(Ih *h);                   /* convert log entries published after the last step's end (a merged block flushed at an exit) */               /* the last point is inside a merged block (IhPoint.partial) */
int ih_run_until(Ih *h, uint64_t clock);

unsigned ih_nentries(const Ih *h);
const IhEntry *ih_entries(const Ih *h);
unsigned ih_nbus(const Ih *h);
const IhBus *ih_bus(const Ih *h);
unsigned ih_nsteps(const Ih *h);
const IhPoint *ih_point(const Ih *h, unsigned i);   /* 0 .. ih_nsteps */
uint64_t ih_clock(const Ih *h);
unsigned ih_step_first_entry(const Ih *h, unsigned step);   /* index of the first log entry of step `step` (0-based) */
#endif
