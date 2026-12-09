/* ih_tier.h: the tier-equality scaffold (spec.md I6: "interpreted and compiled execution produce the same log, same state at every instruction edge").
 *
 * A program is data: a model pair, initial registers, code bytes, a memory background, scripted events and a step count. A backend runs a program and
 * returns its trace (the published log, the bus accesses with values, the CPU state at every instruction edge). ih_tier_compare() compares two traces
 * entry by entry and edge by edge and says where the first difference is.
 *
 * Backends: the interpreted tier (the fixture: core_scpu on interp816) and the COMPILED tier, ih_backend_compiled(), which is a STUB until the new emitter
 * exists: ih_compiled_stub.c defines it as a stand-in that runs the interpreter again on a separate instance, and says so (is_stub). When the emitter's
 * backend arrives, that one file is replaced by a function that compiles the program and runs it; no test changes. Planted-difference backends (ih_plant)
 * wrap a backend and change one thing in its trace, to prove the comparison sees it. */
#ifndef IH_TIER_H
#define IH_TIER_H
#include "ih_fixture.h"

typedef enum IhEventKind { IH_EVT_IRQ = 0, IH_EVT_NMI, IH_EVT_REFRESH, IH_EVT_HDMA } IhEventKind;
typedef struct IhProgramEvent { IhEventKind kind; uint64_t due; } IhProgramEvent;
#define IH_PROG_MAX_EVENTS 8
typedef struct IhProgram {
  const char *name, *behavior, *timing;
  IhRegs regs; uint32_t load_addr; const uint8_t *code; unsigned ncode;
  int bg_fill; uint32_t bg;           /* bg_fill: every unwritten byte is `bg`; else a hash of (seed bg, address) */
  int fast; unsigned nsteps;
  IhProgramEvent ev[IH_PROG_MAX_EVENTS]; unsigned nev;
} IhProgram;

typedef struct IhTrace {
  IhEntry *entry; unsigned nentry;
  IhBus *bus; unsigned nbus;
  IhPoint *point; unsigned npoint;    /* npoint = steps run + 1 */
  char err[200];                      /* a core failure ("" none) */
} IhTrace;

typedef struct IhTierBackend {
  const char *name;
  int is_stub;
  int (*run)(const struct IhTierBackend *self, const IhProgram *prog, IhTrace *out);   /* 1 ok (also when the trace holds a core failure) */
} IhTierBackend;
const IhTierBackend *ih_backend_interpreted(void);
const IhTierBackend *ih_backend_compiled(void);    /* ih_compiled_stub.c */
void ih_trace_free(IhTrace *t);

typedef struct IhDiff { int differs; char what[480]; unsigned entry, point; } IhDiff;
/* Compares a (the reference tier) with b. differs = 0 when the logs agree entry by entry (start, length, address, access type, kind, event flag), the bus
 * accesses agree (type, address, value), and every instruction edge agrees (registers and flags, clock, entries logged, shape entry, idleIRQ variant). */
int ih_tier_compare(const IhTrace *a, const IhTrace *b, IhDiff *d);

typedef enum IhPlantKind { IH_PLANT_NONE = 0, IH_PLANT_LENGTH, IH_PLANT_START, IH_PLANT_ADDR, IH_PLANT_TYPE, IH_PLANT_DROP, IH_PLANT_EXTRA, IH_PLANT_REG, IH_PLANT_FLAG,
                           IH_PLANT_POINT_CLOCK, IH_PLANT_BUSVALUE, IH_PLANT_VARIANT, IH_PLANT_COUNT } IhPlantKind;
const char *ih_plant_name(IhPlantKind k);
/* A backend that runs `inner` and then plants `kind` at entry/edge/access number `index` of its trace (clamped to the last). */
typedef struct IhPlanted { IhTierBackend base; const IhTierBackend *inner; IhPlantKind kind; unsigned index; } IhPlanted;
void ih_plant(IhPlanted *p, const IhTierBackend *inner, IhPlantKind kind, unsigned index);
#endif
