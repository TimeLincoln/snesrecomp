/* shape65: the 65816 shape table with edges, one per timing model (shape_model.h).
 *
 * Generated only by running interp816 on a probe bus (through its read/write/idle callbacks); nothing is written by hand and
 * interp816 is not changed. The instruction cycle lists come from aot_cycle_shapes' probe (the same technique, shared by every model);
 * this module adds, by more probing: the interrupt entries (IRQ, NMI) and the WAI/STP idle entries as their own entries, the per-opcode
 * check that no dynamic input besides the named extras changes the bus sequence, and the observation that a pending interrupt is
 * taken only at an instruction end. Edges are then the model's cut rules (data, with their evidence) applied to those observed
 * cycles.
 *
 * Key (QmShapeTable key): opcode | mode << 8 | class << 11 | static_extras << 16, where mode = aot_shape_mode (0 emulation, 1..4 native
 * M/X) and class = S65_CLS_*. Lookup `extras` (S65_X_*) are OR-ed with the key's static extras: the extras a block member resolves at
 * execution. Extras:
 *   S65_X_DL     D.l != 0                 runtime (register D)
 *   S65_X_CROSS  index page cross         runtime (index register + base); a taken branch across a page in E mode
 *   S65_X_TAKEN  branch taken             runtime (flags), static when the compiler resolved the branch
 * Static in the key: opcode, M, X, E (E is static per code variant; today's CpuAotBlkInsn.mx does not carry it: listed in the
 * tests). Interrupt entries (IRQ/NMI) are events (runtime); WAI/STP idle entries have no cycles (the wait is an event). The E-mode page cross of a taken short branch (the nine branches and BRA) is the CROSS extra: bsnes adds one internal cycle there (interp816 since fix/interp-bsnes); in native modes it is not a bit.
 */
#ifndef SNES_SHAPE65_H
#define SNES_SHAPE65_H
#include <stdint.h>
#include <stdbool.h>
#include "aot_cycle_shapes.h"
#include "shape_model.h"

enum { S65_CLS_INSN = 0, S65_CLS_IRQ, S65_CLS_NMI, S65_CLS_WAI_IDLE, S65_CLS_STP_IDLE, S65_CLS_COUNT };
enum { S65_X_DL = 1, S65_X_CROSS = 2, S65_X_TAKEN = 4, S65_X_COUNT = 8,
       /* bsnes's idleIRQ: an interrupt pending at the start of the last cycle of a 2-cycle implied opcode turns its internal cycle into a read of PC.
        * Runtime (the event decides), only meaningful for opcodes with shape65_irq_idle_reads_pc; ignored for the others. Not one of the dense
        * combinations of the three table extras above: the variants have their own region (one entry per opcode and mode). */
       S65_X_IRQ = 8 };
#define S65_KEY(op, mode, cls, xs) ((uint32_t)(op) | ((uint32_t)(mode) << 8) | ((uint32_t)(cls) << 11) | ((uint32_t)(xs) << 16))

typedef struct S65Extra { const char *name; unsigned bit; bool runtime; const char *note; } S65Extra;
extern const S65Extra s65_extras[3];

/* One shape: the bus cycles in order as interp816 performs them, and what interp816 reports as its cycle count (differs from n for
 * the interrupt entries: the interpreter reports the entry's cycles but makes no bus access for the two internal ones). */
typedef struct S65Shape { AotShape sh; uint8_t used; } S65Shape;

typedef struct Shape65Base Shape65Base;   /* the model-independent part: cycle lists, extras masks, observations */
typedef struct Shape65Table Shape65Table;

/* The model's table (built on first use, then cached on the model). Never freed before exit; tests may free with shape65_free. */
const Shape65Table *shape65_for(const ShapeModel *m);
Shape65Table *shape65_build(const ShapeModel *m);   /* a private build (the cached one is shape65_for) */
void shape65_free(Shape65Table *t);
const QmShapeTable *shape65_desc(const Shape65Table *t);
const Shape65Base *shape65_base(const Shape65Table *t);

const S65Shape *shape65_lookup(const Shape65Table *t, uint32_t key, unsigned extras);
const QmEdge *shape65_edges(const Shape65Table *t, uint32_t key, unsigned extras, unsigned *n);
uint32_t shape65_length(const Shape65Table *t, uint32_t key, unsigned extras);   /* nominal clocks: fetch/data/stack at WRAM speed, internal at the model's */
uint64_t shape65_hash(const Shape65Table *t);
uint32_t shape65_nkeys(const Shape65Table *t);       /* dense keys (every opcode x mode x extras, plus the special entries) */
uint32_t shape65_ndistinct(const Shape65Table *t);   /* distinct shapes */
uint32_t shape65_edge_lists(const Shape65Table *t);  /* distinct edge lists */
unsigned shape65_extras_mask(const Shape65Table *t, uint8_t op, unsigned mode);   /* extras that matter to the opcode */
/* Observations (probed): a pending IRQ/NMI raised at any cycle boundary inside the instruction is not taken inside (1 = taken inside: never), and is taken at the next instruction. */
bool shape65_irq_taken_inside(const Shape65Table *t, uint8_t op, unsigned mode);
bool shape65_irq_taken_at_end(const Shape65Table *t, uint8_t op, unsigned mode);
/* bsnes's idleIRQ: an interrupt pending in the last cycle of a 2-cycle implied opcode turns that internal cycle into a read of PC
 * (observed). The entry with that cycle is the key with the S65_X_IRQ extra; whether a model does it, and when "pending" is sampled, is the
 * model's interrupt cut rule (shape_model.h SHP_IDLE_READS_PC). */
bool shape65_irq_idle_reads_pc(const Shape65Table *t, uint8_t op, unsigned mode);
/* The model-independent cycle lists are shared by every model's table (same storage). */
const void *shape65_shared_storage(const Shape65Table *t);

/* Exact edges with the cycles' real lengths (len[i] per cycle, as the caller's bus gives them) instead of the nominal ones. */
unsigned shape65_edges_at(const Shape65Table *t, uint32_t key, unsigned extras, const uint8_t *len, QmEdge *out, unsigned cap, uint32_t *length);
/* The cycle count of the entry as the interpreter reports it. */
unsigned shape65_used(const Shape65Table *t, uint32_t key, unsigned extras);
#endif
