/*
 * aot_cycle_shapes: the ordered bus cycles of every 65816 instruction, as
 * interp816 performs them, for expanding a compiled instruction's cycles in
 * the right order from its start clock and the data addresses its paced
 * helpers captured (design: compiled-bus-log J3/J4).
 *
 * Nothing here is written by hand. The table is built by running every opcode
 * on interp816 itself over a probe bus (aot_shape_table_build), for each
 * M/X/E mode and each combination of the dynamic extras, and classifying each
 * bus event by address: the instruction's own bytes are fetches, bank 0 near S
 * is stack, everything else is data, an idle() callback is an internal cycle.
 * It cannot drift from the interpreter: tests/interp816/aot_cycle_shapes_test.c
 * checks it against interp816 on random state and pins a hash of the table.
 *
 * The table is unused by the runner until the cycle record (J4) lands.
 */
#ifndef AOT_CYCLE_SHAPES_H
#define AOT_CYCLE_SHAPES_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    AOT_CY_FETCH_OP = 0,   /* the opcode byte (idx 0) */
    AOT_CY_FETCH_OPERAND,  /* an operand byte, at PB:(PC + idx), in bus order (a JSR's last one follows its pushes) */
    AOT_CY_DATA_READ,      /* idx-th data access (pointer reads and vector reads count as data) */
    AOT_CY_DATA_WRITE,
    AOT_CY_STACK_READ,     /* idx-th stack access (a pull); stack accesses count separately from data */
    AOT_CY_STACK_WRITE,    /* a push */
    AOT_CY_INTERNAL        /* no access (6 clocks); takes the previous cycle's address */
} AotCycleKind;

/* One bus cycle. `idx`: fetch byte offset, or the access ordinal within its class (data, stack) in program order.
 * A 16-bit access through interp816's readWord/writeWord is two cycles with the same idx and word = 1; `hi` says
 * which byte this cycle touches (the high byte first for a read-modify-write's write-back). */
typedef struct { uint8_t kind, idx, word, hi; } AotCycle;

#define AOT_SHAPE_MAX_CYCLES 16
typedef struct {
    uint8_t n;        /* bus cycles, internal ones included: equals interp816's cycle count */
    uint8_t n_data;   /* data accesses (a word counts once) */
    uint8_t n_stack;  /* stack accesses */
    uint8_t len;      /* bytes fetched */
    AotCycle c[AOT_SHAPE_MAX_CYCLES];
} AotShape;

/* Dynamic extras (the clocks the emitter charges with cpu_add_aot_master_cycles); each may add or move internal cycles. */
enum {
    AOT_X_DL    = 1,  /* D.l != 0 (any direct page mode) */
    AOT_X_CROSS = 2,  /* abs,X / abs,Y / (dp),Y read crossed a page (no effect on writes or when index is 16-bit) */
    AOT_X_TAKEN = 4,  /* branch taken */
    AOT_X_COUNT = 8
};

/* Modes: 0 = emulation, 1 = M1X1, 2 = M1X0, 3 = M0X1, 4 = M0X0 (native). */
#define AOT_MODES 5
static inline unsigned aot_shape_mode(bool e, bool m, bool x) { return e ? 0u : 1u + (m ? 0u : 2u) + (x ? 0u : 1u); }

typedef struct {
    uint16_t index[256][AOT_MODES][AOT_X_COUNT];  /* into shapes */
    uint8_t  mask[256][AOT_MODES];                /* extras that matter to this opcode in this mode */
    AotShape *shapes;
    unsigned nshapes;
} AotShapeTable;

AotShapeTable *aot_shape_table_build(void);      /* probes interp816; ~10k opcode runs */
void aot_shape_table_free(AotShapeTable *t);
uint64_t aot_shape_table_hash(const AotShapeTable *t);  /* FNV-1a over every index entry's shape */
const AotShape *aot_shape_table_lookup(const AotShapeTable *t, uint8_t opcode, bool e, bool m, bool x, unsigned extras);

/* The process-wide table, built on first use (call aot_cycle_shapes_init once from one thread at startup to avoid a
 * racy first use). Extras bits that do not matter to the opcode are ignored. */
void aot_cycle_shapes_init(void);
const AotShape *aot_cycle_shape(uint8_t opcode, bool e, bool m, bool x, unsigned extras);
unsigned aot_cycle_shape_extras_mask(uint8_t opcode, bool e, bool m, bool x);

/* Expansion: the shape's cycles in bus order with addresses. data/stack: the captured accesses in program order
 * (`lo`, and `hi` for a word access: the address of its second byte). Returns the cycle count (== s->n).
 * Internal cycles take the previous cycle's address. */
typedef struct { uint32_t lo, hi; } AotAccess;
typedef struct { uint8_t kind; bool read; uint32_t addr; } AotBusCycle;
unsigned aot_shape_expand(const AotShape *s, uint32_t pc24, const AotAccess *data, const AotAccess *stack,
                          AotBusCycle out[AOT_SHAPE_MAX_CYCLES]);

#endif
