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
 * The runner uses it through the per-instruction access record below (aot_record_expand), checked against interp816's
 * replay of the same instruction; nothing logs it yet (J6).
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
    AOT_X_CROSS = 2,  /* abs,X / abs,Y / (dp),Y read crossed a page (no effect on writes or when index is 16-bit); a taken branch
                     in emulation mode (BRA included) whose target is on another page (one more internal cycle) */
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


/* The access record of one compiled instruction: what the compiled code itself knows at run time, captured by the paced
 * helpers (cpu_read/write8/16_paced) in program order, and enough of the start state to pick the shape. Expanded at the
 * next instruction boundary into the exact cycle list. `charges` counts the emitted code's cpu_add_aot_master_cycles
 * calls: the first is the static precharge, each later one a dynamic extra (D.l != 0, page cross, branch taken). A branch
 * the compiler resolved statically has its taken cycle in the precharge: it is recognised by `next_pc24` != the fall-through. */
#define AOT_REC_MAX_ACCESSES 8
typedef struct { uint32_t addr; uint8_t width, write; } AotRecAccess;  /* addr: bank:offset of the first byte; width 1 or 2 */
typedef struct {
    uint64_t start;       /* master clock at the instruction's start */
    uint32_t pc24;
    uint8_t  e, m, x, dl; /* flags at the start; dl: D.l != 0 */
    uint8_t  charges;
    uint8_t  taken_hint;  /* a conditional branch with one charge: 0 = unknown (decided by next_pc24), 1 = not taken, 2 = taken */
    uint16_t pre_clocks;  /* clocks of the first (static) charge */
    uint32_t next_pc24;   /* where the next instruction starts (set at the boundary, before expansion) */
    uint8_t  n;           /* accesses captured (may exceed AOT_REC_MAX_ACCESSES: then the record is unusable) */
    AotRecAccess acc[AOT_REC_MAX_ACCESSES];
} AotRecord;

/* The cycles of the instruction in bus order so far, as the interpreter has logged them when its latest data/stack access
 * is the last one the record has (a partial record: the accesses the helpers have reported up to now, the extras charged
 * so far): returns the count of cycles through the last cycle of the last captured access, 0 with none. The cycles are
 * the leading ones of the full expansion when the extras charged later add none before that access. */
unsigned aot_record_expand_prefix(const AotRecord *r, uint8_t opcode, AotBusCycle out[AOT_SHAPE_MAX_CYCLES], int *why);

enum { AOT_REC_OK = 0, AOT_REC_BAD_CHARGES, AOT_REC_BAD_EXTRAS, AOT_REC_OVERFLOW, AOT_REC_BAD_ACCESSES };

/* Expand a record of the instruction whose opcode byte is `opcode` into its bus cycles, in bus order, with addresses.
 * Returns the cycle count, or 0 and *why = AOT_REC_* when the record does not fit the instruction's shape (the number
 * or width of captured accesses, or extras the shape does not have). Pure: no bus access. */
unsigned aot_record_expand(const AotRecord *r, uint8_t opcode, AotBusCycle out[AOT_SHAPE_MAX_CYCLES], int *why);

/* ---- Pattern locks (designs/sa1-pattern-locks.md) ----
 * What the SA-1's ownership timeline needs of one compiled instruction: for each bus cycle its length in master clocks and the
 * shared memory its address is on, nothing else. Built from the shape (the instruction's fetch cycles are static: their
 * address, memory and speed, FastROM or not, come from the pc alone; internal cycles are 6 clocks on the address before) and
 * the captured data addresses (the dynamic cycles only). Equal, cycle for cycle, to what aot_record_expand + the speed of
 * each address give (tests/sa1/sa1_pattern_lock_test.c, tests/interp816/aot_cycle_shapes_test.c). */
enum { AOT_MEM_OTHER = 0, AOT_MEM_ROM = 1, AOT_MEM_BWRAM = 2, AOT_MEM_IRAM = 3 };   /* the SA-1's SA1_MEM_* */
#define AOT_LOCK_MAX AOT_SHAPE_MAX_CYCLES
typedef struct {
    uint8_t  n;                       /* cycles */
    uint8_t  len[AOT_LOCK_MAX];       /* clocks of each */
    uint8_t  mem[AOT_LOCK_MAX];       /* AOT_MEM_* it holds (an internal cycle: the previous cycle's) */
    uint16_t own;                     /* sum of len */
    uint32_t first_addr;              /* the opcode fetch */
    uint32_t last_addr;               /* the address on the bus after the last cycle (the last non-internal cycle's) */
} AotLockCycles;

/* The shared memory a S-CPU bus address is on, as the SA-1's log classifies it (sa1.c cpu_memory). */
unsigned aot_lock_mem_class(uint32_t address);
/* cpu_region_speed for either MEMSEL state. */
unsigned aot_region_speed_for(uint32_t address, bool fastrom);
/* The extras bits of a record (the part of aot_record_expand that picks the shape). */
bool aot_record_extras(const AotRecord *r, uint8_t opcode, unsigned *extras, int *why);
/* From an expansion (the reference path). */
bool aot_lock_from_cycles(const AotBusCycle *c, unsigned n, bool fastrom, AotLockCycles *out);
/* From a record: instructions with no data or stack access come from a cache keyed by (pc, opcode, mode, extras, MEMSEL) with
 * no expansion; the rest expand the record. False (with *why) when the record does not fit the instruction. */
bool aot_lock_from_record(const AotRecord *r, uint8_t opcode, bool fastrom, AotLockCycles *out, int *why);

/* A block shape composed from its instructions' shapes, for blocks of more than one instruction. cycle.dyn: the cycle's
 * address is captured at run time (data or stack access), so its memory and length are not known here; a static cycle has
 * them for both MEMSEL states. An internal cycle after a dynamic one has mem = 0xff (the previous cycle's). */
#define AOT_BLOCK_MAX_CYCLES 256
typedef struct { uint32_t pc24; uint8_t opcode, e, m, x; uint8_t extras; } AotBlockInsn;
typedef struct { uint8_t kind, dyn, mem, len_slow, len_fast; } AotBlockCycle;
typedef struct {
    uint16_t n;
    AotBlockCycle c[AOT_BLOCK_MAX_CYCLES];
} AotBlockShape;
bool aot_block_shape_compose(const AotBlockInsn *insns, unsigned ninsn, AotBlockShape *out);

#endif
