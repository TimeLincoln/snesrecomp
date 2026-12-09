/* core_bridge.h: the tier bridge API the compiled tier uses (spec.md 7.5; architecture.md Rules 2, 3, 6).
 *
 *   core_bridge_next(b)              the scheduler's next-event value: the ONE compare per instruction or block (Rule 6/I8)
 *   core_bridge_publish_insn(...)    publish one compiled instruction by shape id: key + extras name the table entry, the compiled
 *                                    code supplies the address of each cycle (it emits them); clocks and edges come from the table
 *                                    and the timing model, so events due inside cut it at its shape's edges exactly as in the
 *                                    interpreter (Both tiers identical, I6)
 *   core_bridge_publish_block(...)   publish a merged block by its QmBlockDef (shape ids + pcs): its edges are its members' edges
 *                                    in sequence (qm_block_compose_edges); one entry per piece (block start + length)
 *   core_bridge_handback(...)        at an instruction edge, hand the machine state to the interpreter, which continues with
 *                                    core_scpu_step; core_bridge_take_state is the reverse (compiled code resumes from interp state)
 *
 * The bridge names no chip: it works on a CoreMember's unit builder through its device's shape tables. Today it serves the S-CPU
 * wrapper (core_scpu.h); a chip wrapper that publishes compiled units provides the same three calls on its own unit builder. */
#ifndef CORE_BRIDGE_H
#define CORE_BRIDGE_H
#include "core_scpu.h"

#define CORE_BRIDGE_MAX_MEMBERS 256   /* a block that must be cut (an interrupt lands in it) is re-composed from at most this many members */
typedef struct CoreBridge {
  CoreSched *s; CoreMember *m; CoreScpu *c;
  int irq_masked;                        /* -1: not handed; 0/1: the I flag the instruction started with (core_bridge_set_irq_mask) */
  int memsel_start;                      /* -1: not handed; 0/1: the MEMSEL the block started with (core_bridge_set_memsel) */
  QmBlockDef cut;                        /* the prefix of a block that an interrupt cut (blk->def points here after a cut) */
  QmBlockMember cut_member[CORE_BRIDGE_MAX_MEMBERS];
} CoreBridge;

typedef struct CoreMachineState {   /* what crosses at an instruction edge */
  uint32_t pc24;
  uint16_t a, x, y, sp, dp;
  uint8_t db, flags;                /* flags: the P byte (interp816_getFlags) */
  uint8_t e;                        /* emulation mode */
} CoreMachineState;

/* The I flag the next published instruction STARTED with (the bsnes old-flag rule), handed over by the compiled code, which has already run it; valid for one publication.
 * Without it the interpreter state's flag is used only when the instruction changes no I flag; SEI and CLI published without it fail loudly, and so do PLP, REP and SEP
 * while an IRQ is up or scheduled (an IRQ raised at their end is taken or held by the flag they started with: core_scpu_irq_sample_start); a block with a member that
 * changes I and a pending IRQ is refused (the members are published one by one). A pending IRQ makes the idleIRQ variant only when unmasked. */
void core_bridge_set_irq_mask(CoreBridge *b, int masked);
/* The MEMSEL the next published block STARTED with, handed over by the compiled code, which has already run it; valid for one publication. A block is composed at the
 * S-CPU's MEMSEL (CoreScpu.fast), the same input per-instruction publication charges its bus rows at, and MEMSEL cannot change inside a block. If the handed value
 * differs from the S-CPU's (a member wrote $420D), core_bridge_publish_block refuses (0, nothing published) and the caller publishes the members one by one. */
void core_bridge_set_memsel(CoreBridge *b, int memsel);
void core_bridge_init(CoreBridge *b, CoreSched *s, CoreMember *m, CoreScpu *c);
static inline const uint64_t *core_bridge_next(const CoreBridge *b) { return core_sched_next_ptr(b->s); }
static inline uint64_t core_bridge_clock(const CoreBridge *b) { return core_log_clock(b->m->log); }
/* The compiled code's compare: nonzero when an event is due at or before the clock plus `len` clocks, so the slow (segmenting) path must run. An event due
 * exactly at the end is served by the unit's end row (core_scpu_publish), as at a member end inside a block. */
static inline int core_bridge_due(const CoreBridge *b, uint64_t len) { return core_bridge_clock(b) + len >= *core_bridge_next(b); }

/* addr[i]: the 24-bit address of cycle i (n = the entry's cycle count); returns the clock after the instruction, or 0 on a bad shape id. */
uint64_t core_bridge_publish_insn(CoreBridge *b, uint32_t shape_key, unsigned extras, const uint32_t *addr, unsigned n);
/* The same from the cycles the compiled code RECORDED, exactly what core_scpu_step publishes (core_scpu_make_unit_speeds): type[i] the access (CORE_ACC_*),
 * addr[i] its address, fast[i] the MEMSEL as the access started (NULL: the S-CPU's now, as publish_insn). A $420D write inside the instruction changes the
 * speed of the accesses after it only. The table stays the authority: the count must be the entry's and each type the entry's, or its idleIRQ variant's
 * read (interp816's read of PC in place of the internal cycle while a request is up, at the variant row's cycle); otherwise core_fail and 0, nothing
 * published. The I flag, the idleIRQ choice and the IRQ sampled at its end are decided as for publish_insn. */
uint64_t core_bridge_publish_insn_cycles(CoreBridge *b, uint32_t shape_key, unsigned extras, const uint8_t *type, const uint32_t *addr, const uint8_t *fast, unsigned n);
/* An interrupt event due inside the block is taken at the first member end whose row serves it (spec 4.4, 4.5): the block is published only up to that
 * member (members after it never run: the entry comes next), that member being the idleIRQ variant when its opcode has one and the model does it; the
 * published members are blk->def->member_count of the caller's def (blk->def then points at the bridge's prefix copy). A block this cannot cut exactly is
 * refused (0, nothing published; the caller publishes the members one by one): an IRQ with the I flag unknown (a member that changes I before the
 * taking member, or masked at the block start), more than CORE_BRIDGE_MAX_MEMBERS members to cut, or a halt due inside the block while an interrupt is pending
 * (the halts move the member ends and the last cycles' starts that the interrupt and the idleIRQ variant are decided at, and they are placed one instruction at a time).
 * Returns the clock after the block, or 0 when a member's shape is unknown. `edge_buf`/`edge_cap`: storage for the composed edges; `blk`: the unit. */
uint64_t core_bridge_publish_block(CoreBridge *b, QmBlockUnit *blk, const QmBlockDef *def, QmEdge *edge_buf, unsigned edge_cap);
/* The same with the unit's ops (`ops`: a block whose pieces come from its owner's current-block record, core_block_record.h). Such a block is not
 * re-formed with the idleIRQ variant at an interrupt cut (the record holds the cycles that ran): refused, the members are published one by one. */
uint64_t core_bridge_publish_block_ops(CoreBridge *b, QmBlockUnit *blk, const QmUnitOps *ops, const QmBlockDef *def, QmEdge *edge_buf, unsigned edge_cap);

void core_bridge_handback(CoreBridge *b, const CoreMachineState *st);
void core_bridge_take_state(const CoreBridge *b, CoreMachineState *st);
#endif
