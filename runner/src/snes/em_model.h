/* em_model: the NEUTRAL execution-model header (refactor/em-neutral; central-queue.md "execution model defined as its own neutral header").
 *
 * The header says WHICH rows an execution model has: per device, each row's id, name, kind, a generic description and its test case. It holds no value, no engine name
 * and no citation. Every engine (bsnes, mesence, fpga) is a full unit (em_scpu.h for the S-CPU) that gives a value and a citation for EVERY row of the header, exactly once:
 * no engine inherits from another engine (DevExecUnit.base is NULL), so a change to one engine's value never reaches another. A row an engine does not have is given as a
 * tombstone (EM_RK_REMOVED: "this engine has no such rule") with its citation; the resolved view (em_frame.h) leaves tombstones out, so a unit's hash is the hash of the
 * rules it has.
 *
 * Rows are grouped per device (EmModelDev); S-CPU rows are below, another device's rows are added the same way (a table of EmRowDef for the device, returned by
 * em_model_device). Adding a row needs a case (below), and an engine unit that lacks it fails tests/shapes/em_model_test.c.
 *
 * The case field: the targeted test of the row = a small probe ROM that exercises the behavior (case_probe: the probe's id) and the stored golden trace of the reference
 * (case_trace: its path) that the suites compare the core's run of the probe against. Empty strings: the row has no case yet; the rows that existed when the field was
 * introduced are a frozen backlog in the test (they may lack a case), every row added after must have both. */
#ifndef SNES_EM_MODEL_H
#define SNES_EM_MODEL_H
#include <stddef.h>
#include <stdint.h>
#include "em_frame.h"

typedef struct EmRowDef {
  uint32_t id;               /* device-specific rule id (the DevEmRule.id every engine's unit uses for this row) */
  uint8_t kind;              /* EM_RK_VALUE (a scalar) or EM_RK_ROWS (a table of fixed-size records) */
  const char *name;          /* neutral row name */
  const char *desc;          /* generic description: what the row decides (no value, no engine) */
  const char *case_probe;    /* the targeted case: probe ROM id ("" = none yet) */
  const char *case_trace;    /* the targeted case: golden trace path ("" = none yet) */
} EmRowDef;
typedef struct EmModelDev {
  EmDevice dev;
  const EmRowDef *rows;
  unsigned nrows;
} EmModelDev;

/* ---- S-CPU row ids ---- */
enum { SCPU_R_SEQ_PROBE = 1, SCPU_R_EXTRAS = 2, SCPU_R_IDLE_IRQ_EXTRA = 3, SCPU_R_DUMMY_WRITE_STARTS = 0x10, SCPU_R_STOP_BLOCKED = 0x11,
       SCPU_R_CUT = 0x100, SCPU_R_CUT_END = 0x200, SCPU_R_INSN = 0x200, SCPU_R_INSN_END = 0x300,
       /* the instruction-behavior rows (insn_rules.h, designs/insn-behavior.md): R1 idle rows (ROWS, one byte per opcode) and the R3 switches (VALUE) */
       SCPU_R_IR_IDLE_AFTER = 0x300, SCPU_R_IR_IDLE_IRQ = 0x301, SCPU_R_IR_IDLE_END = 0x302, SCPU_R_IR_OP_MODE = 0x303, SCPU_R_IR_OP_RMW = 0x304, SCPU_R_IR_PROGS = 0x305,
       SCPU_R_IR_DPX_E_PTR = 0x310, SCPU_R_IR_RMW_E_INTERNAL = 0x311, SCPU_R_IR_ENTRY_ENDS_WAIT = 0x312, SCPU_R_IR_PLB_E_PULL = 0x313,
       SCPU_R_IR_INT_P = 0x320,   /* + kind (IR_INT_*): value = and | or << 8 */
       SCPU_R_IR_END = 0x400 };
/* the event kind of a cut rule's n, in the order the rules were always listed (the table hash mixes them in this order) */
#define EM_SCPU_CUT_HDMA 0
#define EM_SCPU_CUT_DMA 1
#define EM_SCPU_CUT_REFRESH 2
#define EM_SCPU_CUT_IRQ 3
#define EM_SCPU_CUT_NMI 4
#define EM_SCPU_CUT_NMI_ENABLE 5
/* The 65816 cycle-list override slots (a replacement list for one instruction; an engine fills the slot it needs, the other slots are tombstones). The slot ids are those the
 * resolved view (and so the unit hash) has always used. */
#define SCPU_R_INSN_WAI_A 0x200
#define SCPU_R_INSN_WAI_B 0x211
#define SCPU_R_INSN_STP 0x212
#define SCPU_R_INSN_IDLE_IRQ_FIRST 0x213

#define EM_ROW(id_, kind_, name_, desc_) { (id_), (kind_), (name_), (desc_), "", "" }

/* The S-CPU's rows. The case fields are empty: every row below is in the frozen backlog of tests/shapes/em_model_test.c. */
static inline const EmModelDev *em_model_device(EmDevice d) {
  static const EmRowDef scpu_rows[] = {
    EM_ROW(SCPU_R_SEQ_PROBE, EM_RK_VALUE, "seq.source", "where the shared 65816 per-opcode cycle lists come from (a fact of the sequences the table builder checks)"),
    EM_ROW(SCPU_R_EXTRAS, EM_RK_VALUE, "seq.extras", "the extras that make up the dense keys of a cycle list (direct-page low byte, index page cross, branch taken)"),
    EM_ROW(SCPU_R_IDLE_IRQ_EXTRA, EM_RK_VALUE, "seq.idle_irq_extra", "the extra that marks the idle-IRQ variant of an entry (an interrupt pending at the last cycle of a two-cycle implied opcode)"),
    EM_ROW(SCPU_R_DUMMY_WRITE_STARTS, EM_RK_VALUE, "dummy_write_starts", "the cycle starts a dummy-write cycle counts for interrupt sampling (a row absent: the engine has none or counts one)"),
    EM_ROW(SCPU_R_STOP_BLOCKED, EM_RK_VALUE, "stop_blocked", "the event kinds that never land while the CPU is stopped"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_HDMA, EM_RK_VALUE, "cut.hdma", "where an HDMA request is seen and when it takes the bus (check points, lag in whole cycles, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_DMA, EM_RK_VALUE, "cut.dma", "where a general-DMA start is seen and when it takes the bus (check points, lag in whole cycles, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_REFRESH, EM_RK_VALUE, "cut.refresh", "where the DRAM refresh is seen and where it lands relative to the access in progress"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_IRQ, EM_RK_VALUE, "cut.irq", "where the IRQ is sampled for the instruction's end and whether an idle-IRQ opcode then reads PC (sample point, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_NMI, EM_RK_VALUE, "cut.nmi", "where the vblank NMI is sampled for the instruction's end and whether an idle-IRQ opcode then reads PC (sample point, lock behavior)"),
    EM_ROW(SCPU_R_CUT + EM_SCPU_CUT_NMI_ENABLE, EM_RK_VALUE, "cut.nmi_enable", "the NMI taken after $4200 enables it during vblank: its own sample rule (a row absent: no such rule)"),
    EM_ROW(SCPU_R_INSN_WAI_A, EM_RK_ROWS, "insn.wai_cycles_a", "replacement cycle list of WAI (slot A); a row absent: the shared list stands"),
    EM_ROW(SCPU_R_INSN_WAI_B, EM_RK_ROWS, "insn.wai_cycles_b", "replacement cycle list of WAI (slot B); a row absent: the shared list stands"),
    EM_ROW(SCPU_R_INSN_STP, EM_RK_ROWS, "insn.stp_cycles", "replacement cycle list of STP; a row absent: the shared list stands"),
    EM_ROW(SCPU_R_INSN_IDLE_IRQ_FIRST, EM_RK_ROWS, "insn.idle_irq_first", "an idle-IRQ variant at the first internal cycle of STP and XBA; a row absent: they have none"),
    EM_ROW(SCPU_R_IR_IDLE_AFTER, EM_RK_ROWS, "insn.idle_after", "per opcode: internal cycles right after the opcode fetch"),
    EM_ROW(SCPU_R_IR_IDLE_IRQ, EM_RK_ROWS, "insn.idle_irq", "per opcode: whether the internal cycle reads PC while an interrupt is pending"),
    EM_ROW(SCPU_R_IR_IDLE_END, EM_RK_ROWS, "insn.idle_end", "per opcode: internal cycles after the operation"),
    EM_ROW(SCPU_R_IR_OP_MODE, EM_RK_ROWS, "insn.op_mode", "per opcode: its addressing mode (selects the mode program)"),
    EM_ROW(SCPU_R_IR_OP_RMW, EM_RK_ROWS, "insn.op_rmw", "per opcode: whether it is an 8-bit memory read-modify-write (its internal cycle is the rmw_e_internal row)"),
    EM_ROW(SCPU_R_IR_PROGS, EM_RK_ROWS, "insn.mode_programs", "per addressing mode: the order of accesses and idle cycles up to the target (step kind, condition, address rule, argument)"),
    EM_ROW(SCPU_R_IR_DPX_E_PTR, EM_RK_VALUE, "insn.dpx_e_ptr", "emulation-mode (dp,X): how the two pointer bytes' addresses are formed"),
    EM_ROW(SCPU_R_IR_RMW_E_INTERNAL, EM_RK_VALUE, "insn.rmw_e_internal", "emulation-mode 8-bit read-modify-write: what the cycle between the read and the write is"),
    EM_ROW(SCPU_R_IR_ENTRY_ENDS_WAIT, EM_RK_VALUE, "insn.entry_ends_wait", "whether an interrupt entry itself ends WAI"),
    EM_ROW(SCPU_R_IR_PLB_E_PULL, EM_RK_VALUE, "insn.plb_e_pull", "emulation-mode PLB at S.l == $FF: the address of the pulled byte"),
    EM_ROW(SCPU_R_IR_INT_P + 0, EM_RK_VALUE, "insn.int_p.irq", "emulation-mode IRQ entry: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_IR_INT_P + 1, EM_RK_VALUE, "insn.int_p.nmi", "emulation-mode NMI entry: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_IR_INT_P + 2, EM_RK_VALUE, "insn.int_p.brk", "emulation-mode BRK: the P byte pushed (and-mask, or-mask)"),
    EM_ROW(SCPU_R_IR_INT_P + 3, EM_RK_VALUE, "insn.int_p.cop", "emulation-mode COP: the P byte pushed (and-mask, or-mask)"),
  };
  static const EmModelDev scpu = { EM_DEV_SCPU, scpu_rows, sizeof scpu_rows / sizeof scpu_rows[0] };
  return d == EM_DEV_SCPU ? &scpu : NULL;
}

/* The header row of `id` in device d's rows, or NULL. */
static inline const EmRowDef *em_model_row(EmDevice d, uint32_t id) {
  const EmModelDev *md = em_model_device(d);
  for (unsigned i = 0; md && i < md->nrows; i++) if (md->rows[i].id == id) return &md->rows[i];
  return NULL;
}

/* The completeness check of an engine unit against the header: every header row exactly once among the unit's OWN rules (a tombstone counts as the row), no rule
 * outside the header, no base. Returns the number of problems (0: complete); each problem is described through `report` (may be NULL) as (what, row id). */
static inline unsigned em_model_check_unit(const DevExecUnit *u, void (*report)(const char *what, uint32_t id, void *ctx), void *ctx) {
  unsigned bad = 0;
  const EmModelDev *md = u ? em_model_device(u->dev) : NULL;
  if (!md) { if (report) report("no header for the unit's device", 0, ctx); return 1; }
  if (u->base) { bad++; if (report) report("the unit has a base: an engine inherits from no other engine", 0, ctx); }
  for (unsigned i = 0; i < md->nrows; i++) {
    unsigned n = 0;
    for (unsigned r = 0; r < u->nrules; r++) n += u->rules[r].id == md->rows[i].id;
    if (n != 1) { bad++; if (report) report(n ? "row given more than once" : "row missing", md->rows[i].id, ctx); }
  }
  for (unsigned r = 0; r < u->nrules; r++) {
    const DevEmRule *x = &u->rules[r];
    const EmRowDef *d = em_model_row(u->dev, x->id);
    if (!d) { bad++; if (report) report("rule not in the header", x->id, ctx); continue; }
    if (x->kind != EM_RK_REMOVED && x->kind != d->kind) { bad++; if (report) report("rule kind differs from the header's", x->id, ctx); }
    if (!x->cite || !*x->cite) { bad++; if (report) report("rule without a citation", x->id, ctx); }
  }
  return bad;
}
#endif
