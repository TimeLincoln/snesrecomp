/* em_engines: the three execution models as objects (em_bsnes.h, em_mesence.h, em_fpga.h; each one implements every device header of em_model.h) and the lookups by name. Header-only,
 * so that the model descriptors (shape_models_builtin.c), the bus-timing view (shapes/bus_timing.c), the per-pair cache (em_frame.c), the S-CPU wrapper and the tests read the ONE source
 * text without a new link dependency. Selecting an execution model = em_engine_find(name); the cost model is selected independently (em_cost_table(dev, model)): a pair
 * (execution X, cost Y) takes the units of X and the cost tables of Y. */
#ifndef SNES_EM_ENGINES_H
#define SNES_EM_ENGINES_H
#include <string.h>
#include "em_resolve.h"
#include "em_model.h"
#include "em_bsnes.h"
#include "em_fpga.h"
#include "em_mesence.h"

/* The execution model of a registered built-in model (NULL for any other name: a model registered with its own fields, e.g. by a test, has no engine here). */
static inline const EmEngine *em_engine_find(const char *name) {
  return !strcmp(name, "bsnes") ? &em_engine_bsnes : !strcmp(name, "fpga") ? &em_engine_fpga : !strcmp(name, "mesence") ? &em_engine_mesence : NULL;
}
/* the engine's unit of a device (a stub unit for a device the engine lacks: stub set, no rule), NULL for no engine or a device without header */
static inline const DevExecUnit *em_engine_unit(const char *name, EmDevice d) {
  const EmEngine *e = em_engine_find(name);
  return e && (unsigned)d < EM_DEV_COUNT ? e->unit[d] : NULL;
}
static inline const DevExecUnit *em_scpu_unit_for(const char *name) { return em_engine_unit(name, EM_DEV_SCPU); }
static inline const DevCostTable *em_scpu_cost_for(const char *name) {
  const EmEngine *e = em_engine_find(name);
  return e ? e->cost[EM_DEV_SCPU] : NULL;
}
/* The unit of a built-in engine for a device (NULL for any other device or name: a model registered with its own fields, e.g. by a test, has no rows here). */
static inline const DevExecUnit *em_dev_unit_for(EmDevice d, const char *name) { return em_engine_unit(name, d); }
/* The engine a stub unit borrows from, or the engine itself for a unit with rows (NULL: unsupported or no unit). */
static inline const EmEngine *em_engine_borrowed_from(const DevExecUnit *u, const EmEngine *self) {
  if (!u) return NULL;
  if (!u->stub) return self;
  return u->stub == EM_STUB_BORROWED && u->stub_from ? em_engine_find(u->stub_from) : NULL;
}

/* The engine's instruction-behavior rows resolved from its unit into the form the tiers read (insn_rules.h). 1 when every row is present, 0 when one is missing or the
 * unit does not resolve (out is then incomplete). The interpreter's compiled instances (insn_rules_data.h) equal this view (tests/shapes/em_insn_rules_test.c). */
static inline int em_scpu_insn_rules(const DevExecUnit *u, InsnRules *out) {
  const DevEmRule *r;
  memset(out, 0, sizeof *out);
  const struct { uint32_t id; uint8_t *dst; } rows[5] = { { SCPU_R_IR_IDLE_AFTER, out->idle_after }, { SCPU_R_IR_IDLE_IRQ, out->idle_irq }, { SCPU_R_IR_IDLE_END, out->idle_end },
                                                        { SCPU_R_IR_OP_MODE, out->op_mode }, { SCPU_R_IR_OP_RMW, out->op_rmw } };
  for (unsigned i = 0; i < 5; i++) {
    if (!emr_unit_find(u, rows[i].id, &r, NULL) || r->kind != EM_RK_ROWS || r->nrows != 256 || r->rowsize != 1) return 0;
    memcpy(rows[i].dst, r->rows, 256);
  }
  if (!emr_unit_find(u, SCPU_R_IR_PROGS, &r, NULL) || r->kind != EM_RK_ROWS || r->nrows != IR_NMODES || r->rowsize != sizeof(IrProg)) return 0;
  memcpy(out->prog, r->rows, sizeof out->prog);
  const struct { uint32_t id; uint8_t *dst; } sc[4] = { { SCPU_R_IR_DPX_E_PTR, &out->dpx_e_ptr }, { SCPU_R_IR_RMW_E_INTERNAL, &out->rmw_e_internal }, { SCPU_R_IR_ENTRY_ENDS_WAIT, &out->entry_ends_wait },
                                                       { SCPU_R_IR_PLB_E_PULL, &out->plb_e_pull } };
  for (unsigned i = 0; i < 4; i++) {
    if (!emr_unit_find(u, sc[i].id, &r, NULL) || r->kind != EM_RK_VALUE) return 0;
    *sc[i].dst = (uint8_t)r->value;
  }
  for (unsigned k = 0; k < IR_INT_KINDS; k++) {
    if (!emr_unit_find(u, SCPU_R_IR_INT_P + k, &r, NULL) || r->kind != EM_RK_VALUE) return 0;
    out->int_p_and[k] = (uint8_t)r->value; out->int_p_or[k] = (uint8_t)(r->value >> 8);
  }
  return 1;
}

/* The length of the cycle list the unit gives the 65816 opcode `op` by a REPLACE override (WAI, STP), or 0 when the unit has none: the shared probe's list stands. The core reads
 * this to pad or drop the cycles interp816 records for WAI / STP (core_scpu_step). */
static inline unsigned em_scpu_replace_len(const DevExecUnit *u, uint8_t op) {
  const DevEmRule *rs[64];
  const unsigned k = emr_unit_resolve(u, rs, 64);
  unsigned len = 0;
  for (unsigned i = 0; k != ~0u && i < k; i++) {
    const DevEmRule *e = rs[i];
    if (e->id < SCPU_R_INSN || e->id >= SCPU_R_INSN_END || (uint8_t)(e->value >> 8) != S65_OVK_REPLACE) continue;
    for (unsigned o = 0; o < e->nrows; o++) if (((const uint8_t *)e->rows)[o] == op) { len = 0; for (unsigned c = 0; c < 4; c++) len += ((uint32_t)(e->value >> 32) >> (8 * c) & 0xffu) != 0; }
  }
  return len;
}
#endif