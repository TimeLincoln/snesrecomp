/* The models of the timing switch: bsnes (default), fpga, and the experimental mesence. Each is data: bus rules and cut rules with their evidence. */
#include "shape_model.h"
#include "shape65.h"
#include "shapes/dma_shape.h"   /* DmaNative (the execution model's DMA placement rules) */   /* S65Override (the mesence model's 65816 differences) */

#include "em_engines.h"   /* the S-CPU cost table and execution-model unit of each model: the definitions of the bus map, cut rules and 65816 cycle-list overrides below */

#include "em_engines.h"   /* the execution-model units of the other devices (DMA, refresh, PPU, APU, SA-1) */

/* The execution-model fields of the built-in models (reset, halts_in_cycle, halts_after_sample, scpu) are NULL / 0 here: they are the resolved view of the S-CPU's and the other devices'
 * units (em_engines.h), filled at registration (beh_fill_model below). */
static ShapeModel k_bsnes = { "bsnes", NULL, 0, 0, NULL, 0,
                              "bsnes v115 / ares reference (default)", 0, 0, NULL, NULL, 0, 0, 0, 0, NULL /* reset */,
                              0, NULL /* halts_in_cycle */, NULL /* scpu */, 0, NULL /* halts_after_sample */ };   /* stopped: bsnes instructionStop `L idle()`: internal cycles */
static ShapeModel k_fpga = { "fpga", NULL, 0, 0, NULL, 0,
                             "MiSTer FPGA core (timing axis). Differs from bsnes in: a refresh takes the bus at cycle ends only (request 526 + (line_start & 7)); HDMA is seen at one point, "
                             "cycle start + 3 clocks, and the line request is the HBLANK rise at 1092; DMA set-up 2, body at t = 7 mod 8, HDMA fixed part 9, refresh counted in the "
                             "resume rounding (tables: scpu_dma_shapes.c, halt_shapes.c). Within-instruction landing: measured on the MiSTer S-CPU simulation (2026-12-08): refresh and "
                             "general DMA agree with the cut rules, HDMA is the start+3 rule above; this is the D3 item, still under verification by a second measurement. Assumed, not "
                             "measured: the HDMA init edge and HDMA arriving while a general DMA is pending (taken to use the same mid-cycle sampling). A start-relative check of the "
                             "previous unit's last cycle needs that cycle's length (QmUnit.prev_cycle_len): known after an interpreted/compiled instruction, unknown (0) after a "
                             "block or a load, where such a request lands one cycle late. 65816 cycle list: WAI is the fetch and three internal cycles (FPGA_WAI_THREE_INTERNALS, measured)",
                             0, 0, NULL, NULL, 0, 0, 0, 0, NULL /* reset */,
                             0, NULL /* halts_in_cycle */, NULL /* scpu */, 0, NULL /* halts_after_sample */ };   /* stopped: 6-clock internal cycles (facts/wai-fpga-sim.md) */

#include "mesence_model.inc"   /* k_mesence */

/* The S-CPU fields of a built-in model's descriptor, filled from its cost table and execution-model unit (em_engines.h): the resolved view the table generator
 * (shape65.c) and the per-cycle code read, built once at registration. Nothing here is data of its own. */
#define EM_SCPU_VIEW_MAX 16
typedef struct { ShapeBusRule bus[EM_SCPU_VIEW_MAX]; ShapeCutRule cut[EM_SCPU_VIEW_MAX]; S65Override ov[EM_SCPU_VIEW_MAX]; char kinds[EM_SCPU_VIEW_MAX][5]; uint8_t rmw_ops[256]; } ScpuView;
static ScpuView s_scpu_view[3];
static void scpu_fill_model(ShapeModel *m, ScpuView *v) {
  const DevExecUnit *u = em_scpu_unit_for(m->name);
  const DevCostTable *t = em_scpu_cost_for(m->name);
  const DevCostRow *r, *a, *b, *sl, *fa;
  if (!u || !t || !emr_cost_find(t, SCPU_SEG_INTERNAL, 0, &r, NULL)) abort();
  m->internal_clocks = (uint8_t)r->clocks;
  m->stop_clocks = emr_cost_find(t, SCPU_SEG_STOP, 0, &r, NULL) ? (uint8_t)r->clocks : 0;
  unsigned n = 0;
  while (emr_cost_find(t, SCPU_SEG_BUS_BANKS, n, &a, NULL)) {
    if (n == EM_SCPU_VIEW_MAX || !emr_cost_find(t, SCPU_SEG_BUS_ADDR, n, &b, NULL) || !emr_cost_find(t, SCPU_SEG_BUS_SLOW, n, &sl, NULL) || !emr_cost_find(t, SCPU_SEG_BUS_FAST, n, &fa, NULL)) abort();
    v->bus[n] = (ShapeBusRule){ (uint8_t)(a->clocks >> 8), (uint8_t)a->clocks, (uint16_t)(b->clocks >> 16), (uint16_t)b->clocks, (uint8_t)sl->clocks, (uint8_t)fa->clocks };
    n++;
  }
  m->bus = v->bus; m->nbus = n;
  const DevEmRule *rs[64];
  const unsigned k = emr_unit_resolve(u, rs, 64);
  if (k == ~0u) abort();
  unsigned nc = 0, no = 0;
  m->dummy_write_starts = 0; m->stop_blocked = 0;
  /* The E-mode 8-bit read-modify-write dummy write is the engine's rmw_e_internal row (insn_rules.h): the table's override of those opcodes is derived from it, not a second row. */
  const DevEmRule *rmw;
  const DevEmRule *rmw_rows;
  if (emr_unit_find(u, SCPU_R_IR_RMW_E_INTERNAL, &rmw, NULL) && rmw->value == IR_RMW_DUMMY_WRITE) {
    if (!emr_unit_find(u, SCPU_R_IR_OP_RMW, &rmw_rows, NULL) || rmw_rows->nrows != 256 || rmw_rows->rowsize != 1) abort();
    unsigned nr = 0;   /* the opcodes of the op_rmw row */
    for (unsigned op = 0; op < 256; op++) if (((const uint8_t *)rmw_rows->rows)[op]) v->rmw_ops[nr++] = (uint8_t)op;
    v->kinds[no][0] = 0;
    v->ov[no++] = (S65Override){ "rmw_e_internal: DUMMY_WRITE", rmw->cite, "bsnes: the cycle between the read and the write of an 8-bit read-modify-write is an internal cycle in every mode (instructions-modify.cpp instructionBankModify8: idle())",
                                 S65_OV_BEHAVIOR, S65_OVK_DUMMY_WRITE, 1u << 0, 0, v->rmw_ops, nr, NULL, NULL };
  }
  for (unsigned i = 0; i < k; i++) {
    const DevEmRule *e = rs[i];
    if (e->id >= SCPU_R_CUT && e->id < SCPU_R_CUT_END) {
      if (nc == EM_SCPU_VIEW_MAX) abort();
      v->cut[nc++] = (ShapeCutRule){ (uint8_t)(e->value >> 40), (uint32_t)e->value, (uint8_t)(e->value >> 32), e->cite };
    } else if (e->id >= SCPU_R_INSN && e->id < SCPU_R_INSN_END) {
      if (no == EM_SCPU_VIEW_MAX) abort();
      const uint64_t x = (uint64_t)e->value; const uint32_t k4 = (uint32_t)(x >> 32);
      for (unsigned c = 0; c < 4; c++) v->kinds[no][c] = (char)(k4 >> (8 * c));
      v->kinds[no][4] = 0;
      v->ov[no] = (S65Override){ e->name, e->cite, e->note, (uint8_t)x, (uint8_t)(x >> 8), (uint8_t)(x >> 16), (uint8_t)(x >> 24), (const uint8_t *)e->rows, e->nrows, v->kinds[no][0] ? v->kinds[no] : NULL, e->needs };
      no++;
    } else if (e->id == SCPU_R_DUMMY_WRITE_STARTS) m->dummy_write_starts = (uint8_t)e->value;
    else if (e->id == SCPU_R_STOP_BLOCKED) m->stop_blocked = (uint64_t)e->value;
  }
  m->rules = nc ? v->cut : NULL; m->nrules = nc;
  m->insn_overrides = no ? v->ov : NULL; m->n_insn_overrides = no;
}

/* The execution-model view of a built-in model: ShapeScpuPoints (m->scpu), the reset entry, halts_in_cycle and halts_after_sample are the resolved view of the engine's units
 * (the engine headers em_bsnes.h, em_mesence.h, em_fpga.h), built once at registration. Each field is a row of a unit (value and citation); nothing here is data
 * of its own. Every row the view needs must exist in the unit (a tombstone gives the field its "none"): a missing row aborts, as in scpu_fill_model. */
typedef struct { ShapeScpuPoints x; ShapeResetEntry reset; DmaNative dma[2]; } BehView;
static BehView s_beh_view[3];
static const DevEmRule *beh_rule(const DevExecUnit *u, uint32_t id) {   /* the unit's own rule of `id`, a tombstone included */
  for (unsigned i = 0; u && i < u->nrules; i++) if (u->rules[i].id == id) return &u->rules[i];
  abort();
}
static const DevEmRule *beh_value(const DevExecUnit *u, uint32_t id) {
  const DevEmRule *r = beh_rule(u, id);
  if (r->kind != EM_RK_VALUE) abort();
  return r;
}
static void beh_fill_model(ShapeModel *m, BehView *v) {
  const DevExecUnit *sc = em_scpu_unit_for(m->name), *dm = em_dev_unit_for(EM_DEV_DMA, m->name), *rf = em_dev_unit_for(EM_DEV_REFRESH, m->name), *pp = em_dev_unit_for(EM_DEV_PPU, m->name),
                    *ap = em_dev_unit_for(EM_DEV_APU, m->name), *s1 = em_dev_unit_for(EM_DEV_SA1, m->name), *po = em_dev_unit_for(EM_DEV_PORT, m->name);
  if (!sc || !dm || !rf || !pp || !ap || !s1 || !po) abort();
  ShapeScpuPoints *x = &v->x;
  const DevEmRule *r;
  memset(v, 0, sizeof *v);
#define VAL(u, id) (r = beh_value(u, id))
#define SRC(field) x->field##_source = r->cite
#define U8(u, id, field) do { VAL(u, id); x->field = (uint8_t)r->value; SRC(field); } while (0)
  VAL(sc, SCPU_R_NMI_SEEN); x->nmi_seen = (int16_t)r->value; SRC(nmi_seen);
  r = beh_rule(sc, SCPU_R_JOY);
  if (r->kind != EM_RK_ROWS || r->nrows != 1 || r->rowsize != sizeof(EmJoyRec)) abort();
  {
    const EmJoyRec *j = r->rows;
    x->joy = (ShapeAutoJoy){ j->from, j->grid, j->phase, j->sample, j->busy, j->busy_any, j->nedges, j->serial, j->edges, r->cite };
  }
  VAL(sc, SCPU_R_READ_SAMPLE); x->read_sample = (uint8_t)r->value; x->read_sample_end = (uint8_t)(r->value >> 8); SRC(read_sample);
  VAL(sc, SCPU_R_RDNMI); x->rdnmi_set = (uint8_t)r->value; x->rdnmi_clear = (uint8_t)(r->value >> 8); x->rdnmi_keep_from = (uint8_t)(r->value >> 16); x->rdnmi_keep_len = (uint8_t)(r->value >> 24); SRC(rdnmi);
  {   /* the DMA placement rules: [0] general, [1] HDMA; a tombstone: NULL (the engine's own scpu DMA table rows). The pair's citation is the general row's note. */
    const DevEmRule *g = beh_rule(dm, DMA_R_NATIVE_GENERAL), *h = beh_rule(dm, DMA_R_NATIVE_HDMA);
    x->dma_native_source = g->note;
    if ((g->kind == EM_RK_REMOVED) != (h->kind == EM_RK_REMOVED)) abort();
    if (g->kind != EM_RK_REMOVED) {
      const DevEmRule *rr[2] = { g, h };
      for (unsigned i = 0; i < 2; i++) {
        if (rr[i]->kind != EM_RK_ROWS || rr[i]->nrows != 1 || rr[i]->rowsize != offsetof(DmaNative, source)) abort();
        memcpy(&v->dma[i], rr[i]->rows, offsetof(DmaNative, source));
        v->dma[i].source = rr[i]->cite;
      }
      x->dma_native = v->dma;
    }
  }
  VAL(sc, SCPU_R_POWER_REGS); x->power_dma = (uint8_t)r->value; x->power_wrmpya = (uint8_t)(r->value >> 8); x->power_wrdiva = (uint16_t)(r->value >> 16);
  x->rdio_wrio = (uint8_t)(r->value >> 32); x->dma_unused_open = (uint8_t)(r->value >> 40); x->power_source = r->cite;
  VAL(sc, SCPU_R_OPEN_BUS); x->io_reads_keep_mdr = (uint8_t)r->value; x->open_bus_source = r->cite;
  VAL(sc, SCPU_R_TIMEUP_KEEP); x->timeup_keep_len = (uint8_t)r->value; x->timeup_keep_source = r->cite;
  U8(sc, SCPU_R_WRIO_LATCH, wrio_latch);
  U8(sc, SCPU_R_IRQ_LOCK, irq_lock);
  U8(sc, SCPU_R_TIMEUP_SAMPLED, timeup_withdraws_sampled);
  U8(sc, SCPU_R_HALT_AGE_FROM_DUE, halt_age_from_due);
  U8(sc, SCPU_R_LOROM_LOW_HALF, lorom_low_half);
  U8(sc, SCPU_R_CHIP_IRQ_AT_SYNC, chip_irq_at_sync);
  U8(sc, SCPU_R_CART_RAM_HEADER, cart_ram_header);
  r = beh_rule(sc, SCPU_R_IRQ_AFTER_NMI);   /* a tombstone (fpga, mesence: no such rule) is the entry's own decision: 0 */
  x->irq_after_nmi = r->kind == EM_RK_VALUE ? (uint8_t)r->value : 0; SRC(irq_after_nmi);
  VAL(sc, SCPU_R_IRQ_POWER_TIME); x->power_htime = (uint16_t)(r->value & 0x1ff); x->power_vtime = (uint16_t)((r->value >> 16) & 0x1ff); SRC(power_irq_time);
  VAL(sc, SCPU_R_IRQ_SHORT_END); x->irq_short_end_due = (int16_t)r->value; x->irq_short_end_line = (uint16_t)(r->value >> 16); SRC(irq_short_end);
  U8(sc, SCPU_R_SRAM_POWER, sram_power);
  U8(sc, SCPU_R_RESET_KEEPS_MEMORIES, reset_keeps_memories);
  r = beh_rule(sc, SCPU_R_RESET_ENTRY);
  if (r->kind != EM_RK_ROWS || r->nrows != 1 || r->rowsize != sizeof(EmResetRec)) abort();
  {
    const EmResetRec *e = r->rows;
    v->reset = (ShapeResetEntry){ e->hold_steps, e->hold_step_clocks, e->entry, e->push_reads, e->first_clocks, e->s_reset, e->p_reset, r->cite };
    m->reset = &v->reset;
  }
  VAL(sc, SCPU_R_HALTS_IN_CYCLE); m->halts_in_cycle = (uint64_t)r->value; m->halts_in_cycle_source = r->cite;
  VAL(sc, SCPU_R_HALTS_AFTER_SAMPLE); m->halts_after_sample = (uint64_t)r->value; m->halts_after_sample_source = r->cite;
  U8(dm, DMA_R_SETS_MAR, dma_sets_mar);
  U8(dm, DMA_R_PREEMPTS_WAIT_CYCLE, dma_preempts_wait_cycle);
  U8(rf, REFRESH_R_BEFORE_DMA, refresh_before_dma);
  U8(rf, REFRESH_R_BEFORE_WRITE, refresh_before_write);
  U8(pp, PPU_R_INIDISP_OAM_RESET, inidisp_oam_reset);
  VAL(pp, PPU_R_INTERLACE_LINE); x->interlace_line = (uint16_t)r->value; SRC(interlace_line);
  U8(pp, PPU_R_ACCESS_RULE, ppu_access_rule);
  U8(pp, PPU_R_POWER_INIDISP, ppu_power_inidisp);
  U8(pp, PPU_R_HDMA_VRAM_BLOCK, ppu_hdma_vram_block);
  U8(pp, PPU_R_FIELD_POWER, ppu_field_power);
  U8(pp, PPU_R_OBJ_OVER_VBLANK, ppu_obj_over_vblank);
  U8(pp, PPU_R_OBJ_OVER_LAYER, ppu_obj_over_layer);
  U8(pp, PPU_R_FIELD_AT_SYNC, ppu_field_at_sync);
  U8(pp, PPU_R_POWER_OAM_Y, ppu_power_oam_y);
  U8(pp, PPU_R_CGRAM_15BIT, ppu_cgram_15bit);
  U8(pp, PPU_R_VRAM_READ_GATE, ppu_vram_read_gate);
  U8(ap, APU_R_F1_DRAIN, apu_f1_drain);
  U8(ap, APU_R_POWER_SP, apu_power_sp);
  U8(ap, APU_R_POWER_FLG, apu_power_flg);
  U8(ap, APU_R_POWER_PSW, apu_power_psw);
  U8(ap, APU_R_TIMER2_QUIRK, apu_timer2_quirk);
  U8(ap, APU_R_DSP_LEAD, apu_dsp_lead);
  U8(ap, APU_R_DSP_RAM_SYNC, apu_dsp_ram_sync);
  U8(ap, APU_R_PORT_WRITE_AHEAD, apu_port_write_ahead);
  U8(ap, APU_R_ECHO_INT16, apu_echo_int16);
  U8(ap, APU_R_WAIT_SCALED, apu_wait_scaled);
  U8(po, PORT_R_PAD_DPAD_EXCLUSIVE, pad_dpad_exclusive);
  U8(po, PORT_R_EMPTY_DATA, port_empty_data);
  U8(po, PORT_R_POST_DATA, port_post_data);
  U8(po, PORT_R_LIVE_B, port_live_b);
  U8(po, PORT_R_DATA2, port_data2);
  U8(s1, SA1_R_IRAM_PROTECT, sa1_iram_protect);
  U8(s1, SA1_R_BWRAM_PROTECT, sa1_bwram_protect);
  U8(s1, SA1_R_RESET_REGS, sa1_reset_regs);
  U8(s1, SA1_R_BWRAM_BANKS, sa1_bwram_banks);
  U8(s1, SA1_R_HCR_AT_READ, sa1_hcr_at_read);
  U8(s1, SA1_R_IRQ_POLL_AT_LAST_CYCLE, sa1_irq_poll_at_last_cycle);
  U8(s1, SA1_R_VECTOR_OVERRIDE_BANK0_ONLY, sa1_vector_override_bank0_only);
  U8(s1, SA1_R_CATCHUP_EDGE, sa1_catchup_edge);
  U8(s1, SA1_R_LINE_AT_POLL, sa1_line_at_poll);
  {   /* the Cx4's rows: bsnes holds them; the other engines' unit is a stub (no rows): 0 */
    const DevExecUnit *cx = em_dev_unit_for(EM_DEV_CX4, m->name);
    const DevEmRule *rr;
    x->cx4_line_sync = x->cx4_line_at_poll = 0; x->cx4_line_sync_source = x->cx4_line_at_poll_source = NULL;
    if (cx && cx->nrules) {
      rr = beh_value(cx, CX4_R_LINE_SYNC); x->cx4_line_sync = (uint8_t)rr->value; x->cx4_line_sync_source = rr->cite;
      rr = beh_value(cx, CX4_R_LINE_AT_POLL); x->cx4_line_at_poll = (uint8_t)rr->value; x->cx4_line_at_poll_source = rr->cite;
    }
  }
  {   /* the Super FX's rows: bsnes holds them; the other engines' unit is a stub (no rows): 0 */
    const DevExecUnit *sx = em_dev_unit_for(EM_DEV_SFX, m->name);
    const DevEmRule *rr;
    x->gsu_line_sync = x->gsu_line_at_poll = 0; x->gsu_line_sync_source = x->gsu_line_at_poll_source = NULL;
    if (sx && sx->nrules) {
      rr = beh_value(sx, GSU_R_LINE_SYNC); x->gsu_line_sync = (uint8_t)rr->value; x->gsu_line_sync_source = rr->cite;
      rr = beh_value(sx, GSU_R_LINE_AT_POLL); x->gsu_line_at_poll = (uint8_t)rr->value; x->gsu_line_at_poll_source = rr->cite;
    }
  }
#undef U8
#undef SRC
#undef VAL
  m->scpu = x;
}

void shape_models_register_builtins(void) {
  scpu_fill_model(&k_bsnes, &s_scpu_view[0]); scpu_fill_model(&k_fpga, &s_scpu_view[1]); scpu_fill_model(&k_mesence, &s_scpu_view[2]);
  beh_fill_model(&k_bsnes, &s_beh_view[0]); beh_fill_model(&k_fpga, &s_beh_view[1]); beh_fill_model(&k_mesence, &s_beh_view[2]);
  shape_model_register(&k_bsnes);
  shape_model_register(&k_fpga);
  shape_model_register(&k_mesence);
}
