/* core_board.c: see core_board.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_sched.h"
#include "core_apu.h"
#include "core_sa1.h"
#include "core_gsu.h"
#include "core_cx4.h"
#include "core_dsp1.h"
#include "core_sdd1.h"
#include "core_msu1.h"
#include "snes/sdd1.h"
#include "shapes/apu_timing.h"

static int is_system_bank(uint8_t bank) { return bank < 0x40 || (bank >= 0x80 && bank < 0xc0); }
/* WRAM offset of a 24-bit address, -1 when it is not WRAM */
static int wram_offset(uint32_t a) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (bank == 0x7e || bank == 0x7f) return (int)(a & 0x1ffffu);
  if (is_system_bank(bank) && adr < 0x2000) return adr;
  return -1;
}
static const uint8_t k_no_bits[0x20000 / 8];
/* a WRAM byte written by any path: the watch test (designs/core-capture.md G1, G3) */
static inline void wram_put(CoreBoard *b, uint32_t off, uint8_t v, unsigned kind, uint32_t src) {
  b->wram[off] = v;
  if (__builtin_expect(b->wbits[off >> 3] >> (off & 7) & 1, 0)) b->wfn(b->wctx, off, kind, src);
}
void core_board_watch_wram(CoreBoard *b, const uint8_t *bits, CoreWramNotify *fn, void *ctx) {
  b->wbits = bits && fn ? bits : k_no_bits; b->wfn = bits ? fn : NULL; b->wctx = ctx;
}
static int is_io(uint32_t a) { const uint16_t adr = (uint16_t)a; return is_system_bank((uint8_t)(a >> 16)) && adr >= 0x2000 && adr < 0x6000; }

/* Does the cartridge drive the data bus here: a ROM byte, or an SRAM window of its map (the leaf's own windows). */
static int cart_drives(const Cart *cart, uint8_t bank, uint16_t adr) {
  if (cart->type == CART_SDD1) {   /* the S-DD1 board's mcu maps 00-3f,80-bf:8000-ffff and c0-ff:0000-ffff only (boards.bml SDD1): the rest is unmapped, open bus (row sdd1_map); the board has no RAM here (core_sdd1_init refuses one) */
    if (!(adr >= 0x8000 && ((bank & 0x7f) < 0x40)) && bank < 0xc0) return 0;
  }
  if (cart_getRomPtr_ref((Cart *)cart, bank, adr)) return 1;
  if (!cart->ramSize) return 0;
  switch (cart->type) {
    case CART_LOROM: case CART_EXLOROM: return cart_is_lorom_sram_window(bank, adr);
    case CART_EXHIROM: return cart_is_exhirom_sram_window(bank, adr);
    case CART_HIROM: return (bank & 0x7f) < 0x40 && adr >= 0x6000 && adr < 0x8000;   /* cart.c cart_readHirom's window */
    case CART_DSP1: return cart_is_lorom_sram_window(bank, adr);   /* the DSP-1 LoROM board's SRAM is the usual LoROM window (the register window is the DSP-1 participant's) */
    case CART_DSP1_HIROM: return cart_is_dsp1_sram_window(cart, bank, adr);   /* the HiROM board's: $20-$3F / $A0-$BF:$6000-$7FFF */
    default: return 0;
  }
}

enum { SCPU_VERSION = 2 };   /* $4210 bits 0-3: the S-CPU's version number (bsnes sfc/cpu/io.cpp readCPU 0x4210: version 2); a value, not a timing */
static uint32_t ev_due(const CoreBoard *b, unsigned id) { return (uint32_t)dev_entry(b->ev, id)->due; }
/* the S-CPU's beam points of the run's EXECUTION model (ShapeModel.scpu, spec 6.2; shape_model_scpu: the default model's for a model without them) */
static const ShapeScpuPoints *xp(const CoreBoard *b) { return shape_model_scpu(shape65_behavior(b->scpu->table)); }
static uint32_t nmi_seen(const CoreBoard *b) { return (uint32_t)xp(b)->nmi_seen; }
/* the clock of the access being made: a read at the table's sample point, a write at its cycle's end (the bus row's length) */
/* the read's sample point in its cycle: the execution model's rule (ShapeScpuPoints.read_sample / read_sample_end) over the cost model's length of the access */
static uint32_t read_point(const CoreBoard *b, uint32_t a24) {
  const ShapeScpuPoints *x = xp(b);
  return x->read_sample_end ? shape_bus_clocks(b->scpu->model, a24, b->scpu->fast) - x->read_sample_end : x->read_sample;
}
static uint64_t read_clock(const CoreBoard *b, uint32_t a24) { return b->scpu ? core_scpu_access_clock(b->scpu, read_point(b, a24)) : 0; }
/* a read of SA-1 space: the S-CPU's step published up to the read's sample point first, so the SA-1 can run to it (core_scpu_publish_to_access) */
static uint64_t sa1_read_clock(const CoreBoard *b, uint32_t a24) { return b->scpu ? core_scpu_publish_to_access(b->scpu, read_point(b, a24)) : 0; }
static uint64_t write_clock(const CoreBoard *b, uint32_t a24) {
  return b->scpu ? core_scpu_access_clock(b->scpu, shape_bus_clocks(b->scpu->model, a24, b->scpu->fast)) : 0;
}
static uint8_t read_rdnmi(CoreBoard *b, uint64_t t) {   /* the execution model's rule (ShapeScpuPoints.rdnmi_*) */
  CorePpu *p = b->ppu;
  const ShapeScpuPoints *x = xp(b);
  core_ppu_catch_up(p, t);
  uint64_t set = UINT64_MAX;
  if (p->vbl_start != UINT64_MAX) set = p->vbl_start + x->rdnmi_set;
  else if (p->prev_vbl_start != UINT64_MAX && t < p->field_start + x->rdnmi_clear) set = p->prev_vbl_start + x->rdnmi_set;
  const int flag = set != UINT64_MAX && t >= set && b->rdnmi_cleared < set;
  const uint64_t vbl = set - x->rdnmi_set;
  const int keep = flag && t >= vbl + x->rdnmi_keep_from && t < vbl + x->rdnmi_keep_from + x->rdnmi_keep_len;
  if (flag && !keep) b->rdnmi_cleared = t + ev_due(b, SCPU_E_RDNMI_CLEAR_READ);
  return (uint8_t)(flag << 7 | (b->mdr & 0x70) | SCPU_VERSION);
}
static int joy_busy(CoreBoard *b, uint64_t t);
static uint8_t read_hvbjoy(CoreBoard *b, uint64_t t) {
  CorePpu *p = b->ppu;
  core_ppu_catch_up(p, t);
  CoreBeam bm; core_ppu_beam_at(p, t, &bm);
  const uint32_t h = (uint32_t)(t - bm.line_start), vdisp = core_ppu_vdisp(p);
  const int vb = bm.v > vdisp || (bm.v == vdisp && h >= ev_due(b, SCPU_E_VBLANK_ON)) || (bm.v == 0 && h < ev_due(b, SCPU_E_VBLANK_OFF));
  const int hb = scpu_hblank((DevRef)p->ref, h);
  return (uint8_t)(vb << 7 | hb << 6 | (b->mdr & 0x3e) | joy_busy(b, t));
}

/* ---- interrupts (step 2b) ---- */
static DevRef dref(const CoreBoard *b) { return (DevRef)b->ppu->ref; }
static void tap(CoreBoard *b, QmKind k, uint64_t due) { if (b->tap) b->tap(b->tap_ctx, k, due); }
static int model_has_rule(const ShapeModel *m, QmKind k) { for (unsigned i = 0; i < m->nrules; i++) if (m->rules[i].event_kind == k) return 1; return 0; }
static int irq_up(const CoreBoard *b, uint64_t t) {   /* the $4211 flag (bsnes irqLine) at t */
  for (unsigned i = 0; i < b->nrise && i < 8; i++) if (b->rise[i] > b->timeup_cleared && b->rise[i] <= t) return 1;
  return 0;
}
static void irq_take(void *ctx, const QmInterruptEvent *ie) {
  CoreBoard *b = ctx;
  for (unsigned i = 0; i < 4; i++) if (&b->irq[i].e.irq == ie) b->irq[i].busy = 0;
  for (unsigned i = 0; i < 2; i++) if (&b->nmi[i].e.irq == ie) b->nmi[i].busy = 0;
  /* WAI places its wake sample at the due of the interrupt that became wanted last (core_scpu wai_after) */
  if (qm_kind(&ie->ev.base) != QM_EVENT_IRQ) { if (!b->scpu->cpu->nmiWanted) b->scpu->wake_due[1] = ie->ev.due; b->scpu->cpu->nmiWanted = 1; return; }
  /* an IRQ the last cycle's start had sampled and the same cycle's $4211 read then cleared (read_timeup kept its event, timeup_withdraws_sampled 0): bsnes irqTest at lastCycle consumed
   * irqTransition and the read took the line down, so it is taken only when the I flag is clear; masked, nothing stays (no level: a WAI is not woken, a later CLI takes nothing) */
  for (unsigned i = 0; i < 4; i++) if (&b->irq[i].e.irq == ie && b->irq[i].rise <= b->timeup_cleared && !interp816_irqOpen(b->scpu->cpu)) return;
  if (!b->scpu->cpu->irqWanted) b->scpu->wake_due[0] = ie->ev.due;
  b->scpu->cpu->irqWanted = 1;
}
/* after an IRQ entry: the line is a level (bsnes irqPoll re-raises the transition while irqLine): still up, it is wanted again */
static void entry_hook(void *ctx, unsigned cls) {
  CoreBoard *b = ctx;
  if (cls == S65_CLS_IRQ && (b->nmitimen & 0x30) && irq_up(b, core_log_clock(&b->scpu->log))) b->scpu->cpu->irqWanted = 1;
  if (cls == S65_CLS_IRQ && b->chip_irq) b->scpu->cpu->irqWanted = 1;   /* the SA-1's line is a level too */
}
static void sched_nmi(CoreBoard *b, QmKind kind, uint64_t due) {
  for (unsigned i = 0; i < 2; i++) if (!b->nmi[i].busy) {
    core_irq_init(&b->nmi[i].e, kind, QM_PART_SCPU, due, 0, 1, irq_take, b);
    b->nmi[i].busy = 1; b->nmi[i].rise = due;
    if (!core_sched_schedule(b->sched, &b->nmi[i].e.irq.ev)) core_fail("board: the scheduler is full");
    tap(b, kind, due);
    return;
  }
  core_fail("board: no free NMI event");
}
static void sched_irq(CoreBoard *b, uint64_t match) {
  const uint64_t due = scpu_irq_seen_clock(dref(b), match), rise = scpu_irq_line_clock(dref(b), match);
  for (unsigned i = 0; i < 4; i++) if (!b->irq[i].busy) {
    core_irq_init(&b->irq[i].e, QM_EVENT_IRQ, QM_PART_SCPU, due, 0, 1, irq_take, b);
    b->irq[i].busy = 1; b->irq[i].rise = rise;
    b->rise[b->nrise++ % 8] = rise;
    if (!core_sched_schedule(b->sched, &b->irq[i].e.irq.ev)) core_fail("board: the scheduler is full");
    tap(b, QM_EVENT_IRQ, due);
    return;
  }
  core_fail("board: no free IRQ event");
}
/* withdraw the pending events of a kind whose time is after `after` (IRQ: by its flag's rise) */
static void cancel_nmi(CoreBoard *b, uint64_t after) {
  for (unsigned i = 0; i < 2; i++) if (b->nmi[i].busy && b->nmi[i].e.irq.ev.due > after && core_sched_cancel(b->sched, &b->nmi[i].e.irq.ev)) b->nmi[i].busy = 0;
}
static void cancel_irq_range(CoreBoard *b, uint64_t after, uint64_t upto) {
  for (unsigned i = 0; i < 4; i++) if (b->irq[i].busy && b->irq[i].rise > after && b->irq[i].rise <= upto && core_sched_cancel(b->sched, &b->irq[i].e.irq.ev)) {
    b->irq[i].busy = 0;
    for (unsigned k = 0; k < 8; k++) if (b->rise[k] == b->irq[i].rise) b->rise[k] = 0;
  }
}
static void cancel_irq(CoreBoard *b, uint64_t after) { cancel_irq_range(b, after, UINT64_MAX); }
/* the comparator's match on line `ln` (the line the match is counted on), or UINT64_MAX: the rows decide (no number here) */
static uint64_t irq_match_on(const CoreBoard *b, const CoreBeam *ln) {
  const int h_en = (b->nmitimen & 0x10) != 0, v_en = (b->nmitimen & 0x20) != 0;
  if (!h_en && !v_en) return UINT64_MAX;
  const DevTable *ev = b->ev;
  const DevEntry *blk = dev_entry(ev, SCPU_E_IRQ_BLOCK_LAST_DOT);
  const ShapeScpuPoints *x = xp(b);   /* the short line's end-of-line match: the execution model's (ShapeScpuPoints.irq_short_end_*) */
  const uint64_t off = scpu_irq_match_clock(dref(b), 0, h_en, b->htime);
  if (h_en && x->irq_short_end_due >= 0 && ln->v == x->irq_short_end_line && ln->line_start && (!v_en || b->vtime == ln->v - 1)) {
    CoreBeam pv; core_ppu_beam_at(b->ppu, ln->line_start - 1, &pv);
    if (off >= pv.line_len && off < b->ppu->lines->line_clocks) return ln->line_start + (uint64_t)x->irq_short_end_due;   /* a match the long lines have, past the short one's end */
  }
  if (v_en && ln->v != b->vtime) return UINT64_MAX;
  if (h_en && off >= ln->line_len) return UINT64_MAX;
  if (h_en && ln->v == blk->count && off == (uint64_t)blk->due) return UINT64_MAX;
  return ln->line_start + off;
}
static int is_pending(const CoreBoard *b, const QmEvent *ev) { for (unsigned i = 0; i < b->sched->npend; i++) if (b->sched->pend[i] == ev) return 1; return 0; }
/* the line's DRAM refresh: a halt of the S-CPU at the refresh row's point, its length from the halt table (the segment driver lands it at the model's edge) */
static QmEventOps s_refresh_ops;
static void refresh_init(CoreBoard *b, unsigned i, uint64_t pt, uint32_t v) {
  core_halt_init(&b->refresh[i].h, QM_EVENT_HALT_REFRESH, &b->scpu->part, pt, v, HALT_ROLE_REFRESH, 0);
  b->refresh[i].h.h.ev.base.ops = &s_refresh_ops.base; b->refresh[i].b = b;
  core_halt_lock_from_model(&b->refresh[i].h, b->scpu->model); core_halt_in_cycle_from_model(&b->refresh[i].h, shape65_behavior(b->scpu->table));
}
static void plan_refresh(CoreBoard *b, const CoreBeam *ln) {
  const uint64_t pt = halt_shape_point_on_line(b->ppu->lines, ln->line_start);
  if (pt == UINT64_MAX) return;
  for (unsigned i = 0; i < 4; i++) if (!is_pending(b, &b->refresh[i].h.h.ev)) {
    refresh_init(b, i, pt, ln->v);
    if (!core_sched_schedule(b->sched, &b->refresh[i].h.h.ev)) core_fail("board: the scheduler is full");
    tap(b, QM_EVENT_HALT_REFRESH, pt);
    return;
  }
  core_fail("board: no free refresh event");
}
static void hdma_plan_init(CoreBoard *b, const CoreBeam *ln);
static void joy_plan(CoreBoard *b, const CoreBeam *ln);
enum { PLAN_NMI = 1, PLAN_IRQ = 2, PLAN_REFRESH = 4, PLAN_ALL = 7 };
/* plan line `ln`'s events due after `from` */
static void plan_line(CoreBoard *b, const CoreBeam *ln, uint64_t from, unsigned what) {
  if (what & PLAN_REFRESH) { plan_refresh(b, ln); hdma_plan_init(b, ln); joy_plan(b, ln); }
  if ((what & PLAN_NMI) && (b->nmitimen & 0x80) && ln->v == core_ppu_vdisp(b->ppu)) {
    const uint64_t due = ln->line_start + nmi_seen(b);
    if (due > from) sched_nmi(b, QM_EVENT_NMI, due);
  }
  const uint64_t m = (what & PLAN_IRQ) ? irq_match_on(b, ln) : UINT64_MAX;
  if (m != UINT64_MAX && m >= from) sched_irq(b, m);
}
/* plan the lines from the first not planned through the one holding `t` */
static void plan_through(CoreBoard *b, uint64_t t) {
  while (b->planned_next <= t) {
    CoreBeam ln; core_ppu_beam_at(b->ppu, b->planned_next, &ln);
    plan_line(b, &ln, 0, PLAN_ALL);
    b->planned_next = ln.line_start + ln.line_len;
  }
}
/* The PPU entered line p->at: plan the line after it, unless the PPU runs ahead of the S-CPU (a register access whose clock lies past a long
 * halt not yet published catches it up there): then the lines are planned as the S-CPU reaches them (each line's refresh plans the next one,
 * a halt plans the lines it spans), so no more than a line or two of events is ever pending. */
static void on_line(void *ctx, CorePpu *p) {
  CoreBoard *b = ctx;
  CoreBeam nx; core_ppu_beam_at(p, p->at.line_start + p->at.line_len, &nx);
  if (nx.line_start > core_log_clock(&b->scpu->log) + nx.line_len) return;
  plan_through(b, nx.line_start);
}
/* a line's refresh is applied (the S-CPU's publication reached it): the next line is planned */
static void refresh_apply(QmEvent *ev, QmSink *sink) {
  CoreBoard *b = ((CoreRefreshHalt *)ev)->b;
  core_halt_ops.apply(ev, sink);
  CoreBeam ln; core_ppu_beam_at(b->ppu, ev->base.start, &ln);
  plan_through(b, ln.line_start + ln.line_len);
}
/* re-plan the lines from the one holding `w` through the last planned one (their events after `w`) */
static void replan(CoreBoard *b, uint64_t w, int nmi, int irq) {
  if (nmi) cancel_nmi(b, w);
  if (irq) cancel_irq(b, w);
  const unsigned what = (nmi ? PLAN_NMI : 0u) | (irq ? PLAN_IRQ : 0u);
  CoreBeam ln; core_ppu_beam_at(b->ppu, w, &ln);
  while (ln.line_start < b->planned_next) { plan_line(b, &ln, w, what); core_ppu_beam_at(b->ppu, ln.line_start + ln.line_len, &ln); }
}
/* the H/V condition at clock `at` (bsnes irqPoll's irqValid; the counters read SCPU_E_IRQ_LINE behind): V-only holds the whole line VTIME */
static int irq_condition(const CoreBoard *b, uint8_t nmitimen, uint16_t htime, uint16_t vtime, uint64_t at) {
  const int h_en = (nmitimen & 0x10) != 0, v_en = (nmitimen & 0x20) != 0;
  if (!h_en && !v_en) return 0;
  const uint64_t m = at - ev_due(b, SCPU_E_IRQ_LINE);
  CoreBeam bm; core_ppu_beam_at(b->ppu, m, &bm);
  if (v_en && bm.v != vtime) return 0;
  if (h_en && m - bm.line_start != scpu_irq_match_clock(dref(b), 0, 1, htime)) return 0;
  return 1;
}
/* a write to $4200 or $4207-$420A at clock w changed the settings from (o_nmitimen, o_htime, o_vtime) */
static void irq_write(CoreBoard *b, uint16_t adr, uint64_t w, uint8_t o_nmitimen, uint16_t o_htime, uint16_t o_vtime) {
  if (!b->sched || !b->ppu) return;
  if (adr == 0x4200) {
    const int was = (o_nmitimen & 0x80) != 0, is = (b->nmitimen & 0x80) != 0;
    if (!was && is) {   /* enabled while the RDNMI flag (bsnes nmiLine) is up: raised at the write */
      CorePpu *p = b->ppu;
      const uint64_t set = p->vbl_start != UINT64_MAX ? p->vbl_start + xp(b)->rdnmi_set : UINT64_MAX;
      if (set != UINT64_MAX && w >= set && b->rdnmi_cleared < set) sched_nmi(b, model_has_rule(b->scpu->model, QM_EVENT_NMI_ENABLE) ? QM_EVENT_NMI_ENABLE : QM_EVENT_NMI, w);
    }
    if (was != is) replan(b, w, 1, 0);
  }
  if (!(b->nmitimen & 0x30)) {   /* IRQ disabled: the line goes down (bsnes nmitimenUpdate) */
    cancel_irq(b, 0);
    if (irq_up(b, w)) b->timeup_cleared = w;
    b->scpu->cpu->irqWanted = b->chip_irq;   /* the SA-1's line stays */
    return;
  }
  if ((o_nmitimen & 0x30) == (b->nmitimen & 0x30) && o_htime == b->htime && o_vtime == b->vtime) return;
  replan(b, w, 0, 1);
  CoreBeam bm; core_ppu_beam_at(b->ppu, w, &bm);
  const uint64_t at = w + (adr == 0x4200 ? scpu_irq_poll_wait(dref(b), (unsigned)(w - bm.line_start)) : ev_due(b, SCPU_E_IRQ_WRITE_EVAL));
  if (!irq_condition(b, o_nmitimen, o_htime, o_vtime, at) && irq_condition(b, b->nmitimen, b->htime, b->vtime, at)) sched_irq(b, at - ev_due(b, SCPU_E_IRQ_LINE));
}
/* a $4200 write at w by the instruction's next-to-last cycle under the execution model's lock (ShapeScpuPoints.irq_lock): the interrupts its last cycle
 * would take (due at or before w, the last cycle's start) wait for the next instruction (due w + 1) */
static void irq_lock(CoreBoard *b, uint64_t w) {
  if (!xp(b)->irq_lock || !b->sched || !b->scpu || !core_scpu_access_next_to_last(b->scpu)) return;
  CoreInterruptEvent *ev[6]; unsigned n = 0;
  for (unsigned i = 0; i < 4; i++) if (b->irq[i].busy) ev[n++] = &b->irq[i].e;
  for (unsigned i = 0; i < 2; i++) if (b->nmi[i].busy) ev[n++] = &b->nmi[i].e;
  for (unsigned i = 0; i < n; i++) {
    if (ev[i]->irq.ev.due > w || !core_sched_cancel(b->sched, &ev[i]->irq.ev)) continue;
    core_irq_init(ev[i], qm_kind(&ev[i]->irq.ev.base), QM_PART_SCPU, w + 1, 0, 1, irq_take, b);
    if (!core_sched_schedule(b->sched, &ev[i]->irq.ev)) core_fail("board: the scheduler is full");
  }
}
static uint8_t read_timeup(CoreBoard *b, uint64_t t) {
  const int up = irq_up(b, t);
  uint64_t last = 0;   /* the latest rise at or before t: inside its keep window (the execution model's timeup_keep_len) the read does not clear */
  for (unsigned i = 0; i < b->nrise && i < 8; i++) if (b->rise[i] > b->timeup_cleared && b->rise[i] <= t && b->rise[i] > last) last = b->rise[i];
  if (up && t < last + xp(b)->timeup_keep_len) return (uint8_t)(1u << 7 | (b->mdr & 0x7f));
  if (up) {   /* the read returns the flag and clears it (SCPU_E_TIMEUP_CLEAR_READ): the line goes down, a pending event is withdrawn */
    b->timeup_cleared = t + ev_due(b, SCPU_E_TIMEUP_CLEAR_READ);
    /* timeup_withdraws_sampled 0 (bsnes): the last cycle's interrupt test ran before this read (its start is `t` less the read's point): an event due by then is already taken */
    const int sampled = !xp(b)->timeup_withdraws_sampled && b->scpu && core_scpu_access_is_last(b->scpu);
    const uint64_t cycle_start = t - read_point(b, 0x4211);
    for (unsigned i = 0; i < 4; i++) {
      if (!b->irq[i].busy || b->irq[i].rise > b->timeup_cleared || (sampled && b->irq[i].e.irq.ev.due <= cycle_start)) continue;
      if (core_sched_cancel(b->sched, &b->irq[i].e.irq.ev)) { b->irq[i].busy = 0; for (unsigned k = 0; k < 8; k++) if (b->rise[k] == b->irq[i].rise) b->rise[k] = 0; }
    }   /* the events whose flag is up; later matches stay */
    b->scpu->cpu->irqWanted = b->chip_irq;   /* the SA-1's line stays */
  }
  return (uint8_t)(up << 7 | (b->mdr & 0x7f));
}

/* ---- the APU's ports (step 6): a write's sample point is its end less the APU row's write-end (apu_timing.h APU_E_PORT_CPU_WRITE_END) ---- */
static uint64_t apu_write_sample(const CoreBoard *b, uint64_t end) {
  const uint64_t d = (uint64_t)dev_entry(apu_event_table(dref(b)), APU_E_PORT_CPU_WRITE_END)->due;
  return end > d ? end - d : 0;
}

/* ---- general DMA (step 4) ---- */
static uint8_t board_read(void *ctx, uint32_t a);
static void board_write_k(CoreBoard *b, uint32_t a, uint8_t v, unsigned kind, uint32_t src);
/* the pair's DMA shape of `kind`: the cost model's (clocks) with the execution model's placement rules (landing, nested, same_edge: ShapeScpuPoints.dma_native,
 * else the execution model's own scpu DMA table rows), into *out */
static const DmaShape *pair_dma_shape(const CoreBoard *b, uint8_t kind, DmaShape *out) {
  unsigned n = 0; const DmaShape *set = scpu_dma_shapes(b->ppu->ref, &n), *s = dma_shape_find(set, n, kind);
  if (!s) return NULL;
  const ShapeModel *em = shape65_behavior(b->scpu->table);
  const DmaNative *x = xp(b)->dma_native ? &xp(b)->dma_native[kind == QM_UNIT_DMA_HDMA] : NULL;
  if (!x) {
    unsigned m = 0; const DmaShape *eset = scpu_dma_shapes(shape_ref_parse(em->name, SHAPE_REF_BSNES), &m), *e = dma_shape_find(eset, m, kind);
    if (!e) return NULL;
    x = &e->native;
  }
  *out = *s;
  out->native.landing = x->landing; out->native.nested = x->nested; out->native.same_edge = x->same_edge; out->native.family = x->family;
  return out;
}
static const DmaShape *general_shape(const CoreBoard *b, DmaShape *out) { return pair_dma_shape(b, QM_UNIT_DMA_GENERAL, out); }
static int valid_a(uint32_t a) {   /* bsnes cpu/dma.cpp validA: the A bus cannot reach the B bus or the S-CPU's I/O */
  const uint32_t x = a & 0x40ffffu;
  return !((x & 0x40ff00u) == 0x2100 || (x & 0x40fe00u) == 0x4000 || (x & 0x40ffe0u) == 0x4200 || (x & 0x40ff80u) == 0x4300);
}
static uint8_t b_read(CoreBoard *b, uint8_t adr, uint64_t t) {
  if (adr < 0x40) { if (!b->ppu) return b->mdr; const uint8_t v = core_ppu_read(b->ppu, adr, t); return ppu_reg_drives_bus(adr) ? v : b->mdr; }
  if (adr == 0x80) { const uint8_t v = b->wram[b->wram_adr]; b->wram_adr = (b->wram_adr + 1) & 0x1ffffu; return v; }
  if (adr >= 0x40 && adr < 0x80 && b->apu) return core_apu_read_port(b->apu, adr & 3, t);
  return b->mdr;
}
static void b_write(CoreBoard *b, uint8_t adr, uint8_t v, uint64_t t, unsigned kind, uint32_t src) {
  if (adr < 0x40) { if (b->ppu) { if (kind == CORE_WK_HDMA_PORT) core_ppu_write_hdma(b->ppu, adr, v, t); else core_ppu_write(b->ppu, adr, v, t); } return; }
  if (adr == 0x80) { const uint32_t w = b->wram_adr; b->wram_adr = (w + 1) & 0x1ffffu; wram_put(b, w, v, kind, src); return; }
  if (adr >= 0x40 && adr < 0x80) { if (b->apu) core_apu_write_port(b->apu, adr & 3, v, apu_write_sample(b, t)); return; }
  if (adr >= 0x81 && adr <= 0x83) { const uint32_t sh = (adr - 0x81u) * 8u; b->wram_adr = ((b->wram_adr & ~(0xffu << sh)) | (uint32_t)v << sh) & 0x1ffffu; return; }
}
/* one byte of channel `ch` (its `idx`-th of the run): the read at t_read, the write at t_write (bsnes cpu/dma.cpp transfer: readA/readB mid-slot, the write at the slot's end) */
static void dma_byte(CoreBoard *b, const DmaShape *s, unsigned ch, unsigned idx, uint64_t t_read, uint64_t t_write) {
  uint8_t *r = b->dma[ch];
  const unsigned mode = r[0] & 7, ub = s->unit_bytes[mode] ? s->unit_bytes[mode] : 1;
  const uint8_t adr_b = (uint8_t)(r[1] + s->b_offset[mode][idx % ub]);
  const uint32_t a = (uint32_t)r[4] << 16 | (uint32_t)r[3] << 8 | r[2];
  const int valid = adr_b != 0x80 || ((a & 0xfe0000u) != 0x7e0000u && (a & 0x40e000u) != 0);   /* WRAM to WRAM is not transferred */
  if (!(r[0] & 0x80)) { b->bus_at = t_read; const uint8_t v = valid_a(a) ? board_read(b, a) : 0; b->bus_at = 0; b->mdr = v; if (valid) b_write(b, adr_b, v, t_write, CORE_WK_DMA_PORT, a); }
  else { const uint8_t v = valid ? b_read(b, adr_b, t_read) : 0; b->mdr = v; b->bus_at = t_write; if (valid_a(a)) board_write_k(b, a, v, CORE_WK_DMA_A, 0x2100u | adr_b); b->bus_at = 0; }
  if (!(r[0] & 0x08)) { const uint16_t na = (uint16_t)((r[3] << 8 | r[2]) + ((r[0] & 0x10) ? -1 : 1)); r[2] = (uint8_t)na; r[3] = (uint8_t)(na >> 8); }
  const uint16_t das = (uint16_t)((r[6] << 8 | r[5]) - 1); r[5] = (uint8_t)das; r[6] = (uint8_t)(das >> 8);
  tap(b, QM_UNIT_DMA_GENERAL, t_write);
}
/* the nested DMA unit: one entry per piece; the bytes whose slot ends inside a piece run at their clocks; events land where the shape's landing columns say */
typedef struct BoardDmaUnit {
  QmDmaUnit dma; CoreBoard *b; const DmaShape *s; DmaLayout lay;
  uint8_t ch[8]; unsigned nch, k;            /* channels in order; k = the channel running */
  uint64_t next_end; uint32_t left, idx;     /* body offset of the next byte's slot end; bytes left in channel k; its index */
  uint64_t setup, body, counted; uint32_t preempted;   /* for the tail when an HDMA runs inside (its nested charge counts in the rounding) */
  uint32_t nbytes[8];                        /* bytes each channel of ch[] moves (a cut channel: the bytes before the cut, and the kept one) */
  uint8_t nodec, recut;                      /* the kept byte after a cut does not count DAS down (das_residue); the host was cut: its total is recomputed */
  uint64_t prev_end;                         /* body offset where the last channel finished (its last byte's edge: that channel is still the current one there) */
  /* HDMA: the effects queued at their body offsets (the slot's end; reads were done when the halt was applied) */
  struct { uint64_t off; uint32_t adr, src; uint8_t v, bus; } op[64]; unsigned nop, kop;
  struct { uint64_t off; uint32_t a; } mk[96]; unsigned nmk, kmk;   /* the A-bus addresses of the transfers and reloads, at their slot starts (dma_sets_mar) */
  uint8_t dry;
} BoardDmaUnit;
static void dma_seek(BoardDmaUnit *u, uint64_t pos) {   /* from body offset `pos` (a channel's start) to its first byte */
  while (u->k < u->nch) {
    const uint8_t *r = u->b->dma[u->ch[u->k]];
    const uint32_t n = (uint32_t)(r[6] << 8 | r[5]);
    u->left = n ? n : 0x10000u; u->idx = 0;
    u->next_end = pos + u->s->channel_clocks + u->s->slot_clocks;
    return;
  }
  u->next_end = UINT64_MAX;
}
/* ShapeScpuPoints.dma_sets_mar (bsnes cpu/dma.cpp:97, 152, 162, 166: cpu.r.mar = addressA at every transfer): the A-bus addresses of the bytes a piece runs are published for the SA-1
 * wrapper (sa1/rom.cpp:1-7 conflict() reads mar) as zero-length entries of the DMA's kind in front of the piece's own entry (same start, so the log stays in order): one per run of
 * bytes on consecutive addresses (unit_offset: the clock the first byte's transfer starts at, pos: the bytes, arg: the first address | step << 24, reserved: DMA_MAR_TAG | slot clocks).
 * Only a board with an SA-1 publishes them (no other consumer reads them; the other logs and their hashes stay as they were). */
enum { DMA_MAR_TAG = 0x8000 };
typedef struct MarRuns { QmEntry e[16]; unsigned n; QmEntry cur; uint8_t ch; } MarRuns;   /* cur: the open run (pos 0: none) */
static void mar_flush(MarRuns *m) { if (m->cur.pos && m->n < 16) m->e[m->n++] = m->cur; memset(&m->cur, 0, sizeof m->cur); }
static void mar_byte(MarRuns *m, const QmUnit *qu, uint64_t slot_start, uint32_t slot, uint8_t ch, uint32_t a, unsigned stepcode) {
  QmEntry *c = &m->cur;
  const int32_t d = stepcode == 1 ? 1 : stepcode == 2 ? -1 : 0;
  if (c->pos && m->ch == ch && c->unit_offset + (uint64_t)c->pos * slot == slot_start && (c->arg >> 24) == stepcode &&
      ((c->arg + (uint32_t)(d * (int32_t)c->pos)) & 0xffffu) == (a & 0xffffu)) { c->pos++; return; }
  mar_flush(m);
  *c = (QmEntry){ 0, 0, slot_start, 1, (a & 0xffffffu) | stepcode << 24, qu->base.kind, qu->base.producer, (uint16_t)(DMA_MAR_TAG | slot) };
  m->ch = ch;
}
static void mar_publish(MarRuns *m, QmSink *sink, uint64_t at, int last, uint32_t slot, const QmUnit *qu, int has_align, uint64_t align_at) {   /* last: the piece ends the DMA (its tail step synchronizes at the end) */
  mar_flush(m);
  if (last) {
    if (!m->n) { m->e[0] = (QmEntry){ 0, 0, 0, 0, 0, qu->base.kind, qu->base.producer, (uint16_t)(DMA_MAR_TAG | slot) }; m->n = 1; }
    m->e[m->n - 1].reserved |= 0x4000;
  }
  if (has_align) {   /* the alignment step's end (an n == 0 marker, first) */
    const QmEntry a = { at, 0, align_at, 0, 0, qu->base.kind, qu->base.producer, (uint16_t)(DMA_MAR_TAG | 0x2000 | slot) };
    qm_sink_append(sink, &a);
  }
  for (unsigned i = 0; i < m->n; i++) { m->e[i].start = at; qm_sink_append(sink, &m->e[i]); }
}
static int mar_on(const CoreBoard *b) { return b->sa1 && xp(b)->dma_sets_mar && !b->dry; }
/* the markers of a piece [from, to) of unit u starting at `at`: the alignment step's end and the tail step's end are synchronizations only of a stand-alone unit (lay.align / lay.tail set) */
static void mar_piece(BoardDmaUnit *u, MarRuns *runs, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  const QmUnit *qu = &u->dma.unit;
  mar_publish(runs, sink, at, u->lay.tail && to >= qu->base.length, u->s->slot_clocks, qu, from < u->lay.align && u->lay.align <= to, at - from + u->lay.align);
}
static void dma_unit_piece(QmUnit *qu, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  BoardDmaUnit *u = (BoardDmaUnit *)qu;
  QmEntry e = { at, to - from, from, u->k < u->nch ? u->ch[u->k] : 0xff, 0, qu->base.kind, qu->base.producer, 0 };
  const int mar = mar_on(u->b);
  MarRuns runs; memset(&runs, 0, sizeof runs);
  if (!mar) qm_sink_append(sink, &e);
  const uint32_t rd = u->s->native.landing.slot_step ? u->s->native.landing.slot_step : u->s->slot_clocks;
  while (u->next_end <= to && u->k < u->nch) {
    const uint64_t tw = at + (u->next_end - from);
    if (mar) {
      const uint8_t *r = u->b->dma[u->ch[u->k]];
      mar_byte(&runs, qu, tw - u->s->slot_clocks, u->s->slot_clocks, u->ch[u->k], (uint32_t)r[4] << 16 | (uint32_t)r[3] << 8 | r[2], (r[0] & 0x08) ? 0u : (r[0] & 0x10) ? 2u : 1u);
    }
    if (!u->b->dry) {
      dma_byte(u->b, u->s, u->ch[u->k], u->idx, tw - (u->s->slot_clocks - rd), tw);
      if (u->nodec) { uint8_t *r = u->b->dma[u->ch[u->k]]; const uint16_t das = (uint16_t)((r[6] << 8 | r[5]) + 1); r[5] = (uint8_t)das; r[6] = (uint8_t)(das >> 8); }
    }
    u->nodec = 0;
    u->idx++;
    if (--u->left) u->next_end += u->s->slot_clocks;
    else { const uint64_t pos = u->next_end; u->prev_end = pos; u->k++; dma_seek(u, pos); }
  }
  if (mar) { mar_piece(u, &runs, sink, from, to, at); qm_sink_append(sink, &e); }
  qu->resume_pos = (uint32_t)to;
}
static const QmEdge *dma_unit_edges(const QmUnit *qu, unsigned *n) { (void)qu; *n = 0; return NULL; }
static uint64_t dma_unit_find_edge(const QmUnit *qu, uint64_t P, QmKind kind) {
  const BoardDmaUnit *u = (const BoardDmaUnit *)qu;
  const uint64_t base = qu->base.start + qu->inserted;
  const uint64_t off = dma_shape_land(u->s, &u->lay, (int64_t)P - (int64_t)base, kind);
  if (off == UINT64_MAX) return QM_NO_EDGE;
  const uint64_t at = base + off;
  return at < qm_unit_cursor(qu) || at > qm_unit_end(qu) || (at == qm_unit_end(qu) && !(qu->end_lands & QM_EVENT_BIT(kind))) ? QM_NO_EDGE : at;
}
static uint64_t dma_unit_insert(QmUnit *qu, QmSink *sink, QmEvent *ev) {
  BoardDmaUnit *u = (BoardDmaUnit *)qu;
  const uint64_t len = qm_unit_insert_default(qu, sink, ev);
  const QmKind k = qm_kind(&ev->base);
  /* the host's tail rounds over the nested HDMA's counted clocks, and over a refresh inside when the shape counts it (fpga) */
  const uint64_t add = k == QM_EVENT_HALT_HDMA ? ((CoreDmaHalt *)ev)->h.h.what + (u->s->refresh_in_resume_rounding ? ((CoreDmaHalt *)ev)->inner : 0)   /* what: its counted part (hdma_apply) */
                     : k == QM_EVENT_HALT_REFRESH && u->s->refresh_in_resume_rounding ? len : 0;
  if (add || u->recut) {
    u->counted += add; u->recut = 0;
    uint64_t setup = 0, tail = 0;
    const uint64_t total = dma_shape_halt_clocks_nested(u->s, qu->base.start, u->body, u->preempted, 0, u->counted, &setup, &tail);
    qu->base.length = total; u->lay.tail = tail;
  }
  return len;
}
static QmUnitOps s_dma_unit_ops;
/* the scheduler's events without the interrupts (taken at instruction ends, never inside a DMA: they wait behind it) */
static QmEvent *halt_first(const CoreSched *s, uint64_t before) {
  for (unsigned i = 0; i < s->npend && s->pend[i]->due < before; i++) if (!qm_is_interrupt_kind(qm_kind(&s->pend[i]->base))) return s->pend[i];
  return NULL;
}
/* the lines a halt spans are planned as it reaches them (the PPU, behind the halt, does not enter them until it is done): a line at a time,
 * until the first halt due before `before` lies before the first line not planned (a line's halts are due at or after its start, so no halt
 * of an unplanned line can come before it), or the planned lines cover `before` */
static QmEvent *halts_peek(void *ctx, uint64_t before) {
  CoreBoard *b = ctx;
  for (;;) {
    QmEvent *ev = halt_first(b->sched, before);
      if (ev ? ev->due < b->planned_next : b->planned_next >= before) return ev;
    CoreBeam ln; core_ppu_beam_at(b->ppu, b->planned_next, &ln);
    plan_line(b, &ln, 0, PLAN_ALL);
    b->planned_next = ln.line_start + ln.line_len;
  }
}
static void halts_take(void *ctx) { CoreBoard *b = ctx; QmEvent *ev = halt_first(b->sched, UINT64_MAX); if (ev) core_sched_cancel(b->sched, ev); }
/* ShapeScpuPoints.refresh_before_dma: a general DMA about to land is preceded by a line's refresh due after the DMA's request that lands at or before it (the driver checks the landing) */
static QmEvent *halts_before(void *ctx, const QmEvent *ev) {
  CoreBoard *b = ctx;
  if (b->dma_run || qm_kind(&ev->base) != QM_EVENT_HALT_DMA || !xp(b)->refresh_before_dma) return NULL;
  for (unsigned i = 0; i < b->sched->npend; i++) {
    QmEvent *p = b->sched->pend[i];
    if (p != ev && qm_kind(&p->base) == QM_EVENT_HALT_REFRESH && p->due >= ev->due) return p;
  }
  return NULL;
}
/* the S-CPU cycle the DMA preempts: the one starting where it landed (the unit's next cycle, or the next instruction's opcode fetch) */
static uint32_t preempted_len(const CoreBoard *b) {
  const CoreInsnUnit *iu = b->scpu->stepping ? &b->scpu->prov : &b->scpu->unit;   /* inside a step: the access clock's provisional unit */
  uint64_t off = 0;
  for (uint32_t k = 0; k < iu->ncyc; k++) { if (off == iu->insn.unit.published) return iu->cyc[k].len; off += iu->cyc[k].len; }
  if (xp(b)->dma_preempts_wait_cycle) { const uint8_t w = core_scpu_wait_len(b->scpu); if (w) return w; }   /* the S-CPU waits: the next cycle is a wait cycle (bsnes instructionWait's idle()) */
  const Interp816 *cpu = b->scpu->cpu;
  return shape_bus_clocks(b->scpu->model, (uint32_t)cpu->k << 16 | cpu->pc, b->scpu->fast);
}
/* the DMA family's rules of the run: the general row of the execution model's DMA rule set (zero: none) */
static DmaFamily dma_family(const CoreBoard *b) { DmaShape sh; const DmaShape *s = general_shape(b, &sh); DmaFamily f; memset(&f, 0, sizeof f); if (s) f = s->native.family; return f; }
static int dma_shared_delay(const CoreBoard *b) { DmaShape sh; const DmaShape *s = general_shape(b, &sh); return s && s->native.same_edge.shared_delay; }
/* the general DMA of d at `start`: its unit published (the halts inside it taken), d->len set; returns its end. The carried counter takes its counted clocks. */
static uint64_t dma_member(CoreBoard *b, CoreDmaHalt *d, QmSink *sink, uint64_t start) {
  DmaShape sh; const DmaShape *s = general_shape(b, &sh);   /* lives through the unit's publication below */
  BoardDmaUnit *u = calloc(1, sizeof *u);
  if (!s || !u) { core_fail("board: no general DMA shape"); free(u); d->len = 0; return start; }
  u->b = b; u->s = s;
  uint32_t bytes[8];
  for (unsigned c = 0; c < 8; c++) if (d->channels & (1u << c)) { bytes[u->nch] = (uint32_t)(b->dma[c][6] << 8 | b->dma[c][5]); u->nbytes[u->nch] = bytes[u->nch] ? bytes[u->nch] : 0x10000u; u->ch[u->nch++] = (uint8_t)c; }
  const uint64_t body = dma_shape_body_clocks(s, u->nch, bytes);
  uint64_t setup = 0, tail = 0;
  const uint64_t total = dma_shape_halt_clocks(s, start, body, preempted_len(b), &setup, &tail);
  dma_shape_layout_general(s, setup - s->setup_clocks, u->nch, bytes, tail, &u->lay);
  if (!s_dma_unit_ops.piece) { s_dma_unit_ops = qm_dma_default_ops; s_dma_unit_ops.piece = dma_unit_piece; s_dma_unit_ops.edges = dma_unit_edges; s_dma_unit_ops.find_edge = dma_unit_find_edge; s_dma_unit_ops.insert = dma_unit_insert; }
  qm_unit_init(&u->dma.unit, &s_dma_unit_ops, QM_UNIT_DMA_GENERAL, QM_PART_SCPU, start, total);
  u->setup = setup; u->body = body; u->preempted = preempted_len(b);
  dma_seek(u, setup);
  QmEventSource src = { b, halts_peek, halts_take, NULL, NULL };
  b->dma_run = u;
  /* the end landing needs a refresh that is its own step after the tail; a cost model that rounds the tail over the refresh (refresh_in_resume_rounding) counts it into the tail instead */
  u->dma.unit.end_lands = s->native.landing.end_lands[DMA_LK_REFRESH] && !s->refresh_in_resume_rounding ? QM_EVENT_BIT(QM_EVENT_HALT_REFRESH) : 0u;
  qm_publish_segmented(&u->dma.unit, sink, &src);
  b->dma_run = NULL;
  const uint64_t end = qm_unit_end(&u->dma.unit);
  d->len = end - start; d->applied = 1; d->channels = 0;
  b->dma_counter = (uint8_t)((u->setup + u->body + u->counted) % 24u);
  free(u);
  return end;
}
/* a request served: the acceptance it stood on ends with the halt (dmaActive cleared); requests still pending need their own acceptance again */
static void stale_clear(CoreBoard *b) {
  if (!b->dma_stale) return;
  b->dma_stale = 0;
  CoreDmaHalt *ev[4] = { &b->dma_ev, &b->hdma_init_ev, &b->hdma_line_ev[0], &b->hdma_line_ev[1] };
  for (unsigned i = 0; i < 4; i++) ev[i]->h.h.ev.base.flags &= (uint16_t)~(QM_F_ACCEPTED | QM_F_LAND_KIND(0xff));
}
/* the stale acceptance (stale_accept): every DMA-family request pending, and each one made until a request is served, lands with no acceptance cycle */
static void stale_set(CoreBoard *b) {
  b->dma_stale = 1;
  CoreDmaHalt *ev[4] = { &b->dma_ev, &b->hdma_init_ev, &b->hdma_line_ev[0], &b->hdma_line_ev[1] };
  for (unsigned i = 0; i < 4; i++) if (is_pending(b, &ev[i]->h.h.ev)) {
    QmEvent *e = &ev[i]->h.h.ev;
    core_sched_cancel(b->sched, e); e->base.flags |= QM_F_ACCEPTED;
    if (!core_sched_schedule(b->sched, e)) core_fail("board: the scheduler is full");
  }
}
/* the other DMA-family request the family's join (DMA_JOIN_EDGE) takes into a halt applied at `at`: pending, of the other kind, due by at - join_lead */
static QmEvent *join_other(CoreBoard *b, const QmEvent *self, const DmaFamily *f, uint64_t at) {
  if (!f->defined || f->join != DMA_JOIN_EDGE || b->dma_run || !b->sched) return NULL;
  const QmKind sk = qm_kind(&self->base);
  for (unsigned i = 0; i < b->sched->npend; i++) {
    QmEvent *p = b->sched->pend[i];
    const QmKind k = qm_kind(&p->base);
    if (p == self || k == sk || (k != QM_EVENT_HALT_DMA && k != QM_EVENT_HALT_HDMA)) continue;
    if (p->due + f->join_lead <= at) return p;
  }
  return NULL;
}
static void group_apply(CoreBoard *b, QmEvent *self, QmEvent *other, QmSink *sink);
static CoreDmaHalt *hdma_request_pending(CoreBoard *b);
static uint64_t serve_before_held(CoreBoard *b, CoreDmaHalt *d, QmSink *sink, uint64_t start);
/* would the pending request d land at `at` in the S-CPU's unit being cut there (its own landing rule): the shared delay's "served at this call" */
static int hdma_lands_at(const CoreBoard *b, const CoreDmaHalt *d, uint64_t at) {
  const CoreInsnUnit *iu = b->scpu->stepping ? &b->scpu->prov : &b->scpu->unit;
  const QmUnit *q = &iu->insn.unit;
  if (qm_unit_cursor(q) != at) return 1;   /* not cut at the cursor of that unit (no such context today): served here */
  return qm_event_find_edge(q, &d->h.h.ev, d->h.h.ev.due) == at;
}
static void dma_apply(QmEvent *ev, QmSink *sink) {
  CoreDmaHalt *d = (CoreDmaHalt *)ev;
  CoreBoard *b = d->b;
  const DmaFamily f = dma_family(b);
  QmEvent *o = join_other(b, ev, &f, ev->base.start);
  if (o) { group_apply(b, ev, o, sink); return; }
  CoreDmaHalt *h = dma_shared_delay(b) ? hdma_request_pending(b) : NULL;
  if (h && h->h.h.ev.due <= ev->base.start) {   /* MesenCE MD7: an HDMA armed before this call re-armed the shared delay: the HDMA is served first, the DMA waits */
    b->dma_held = 1;
    if (hdma_lands_at(b, h, ev->base.start)) {   /* the HDMA is served at this very call (armed by the previous one): it runs here, the DMA at the next call */
      QmEvent *he = &h->h.h.ev;
      core_sched_cancel(b->sched, he); qm_place(&he->base, ev->base.start, he->base.length);
      const uint64_t end = serve_before_held(b, h, sink, ev->base.start);
      d->len = end - ev->base.start; d->applied = 1;
      ev->base.flags |= (uint16_t)(he->base.flags & (QM_F_LOCKS_START | QM_F_IN_CYCLE));
      return;
    }
    d->len = 0; d->applied = 1;   /* this call only clears the re-armed delay (TODO(inventory): the zero-length halt keeps the DMA rule's start lock) */
    return;
  }
  if (!d->channels && f.defined && !f.empty_halts) {   /* every channel was cut before it ran: skipped (no halt); the acceptance stays standing */
    d->len = 0; d->applied = 1;
    if (f.stale_accept) stale_set(b);
    return;
  }
  stale_clear(b);
  dma_member(b, d, sink, ev->base.start);
}
/* A prediction (the S-CPU's access clock walk applies the halts it places, core_scpu.h dry_hook): begin snapshots the board and the scheduler
 * and turns bus effects off (no byte moves, no taps); end puts everything back. The halts' own applies run unchanged, so a length predicted is
 * the one publication computes (alignment, the preempted cycle, the refreshes and nested HDMAs inside, the fpga tail rounding). */
static CoreSched s_sched_snap;
static void board_dry(void *ctx, int begin) {
  CoreBoard *b = ctx;
  if (begin) {
    if (b->dry) { core_fail("board: a prediction inside a prediction"); return; }
    if (!b->snap && !(b->snap = malloc(sizeof *b))) { core_fail("board: out of memory"); return; }
    memcpy(b->snap, b, sizeof *b); s_sched_snap = *b->sched;
    b->dry = 1; b->tap = NULL;
  } else if (b->dry) {
    memcpy(b, b->snap, sizeof *b); *b->sched = s_sched_snap;
  }
}
static void discard(void *ctx, const QmEntry *e) { (void)ctx; (void)e; }
/* A DMA or HDMA halt's length before it runs, asked outside a walk: its apply in a prediction (taking the halts before it and itself, as
 * publication does). */
static uint64_t predict_length(const QmEvent *cev) {
  QmEvent *ev = (QmEvent *)cev;
  CoreDmaHalt *d = (CoreDmaHalt *)ev;
  CoreBoard *b = d->b;
  if (d->applied || b->dry || !b->sched) return d->len;
  board_dry(b, 1);
  for (unsigned i = 0; i < b->sched->npend;) {
    QmEvent *p = b->sched->pend[i];
    if (qm_is_interrupt_kind(qm_kind(&p->base))) { i++; continue; }
    core_sched_cancel(b->sched, p);
    if (p == ev) break;
  }
  QmSink sink = { NULL, discard };
  qm_event_apply(ev, &sink);
  const uint64_t len = d->len;
  board_dry(b, 0);
  return len;
}
static uint64_t dma_length(const QmEvent *ev) { return predict_length(ev); }
static const QmEventOps s_dma_halt_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, dma_apply, dma_length };
/* the general DMA's halt event, scheduled at `due` (accept: QM_F_ACCEPTED and its landing kind, or 0) */
static void dma_event_make(CoreBoard *b, uint64_t due, uint8_t channels, uint16_t accept) {
  core_halt_init(&b->dma_ev.h, QM_EVENT_HALT_DMA, &b->scpu->part, due, channels, HALT_ROLE_DMA_START, 0);
  b->dma_ev.h.h.ev.base.ops = &s_dma_halt_ops.base;
  core_halt_lock_from_model(&b->dma_ev.h, b->scpu->model); core_halt_in_cycle_from_model(&b->dma_ev.h, shape65_behavior(b->scpu->table));
  b->dma_ev.h.h.ev.base.flags |= accept;
  if (xp(b)->refresh_before_dma) b->dma_ev.h.h.ev.base.flags |= QM_F_KEEPS_AGE;
  b->dma_ev.b = b; b->dma_ev.channels = channels; b->dma_ev.len = 0; b->dma_ev.applied = 0; b->dma_ev.cut = 0;
  if (!core_sched_schedule(b->sched, &b->dma_ev.h.h.ev)) core_fail("board: the scheduler is full");
}
static CoreDmaHalt *hdma_line_pending(CoreBoard *b);
/* the HDMA request pending (line or init), not yet served */
static CoreDmaHalt *hdma_request_pending(CoreBoard *b) {
  CoreDmaHalt *l = hdma_line_pending(b);
  if (l) return l;
  return is_pending(b, &b->hdma_init_ev.h.h.ev) ? &b->hdma_init_ev : NULL;
}
static void dma_start(CoreBoard *b, uint8_t channels, uint64_t w) {
  if (!channels || !b->sched || !b->ppu) return;
  if (is_pending(b, &b->dma_ev.h.h.ev) || b->dma_held) { b->dma_ev.channels |= channels; return; }
  dma_event_make(b, w, channels, b->dma_stale ? QM_F_ACCEPTED : 0);
  tap(b, QM_EVENT_HALT_DMA, w);
}

/* ---- HDMA (step 4) ---- */
static const HaltShape *hdma_row(const CoreBoard *b, HaltRole role) {
  unsigned n = 0; const HaltShape *set = scpu_halt_shapes(b->ppu->ref, &n);
  return halt_shape_find(set, n, role);
}
static const DmaShape *hdma_shape(const CoreBoard *b, DmaShape *out) { return pair_dma_shape(b, QM_UNIT_DMA_HDMA, out); }
static int hdma_active(const CoreBoard *b, unsigned c) { return (b->hdmaen >> c & 1) && !(b->hdma_done >> c & 1); }
static int hdma_any_active(const CoreBoard *b) { return (b->hdmaen & ~b->hdma_done & 0xff) != 0; }
static int hdma_finished(const CoreBoard *b, unsigned c) { for (unsigned k = c + 1; k < 8; k++) if (hdma_active(b, k)) return 0; return 1; }
static void hdma_sync_reset(CoreBoard *b, uint64_t now) {   /* bsnes hdmaReset at the setup position of a frame where HDMA was disabled there */
  if (b->hdma_reset_at && now >= b->hdma_reset_at) { b->hdma_done = 0; b->hdma_xfer = 0; b->hdma_reset_at = 0; }
}
static BoardDmaUnit *s_mk_unit; static uint64_t s_mk_t;   /* the HDMA unit whose reloads are being run (marks on), and the body offset of the next table read's slot */
static void hdma_mk(BoardDmaUnit *u, uint64_t off, uint32_t a) { if (u->nmk < sizeof u->mk / sizeof u->mk[0]) { u->mk[u->nmk].off = off; u->mk[u->nmk].a = a & 0xffffffu; u->nmk++; } else core_fail("board: HDMA address marks overflow"); }
static uint8_t hdma_read_a(CoreBoard *b, uint32_t a) {
  if (s_mk_unit) { hdma_mk(s_mk_unit, s_mk_t, a); s_mk_t += s_mk_unit->s->slot_clocks; }
  const uint8_t v = valid_a(a) ? board_read(b, a) : 0; b->mdr = v; return v;
}
/* bsnes Channel::hdmaReload: its timing (terminated, a later channel live) for the work row */
static void hdma_reload(CoreBoard *b, unsigned c, int *terminated, int *later) {
  uint8_t *r = b->dma[c];
  uint16_t a2 = (uint16_t)(r[9] << 8 | r[8]);
  const uint8_t data = hdma_read_a(b, (uint32_t)r[4] << 16 | a2);
  *terminated = 0; *later = 0;
  if ((r[10] & 0x7f) == 0) {
    r[10] = data; a2++;
    const int done = r[10] == 0;
    b->hdma_done = (uint8_t)((b->hdma_done & ~(1u << c)) | (unsigned)done << c);
    b->hdma_xfer = (uint8_t)((b->hdma_xfer & ~(1u << c)) | (unsigned)!done << c);
    *terminated = done; *later = !hdma_finished(b, c);
    if (r[0] & 0x40) {
      r[6] = hdma_read_a(b, (uint32_t)r[4] << 16 | a2++);
      r[5] = 0;
      if (!(done && hdma_finished(b, c))) { const uint8_t hi = hdma_read_a(b, (uint32_t)r[4] << 16 | a2++); r[5] = r[6]; r[6] = hi; }
    }
  }
  r[8] = (uint8_t)a2; r[9] = (uint8_t)(a2 >> 8);
}
static void hdma_op(BoardDmaUnit *u, uint64_t off, uint32_t adr, uint8_t v, uint8_t bus, uint32_t src) {
  if (u->nop < sizeof u->op / sizeof u->op[0]) { u->op[u->nop].off = off; u->op[u->nop].adr = adr; u->op[u->nop].src = src; u->op[u->nop].v = v; u->op[u->nop].bus = bus; u->nop++; }
  else core_fail("board: HDMA effects overflow");
}
/* run the init (line = 0) or line work now, queueing the writes at their body offsets from `pos`; returns the work in clocks */
static uint64_t hdma_work(CoreBoard *b, BoardDmaUnit *u, int line, uint64_t pos) {   /* u->dry: count only (no effects queued, no B-bus reads) */
  const DmaShape *s = u->s; uint64_t t = pos;
  BoardDmaUnit *const mk = !u->dry && mar_on(b) ? u : NULL;   /* dma_sets_mar: the A-bus addresses are marked (reloads through hdma_read_a, transfers here) */
  if (!line) {
    for (unsigned c = 0; c < 8; c++) {
      b->hdma_xfer |= (uint8_t)(1u << c);
      if (!(b->hdmaen >> c & 1)) continue;
      uint8_t *r = b->dma[c]; r[8] = r[2]; r[9] = r[3]; r[10] = 0;
      int term, later; s_mk_unit = mk; s_mk_t = t; hdma_reload(b, c, &term, &later); s_mk_unit = NULL;
      t += dma_shape_hdma_init_work(s, (r[0] & 0x40) != 0, term, later);
    }
    return t - pos;
  }
  const uint32_t rd = s->native.landing.slot_step ? s->native.landing.slot_step : s->slot_clocks;
  for (unsigned c = 0; c < 8; c++) {   /* bsnes hdmaTransfer, every channel, then hdmaAdvance */
    if (!hdma_active(b, c) || !(b->hdma_xfer >> c & 1)) continue;
    uint8_t *r = b->dma[c]; const unsigned mode = r[0] & 7, ub = s->unit_bytes[mode] ? s->unit_bytes[mode] : 1;
    for (unsigned i = 0; i < ub; i++) {
      uint32_t a;
      if (r[0] & 0x40) { const uint16_t ia = (uint16_t)(r[6] << 8 | r[5]); a = (uint32_t)r[7] << 16 | ia; r[5] = (uint8_t)(ia + 1); r[6] = (uint8_t)((ia + 1) >> 8); }
      else { const uint16_t ha = (uint16_t)(r[9] << 8 | r[8]); a = (uint32_t)r[4] << 16 | ha; r[8] = (uint8_t)(ha + 1); r[9] = (uint8_t)((ha + 1) >> 8); }
      const uint8_t adr_b = (uint8_t)(r[1] + s->b_offset[mode][i]);
      const int valid = adr_b != 0x80 || ((a & 0xfe0000u) != 0x7e0000u && (a & 0x40e000u) != 0);
      if (mk) hdma_mk(mk, t, a);
      t += s->slot_clocks;
      if (u->dry) continue;
      if (!(r[0] & 0x80)) { const uint8_t v = hdma_read_a(b, a); if (valid) hdma_op(u, t, adr_b, v, 1, a); }
      else { const uint8_t v = valid ? b_read(b, adr_b, u->dma.unit.base.start + t - (s->slot_clocks - rd)) : 0; b->mdr = v; if (valid_a(a)) hdma_op(u, t, a, v, 0, 0x2100u | adr_b); }
    }
  }
  for (unsigned c = 0; c < 8; c++) {
    if (!hdma_active(b, c)) continue;
    uint8_t *r = b->dma[c];
    r[10]--; b->hdma_xfer = (uint8_t)((b->hdma_xfer & ~(1u << c)) | (unsigned)((r[10] & 0x80) != 0) << c);
    const int reload = (r[10] & 0x7f) == 0;
    int term, later; s_mk_unit = mk; s_mk_t = t; hdma_reload(b, c, &term, &later); s_mk_unit = NULL;
    t += dma_shape_hdma_line_work(s, r[0] & 7, (r[0] & 0x40) != 0, 0, reload, term, later);
  }
  return t - pos;
}
static void hdma_unit_piece(QmUnit *qu, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  BoardDmaUnit *u = (BoardDmaUnit *)qu;
  QmEntry e = { at, to - from, from, 0xff, 0, qu->base.kind, qu->base.producer, 0 };
  if (mar_on(u->b)) {
    MarRuns runs; memset(&runs, 0, sizeof runs);
    for (; u->kmk < u->nmk && u->mk[u->kmk].off < to; u->kmk++) mar_byte(&runs, qu, at - from + u->mk[u->kmk].off, u->s->slot_clocks, 0, u->mk[u->kmk].a, 1);
    mar_piece(u, &runs, sink, from, to, at);
  }
  qm_sink_append(sink, &e);
  for (; u->kop < u->nop && u->op[u->kop].off <= to; u->kop++) {
    const uint64_t tw = at + (u->op[u->kop].off - from);
    if (u->op[u->kop].bus) b_write(u->b, (uint8_t)u->op[u->kop].adr, u->op[u->kop].v, tw, CORE_WK_HDMA_PORT, u->op[u->kop].src);
    else board_write_k(u->b, u->op[u->kop].adr, u->op[u->kop].v, CORE_WK_HDMA_A, u->op[u->kop].src);
    tap(u->b, QM_UNIT_DMA_HDMA, tw);
  }
  qu->resume_pos = (uint32_t)to;
}
static QmUnitOps s_hdma_unit_ops;
static void hdma_plan_line(CoreBoard *b, uint64_t after, const CoreDmaHalt *busy);
/* D12: the general-DMA channels an HDMA clears as it runs (cancel_init: its enabled channels; cancel_line: its active ones, before its own advance) */
static uint8_t hdma_cancel_set(const CoreBoard *b, const DmaFamily *f, int line) {
  if (!f->defined) return 0;
  if (!line) return f->cancel_init ? b->hdmaen : 0;
  uint8_t m = 0;
  if (f->cancel_line) for (unsigned c = 0; c < 8; c++) if (hdma_active(b, c)) m |= (uint8_t)(1u << c);
  return m;
}
/* D12: an HDMA inserted at the running general DMA's current position clears `cancel` from its channels (k on). Channel k cut before its overhead is skipped;
 * cut at its overhead edge it moves one byte when keep_one_byte (none otherwise); cut after a byte it ends there; with das_residue the byte before the cut
 * does not count DAS down (undone here, before the HDMA's work; the kept byte: not counted when it moves). Later channels cut are dropped. The layout and the
 * body are rebuilt for what is left (the pieces before the cut are published); the total is recomputed by dma_unit_insert. Returns the channels cut;
 * *emptied: no channel of the host stays enabled (bsnes dmaEnable() false after the HDMA). */
static uint8_t dma_unit_cut(BoardDmaUnit *u, uint8_t cancel, const DmaFamily *f, int *emptied) {
  *emptied = 0;
  if (!cancel) return 0;
  CoreBoard *b = u->b; const DmaShape *s = u->s;
  const uint64_t P = u->dma.unit.published;
  /* at the edge after a channel's last byte that channel is still the current one (its loop's edge(): bsnes the count is not decremented after it) */
  const int at_prev = u->k > 0 && u->idx == 0 && P == u->prev_end;
  uint8_t cut = 0;
  for (unsigned i = at_prev ? u->k - 1u : u->k; i < u->nch; i++) if (cancel >> u->ch[i] & 1) cut |= (uint8_t)(1u << u->ch[i]);
  if (!cut) return 0;
  if (at_prev && (cancel >> u->ch[u->k - 1] & 1) && f->das_residue && !b->dry) {
    uint8_t *r = b->dma[u->ch[u->k - 1]]; const uint16_t das = (uint16_t)((r[6] << 8 | r[5]) + 1); r[5] = (uint8_t)das; r[6] = (uint8_t)(das >> 8);
  }
  if (u->k >= u->nch) { *emptied = at_prev && (cancel >> u->ch[u->k - 1] & 1); return cut; }
  const int kcut = (cancel >> u->ch[u->k] & 1) != 0;
  int remove_k = 0;
  if (kcut) {
    const uint64_t chan_start = u->next_end - s->channel_clocks - s->slot_clocks;   /* idx 0: the channel's start */
    if (u->idx == 0 && P < chan_start + s->channel_clocks) remove_k = 1;
    else if (u->idx == 0) { u->left = f->keep_one_byte ? 1u : 0u; u->nodec = (uint8_t)(u->left && f->das_residue); }
    else {
      u->left = 0;
      if (f->das_residue && !b->dry) { uint8_t *r = b->dma[u->ch[u->k]]; const uint16_t das = (uint16_t)((r[6] << 8 | r[5]) + 1); r[5] = (uint8_t)das; r[6] = (uint8_t)(das >> 8); }
    }
  }
  uint8_t ch[8]; uint32_t nb[8]; unsigned n = 0, k = u->k;
  for (unsigned i = 0; i < u->k; i++) { ch[n] = u->ch[i]; nb[n++] = u->nbytes[i]; }
  if (!remove_k) { ch[n] = u->ch[u->k]; nb[n++] = kcut ? u->idx + u->left : u->nbytes[u->k]; }
  for (unsigned i = u->k + 1; i < u->nch; i++) if (!(cancel >> u->ch[i] & 1)) { ch[n] = u->ch[i]; nb[n++] = u->nbytes[i]; }
  *emptied = kcut && n == (remove_k ? k : k + 1u) && !(at_prev && !(cancel >> u->ch[k - 1] & 1));   /* channel k cut, none after it left (and the one just finished cut) */
  memcpy(u->ch, ch, n); memcpy(u->nbytes, nb, n * sizeof nb[0]); u->nch = n;
  if (remove_k) dma_seek(u, P);
  else if (kcut && !u->left) { u->k++; dma_seek(u, P); }
  /* the body and layout of what remains (a channel moving 0 bytes: its overhead only) */
  uint32_t lb[8]; uint64_t body = 0;
  for (unsigned i = 0; i < n; i++) { lb[i] = nb[i] >= 0x10000u ? 0u : (nb[i] ? nb[i] : 1u); body += s->channel_clocks + (uint64_t)nb[i] * s->slot_clocks; }
  const uint64_t align = u->lay.align, tail = u->lay.tail;
  dma_shape_layout_general(s, align, n, lb, tail, &u->lay);
  for (unsigned i = 0; i < n && 2 * i + 1 < u->lay.nruns; i++) if (!nb[i]) u->lay.run[2 * i + 1].clocks = 0;
  u->body = body; u->recut = 1;
  return cut;
}
enum { HDMA_ALONE = 0, HDMA_NESTED = 1, HDMA_GROUP = 2 };
static int dma_armed(const CoreBoard *b, const DmaFamily *f, uint64_t at) {   /* the general DMA's channels are enabled at `at` (its write has taken effect) */
  return b->dma_group || b->dma_held || (b->sched && is_pending(b, &b->dma_ev.h.h.ev) && b->dma_ev.h.h.ev.due + f->join_lead <= at);
}
/* the HDMA of d at `start`: stand-alone, inside the running general DMA (its nested charge), or the first member of a joined halt (HDMA_GROUP: unaligned while
 * the DMA after it has a channel, same_edge.unaligned; no tail while it does; with none left it ends the halt with a tail rounded from the carried counter).
 * Its cut (D12) is applied to the DMA enabled at its start. Returns its end. */
static uint64_t hdma_member(CoreBoard *b, CoreDmaHalt *d, QmSink *sink, uint64_t start, int mode) {
  const int line = d->channels != 0;
  const DmaFamily f = dma_family(b);
  DmaShape sh; const DmaShape *s = hdma_shape(b, &sh);   /* lives through the unit's publication below */
  BoardDmaUnit *u = calloc(1, sizeof *u);
  if (!s || !u) { core_fail("board: no HDMA shape"); free(u); d->len = 0; return start; }
  u->b = b; u->s = s; u->dry = b->dry;
  if (!line) { b->hdma_done = 0; b->hdma_xfer = 0; b->hdma_reset_at = 0; }   /* bsnes hdmaReset at the setup position */
  u->dma.unit.base.start = start;
  const uint8_t cancel = hdma_cancel_set(b, &f, line);
  const int unaligned = mode == HDMA_GROUP && s->native.same_edge.unaligned && b->dma_ev.channels;
  int emptied = 0;
  d->cut = 0;
  if (mode == HDMA_NESTED) d->cut = dma_unit_cut(b->dma_run, cancel, &f, &emptied);
  else if (cancel && dma_armed(b, &f, start)) { d->cut = b->dma_ev.channels & cancel; b->dma_ev.channels &= (uint8_t)~cancel; }
  uint64_t setup = 0, tail = 0, total, counted;
  if (mode == HDMA_NESTED) {   /* inside a general DMA: its nested charge (align step, set-up, work; a tail only when its cut empties the host and the family says so) */
    const DmaNested *n = &s->native.nested;
    const uint64_t align = n->align_grid ? n->align_grid - (start & (n->align_grid - 1u)) : 0;
    setup = align + s->setup_clocks;
    const uint64_t work = hdma_work(b, u, line, setup);
    if (n->tail) core_fail("board: a nested HDMA tail is not modeled");
    counted = (n->align_counts ? align : 0) + (n->setup_counts ? s->setup_clocks + work : 0);
    if (emptied && f.cut_hdma_tail) {   /* bsnes timing.cpp:178-181: rounded over the host's counter (its clocks to here, the nested ones, this one's) */
      const BoardDmaUnit *h = b->dma_run; const uint64_t cnt = h->dma.unit.published + h->counted + counted;
      tail = h->preempted ? h->preempted - cnt % h->preempted : 0;
    }
    total = setup + work + tail;
  } else if (unaligned) {   /* joined, before a DMA with a channel: no alignment; counted onto the carried counter */
    setup = s->setup_clocks;
    const uint64_t work = hdma_work(b, u, line, setup);
    counted = setup + work;
    if (!b->dma_ev.channels && !f.empty_halts) {   /* its cut left the DMA no channel: it ends the halt (bsnes timing.cpp:178-181, counter.dma not set by an unaligned start) */
      const uint32_t pre = preempted_len(b);
      const uint64_t cnt = (f.carried_counter ? b->dma_counter : 0u) + counted;
      tail = s->end_grid_preempted ? (pre ? pre - cnt % pre : 0u) : s->end_clocks;
    }
    total = setup + work + tail;
    b->dma_counter = (uint8_t)((b->dma_counter + counted) % 24u);
  } else {
    const uint64_t align = s->align_grid ? s->align_grid - ((start + s->align_offset) & (s->align_grid - 1u)) : 0;
    const uint64_t work = hdma_work(b, u, line, align + s->setup_clocks);
    total = dma_shape_halt_clocks(s, start, work, preempted_len(b), &setup, &tail);
    if (mode == HDMA_GROUP && b->dma_ev.channels) { total -= tail; tail = 0; }   /* a DMA follows in the same halt: it realigns */
    counted = total;
    b->dma_counter = (uint8_t)((setup + work) % 24u);
  }
  dma_shape_layout_hdma(s, setup - s->setup_clocks, total - setup - tail, tail, &u->lay);
  if (!s_hdma_unit_ops.piece) { s_hdma_unit_ops = qm_dma_default_ops; s_hdma_unit_ops.piece = hdma_unit_piece; s_hdma_unit_ops.edges = dma_unit_edges; s_hdma_unit_ops.find_edge = dma_unit_find_edge; }
  qm_unit_init(&u->dma.unit, &s_hdma_unit_ops, QM_UNIT_DMA_HDMA, QM_PART_SCPU, start, total);
  QmEventSource src = { b, halts_peek, halts_take, NULL, NULL };
  qm_publish_segmented(&u->dma.unit, sink, &src);
  const uint64_t end = qm_unit_end(&u->dma.unit);
  d->len = end - start; d->applied = 1;
  d->inner = u->dma.unit.inserted;
  d->h.h.what = (uint32_t)counted;
  free(u);
  hdma_plan_line(b, start, d);
  return end;
}
static void dma_event_make(CoreBoard *b, uint64_t due, uint8_t channels, uint16_t accept);
/* same_edge.shared_delay: the HDMA d served at `start` while the general DMA is held behind it: charged as the first of two requests (its DMA's channels are
 * set: MesenCE needSync false, no alignment and no tail; it cuts them), then the DMA is served at the next call, the first S-CPU cycle end after it (no new
 * delay: QM_F_ACCEPTED on the HDMA's check points). Returns the HDMA's end. */
static uint64_t serve_before_held(CoreBoard *b, CoreDmaHalt *d, QmSink *sink, uint64_t start) {
  b->dma_group = 1;
  const uint64_t end = hdma_member(b, d, sink, start, HDMA_GROUP);
  b->dma_group = 0; b->dma_held = 0;
  dma_event_make(b, end + 1, b->dma_ev.channels, (uint16_t)(QM_F_ACCEPTED | QM_F_LAND_KIND(QM_EVENT_HALT_HDMA)));
  return end;
}
static void hdma_apply(QmEvent *ev, QmSink *sink) {
  CoreDmaHalt *d = (CoreDmaHalt *)ev;
  CoreBoard *b = d->b;
  DmaShape sh; const DmaShape *s = hdma_shape(b, &sh);
  if (b->dma_run) { hdma_member(b, d, sink, ev->base.start, s && s->native.nested.defined ? HDMA_NESTED : HDMA_ALONE); return; }
  const DmaFamily f = dma_family(b);
  QmEvent *o = join_other(b, ev, &f, ev->base.start);
  if (o) { group_apply(b, ev, o, sink); return; }
  stale_clear(b);
  /* same_edge.shared_delay (MesenCE MD7): a DMA armed before this call waits behind the HDMA (one request per call, the HDMA first) */
  if (dma_shared_delay(b) && !b->dma_held && is_pending(b, &b->dma_ev.h.h.ev) && b->dma_ev.h.h.ev.due <= ev->base.start) { core_sched_cancel(b->sched, &b->dma_ev.h.h.ev); b->dma_held = 1; }
  if (b->dma_held) { serve_before_held(b, d, sink, ev->base.start); return; }
  hdma_member(b, d, sink, ev->base.start, HDMA_ALONE);
}
/* D14: one halt for the requests the family's join serves at one edge: the HDMA (rank 0) first, the refreshes due by the junction, then the general DMA
 * realigned from there; the walk inserts `self` with the group's whole length (the other is taken from the scheduler here, so it is not seen again) */
static void group_apply(CoreBoard *b, QmEvent *self, QmEvent *other, QmSink *sink) {
  CoreDmaHalt *H = (CoreDmaHalt *)(qm_kind(&self->base) == QM_EVENT_HALT_HDMA ? self : other), *D = (CoreDmaHalt *)(H == (CoreDmaHalt *)self ? other : self);
  const uint64_t E = self->base.start;
  const DmaFamily f = dma_family(b);
  core_sched_cancel(b->sched, other);
  qm_place(&other->base, E, other->base.length);
  stale_clear(b);
  b->dma_group = 1;
  uint64_t t = hdma_member(b, H, sink, E, HDMA_GROUP);
  b->dma_group = 0;
  if (D->channels || f.empty_halts) {
    QmEvent *r;   /* the refreshes due by the junction come before the DMA (bsnes: the HDMA's last step<> runs the refresh before dmaEdge aligns the DMA) */
    while ((r = halts_peek(b, t + 1)) != NULL && qm_kind(&r->base) == QM_EVENT_HALT_REFRESH) {
      core_sched_cancel(b->sched, r); qm_place(&r->base, t, r->base.length); qm_event_apply(r, sink); t += qm_event_length(r);
    }
    qm_place(&D->h.h.ev.base, t, D->h.h.ev.base.length);
    t = dma_member(b, D, sink, t);
  } else { D->len = 0; D->applied = 1; }
  ((CoreDmaHalt *)self)->len = t - E; ((CoreDmaHalt *)self)->applied = 1; ((CoreDmaHalt *)other)->applied = 1;
  self->base.flags |= (uint16_t)(other->base.flags & (QM_F_LOCKS_START | QM_F_IN_CYCLE));
}
static uint64_t hdma_length(const QmEvent *ev) { return predict_length(ev); }
static const QmEventOps s_hdma_halt_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, hdma_apply, hdma_length };
static void hdma_schedule(CoreBoard *b, CoreDmaHalt *d, int line, uint64_t pt, HaltRole role) {
  core_halt_init(&d->h, QM_EVENT_HALT_HDMA, &b->scpu->part, pt, 0, role, 0);
  d->h.h.ev.base.ops = &s_hdma_halt_ops.base;
  core_halt_lock_from_model(&d->h, b->scpu->model); core_halt_in_cycle_from_model(&d->h, shape65_behavior(b->scpu->table));
  if (b->dma_stale) d->h.h.ev.base.flags |= QM_F_ACCEPTED;
  d->b = b; d->channels = (uint8_t)line; d->len = 0; d->applied = 0; d->cut = 0;
  if (!core_sched_schedule(b->sched, &d->h.h.ev)) core_fail("board: the scheduler is full");
  tap(b, QM_EVENT_HALT_HDMA, pt);
}
/* the line-0 init of the frame starting at ln (planned with the line): an init halt when HDMA is enabled now, else a reset to apply when consulted */
static void hdma_plan_init(CoreBoard *b, const CoreBeam *ln) {
  const HaltShape *h = hdma_row(b, HALT_ROLE_HDMA_INIT);
  if (!h || ln->v != h->on_line_first) return;
  const uint64_t pt = halt_shape_point_on_line(h, ln->line_start);
  if (is_pending(b, &b->hdma_init_ev.h.h.ev)) return;
  if (b->hdma_reset_at && b->hdma_reset_at < pt) hdma_sync_reset(b, b->hdma_reset_at);   /* the previous frame's reset has passed */
  if (halt_shape_hdma_init_on(h, ln->v, b->hdmaen != 0)) { b->hdma_reset_at = 0; hdma_schedule(b, &b->hdma_init_ev, 0, pt, HALT_ROLE_HDMA_INIT); }
  else b->hdma_reset_at = pt;
}
/* the next HDMA line halt after `after` (the line holding it, or the next), when a channel is active and the row allows the line */
static CoreDmaHalt *hdma_line_pending(CoreBoard *b) {
  for (unsigned i = 0; i < 2; i++) if (is_pending(b, &b->hdma_line_ev[i].h.h.ev)) return &b->hdma_line_ev[i];
  return NULL;
}
/* busy: the line object being applied (its length is read after its apply), never the one planned; NULL: not the latest */
static void hdma_plan_line(CoreBoard *b, uint64_t after, const CoreDmaHalt *busy) {
  const HaltShape *h = hdma_row(b, HALT_ROLE_HDMA_LINE);
  if (!h || hdma_line_pending(b)) return;
  CoreDmaHalt *d = busy == &b->hdma_line_ev[0] ? &b->hdma_line_ev[1] : busy == &b->hdma_line_ev[1] ? &b->hdma_line_ev[0]
                 : &b->hdma_line_ev[b->hdma_line_ev[0].b == b && b->hdma_line_ev[0].h.h.ev.due >= b->hdma_line_ev[1].h.h.ev.due ? 1 : 0];   /* not the latest (the one maybe applying) */
  CoreBeam ln; core_ppu_beam_at(b->ppu, after, &ln);
  uint64_t pt = halt_shape_point_on_line(h, ln.line_start);
  if (pt <= after) { core_ppu_beam_at(b->ppu, ln.line_start + ln.line_len, &ln); pt = halt_shape_point_on_line(h, ln.line_start); }
  const int overscan = core_ppu_vdisp(b->ppu) == halt_shape_vdisp(h, 1);
  if (halt_shape_hdma_line_on(h, ln.v, overscan, hdma_any_active(b))) hdma_schedule(b, d, 1, pt, HALT_ROLE_HDMA_LINE);
}
/* $420C at clock w: the init and line requests check the enable at their points */
/* the general DMA held behind an HDMA request that was withdrawn: served at the next call at or after w (approximation: MesenCE spends one call on the empty
 * HDMA request first) */
static void release_held(CoreBoard *b, uint64_t w) {
  if (!b->dma_held || hdma_request_pending(b)) return;
  b->dma_held = 0;
  dma_event_make(b, w, b->dma_ev.channels, (uint16_t)(QM_F_ACCEPTED | QM_F_LAND_KIND(QM_EVENT_HALT_HDMA)));
}
/* $420C at clock w: the init and line requests check the enable at their points. A line request already due (at or before w) is withdrawn here and replanned
 * from w (TODO(inventory): bsnes keeps it pending and serves it with the new enable when v != 0). D16: with the family's stale_accept, a request withdrawn by
 * v = 0 after it was made (due <= w) leaves its acceptance standing (bsnes timing.cpp:171-183: hdmaPending dropped with hdmaEnable() false, dmaActive stays). */
static void hdma_enable_write(CoreBoard *b, uint8_t v, uint64_t w) {
  hdma_sync_reset(b, w);
  b->hdmaen = v;
  const DmaFamily f = dma_family(b);
  int stale = 0;
  CoreDmaHalt *pend = hdma_line_pending(b);
  if (pend) { stale = !v && pend->h.h.ev.due <= w; core_sched_cancel(b->sched, &pend->h.h.ev); }
  hdma_plan_line(b, w, NULL);
  const HaltShape *h = hdma_row(b, HALT_ROLE_HDMA_INIT);
  if (h) {
    if (v && !is_pending(b, &b->hdma_init_ev.h.h.ev) && b->hdma_reset_at > w) { const uint64_t pt = b->hdma_reset_at; b->hdma_reset_at = 0; hdma_schedule(b, &b->hdma_init_ev, 0, pt, HALT_ROLE_HDMA_INIT); }
    else if (!v && is_pending(b, &b->hdma_init_ev.h.h.ev) && b->hdma_init_ev.h.h.ev.due > w) { b->hdma_reset_at = b->hdma_init_ev.h.h.ev.due; core_sched_cancel(b->sched, &b->hdma_init_ev.h.h.ev); }
    else if (!v && f.stale_accept && is_pending(b, &b->hdma_init_ev.h.h.ev)) {   /* bsnes timing.cpp:62-68: the reset ran at the request; hdmaSetup is not run (no channel), dmaActive stays */
      core_sched_cancel(b->sched, &b->hdma_init_ev.h.h.ev); b->hdma_done = 0; b->hdma_xfer = 0; b->hdma_reset_at = 0; stale = 1;
    }
  }
  release_held(b, w);
  if (stale && f.stale_accept) stale_set(b);
}

/* ---- the math unit (step 5): bsnes cpu/io.cpp:160-200 (start), timing.cpp:142-159 (aluEdge); steps from the unit rows ---- */
static const DevEntry *unit_row(const CoreBoard *b, unsigned u) { return dev_entry(scpu_unit_table_model(b->ppu ? b->ppu->ref : SHAPE_REF_BSNES), u); }
static void alu_edge(CoreBoard *b) {
  if (b->alu.op == 1) {
    if (b->alu.rddiv & 1) b->alu.rdmpy = (uint16_t)(b->alu.rdmpy + b->alu.shift);
    b->alu.rddiv >>= 1; b->alu.shift <<= 1;
  } else if (b->alu.op == 2) {
    b->alu.rddiv = (uint16_t)(b->alu.rddiv << 1); b->alu.shift >>= 1;
    if (b->alu.rdmpy >= b->alu.shift) { b->alu.rdmpy = (uint16_t)(b->alu.rdmpy - b->alu.shift); b->alu.rddiv |= 1; }
  }
}
/* refresh points in (from, to]: each adds the credit row's count of steps (bsnes: five aluEdge calls in a refresh) */
static unsigned refreshes_between(const CoreBoard *b, uint64_t from, uint64_t to) {
  if (!b->ppu || to <= from) return 0;
  unsigned n = 0; CoreBeam ln; core_ppu_beam_at(b->ppu, from, &ln);
  for (;;) {
    const uint64_t pt = halt_shape_point_on_line(b->ppu->lines, ln.line_start);
    if (pt != UINT64_MAX && pt > to) break;
    if (pt != UINT64_MAX && pt > from) n++;
    if (ln.line_start > to) break;
    core_ppu_beam_at(b->ppu, ln.line_start + ln.line_len, &ln);
  }
  return n;
}
/* run the operation to the access now (a write's step is at its start, a read sees the steps of the cycles before it) */
static void alu_sync(CoreBoard *b, int is_write, uint64_t clock) {
  if (!b->alu.op || !b->scpu) return;
  const unsigned divide = b->alu.op == 2, count = scpu_math_steps(dref(b), divide), first = scpu_math_first_step_cycle(dref(b), divide);
  const uint64_t cyc = core_scpu_cycle_now(b->scpu) - b->alu.start_cycle + (is_write ? 1u : 0u);
  uint64_t due = cyc > first ? cyc - first : 0;
  due += (uint64_t)refreshes_between(b, b->alu.start_clock, clock) * unit_row(b, SCPU_U_MATH_REFRESH_CREDIT)->count;
  if (due > count) due = count;
  while (b->alu.done < due) { alu_edge(b); b->alu.done++; }
  if (b->alu.done >= count) b->alu.op = 0;
}
static void alu_write(CoreBoard *b, uint16_t adr, uint8_t v, uint64_t w) {
  alu_sync(b, 1, w);
  switch (adr) {
    case 0x4202: b->alu.wrmpya = v; break;
    case 0x4203:
      b->alu.rdmpy = 0;
      if (b->alu.op) break;
      b->alu.wrmpyb = v; b->alu.rddiv = (uint16_t)(v << 8 | b->alu.wrmpya);
      b->alu.op = 1; b->alu.shift = v; b->alu.done = 0; b->alu.start_cycle = core_scpu_cycle_now(b->scpu); b->alu.start_clock = w;
      break;
    case 0x4204: b->alu.wrdiva = (uint16_t)((b->alu.wrdiva & 0xff00) | v); break;
    case 0x4205: b->alu.wrdiva = (uint16_t)((b->alu.wrdiva & 0x00ff) | v << 8); break;
    case 0x4206:
      b->alu.rdmpy = b->alu.wrdiva;
      if (b->alu.op) break;
      b->alu.wrdivb = v;
      b->alu.op = 2; b->alu.shift = (uint32_t)v << 16; b->alu.done = 0; b->alu.start_cycle = core_scpu_cycle_now(b->scpu); b->alu.start_clock = w;
      break;
  }
}
static uint8_t alu_read(CoreBoard *b, uint16_t adr, uint64_t t) {
  alu_sync(b, 0, t);
  switch (adr) { case 0x4214: return (uint8_t)b->alu.rddiv; case 0x4215: return (uint8_t)(b->alu.rddiv >> 8); case 0x4216: return (uint8_t)b->alu.rdmpy; default: return (uint8_t)(b->alu.rdmpy >> 8); }
}

/* ---- auto-joypad (step 5): the read of the run's EXECUTION model (ShapeModel.scpu->joy, ShapeAutoJoy): it starts at shape_autojoy_start of the
 * V-blank line and runs when $4200 bit 0 is set there; the edges: the first clears $4218-$421F, each later one shifts a bit in (the serial order,
 * bit 15 first); $4212 bit 0 from the start for `busy` clocks (busy_any: whatever the enable) ---- */
static const ShapeAutoJoy *joy_rule(const CoreBoard *b) { return &xp(b)->joy; }
static uint64_t joy_end(const CoreBoard *b) { return b->joy_start + joy_rule(b)->busy; }
/* one edge of a serial read (ShapeAutoJoy.serial): edge 0 raises the latch line and lowers it (the devices take the pads, the counters zero) and clears the registers, every later one
 * clocks each port once ($4218/$421A from port 1 and 2's data line 1; $421C/$421E from data line 2) */
static void joy_serial_edge(CoreBoard *b, unsigned e) {
  if (!e) {
    b->ports.strobe = 1; port_strobe(&b->ports, 0);
    for (unsigned p = 0; p < 4; p++) b->joy_reg[p] = 0;
    return;
  }
  for (unsigned p = 0; p < 2; p++) {
    const unsigned d = port_clock(&b->ports, p);
    b->joy_reg[p] = (uint16_t)(b->joy_reg[p] << 1 | (d & 1u));
    b->joy_reg[2 + p] = (uint16_t)(b->joy_reg[2 + p] << 1 | (d >> 1 & 1u));
  }
}
static void joy_decide(CoreBoard *b, uint64_t t) {   /* $4200 bit 0 as of the start, the first time it is consulted at or after it; the pads as of the sample point */
  const ShapeAutoJoy *j = joy_rule(b);
  if (b->joy_en == 2 && b->joy_start && t >= b->joy_start) { b->joy_en = b->nmitimen & 1; b->joy_taken = 0; }
  if (b->joy_en != 1) return;
  if (j->serial) {   /* joy_taken = the edges run so far, in time order with the accesses (a $4016/$4017 read decides first) */
    while (b->joy_taken < j->nedges && b->joy_start + j->edges[b->joy_taken] <= t) joy_serial_edge(b, b->joy_taken++);
    return;
  }
  if (!b->joy_taken && t >= b->joy_start + j->sample) {
    /* the read takes the pads when its latch falls (the execution model's sample point) and clocks 16 bits out of each. A pad change goes through
     * core_board_set_pads, which decides first: the devices' buttons here are as of the sample point */
    b->joy_taken = 1;
    port_auto_read(&b->ports, b->joy_read);   /* the devices' latch and 16 clocks: an empty port shifts in its data level */
  }
}
static void joy_plan(CoreBoard *b, const CoreBeam *ln) {
  if (ln->v != core_ppu_vdisp(b->ppu)) return;
  if (b->joy_start) {   /* the previous frame's read: its result stays in the registers */
    joy_decide(b, joy_end(b));
    if (b->joy_en == 1 && !joy_rule(b)->serial) for (unsigned p = 0; p < 4; p++) b->joy_reg[p] = b->joy_read[p];
  }
  b->joy_vbl = ln->line_start; b->joy_start = shape_autojoy_start(joy_rule(b), ln->line_start); b->joy_en = 2;
}
static uint16_t joy_value(CoreBoard *b, unsigned port, uint64_t t) {
  joy_decide(b, t);
  if (joy_rule(b)->serial) return b->joy_reg[port];   /* the registers as the edges left them */
  if (!b->joy_start || t < b->joy_start || b->joy_en != 1) return b->joy_reg[port];
  const ShapeAutoJoy *j = joy_rule(b);
  unsigned k = 0;
  for (unsigned i = 0; i < j->nedges; i++) if (b->joy_start + j->edges[i] <= t) k = i + 1;
  if (!k) return b->joy_reg[port];
  const unsigned bits = k - 1, nbits = j->nedges - 1u;   /* edge 0 clears */
  return bits >= nbits ? b->joy_read[port] : (uint16_t)(b->joy_read[port] >> (nbits - bits));
}
/* ---- the controller ports (joypad.c PortSet; the rows of dev_port.h; bsnes cpu/io.cpp $4016/$4017) ---- */
static void pad_latch(CoreBoard *b, uint8_t v, uint64_t t) {
  if (b->ppu) joy_decide(b, t);
  port_strobe(&b->ports, v & 1);
}
static uint8_t pad_read(CoreBoard *b, unsigned port, uint64_t t) {
  if (b->ppu) joy_decide(b, t);
  const unsigned d = port_clock(&b->ports, port);
  return port ? (uint8_t)((b->mdr & 0xe0) | 0x1c | d) : (uint8_t)((b->mdr & 0xfc) | d);
}
void core_board_set_pads(CoreBoard *b, const uint16_t word[2], uint64_t t) {
  if (b->ppu) joy_decide(b, t);
  port_set_buttons(&b->ports, 0, word[0]); port_set_buttons(&b->ports, 1, word[1]);
}
void core_board_set_ports(CoreBoard *b, unsigned none1, unsigned none2) { port_set_device(&b->ports, 0, none1 ? PORT_DEV_NONE : PORT_DEV_PAD); port_set_device(&b->ports, 1, none2 ? PORT_DEV_NONE : PORT_DEV_PAD); }
static int joy_busy(CoreBoard *b, uint64_t t) {
  joy_decide(b, t);
  return b->joy_start && (b->joy_en == 1 || joy_rule(b)->busy_any) && t >= b->joy_start && t < joy_end(b);
}

static uint8_t io_read(CoreBoard *b, uint16_t adr) {
  if (adr >= 0x2100 && adr < 0x2140) {
    if (!b->ppu) return b->mdr;
    const uint8_t v = core_ppu_read(b->ppu, (uint8_t)adr, read_clock(b, adr));
    return ppu_reg_drives_bus((uint8_t)adr) ? v : b->mdr;
  }
  if (adr >= 0x4300 && adr < 0x4380) {   /* the execution model's register rule (ShapeScpuPoints.dma_unused_open) */
    const unsigned f = adr & 15;
    if (xp(b)->dma_unused_open) { if (f >= 12 && f <= 14) return b->mdr; if (f == 15) return b->dma[(adr >> 4) & 7][11]; }
    return b->dma[(adr >> 4) & 7][f];
  }
  if (adr >= 0x2140 && adr < 0x2180) return b->apu && b->ppu ? core_apu_read_port(b->apu, adr & 3, read_clock(b, adr)) : b->mdr;
  switch (adr) {
    case 0x4210: return b->ppu ? read_rdnmi(b, read_clock(b, adr)) : b->mdr;
    case 0x4212: return b->ppu ? read_hvbjoy(b, read_clock(b, adr)) : b->mdr;
    case 0x4211: return b->ppu && b->sched ? read_timeup(b, read_clock(b, adr)) : b->mdr;
    case 0x420b: case 0x420c: return b->mdr;   /* write-only */
    case 0x4213: return xp(b)->rdio_wrio ? port_iobit_read(&b->ports) : b->mdr;   /* RDIO: the execution model's rule (ShapeScpuPoints.rdio_wrio) */
    case 0x4214: case 0x4215: case 0x4216: case 0x4217: return alu_read(b, adr, read_clock(b, adr));
    case 0x4218: case 0x4219: case 0x421a: case 0x421b: case 0x421c: case 0x421d: case 0x421e: case 0x421f: {
      if (!b->ppu) return 0;
      const uint16_t v = joy_value(b, (adr - 0x4218u) >> 1, read_clock(b, adr));
      return (uint8_t)(adr & 1 ? v >> 8 : v);
    }
    case 0x2180: { const uint8_t v = b->wram[b->wram_adr]; b->wram_adr = (b->wram_adr + 1) & 0x1ffffu; return v; }
    case 0x4016: case 0x4017: return pad_read(b, adr & 1, read_clock(b, adr));
    default: return b->mdr;   /* no device attached here (yet): open bus */
  }
}
static void io_write(CoreBoard *b, uint16_t adr, uint8_t v) {
  if (adr >= 0x2100 && adr < 0x2140) {
    if (!b->ppu) return;
    const uint64_t w = write_clock(b, adr);
    core_ppu_write(b->ppu, (uint8_t)adr, v, w);
    if (adr == 0x2133 && b->sched) replan(b, w, 1, 0);   /* overscan: the predicted V-blank line may move */
    return;
  }
  if (adr >= 0x4300 && adr < 0x4380) { if (b->sdd1) core_sdd1_dma_write(b->sdd1, adr, v); b->dma[(adr >> 4) & 7][(adr & 15) == 15 && xp(b)->dma_unused_open ? 11 : adr & 15] = v; return; }
  if (adr >= 0x2140 && adr < 0x2180) { if (b->apu && b->ppu) core_apu_write_port(b->apu, adr & 3, v, apu_write_sample(b, write_clock(b, adr))); return; }
  if (adr == 0x4200 || (adr >= 0x4207 && adr <= 0x420a)) {
    const uint8_t on = b->nmitimen; const uint16_t oh = b->htime, ov = b->vtime;
    switch (adr) {
      case 0x4200: if (b->ppu) joy_decide(b, write_clock(b, adr)); b->nmitimen = v; break;
      case 0x4207: b->htime = (uint16_t)((b->htime & 0x100) | v); break;
      case 0x4208: b->htime = (uint16_t)((b->htime & 0xff) | (v & 1) << 8); break;
      case 0x4209: b->vtime = (uint16_t)((b->vtime & 0x100) | v); break;
      default: b->vtime = (uint16_t)((b->vtime & 0xff) | (v & 1) << 8); break;
    }
    const uint64_t w = write_clock(b, adr);
    irq_write(b, adr, w, on, oh, ov);
    if (adr == 0x4200) irq_lock(b, w);
    return;
  }
  switch (adr) {
    case 0x4016: pad_latch(b, v, write_clock(b, adr)); break;   /* bit 0: both ports' latch line ($4017 writes are ignored) */
    case 0x4201:   /* bit 7 drives the PPU's latch line; 1 -> 0 latches the counters at the write under the execution model's rule (ShapeScpuPoints.wrio_latch) */
      if (b->ppu && xp(b)->wrio_latch && (b->wrio & 0x80) && !(v & 0x80)) core_ppu_latch(b->ppu, write_clock(b, adr));
      b->wrio = v; port_iobit_write(&b->ports, v); if (b->ppu) b->ppu->ctx->ppuLatch = (v & 0x80) != 0; break;
    case 0x2180: { const uint32_t w = b->wram_adr; b->wram_adr = (w + 1) & 0x1ffffu; wram_put(b, w, v, CORE_WK_CPU_PORT, 0); break; }
    case 0x2181: b->wram_adr = (b->wram_adr & 0x1ff00u) | v; break;
    case 0x2182: b->wram_adr = (b->wram_adr & 0x100ffu) | ((uint32_t)v << 8); break;
    case 0x2183: b->wram_adr = (b->wram_adr & 0x0ffffu) | ((uint32_t)(v & 1) << 16); break;
    case 0x4202: case 0x4203: case 0x4204: case 0x4205: case 0x4206: alu_write(b, adr, v, write_clock(b, adr)); break;
    case 0x420b: dma_start(b, v, write_clock(b, adr)); break;
    case 0x420c: if (b->sched && b->ppu) hdma_enable_write(b, v, write_clock(b, adr)); else b->hdmaen = v; break;
    case 0x420d: b->memsel = v & 1; if (b->scpu) b->scpu->fast = b->memsel; break;
    default: break;
  }
}

static uint8_t board_read(void *ctx, uint32_t a) {
  CoreBoard *b = ctx;
  a &= 0xffffffu;
  const int w = wram_offset(a);
  if (w >= 0) return b->mdr = b->wram[w];
  if (b->sa1 && core_sa1_space(a)) {   /* the SA-1's space: at the access's clock (a prediction only peeks) */
    uint8_t v = b->mdr;
    if (b->dry) { if (!core_sa1_cpu_peek(b->sa1, a, &v)) v = b->mdr; return b->mdr = v; }
    if (!core_sa1_timed(a)) return b->mdr = core_sa1_rom_read(b->sa1, a, b->mdr);
    return b->mdr = core_sa1_cpu_read(b->sa1, a, b->mdr, b->bus_at ? b->bus_at : sa1_read_clock(b, a));
  }
  if (b->gsu && core_gsu_space(a)) {   /* the Super FX board's Game Pak: at the access's clock where the GSU can matter (a prediction only peeks) */
    uint8_t v = b->mdr;
    if (b->dry) { if (!core_gsu_cpu_peek(b->gsu, a, &v)) v = b->mdr; return b->mdr = v; }
    return b->mdr = core_gsu_cpu_read(b->gsu, a, b->mdr, core_gsu_timed(b->gsu, a) ? (b->bus_at ? b->bus_at : sa1_read_clock(b, a)) : 0);
  }
  if (b->cx4 && core_cx4_space(a)) {   /* the Cx4 board's Game Pak: data RAM, IO and ROM at the access's clock where the processor can matter (a prediction only peeks); the rest is open bus */
    uint8_t v = b->mdr;
    if (b->dry) { if (!core_cx4_cpu_peek(b->cx4, a, &v)) v = b->mdr; return b->mdr = v; }
    return b->mdr = core_cx4_cpu_read(b->cx4, a, b->mdr, core_cx4_timed(b->cx4, a) ? (b->bus_at ? b->bus_at : sa1_read_clock(b, a)) : 0);
  }
  if (b->dsp1 && core_dsp1_space(b->dsp1, a)) {   /* the DSP-1 board's register window: the chip at the access's clock (a prediction reads nothing: the register read has side effects) */
    if (b->dry) return b->mdr;
    return b->mdr = core_dsp1_cpu_read(b->dsp1, a, b->bus_at ? b->bus_at : sa1_read_clock(b, a));
  }
  if (b->msu1 && core_msu1_space(a)) {   /* the MSU-1's registers: the chip at the access's clock (a prediction reads nothing: a register read has side effects) */
    if (b->dry) return b->mdr;
    return b->mdr = core_msu1_cpu_read(b->msu1, a, b->bus_at ? b->bus_at : sa1_read_clock(b, a));
  }
  if (b->sdd1) {   /* the S-DD1 board: its register window, and the stream of an enabled channel in banks $C0-$FF (a prediction makes no operation and consumes nothing) */
    uint8_t v;
    if (b->dry ? core_sdd1_cpu_peek(b->sdd1, a, &v) : core_sdd1_cpu_read(b->sdd1, a, &v)) return b->mdr = v;
  }
  if (is_io(a)) {
    const uint8_t v = io_read(b, (uint16_t)a);
    if (!(xp(b)->io_reads_keep_mdr && (a & 0x40fc00u) == 0x4000u)) b->mdr = v;   /* the execution model's open-bus rule */
    return v;
  }
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (!cart_drives(b->cart, bank, adr)) return b->mdr;
  return b->mdr = cart_read(b->cart, bank, adr);
}
static void board_write_k(CoreBoard *b, uint32_t a, uint8_t v, unsigned kind, uint32_t src) {
  a &= 0xffffffu;
  b->mdr = v;
  const int w = wram_offset(a);
  if (w >= 0) { wram_put(b, (uint32_t)w, v, kind, src); return; }
  if (b->sa1 && core_sa1_space(a)) { if (!b->dry) core_sa1_cpu_write(b->sa1, a, v, b->bus_at ? b->bus_at : write_clock(b, a)); return; }
  if (b->gsu && core_gsu_space(a)) { if (!b->dry) core_gsu_cpu_write(b->gsu, a, v, core_gsu_timed(b->gsu, a) ? (b->bus_at ? b->bus_at : write_clock(b, a)) : 0); return; }
  if (b->cx4 && core_cx4_space(a)) { if (!b->dry) core_cx4_cpu_write(b->cx4, a, v, core_cx4_timed(b->cx4, a) ? (b->bus_at ? b->bus_at : write_clock(b, a)) : 0); return; }
  if (b->dsp1 && core_dsp1_space(b->dsp1, a)) { if (!b->dry) core_dsp1_cpu_write(b->dsp1, a, v, b->bus_at ? b->bus_at : write_clock(b, a)); return; }
  if (b->msu1 && core_msu1_space(a)) { if (!b->dry) core_msu1_cpu_write(b->msu1, a, v, b->bus_at ? b->bus_at : write_clock(b, a)); return; }
  if (b->sdd1 && core_sdd1_space(a)) { if (!b->dry) { core_sdd1_cpu_write(b->sdd1, a, v); cart_sdd1_banks_written(b->cart); } return; }
  if (is_io(a)) { io_write(b, (uint16_t)a, v); return; }
  cart_write(b->cart, (uint8_t)(a >> 16), (uint16_t)a, v);
}
static void board_write(void *ctx, uint32_t a, uint8_t v) { board_write_k(ctx, a, v, CORE_WK_CPU, 0); }
/* No side effects: memory only; the I/O peeked is the APU port window ($2140-$217f, mirrored every 4) and the PPU registers ($2100-$213f), which the S-CPU may execute from (bsnes reads it as any
 * access): the instruction's decode reads the byte as of the fetch's sample clock, the clock the access itself is then made at. Other I/O is never peeked. */
static bool board_peek(void *ctx, uint32_t a, uint8_t *out) {
  CoreBoard *b = ctx;
  a &= 0xffffffu;
  const int w = wram_offset(a);
  if (w >= 0) { *out = b->wram[w]; return true; }
  if (b->sa1 && core_sa1_space(a)) return core_sa1_cpu_peek(b->sa1, a, out) != 0;
  if (b->gsu && core_gsu_space(a)) return core_gsu_cpu_peek(b->gsu, a, out) != 0;
  if (b->cx4 && core_cx4_space(a)) return core_cx4_cpu_peek(b->cx4, a, out) != 0;
  if (b->dsp1 && core_dsp1_space(b->dsp1, a)) return false;   /* a register read has side effects: never peeked */
  if (b->msu1 && core_msu1_space(a)) return false;   /* a register read has side effects: never peeked */
  if (b->sdd1) { uint8_t v; if (core_sdd1_cpu_peek(b->sdd1, a, &v)) { *out = v; return true; } }
  if (is_io(a)) {
    if ((a & 0xffffu) >= 0x2100u && (a & 0xffffu) < 0x2140u && (a >> 16 & 0x7fu) < 0x40u) {   /* a PPU register the S-CPU executes from: the value the read returns (open bus where the register has no read path, SLHV $2137 included), without its side effects: the read's latch is the access's, not the peek's */
      if (!b->ppu) return false;
      *out = ppu_reg_drives_bus((uint8_t)a) ? core_ppu_peek(b->ppu, (uint8_t)a, read_clock(b, a)) : b->mdr;
      return true;
    }
    if (!(b->apu && b->ppu && b->scpu && (a & 0xffffu) >= 0x2140u && (a & 0xffffu) < 0x2180u && (a >> 16 & 0x7fu) < 0x40u)) return false;
    *out = core_apu_read_port(b->apu, a & 3u, read_clock(b, a));
    return true;
  }
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  *out = cart_drives(b->cart, bank, adr) ? cart_read(b->cart, bank, adr) : b->mdr;
  return true;
}

int core_board_init(CoreBoard *b, int cart_type, const uint8_t *rom, uint32_t rom_size, uint32_t ram_size) {
  memset(b, 0, sizeof *b);
  if (cart_type != CART_LOROM && cart_type != CART_HIROM && cart_type != CART_EXHIROM && cart_type != CART_EXLOROM && cart_type != CART_SA1 && cart_type != CART_SUPERFX && cart_type != CART_CX4 && cart_type != CART_DSP1 && cart_type != CART_DSP1_HIROM && cart_type != CART_SDD1) { core_fail("board: not a plain cartridge map, the SA-1, the Super FX, the Cx4, the DSP-1 or the S-DD1"); return 0; }
  b->cart = cart_init(NULL);
  if (!b->cart) return 0;
  cart_load(b->cart, cart_type, (uint8_t *)rom, (int)rom_size, (int)ram_size);
  b->cart->cpuOpenBus = &b->mdr;
  port_set_init(&b->ports, &(PortRules){ 0, 0, 1, 1, 0 });   /* until a model gives its rows (core_board_attach_scpu): the board's first rule */
  b->wrio = 0xff;   /* WRIO after reset (bsnes cpu.cpp power: io.wrio = 0xff) */
  b->bus = (CoreBus){ b, board_read, board_write, board_peek };
  b->wbits = k_no_bits;
  if (!s_refresh_ops.apply) { s_refresh_ops = core_halt_ops; s_refresh_ops.apply = refresh_apply; }
  return 1;
}
static void attach_cycle_readers(CoreBoard *b);
/* SCPU-34: the OAM at power-on: every object's Y byte reads back y (bsnes objects[n].y = 0 reads $FF through $2138: ppu-fast/object.cpp:141); the low table word is x | y << 8 */
static void ppu_power_oam(Ppu *pp, uint8_t y) { if (!y) return; for (unsigned n = 0; n < 128; n++) pp->oam[n * 2] = (uint16_t)(pp->oam[n * 2] & 0xff) | (uint16_t)(y << 8); }
static int gsu_poll_catch_up(void *ctx, uint64_t limit, uint64_t *due) { CoreBoard *b = ctx; return b->gsu && core_gsu_catch_up_to_poll(b->gsu, limit, due); }
static int cx4_poll_catch_up(void *ctx, uint64_t limit, uint64_t *due) { CoreBoard *b = ctx; return b->cx4 && core_cx4_catch_up_to_poll(b->cx4, limit, due); }
static int sa1_poll_catch_up(void *ctx, uint64_t limit, uint64_t *due) { CoreBoard *b = ctx; return b->sa1 && core_sa1_catch_up_to_poll(b->sa1, limit, due); }
static uint64_t chip_line_start_at(void *ctx, uint64_t t) { CoreBoard *b = ctx; CoreBeam bm; if (!b->ppu) return 0; core_ppu_beam_at(b->ppu, t, &bm); return bm.line_start; }

void core_board_attach_scpu(CoreBoard *b, CoreScpu *c) {
  b->scpu = c;
  if (b->gsu && c) {   /* the Super FX's rows gsu_line_sync / gsu_line_at_poll (the execution model's view: 0 for an engine with no such rows) */
    const ShapeScpuPoints *x = xp(b);
    c->chip_line_ctx = b;
    if (x->gsu_line_sync) c->chip_line_at = chip_line_start_at;   /* the chip is synchronized at every scanline start (CPU::scanline) */
    if (x->gsu_line_at_poll) core_scpu_add_chip_poll(c, gsu_poll_catch_up, b, 0);   /* the line at an instruction's own poll decides its variant and sample */
  }
  if (b->cx4 && c) {   /* the Cx4's rows cx4_line_sync / cx4_line_at_poll: the same two decisions (the execution model's view: 0 for an engine with no such rows) */
    const ShapeScpuPoints *x = xp(b);
    c->chip_line_ctx = b;
    if (x->cx4_line_sync) c->chip_line_at = chip_line_start_at;
    if (x->cx4_line_at_poll) core_scpu_add_chip_poll(c, cx4_poll_catch_up, b, 0);
  }
  if (b->sa1 && c) {   /* the SA-1's row sa1_line_at_poll: the same decision, the SA-1 caught up to the poll edge from the S-CPU's published cycles first */
    const ShapeScpuPoints *x = xp(b);
    c->chip_line_ctx = b;
    if (x->sa1_line_at_poll) { c->chip_line_at = chip_line_start_at; core_scpu_add_chip_poll(c, sa1_poll_catch_up, b, 1); }   /* the poll sees the SA-1 up to the scanline start holding it (CPU::scanline synchronizes it too) and its line decides the instruction's variant and sample */
  }
  if (c) {   /* power-on register contents: the execution model's (ShapeScpuPoints.power_*) */
    const ShapeScpuPoints *x = xp(b);
    b->ports.rules = (PortRules){ x->pad_dpad_exclusive, x->port_empty_data, x->port_post_data, x->port_live_b, x->port_data2 };   /* the port device's rows */
    b->htime = x->power_htime; b->vtime = x->power_vtime;   /* $4207-$420A at power-on */
    memset(b->dma, x->power_dma, sizeof b->dma); b->alu.wrmpya = x->power_wrmpya; b->alu.wrdiva = x->power_wrdiva;
    if (b->ppu) { b->ppu->inidisp_oam_reset = x->inidisp_oam_reset; b->ppu->interlace_line = x->interlace_line; b->ppu->access_rule = x->ppu_access_rule; b->ppu->hdma_vram_block = x->ppu_hdma_vram_block; b->ppu->vram_read_gate = x->ppu_vram_read_gate; b->ppu->power_inidisp = x->ppu_power_inidisp; b->ppu->ppu->inidisp |= x->ppu_power_inidisp; b->ppu->field_power = x->ppu_field_power; b->ppu->field_at_sync = x->ppu_field_at_sync; b->ppu->obj_over_vblank = x->ppu_obj_over_vblank; b->ppu->obj_over_layer = x->ppu_obj_over_layer; b->ppu->ppu->evenFrame = x->ppu_field_power; b->ppu->keep_memories = x->reset_keeps_memories; b->ppu->cgram_15bit = x->ppu_cgram_15bit; ppu_power_oam(b->ppu->ppu, x->ppu_power_oam_y); }
    if (b->cart && b->cart->loromLowHalfOpen != !x->lorom_low_half) { b->cart->loromLowHalfOpen = !x->lorom_low_half; cart_rom_pages_rebuild(b->cart); }   /* SCPU-34: the board's ROM map */
    if (x->cart_ram_header && b->cart && (b->cart->type == CART_LOROM || b->cart->type == CART_HIROM || b->cart->type == CART_EXLOROM || b->cart->type == CART_EXHIROM)) {   /* the execution model's cartridge RAM size, before any save is loaded */
      const uint32_t n = cart_header_ram_size(b->cart);
      if (n != b->cart->ramSize) cart_ram_resize(b->cart, n);
    }
    if (x->sram_power && b->cart && b->cart->ram) memset(b->cart->ram, x->sram_power, b->cart->ramSize);   /* MEM-01: before any save is loaded */
  }
  if (c) { c->fast = b->memsel; b->ev = scpu_event_table_model(shape_ref_parse(c->model->name, SHAPE_REF_BSNES)); }
  attach_cycle_readers(b);
}
void core_board_attach_ppu(CoreBoard *b, CorePpu *p) {
  b->ppu = p;
  if (p) { p->ctx->ppuLatch = (b->wrio & 0x80) != 0; if (b->scpu) { p->inidisp_oam_reset = xp(b)->inidisp_oam_reset; p->interlace_line = xp(b)->interlace_line; p->access_rule = xp(b)->ppu_access_rule; p->hdma_vram_block = xp(b)->ppu_hdma_vram_block; p->vram_read_gate = xp(b)->ppu_vram_read_gate; p->power_inidisp = xp(b)->ppu_power_inidisp; p->ppu->inidisp |= p->power_inidisp; p->field_power = xp(b)->ppu_field_power; p->field_at_sync = xp(b)->ppu_field_at_sync; p->obj_over_vblank = xp(b)->ppu_obj_over_vblank; p->obj_over_layer = xp(b)->ppu_obj_over_layer; p->ppu->evenFrame = p->field_power; p->keep_memories = xp(b)->reset_keeps_memories; p->cgram_15bit = xp(b)->ppu_cgram_15bit; ppu_power_oam(p->ppu, xp(b)->ppu_power_oam_y); } }
}
static void board_saveload(void *ctx, struct SaveLoadInfo *sli);
void core_board_attach_sched(CoreBoard *b, struct CoreSched *s) {
  b->sched = s;
  if (s) { s->before = halts_before; s->before_ctx = b; }
  if (!s || !b->ppu || !b->scpu) { core_fail("board: attach the S-CPU and the PPU before the scheduler"); return; }
  b->scpu->entry_hook = entry_hook; b->scpu->entry_ctx = b;
  b->scpu->dry_hook = board_dry; b->scpu->dry_ctx = b;
  b->ppu->on_line = on_line; b->ppu->on_line_ctx = b;
  b->scpu->save_hook = board_saveload; b->scpu->save_ctx = b;
  b->planned_next = b->ppu->at.line_start;
  CoreBeam ln = b->ppu->at;
  for (int i = 0; i < 2; i++) { plan_line(b, &ln, 0, PLAN_ALL); b->planned_next = ln.line_start + ln.line_len; core_ppu_beam_at(b->ppu, b->planned_next, &ln); }
  core_sched_recompute(s);
}
void core_board_attach_apu(CoreBoard *b, struct CoreApu *a) { b->apu = a; }
/* the SA-1's line as the S-CPU consumes it (core_sched_service at its compare point): a level, ORed with the H/V IRQ */
static void sa1_irq(void *ctx, int level) {
  CoreBoard *b = ctx;
  b->chip_irq = (uint8_t)(level != 0);
  if (level) b->scpu->cpu->irqWanted = 1;
  else if (!((b->nmitimen & 0x30) && irq_up(b, core_log_clock(&b->scpu->log)))) b->scpu->cpu->irqWanted = 0;
}
static uint64_t sa1_line_after(void *ctx, uint64_t t) {   /* the first scanline start at or after t (the bsnes coprocessor synchronization at hcounter 0) */
  CoreBoard *b = ctx; CoreBeam bm;
  if (!b->ppu) return t;
  core_ppu_beam_at(b->ppu, t, &bm);
  return bm.line_start >= t ? bm.line_start : bm.line_start + bm.line_len;
}
void core_board_attach_sa1(CoreBoard *b, struct CoreSa1 *w) {
  b->sa1 = w;
  if (w) { w->on_irq = sa1_irq; w->on_irq_ctx = b; w->line_after = sa1_line_after; w->line_ctx = b; }
  attach_cycle_readers(b);
}
/* the GSU's line is the same level as the SA-1's (one chip per board): ORed with the H/V IRQ */
static int gsu_access_cut(void *ctx, uint32_t a24) { CoreBoard *b = ctx; return b->gsu && core_gsu_space(a24) && core_gsu_timed(b->gsu, a24); }
static int dsp1_access_cut(void *ctx, uint32_t a24) { CoreBoard *b = ctx; return b->dsp1 && core_dsp1_space(b->dsp1, a24); }
void core_board_attach_gsu(CoreBoard *b, struct CoreGsu *w) {
  b->gsu = w;
  if (w) { w->on_irq = sa1_irq; w->on_irq_ctx = b; }
  attach_cycle_readers(b);
}
static int cx4_access_cut(void *ctx, uint32_t a24) { CoreBoard *b = ctx; return b->cx4 && core_cx4_space(a24) && core_cx4_timed(b->cx4, a24); }
void core_board_attach_cx4(CoreBoard *b, struct CoreCx4 *w) {
  b->cx4 = w;
  if (w) { w->on_irq = sa1_irq; w->on_irq_ctx = b; }
  attach_cycle_readers(b);
}
/* the S-CPU's cycles another device's interaction rules read (spec 6.15): an SA-1's contention reads them (CoreScpu.cycles_read), and an access of
 * the SA-1's space needs the S-CPU's step (its clock, and option A's prefix): a merged block is cut before it (CoreScpu.access_cut). Set whichever
 * is attached last. */
static int sa1_access_cut(void *ctx, uint32_t a24) { (void)ctx; return core_sa1_space(a24) && core_sa1_timed(a24); }
void core_board_attach_dsp1(CoreBoard *b, struct CoreDsp1 *w) { b->dsp1 = w; attach_cycle_readers(b); }
void core_board_attach_sdd1(CoreBoard *b, struct CoreSdd1 *w) { b->sdd1 = w; }
void core_board_attach_msu1(CoreBoard *b, struct CoreMsu1 *w) { b->msu1 = w; attach_cycle_readers(b); }
/* a board with the MSU-1 (a register window on any board): the chip's access needs the S-CPU's step as the board's own chip's does */
static int any_access_cut(void *ctx, uint32_t a24) {
  CoreBoard *b = ctx;
  return (b->msu1 && core_msu1_space(a24)) || (b->sa1 && sa1_access_cut(ctx, a24)) || (b->gsu && gsu_access_cut(ctx, a24)) || (b->cx4 && cx4_access_cut(ctx, a24)) || (b->dsp1 && dsp1_access_cut(ctx, a24));
}
static void attach_cycle_readers(CoreBoard *b) {
  if (!b->scpu) return;
  b->scpu->cycles_read = b->sa1 != NULL;
  b->scpu->access_cut = b->msu1 ? any_access_cut : b->sa1 ? sa1_access_cut : b->gsu ? gsu_access_cut : b->cx4 ? cx4_access_cut : b->dsp1 ? dsp1_access_cut : NULL; b->scpu->access_cut_ctx = b;
}

/* ---- the board's save block (step 7; bus-wrapper.md save layout), after the S-CPU's own. Its pending events are its state: each is saved as
 * its own descriptor (pending, due, what) and rescheduled on a load with the constructor that made it (core_save.h: the owner re-derives them) ---- */
#define SL(x) sli->func(sli, &(x), sizeof(x))
static void sl_halt(CoreBoard *b, SaveLoadInfo *sli, CoreHaltEvent *h, QmKind kind, unsigned role, const QmEventOps *ops) {
  uint8_t pend = b->sched && is_pending(b, &h->h.ev); uint64_t due = h->h.ev.due; uint32_t what = h->h.what;
  uint16_t acc = (uint16_t)(h->h.ev.base.flags & (QM_F_ACCEPTED | QM_F_LAND_KIND(0xff)));   /* the owner's landing flag (D16, the held DMA's release) */
  SL(pend); SL(due); SL(what); SL(acc);
  if (!sli->loading) return;
  if (b->sched && is_pending(b, &h->h.ev)) core_sched_cancel(b->sched, &h->h.ev);
  if (!pend) return;
  core_halt_init(h, kind, &b->scpu->part, due, what, role, 0);
  if (ops) h->h.ev.base.ops = &ops->base;
  core_halt_lock_from_model(h, b->scpu->model); core_halt_in_cycle_from_model(h, shape65_behavior(b->scpu->table));
  h->h.ev.base.flags |= acc;
  if (!core_sched_schedule(b->sched, &h->h.ev)) core_fail("board: the scheduler is full");
}
static void sl_irq(CoreBoard *b, SaveLoadInfo *sli, CoreInterruptEvent *e, uint64_t *rise, uint8_t *busy) {
  uint8_t pend = *busy && b->sched && is_pending(b, &e->irq.ev); uint64_t due = e->irq.ev.due; uint8_t kind = qm_kind(&e->irq.ev.base);
  SL(pend); SL(due); SL(kind); SL(*rise);
  if (!sli->loading) return;
  if (b->sched && is_pending(b, &e->irq.ev)) core_sched_cancel(b->sched, &e->irq.ev);
  *busy = pend;
  if (!pend) return;
  core_irq_init(e, (QmKind)kind, QM_PART_SCPU, due, 0, 1, irq_take, b);
  if (!core_sched_schedule(b->sched, &e->irq.ev)) core_fail("board: the scheduler is full");
}
static void board_saveload(void *ctx, struct SaveLoadInfo *sli) {
  CoreBoard *b = ctx;
  sli->func(sli, b->wram, sizeof b->wram); SL(b->wram_adr);
  if (b->cart) cart_saveload(b->cart, sli);
  SL(b->mdr); SL(b->chip_irq); SL(b->memsel); SL(b->wrio); SL(b->nmitimen); SL(b->htime); SL(b->vtime);
  SL(b->rdnmi_cleared); SL(b->timeup_cleared); sli->func(sli, b->rise, sizeof b->rise); SL(b->nrise); SL(b->planned_next);
  SL(b->alu); sli->func(sli, b->joy_reg, sizeof b->joy_reg); SL(b->joy_start); SL(b->joy_vbl); SL(b->joy_en);
  sli->func(sli, b->joy_read, sizeof b->joy_read); SL(b->ports.strobe); SL(b->ports.counter); SL(b->ports.wrio); SL(b->ports.live); SL(b->ports.latched); SL(b->joy_taken);
  sli->func(sli, b->dma, sizeof b->dma); SL(b->hdmaen); SL(b->hdma_done); SL(b->hdma_xfer); SL(b->hdma_reset_at);
  for (unsigned i = 0; i < 2; i++) sl_irq(b, sli, &b->nmi[i].e, &b->nmi[i].rise, &b->nmi[i].busy);
  for (unsigned i = 0; i < 4; i++) sl_irq(b, sli, &b->irq[i].e, &b->irq[i].rise, &b->irq[i].busy);
  for (unsigned i = 0; i < 4; i++) { sl_halt(b, sli, &b->refresh[i].h, QM_EVENT_HALT_REFRESH, HALT_ROLE_REFRESH, &s_refresh_ops); if (sli->loading) b->refresh[i].b = b; }
  SL(b->dma_ev.channels); sl_halt(b, sli, &b->dma_ev.h, QM_EVENT_HALT_DMA, HALT_ROLE_DMA_START, &s_dma_halt_ops);
  if (sli->loading) b->dma_ev.b = b;
  sl_halt(b, sli, &b->hdma_init_ev.h, QM_EVENT_HALT_HDMA, HALT_ROLE_HDMA_INIT, &s_hdma_halt_ops);
  for (unsigned i = 0; i < 2; i++) { SL(b->hdma_line_ev[i].channels); sl_halt(b, sli, &b->hdma_line_ev[i].h, QM_EVENT_HALT_HDMA, HALT_ROLE_HDMA_LINE, &s_hdma_halt_ops); }
  SL(b->dma_counter); SL(b->dma_stale); SL(b->dma_held);   /* the DMA family's carried state (carried_counter, stale_accept, shared_delay) */
  { uint64_t hd = b->dma_ev.h.h.ev.due; SL(hd);
    if (sli->loading && b->dma_held) { core_halt_init(&b->dma_ev.h, QM_EVENT_HALT_DMA, &b->scpu->part, hd, b->dma_ev.channels, HALT_ROLE_DMA_START, 0); b->dma_ev.h.h.ev.base.ops = &s_dma_halt_ops.base; } }
  if (sli->loading) {
    b->hdma_init_ev.b = b; b->hdma_init_ev.channels = 0; b->hdma_line_ev[0].b = b; b->hdma_line_ev[1].b = b;
    b->dma_ev.applied = b->hdma_init_ev.applied = b->hdma_line_ev[0].applied = b->hdma_line_ev[1].applied = 0;   /* a pending halt has not run */
    if (b->ppu) b->ppu->ctx->ppuLatch = (b->wrio & 0x80) != 0;
    if (b->scpu) b->scpu->fast = b->memsel;
    if (b->wfn) b->wfn(b->wctx, CORE_WRAM_ALL, CORE_WK_LOAD, 0);   /* every watched byte may have changed */
  }
}
#undef SL
void core_board_free(CoreBoard *b) { if (b->cart) cart_free(b->cart); b->cart = NULL; free(b->snap); b->snap = NULL; }
#else
typedef int core_board_disabled;
#endif
