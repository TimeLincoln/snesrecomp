/* core_sa1.c: the SA-1 participant on its link (core_sa1.h). Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_sa1.h"
#include "core_segment.h"
#include "core_scpu.h"
#include "interp816.h"
#include "shape65.h"
#include "shape_model.h"
#include "snes/sa1_dev.h"
#include "snes/dev_sa1.h"
#include "snes/shapes/sa1_insn_shapes.h"
#include "snes/shapes/sa1_mesence.h"
#include "snes/shapes/sa1_timing.h"
#include "snes/shapes/device_shapes.h"

/* TO_CPU: the line's value is latched by the link; the board takes it */
static void apply_irq(void *ctx, const CoreLinkEntry *e) {
  CoreSa1 *w = ctx;
  if (w->on_irq) w->on_irq(w->on_irq_ctx, e->value != 0);
}
/* TO_CHIP: an S-CPU write takes effect at its own clock (the entry's time), when the SA-1 reaches it: the device sees it stamped with that clock. A write that
 * releases the SA-1 from reset or ready ends the hold there (release_at). */
static void apply_cpu_write(void *ctx, const CoreLinkEntry *e) {
  CoreSa1 *w = ctx;
  const int held = sa1_dev_held(w->sa1);
  if (core_log_clock(&w->log) < e->time) {
    w->writes_early++;
    if (w->poll_last && w->pre_time <= core_log_clock(&w->log)) { w->pre_state = sa1_dev_poll_state(w->sa1); w->pre_time = e->time; }   /* the state the SA-1's polls before this write's time see */
  }
  sa1_dev_set_clock(w->sa1, e->time);
  sa1_dev_cpu_write(w->sa1, (uint8_t)(e->aux >> 16), (uint16_t)e->aux, (uint8_t)e->value);
  if (held && !sa1_dev_held(w->sa1) && e->time > w->release_at) w->release_at = e->time;
}
static const CoreLinkDecl k_decl[] = {
  { CORE_LINK_TO_CPU, CORE_LINK_LINE, CORE_SA1_TO_CPU_IRQ, CORE_LINK_LEVEL | CORE_LINK_RAISES, "sa1_irq", apply_irq },
  { CORE_LINK_TO_CHIP, CORE_LINK_RESOURCE, CORE_SA1_TO_CHIP_WRITE, CORE_LINK_WAKES, "sa1_cpu_write", apply_cpu_write },
};
/* the S-CPU's writes due by `t` (each at its own clock) */
static void deliver(CoreSa1 *w, uint64_t t) {
  if (core_link_due(&w->link, CORE_LINK_TO_CHIP) <= t) core_link_consume(&w->link, CORE_LINK_TO_CHIP, t);
}

int core_sa1_space(uint32_t a24) {
  const uint8_t bank = (uint8_t)(a24 >> 16), cb = bank & 0x7f; const uint16_t adr = (uint16_t)a24;
  if (cb < 0x40) return (adr >= 0x2200 && adr < 0x2400) || (adr >= 0x3000 && adr < 0x3800) || adr >= 0x6000;
  if (bank >= 0x7e && bank < 0x80) return 0;   /* WRAM */
  return 1;                                      /* $40-$7D, $C0-$FF: BW-RAM, ROM (the leaf answers open bus where it maps nothing) */
}
int core_sa1_timed(uint32_t a24) {
  const uint8_t bank = (uint8_t)(a24 >> 16), cb = bank & 0x7f; const uint16_t adr = (uint16_t)a24;
  if (cb < 0x40) return adr < 0x8000 || (cb == 0 && adr >= 0xffea && adr < 0xfff0);
  return bank >= 0x40 && bank < 0x50;
}
uint8_t core_sa1_rom_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus) { return sa1_cpu_read(w->sa1, (uint8_t)(a24 >> 16), (uint16_t)a24, open_bus); }

/* ---- the S-CPU's cycles, from its log (what the SA-1's costs look at) ----
 * Instruction cycles as BUS cycles (an internal cycle stands on the address of the access before it: it sets none), refresh halts as REFRESH,
 * DMA/HDMA unit pieces as DMA slots. Two pieces of one cycle cut by an event that meet are one cycle again. */
static void sc_push(CoreSa1 *w, uint64_t start, uint32_t len, uint8_t kind, uint8_t sets, uint8_t entry, uint16_t pos, int merge) {
  if (merge && w->nsc) {
    BusCpuCycle *p = &w->sc[w->nsc - 1];
    if (w->sc_entry[w->nsc - 1] == BUS_ENTRY_CYCLE && entry == BUS_ENTRY_CYCLE && w->sc_pos[w->nsc - 1] == pos && p->start + p->len == start) { p->len += len; p->cut = 0; return; }
  }
  if (w->nsc == CORE_SA1_SCYC) { core_fail("SA-1: the wrapper's S-CPU cycle buffer overflowed"); return; }
  BusCpuCycle *c = &w->sc[w->nsc];
  c->start = start; c->len = len; c->addr = w->last_addr; c->kind = kind; c->sets = sets; c->step = 0; c->slot = 0; c->n = 0; c->off = 0; c->tail = 0; c->align = 0; c->refresh = 0; c->cut = 0;
  w->sc_entry[w->nsc] = entry; w->sc_mem[w->nsc] = (uint8_t)bus_sa1_cpu_memory(w->bus, w->last_addr); w->sc_pos[w->nsc] = pos;
  w->nsc++;
}
/* the scanline synchronizations (kind 3, no length, sets nothing) up to `t`: every line start at or before t, in order, before the entries that start at or after it */
static void push_line_syncs(CoreSa1 *w, uint64_t t, int inclusive) {
  if (!w->line_after || w->bus->conflict_model != BUS_CONFLICT_CPU_ADDRESS) return;
  if (!w->sync_init) {
    uint64_t from = core_log_clock(&w->log);
    for (unsigned j = 0; j < w->nsc; j++) if (w->sc[j].kind == 3 && w->sc[j].start + 1 > from) from = w->sc[j].start + 1;
    w->sync_line = w->line_after(w->line_ctx, from); w->sync_init = 1;
  }
  while ((inclusive ? w->sync_line <= t : w->sync_line < t) && w->nsc + 2 < CORE_SA1_SCYC) {
    BusCpuCycle *c = &w->sc[w->nsc];
    c->start = w->sync_line; c->len = 0; c->addr = w->last_addr; c->kind = 3; c->sets = 0; c->step = 0; c->slot = 0; c->n = 0; c->off = 0; c->tail = 0; c->align = 0; c->refresh = 0; c->cut = 0;
    w->sc_entry[w->nsc] = BUS_ENTRY_CYCLE; w->sc_mem[w->nsc] = (uint8_t)bus_sa1_cpu_memory(w->bus, w->last_addr); w->sc_pos[w->nsc] = 0;
    w->nsc++;
    w->sync_line = w->line_after(w->line_ctx, w->sync_line + 1);
  }
}
/* Feed the S-CPU's entries that start before `until` (the rest stay in the cursor). Returns 1 when it stopped on a full buffer. */
/* The S-CPU's next entry: those a loaded state carried (published before the save, not fed yet) first, then the cursor's. */
static int peek_entry(const CoreSa1 *w, QmEntry *e) {
  if (w->npend > w->pend_at) { *e = w->pend[w->pend_at]; return 1; }
  return core_cursor_peek(&w->cursor, e);
}
static void take_entry(CoreSa1 *w) {
  QmEntry e;
  if (w->npend > w->pend_at) { if (++w->pend_at == w->npend) { free(w->pend); w->pend = NULL; w->npend = w->pend_at = 0; } return; }
  core_cursor_next(&w->cursor, &e);
}
static int feed_until(CoreSa1 *w, uint64_t until) {
  QmEntry e;
  int full = 0;
  while (peek_entry(w, &e)) {
    if (e.start >= until) break;
    if (w->nsc + 3 >= CORE_SA1_SCYC) { full = 1; break; }
    take_entry(w);
    if (!e.length) {   /* a DMA's byte run (core_board.c MarRuns): the A-bus address each transfer puts on the S-CPU's address register, for the bsnes conflict model only */
      if (e.kind >= QM_UNIT_DMA_FIRST && e.kind <= QM_UNIT_DMA_LAST && (e.reserved & 0x8000) && w->bus->conflict_model == BUS_CONFLICT_CPU_ADDRESS) {
        push_line_syncs(w, e.pos ? e.unit_offset : e.start, 1);   /* a line that starts by the first byte's transfer is synchronized inside the step before it, with the address the S-CPU's register still has */
        BusCpuCycle *c = &w->sc[w->nsc];
        const unsigned stepcode = e.arg >> 24;
        c->start = e.start; c->len = (uint32_t)((uint64_t)e.pos * (e.reserved & 0xff)); c->addr = e.arg & 0xffffffu; c->kind = 4; c->sets = e.pos != 0; c->tail = (e.reserved & 0x4000) != 0;
        c->step = (int8_t)(stepcode == 1 ? 1 : stepcode == 2 ? -1 : 0); c->slot = (uint8_t)(e.reserved & 0xff); c->n = e.pos; c->align = (e.reserved & 0x2000) != 0; c->refresh = 0; c->cut = 0;
        c->off = e.pos || c->align ? (int32_t)((int64_t)e.unit_offset - (int64_t)e.start) : 0;
        w->sc_entry[w->nsc] = BUS_ENTRY_DMA; w->sc_mem[w->nsc] = (uint8_t)bus_sa1_cpu_memory(w->bus, c->addr); w->sc_pos[w->nsc] = 0;
        w->nsc++;
      }
      continue;
    }
    push_line_syncs(w, e.start, 1);   /* a line that starts at or before this entry's start is synchronized before it */
    if (e.kind == QM_UNIT_INSN || (e.kind == QM_UNIT_BLOCK && e.reserved != CORE_ACC_NONE)) {   /* an instruction's cycle, or a block's from its record (spec 6.15) */
      const int idle = e.reserved == CORE_ACC_IDLE;
      if (!idle) w->last_addr = e.arg & 0xffffffu;
      sc_push(w, e.start, (uint32_t)e.length, e.reserved == CORE_ACC_READ ? 0 : 1, (uint8_t)!idle, BUS_ENTRY_CYCLE, (uint16_t)e.pos, e.unit_offset != 0);
      if (e.reserved == CORE_ACC_READ && w->access_at && e.start + e.length == w->access_at && w->nsc && w->sc[w->nsc - 1].start == e.start) w->sc[w->nsc - 1].cut = 1;   /* the S-CPU's read in progress, cut at its access point: its synchronization is at the cut */
    } else if (e.kind == QM_EVENT_HALT_REFRESH) {
      /* a refresh inside the read in progress ends at the access point: the read's synchronizing step (step<speed-4,1>) holds the refresh, so the synchronization is after it (cpu/timing.cpp:45-52 then :80): the read's piece before it is cut there */
      if (w->access_at && e.start + e.length == w->access_at && w->nsc && w->sc[w->nsc - 1].kind == 0 && w->sc[w->nsc - 1].start + w->sc[w->nsc - 1].len == e.start) w->sc[w->nsc - 1].cut = 1;
      sc_push(w, e.start, (uint32_t)e.length, 1, 0, BUS_ENTRY_REFRESH, 0, 0); if (w->nsc && w->sc[w->nsc - 1].start == e.start) w->sc[w->nsc - 1].refresh = 1;
    }
    else if (e.kind >= QM_UNIT_DMA_FIRST && e.kind <= QM_UNIT_DMA_LAST) sc_push(w, e.start, (uint32_t)e.length, 2, 0, BUS_ENTRY_DMA, 0, 0);
  }
  w->fed = core_log_frontier(w->cpu_log);   /* the S-CPU's published time (the SA-1 may run to it) */
  if (full) { QmEntry nx; if (peek_entry(w, &nx) && nx.start < w->fed) w->fed = nx.start; }   /* a full buffer: only what was fed is known (the cycles after it are not in the list yet) */
  if (w->line_after && w->bus->conflict_model == BUS_CONFLICT_CPU_ADDRESS) {
    /* bsnes: the SA-1 catches up at the S-CPU's synchronized steps (a read's step<speed-4,1>, a write, a DMA byte) and at every scanline start, not over its internal cycles
     * and refresh (cpu/timing.cpp:18-83, 96-100), and a conflict test at SA-1 time T sees the address of the bus cycle that sets r.mar before the first synchronization after
     * T (bus_sa1_cpu_address_at). So it may run only to the last synchronization published: what follows (internal cycles, refresh) is not yet ended by the bus cycle whose
     * address those steps see. */
    push_line_syncs(w, w->fed, 1);
    uint64_t last = 0; int any = 0;
    for (unsigned j = w->nsc; j-- > 0 && !any;) {
      const BusCpuCycle *c = &w->sc[j];
      if (c->kind == 1 && !c->sets) continue;
      if (c->kind == 2 && j > 0 && w->sc[j - 1].kind == 4 && w->sc[j - 1].start == c->start) {   /* the piece of a DMA whose bytes are runs: its tail step, when it ends the DMA */
        if (w->sc[j - 1].tail) { last = c->start + c->len; any = 1; last = bus_cpu_refresh_end_after(w->sc, w->nsc, j, last); }
        continue;
      }
      if (c->kind == 4) { if (c->n || c->align) { last = c->start + (uint64_t)(int64_t)c->off + c->len; any = 1; } continue; }
      last = c->kind == 0 ? c->start + c->len - (c->cut ? 0u : w->bus->conflict_cpu_sync_read_lead) : c->kind == 1 ? c->start + c->len : c->kind == 3 ? bus_cpu_line_reach(w->bus, w->sc, w->nsc, j) : c->start + 8; any = 1;
      if (c->kind == 0 && c->cut) last = bus_cpu_refresh_end_after(w->sc, w->nsc, j, last);   /* the refresh of the read's synchronizing step runs before the synchronization */
    }
    if (!any) last = core_log_clock(&w->log) + 1;   /* nothing synchronized in the list: the SA-1 waits for the next publication */
    if (last - 1 < w->fed) w->fed = last ? last - 1 : 0;
  }
  return full;
}
void core_sa1_feed(CoreSa1 *w) { (void)feed_until(w, UINT64_MAX); }
/* Drop the cycles no cost can look at any more: those that end well before the SA-1's clock (the address they set is kept in sc_mar). */
static void sc_trim(CoreSa1 *w) {
  uint64_t keep = core_log_clock(&w->log);
  keep = keep > 64 ? keep - 64 : 0;
  unsigned k = 0;
  while (k < w->nsc && w->sc[k].start + w->sc[k].len < keep) k++;
  while (k > 0 && k < w->nsc && w->sc[k - 1].kind == 4 && w->sc[k - 1].start == w->sc[k].start) k--;   /* a DMA piece keeps the byte runs published with it */
  for (unsigned i = 0; i < k; i++) if (w->sc[i].sets) w->sc_mar = bus_cpu_cycle_end_addr(&w->sc[i]);
  if (!k) return;
  memmove(w->sc, w->sc + k, (w->nsc - k) * sizeof w->sc[0]);
  memmove(w->sc_entry, w->sc_entry + k, (w->nsc - k) * sizeof w->sc_entry[0]);
  memmove(w->sc_mem, w->sc_mem + k, (w->nsc - k) * sizeof w->sc_mem[0]);
  memmove(w->sc_pos, w->sc_pos + k, (w->nsc - k) * sizeof w->sc_pos[0]);
  w->nsc -= k;
}

/* ---- BUS_CONFLICT_WINDOWS: the S-CPU's holds (bus_sa1_entry_holds) ---- */
static int held(const CoreSa1 *w, unsigned mem, uint64_t t0, uint64_t t1) {
  for (unsigned j = 0; j < w->nsc; j++) {
    const BusCpuCycle *c = &w->sc[j];
    if (c->start >= t1) break;
    if (c->start + c->len <= t0 || w->sc_mem[j] != mem) continue;
    if (bus_sa1_entry_holds(w->bus, w->sc_entry[j], mem, c->start, c->start + c->len, t0, t1)) return 1;
  }
  return 0;
}
/* the first SA-1 clock start at or after `at` from which `run` SA-1 clocks in a row leave `mem` free */
static uint64_t free_run(const CoreSa1 *w, unsigned mem, uint64_t at, unsigned run, uint64_t limit) {
  const uint64_t step = w->mpc;
  for (;;) {
    unsigned i = 0;
    while (i < run && !held(w, mem, at + i * step, at + (i + 1) * step)) i++;
    if (i == run || at > limit) return at;
    at += (i + 1) * step;   /* a run cannot start at or before the held clock */
  }
}

/* ---- bus contention: the one call site of the conflict charge (cycle_clocks; the DMA's and the jump's conflict tests are dma_conflict and cpu_on_rom).
 * The conflict models are execution-model behavior to come (user decision 2026-12-09); today they are the bus row's table-driven code. ---- */
static uint32_t mar_before(const CoreSa1 *w, unsigned j) {
  while (j > 0) { j--; if (w->sc[j].sets) return bus_cpu_cycle_end_addr(&w->sc[j]); }
  return w->sc_mar;
}
/* the S-CPU's cycles from the first that can still matter at `at` (bus_sa1_cpu_address_at walks them in order) */
static unsigned sc_from(const CoreSa1 *w, uint64_t at) {
  unsigned j = 0;
  while (j < w->nsc && bus_cpu_refresh_end_after(w->sc, w->nsc, j, w->sc[j].start + w->sc[j].len) + 16 < at) j++;   /* a write's synchronization waits out the refresh after it */
  while (j > 0 && j < w->nsc && w->sc[j - 1].kind == 4 && w->sc[j - 1].start == w->sc[j].start) j--;   /* a DMA piece keeps the byte runs published with it */
  return j;
}
static unsigned cpu_address_clocks(const CoreSa1 *w, unsigned mem, int fetch, uint64_t at) {
  const unsigned j = sc_from(w, at);
  return bus_sa1_access_clocks(w->bus, mem, fetch, at, w->sc + j, w->nsc - j, mar_before(w, j));
}
/* SAMPLED: the S-CPU's class and the clocks of its cycle, from its last access that started by `at` (once per SA-1 instruction) */
static void sampled_cpu(const CoreSa1 *w, uint64_t at, unsigned *cls, unsigned *clocks) {
  uint32_t addr = w->sc_mar; unsigned len = 0;
  for (unsigned j = 0; j < w->nsc && w->sc[j].start <= at; j++) if (w->sc[j].sets) { addr = bus_cpu_cycle_end_addr(&w->sc[j]); len = w->sc[j].len; }
  *cls = bus_sa1_cpu_memory(w->bus, addr); *clocks = len;
}
static unsigned cycle_clocks(CoreSa1 *w, unsigned i, uint64_t at, unsigned scls, unsigned sclk, uint64_t limit) {
  const Sa1BusTiming *b = w->bus;
  const int idle = w->pred[i].type == CORE_ACC_IDLE;
  const unsigned mem = w->pred[i].vector ? BUS_MEM_OTHER : bus_sa1_memory(b, w->pred[i].addr);   /* a vector comes from the SA-1's registers */
  switch (b->conflict_model) {
    case BUS_CONFLICT_CPU_ADDRESS:
      if (idle) return bus_sa1_clocks(b, BUS_MEM_OTHER, 1, 0, 0);
      return cpu_address_clocks(w, mem, w->pred[i].fetch, at);
    case BUS_CONFLICT_SAMPLED: {
      if (idle) return b->sampled_internal;
      const unsigned c = bus_sa1_sampled_clocks(b, w->tm.prev_class, scls, sclk);
      w->tm.prev_class = (uint8_t)mem;   /* the class is set after the cycle is charged (sampled_lag 1) */
      return c;
    }
    default: {   /* BUS_CONFLICT_WINDOWS */
      const uint64_t step = w->mpc;
      if (idle || mem == BUS_MEM_OTHER) return bus_sa1_clocks(b, BUS_MEM_OTHER, 1, 0, 0);
      const unsigned run = mem == BUS_MEM_BWRAM ? b->bwram_clocks_in_a_row : mem == BUS_MEM_ROM && b->rom_word_clocks_in_a_row ? b->rom_word_clocks_in_a_row : 1u;
      const unsigned base = bus_sa1_clocks(b, mem, 1, w->pred[i].fetch, 0);
      const uint64_t from = free_run(w, mem, at, run ? run : 1u, limit);
      return (unsigned)((from - at) / step) + base;
    }
  }
}
/* Is the S-CPU on ROM at SA-1 time `T`, as the timing model's conflict model sees it (a jump's conflict test): SAMPLED: the class sampled at the instruction's
 * start; otherwise the S-CPU's last address at T (bus_sa1_cpu_address_at). */
static int cpu_on_rom(const CoreSa1 *w, uint64_t T, unsigned scls) {
  if (w->bus->conflict_model == BUS_CONFLICT_SAMPLED) return scls == BUS_MEM_ROM;
  const unsigned j = sc_from(w, T);
  return bus_sa1_cpu_memory(w->bus, bus_sa1_cpu_address_at(w->bus, w->sc + j, w->nsc - j, T, mar_before(w, j))) == BUS_MEM_ROM;
}
/* The jump costs past the cycle list (execution-model behavior: sa1_dev_jump_extra, by the behavior model), their conflict test by the timing model's. */
static unsigned jump_clocks(const CoreSa1 *w, uint8_t op, int entry, int taken, uint32_t pc, uint64_t at, unsigned scls) {
  unsigned conflict = 0;
  const unsigned base = sa1_dev_jump_extra(w->sa1, op, entry, taken, pc, &conflict);
  return base + (conflict && cpu_on_rom(w, at + (uint64_t)base * w->mpc, scls) ? conflict : 0u);
}
static unsigned jump_clocks_max(const CoreSa1 *w, uint8_t op, int entry) {   /* a bound before the target is known: an odd ROM target, taken */
  unsigned conflict = 0;
  const unsigned base = sa1_dev_jump_extra(w->sa1, op, entry, 1, 0x008001u, &conflict);
  return base + conflict;
}

/* ---- the normal DMA: SEQUENTIAL (user decision 2026-12-09, Q3/Q4): a transfer stalls the CPU, as bsnes dmaNormal does; its bytes are units in the SA-1's log,
 * each costing the timing model's sa1_dma_shapes row (slot_by_kind, its conflict tests, the first byte's lead_by_kind). fpga's parallel transfer is a later
 * execution-model design: under fpga this is BORROWED from the sequential model. ---- */
typedef struct { const CoreSa1 *w; uint64_t start; unsigned scls; } DmaCtx;
static int dma_conflict(void *ctx, unsigned clocks_so_far, unsigned class_mask) {
  const DmaCtx *c = ctx;
  const CoreSa1 *w = c->w;
  const uint64_t T = c->start + (uint64_t)clocks_so_far * w->mpc;
  switch (w->bus->conflict_model) {
    case BUS_CONFLICT_SAMPLED: return (class_mask >> c->scls) & 1u;
    case BUS_CONFLICT_CPU_ADDRESS: {
      const unsigned j = sc_from(w, T);
      const unsigned cls = bus_sa1_cpu_memory(w->bus, bus_sa1_cpu_address_at(w->bus, w->sc + j, w->nsc - j, T, mar_before(w, j)));
      return cls != BUS_MEM_OTHER && ((class_mask >> cls) & 1u);
    }
    default:
      for (unsigned m = BUS_MEM_ROM; m <= BUS_MEM_IRAM; m++) if (((class_mask >> m) & 1u) && held(w, m, T, T + w->mpc)) return 1;
      return 0;
  }
}
static unsigned dma_byte_clocks(const CoreSa1 *w, uint64_t start) {
  const unsigned kind = sa1_dev_dma_kind(w->sa1) & 7u;
  bool first = false;
  (void)sa1_dev_dma_clock(w->sa1, &first);
  DmaCtx c = { w, start, 0 };
  if (w->bus->conflict_model == BUS_CONFLICT_SAMPLED) { unsigned clk; sampled_cpu(w, start, &c.scls, &clk); }
  return dma_shape_sa1_slot_clocks(w->dma, kind, dma_conflict, &c) + (first && kind < 5 ? w->dma->lead_by_kind[kind] : 0u);
}

/* ---- the recording bus interp816 runs on (the leaf's CPU, rebound at init) ---- */
static uint64_t access_end(const CoreSa1 *w, unsigned k) {
  uint64_t t = w->step_start;
  for (unsigned i = 0; i <= k && i < w->npred; i++) t += w->plen[i];
  return t;
}
static uint64_t access_start(const CoreSa1 *w, unsigned k) { return k ? access_end(w, k - 1) : w->step_start; }
static int samples_i_before(uint8_t op);
/* sa1_irq_poll_at_last_cycle: bsnes lastCycle() polls before the instruction's last cycle, so a write of the S-CPU landing after that cycle's start is not seen (the write may be
 * applied ahead of the SA-1's clock: the state before it is kept) */
static void early_poll(CoreSa1 *w, unsigned k) {
  if (!w->poll_last || w->in_entry || w->npred == 0 || k + 1 != w->npred) return;
  deliver(w, access_start(w, k));   /* the S-CPU's writes up to the last cycle's start are in the registers it polls (a write at that clock is seen: the S-CPU's write step synchronizes the SA-1 first, bsnes sa1/sa1.cpp SA1::step) */
  const unsigned ii = samples_i_before(w->cur_op) ? w->cur_ibefore : w->cpu->i;
  w->early_poll = w->pre_time > access_start(w, k) ? sa1_dev_poll_from(w->pre_state, ii) : sa1_dev_poll(w->sa1, ii);
}
/* the shared recording bus (core_dev_cpu.h) with this device's access hook: the poll before the instruction's last cycle, the S-CPU's writes by the
 * access's clock, the device clock stamped with the cycle's end */
static void sa1_hook(void *owner, unsigned k, uint8_t type) {
  CoreSa1 *w = owner;
  early_poll(w, k);
  if (type == CORE_ACC_IDLE) return;
  deliver(w, access_end(w, k));          /* the S-CPU's writes by the access's clock are seen */
  sa1_dev_set_clock(w->sa1, access_end(w, k));   /* a register write is stamped with its cycle's end (the clock a DMA starts at, a line change is announced at) */
}
static uint8_t io_read(void *ctx, uint32_t a) { return sa1_dev_read(ctx, a); }
static void io_write(void *ctx, uint32_t a, uint8_t v) { sa1_dev_write(ctx, a, v); }
static uint8_t rec_read(void *mem, uint32_t a) {
  CoreSa1 *w = mem;
  a &= 0xffffffu;
  if (!w->stepping) return sa1_dev_read(w->sa1, a);
  if (w->in_entry && w->rec.n >= w->npred) { w->unrecorded++; return sa1_dev_read(w->sa1, a); }   /* a read the behavior makes no cycle of (bsnes: the entry's vector) */
  if (w->in_entry && w->rec.n == 0) { core_dev_rec_add(&w->rec, CORE_ACC_READ, a); return 0; }   /* the entry's read of PC: no value taken, no effect (interp816 drops it) */
  return core_dev_rec_read(&w->rec, a);
}
static void rec_write(void *mem, uint32_t a, uint8_t v) {
  CoreSa1 *w = mem;
  if (!w->stepping) { sa1_dev_write(w->sa1, a & 0xffffffu, v); return; }
  core_dev_rec_write(&w->rec, a, v);
}
static void rec_idle(void *mem) { CoreSa1 *w = mem; if (w->stepping) core_dev_rec_idle(&w->rec); }
static bool rec_peek(void *ctx, uint32_t a, uint8_t *out) { const CoreSa1 *w = ctx; return sa1_dev_peek(w->sa1, a, out); }

/* ---- the unit: the shared one (core_dev_cpu.h); the step rows: the instruction start takes every event; a later cycle start the catch-up announcement where the row sa1_catchup_edge cuts at cycle edges (the table sa1_insn_shapes.h keeps its empty-mask rows: the cut is the wrapper's, an instruction cut by a catch-up) ---- */
static QmUnitOps s_unit_ops;
static void unit_ops_init(void) { if (!s_unit_ops.piece) core_dev_unit_ops_init(&s_unit_ops); }
/* publish the cycles from..to-1 of the cycle list as one unit (from > 0: the rest of a cut instruction; to < npred: a prefix). The rows: the instruction start takes every event kind, a later cycle start
 * the catch-up announcement where sa1_catchup_edge cuts at cycle edges (the SA-1's own scheduler has no announcement source: an empty mask in effect), else none. */
static void publish_range(CoreSa1 *w, QmKind kind, QmShapeClass cls, uint32_t key, unsigned extras, unsigned from, unsigned to) {
  const uint64_t later = w->cut_ok ? QM_EVENT_BIT(QM_EVENT_ANNOUNCE) : 0u;
  const CoreDevStepRows rows = { from ? later : QM_ANY_EVENT, later, from ? 0u : QM_EDGE_MEMBER_END, 0u };
  CoreSa1Unit *u = &w->unit;
  core_dev_unit_build_steps(u, &s_unit_ops, kind, QM_PART_SA1, core_log_clock(&w->log), &w->part, cls, key, extras, w->pred + from, w->plen + from, to - from, &rows);
  u->first = from;
  core_publish_unit(&w->sched, &w->sched.member[0], &u->insn.unit);
}
static void publish(CoreSa1 *w, QmKind kind, QmShapeClass cls, uint32_t key, unsigned extras) { publish_range(w, kind, cls, key, extras, 0, w->npred); }
static void publish_idle(CoreSa1 *w, uint64_t clocks) {
  const uint64_t from = core_log_clock(&w->log);
  const QmEntry e = { from, clocks, 0, 0, 0, QM_EVENT_WAIT, QM_PART_SA1, 0 };   /* held, WAI or STP: one wait entry */
  core_log_append(&w->log, &e);
  core_part_sync(&w->part, &w->log);
  w->idle_clocks += clocks;
}

/* ---- the prediction: the cycle list with addresses, before the instruction runs ---- */
static uint32_t push_addr(const Interp816 *c, unsigned k) {   /* the k-th push of an entry or BRK/COP from S now (interp816_pushByte) */
  uint16_t sp = c->sp;
  for (unsigned i = 0; i < k; i++) { sp--; if (c->e) sp = (uint16_t)((sp & 0xff) | 0x100); }
  return sp;
}
static int set_pred(CoreSa1 *w, const S65Shape *sh, uint32_t pc24, const AotAccess *data, const AotAccess *stack, int vector_data) {
  AotBusCycle bc[AOT_SHAPE_MAX_CYCLES];
  if (!sh || sh->sh.n > CORE_SA1_MAX_CYCLES) return 0;
  /* a dummy write (mesence E-mode 8-bit read-modify-write, S65_DUMMY_IDX) writes the old value to the address of the write after it */
  AotShape cp = sh->sh;
  for (unsigned i = 0; i < cp.n; i++) if (cp.c[i].kind == AOT_CY_DATA_WRITE && cp.c[i].idx == S65_DUMMY_IDX)
    for (unsigned j = i + 1; j < cp.n; j++) if (cp.c[j].kind == AOT_CY_DATA_WRITE && cp.c[j].idx != S65_DUMMY_IDX) { cp.c[i] = cp.c[j]; break; }
  const unsigned n = aot_shape_expand(&cp, pc24, data, stack, bc);
  for (unsigned i = 0; i < n; i++) {
    const uint8_t k = bc[i].kind;
    w->pred[i].type = k == AOT_CY_INTERNAL ? CORE_ACC_IDLE : bc[i].read ? CORE_ACC_READ : CORE_ACC_WRITE;
    w->pred[i].addr = bc[i].addr & 0xffffffu;
    w->pred[i].fetch = k == AOT_CY_FETCH_OP || k == AOT_CY_FETCH_OPERAND;
    w->pred[i].vector = vector_data && k == AOT_CY_DATA_READ;
  }
  w->npred = n;
  return 1;
}
/* 1: predicted (key/extras set); 0: the decode declined (counted, core_fail) */
static int predict(CoreSa1 *w, int entry, uint32_t *key, unsigned *extras) {
  const Interp816 *c = w->cpu;
  const unsigned mode = aot_shape_mode(c->e, c->mf, c->xf);
  const uint32_t pc24 = ((uint32_t)c->k << 16) | c->pc;
  AotAccess data[INTERP816_DECODE_DATA], stack[8];
  memset(data, 0, sizeof data); memset(stack, 0, sizeof stack);
  *extras = 0;
  if (entry) {   /* interp816 takes the SA-1's interrupt through its NMI path (the leaf's vector kind answers the vector) */
    *key = S65_KEY(0, mode, S65_CLS_NMI, 0);
    for (unsigned k = 0; k < 8; k++) stack[k].lo = stack[k].hi = push_addr(c, k);
    const uint32_t v = c->e ? 0xfffau : 0xffeau;
    data[0].lo = v; data[0].hi = v + 1;
    return set_pred(w, sa1_insn_lookup(w->behavior, *key, 0), pc24, data, stack, 1);
  }
  uint8_t op; Interp816Decode d;
  if (!interp816_decodeStart(c, rec_peek, w, &op, &d)) {
    if (!rec_peek(w, pc24, &op) || sa1_insn_extras_mask(op, mode) != 0) { w->declined++; core_fail("SA-1: instruction cycles not known at its start"); return 0; }
    *key = S65_KEY(op, mode, S65_CLS_INSN, 0);
    const S65Shape *sh = sa1_insn_lookup(w->behavior, *key, 0);
    if (op == 0x00 || op == 0x02) {   /* BRK, COP: the pushes from S, the vector word (native $FFE6/$FFE4, emulation $FFFE/$FFF4) */
      for (unsigned k = 0; k < 8; k++) stack[k].lo = stack[k].hi = push_addr(c, k);
      const uint32_t v = c->e ? (op ? 0xfff4u : 0xfffeu) : (op ? 0xffe4u : 0xffe6u);
      data[0].lo = v; data[0].hi = v + 1;
    } else if (op != 0xcb && op != 0xdb) { w->declined++; core_fail("SA-1: instruction cycles not known at its start"); return 0; }
    return set_pred(w, sh, pc24, data, stack, 0);
  }
  *key = S65_KEY(op, mode, S65_CLS_INSN, 0); *extras = d.extras;
  const S65Shape *sh = sa1_insn_lookup(w->behavior, *key, d.extras);
  if (!sh || sh->sh.n_stack != d.n_stack || sh->sh.n_data > INTERP816_DECODE_DATA) { w->declined++; core_fail("SA-1: the decode does not fit the shape table entry"); return 0; }
  for (unsigned k = 0; k < INTERP816_DECODE_DATA; k++) { data[k].lo = d.data[k].lo; data[k].hi = d.data[k].hi; }
  for (unsigned k = 0; k < 8; k++) { stack[k].lo = d.stack[k].lo; stack[k].hi = d.stack[k].hi; }
  return set_pred(w, sh, pc24, data, stack, 0);
}

/* ---- one step (core_sa1.h): 1 made (an instruction, an entry or idle time), 0 nothing fits before `limit` ---- */
static int samples_i_before(uint8_t op) { return op == 0x78 || op == 0x58 || op == 0x28 || op == 0xc2 || op == 0xe2; }
static int is_branch(uint8_t op) { return op == 0x10 || op == 0x30 || op == 0x50 || op == 0x70 || op == 0x80 || op == 0x90 || op == 0xb0 || op == 0xd0 || op == 0xf0 || op == 0x82; }
static void idle_for(CoreSa1 *w, uint64_t clocks) {
  if (!clocks) return;
  sa1_dev_timer_advance(w->sa1, (uint32_t)clocks);
  publish_idle(w, clocks);
}
/* the lengths of the cycles from `from` on, in order, while each ends by `limit`: the number of cycles (from the start of the instruction) that do; `*end` = where the last of them ends */
static unsigned cost_cycles(CoreSa1 *w, unsigned from, uint64_t at, unsigned scls, unsigned sclk, uint64_t limit, uint64_t *end) {
  unsigned i = from;
  for (; i < w->npred; i++) {
    const CoreSa1Timing before = w->tm;
    const uint32_t len = cycle_clocks(w, i, at, scls, sclk, limit) * (uint32_t)w->mpc;
    if (at + len > limit) { w->tm = before; break; }
    w->plen[i] = len;
    at += len;
  }
  *end = at;
  return i;
}
static void run_opcode(void *c) { interp816_runOpcode(c); }
static int run_cycles(CoreSa1 *w, uint64_t limit, unsigned k, uint64_t at, unsigned from, const CoreSa1Timing *saved);
static int step(CoreSa1 *w, uint64_t limit) {
  Sa1 *sa1 = w->sa1;
  Interp816 *c = w->cpu;
  const uint64_t now = core_log_clock(&w->log), cyc = w->mpc;
  if (now + cyc > limit) return 0;
  deliver(w, now);
  if (w->cut_k) {   /* an instruction a catch-up cut: its rest first */
    const CoreSa1Timing saved = w->tm;
    uint64_t at;
    const unsigned k = cost_cycles(w, w->cut_k, now, w->cut_scls, w->cut_sclk, limit, &at);
    return run_cycles(w, limit, k, at, w->cut_k, &saved);
  }
  if (now < w->release_at) {   /* released by a write at release_at: held up to it (the first cycle starts at the write's clock, or the first SA-1 clock after it) */
    uint64_t k = (w->release_at - now + cyc - 1) / cyc;
    if (now + k * cyc > limit) k = (limit - now) / cyc;
    idle_for(w, k * cyc);
    return 1;
  }
  if (sa1_dev_dma_active(sa1)) {   /* the CPU is stalled for the transfer (sequential DMA): one byte */
    const unsigned kind = sa1_dev_dma_kind(sa1) & 7u;
    const uint64_t len = (uint64_t)dma_byte_clocks(w, now) * cyc;
    if (now + len > limit) return 0;
    w->npred = 1; w->pred[0].type = CORE_ACC_NONE; w->pred[0].addr = 0; w->plen[0] = (uint32_t)len;
    publish(w, QM_UNIT_DMA_SA1, QM_SHAPE_DMA, kind, 0);
    sa1_dev_dma_byte(sa1, now + len);
    sa1_dev_timer_advance(sa1, (uint32_t)len);
    w->dma_bytes++;
    return 1;
  }
  if (sa1_dev_held(sa1)) {   /* reset or ready: no cycle of the CPU's; the timer runs. Until the S-CPU releases it (a write: idle up to its clock, it applies there) */
    const uint64_t due = core_link_due(&w->link, CORE_LINK_TO_CHIP);
    uint64_t k = (limit - now) / cyc;
    if (due < limit) { const uint64_t kd = (due - now + cyc - 1) / cyc; if (kd < k) k = kd; }
    idle_for(w, k * cyc);
    return 1;
  }
  sa1_dev_raise_lines(sa1);
  if (!c->waiting && !c->stopped) {
    /* the interrupt was polled at the start of the previous instruction's last cycle (bsnes lastCycle); one raised later waits an instruction */
    if (!w->polled) w->pending = sa1_dev_poll(sa1, c->i);
    c->nmiWanted = w->pending != 0;   /* taken whatever I is now */
    c->irqWanted = false;
    sa1_dev_set_vector_kind(sa1, w->pending);
  }
  const int entry = !c->stopped && (c->nmiWanted || (c->irqWanted && interp816_irqOpen(c)));
  if (c->stopped || (c->waiting && !c->nmiWanted && !c->irqWanted)) {
    /* WAI / STP: idle to the next event that can wake it (the timer's match) or the limit */
    uint64_t k = (limit - now) / cyc;
    if (!c->stopped) {
      const uint64_t m = sa1_dev_timer_to_match(sa1);
      if (m != UINT64_MAX) { const uint64_t km = m ? (m + cyc - 1) / cyc : 1; if (km < k) k = km; }
      const uint64_t due = core_link_due(&w->link, CORE_LINK_TO_CHIP);   /* an S-CPU write can wake it (an interrupt to the SA-1) */
      if (due < limit) { const uint64_t kd = (due - now + cyc - 1) / cyc; if (kd < k) k = kd; }
    }
    idle_for(w, k * cyc);
    return k != 0;
  }
  /* 1. the cycle list and its clocks, before the instruction runs: the cycles that end by the limit are carried out */
  uint32_t key; unsigned extras;
  w->in_entry = (uint8_t)entry;
  const CoreSa1Timing saved = w->tm;
  if (!predict(w, entry, &key, &extras)) return 0;
  unsigned scls = 0, sclk = 0;
  if (w->bus->conflict_model == BUS_CONFLICT_SAMPLED) sampled_cpu(w, now, &scls, &sclk);
  uint64_t at;
  const unsigned k = cost_cycles(w, 0, now, scls, sclk, limit, &at);
  w->step_start = now; w->cut_key = key; w->cut_extras = extras; w->cut_entry = (uint8_t)entry; w->cut_scls = scls; w->cut_sclk = sclk;
  w->cut_op0 = entry ? 0 : (uint8_t)(key & 0xff);
  w->cur_op = w->cut_op0; w->cur_ibefore = (uint8_t)c->i;
  return run_cycles(w, limit, k, at, 0, &saved);
}

/* Run the instruction in flight (w->cut_*, pred) with its cycles `from`..k-1 carried out now: `k` cycles of the list (counted from the instruction's start) end by `limit`, `at` = where
 * the k-th ends; `from` = the cycles already carried out and published (0: a new instruction). All k = npred: the instruction is made whole and its end work done. 0 < k < npred, the row
 * sa1_catchup_edge cutting at cycle edges: the opcode runs on the cut bus (the accesses of cycles from..k-1 are made at their clocks, the bus jumps out at cycle k), the registers go back to the
 * instruction's start, the cycles from..k-1 are published as a prefix; the next catch-up resumes (the opcode run again from the start registers, the accesses of cycles 0..from-1 replayed).
 * Returns 1 when cycles were carried out, 0 when none fits (the timing state back to `saved`). */
static int run_cycles(CoreSa1 *w, uint64_t limit, unsigned k, uint64_t at, unsigned from, const CoreSa1Timing *saved) {
  Sa1 *sa1 = w->sa1;
  Interp816 *c = w->cpu;
  const uint64_t now = core_log_clock(&w->log), cyc = w->mpc;
  const int entry = w->cut_entry;
  const uint8_t op0 = w->cut_op0;
  const uint32_t key = w->cut_key; const unsigned extras = w->cut_extras;
  const unsigned n = w->npred;
  /* the last cycle with the jump's extra clocks past the list (known only after it runs) must end by the limit too, else it waits */
  if (k == n && n > 0 && at + (uint64_t)jump_clocks_max(w, op0, entry) * cyc > limit) k = n - 1;
  if (k <= from || (k < n && !w->cut_ok)) { w->tm = *saved; return 0; }
  /* 2. run it on the recording bus; every access at its clock */
  const int i_before = c->i;
  const uint32_t pc0 = ((uint32_t)c->k << 16) | c->pc;
  w->rec.n = 0; w->unrecorded = 0; w->stepping = 1; w->early_poll = -1;
  sa1_dev_set_timer_base(sa1, now, 1);
  int cut = 0;
  if (k < n || from) {
    Interp816 start = *c;
    w->rec.mode = (uint8_t)((k < n ? CORE_DEV_REC_CUT : 0) | (from ? CORE_DEV_REC_REPLAY : 0)); w->rec.cut = k; w->rec.replay = from;
    cut = core_dev_rec_run_cut(&w->rec, run_opcode, c);
    if (cut) *c = start;   /* the registers as the instruction began: the resume runs it from there */
    else if (k < n) { for (unsigned i = k; i < n; i++) w->plen[i] = (uint32_t)cyc; k = n; }   /* the opcode ended before the cut: the prediction was wrong, reported below */
  } else interp816_runOpcode(c);
  w->stepping = 0;
  sa1_dev_set_timer_base(sa1, now, 0);
  if (cut) {
    if (!core_dev_rec_matches(&w->rec, w->pred, k)) {
      w->mismatches++;
      const unsigned d = core_dev_rec_first_diff(&w->rec, w->pred, k);
      char m[224];
      snprintf(m, sizeof m, "SA-1: the accesses of the cut instruction at %06x differ from its prediction (%u recorded, cut at %u; cycle %u: recorded %u/%06x, predicted %u/%06x)",
               pc0, w->rec.n, k, d, d < w->rec.n ? w->rec.cyc[d].type : 0u, d < w->rec.n ? w->rec.cyc[d].addr : 0u, d < k ? w->pred[d].type : 0u, d < k ? w->pred[d].addr : 0u);
      core_fail(m);
    }
    publish_range(w, QM_UNIT_INSN, QM_SHAPE_INSN, key, extras, from, k);
    const uint64_t end = core_log_clock(&w->log);
    sa1_dev_timer_advance(sa1, (uint32_t)(end - now));
    sa1_dev_set_clock(sa1, end);
    w->cut_k = k;
    w->cuts++;
    return 1;
  }
  int ok;
  if (!entry && (op0 == 0xcb || op0 == 0xdb)) {
    /* WAI / STP: the behavior model's list (fpga FIII, mesence F / FI, bsnes FII) is the table's; interp816 makes the bsnes idles. Their accesses (the fetch) must
     * agree; the internal cycles are the table's (as core_scpu's wait). */
    unsigned a = 0, b = 0;
    for (unsigned i = 0; i < w->npred; i++) a += w->pred[i].type != CORE_ACC_IDLE;
    for (unsigned i = 0; i < w->rec.n && i < CORE_DEV_REC_MAX; i++) b += w->rec.cyc[i].type != CORE_ACC_IDLE;
    ok = a == b && w->rec.n && w->rec.cyc[0].type == w->pred[0].type && w->rec.cyc[0].addr == w->pred[0].addr && w->unrecorded == 0;
  } else {
    ok = w->unrecorded == (entry && w->behavior == SHAPE_REF_BSNES ? 2u : 0u) && core_dev_rec_matches(&w->rec, w->pred, w->npred);
  }
  if (!ok) {
    w->mismatches++;
    const unsigned d = core_dev_rec_first_diff(&w->rec, w->pred, w->npred);
    char m[224];
    snprintf(m, sizeof m, "SA-1: the accesses of the instruction at %06x differ from its prediction (%u recorded, %u predicted; cycle %u: recorded %u/%06x, predicted %u/%06x)",
             pc0, w->rec.n, w->npred, d, d < w->rec.n ? w->rec.cyc[d].type : 0u, d < w->rec.n ? w->rec.cyc[d].addr : 0u, d < w->npred ? w->pred[d].type : 0u, d < w->npred ? w->pred[d].addr : 0u);
    core_fail(m);
  }
  const uint32_t pc = ((uint32_t)c->k << 16) | c->pc;
  const int taken = !entry && is_branch(op0) && (op0 == 0x82 || (extras & S65_X_TAKEN));
  if (w->npred) w->plen[w->npred - 1] += jump_clocks(w, op0, entry, taken, pc, at, w->cut_scls) * (uint32_t)cyc;
  /* 3. the poll at the last cycle's start, with the I flag from before SEI CLI PLP REP SEP change it; an entry does not poll */
  if (entry) { w->pending = 0; w->polled = 1; }
  else {
    w->pending = w->early_poll >= 0 ? (uint8_t)w->early_poll : sa1_dev_poll(sa1, samples_i_before(op0) ? i_before : c->i);
    w->polled = 1;
  }
  /* 4. publish; the timer runs the clocks; the count */
  publish_range(w, QM_UNIT_INSN, QM_SHAPE_INSN, key, extras, from, n);
  const uint64_t end = core_log_clock(&w->log);
  sa1_dev_timer_advance(sa1, (uint32_t)(end - now));
  sa1_dev_set_vector_kind(sa1, 0);
  sa1_dev_set_clock(sa1, end);   /* the device clock at the edge after the instruction (the edge trace's clock, as the leaf's) */
  sa1_dev_count_instruction(sa1, pc0);
  w->instructions++;
  w->in_entry = 0;
  w->cut_k = 0;
  return 1;
}

/* the leaf's line announcements -> TO_CPU entries, in start order */
static void post_lines(CoreSa1 *w) {
  int posted = 0;
  for (uint32_t i = 0; i < w->ann.count;) {
    AnnounceEntry *a = ann_at(&w->ann, i);
    if (a->what != ANN_IRQ) { ann_remove(&w->ann, i); continue; }
    uint64_t t = a->time;
    if (t < w->posted) t = w->posted;
    if (core_link_post(&w->link, CORE_LINK_LINE, CORE_SA1_TO_CPU_IRQ, a->value, 0, t) == CORE_LINK_POSTED) { w->posted = t; posted = 1; }
    w->ann.wire = a->value;
    ann_remove(&w->ann, i);
  }
  if (posted && w->cpu_sched) core_sched_pull(w->cpu_sched, w->posted);
}

/* run whole instructions up to `target`, never past the S-CPU's published frontier (spec 4.6): the shared catch-up loop over this device's feed, step and trim */
static int dop_feed(void *d, uint64_t target) { return feed_until(d, target); }
static uint64_t dop_frontier(void *d) { return ((CoreSa1 *)d)->fed; }
static uint64_t dop_clock(void *d) { return core_log_clock(&((CoreSa1 *)d)->log); }
static int dop_step(void *d, uint64_t limit) { return step(d, limit); }
static int dop_last_start(void *d, uint64_t *start) { const CoreSa1 *w = d; if (!w->nsc) return 0; *start = w->sc[w->nsc - 1].start; return 1; }
static unsigned dop_held(void *d) { return ((CoreSa1 *)d)->nsc; }
static void dop_trim(void *d) { sc_trim(d); }
static const CoreDevCpuOps k_dev_ops = { "SA-1: the S-CPU's cycles outrun the SA-1 (the wrapper's buffer is full)", dop_feed, dop_frontier, dop_clock, dop_step, dop_last_start, dop_held, dop_trim };
static void run_to(CoreSa1 *w, uint64_t target) { core_dev_cpu_run_to(w, &k_dev_ops, target); }
/* the S-CPU's quiet horizon of the line: none while the S-CPU's IRQ from the SA-1 is off or the SA-1 is held; now while it is up; else unknown */
static uint64_t horizon(const CoreSa1 *w, uint64_t end) {
  if (!sa1_cpu_irq_enabled(w->sa1) || sa1_dev_held(w->sa1)) return ANNOUNCE_NEVER;
  if (sa1_irq_line_now(w->sa1)) return end;
  return 0;
}
uint8_t core_sa1_cpu_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus, uint64_t t) {
  w->accesses++;
  w->access_at = t;
  run_to(w, t);
  w->access_at = 0;
  deliver(w, t);                  /* the S-CPU reads what it wrote before: its writes by t apply now even when the SA-1 is not there yet (writes_early) */
  sa1_dev_set_clock(w->sa1, t);
  const uint8_t v = sa1_cpu_read(w->sa1, (uint8_t)(a24 >> 16), (uint16_t)a24, open_bus);
  post_lines(w);
  return v;
}
/* the write takes effect at t: the SA-1 runs to t (as far as the S-CPU's frontier lets it), the write is a TO_CHIP entry at t, applied when the SA-1
 * reaches t (deliver: before its first access at or after t, at a step's start, or where the S-CPU observes the SA-1 next) */
void core_sa1_cpu_write(CoreSa1 *w, uint32_t a24, uint8_t v, uint64_t t) {
  w->accesses++;
  run_to(w, t);
  if (core_link_post(&w->link, CORE_LINK_RESOURCE, CORE_SA1_TO_CHIP_WRITE, v, a24 & 0xffffffu, t) != CORE_LINK_POSTED) { core_fail("SA-1: an S-CPU write could not be posted"); return; }
  const uint64_t now = core_log_clock(&w->log);
  if (now >= t) deliver(w, t);
  post_lines(w);
}
int core_sa1_cpu_peek(CoreSa1 *w, uint32_t a24, uint8_t *out) {
  const uint8_t *p = sa1_cpu_memory_ptr(w->sa1, (uint8_t)(a24 >> 16), (uint16_t)a24);
  if (!p) return 0;
  *out = *p;
  return 1;
}

uint64_t core_sa1_catch_up(CoreSa1 *w, uint64_t target) {
  w->catch_ups++;
  run_to(w, target);
  deliver(w, target);   /* the S-CPU is at target: its writes by then apply (early when the SA-1 stopped short, writes_early) */
  post_lines(w);
  const uint64_t end = core_log_clock(&w->log);
  core_part_sync(&w->part, &w->log);
  core_link_ack(&w->link, end, 0, 0, horizon(w, end));
  return end;
}

int core_sa1_catch_up_to_poll(CoreSa1 *w, uint64_t limit, uint64_t *due) {
  core_sa1_bring(w, limit);   /* the ack's horizon is the link's, as the scheduler's own call leaves it */
  return core_link_raised_by(&w->link, limit, due);
}

static void op_reset(QmParticipant *p) { CoreSa1 *w = (CoreSa1 *)p; sa1_reset(w->sa1); w->pending = 0; w->polled = 0; w->pre_time = 0; w->release_at = 0; w->cut_k = 0; w->in_entry = 0; memset(&w->tm, 0, sizeof w->tm); }
/* The leaf's state is in the cart's block (the board saves the cart: cart_saveload -> sa1_saveload); here the wrapper's own: the step's poll, the
 * timing state, the S-CPU's cycles the SA-1 has not passed yet (the cursor restarts at the S-CPU's restored log end), the posting clock, and what
 * the behavior variant keeps (sa1_dev_saveload). */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreSa1 *w = (CoreSa1 *)p;
  sli->func(sli, &w->pending, sizeof w->pending); sli->func(sli, &w->polled, sizeof w->polled);
  sli->func(sli, &w->pre_state, sizeof w->pre_state); sli->func(sli, &w->pre_time, sizeof w->pre_time);
  sli->func(sli, &w->tm, sizeof w->tm);
  sli->func(sli, &w->last_addr, sizeof w->last_addr); sli->func(sli, &w->posted, sizeof w->posted); sli->func(sli, &w->fed, sizeof w->fed);
  sli->func(sli, &w->release_at, sizeof w->release_at);
  sli->func(sli, &w->sc_mar, sizeof w->sc_mar);
  /* the instruction a catch-up cut (cut_k > 0): what its resume needs */
  sli->func(sli, &w->cut_k, sizeof w->cut_k);
  if (w->cut_k) {
    sli->func(sli, &w->npred, sizeof w->npred); sli->func(sli, w->pred, sizeof w->pred); sli->func(sli, w->plen, sizeof w->plen); sli->func(sli, w->rec.val, sizeof w->rec.val);
    sli->func(sli, &w->step_start, sizeof w->step_start); sli->func(sli, &w->cut_key, sizeof w->cut_key); sli->func(sli, &w->cut_extras, sizeof w->cut_extras);
    sli->func(sli, &w->cut_entry, sizeof w->cut_entry); sli->func(sli, &w->cut_op0, sizeof w->cut_op0); sli->func(sli, &w->cut_scls, sizeof w->cut_scls); sli->func(sli, &w->cut_sclk, sizeof w->cut_sclk);
    sli->func(sli, &w->in_entry, sizeof w->in_entry); sli->func(sli, &w->cur_op, sizeof w->cur_op); sli->func(sli, &w->cur_ibefore, sizeof w->cur_ibefore);
  }
  uint32_t n = w->nsc;
  sli->func(sli, &n, sizeof n);
  if (n > CORE_SA1_SCYC) { core_fail("SA-1: a state with more S-CPU cycles than the wrapper holds"); n = 0; }
  w->nsc = n;
  sli->func(sli, w->sc, n * sizeof w->sc[0]); sli->func(sli, w->sc_entry, n); sli->func(sli, w->sc_mem, n); sli->func(sli, w->sc_pos, n * sizeof w->sc_pos[0]);
  /* the S-CPU's entries published but not fed yet (a log is restarted at its end by a load): carried in the state */
  uint32_t np = 0;
  if (!sli->loading) {
    CoreCursor c = w->cursor; QmEntry e;
    np = w->npend - w->pend_at;
    while (core_cursor_next(&c, &e)) np++;
  }
  sli->func(sli, &np, sizeof np);
  if (sli->loading) {
    free(w->pend); w->pend = np ? malloc(np * sizeof *w->pend) : NULL; w->npend = w->pend ? np : 0; w->pend_at = 0;
    for (uint32_t i = 0; i < np; i++) { QmEntry e; sli->func(sli, &e, sizeof e); if (w->pend) w->pend[i] = e; }
  } else {
    for (uint32_t i = w->pend_at; i < w->npend; i++) sli->func(sli, &w->pend[i], sizeof w->pend[i]);
    CoreCursor c = w->cursor; QmEntry e;
    while (core_cursor_next(&c, &e)) sli->func(sli, &e, sizeof e);
  }
  sa1_dev_saveload(w->sa1, sli);
  if (sli->loading) { w->sync_init = 0; core_cursor_detach(&w->cursor); core_cursor_attach(&w->cursor, w->cpu_log); while (core_cursor_next(&w->cursor, &(QmEntry){0})) {} memset(&w->ann, 0, sizeof w->ann); }
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_sa1_catch_up((CoreSa1 *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { return core_sa1_cpu_read((CoreSa1 *)p, adr, 0, at); }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { core_sa1_cpu_write((CoreSa1 *)p, adr, v, at); }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* the link answers */
const QmParticipantOps core_sa1_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_sa1_init(CoreSa1 *w, Sa1 *sa1, CoreLog *cpu_log, const ShapeModel *timing) { return core_sa1_init_pair(w, sa1, cpu_log, NULL, timing); }
int core_sa1_init_pair(CoreSa1 *w, Sa1 *sa1, CoreLog *cpu_log, const ShapeModel *behavior, const ShapeModel *timing) {
  memset(w, 0, sizeof *w);
  if (!sa1 || !cpu_log) return 0;
  unit_ops_init();
  w->sa1 = sa1; w->cpu_log = cpu_log;
  const ShapeModel *tm = timing ? timing : shape_model_current();
  if (!tm) return 0;
  /* the pair (spec 6.2f): the cycle lists and the device's behavior variant by the behavior axis, every length by the timing axis */
  const ShapeRef bref = behavior ? shape_model_ref(behavior) : SHAPE_REF_BSNES;
  const SnesBehaviorRef br = !behavior ? snes_behavior_ref() : bref == SHAPE_REF_MESENCE ? SNES_BEHAVIOR_MESENCE : bref == SHAPE_REF_FPGA ? SNES_BEHAVIOR_FPGA : SNES_BEHAVIOR_BSNES;
  w->behavior = br == SNES_BEHAVIOR_MESENCE ? SHAPE_REF_MESENCE : br == SNES_BEHAVIOR_FPGA ? SHAPE_REF_FPGA : SHAPE_REF_BSNES;
  w->timing = shape_model_ref(tm);
  w->bus = sa1_bus_timing(w->timing);
  unsigned ndma = 0;
  const DmaShape *ds = sa1_dma_shapes(w->timing, &ndma);
  w->dma = ds && ndma ? &ds[0] : NULL;
  w->mpc = w->bus ? w->bus->master_per_clock : 0;
  if (!w->bus || !w->dma || !w->mpc) return 0;
  if (sa1_insn_register() || sa1_bus_timing_register() || sa1_bus_timing_register_mesence()) { core_fail("SA-1: shape table registration failed"); return 0; }
  sa1_dev_select_behavior(sa1, br);
  sa1_dev_set_hcr_at_read(sa1, shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_hcr_at_read);
  sa1_dev_set_vector_override_bank0_only(sa1, shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_vector_override_bank0_only);
  w->poll_last = shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_irq_poll_at_last_cycle;
  w->cut_ok = shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_catchup_edge == SA1_EDGE_CYCLE_BEFORE;
  sa1_dev_set_iram_protect(sa1, shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_iram_protect);   /* the behavior axis' model's rule */
  sa1_dev_set_bwram_protect(sa1, shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_bwram_protect);
  sa1_dev_set_bwram_banks(sa1, shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_bwram_banks);
  sa1_dev_set_reset_regs(sa1, shape_model_scpu(behavior ? behavior : shape_behavior_current())->sa1_reset_regs);
  w->cpu = sa1_dev_cpu(sa1);
  w->io = (CoreBus){ sa1, io_read, io_write, NULL };
  w->rec.io = &w->io; w->rec.owner = w; w->rec.hook = sa1_hook; w->rec.hook_idle = 1;
  w->cpu->mem = w; w->cpu->read = rec_read; w->cpu->write = rec_write; w->cpu->idle = rec_idle;
  w->cpu->read_word = NULL; w->cpu->write_word = NULL;
  sa1_set_link(sa1, &w->ann);   /* the leaf announces its S-CPU line here */
  qm_part_init(&w->part, &core_sa1_ops, QM_PART_SA1);
  w->part.shapes[QM_SHAPE_INSN] = sa1_insn_descriptor(w->behavior);
  w->part.shapes[QM_SHAPE_BUS] = device_shape_find("sa1", w->timing, QM_SHAPE_BUS);
  core_log_init(&w->log, 0);
  core_sched_init(&w->sched);
  if (!core_sched_add(&w->sched, &w->part, &w->log)) { core_log_free(&w->log); return 0; }
  if (!core_link_init(&w->link, QM_PART_SA1, k_decl, sizeof k_decl / sizeof k_decl[0], w, w)) { core_log_free(&w->log); return 0; }
  core_cursor_attach(&w->cursor, cpu_log);
  return 1;
}
void core_sa1_bring(CoreSa1 *w, uint64_t t) {
  CoreLinkAck a;
  core_sa1_catch_up(w, t);
  if (core_link_take_ack(&w->link, &a)) w->link.horizon = a.horizon;
}
void core_sa1_attach_sched(CoreSa1 *w, struct CoreSched *s) { w->cpu_sched = s; }
void core_sa1_free(CoreSa1 *w) {
  if (!w->sa1) return;
  core_cursor_detach(&w->cursor);
  free(w->pend); w->pend = NULL; w->npend = w->pend_at = 0;
  core_link_free(&w->link); core_log_free(&w->log);
  sa1_set_link(w->sa1, NULL);
  w->sa1 = NULL;
}
#else
typedef int core_sa1_disabled;
#endif
