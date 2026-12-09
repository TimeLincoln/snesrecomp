/* core_sa1.c: the SA-1 participant on its link (core_sa1.h). Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <string.h>
#include "core_sa1.h"
#include "core_sched.h"
#include "core_scpu.h"

/* TO_CPU: the line's value is latched by the link; the board takes it */
static void apply_irq(void *ctx, const CoreLinkEntry *e) {
  CoreSa1 *w = ctx;
  if (w->on_irq) w->on_irq(w->on_irq_ctx, e->value != 0);
}
static const CoreLinkDecl k_decl[] = {
  { CORE_LINK_TO_CPU, CORE_LINK_LINE, CORE_SA1_TO_CPU_IRQ, CORE_LINK_LEVEL | CORE_LINK_RAISES, "sa1_irq", apply_irq },
};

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

/* ---- the S-CPU's bus time, from its log ---- */
static void feed(CoreSa1 *w, uint64_t upto) {
  QmEntry e;
  while (core_cursor_peek(&w->cpu, &e) && e.start < upto) {
    core_cursor_next(&w->cpu, &e);
    if (!e.length) continue;
    Sa1CpuCycleKind kind;
    if (e.kind == QM_UNIT_INSN) {
      if (e.reserved != CORE_ACC_IDLE) w->last_addr = e.arg & 0xffffffu;
      if (e.pos == 0 && e.unit_offset == 0) sa1_sync_at(w->sa1, e.start, w->last_addr);   /* an instruction starts: the SA-1 is asked to be here */
      kind = SA1_CPU_CYCLE_BUS;
    } else if (e.kind == QM_EVENT_HALT_REFRESH) kind = SA1_CPU_CYCLE_REFRESH;
    else if (e.kind >= QM_UNIT_DMA_FIRST && e.kind <= QM_UNIT_DMA_LAST) kind = SA1_CPU_CYCLE_DMA;
    else continue;   /* a DMA/HDMA halt's own entry: its time is in its nested unit's pieces */
    if (sa1_queue_high(w->sa1)) sa1_catch_up(w->sa1);   /* the leaf's input queue: replayed before it fills (cart.c's own check) */
    sa1_note_cpu_cycle(w->sa1, e.start, (uint32_t)e.length, w->last_addr, kind);
    w->fed = e.start + e.length;
  }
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
  if (posted && w->sched) core_sched_pull(w->sched, w->posted);
}

static void access_sync(CoreSa1 *w, uint32_t a24, uint64_t t) {
  w->accesses++;
  feed(w, t);
  sa1_sync_at(w->sa1, t, a24);
}
uint8_t core_sa1_cpu_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus, uint64_t t) {
  access_sync(w, a24, t);
  const uint8_t v = sa1_cpu_read(w->sa1, (uint8_t)(a24 >> 16), (uint16_t)a24, open_bus);
  post_lines(w);
  return v;
}
void core_sa1_cpu_write(CoreSa1 *w, uint32_t a24, uint8_t v, uint64_t t) {
  access_sync(w, a24, t);
  sa1_cpu_write(w->sa1, (uint8_t)(a24 >> 16), (uint16_t)a24, v);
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
  const uint64_t from = core_log_clock(&w->log);
  feed(w, target);
  sa1_sync(w->sa1, target);
  post_lines(w);
  uint64_t end = sa1_frontier(w->sa1);
  if (end > target) end = target;
  if (end > from) {
    const QmEntry e = { from, end - from, 0, 0, 0, QM_PART_SA1, QM_PART_SA1, 0 };
    core_log_append(&w->log, &e);
  }
  core_part_sync(&w->part, &w->log);
  core_link_ack(&w->link, end < from ? from : end, 0, 0, sa1_ack_horizon(w->sa1));
  return end;
}

static void op_reset(QmParticipant *p) { sa1_reset(((CoreSa1 *)p)->sa1); }
/* The leaf's state is in the cart's block (the board saves the cart: cart_saveload -> sa1_saveload); here the wrapper's own: the S-CPU's
 * last address and the posting clock. The cursor restarts at the S-CPU's restored log end. */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreSa1 *w = (CoreSa1 *)p;
  sli->func(sli, &w->last_addr, sizeof w->last_addr); sli->func(sli, &w->posted, sizeof w->posted); sli->func(sli, &w->fed, sizeof w->fed);
  if (sli->loading) { core_cursor_detach(&w->cpu); core_cursor_attach(&w->cpu, w->cpu_log); memset(&w->ann, 0, sizeof w->ann); }
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_sa1_catch_up((CoreSa1 *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { return core_sa1_cpu_read((CoreSa1 *)p, adr, 0, at); }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { core_sa1_cpu_write((CoreSa1 *)p, adr, v, at); }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* the link answers */
const QmParticipantOps core_sa1_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_sa1_init(CoreSa1 *w, Sa1 *sa1, CoreLog *cpu_log) {
  memset(w, 0, sizeof *w);
  if (!sa1 || !cpu_log) return 0;
  w->sa1 = sa1; w->cpu_log = cpu_log;
  sa1_set_link(sa1, &w->ann);   /* the leaf announces its S-CPU line here (the cart's own channel is not read by the new core) */
  qm_part_init(&w->part, &core_sa1_ops, QM_PART_SA1);
  core_log_init(&w->log, 0);
  if (!core_link_init(&w->link, QM_PART_SA1, k_decl, sizeof k_decl / sizeof k_decl[0], w, w)) { core_log_free(&w->log); return 0; }
  core_cursor_attach(&w->cpu, cpu_log);
  return 1;
}
void core_sa1_bring(CoreSa1 *w, uint64_t t) {
  CoreLinkAck a;
  core_sa1_catch_up(w, t);
  if (core_link_take_ack(&w->link, &a)) w->link.horizon = a.horizon;
}
void core_sa1_attach_sched(CoreSa1 *w, struct CoreSched *s) { w->sched = s; }
void core_sa1_free(CoreSa1 *w) {
  if (!w->sa1) return;
  core_cursor_detach(&w->cpu);
  core_link_free(&w->link); core_log_free(&w->log);
  if (w->sa1) sa1_set_link(w->sa1, NULL);
  w->sa1 = NULL;
}
#else
typedef int core_sa1_disabled;
#endif
