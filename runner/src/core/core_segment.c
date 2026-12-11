/* core_segment.c: see core_segment.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <string.h>
#include "core_segment.h"

int core_edges_end_row(const QmEdge *ed, unsigned n, uint64_t length, QmKind kind, uint32_t *back) {
  for (unsigned i = 0; ed && i < n; i++)
    if (ed[i].offset == length && (ed[i].cut_mask & QM_EVENT_BIT(kind)) && !(ed[i].flags & QM_EDGE_PREV_CYCLE)) { *back = ed[i].back; return 1; }   /* a row sampled in the previous unit needs that unit's cycle length: qm_unit_interrupt_taken */
  return 0;
}
int core_unit_end_row(const QmUnit *u, QmKind kind, uint32_t *back) {
  unsigned n = 0;
  const QmEdge *ed = qm_unit_ops(u)->edges(u, &n);   /* the unit's edge list through its op, never computed here */
  return core_edges_end_row(ed, n, u->base.length, kind, back);
}
int core_event_served_at_end(const QmEvent *ev, uint32_t back, uint64_t end) { return ev->due + back <= end; }
const QmEvent *core_sched_interrupt_at_end(const CoreSched *s, QmKind *kind_out, const uint32_t back[3], const int has_row[3], uint64_t end, int irq_open) {
  for (unsigned i = 0; i < s->npend; i++) {
    const QmEvent *ev = s->pend[i];
    const QmKind k = qm_kind(&ev->base);
    if (!qm_is_interrupt_kind(k)) continue;
    if (!((const QmInterruptEvent *)ev)->level) continue;
    if (k == QM_EVENT_IRQ && !irq_open) continue;
    const unsigned x = k == QM_EVENT_IRQ ? 0u : k == QM_EVENT_NMI ? 1u : 2u;
    if (!has_row[x]) continue;
    if (core_event_served_at_end(ev, back[x], end)) { *kind_out = k; return ev; }
  }
  return NULL;
}

uint64_t core_publish_unit(CoreSched *s, CoreMember *m, QmUnit *u) { return core_publish_unit_choosing(s, m, u, NULL); }
uint64_t core_publish_unit_choosing(CoreSched *s, CoreMember *m, QmUnit *u, const CoreChoice *ch) {
  QmSink sink = core_log_sink(m->log);
  if (qm_unit_cursor(u) < core_log_frontier(m->log)) core_fail("publish: unit starts before the log end");   /* a unit resumed from a published prefix starts at its cursor */
  /* An interrupt this unit does not cut (no allowed edge before its end: it is taken at the end, below) must not stand in front of the halts that
   * land inside the unit: the segment driver stops at the first event without an edge. Held aside for the segmentation, put back for the end rule. */
  QmEvent *held[CORE_MAX_EVENTS]; unsigned nheld = 0;
  for (unsigned i = 0; i < s->npend; ) {
    QmEvent *ev = s->pend[i];
    const QmKind k = qm_kind(&ev->base);
    if (qm_is_interrupt_kind(k) && ev->due < qm_unit_end(u) && qm_unit_find_edge(u, ev->base.start, k) == QM_NO_EDGE) {
      held[nheld++] = ev;
      memmove(&s->pend[i], &s->pend[i + 1], (s->npend - i - 1) * sizeof s->pend[0]); s->npend--;
    } else i++;
  }
  QmEventSource src = core_sched_source(s);
  core_log_set_inflight(m->log, u);                  /* the held rest is the unit's own record */
  if (ch) {   /* the halts that land at or before the last cycle's start, in time order (the driver's own steps), then the choice, then the rest */
    QmEvent *ev;
    while ((ev = src.peek(src.ctx, qm_unit_end(u))) != NULL) {
      uint64_t edge = qm_event_find_edge(u, ev, ev->base.start);
      if (edge == QM_NO_EDGE) break;
      QmEvent *first = qm_source_reorder(u, &src, ev, &edge);
      if (first) ev = first;
      if (edge > u->base.start + u->inserted + ch->last_start) break;
      qm_unit_publish_upto(u, &sink, edge);
      if (first) src.take_ev(src.ctx, first); else src.take(src.ctx);
      qm_unit_insert(u, &sink, ev);
    }
    ch->choose(ch->ctx, u, held, nheld);
  }
  qm_publish_segmented(u, &sink, &src);
  core_log_set_inflight(m->log, NULL);
  const uint64_t end = qm_unit_end(u);
  for (unsigned i = 0; i < nheld; i++) core_sched_schedule(s, held[i]);

  /* Events whose shape row is the unit end (interrupts) are applied at the boundary when seen early enough for the row. */
  QmEvent *late[CORE_MAX_EVENTS]; unsigned nlate = 0;
  for (QmEvent *ev; (ev = core_sched_peek(s, end + 1)) != NULL; ) {
    uint32_t back;
    const QmKind ek = qm_kind(&ev->base);
    /* an interrupt is taken when any of the unit's end rows for its kind serves it (sample in cycle starts, halt lock): the unit's own reader */
    /* a halt: by an end row of its kind, a start-relative one (QM_EDGE_PREV_CYCLE: sampled in the previous unit's last cycle) included. That row is the
     * end row only in a one-cycle unit (a wait cycle under fpga: an HDMA seen in the cycle before lands at this one's end) and find_edge serves only rows before the end. */
    if (qm_is_interrupt_kind(ek) && !qm_unit_interrupt_taken(u, ek, ev->due)) {   /* not taken here: it stays pending and must not stand in front of the halts behind it that this end serves */
      if (nlate < CORE_MAX_EVENTS && core_sched_cancel(s, ev)) { late[nlate++] = ev; continue; }
      break;
    }
    if (!qm_is_interrupt_kind(ek) && (!core_unit_end_row(u, ek, &back) || !core_event_served_at_end(ev, back, end)) && !qm_unit_interrupt_taken(u, ek, ev->due)) break;
    core_sched_take(s);
    if (ev->base.flags & QM_F_LOCKS_START) qm_unit_note_lock(u, (uint32_t)u->base.length);   /* it runs at the next cycle's start (the unit's end): noted as the insert path does */
    qm_place(&ev->base, core_log_frontier(m->log), ev->base.length);
    qm_event_apply(ev, &sink);
  }
  for (unsigned i = 0; i < nlate; i++) core_sched_schedule(s, late[i]);
  core_part_sync(m->p, m->log);
  core_sched_recompute(s);
  return core_log_clock(m->log);
}
#else
typedef int core_segment_disabled;
#endif
