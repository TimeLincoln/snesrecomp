/* core_segment.c: see core_segment.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include "core_segment.h"

int core_unit_end_row(const QmUnit *u, QmKind kind, uint32_t *back) {
  unsigned n = 0;
  const QmEdge *ed = qm_unit_ops(u)->edges(u, &n);   /* the unit's edge list through its op, never computed here */
  for (unsigned i = 0; ed && i < n; i++)
    if (ed[i].offset == u->base.length && (ed[i].cut_mask & QM_EVENT_BIT(kind))) { *back = ed[i].back; return 1; }
  return 0;
}

uint64_t core_publish_unit(CoreSched *s, CoreMember *m, QmUnit *u) {
  QmSink sink = core_log_sink(m->log);
  if (u->base.start < core_log_frontier(m->log)) core_fail("publish: unit starts before the log end");
  QmEventSource src = core_sched_source(s);
  core_log_set_inflight(m->log, u);                  /* the held rest is the unit's own record */
  qm_publish_segmented(u, &sink, &src);
  core_log_set_inflight(m->log, NULL);
  const uint64_t end = qm_unit_end(u);

  /* Events whose shape row is the unit end (interrupts) are applied at the boundary when seen early enough for the row. */
  for (QmEvent *ev; (ev = core_sched_peek(s, end + 1)) != NULL; ) {
    uint32_t back;
    if (!core_unit_end_row(u, qm_kind(&ev->base), &back) || ev->due + back > end) break;
    core_sched_take(s);
    qm_place(&ev->base, core_log_frontier(m->log), ev->base.length);
    qm_event_apply(ev, &sink);
  }
  core_part_sync(m->p, m->log);
  core_sched_recompute(s);
  return core_log_clock(m->log);
}
#else
typedef int core_segment_disabled;
#endif
