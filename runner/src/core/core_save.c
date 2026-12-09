/* core_save.c: see core_save.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include "core_save.h"

int core_sched_saveload(CoreSched *s, SaveLoadInfo *sli) {
  uint32_t n = s->nmember;
  sli->func(sli, &n, sizeof n);
  if (n != s->nmember) { core_fail("save state: member count differs"); return 0; }
  for (unsigned i = 0; i < s->nmember; i++) {
    CoreMember *m = &s->member[i];
    if (!sli->loading && m->log->acct.inflight) { core_fail("save state: a unit is in flight (not at an instruction edge)"); return 0; }
    uint8_t kind = m->p->base.kind;
    uint64_t end = core_log_frontier(m->log);   /* the one time account: everything else is derived from it */
    sli->func(sli, &kind, sizeof kind);
    sli->func(sli, &end, sizeof end);
    if (kind != m->p->base.kind) { core_fail("save state: member kind differs"); return 0; }
    if (sli->loading) core_log_restart(m->log, end);
    qm_part_saveload(m->p, sli);
    if (m->link && !core_link_saveload(m->link, sli)) return 0;
    core_part_sync(m->p, m->log);
  }
  core_sched_recompute(s);
  return 1;
}

int core_sched_describe(const CoreSched *s, char *buf, size_t n) {
  size_t w = 0;
  if (!n) return 0;
  buf[0] = 0;
  for (unsigned i = 0; i < s->nmember && w + 1 < n; i++) {
    const int k = qm_describe(&s->member[i].p->base, buf + w, n - w);
    w += (size_t)(k > 0 ? k : 0);
    if (s->member[i].link) for (unsigned d = 0; d < CORE_LINK_QUEUES && w + 1 < n; d++) {   /* the link's queues, one line each */
      if (w + 1 < n) { buf[w++] = '\n'; buf[w] = 0; }
      const int k2 = qm_describe(&s->member[i].link->q[d].base, buf + w, n - w);
      w += (size_t)(k2 > 0 ? k2 : 0);
    }
    if (w + 1 < n) { buf[w++] = '\n'; buf[w] = 0; }
  }
  return (int)w;
}
#else
typedef int core_save_disabled;
#endif
