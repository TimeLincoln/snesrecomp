/* core_sched.c: see core_sched.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <string.h>
#include "core_sched.h"

void core_sched_init(CoreSched *s) { memset(s, 0, sizeof *s); s->next = ANNOUNCE_NEVER; s->link_limit = UINT64_MAX; }

int core_sched_add_linked(CoreSched *s, QmParticipant *p, CoreLog *log, CoreLink *link) {
  if (s->nmember == CORE_MAX_PARTS) return 0;
  s->member[s->nmember++] = (CoreMember){ p, log, link };
  core_part_sync(p, log);
  return 1;
}
int core_sched_add(CoreSched *s, QmParticipant *p, CoreLog *log) { return core_sched_add_linked(s, p, log, NULL); }

uint64_t core_sched_now(const CoreSched *s) { return s->nmember ? core_log_clock(s->member[0].log) : 0; }

uint64_t core_sched_recompute(CoreSched *s) {
  const uint64_t now = core_sched_now(s);
  uint64_t v = ANNOUNCE_NEVER;
  for (unsigned i = 0; i < s->nmember; i++) {
    uint64_t t = qm_part_next_event(s->member[i].p, CORE_WHAT_ANY, now);
    if (t == 0) t = now;   /* "unknown, the chip must be run": due now */
    if (t < v) v = t;
    if (s->member[i].link) {   /* the link's quiet horizon and the entries due for the S-CPU */
      uint64_t u = core_link_next_event(s->member[i].link, CORE_WHAT_ANY, now);
      if (u == 0) u = now;
      if (u < v) v = u;
    }
  }
  if (s->npend && s->pend[0]->due < v) v = s->pend[0]->due;
  return s->next = v;
}

int core_sched_schedule(CoreSched *s, QmEvent *ev) {
  if (s->npend == CORE_MAX_EVENTS) return 0;
  qm_place(&ev->base, ev->due, ev->base.length);   /* the event is wanted at its due time */
  unsigned i = s->npend;
  while (i && s->pend[i - 1]->due > ev->due) { s->pend[i] = s->pend[i - 1]; i--; }   /* stable: after equal due times */
  s->pend[i] = ev; s->npend++;
  if (ev->due < s->next) s->next = ev->due;
  return 1;
}

void core_sched_pull(CoreSched *s, uint64_t now) { if (now < s->next) s->next = now; }
int core_sched_cancel(CoreSched *s, QmEvent *ev) {
  for (unsigned i = 0; i < s->npend; i++)
    if (s->pend[i] == ev) {
      memmove(&s->pend[i], &s->pend[i + 1], (s->npend - i - 1) * sizeof s->pend[0]); s->npend--;
      core_sched_recompute(s);
      return 1;
    }
  return 0;
}
void core_sched_service(CoreSched *s) {
  const uint64_t now = core_sched_now(s);
  int due = s->npend && s->pend[0]->due <= now;
  for (unsigned i = 1; i < s->nmember; i++) {
    QmParticipant *p = s->member[i].p;
    if (s->member[i].link) {
      /* a linked chip takes part only through its link (core_link_next_event: a RAISES route's entries due for the S-CPU, or its quiet horizon):
       * when that has come, the chip is called up to now if its horizon says so, and the S-CPU consumes what is due (its compare point) */
      CoreLink *l = s->member[i].link;
      if (core_link_next_event(l, CORE_WHAT_ANY, now) > now) continue;
      if (core_link_call_needed(l, now)) { CoreLinkAck a; core_link_catch_up(l, p, now, &a); }
      core_link_consume(l, CORE_LINK_TO_CPU, s->link_limit < now ? s->link_limit : now);
      due = 1;
      continue;
    }
    const uint64_t t = qm_part_next_event(p, CORE_WHAT_ANY, now);
    if (t <= now) { qm_part_catch_up(p, now); due = 1; }
  }
  s->services++; if (!due) s->services_idle++;
  core_sched_recompute(s);
}

void core_part_sync(QmParticipant *p, const CoreLog *log) {
  p->clock = core_log_clock(log);
  p->base.length = core_log_frontier(log) - p->base.start;
}

QmEvent *core_sched_peek(CoreSched *s, uint64_t before) {
  return s->npend && s->pend[0]->due < before ? s->pend[0] : NULL;
}
void core_sched_take(CoreSched *s) {
  if (!s->npend) return;
  memmove(&s->pend[0], &s->pend[1], (s->npend - 1) * sizeof s->pend[0]);
  s->npend--;
  core_sched_recompute(s);
}
static QmEvent *src_peek(void *ctx, uint64_t before) { return core_sched_peek((CoreSched *)ctx, before); }
static void src_take(void *ctx) { core_sched_take((CoreSched *)ctx); }
static QmEvent *src_before(void *ctx, const QmEvent *ev) { CoreSched *s = ctx; return s->before ? s->before(s->before_ctx, ev) : NULL; }
static void src_take_ev(void *ctx, QmEvent *ev) { core_sched_cancel((CoreSched *)ctx, ev); }
QmEventSource core_sched_source(CoreSched *s) { return (QmEventSource){ s, src_peek, src_take, src_before, src_take_ev }; }
#else
typedef int core_sched_disabled;
#endif
