/* core_log.c: see core_log.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_log.h"

static void default_fail(const char *msg) { fprintf(stderr, "[core] %s\n", msg); abort(); }
static CoreFailFn s_fail = default_fail;
void core_set_fail_handler(CoreFailFn fn) { s_fail = fn ? fn : default_fail; }
void core_fail(const char *message) { s_fail(message); }
static void default_info(const char *msg) { fprintf(stderr, "[core] %s\n", msg); }
static CoreInfoFn s_info = default_info;
void core_set_info_handler(CoreInfoFn fn) { s_info = fn ? fn : default_info; }
void core_info(const char *message) { s_info(message); }

void core_log_init(CoreLog *l, uint64_t start) {
  memset(l, 0, sizeof *l);
  l->acct.end = start;
}
void core_log_free(CoreLog *l) { free(l->e); memset(l, 0, sizeof *l); }

int core_log_append(CoreLog *l, const QmEntry *e) {
#if CORE_CHECK
  if (e->start < l->acct.end) {
    char msg[160];
    snprintf(msg, sizeof msg, "out-of-order append: start %llu before the log end %llu (kind 0x%02x)",
             (unsigned long long)e->start, (unsigned long long)l->acct.end, (unsigned)e->kind);
    l->violations++;
    s_fail(msg);
    return 0;
  }
#endif
  if (l->count == l->cap) {
    const size_t cap = l->cap ? l->cap * 2 : 256;
    QmEntry *n = realloc(l->e, cap * sizeof *n);
    if (!n) { s_fail("log: out of memory"); return 0; }
    l->e = n; l->cap = cap;
  }
  l->e[l->count++] = *e;
  l->acct.end = e->start + e->length;
  return 1;
}

void core_log_restart(CoreLog *l, uint64_t end) {
  l->count = 0; l->first_seq = 0; l->acct.end = end; l->acct.inflight = NULL;
  for (unsigned i = 0; i < l->ncursor; i++) l->cursor[i]->seq = 0;
}

size_t core_log_pop_from(CoreLog *l, uint64_t t) {
  size_t keep = l->count;
  while (keep && l->e[keep - 1].start >= t) keep--;
  const size_t drop = l->count - keep;
  if (!drop) return 0;
  for (unsigned i = 0; i < l->ncursor; i++)
    if (l->cursor[i]->seq > l->first_seq + keep) { s_fail("log: a cut would pop an entry that was already consumed"); return 0; }
  l->count = keep;
  uint64_t end = keep ? l->e[keep - 1].start + l->e[keep - 1].length : 0;
  if (end < t) end = t;                       /* the frontier is not before the cut: nothing was published before it that is gone */
  if (end < l->acct.end) l->acct.end = end;   /* never later than it was */
  return drop;
}

static void sink_append(void *ctx, const QmEntry *e) { core_log_append((CoreLog *)ctx, e); }
QmSink core_log_sink(CoreLog *l) { return (QmSink){ l, sink_append }; }

void core_log_set_inflight(CoreLog *l, const QmUnit *u) { l->acct.inflight = u; }

void core_cursor_attach(CoreCursor *c, CoreLog *l) {
  c->log = l; c->seq = l->first_seq;
  if (l->ncursor < CORE_MAX_CURSORS) l->cursor[l->ncursor++] = c;
  else s_fail("log: too many cursors");
}
void core_cursor_detach(CoreCursor *c) {
  CoreLog *l = (CoreLog *)c->log;
  for (unsigned i = 0; i < l->ncursor; i++)
    if (l->cursor[i] == c) { l->cursor[i] = l->cursor[--l->ncursor]; break; }
  c->log = NULL;
}
int core_cursor_peek(const CoreCursor *c, QmEntry *out) {
  const CoreLog *l = c->log;
  if (c->seq < l->first_seq) { s_fail("cursor: entry already trimmed"); return 0; }
  if (c->seq - l->first_seq >= l->count) return 0;
  const QmEntry *e = &l->e[c->seq - l->first_seq];
  if (e->start + e->length > l->acct.end) return 0;   /* never past the frontier */
  *out = *e;
  return 1;
}
int core_cursor_next(CoreCursor *c, QmEntry *out) {
  if (!core_cursor_peek(c, out)) return 0;
  c->seq++;
  return 1;
}
uint64_t core_cursor_time(const CoreCursor *c) {
  const CoreLog *l = c->log;
  if (c->seq > l->first_seq) { const QmEntry *e = &l->e[c->seq - 1 - l->first_seq]; return e->start + e->length; }
  return l->count ? l->e[0].start : l->acct.end;   /* nothing read: the start of the oldest retained entry */
}

size_t core_log_trim(CoreLog *l) {
  uint64_t lo = l->first_seq + l->count;
  for (unsigned i = 0; i < l->ncursor; i++) if (l->cursor[i]->seq < lo) lo = l->cursor[i]->seq;
  const size_t drop = (size_t)(lo - l->first_seq);
  if (!drop) return 0;
  memmove(l->e, l->e + drop, (l->count - drop) * sizeof *l->e);
  l->count -= drop; l->first_seq += drop;
  return drop;
}
#else
typedef int core_log_disabled;   /* empty translation unit without SNESRECOMP_NEW_CORE */
#endif
