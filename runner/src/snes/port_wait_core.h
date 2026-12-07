/* port_wait_core.h: "port writes announce themselves; compiled poll loops wait on them" (designs/LATER.md, two-way queue).
 *
 * Two parts, both header-only so a test links them without the interpreter:
 *
 *  1. The APU as a publisher on the shared announce channel (announce.h). The SPC700's writes to $F4-$F7 are logged by apu.c
 *     (ApuPortPub); PwApuDev turns each into an entry (what = port, value, time = the first S-CPU master clock a read of
 *     $2140+port sees it) and implements the channel's run callback: run the SPC700 through the last cycle a read at `limit`
 *     sees, and stop right after the first write that changes a watched port, so it never goes past min(limit, next change).
 *     The cycle <-> master mapping is injected (PwClock): the runner's master-clock APU timeline, or an affine one in tests.
 *
 *  2. pw_plan: how many whole iterations of a pure poll loop can be charged without running them. The loop's per-step
 *     master clocks and the lead of each port read inside its step are static (the cycle shape); the DRAM refresh stalls and
 *     the read times follow the same arithmetic the spinning loop pays (idle_loop_charge / snes_refresh_charge). Iterations are
 *     skipped while every read of the iteration sees the value the last real iteration saw; the first iteration whose read lands
 *     at or after the next announced change is left to run for real.
 *
 * Everything is in S-CPU master clocks except the SPC cycle numbers inside PwApuDev. */
#ifndef SNES_PORT_WAIT_CORE_H
#define SNES_PORT_WAIT_CORE_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "announce.h"
#include "apu.h"

#define PW_MAX_STEPS 8
#define PW_MAX_READS 4
#define PW_REFRESH_CLOCKS 40u
#define PW_DEV_APU 1u

/* ---- the APU publisher ---------------------------------------------------------------------------------------------- */
typedef struct PwClock {
  void *ctx;
  /* The SPC cycle whose writes a read sampled at master clock m sees; false when unknown. */
  bool (*read_last)(void *ctx, uint64_t m, uint64_t *cycle);
  /* The first master clock a read sees a write made at SPC cycle c (inverse of read_last, smallest m). */
  uint64_t (*visible)(void *ctx, uint64_t c);
} PwClock;

typedef struct PwApuDev {
  Apu *apu;
  const PwClock *clk;
  AnnounceChannel ch;
  uint32_t published[4];   /* raw entries (apu->pub.count) already on the channel */
  uint8_t init_val[4];     /* a port's value before its first entry on the channel */
  uint8_t cur[4];          /* a port's value after its newest published entry */
  uint64_t valid_from[4];  /* init_val is the value only from this master clock on (history lost before it) */
  uint8_t mask;            /* ports the run stops on */
  bool attached;
} PwApuDev;

static inline uint64_t pw_apu_publish(PwApuDev *d, unsigned max_entries);

static inline void pw_apu_attach(PwApuDev *d, Apu *apu, const PwClock *clk, uint64_t now_known) {
  announce_init(&d->ch, d, NULL, NULL);
  d->apu = apu; d->clk = clk; d->mask = 0;
  for (unsigned p = 0; p < 4; p++) {
    d->published[p] = apu->pub.count[p];
    d->init_val[p] = apu->outPorts[p];
    d->cur[p] = apu->outPorts[p];
    d->valid_from[p] = now_known;
  }
  d->attached = true;
}

/* Drop the entries older than `before` (consumers have read past them: the plan asks about a window a few thousand clocks wide),
 * keeping what the newest dropped entry of each port said as that port's base value from its time on. Nothing newer is touched:
 * an unconsumed entry is never lost. */
static inline void pw_apu_compact_before(PwApuDev *d, uint64_t before) {
  AnnounceChannel *ch = &d->ch;
  while (ch->count && ch->e[ch->head].time < before) {
    const AnnounceEntry *e = &ch->e[ch->head];
    const unsigned p = e->what & 3u;
    d->init_val[p] = (uint8_t)e->value; d->valid_from[p] = e->time;
    ch->head = (ch->head + 1) % ANNOUNCE_RING; ch->count--;
  }
}

static inline bool pw_apu_backlog(const PwApuDev *d) {
  for (unsigned p = 0; p < 4; p++) if (d->published[p] != d->apu->pub.count[p]) return true;
  return false;
}

/* At most `max_entries` entries per call (the channel's run contract is one): the rest of a burst stays in the SPC700's log and goes
 * out on the next call, with the same or a later time. The frontier is raised only when the log is fully published. */
static inline uint64_t pw_apu_publish(PwApuDev *d, unsigned max_entries) {
  Apu *a = d->apu;
  unsigned published = 0;
  uint64_t newest = 0;
  bool lossy = false;
  for (unsigned p = 0; p < 4; p++)
    if (!apu_pub_valid(a, p) || a->pub.count[p] - d->published[p] > APU_PUB_DEPTH ||
        a->pub.count[p] < d->published[p]) lossy = true;
  const uint64_t known = apu_pub_known_through(a);
  if (lossy) {   /* a write bypassed the log, or more than the ring holds happened between two looks */
    pw_apu_attach(d, a, d->clk, d->clk->visible(d->clk->ctx, known + 1u));
    return 0;
  }
  /* merge the ports' new entries in time order */
  while (published < max_entries && announce_space(&d->ch) > 0) {
    int best = -1; uint64_t bc = 0;
    for (unsigned p = 0; p < 4; p++) {
      if (d->published[p] == a->pub.count[p]) continue;
      const uint32_t i = d->published[p] % APU_PUB_DEPTH;
      if (best < 0 || a->pub.cycle[p][i] < bc) { best = (int)p; bc = a->pub.cycle[p][i]; }
    }
    if (best < 0) break;
    const uint32_t i = d->published[best]++ % APU_PUB_DEPTH;
    if (a->pub.value[best][i] == d->cur[best]) continue;     /* a write of the shown value changes nothing observable */
    newest = d->clk->visible(d->clk->ctx, a->pub.cycle[best][i]);
    d->cur[best] = a->pub.value[best][i];
    announce_publish(&d->ch, PW_DEV_APU, (uint16_t)best, a->pub.value[best][i], newest);
    published++;
  }
  if (pw_apu_backlog(d)) return newest;   /* more to publish: not complete through the known clock yet */
  /* complete through the last master clock whose read sees only cycles <= known */
  if (known) {
    const uint64_t t = d->clk->visible(d->clk->ctx, known + 1u);
    if (t) announce_advance(&d->ch, t - 1u);
  }
  return newest;
}

/* announce channel run callback: at most one entry per call. */
static inline uint64_t pw_apu_run(void *dev, uint64_t limit) {
  PwApuDev *d = (PwApuDev *)dev;
  if (pw_apu_backlog(d)) {   /* the second write of an opcode that wrote two ports: no SPC700 time passes */
    const uint64_t t = pw_apu_publish(d, 1);
    return t ? (t < limit ? t : limit) : d->ch.frontier;
  }
  uint64_t last;
  if (!d->clk->read_last(d->clk->ctx, limit, &last)) return d->ch.frontier;
  bool changed = false;
  const bool done = apu_runThroughCycleStop(d->apu, last, 1u << 22, d->mask, &changed);
  const uint64_t newest = pw_apu_publish(d, 1);
  if (newest && (changed || pw_apu_backlog(d))) return newest < limit ? newest : limit;   /* stopped at the change */
  return done ? limit : d->ch.frontier;
}

static inline void pw_apu_open(PwApuDev *d, Apu *apu, const PwClock *clk) {
  if (!d->attached || d->apu != apu || d->clk != clk) {
    pw_apu_attach(d, apu, clk, 0);
  }
  d->ch.run = pw_apu_run; d->ch.dev = d; d->ch.horizon = NULL;
  pw_apu_publish(d, 4);
}

/* The value port `port` shows throughout master clocks (lo, hi]; false if a write lands inside, or the history is not known. */
/* Free ring slots for the next call (the run publishes one entry per call). If the ring holds more than 56 recent entries the
 * channel does not run and the plan answers `unknown` (no skip). */
static inline void pw_apu_room(PwApuDev *d) {
  if (announce_space(&d->ch) < 8u) pw_apu_compact_before(d, d->ch.frontier > 70000u ? d->ch.frontier - 70000u : 0);
}

static inline bool pw_apu_base(PwApuDev *d, unsigned port, uint64_t lo, uint64_t hi, uint8_t *value) {
  d->mask = 0;
  pw_apu_room(d);
  while (d->ch.frontier < hi) {
    const uint64_t before = d->ch.frontier;
    pw_apu_room(d);
    announce_run_to(&d->ch, hi);
    if (d->ch.frontier == before) return false;
  }
  bool have = false; uint8_t v = 0;
  for (uint32_t i = 0; i < d->ch.count; i++) {
    const AnnounceEntry *e = &d->ch.e[(d->ch.head + i) % ANNOUNCE_RING];
    if ((e->what & 3) != port) continue;
    if (e->time > hi) continue;
    if (e->time > lo) return false;
    v = (uint8_t)e->value; have = true;           /* later entries of the port overwrite earlier ones */
  }
  if (!have) {
    if (lo < d->valid_from[port]) return false;
    v = d->init_val[port];
  }
  *value = v;
  return true;
}

/* First announced change (a write to a port in `mask` whose value differs from base[port]) after master clock `after`, running the
 * SPC700 no further than the last cycle a read at `upto` sees (and stopping at the change). 1 found, 0 none through upto. */
static inline int pw_apu_next_change(PwApuDev *d, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto,
                                     uint64_t *when) {
  for (;;) {
    bool found = false; uint64_t best = 0;
    for (unsigned p = 0; p < 4; p++) {
      if (!((mask >> p) & 1u)) continue;
      uint64_t from = after + 1u; AnnounceEntry e;
      while (announce_next(&d->ch, (uint16_t)p, from, &e)) {
        if (e.value != base[p]) { if (!found || e.time < best) best = e.time; found = true; break; }
        from = e.time + 1u;
      }
    }
    if (found) { *when = best; return 1; }
    if (pw_apu_backlog(d)) {   /* the rest of a burst: announced now, at the same time or later, before any SPC700 time passes */
      pw_apu_room(d);
      pw_apu_publish(d, 1);
      continue;
    }
    if (d->ch.frontier >= upto) return 0;
    const uint64_t before = d->ch.frontier;
    d->mask = (uint8_t)mask;
    pw_apu_room(d);
    announce_run_to(&d->ch, upto);
    d->mask = 0;
    if (d->ch.frontier == before && !pw_apu_backlog(d)) return d->ch.frontier >= upto ? 0 : -1;   /* no progress: unknown */
  }
}

/* ---- the plan ------------------------------------------------------------------------------------------------------- */
typedef struct PwRead { uint8_t step; uint8_t port; uint32_t lead; } PwRead;   /* lead: master clocks from the step's start to the sample */
typedef struct PwLoop {
  unsigned n_steps;
  uint32_t master[PW_MAX_STEPS];    /* bus + internal master clocks of each step, as idle_loop_cost */
  unsigned n_reads;
  PwRead reads[PW_MAX_READS];       /* in program order */
} PwLoop;

typedef struct PwEnv {
  void *ctx;
  uint64_t (*refresh_next)(void *ctx, uint64_t after);                    /* first refresh point after `after` */
  uint32_t (*refresh_stall)(void *ctx, uint64_t start, uint32_t lead);    /* stall a read `lead` into a step at `start` pays */
  bool (*base)(void *ctx, unsigned port, uint64_t lo, uint64_t hi, uint8_t *value);
  int (*next_change)(void *ctx, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto, uint64_t *when);
} PwEnv;

typedef struct PwPlan {
  uint64_t iterations;      /* to charge */
  uint64_t candidates;      /* that fit before the limit */
  uint64_t change;          /* the announced change that ended the run, 0 if none */
  int why;                  /* 0 ok, 1 no room, 2 baseline unknown, 3 history unknown */
} PwPlan;

/* snes_refresh_charge, at-beam form: one 40-clock stall per refresh point crossed since the watermark. */
static inline uint64_t pw_charge(const PwEnv *e, uint64_t t, uint64_t *upto) {
  if (*upto == 0 || t < *upto || t - *upto > 4096ull * 1364ull) { *upto = t; return t; }
  uint64_t next = e->refresh_next(e->ctx, *upto);
  while (next <= t) { t += PW_REFRESH_CLOCKS; next = e->refresh_next(e->ctx, next); }
  *upto = t;
  return t;
}

/* One iteration from clock t (watermark *upto): the read sample clocks go to rm[], the clock after it is returned. */
static inline uint64_t pw_iter(const PwEnv *e, const PwLoop *L, uint64_t t, uint64_t *upto, uint64_t *rm) {
  unsigned r = 0;
  for (unsigned i = 0; i < L->n_steps; i++) {
    for (unsigned k = 0; k < L->n_reads; k++)
      if (L->reads[k].step == i) rm[k] = t + L->reads[k].lead + e->refresh_stall(e->ctx, t, L->reads[k].lead);
    r++;
    t += L->master[i];
    t = pw_charge(e, t, upto);
  }
  (void)r;
  return t;
}

/* `t0`: the clock at the loop head after an iteration that ran for real; `upto0`: the refresh watermark; the loop is charged
 * while t + room < limit, at most max_iter iterations (the idle_loop_charge rule). */
static inline int pw_plan(const PwEnv *e, const PwLoop *L, uint64_t t0, uint64_t upto0, uint64_t limit, uint64_t room,
                          uint64_t max_iter, PwPlan *out) {
  memset(out, 0, sizeof *out);
  if (!L->n_reads || !L->n_steps) { out->why = 3; return 0; }
  uint64_t iter_master = 0;
  for (unsigned i = 0; i < L->n_steps; i++) iter_master += L->master[i];
  /* The value each port shows to the reads of the iteration that just ran: it must not change anywhere in its span. */
  unsigned mask = 0; uint8_t base[4] = {0, 0, 0, 0};
  const uint64_t span = iter_master + (uint64_t)PW_REFRESH_CLOCKS * (L->n_steps + 1u);
  const uint64_t lo = t0 > span ? t0 - span : 0;
  for (unsigned k = 0; k < L->n_reads; k++) {
    const unsigned p = L->reads[k].port & 3u;
    if ((mask >> p) & 1u) continue;
    if (!e->base(e->ctx, p, lo, t0, &base[p])) { out->why = 2; return 0; }
    mask |= 1u << p;
  }
  /* Pass 1: the iterations that fit, and the last read's clock. */
  uint64_t t = t0, up = upto0, rm[PW_MAX_READS], last_read = 0, n = 0;
  while (n < max_iter && t + room < limit) {
    t = pw_iter(e, L, t, &up, rm);
    for (unsigned k = 0; k < L->n_reads; k++) if (rm[k] > last_read) last_read = rm[k];
    n++;
  }
  out->candidates = n;
  if (!n) { out->why = 1; return 0; }
  uint64_t change = 0;
  const int found = e->next_change(e->ctx, mask, base, t0, last_read, &change);
  if (found < 0) { out->why = 3; return 0; }
  if (!found) { out->iterations = n; return 1; }
  /* Pass 2: stop before the first iteration with a read at or after the change. */
  t = t0; up = upto0;
  uint64_t i = 0;
  for (; i < n; i++) {
    const uint64_t t_next = pw_iter(e, L, t, &up, rm);
    bool hit = false;
    for (unsigned k = 0; k < L->n_reads; k++) if (rm[k] >= change) hit = true;
    if (hit) break;
    t = t_next;
  }
  out->iterations = i;
  out->change = change;
  return 1;
}
#endif
