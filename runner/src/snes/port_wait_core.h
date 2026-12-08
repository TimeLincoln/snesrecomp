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
#include <stdlib.h>
#include "announce.h"
#include "apu.h"

#define PW_MAX_STEPS 8
#define PW_MAX_READS 4
#define PW_REFRESH_CLOCKS 40u
#define PW_DEV_APU 1u
/* How far past the S-CPU's clock the SPC700 may be run for one plan. The runtime keeps its master-clock <-> SPC cycle mapping only while
 * the SPC700 is within 4096 cycles ahead of a read's cycle (rtl_apu_spc_cycle re-anchors beyond that, and an APU flush inside the
 * skipped span would): 60000 master clocks are about 2860 SPC cycles. A longer wait is planned again from where this one ends. */
#define PW_MAX_AHEAD 60000u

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
  uint64_t fold_before;    /* the consumer needs no entry older than this master clock (0: unknown, keep 70000 clocks) */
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

/* Free ring slots for the next call (the run publishes one entry per call). If the ring holds more than 56 recent entries the
 * channel does not run and the plan answers `unknown` (no skip). */
static inline void pw_apu_room(PwApuDev *d) {
  if (announce_space(&d->ch) < 8u)
    pw_apu_compact_before(d, d->fold_before ? d->fold_before : d->ch.frontier > 70000u ? d->ch.frontier - 70000u : 0);
}

/* The value a read of `port` sampled at master clock m sees (the newest entry with time <= m); false if the history is not known. */
static inline bool pw_apu_value_at(PwApuDev *d, unsigned port, uint64_t m, uint8_t *value) {
  d->mask = 0;
  pw_apu_room(d);
  while (d->ch.frontier < m) {
    const uint64_t before = d->ch.frontier;
    pw_apu_room(d);
    announce_run_to(&d->ch, m);
    if (d->ch.frontier == before) { return false; }
  }
  bool have = false; uint8_t v = 0; uint64_t vt = 0;
  for (uint32_t i = 0; i < d->ch.count; i++) {
    const AnnounceEntry *e = &d->ch.e[(d->ch.head + i) % ANNOUNCE_RING];
    if ((e->what & 3) != port || e->time > m) continue;
    if (!have || e->time >= vt) { v = (uint8_t)e->value; vt = e->time; have = true; }   /* equal times: the later entry */
  }
  if (!have) {
    if (m < d->valid_from[port]) { return false; }
    v = d->init_val[port];
  }
  *value = v;
  return true;
}

/* First announced change per watched port (an entry of a port in `mask` whose value differs from base[port]) after master clock
 * `after`: when[p] its time, 0 for none found. The SPC700 runs no further than the last cycle a read at `upto` sees, and stops
 * at the first change on any watched port; `known` is the clock the announced history is complete through (>= every when[p]).
 * 1 found, 0 none through upto (known >= upto), -1 unknown. */
static inline int pw_apu_next_change(PwApuDev *d, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto,
                                     uint64_t when[4], uint64_t *known) {
  for (;;) {
    bool found = false;
    for (unsigned p = 0; p < 4; p++) {
      when[p] = 0;
      if (!((mask >> p) & 1u)) continue;
      uint64_t from = after + 1u; AnnounceEntry e;
      while (announce_next(&d->ch, (uint16_t)p, from, &e)) {
        if (e.value != base[p]) { when[p] = e.time; found = true; break; }
        from = e.time + 1u;
      }
    }
    if (found) { *known = d->ch.frontier; return 1; }
    if (pw_apu_backlog(d)) {   /* the rest of a burst: announced now, at the same time or later, before any SPC700 time passes */
      pw_apu_room(d);
      pw_apu_publish(d, 1);
      continue;
    }
    if (d->ch.frontier >= upto) { *known = d->ch.frontier; return 0; }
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
  bool (*value_at)(void *ctx, unsigned port, uint64_t m, uint8_t *value);   /* what a read sampled at m sees */
  int (*next_change)(void *ctx, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t upto, uint64_t when[4], uint64_t *known);
} PwEnv;

typedef struct PwPlan {
  uint64_t iterations;      /* to charge */
  uint64_t candidates;      /* that fit before the limit */
  uint64_t change;          /* the announced change that ended the run, 0 if none */
  int why;                  /* 0 ok, 1 no room, 2 baseline unknown, 3 history unknown */
} PwPlan;

/* The refresh points a plan meets, asked of the environment once per point: the first point after `lo` is `nr`, so for any x in
 * [lo, nr) it is nr as well (nothing lies between). A plan asks for it at every step of every lap. */
typedef struct PwRef { uint64_t lo, nr; bool ok; } PwRef;
static inline uint64_t pw_rnext(const PwEnv *e, PwRef *r, uint64_t x) {
  if (r->ok && x >= r->lo && x < r->nr) return r->nr;
  r->nr = e->refresh_next(e->ctx, x); r->lo = x; r->ok = true;
  return r->nr;
}

/* snes_refresh_charge, at-beam form: one 40-clock stall per refresh point crossed since the watermark. */
static inline uint64_t pw_charge(const PwEnv *e, PwRef *r, uint64_t t, uint64_t *upto) {
  if (*upto == 0 || t < *upto || t - *upto > 4096ull * 1364ull) { *upto = t; return t; }
  uint64_t next = pw_rnext(e, r, *upto);
  while (next <= t) { t += PW_REFRESH_CLOCKS; next = pw_rnext(e, r, next); }
  *upto = t;
  return t;
}

/* One iteration from clock t (watermark *upto): the read sample clocks go to rm[], the clock after it is returned. The stall of a
 * read is the environment's refresh_stall: PW_REFRESH_CLOCKS when the first refresh point after the step's start - 1 is at or
 * before the sample's unstalled clock (the contract of PwEnv.refresh_stall), asked here through the same points. */
static inline uint64_t pw_iter(const PwEnv *e, PwRef *r, const PwLoop *L, uint64_t t, uint64_t *upto, uint64_t *rm) {
  for (unsigned i = 0; i < L->n_steps; i++) {
    for (unsigned k = 0; k < L->n_reads; k++)
      if (L->reads[k].step == i) rm[k] = t + L->reads[k].lead + (pw_rnext(e, r, t - 1u) <= t + L->reads[k].lead ? PW_REFRESH_CLOCKS : 0u);
    t += L->master[i];
    t = pw_charge(e, r, t, upto);
  }
  return t;
}

/* Whole iterations from clock t (watermark up) that meet no refresh point: the first point after the earlier of t and the watermark
 * is beyond the end of the last one and its reads. Such an iteration is plain arithmetic (every step's read is at its fixed offset,
 * no stall, no charge, the watermark follows the clock), so a run of them is skipped by one division instead of lap by lap.
 * `maxlead`: the largest read lead (the sample is at most that far past its step's start). */
static inline uint64_t pw_plain_laps(const PwEnv *e, PwRef *r, uint64_t t, uint64_t up, uint64_t iter_master, uint64_t maxlead) {
  const uint64_t m = (up && up < t ? up : t) - 1u;
  const uint64_t p = pw_rnext(e, r, m);
  if (p <= t + maxlead + 1u) return 0;
  return (p - 1u - t - maxlead) / iter_master;
}

/* `t0`: the clock at the loop head after an iteration that ran for real; `upto0`: the refresh watermark; the loop is charged
 * while t + room < limit, at most max_iter iterations (the idle_loop_charge rule). */
static inline int pw_plan(const PwEnv *e, const PwLoop *L, uint64_t t0, uint64_t upto0, uint64_t limit, uint64_t room,
                          uint64_t max_iter, const uint64_t *observed, PwPlan *out) {
  memset(out, 0, sizeof *out);
  PwRef ref = { 0, 0, false };
  if (!L->n_reads || !L->n_steps) { out->why = 3; return 0; }
  uint64_t iter_master = 0;
  for (unsigned i = 0; i < L->n_steps; i++) iter_master += L->master[i];
  /* The iteration that just ran: find its start s (the clock after the earlier step, which is where the refresh watermark stood),
   * by running the arithmetic forward and matching its end, so each of its reads has its exact sample clock. */
  uint64_t rl[PW_MAX_READS] = {0}, rtmp[PW_MAX_READS];
  if (observed) {   /* the runtime saw the real sample clocks of the iteration that just ran */
    memcpy(rl, observed, L->n_reads * sizeof rl[0]);
  } else {
    int matches = 0; bool ambiguous = false;
    for (unsigned kk = 0; kk <= L->n_steps; kk++) {
      const uint64_t pen = (uint64_t)PW_REFRESH_CLOCKS * kk;
      if (t0 < iter_master + pen) continue;
      const uint64_t s = t0 - iter_master - pen;
      uint64_t up = s;
      memset(rtmp, 0, sizeof rtmp);
      if (pw_iter(e, &ref, L, s, &up, rtmp) == t0) {
        if (!matches++) memcpy(rl, rtmp, sizeof rl);
        else if (memcmp(rl, rtmp, sizeof rl)) ambiguous = true;
      }
    }
    if (!matches || ambiguous) { out->why = 4; return 0; }
  }
  /* What each port showed to the last iteration's reads (they must agree per port), and where its first read was. */
  unsigned mask = 0; uint8_t base[4] = {0, 0, 0, 0};
  uint64_t first_read = UINT64_MAX;
  for (unsigned k = 0; k < L->n_reads; k++) {
    const unsigned p = L->reads[k].port & 3u;
    uint8_t v;
    if (!e->value_at(e->ctx, p, rl[k], &v)) { out->why = 2; return 0; }
    if ((mask >> p) & 1u) { if (v != base[p]) { out->why = 2; return 0; } continue; }
    base[p] = v; mask |= 1u << p;
  }
  for (unsigned k = 0; k < L->n_reads; k++) if (rl[k] < first_read) first_read = rl[k];
  if (limit > t0 && limit - t0 > PW_MAX_AHEAD) limit = t0 + PW_MAX_AHEAD;
  /* Pass 1: the iterations that fit, and the last read's clock. */
  uint64_t t = t0, up = upto0, rm[PW_MAX_READS], last_read = 0, n = 0;
  uint64_t maxlead = 0, maxoff = 0, off[PW_MAX_READS], pre = 0;   /* off[k]: the read's clock past the iteration's start when nothing stalls */
  for (unsigned k = 0; k < L->n_reads; k++) if (L->reads[k].lead > maxlead) maxlead = L->reads[k].lead;
  for (unsigned i = 0; i < L->n_steps; pre += L->master[i++])
    for (unsigned k = 0; k < L->n_reads; k++) if (L->reads[k].step == i) { off[k] = pre + L->reads[k].lead; if (off[k] > maxoff) maxoff = off[k]; }
  while (n < max_iter && t + room < limit) {
    {   /* a run of plain iterations in one step (the first read of the next lap is bounded by the refresh point, not by this run) */
      uint64_t k = pw_plain_laps(e, &ref, t, up, iter_master, maxlead);
      if (t + room < limit) { const uint64_t fit = (limit - t - room - 1u) / iter_master + 1u; if (k > fit) k = fit; }
      if (k > max_iter - n) k = max_iter - n;
      if (k >= 1) {
        const uint64_t last = t + (k - 1u) * iter_master + maxoff;   /* the latest read of the run, nothing stalls */
        if (last > last_read) last_read = last;
        t += k * iter_master; up = t; n += k;
        continue;
      }
    }
    t = pw_iter(e, &ref, L, t, &up, rm);
    for (unsigned k = 0; k < L->n_reads; k++) if (rm[k] > last_read) last_read = rm[k];
    n++;
  }
  out->candidates = n;
  if (!n) { out->why = 1; return 0; }
  uint64_t when[4], known = 0, change = 0;
  const int found = e->next_change(e->ctx, mask, base, first_read, last_read, when, &known);
  if (found < 0) { out->why = 3; return 0; }
  if (!found) { out->iterations = n; return 1; }
  for (unsigned p = 0; p < 4; p++) if (when[p] && (!change || when[p] < change)) change = when[p];
  /* Pass 2: stop before the first iteration with a read that sees a changed value: a read of a port with an announced change at or
   * after it, or (for the other ports, whose history is complete only through `known`) a read past that. */
  t = t0; up = upto0;
  uint64_t i = 0;
  for (; i < n; i++) {
    {   /* plain iterations: the first whose read reaches a changed value is found by division */
      uint64_t k = pw_plain_laps(e, &ref, t, up, iter_master, maxlead);
      if (k > n - i) k = n - i;
      if (k >= 2) {
        uint64_t j = k;   /* first plain iteration with a hit, k if none */
        for (unsigned q = 0; q < L->n_reads; q++) {
          const unsigned p = L->reads[q].port & 3u;
          const uint64_t thr = when[p] ? when[p] : known + 1u;   /* a read at or past thr sees a change */
          const uint64_t first = t + off[q];
          const uint64_t jq = first >= thr ? 0 : (thr - first + iter_master - 1u) / iter_master;
          if (jq < j) j = jq;
        }
        if (j < k) { i += j; break; }
        t += k * iter_master; up = t; i += k;
        if (i >= n) break;
      }
    }
    const uint64_t t_next = pw_iter(e, &ref, L, t, &up, rm);
    bool hit = false;
    for (unsigned k = 0; k < L->n_reads; k++) {
      const unsigned p = L->reads[k].port & 3u;
      if (when[p] ? rm[k] >= when[p] : rm[k] > known) hit = true;
    }
    if (hit) break;
    t = t_next;
  }
  out->iterations = i;
  out->change = change;
  return 1;
}
#endif
