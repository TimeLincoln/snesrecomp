#define _POSIX_C_SOURCE 200809L
/* The generic link (core_link.h; spec.md 7.4a) with two synthetic participants and no device: a "cpu" side (the leader) and a "chip"
 * side exchange entries in both directions through one declaration table. Covers: routing by what an entry acts on, ordering and the
 * cursor rules, the level rule, the ack round trip (normal and diverted, superseded, missing), quiet horizons that skip a call and that
 * force one (also through the scheduler's next-event value), the pop of unconsumed entries when a cut lands, and save and load in the
 * middle of an exchange (the following log is the same). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_link.h"
#include "core_save.h"

static int g_fail, g_handler;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void count_fail(const char *m) { (void)m; g_handler++; }

/* ---- the synthetic pair ---- */
enum { P_CTL = 1, P_STATUS = 2 };            /* PORT ids */
enum { R_SHARED = 2, R_OUT = 3 };            /* RESOURCE ids */
enum { L_IRQ = 1 };                          /* LINE id */
typedef struct Chip {
  QmParticipant p; CoreLog log; CoreLink *link;
  uint32_t ctl, shared[16]; uint64_t ctl_time; int fire_pending; uint64_t fire_at; uint32_t irq;
  uint64_t calls, clock; int divert_on_fire;
} Chip;
typedef struct Cpu { QmParticipant p; CoreLog log; uint32_t out[16]; uint32_t irq_seen; } Cpu;

static void ap_ctl(void *c, const CoreLinkEntry *e) { Chip *k = c; k->ctl = e->value; k->ctl_time = e->time; if (e->value & 1) { k->fire_pending = 1; k->fire_at = e->time + 50; } }
static void ap_shared(void *c, const CoreLinkEntry *e) { Chip *k = c; k->shared[e->aux & 15] = e->value; }
static void ap_out(void *c, const CoreLinkEntry *e) { Cpu *k = c; k->out[e->aux & 15] = e->value; }
static void ap_irq(void *c, const CoreLinkEntry *e) { Cpu *k = c; k->irq_seen = e->value; }
/* the declaration table: the whole of what a chip wrapper writes */
static const CoreLinkDecl k_decl[] = {
  { CORE_LINK_TO_CHIP, CORE_LINK_PORT,     P_CTL,    CORE_LINK_WAKES, "ctl",    ap_ctl },
  { CORE_LINK_TO_CHIP, CORE_LINK_RESOURCE, R_SHARED, 0,               "shared", ap_shared },
  { CORE_LINK_TO_CPU,  CORE_LINK_LINE,     L_IRQ,    CORE_LINK_LEVEL | CORE_LINK_RAISES, "irq", ap_irq },   /* the S-CPU sees it without an access */
  { CORE_LINK_TO_CPU,  CORE_LINK_PORT,     P_STATUS, 0,               "status", NULL },
  { CORE_LINK_TO_CPU,  CORE_LINK_RESOURCE, R_OUT,    0,               "out",    ap_out },
};
#define NDECL (sizeof k_decl / sizeof k_decl[0])

static void part_reset(QmParticipant *p) { (void)p; }
/* the chip: consumes its input up to the target, fires its line 50 clocks after the control write (diverted there when asked), acks */
static uint64_t chip_catch_up(QmParticipant *p, uint64_t target) {
  Chip *k = (Chip *)p; k->calls++;
  uint64_t end = target; int diverted = 0;
  core_link_consume(k->link, CORE_LINK_TO_CHIP, target);
  if (k->fire_pending && k->fire_at <= target) {
    core_link_post(k->link, CORE_LINK_LINE, L_IRQ, 1, 0, k->fire_at);
    core_link_post(k->link, CORE_LINK_PORT, P_STATUS, 0x80 | (uint32_t)(k->fire_at & 0x7f), 0, k->fire_at);
    core_link_post(k->link, CORE_LINK_RESOURCE, R_OUT, k->shared[1] + 1, 1, k->fire_at);
    k->fire_pending = 0;
    if (k->divert_on_fire) { end = k->fire_at; diverted = 1; }
  }
  k->clock = end;
  core_link_ack(k->link, end, diverted, (uint32_t)k->calls, k->fire_pending ? k->fire_at : ANNOUNCE_NEVER);
  return end;
}
static uint8_t part_read(QmParticipant *p, uint32_t a, uint64_t at) { (void)p; (void)a; (void)at; return 0; }
static void part_write(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)p; (void)a; (void)v; (void)at; }
static uint64_t part_next(const QmParticipant *p, uint16_t w, uint64_t n) { (void)p; (void)w; (void)n; return ANNOUNCE_NEVER; }   /* the link answers */
static uint64_t cpu_catch_up(QmParticipant *p, uint64_t t) { (void)p; return t; }
static void chip_saveload(QmParticipant *p, struct SaveLoadInfo *s) {
  Chip *k = (Chip *)p;
  s->func(s, &k->ctl, sizeof k->ctl); s->func(s, k->shared, sizeof k->shared); s->func(s, &k->ctl_time, sizeof k->ctl_time);
  s->func(s, &k->fire_pending, sizeof k->fire_pending); s->func(s, &k->fire_at, sizeof k->fire_at); s->func(s, &k->calls, sizeof k->calls);
}
static void cpu_saveload(QmParticipant *p, struct SaveLoadInfo *s) { Cpu *k = (Cpu *)p; s->func(s, k->out, sizeof k->out); s->func(s, &k->irq_seen, sizeof k->irq_seen); }
static const QmParticipantOps chip_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, part_reset, chip_saveload, chip_catch_up, part_read, part_write, part_next, NULL };
static const QmParticipantOps cpu_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, part_reset, cpu_saveload, cpu_catch_up, part_read, part_write, part_next, NULL };

typedef struct Rig { CoreSched s; Cpu cpu; Chip chip; CoreLink link; } Rig;
static void rig_init(Rig *r) {
  memset(r, 0, sizeof *r);
  qm_part_init(&r->cpu.p, &cpu_ops, QM_PART_SCPU); qm_part_init(&r->chip.p, &chip_ops, QM_PART_SA1);
  core_log_init(&r->cpu.log, 0); core_log_init(&r->chip.log, 0);
  core_link_init(&r->link, QM_PART_SA1, k_decl, NDECL, &r->chip, &r->cpu);
  r->chip.link = &r->link;
  core_sched_init(&r->s);
  core_sched_add(&r->s, &r->cpu.p, &r->cpu.log);
  core_sched_add_linked(&r->s, &r->chip.p, &r->chip.log, &r->link);
}
static void rig_free(Rig *r) { core_link_free(&r->link); core_log_free(&r->cpu.log); core_log_free(&r->chip.log); }
/* the leader's clock moves by appending an entry (one time account) */
static void cpu_to(Rig *r, uint64_t t) { QmEntry e; memset(&e, 0, sizeof e); e.start = core_log_frontier(&r->cpu.log); e.length = t - e.start; e.kind = QM_UNIT_INSN; core_log_append(&r->cpu.log, &e); core_part_sync(&r->cpu.p, &r->cpu.log); }

/* ---- routing, ordering, the cursor rules ---- */
static void test_exchange(void) {
  Rig r; rig_init(&r); core_set_fail_handler(count_fail); g_handler = 0;
  /* cpu -> chip: three writes in start order, routed by what they act on */
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 11, 1, 10) == CORE_LINK_POSTED);
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 22, 2, 20) == CORE_LINK_POSTED);
  CHECK(core_link_post(&r.link, CORE_LINK_PORT, P_CTL, 0, 0, 30) == CORE_LINK_POSTED);
  CHECK(r.chip.shared[1] == 0 && r.chip.shared[2] == 0);                       /* an append has no effect: the addressee's cursor does */
  CHECK(core_link_due(&r.link, CORE_LINK_TO_CHIP) == 10);
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CHIP, 9) == 0 && r.chip.shared[1] == 0);   /* nothing at or before 9 */
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CHIP, 20) == 2);                            /* 10 and 20; 30 stays */
  CHECK(r.chip.shared[1] == 11 && r.chip.shared[2] == 22 && core_link_due(&r.link, CORE_LINK_TO_CHIP) == 30);
  CHECK(core_link_consume_before(&r.link, CORE_LINK_TO_CHIP, 30) == 0);                     /* strictly before: the entry at 30 stays */
  CHECK(core_link_consume_before(&r.link, CORE_LINK_TO_CHIP, 31) == 1 && r.chip.ctl == 0 && core_link_due(&r.link, CORE_LINK_TO_CHIP) == ANNOUNCE_NEVER);
  CHECK(core_link_value(&r.link, CORE_LINK_PORT, P_CTL) == 0 && core_link_value(&r.link, CORE_LINK_RESOURCE, R_SHARED) == 22);   /* the last consumed value of a route */
  /* an out-of-order append is a bug (I5): refused, nothing moved */
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 1, 1, 25) == CORE_LINK_REFUSED && g_handler == 1);
  /* an undeclared route, and a route used in the wrong direction's table slot, are refused */
  CHECK(core_link_post(&r.link, CORE_LINK_PORT, 77, 1, 0, 40) == CORE_LINK_REFUSED && g_handler == 2);
  /* chip -> cpu: the other direction through the same table; equal times keep append order */
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_OUT, 5, 3, 50) == CORE_LINK_POSTED);
  CHECK(core_link_post(&r.link, CORE_LINK_PORT, P_STATUS, 0x81, 0, 50) == CORE_LINK_POSTED);
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_OUT, 6, 3, 50) == CORE_LINK_POSTED);
  CHECK(core_link_due(&r.link, CORE_LINK_TO_CPU) == 50 && r.cpu.out[3] == 0);
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CPU, 50) == 3 && r.cpu.out[3] == 6 && core_link_value(&r.link, CORE_LINK_PORT, P_STATUS) == 0x81);
  /* two cursors, two queues: the directions do not disturb each other */
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 7, 4, 60) == CORE_LINK_POSTED && core_link_due(&r.link, CORE_LINK_TO_CPU) == ANNOUNCE_NEVER);
  core_set_fail_handler(NULL); rig_free(&r);
}

/* ---- the level rule: a repeat of the line's level is not an entry ---- */
static void test_level(void) {
  Rig r; rig_init(&r);
  CHECK(core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 0, 0, 5) == CORE_LINK_SAME);          /* the line is already 0 */
  CHECK(core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 1, 0, 6) == CORE_LINK_POSTED);
  CHECK(core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 1, 0, 7) == CORE_LINK_SAME);          /* repeat of the latest unconsumed level */
  CHECK(core_link_due_route(&r.link, CORE_LINK_LINE, L_IRQ) == 6);
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CPU, 6) == 1 && r.cpu.irq_seen == 1 && core_link_value(&r.link, CORE_LINK_LINE, L_IRQ) == 1);
  CHECK(core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 1, 0, 8) == CORE_LINK_SAME);          /* repeat of the consumed level */
  CHECK(core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 0, 0, 9) == CORE_LINK_POSTED);
  CHECK(core_link_due_route(&r.link, CORE_LINK_LINE, L_IRQ) == 9 && core_link_due_route(&r.link, CORE_LINK_PORT, P_STATUS) == ANNOUNCE_NEVER);
  rig_free(&r);
}

/* ---- the ack round trip ---- */
static void test_ack(void) {
  Rig r; rig_init(&r); CoreLinkAck a;
  /* normal: the callee reaches the target; the ack says where, the output, and the new horizon */
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 100, &a) == CORE_LINK_CALLED);                 /* horizon starts unknown (0): the chip must be run */
  CHECK(a.end == 100 && !a.diverted && a.output == 1 && a.horizon == ANNOUNCE_NEVER && r.chip.calls == 1);
  /* diverted: the chip fires inside the call and stops there, short of the target */
  core_link_post(&r.link, CORE_LINK_PORT, P_CTL, 1, 0, 110);
  r.chip.divert_on_fire = 1;
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 200, &a) == CORE_LINK_CALLED);
  CHECK(a.end == 160 && a.diverted && a.output == 2 && a.horizon == ANNOUNCE_NEVER);
  /* the outputs of the call are entries of the other direction, delivered at the cursor when the S-CPU's clock reaches them (the ack delivers none) */
  CHECK(core_link_due(&r.link, CORE_LINK_TO_CPU) == 160);
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CPU, 160) == 3 && r.cpu.irq_seen == 1 && r.cpu.out[1] == 1);
  /* a call whose ack the caller did not take is superseded by the next: the latest wins */
  core_link_ack(&r.link, 170, 0, 7, 1000);
  core_link_ack(&r.link, 180, 1, 8, 2000);
  CHECK(core_link_take_ack(&r.link, &a) && a.end == 180 && a.diverted && a.output == 8 && a.horizon == 2000);
  CHECK(!core_link_take_ack(&r.link, &a));
  /* a callee that publishes no ack is a bug, reported */
  core_set_fail_handler(count_fail); g_handler = 0;
  r.chip.p.base.ops = &cpu_ops.base;   /* swap in an op that acks nothing */
  core_link_post(&r.link, CORE_LINK_PORT, P_CTL, 0, 0, 250);   /* a watched write: the call is needed */
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 300, &a) == CORE_LINK_CALLED && g_handler == 1);
  core_set_fail_handler(NULL); rig_free(&r);
}

/* ---- quiet horizons: a call skipped, a call forced ---- */
static void test_horizon(void) {
  Rig r; rig_init(&r); CoreLinkAck a;
  CHECK(core_link_next_event(&r.link, CORE_WHAT_ANY, 0) == 0);                                  /* unknown at the start: the chip must be run */
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 100, &a) == CORE_LINK_CALLED && a.horizon == ANNOUNCE_NEVER);
  cpu_to(&r, 100);
  CHECK(core_sched_recompute(&r.s) == ANNOUNCE_NEVER);                                          /* nothing can change: nothing is due */
  /* quiet: every later call is skipped; the chip is not run, and the synthetic ack says where it is as of the target */
  for (uint64_t t = 110; t <= 500; t += 40) { CHECK(core_link_catch_up(&r.link, &r.chip.p, t, &a) == CORE_LINK_SKIPPED && a.end == t && !a.diverted && a.horizon == ANNOUNCE_NEVER); }
  CHECK(r.chip.calls == 1 && r.link.skipped == 10 && r.link.calls == 1);
  /* writes the chip does not watch do not wake it; they are consumed at its next call */
  core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 9, 5, 510);
  CHECK(core_link_call_needed(&r.link, 600) == 0 && core_sched_recompute(&r.s) == ANNOUNCE_NEVER && r.chip.shared[5] == 0);
  /* a write it watches forces a call from that entry's time on: the horizon is the entry's time, which feeds the scheduler's next value */
  core_link_post(&r.link, CORE_LINK_PORT, P_CTL, 1, 0, 520);
  CHECK(core_link_next_event(&r.link, CORE_WHAT_ANY, 510) == 520 && core_sched_recompute(&r.s) == 520);
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 519, &a) == CORE_LINK_SKIPPED && r.chip.calls == 1);   /* before the entry: still quiet */
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 520, &a) == CORE_LINK_CALLED && r.chip.calls == 2 && r.chip.shared[5] == 9 && r.chip.ctl == 1);
  CHECK(a.horizon == 570 && core_sched_recompute(&r.s) == 570);                                  /* the chip says: my line fires at 570 */
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 569, &a) == CORE_LINK_SKIPPED);
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 600, &a) == CORE_LINK_CALLED && a.end == 600 && r.chip.calls == 3);
  /* the line entry it published is due for the cpu: the scheduler wakes the cpu side at it, whatever the horizon */
  CHECK(core_link_due(&r.link, CORE_LINK_TO_CPU) == 570 && core_sched_recompute(&r.s) == 570);
  core_link_consume(&r.link, CORE_LINK_TO_CPU, 600);
  CHECK(core_sched_recompute(&r.s) == ANNOUNCE_NEVER);
  rig_free(&r);
}

/* ---- a chip the S-CPU sees only through its own accesses (no RAISES row, e.g. ports): the link adds nothing to the next-event value, whatever
 * its horizon or its entries; the S-CPU's access calls it (main's ruling 2026-12-09: the S-CPU leads) ---- */
static const CoreLinkDecl k_decl_ports[] = {
  { CORE_LINK_TO_CHIP, CORE_LINK_PORT, P_CTL,    CORE_LINK_WAKES, "ctl",    ap_ctl },
  { CORE_LINK_TO_CPU,  CORE_LINK_PORT, P_STATUS, CORE_LINK_LEVEL, "status", NULL },
};
static void test_ports_only(void) {
  Rig r; rig_init(&r); CoreLinkAck a;
  core_link_free(&r.link);
  CHECK(core_link_init(&r.link, QM_PART_APU, k_decl_ports, 2, &r.chip, &r.cpu));
  CHECK(core_link_next_event(&r.link, CORE_WHAT_ANY, 0) == ANNOUNCE_NEVER && core_sched_recompute(&r.s) == ANNOUNCE_NEVER);   /* horizon unknown: still nothing */
  core_link_post(&r.link, CORE_LINK_PORT, P_CTL, 2, 0, 40);                   /* a watched write: the next access calls the chip */
  CHECK(core_link_horizon(&r.link) == 0 && core_sched_recompute(&r.s) == ANNOUNCE_NEVER);
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 100, &a) == CORE_LINK_CALLED && r.chip.ctl == 2);
  core_link_post(&r.link, CORE_LINK_PORT, P_STATUS, 7, 0, 90);                /* a port change for the S-CPU: read at its access */
  CHECK(core_link_due(&r.link, CORE_LINK_TO_CPU) == 90 && core_sched_recompute(&r.s) == ANNOUNCE_NEVER);
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CPU, 100) == 1 && core_link_value(&r.link, CORE_LINK_PORT, P_STATUS) == 7);
  rig_free(&r);
}

/* ---- a cut lands: the unconsumed entries after it are popped ---- */
static void test_cut(void) {
  Rig r; rig_init(&r); CoreLinkAck a;
  CHECK(core_link_catch_up(&r.link, &r.chip.p, 10, &a) == CORE_LINK_CALLED);
  core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 1, 1, 100);
  core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 2, 2, 110);
  core_link_post(&r.link, CORE_LINK_PORT, P_CTL, 1, 0, 120);                 /* wakes: horizon 120 */
  core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 3, 3, 130);
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CHIP, 100) == 1 && r.chip.shared[1] == 1);
  CHECK(core_link_next_event(&r.link, CORE_WHAT_ANY, 100) == 120);
  CHECK(core_link_cut(&r.link, 115) == 2);                                    /* 120 and 130 popped; 110 stays */
  CHECK(core_link_due(&r.link, CORE_LINK_TO_CHIP) == 110);
  CHECK(core_link_next_event(&r.link, CORE_WHAT_ANY, 100) == ANNOUNCE_NEVER);   /* the horizon was derived, so the popped wake entry no longer lowers it */
  CHECK(core_link_post(&r.link, CORE_LINK_RESOURCE, R_SHARED, 4, 4, 115) == CORE_LINK_POSTED);   /* appending resumes at the cut */
  CHECK(core_link_consume(&r.link, CORE_LINK_TO_CHIP, 200) == 2 && r.chip.shared[2] == 2 && r.chip.shared[4] == 4 && r.chip.shared[3] == 0 && r.chip.ctl == 0);
  /* both directions are cut; a line level that was only in a popped entry is gone with it */
  core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 1, 0, 300);
  CHECK(core_link_cut(&r.link, 250) == 1 && core_link_due_route(&r.link, CORE_LINK_LINE, L_IRQ) == ANNOUNCE_NEVER && core_link_value(&r.link, CORE_LINK_LINE, L_IRQ) == 0);
  CHECK(core_link_post(&r.link, CORE_LINK_LINE, L_IRQ, 1, 0, 300) == CORE_LINK_POSTED);   /* not suppressed as a repeat */
  /* a cut below an entry that was already consumed is a bug, reported, and pops nothing */
  core_set_fail_handler(count_fail); g_handler = 0;
  CHECK(core_link_cut(&r.link, 112) == 0 && g_handler == 1);
  core_set_fail_handler(NULL); rig_free(&r);
}

/* ---- save and load in the middle of an exchange ---- */
typedef struct Mem { uint8_t buf[1 << 14]; size_t pos, size; } Mem;
typedef struct Stream { SaveLoadInfo info; Mem mem; } Stream;
static void stream_func(SaveLoadInfo *info, void *data, size_t n) {
  Stream *s = (Stream *)info;
  if (s->mem.pos + n > sizeof s->mem.buf) { g_fail++; return; }
  if (info->loading) memcpy(data, s->mem.buf + s->mem.pos, n); else memcpy(s->mem.buf + s->mem.pos, data, n);
  s->mem.pos += n; if (s->mem.pos > s->mem.size) s->mem.size = s->mem.pos;
}
static void stream_open(Stream *s, int loading) { s->info.func = stream_func; s->info.peek = NULL; s->info.loading = loading != 0; s->mem.pos = 0; }

/* a deterministic exchange: the cpu posts writes and calls the chip at growing targets; the chip fires and answers */
static void drive(Rig *r, unsigned from, unsigned to, CoreLinkAck *last) {
  for (unsigned i = from; i < to; i++) {
    const uint64_t t = 100 + 37ull * i;
    cpu_to(r, t);
    if (i % 3 == 0) core_link_post(&r->link, CORE_LINK_RESOURCE, R_SHARED, 1000 + i, i, t);
    if (i % 7 == 2) core_link_post(&r->link, CORE_LINK_PORT, P_CTL, (i % 2) ? 0 : 1, 0, t);
    core_link_catch_up(&r->link, &r->chip.p, t, last);
    core_link_consume(&r->link, CORE_LINK_TO_CPU, t);
  }
}
static unsigned unconsumed(const CoreLinkQueue *q) { return (unsigned)(q->log.count - (q->cur.seq - q->log.first_seq)); }
typedef struct Tape { QmEntry e[CORE_LINK_QUEUES][512]; unsigned n[CORE_LINK_QUEUES]; } Tape;
static void tape_tap(void *ctx, unsigned q, const QmEntry *e) { Tape *t = ctx; if (t->n[q] < 512) t->e[q][t->n[q]++] = *e; }
static void test_saveload(void) {
  Rig a; rig_init(&a); CoreLinkAck last;
  drive(&a, 0, 9, &last);
  /* leave entries unconsumed in both directions at the save point */
  core_link_post(&a.link, CORE_LINK_RESOURCE, R_SHARED, 4242, 6, core_log_frontier(&a.cpu.log) + 3);
  core_link_post(&a.link, CORE_LINK_PORT, P_STATUS, 0x55, 0, core_log_frontier(&a.cpu.log) + 3);
  CHECK(unconsumed(&a.link.q[CORE_LINK_TO_CHIP]) >= 1 && unconsumed(&a.link.q[CORE_LINK_TO_CPU]) >= 1);
  Stream st; memset(&st, 0, sizeof st); stream_open(&st, 0);
  CHECK(core_sched_saveload(&a.s, &st.info) && st.mem.size > 0);
  static Tape ta, tb; memset(&ta, 0, sizeof ta); memset(&tb, 0, sizeof tb);
  a.link.tap = tape_tap; a.link.tap_ctx = &ta;                             /* every entry appended after the save */
  CoreLinkAck la; drive(&a, 9, 40, &la);

  Rig b; rig_init(&b);
  stream_open(&st, 1);
  CHECK(core_sched_saveload(&b.s, &st.info) && st.mem.pos == st.mem.size);   /* the walk restores the members' clocks, the chip, the link */
  CHECK(unconsumed(&b.link.q[CORE_LINK_TO_CHIP]) >= 1 && unconsumed(&b.link.q[CORE_LINK_TO_CPU]) >= 1);   /* the unconsumed entries came back with the state */
  b.link.tap = tape_tap; b.link.tap_ctx = &tb;
  CoreLinkAck lb; drive(&b, 9, 40, &lb);
  /* the same following log: every entry appended after the save, in all three streams, and the chip's and the cpu's state */
  for (unsigned d = 0; d < CORE_LINK_QUEUES; d++) {
    CHECK(ta.n[d] == tb.n[d] && ta.n[d] > 0);
    for (unsigned i = 0; i < ta.n[d] && i < tb.n[d]; i++) CHECK(!memcmp(&ta.e[d][i], &tb.e[d][i], sizeof ta.e[d][i]));
  }
  CHECK(a.chip.ctl == b.chip.ctl && !memcmp(a.chip.shared, b.chip.shared, sizeof a.chip.shared) && !memcmp(a.cpu.out, b.cpu.out, sizeof a.cpu.out));
  CHECK(la.end == lb.end && la.horizon == lb.horizon && a.link.horizon == b.link.horizon);
  CHECK(a.chip.calls == b.chip.calls && core_sched_recompute(&a.s) == core_sched_recompute(&b.s));
  rig_free(&a); rig_free(&b);
}

int main(void) {
  test_exchange(); test_level(); test_ack(); test_horizon(); test_ports_only(); test_cut(); test_saveload();
  if (g_fail) { fprintf(stderr, "core link: %d failures\n", g_fail); return 1; }
  printf("core link: ok\n"); return 0;
}
