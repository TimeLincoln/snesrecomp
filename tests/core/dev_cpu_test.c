#define _POSIX_C_SOURCE 200809L
/* The shared device-CPU component (core_dev_cpu.h) on a synthetic device: the recording bus (order of record, hook and access; MEMSEL as each cycle starts;
 * the list's end), decode-ahead validation, the step-row unit and its pieces, and the catch-up loop (feed, frontier, buffer-full trim). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_dev_cpu.h"

static int g_fail, g_handler;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void count_fail(const char *m) { (void)m; g_handler++; }

/* ---- the recording bus ---- */
static char g_order[256]; static unsigned g_nord;
static uint8_t io_read(void *ctx, uint32_t a) { (void)ctx; g_order[g_nord++] = 'R'; return (uint8_t)a; }
static void io_write(void *ctx, uint32_t a, uint8_t v) { (void)ctx; (void)a; (void)v; g_order[g_nord++] = 'W'; }
static void hook(void *owner, unsigned k, uint8_t type) { (void)owner; g_order[g_nord++] = type == CORE_ACC_IDLE ? 'i' : (char)('0' + k); }
static void test_rec(void) {
  CoreBus io = { NULL, io_read, io_write, NULL };
  CoreDevRec r; memset(&r, 0, sizeof r);
  int fast = 0;
  r.io = &io; r.fast = &fast; r.hook = hook;
  CHECK(core_dev_rec_read(&r, 0x12345678u) == 0x78);   /* the address is 24-bit */
  fast = 1;
  core_dev_rec_write(&r, 0x7e0010u, 5);
  core_dev_rec_idle(&r);   /* no hook for internal cycles unless asked */
  CHECK(r.n == 3);
  CHECK(r.cyc[0].type == CORE_ACC_READ && r.cyc[0].addr == 0x345678u && r.cyc[0].fast == 0);
  CHECK(r.cyc[1].type == CORE_ACC_WRITE && r.cyc[1].addr == 0x7e0010u && r.cyc[1].fast == 1);
  CHECK(r.cyc[2].type == CORE_ACC_IDLE);
  CHECK(!strncmp(g_order, "0R1W", 4) && g_nord == 4);   /* recorded, hook, then the access */
  r.hook_idle = 1; g_nord = 0;
  core_dev_rec_idle(&r);
  CHECK(g_nord == 1 && g_order[0] == 'i');
  for (unsigned i = 0; i < 100; i++) core_dev_rec_idle(&r);
  CHECK(r.n == CORE_DEV_REC_MAX);   /* not counted past the list's end */
}
static void test_pred(void) {
  CoreBus io = { NULL, io_read, io_write, NULL };
  CoreDevRec r; memset(&r, 0, sizeof r); r.io = &io;
  core_dev_rec_read(&r, 0x8000); core_dev_rec_idle(&r); core_dev_rec_write(&r, 0x10, 1);
  CoreDevPred p[3] = { { CORE_ACC_READ, 1, 0, 0x8000 }, { CORE_ACC_IDLE, 0, 0, 0x1234 }, { CORE_ACC_WRITE, 0, 0, 0x10 } };
  CHECK(core_dev_rec_matches(&r, p, 3));   /* an internal cycle's address is not compared */
  CHECK(core_dev_rec_first_diff(&r, p, 3) == 3);
  p[2].addr = 0x11;
  CHECK(!core_dev_rec_matches(&r, p, 3));
  CHECK(core_dev_rec_first_diff(&r, p, 3) == 2);
  CHECK(!core_dev_rec_matches(&r, p, 2));
}
/* ---- the step-row unit ---- */
static void test_unit(void) {
  CoreDevPred p[3] = { { CORE_ACC_READ, 0, 0, 0x100 }, { CORE_ACC_IDLE, 0, 0, 0 }, { CORE_ACC_WRITE, 0, 0, 0x200 } };
  const uint32_t len[3] = { 4, 6, 8 };
  static const CoreDevStepRows rows = { QM_ANY_EVENT, 0u, QM_EDGE_MEMBER_END, 0u };
  QmUnitOps ops; core_dev_unit_ops_init(&ops);
  CHECK(ops.piece && ops.edges);
  static CoreDevUnit u; static QmParticipant part;
  core_dev_unit_build_steps(&u, &ops, QM_UNIT_INSN, QM_PART_SA1, 1000, &part, QM_SHAPE_INSN, 7, 0, p, len, 3, &rows);
  CHECK(u.ncyc == 3 && u.nedge == 3);
  CHECK(u.edge[0].offset == 0 && u.edge[0].cut_mask == QM_ANY_EVENT && u.edge[0].flags == QM_EDGE_MEMBER_END);
  CHECK(u.edge[1].offset == 4 && u.edge[1].cut_mask == 0 && u.edge[2].offset == 10 && u.edge[2].cut_mask == 0);
  CHECK(u.cyc[2].len == 8 && u.cyc[2].addr == 0x200);
  unsigned n = 0; const QmEdge *e = ops.edges(&u.insn.unit, &n);
  CHECK(e == u.edge && n == 3);
  CoreDevUnit z;
  core_dev_unit_build_steps(&z, &ops, QM_UNIT_INSN, QM_PART_SA1, 0, &part, QM_SHAPE_INSN, 0, 0, p, len, 0, &rows);
  CHECK(z.nedge == 1 && z.edge[0].cut_mask == QM_ANY_EVENT);   /* a unit without cycles still has its start row */
}
/* ---- the catch-up loop: a device that makes 10-clock steps, a cost buffer of 3 cycles that a feed fills ---- */
typedef struct Dev { uint64_t clock, frontier, fed_to; unsigned held, steps; int cap_reached; } Dev;
static int d_feed(void *d, uint64_t target) { Dev *v = d; unsigned want = (unsigned)((target - v->fed_to) / 5); if (want > 3 - v->held) { v->held = 3; v->fed_to += 15; return 1; } v->held += want; v->fed_to = target; return 0; }
static uint64_t d_front(void *d) { return ((Dev *)d)->frontier; }
static uint64_t d_clock(void *d) { return ((Dev *)d)->clock; }
static int d_step(void *d, uint64_t limit) { Dev *v = d; if (v->clock + 10 > limit) return 0; v->clock += 10; v->steps++; return 1; }
static int d_last(void *d, uint64_t *s) { Dev *v = d; if (!v->held) return 0; *s = v->fed_to; return 1; }
static unsigned d_held(void *d) { return ((Dev *)d)->held; }
static void d_trim(void *d) { ((Dev *)d)->held = 0; }
static void test_run_to(void) {
  static const CoreDevCpuOps ops = { "buffer full", d_feed, d_front, d_clock, d_step, d_last, d_held, d_trim };
  Dev v = { 0, 100, 0, 0, 0, 0 };
  core_dev_cpu_run_to(&v, &ops, 40);
  CHECK(v.clock == 40 && v.steps == 4);   /* whole steps to the target */
  v = (Dev){ 0, 25, 0, 0, 0, 0 };
  core_dev_cpu_run_to(&v, &ops, 100);
  CHECK(v.clock == 20);                    /* never past the frontier: whole steps that end by it */
  v = (Dev){ 0, 1000, 0, 0, 0, 0 };
  core_dev_cpu_run_to(&v, &ops, 100);      /* the buffer fills (limit = the last held cycle's start), trims, goes on */
  CHECK(v.clock == 100 && g_handler == 0);
}
int main(void) {
  core_set_fail_handler(count_fail);
  test_rec(); test_pred(); test_unit(); test_run_to();
  if (g_fail) { fprintf(stderr, "dev_cpu_test: %d failures\n", g_fail); return 1; }
  printf("dev_cpu_test ok\n");
  return 0;
}
