#define _POSIX_C_SOURCE 200809L
/* The clock of a bus access inside an instruction (core_scpu_access_clock; bus-wrapper.md Q1, user 2026-12-09): the step's start + the
 * cycles recorded so far + the halts publication places at an allowed edge at or before the point. A synthetic program reads a register
 * address and writes another; halts (HDMA line and refresh, lengths from the device's halt table) are swept across it. Each clock must
 * equal the published log's clock of that point (the core's own check build compares too: its fail handler is counted here), and equal
 * the clock without halts plus the halts that were published wholly before it. bsnes, fpga and mesence. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_scpu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail, g_core_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static void on_fail(const char *m) { if (g_core_fail++ < 3) fprintf(stderr, "  core_fail: %s\n", m); }

static const uint8_t k_prog[] = {
  0x18, 0xfb,                         /* 8000 CLC XCE */
  0xad, 0x37, 0x21,                   /* 8002 LDA $2137 (timed read, sample point 2) */
  0x8d, 0x40, 0x21,                   /* 8005 STA $2140 (timed write, its cycle start) */
  0xaf, 0x00, 0x00, 0x7e,             /* 8008 LDA $7E0000 */
  0x0e, 0x37, 0x21,                   /* 800C ASL $2137 (read-modify-write: two timed reads... one read, idle, two writes) */
  0xea,                               /* 800F NOP */
  0x4c, 0x02, 0x80                    /* 8010 JMP $8002 */
};
#define MAXC 256
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; uint64_t clk[MAXC]; unsigned n; uint64_t wstart, wend; unsigned nw; } Rig;
static uint8_t rd(void *ctx, uint32_t a) {
  Rig *r = ctx;
  if ((a & 0xffff) == 0x2137 && r->n < MAXC) r->clk[r->n++] = core_scpu_access_clock(&r->c, 2);
  return r->pb.mem[a & 0xffffff];
}
static void wr(void *ctx, uint32_t a, uint8_t v) {
  Rig *r = ctx;
  if (((a & 0xffff) == 0x2140 || (a & 0xffff) == 0x2137) && r->n < MAXC) r->clk[r->n++] = core_scpu_access_clock(&r->c, 0);
  if ((a & 0xffff) == 0x2140 && !r->nw++) { r->wstart = core_scpu_access_clock(&r->c, 0); r->wend = core_scpu_access_clock(&r->c, 6); }   /* the first STA $2140: its cycle's start and its bus access at the cycle's end */
  r->pb.mem[a & 0xffffff] = v;
}
static bool pk(void *ctx, uint32_t a, uint8_t *o) { Rig *r = ctx; *o = r->pb.mem[a & 0xffffff]; return true; }

static void rig_init(Rig *r, const ShapeModel *m) {
  memset(r, 0, sizeof *r);
  CoreBus unused; core_plain_bus_init(&r->pb, &unused); memcpy(r->pb.mem + 0x8000, k_prog, sizeof k_prog);
  r->bus = (CoreBus){ r, rd, wr, pk };
  CHECK(core_scpu_init(&r->c, &r->bus, m));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, 0x8000); r->c.cpu->sp = 0x1ff;
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

static void run(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  CHECK(m != NULL); if (!m) return;
  enum { STEPS = 24 };
  Rig base; rig_init(&base, m);
  for (unsigned i = 0; i < STEPS; i++) core_scpu_step(&base.s, &base.s.member[0], &base.c);
  CHECK(base.n > 8);
  unsigned shifted = 0;
  for (uint64_t due = 0; due < 260; due++) {
    Rig r; rig_init(&r, m);
    CoreHaltEvent h[2];
    core_halt_init(&h[0], QM_EVENT_HALT_HDMA, &r.c.part, due, 0, HALT_ROLE_HDMA_LINE, 8); core_sched_schedule(&r.s, &h[0].h.ev);
    core_halt_init(&h[1], QM_EVENT_HALT_REFRESH, &r.c.part, due + 53, 0, HALT_ROLE_REFRESH, 0); core_sched_schedule(&r.s, &h[1].h.ev);
    for (unsigned i = 0; i < STEPS; i++) core_scpu_step(&r.s, &r.s.member[0], &r.c);
    CHECK(r.n == base.n);
    unsigned bad = 0;
    for (unsigned k = 0; k < r.n && k < base.n; k++) {
      uint64_t before = 0;   /* halts published wholly at or before the clock */
      for (size_t i = 0; i < r.c.log.count; i++) {
        const QmEntry *e = &r.c.log.e[i];
        if (e->kind >= QM_EVENT_FIRST && e->start + e->length <= r.clk[k]) before += e->length;
      }
      if (r.clk[k] != base.clk[k] + before && bad++ < 2) fprintf(stderr, "  [%s] due %llu access %u: clock %llu, want %llu + %llu\n", model,
          (unsigned long long)due, k, (unsigned long long)r.clk[k], (unsigned long long)base.clk[k], (unsigned long long)before);
      if (r.clk[k] != base.clk[k]) shifted++;
    }
    CHECK(bad == 0);
    rig_free(&r);
  }
  CHECK(shifted > 0);
  rig_free(&base);
}

/* A write's bus access is the last thing its cycle does: bsnes write() runs step<N>() (whose end runs the refresh when hcounter has reached its position,
 * cpu/timing.cpp:52-62) and THEN bus.write (cpu/memory.cpp:60-80). A refresh due by the write cycle's end therefore lands before the write: the access clock at
 * the cycle's end (point 6, an $2140 write) is the end of the refresh; one due later leaves it at the cycle's end. The cycle's start is the clock at point 0. */
static void run_end(const char *model, int judged) {
  const ShapeModel *m = shape_model_find(model);
  CHECK(m != NULL); if (!m) return;
  unsigned in = 0, bad = 0;
  for (uint64_t due = 0; due < 260; due++) {
    Rig r; rig_init(&r, m);
    CoreHaltEvent h;
    core_halt_init(&h, QM_EVENT_HALT_REFRESH, &r.c.part, due, 0, HALT_ROLE_REFRESH, 0); core_sched_schedule(&r.s, &h.h.ev);
    for (unsigned i = 0; i < 12; i++) core_scpu_step(&r.s, &r.s.member[0], &r.c);
    uint64_t want = r.wstart + 6; int landed_here = 0;
    for (size_t i = 0; i < r.c.log.count; i++) {
      const QmEntry *e = &r.c.log.e[i];
      if (e->kind == QM_EVENT_HALT_REFRESH && e->start == r.wstart + 6 && due <= r.wstart + 6) { want = e->start + e->length; landed_here = 1; }
    }
    in += (unsigned)landed_here;
    if (r.wend != want) { if (bad++ < 3) fprintf(stderr, "  [%s] refresh due %llu: write access at %llu, want %llu (cycle %llu..%llu)\n", model, (unsigned long long)due, (unsigned long long)r.wend, (unsigned long long)want, (unsigned long long)r.wstart, (unsigned long long)r.wstart + 6); }
    rig_free(&r);
  }
  printf("  write at its cycle's end (%s): %u refreshes landed in the write's cycle, %u wrong\n", model, in, bad);
  if (judged) { CHECK(in > 0); CHECK(bad == 0); }
}

int main(void) {
  shape_models_register_builtins();
  core_set_fail_handler(on_fail);
  run("bsnes"); run("fpga"); run("mesence");
  run_end("bsnes", 1); run_end("fpga", 0); run_end("mesence", 0);
  CHECK(g_core_fail == 0);   /* the check build's comparison with the published log */
  CHECK(core_events_unshaped() == 0);
  if (g_fail) { fprintf(stderr, "core access clock: %d failures\n", g_fail); return 1; }
  printf("core access clock: ok\n"); return 0;
}
