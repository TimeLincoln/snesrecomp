#define _POSIX_C_SOURCE 200809L
/* A line's DRAM refresh against a general DMA that lands at the same cycle (spec 6: execution model, per model).
 *   bsnes    the refresh runs inside CPU::step() of the access in progress (sfc/cpu/timing.cpp:52-62, memory.cpp read()); a DMA runs only at the dmaEdge()
 *            at the start of a cycle (timing.cpp:161-201, memory.cpp read/write/idle), and the $420B write only sets dmaPending: the DMA runs at the
 *            dmaEdge of the cycle after the first one that follows the write. A refresh whose point lies inside that first cycle (due after the write,
 *            at or before the DMA's landing) is therefore part of that cycle and comes BEFORE the DMA; the DMA is not stretched by it. Probe: the
 *            reference trace of LDA #1 STA $420B BRA (refs/bsnes-probes): the cycle after the write is 48 clocks (8 + the refresh), the DMA's 32 follow.
 * Checked (every pair of bsnes / mesence / fpga, the program swept across the refresh's phase): every refresh due after the $420B request and at or before the
 * DMA's start lands before the DMA's first piece (its entry starts before it), under an execution model that counts the refresh into its cycle (bsnes).
 * The other execution models are held: their landings are not judged here (counts printed). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"
#include "core_scpu.h"
#include "shapes/dma_shape.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static const char *const k_models[3] = { "bsnes", "mesence", "fpga" };

typedef struct Asm { uint8_t b[0x400]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t adr) { e2(a, 0xa9, v); e3(a, 0x8d, adr); }

enum { EV_MAX = 1 << 12 };
typedef struct Rec { QmKind kind; uint64_t due; } Rec;
typedef struct Rig {
  const ShapeModel *em, *cm;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreSched s;
  uint8_t *rom; Rec rec[EV_MAX]; unsigned nrec;
} Rig;
static void tap(void *ctx, QmKind kind, uint64_t due) { Rig *r = ctx; if (r->nrec < EV_MAX) r->rec[r->nrec++] = (Rec){ kind, due }; }
static void rig_init(Rig *r, const char *exec, const char *cost, const Asm *code) {
  memset(r, 0, sizeof *r);
  r->em = shape_model_find(exec); r->cm = shape_model_find(cost);
  r->rom = calloc(0x10000, 1);
  memcpy(r->rom, code->b, code->n);
  r->rom[0x7fea] = 0x00; r->rom[0x7feb] = 0x90; r->rom[0x7fee] = 0x00; r->rom[0x7fef] = 0x91; r->rom[0x1000] = 0x40; r->rom[0x1100] = 0x40;
  r->b = calloc(1, sizeof *r->b); r->c = calloc(1, sizeof *r->c); r->p = calloc(1, sizeof *r->p);
  CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  CHECK(core_scpu_init_pair(r->c, &r->b->bus, r->em, r->cm)); CHECK(core_ppu_init(r->p, r->cm));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  r->b->tap = tap; r->b->tap_ctx = r;
  core_board_attach_sched(r->b, &r->s);
  core_scpu_set_pc(r->c, 0x008000); r->c->cpu->sp = 0x1ff;
}
static void rig_run(Rig *r, uint64_t until) { while (core_log_clock(&r->c->log) < until) core_scpu_step(&r->s, &r->s.member[0], r->c); }
static void rig_free(Rig *r) { core_scpu_free(r->c); core_ppu_free(r->p); core_board_free(r->b); free(r->c); free(r->p); free(r->b); free(r->rom); }

/* CLC XCE; the channel-0 registers (one byte to $2100); n NOPs and j LDA #0; LDA #1 STA $420B; BRA * */
static void build(Asm *a, unsigned n, unsigned j) {
  memset(a, 0, sizeof *a);
  e1(a, 0x18); e1(a, 0xfb);
  sta(a, 0x00, 0x4300); sta(a, 0x00, 0x4301); sta(a, 0x00, 0x4302); sta(a, 0x86, 0x4303); sta(a, 0x00, 0x4304); sta(a, 0x01, 0x4305); sta(a, 0x00, 0x4306);
  for (unsigned i = 0; i < j; i++) e2(a, 0xa9, 0x00);
  for (unsigned i = 0; i < n; i++) e1(a, 0xea);
  sta(a, 0x01, 0x420b);
  e1(a, 0xea); e1(a, 0xea);
  e2(a, 0x80, 0xfe);
  a->b[0x600 - 0x0] = 0;   /* the DMA's source ($8600 is in the ROM image: zeros) */
}

/* returns 1 if judged: a refresh due after the request and at or before the DMA's first piece; *bad set when it lands at or after that piece */
static int judge(const char *exec, const char *cost, unsigned n, unsigned j, int *bad) {
  Asm a; build(&a, n, j);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a);
  rig_run(r, 4000);
  uint64_t w = UINT64_MAX, g0 = UINT64_MAX;
  for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_HALT_DMA) { w = r->rec[i].due; break; }
  const CoreLog *l = &r->c->log;
  for (size_t i = 0; i < l->count; i++) if (l->e[i].kind == QM_UNIT_DMA_GENERAL) { g0 = l->e[i].start; break; }
  int judged = 0;
  if (w != UINT64_MAX && g0 != UINT64_MAX)
    for (size_t i = 0; i < l->count; i++) {
      const QmEntry *e = &l->e[i];
      if (e->kind != QM_EVENT_HALT_REFRESH) continue;
      uint64_t due = UINT64_MAX;
      for (unsigned k = 0; k < r->nrec; k++) if (r->rec[k].kind == QM_EVENT_HALT_REFRESH && r->rec[k].due <= e->start && (due == UINT64_MAX || r->rec[k].due > due)) due = r->rec[k].due;
      if (due == UINT64_MAX || due <= w || due > g0) continue;
      judged = 1;
      if (e->start >= g0) { *bad = 1; if (getenv("DRO_V")) fprintf(stderr, "  (%s, %s) n=%u j=%u: refresh due %llu starts %llu, DMA piece starts %llu\n", exec, cost, n, j, (unsigned long long)due, (unsigned long long)e->start, (unsigned long long)g0); }
    }
  rig_free(r); free(r);
  return judged;
}

int main(void) {
  shape_models_register_builtins();
  for (unsigned e = 0; e < 3; e++) for (unsigned co = 0; co < 3; co++) {
    unsigned judged = 0, bad = 0;
    for (unsigned n = 0; n < 48; n++) for (unsigned j = 0; j < 8; j++) {
      int b = 0; judged += (unsigned)judge(k_models[e], k_models[co], n, j, &b); bad += (unsigned)b;
    }
    printf("  refresh before the DMA (%s, %s): %u judged, %u after it\n", k_models[e], k_models[co], judged, bad);
    if (e == 0) { CHECK(judged > 0); CHECK(bad == 0); }
  }
  if (g_fail) { fprintf(stderr, "dma refresh order: %d failures\n", g_fail); return 1; }
  printf("dma refresh order: ok\n");
  return 0;
}
