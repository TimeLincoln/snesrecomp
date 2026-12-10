#define _POSIX_C_SOURCE 200809L
/* An interrupt whose due time lies inside a general DMA, against the sample point of the instruction the DMA lands in (spec 6: execution model, per model).
 *   bsnes    CPU::lastCycle() (sfc/cpu/irq.cpp:89-94, called by the opcode before its last access) samples at the START of the last cycle; the DMA runs in dmaEdge()
 *            INSIDE that access (cpu/memory.cpp read(): dmaEdge, then the cycle's own steps; cpu/timing.cpp:161-201, dma.cpp:16-22), so after the sample. The
 *            interrupt that becomes due during the DMA is taken only after the NEXT instruction (gate fzero field 123: the reference pushes PC = $D23B, one
 *            instruction after the DMA's).
 * Judged: (bsnes, bsnes). Program: CLI, H-IRQ at HTIME, LDA #n STA $420B, LDY #1 (the DMA lands at the start of its last cycle: $420B only sets dmaPending, the DMA runs at the dmaEdge of the
 * second cycle after the write), LDX #0. Judged: an IRQ due inside the DMA, 16 clocks from either end. bsnes must run LDX (read of its operand) before any stack push;
 * the other models are held (counts printed). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"
#include "core_scpu.h"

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

#define LDX_PC 0x8000u
static unsigned s_ldx;   /* address of the LDX opcode */
static void build(Asm *a, uint16_t htime) {
  memset(a, 0, sizeof *a);
  e1(a, 0x18); e1(a, 0xfb);
  sta(a, 0x00, 0x4300); sta(a, 0x00, 0x4301); sta(a, 0x00, 0x4302); sta(a, 0x86, 0x4303); sta(a, 0x00, 0x4304); sta(a, 0x40, 0x4305); sta(a, 0x00, 0x4306);
  sta(a, (uint8_t)htime, 0x4207); sta(a, (uint8_t)(htime >> 8), 0x4208); sta(a, 0x10, 0x4200);
  e1(a, 0x58);                         /* CLI */
  e2(a, 0xa9, 0x01); e3(a, 0x8d, 0x420b);
  e2(a, 0xa0, 0x01);                   /* LDY #1 */
  s_ldx = LDX_PC + a->n;
  e2(a, 0xa2, 0x00);                   /* LDX #0 */
  for (int i = 0; i < 8; i++) e1(a, 0xea);
  e2(a, 0x80, 0xfe);
}

/* 1 judged and entered the handler before LDX ran; 0 judged and LDX first; -1 not judged */
static int judge(const char *exec, const char *cost, uint16_t htime) {
  Asm a; build(&a, htime);
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a);
  rig_run(r, 3000);
  const CoreLog *l = &r->c->log;
  size_t d0 = (size_t)-1, d1 = 0;
  for (size_t i = 0; i < l->count; i++) if (l->e[i].kind == QM_UNIT_DMA_GENERAL) { if (d0 == (size_t)-1) d0 = i; d1 = i; }
  int res = -1;
  if (d0 != (size_t)-1) {
    const uint64_t g0 = l->e[d0].start, g1 = l->e[d1].start + l->e[d1].length;
    int in = 0;
    for (unsigned i = 0; i < r->nrec; i++) if (r->rec[i].kind == QM_EVENT_IRQ && r->rec[i].due >= g0 + 16 && r->rec[i].due + 16 <= g1) in = 1;
    if (in) {
      for (size_t i = d1 + 1; i < l->count && res < 0; i++) {
        const QmEntry *e = &l->e[i];
        if (e->kind != QM_UNIT_INSN) continue;
        if (e->reserved == CORE_ACC_READ && (e->arg & 0xffffff) == s_ldx + 1) res = 0;
        else if (e->reserved == CORE_ACC_WRITE && (e->arg & 0xffff) >= 0x100 && (e->arg & 0xffff) < 0x200) res = 1;
      }
    }
  }
  rig_free(r); free(r);
  return res;
}

int main(void) {
  shape_models_register_builtins();
  for (unsigned e = 0; e < 3; e++) for (unsigned co = 0; co < 3; co++) {
    unsigned judged = 0, taken_early = 0;
    for (uint16_t h = 0; h < 340; h += 2) { int j = judge(k_models[e], k_models[co], h); if (j >= 0) { judged++; taken_early += (unsigned)j; } }
    printf("  interrupt due inside a DMA (%s, %s): %u judged, %u taken before the next instruction\n", k_models[e], k_models[co], judged, taken_early);
    if (e == 0 && co == 0) { CHECK(judged > 0); CHECK(taken_early == 0); }   /* the interrupt sample rows of a mixed pair come from its cost model (shape65.c:349): not judged here */
  }
  if (g_fail) { fprintf(stderr, "dma sample order: %d failures\n", g_fail); return 1; }
  printf("dma sample order: ok\n");
  return 0;
}
