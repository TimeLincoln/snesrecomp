#define _POSIX_C_SOURCE 200809L
/* The bsnes execution model's S-CPU / PPU-facing points against bsnes v115 (designs/exec-inventory.md section 2, the ranked WRONG VALUE /
 * MISSING items; reference ~/Projects/reference/bsnes-v115 only, behavior references, nothing copied). Every point is execution model
 * (spec 6.2): it is read from the run's EXECUTION model, so a mixed pair (execution model X, cost model Y) takes X's point. Each section runs
 * every pair: (bsnes, bsnes), the mixed pairs with bsnes as execution model, and the mesence / fpga execution models (their own values
 * unchanged; in a mixed pair they follow their execution model too).
 *
 * nmi_seen  the vblank NMI. bsnes v115 sfc/cpu/timing.cpp:11-16 stepOnce polls at every hcounter = 2 mod 4; cpu/irq.cpp:7-17 nmiPoll: the hc 2
 *           poll of line vdisp raises nmiLine and nmiHold, the hc 6 poll lowers nmiHold and (NMI enabled) sets nmiTransition; lastCycle()
 *           (irq.cpp:89-94) at the START of the last cycle takes it: seen at line start + 6 (taken when 6 <= the last cycle's start).
 *           mesence 6 (SetNmiFlag(1) at hClock 6), fpga 5 (facts/dma-fpga-sim.md: the flag 5 after VBLANK). Checked: the board's NMI event
 *           due per pair, and the instruction it is taken after: a loop of LDA abs (4 x 8 clocks), the entry follows the first LDA whose
 *           last cycle starts at or after due - sample, sample = the pair's cut-rule sample offset (still the cost model's until step (b):
 *           bsnes / mesence 0, fpga -1); swept over 16 alignments so the last cycle starts at every even clock of the line, incl. 6..11. */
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

typedef struct Asm { uint8_t b[0x800]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }

enum { EV_MAX = 4096, STEP_MAX = 1 << 16 };
typedef struct Rec { QmKind kind; uint64_t due; } Rec;
typedef struct Step { uint64_t start, end; uint32_t pc; uint8_t op; } Step;
typedef struct Rig {
  const ShapeModel *em, *cm;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreSched s;
  uint8_t *rom;
  Rec rec[EV_MAX]; unsigned nrec;
  Step *st; unsigned nst;
} Rig;
static void tap(void *ctx, QmKind kind, uint64_t due) { Rig *r = ctx; if (r->nrec < EV_MAX) r->rec[r->nrec++] = (Rec){ kind, due }; }

/* ROM (LoROM, slow): main at $8000, NMI handler at $9000 (native $FFEA), IRQ handler at $9100 ($FFEE) */
static void rig_init(Rig *r, const char *exec, const char *cost, const Asm *main_code, const Asm *nmi, const Asm *irq) {
  memset(r, 0, sizeof *r);
  r->em = shape_model_find(exec); r->cm = shape_model_find(cost);
  r->rom = calloc(0x10000, 1);
  memcpy(r->rom, main_code->b, main_code->n);
  if (nmi) memcpy(r->rom + 0x1000, nmi->b, nmi->n);
  if (irq) memcpy(r->rom + 0x1100, irq->b, irq->n);
  r->rom[0x7fea] = 0x00; r->rom[0x7feb] = 0x90; r->rom[0x7fee] = 0x00; r->rom[0x7fef] = 0x91;
  r->b = calloc(1, sizeof *r->b); r->c = calloc(1, sizeof *r->c); r->p = calloc(1, sizeof *r->p);
  r->st = calloc(STEP_MAX, sizeof *r->st);
  CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  CHECK(core_scpu_init_pair(r->c, &r->b->bus, r->em, r->cm)); CHECK(core_ppu_init(r->p, r->cm));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  r->b->tap = tap; r->b->tap_ctx = r;
  core_board_attach_sched(r->b, &r->s);
  core_scpu_set_pc(r->c, 0x008000); r->c->cpu->sp = 0x1ff;
}
static void rig_run(Rig *r, uint64_t until) {
  while (core_log_clock(&r->c->log) < until) {
    Step *x = r->nst < STEP_MAX ? &r->st[r->nst++] : NULL;
    const uint32_t pc = ((uint32_t)r->c->cpu->k << 16) | r->c->cpu->pc;
    if (x) { x->start = core_log_clock(&r->c->log); x->pc = pc; x->op = pc >= 0x8000 && pc < 0x10000 ? r->rom[pc - 0x8000] : 0; }
    core_scpu_step(&r->s, &r->s.member[0], r->c);
    if (x) x->end = core_log_clock(&r->c->log);
  }
}
static void rig_free(Rig *r) {
  core_scpu_free(r->c); core_ppu_free(r->p); core_board_free(r->b); free(r->c); free(r->p); free(r->b); free(r->rom); free(r->st);
}
/* the start of line v at or after `from` */
static uint64_t line_start(const Rig *r, uint64_t from, uint32_t v) {
  CoreBeam b; uint64_t t = from;
  for (;;) { core_ppu_beam_at(r->p, t, &b); if (b.v == v && b.line_start >= from) return b.line_start; t = b.line_start + b.line_len; }
}
/* the cut rules' interrupt sample offset (cost model until step (b)): clocks after the last cycle's start */
static int nmi_sample(const ShapeModel *cm) { return !strcmp(cm->name, "fpga") ? -1 : 0; }

/* ---- nmi_seen ---- */
static int nmi_seen_want(const char *exec) { return !strcmp(exec, "fpga") ? 5 : 6; }
static unsigned s_win_hits;   /* bsnes execution model: cases whose deciding last start fell in 6..11 */
static void test_nmi_seen(const char *exec, const char *cost, unsigned align) {
  Asm a = { { 0 }, 0 }, n = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb); e2(&a, 0xa9, 0x80); e3(&a, 0x8d, 0x4200);   /* CLC XCE LDA #$80 STA $4200 */
  for (unsigned i = 0; i < align; i++) e1(&a, 0xea);                       /* NOP x align (14 clocks each) */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  for (unsigned i = 0; i < 60; i++) e3(&a, 0xad, 0x0000);                  /* LDA $0000 (fetch, 2 operands, WRAM read: 4 x 8) */
  e3(&a, 0x4c, loop);                                                      /* JMP loop */
  e1(&n, 0x40);                                                            /* RTI */
  Rig *r = calloc(1, sizeof *r); rig_init(r, exec, cost, &a, &n, NULL);
  rig_run(r, 2ull * 262 * 1364 + 4000);
  const uint32_t vdisp = core_ppu_vdisp(r->p);
  const int want = nmi_seen_want(exec), samp = nmi_sample(r->cm);
  uint64_t v = 0;
  for (unsigned f = 0; f < 2; f++) {
    v = line_start(r, v + 1, vdisp);
    const uint64_t due = v + (uint64_t)want;
    const Rec *nr = NULL;
    for (unsigned i = 0; i < r->nrec && !nr; i++) if (r->rec[i].kind == QM_EVENT_NMI && r->rec[i].due >= v && r->rec[i].due < v + 1364) nr = &r->rec[i];
    CHECK(nr != NULL);
    if (nr && nr->due != due) { fprintf(stderr, "  nmi_seen (%s, %s) align %u field %u: NMI due line + %lld, want + %d\n", exec, cost, align, f,
                                        (long long)(nr->due - v), want); g_fail++; }
    /* the entry: the first step whose PC was the handler's after a step that started in main; L = the step before it */
    unsigned e = 0;
    for (unsigned i = 1; i < r->nst && !e; i++) if (r->st[i].start >= v && r->st[i].pc == 0x9000 && r->st[i - 1].pc != 0x9000 && r->st[i - 1].pc != 0x9001) e = i - 1;
    if (!e || e < 2) { CHECK(e >= 2); continue; }
    const Step *L = &r->st[e - 1], *P = &r->st[e - 2];
    if (L->op != 0xad || P->op != 0xad || L->end - L->start != 32 || P->end - P->start != 32) continue;   /* a refresh or another opcode: not judged */
    const int64_t ls = (int64_t)(L->end - 8 - v), ps = (int64_t)(P->end - 8 - v);
    const int ok = ls + samp >= want && ps + samp < want;
    if (!ok) { fprintf(stderr, "  nmi_seen (%s, %s) align %u field %u: taken after the LDA whose last cycle starts at line + %lld (previous + %lld); want the first at >= %d\n",
                       exec, cost, align, f, (long long)ls, (long long)ps, want - samp); g_fail++; }
    if (!strcmp(exec, "bsnes") && ls >= 6 && ls < 12) s_win_hits++;

  }
  rig_free(r); free(r);
}

int main(int argc, char **argv) {
  const char *only = argc > 1 ? argv[1] : NULL;
  shape_models_register_builtins();
  if (!only || !strcmp(only, "nmi_seen")) {
    for (unsigned e = 0; e < 3; e++) for (unsigned c = 0; c < 3; c++) for (unsigned al = 0; al < 16; al++) test_nmi_seen(k_models[e], k_models[c], al);
    if (!s_win_hits) { fprintf(stderr, "  nmi_seen: no bsnes case decided by a last start at line + 6..11\n"); g_fail++; }
    printf("nmi_seen: %u bsnes cases decided in the 6..11 window\n", s_win_hits);
  }
  if (g_fail) { printf("core bsnes_exec: %d FAILURES\n", g_fail); return 1; }
  printf("core bsnes_exec: ok\n");
  return 0;
}
