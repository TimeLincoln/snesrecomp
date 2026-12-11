#define _POSIX_C_SOURCE 200809L
/* Save states of the new core (bus-wrapper.md step 7): the scheduler's generic walk (core_sched_saveload) over the S-CPU (+ the board's block),
 * the PPU and the APU on its link. Round trip: rig A runs a synthetic program (NMI, auto-joypad, a general DMA each frame, HDMA every line, the
 * math unit, APU port reads) to a save point, saves, and runs on to a fixed end; rig B is built fresh, loads the state and runs to the same end.
 * Everything after the save point must agree: the S-CPU's log entries (start, length, kind), WRAM, CGRAM and VRAM, the CPU's registers and the
 * APU's RAM. Save points: mid-frame; a general DMA pending (between the $420B write and its start); mid-HDMA (channels live, a line halt pending).
 * bsnes, fpga, mesence. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"
#include "core_apu.h"
#include "core_save.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }

enum { EV_MAX = 4096 };
typedef struct Rec { QmKind kind; uint64_t due; } Rec;
typedef struct Rig {
  const ShapeModel *m; ShapeRef ref; const DevTable *ev;
  CoreBoard *b; CoreScpu *c; CorePpu *p; CoreSched s;
  uint8_t *rom;
  Rec rec[EV_MAX]; unsigned nrec;
} Rig;
static void tap(void *ctx, QmKind kind, uint64_t due) { Rig *r = ctx; if (r->nrec < EV_MAX) r->rec[r->nrec++] = (Rec){ kind, due }; }

/* ROM: main at $8000, NMI handler at $9000 (native vector $FFEA), IRQ handler at $9100 ($FFEE) */
static void rig_init(Rig *r, const char *model, const Asm *main_code, const Asm *nmi, const Asm *irq) {
  memset(r, 0, sizeof *r);
  r->m = shape_model_find(model); r->ref = shape_ref_parse(r->m->name, SHAPE_REF_BSNES); r->ev = scpu_event_table_model(r->ref);
  r->rom = calloc(0x10000, 1);
  memcpy(r->rom, main_code->b, main_code->n);
  if (nmi) memcpy(r->rom + 0x1000, nmi->b, nmi->n);
  if (irq) memcpy(r->rom + 0x1100, irq->b, irq->n);
  r->rom[0x7fea] = 0x00; r->rom[0x7feb] = 0x90; r->rom[0x7fee] = 0x00; r->rom[0x7fef] = 0x91;
  r->b = calloc(1, sizeof *r->b); r->c = calloc(1, sizeof *r->c); r->p = calloc(1, sizeof *r->p);
  CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  CHECK(core_scpu_init(r->c, &r->b->bus, r->m)); CHECK(core_ppu_init(r->p, r->m));
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  r->b->tap = tap; r->b->tap_ctx = r;
  core_board_attach_sched(r->b, &r->s);
  core_scpu_set_pc(r->c, 0x008000); r->c->cpu->sp = 0x1ff;
}
static void rig_run(Rig *r, uint64_t until) { while (core_log_clock(&r->c->log) < until) core_scpu_step(&r->s, &r->s.member[0], r->c); }
static void rig_free(Rig *r) {
  core_scpu_free(r->c); core_ppu_free(r->p); core_board_free(r->b); free(r->c); free(r->p); free(r->b); free(r->rom);
}

typedef struct Buf { SaveLoadInfo sli; uint8_t *p; size_t n, cap, pos; } Buf;
static void buf_func(SaveLoadInfo *s, void *d, size_t n) {
  Buf *b = (Buf *)s;
  if (s->loading) { if (b->pos + n <= b->n) memcpy(d, b->p + b->pos, n); else g_fail++; b->pos += n; return; }
  if (b->n + n > b->cap) { b->cap = (b->n + n) * 2; b->p = realloc(b->p, b->cap); }
  memcpy(b->p + b->n, d, n); b->n += n;
}

static void program(Asm *a) {
  e1(a, 0x18); e1(a, 0xfb);
  static const struct { uint16_t reg; uint8_t v; } k_w[] = {
    { 0x4300, 0x00 }, { 0x4301, 0x80 }, { 0x4304, 0x00 },
    { 0x4310, 0x02 }, { 0x4311, 0x22 }, { 0x4312, 0x00 }, { 0x4313, 0x88 }, { 0x4314, 0x00 },
    { 0x4202, 0x9b }, { 0x4200, 0x81 } };
  for (unsigned i = 0; i < sizeof k_w / sizeof k_w[0]; i++) { e2(a, 0xa9, k_w[i].v); e3(a, 0x8d, k_w[i].reg); }
  const uint16_t loop = (uint16_t)(0x8000 + a->n);
  e3(a, 0xad, 0x4212); e2(a, 0x10, 0xfb);   /* V-blank */
  e2(a, 0xa9, 0x02); e3(a, 0x8d, 0x420c);    /* HDMA on in V-blank (an HDMA landing before an I/O access in one instruction: a known limit, bus-wrapper.md) */
  e3(a, 0xad, 0x4212); e2(a, 0x30, 0xfb);   /* the display */
  static const struct { uint16_t reg; uint8_t v; } k_d[] = {
    { 0x2181, 0x00 }, { 0x2182, 0x40 }, { 0x2183, 0x00 }, { 0x4302, 0x00 }, { 0x4303, 0xa0 }, { 0x4305, 0x58 }, { 0x4306, 0x02 }, { 0x420b, 0x01 } };
  for (unsigned i = 0; i < sizeof k_d / sizeof k_d[0]; i++) { e2(a, 0xa9, k_d[i].v); e3(a, 0x8d, k_d[i].reg); }
  e2(a, 0xa9, 0xd5); e3(a, 0x8d, 0x4203); e1(a, 0xea); e3(a, 0xad, 0x4216); e3(a, 0x8d, 0x1300);
  e3(a, 0xad, 0x2140); e3(a, 0x8d, 0x1301); e3(a, 0xad, 0x4218); e3(a, 0x8d, 0x1302);
  e3(a, 0xee, 0x1100);
  e1(a, 0x4c); e1(a, (uint8_t)loop); e1(a, (uint8_t)(loop >> 8));
}
static Rig *make(const char *model, CoreApu **apo) {
  Asm a = { { 0 }, 0 }; program(&a);
  Asm nmi = { { 0 }, 0 }; e3(&nmi, 0xee, 0x1200); e3(&nmi, 0xad, 0x4210); e1(&nmi, 0x40);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, &nmi, NULL);
  r->rom[0x800] = 0xff; for (unsigned i = 1; i < 256; i++) r->rom[0x800 + i] = (uint8_t)(i * 13);
  for (unsigned i = 0; i < 0x258; i++) r->rom[0x2000 + i] = (uint8_t)(i * 3 + 7);
  core_board_free(r->b); CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p); r->b->tap = tap; r->b->tap_ctx = r;
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log);
  CoreApu *ap = calloc(1, sizeof *ap); CHECK(core_apu_init(ap, (DevRef)r->ref)); core_board_attach_apu(r->b, ap);
  CHECK(core_sched_add_linked(&r->s, &ap->part, &ap->log, &ap->link));
  core_board_attach_sched(r->b, &r->s);
  r->b->ports.live[0] = 0x8421;
  *apo = ap;
  return r;
}
static void drop(Rig *r, CoreApu *ap) { core_apu_free(ap); free(ap); rig_free(r); free(r); }
static int pending(const Rig *r, const QmEvent *ev) { for (unsigned i = 0; i < r->s.npend; i++) if (r->s.pend[i] == ev) return 1; return 0; }
static void step(Rig *r) { core_scpu_step(&r->s, &r->s.member[0], r->c); }

static const char *g_where = "";
static unsigned g_core_fails;
static Rig *g_rig; static const char *g_phase = "";
static void on_fail(const char *msg) {   /* a core failure leaves the machine unusable: report where and stop */
  g_core_fails++;
  fprintf(stderr, "  [%s, %s at %llu] core: %s\n", g_where, g_phase, g_rig ? (unsigned long long)core_log_clock(&g_rig->c->log) : 0ull, msg);
  fprintf(stderr, "core state: failures\n"); exit(1);
}
enum { AT_MIDFRAME, AT_DMA_PENDING, AT_HDMA };
static void round_trip(const char *model, int where) {
  static const char *const k_name[] = { "mid-frame", "DMA pending", "mid-HDMA" };
  char where_s[64]; snprintf(where_s, sizeof where_s, "%s %s", model, k_name[where]); g_where = where_s;
  const unsigned fails0 = g_core_fails;
  CoreApu *apa, *apb; Rig *A = make(model, &apa); g_rig = A; g_phase = "rig A";
  /* the save point */
  if (where == AT_MIDFRAME) rig_run(A, 420000);
  else if (where == AT_DMA_PENDING) { rig_run(A, 360000); while (!pending(A, &A->b->dma_ev.h.h.ev) && core_log_clock(&A->c->log) < 2000000) step(A); }
  else { rig_run(A, 450000); for (;;) { CoreBeam bm; core_ppu_beam_at(A->p, core_log_clock(&A->c->log), &bm); if ((bm.v > 40 && bm.v < 200 && (A->b->hdmaen & ~A->b->hdma_done & 2) && !pending(A, &A->b->dma_ev.h.h.ev)) || core_log_clock(&A->c->log) > 2000000) break; step(A); } }
  const int dma_pend = pending(A, &A->b->dma_ev.h.h.ev);
  CHECK(where != AT_DMA_PENDING || dma_pend);
  const uint64_t T0 = core_log_clock(&A->c->log);
  const size_t e0 = A->c->log.count;
  Buf bs; memset(&bs, 0, sizeof bs); bs.sli.func = buf_func; bs.sli.loading = false;
  CHECK(core_sched_saveload(&A->s, &bs.sli));
  const uint64_t T1 = T0 + 400000;
  rig_run(A, T1);
  Rig *B = make(model, &apb); g_rig = B; g_phase = "rig B after the load";
  bs.sli.loading = true; bs.pos = 0;
  CHECK(core_sched_saveload(&B->s, &bs.sli) && bs.pos == bs.n);
  CHECK(core_log_clock(&B->c->log) == T0);
  rig_run(B, T1);
  unsigned bad = 0;
  const size_t na = A->c->log.count - e0, nb = B->c->log.count;
  size_t k = 0;
  for (; k < na && k < nb; k++) {
    const QmEntry *x = &A->c->log.e[e0 + k], *y = &B->c->log.e[k];
    if (x->start != y->start || x->length != y->length || x->kind != y->kind) {
      fprintf(stderr, "  [%s %s] log entry %zu: %llu+%llu kind %02x, after the load %llu+%llu kind %02x\n", model, k_name[where], k,
              (unsigned long long)x->start, (unsigned long long)x->length, x->kind, (unsigned long long)y->start, (unsigned long long)y->length, y->kind);
      bad++; break;
    }
  }
  if (na != nb && !bad) { fprintf(stderr, "  [%s %s] log entries %zu, after the load %zu\n", model, k_name[where], na, nb); bad++; }
  if (memcmp(A->b->wram, B->b->wram, sizeof A->b->wram)) { fprintf(stderr, "  [%s %s] WRAM differs\n", model, k_name[where]); bad++; }
  if (memcmp(A->p->ppu->cgram, B->p->ppu->cgram, sizeof A->p->ppu->cgram) || memcmp(A->p->ppu->vram, B->p->ppu->vram, sizeof A->p->ppu->vram)) { fprintf(stderr, "  [%s %s] PPU memory differs\n", model, k_name[where]); bad++; }
  if (A->c->cpu->pc != B->c->cpu->pc || A->c->cpu->a != B->c->cpu->a || A->c->cpu->sp != B->c->cpu->sp) { fprintf(stderr, "  [%s %s] CPU differs\n", model, k_name[where]); bad++; }
  if (memcmp(apa->apu->ram, apb->apu->ram, sizeof apa->apu->ram)) { fprintf(stderr, "  [%s %s] APU RAM differs\n", model, k_name[where]); bad++; }
  CHECK(bad == 0 && g_core_fails == fails0 && A->b->wram[0x1200] >= 1 && A->b->wram[0x1100] >= 1);
  free(bs.p);
  drop(A, apa); drop(B, apb);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  core_set_fail_handler(on_fail);
  for (unsigned i = 0; i < 3; i++) for (int w = AT_MIDFRAME; w <= AT_HDMA; w++) round_trip(models[i], w);
  if (g_fail) { fprintf(stderr, "core state: %d failures\n", g_fail); return 1; }
  printf("core state: ok\n");
  return 0;
}
