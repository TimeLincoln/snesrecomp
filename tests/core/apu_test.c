#define _POSIX_C_SOURCE 200809L
/* The APU on its link (bus-wrapper.md step 6): the S-CPU and the SPC700's IPL ROM handshake through $2140-$2143. Synthetic S-CPU program; the
 * SPC side is the leaf's own IPL. bsnes, fpga, mesence. Checks, from the APU table's evaluators and the leaf's port announcements (the SPC cycle
 * of each SPC port write):
 *   - the poll that first sees $AA (then $CC) is the first whose sample point's last visible SPC cycle (apu_port_read_last) reaches the SPC's
 *     write; the poll before it does not;
 *   - the S-CPU's $CC write is a TO_CHIP entry at its sample point (its end less APU_E_PORT_CPU_WRITE_END); the SPC's echo is written after the
 *     first SPC cycle that sees it (apu_port_write_target);
 *   - $2141 reads $BB (once the IPL wrote it); the link took every call (the APU never ran ahead: its log ends at the last read's sample point). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"
#include "core_ppu.h"
#include "core_apu.h"
#include "shapes/apu_timing.h"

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

/* the SPC cycle of the announced write of `v` to port p (the latest), or UINT64_MAX */
static uint64_t spc_write_cycle(const Apu *apu, unsigned p, uint8_t v) {
  const ApuPortPub *pub = &apu->pub;
  for (uint32_t k = pub->count[p]; k-- > 0 && pub->count[p] - k <= APU_PUB_DEPTH;) if (pub->value[p][k % APU_PUB_DEPTH] == v) return pub->cycle[p][k % APU_PUB_DEPTH];
  return UINT64_MAX;
}
/* the sample points of the reads of `adr` in the S-CPU log from entry `from`, until a read of `until` */
static unsigned reads_of(const Rig *r, uint16_t adr, uint16_t until, size_t *from, uint64_t *out, unsigned cap) {
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  const uint64_t samp = dev_entry(scpu_event_table_model(r->ref), SCPU_E_ACCESS_SAMPLE)->due;
  unsigned k = 0; size_t i = *from;
  for (; i < n; i++) {
    if (E[i].kind != QM_UNIT_INSN || E[i].reserved != CORE_ACC_READ) continue;
    if ((uint16_t)E[i].arg == until) break;
    if ((uint16_t)E[i].arg == adr) { if (k < cap) out[k] = E[i].start + samp; k++; }
  }
  *from = i;
  return k < cap ? k : cap;
}

static void test_ipl(const char *model) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  const uint16_t w1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x2140); e2(&a, 0xc9, 0xaa); e2(&a, 0xd0, (uint8_t)(w1 - (0x8000 + a.n + 2)));
  const uint16_t w1b = (uint16_t)(0x8000 + a.n);   /* the IPL writes $BB to port 1 one SPC instruction after $AA: wait for it too */
  e3(&a, 0xad, 0x2141); e2(&a, 0xc9, 0xbb); e2(&a, 0xd0, (uint8_t)(w1b - (0x8000 + a.n + 2)));
  e3(&a, 0x8d, 0x1000);
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x2141); e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x2142); e2(&a, 0xa9, 0x02); e3(&a, 0x8d, 0x2143);
  e2(&a, 0xa9, 0xcc); e3(&a, 0x8d, 0x2140);
  const uint16_t w2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xcd, 0x2140); e2(&a, 0xd0, (uint8_t)(w2 - (0x8000 + a.n + 2)));   /* CMP $2140 */
  e3(&a, 0x8d, 0x1001); e3(&a, 0xad, 0x2141);
  e1(&a, 0xea); e2(&a, 0x80, 0xfe);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  CoreApu *ap = calloc(1, sizeof *ap);
  CHECK(core_apu_init(ap, (DevRef)r->ref));
  core_board_attach_apu(r->b, ap);
  CHECK(core_sched_add_linked(&r->s, &ap->part, &ap->log, &ap->link));
  rig_run(r, 600000);
  if (r->b->wram[0x1000] != 0xbb || r->b->wram[0x1001] != 0xcc) fprintf(stderr, "  [%s] stored %02x %02x\n", model, r->b->wram[0x1000], r->b->wram[0x1001]);
  CHECK(r->b->wram[0x1000] == 0xbb && r->b->wram[0x1001] == 0xcc);
  uint64_t t[4096]; size_t at = 0;
  const unsigned n1 = reads_of(r, 0x2140, 0x2141, &at, t, 4096);
  const uint64_t c_aa = spc_write_cycle(ap->apu, 0, 0xaa);
  unsigned bad = 0;
  if (n1 < 2 || c_aa == UINT64_MAX || !(apu_port_read_last(ap->ref, t[n1 - 2]) < c_aa && c_aa <= apu_port_read_last(ap->ref, t[n1 - 1]))) {
    bad++; fprintf(stderr, "  [%s] $AA at SPC cycle %llu: %u polls, last two see through %llu, %llu\n", model, (unsigned long long)c_aa, n1,
                   n1 >= 2 ? (unsigned long long)apu_port_read_last(ap->ref, t[n1 - 2]) : 0ull, n1 ? (unsigned long long)apu_port_read_last(ap->ref, t[n1 - 1]) : 0ull);
  }
  /* the $CC write and its echo */
  const QmEntry *E = r->c->log.e; const size_t n = r->c->log.count;
  size_t wi = 0; while (wi < n && !(E[wi].kind == QM_UNIT_INSN && E[wi].reserved == CORE_ACC_WRITE && (uint16_t)E[wi].arg == 0x2140)) wi++;
  CHECK(wi < n);
  if (wi < n) {
    const uint64_t wend = E[wi].start + E[wi].length;
    const uint64_t sample = wend - (uint64_t)dev_entry(apu_event_table(ap->ref), APU_E_PORT_CPU_WRITE_END)->due;
    const uint64_t target = apu_port_write_target(ap->ref, sample);
    const uint64_t c_cc = spc_write_cycle(ap->apu, 0, 0xcc);
    if (c_cc == UINT64_MAX || c_cc < target) { bad++; fprintf(stderr, "  [%s] echo of $CC at SPC cycle %llu, the write seen from %llu\n", model, (unsigned long long)c_cc, (unsigned long long)target); }
    size_t at2 = wi; uint64_t t2[4096];
    const unsigned n2 = reads_of(r, 0x2140, 0x2141, &at2, t2, 4096);
    if (n2 < 1 || c_cc == UINT64_MAX || !(c_cc <= apu_port_read_last(ap->ref, t2[n2 - 1]) && (n2 < 2 || apu_port_read_last(ap->ref, t2[n2 - 2]) < c_cc))) {
      bad++; fprintf(stderr, "  [%s] $CC at SPC cycle %llu: %u polls\n", model, (unsigned long long)c_cc, n2);
    }
    /* the APU's log ends at the last port read's sample point */
    size_t at3 = at2; uint64_t t3[2]; const unsigned n3 = reads_of(r, 0x2141, 0xffff, &at3, t3, 2);
    CHECK(n3 >= 1 && core_log_clock(&ap->log) == t3[n3 - 1]);
  }
  CHECK(bad == 0);
  core_apu_free(ap); free(ap);
  rig_free(r); free(r);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) test_ipl(models[i]);
  if (g_fail) { fprintf(stderr, "core apu: %d failures\n", g_fail); return 1; }
  printf("core apu: ok\n");
  return 0;
}
