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
#include "shape_model.h"
#include "dsp.h"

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

/* ---- port traffic (main's ruling 2026-12-09: the S-CPU leads; the APU contributes nothing to its next-event value) ----
 * The IPL handshake starts an SPC program placed in the APU's RAM at $0200 (the IPL's jump command, port 1 = 0): it loops reading port 0 and
 * writing port 0 + 1 to port 1, a counter to port 2 and another to port 3. The S-CPU writes its pass counter to $2140, reads $2141-$2143,
 * waits a pass-dependent time, and every 256 passes sends 32 bytes to $2140-$2143 by a general DMA. Every value the S-CPU reads from a port
 * is hashed in order. Run twice: as the board runs now, and with a stub member whose next event is always "now" (the scheduler as it was with
 * the APU's horizon in its next-event value: serviced at every step); the values, the S-CPU's log and the APU's RAM must be the same. */
static CoreBus g_inner;
static uint64_t g_hash, g_nport;
static uint8_t tap_read(void *ctx, uint32_t a) {
  const uint8_t v = g_inner.read(ctx, a);
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) && adr >= 0x2140 && adr < 0x2144) { g_hash = (g_hash ^ (uint64_t)((adr & 3) << 8 | v)) * 0x100000001b3ull; g_nport++; }
  return v;
}
typedef struct Pin { QmParticipant p; CoreLog log; } Pin;
static uint64_t pin_next(const QmParticipant *p, uint16_t w, uint64_t now) { (void)p; (void)w; (void)now; return 0; }
static uint64_t pin_catch_up(QmParticipant *p, uint64_t t) { (void)p; return t; }
static void pin_reset(QmParticipant *p) { (void)p; }
static void pin_saveload(QmParticipant *p, struct SaveLoadInfo *s) { (void)p; (void)s; }
static uint8_t pin_read(QmParticipant *p, uint32_t a, uint64_t at) { (void)p; (void)a; (void)at; return 0; }
static void pin_write(QmParticipant *p, uint32_t a, uint8_t v, uint64_t at) { (void)p; (void)a; (void)v; (void)at; }
static const QmParticipantOps k_pin_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, pin_reset, pin_saveload, pin_catch_up, pin_read, pin_write, pin_next, NULL };

typedef struct Traffic { uint64_t hash, nport, steps, services, idle, apu_end, link_calls; size_t nlog; uint64_t log_hash; uint64_t ram_hash; } Traffic;
static void run_traffic(const char *model, int pinned, Traffic *out) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x18); e1(&a, 0xfb);
  const uint16_t w1 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x2140); e2(&a, 0xc9, 0xaa); e2(&a, 0xd0, (uint8_t)(w1 - (0x8000 + a.n + 2)));
  const uint16_t w1b = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x2141); e2(&a, 0xc9, 0xbb); e2(&a, 0xd0, (uint8_t)(w1b - (0x8000 + a.n + 2)));
  e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x2141); e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x2142); e2(&a, 0xa9, 0x02); e3(&a, 0x8d, 0x2143);   /* jump to $0200 */
  e2(&a, 0xa9, 0xcc); e3(&a, 0x8d, 0x2140);
  const uint16_t w2 = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xcd, 0x2140); e2(&a, 0xd0, (uint8_t)(w2 - (0x8000 + a.n + 2)));
  static const struct { uint16_t reg; uint8_t v; } k_w[] = { { 0x4300, 0x04 }, { 0x4301, 0x40 }, { 0x4304, 0x00 } };   /* DMA mode 4 to $2140-$2143 */
  for (unsigned i = 0; i < 3; i++) { e2(&a, 0xa9, k_w[i].v); e3(&a, 0x8d, k_w[i].reg); }
  e2(&a, 0xa2, 0x00);                                                  /* LDX #0 */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e1(&a, 0x8a); e3(&a, 0x8d, 0x2140);                                  /* TXA STA $2140 */
  e3(&a, 0xad, 0x2141); e3(&a, 0x9d, 0x1100); e3(&a, 0xad, 0x2142); e3(&a, 0x9d, 0x1200); e3(&a, 0xad, 0x2143); e3(&a, 0x9d, 0x1300);
  e1(&a, 0x8a); e2(&a, 0x29, 0x0f); e1(&a, 0xa8); e1(&a, 0x88); e2(&a, 0x10, 0xfd);   /* Y = X & 15; DEY BPL */
  e1(&a, 0xe8); e2(&a, 0xd0, (uint8_t)(loop - (0x8000 + a.n + 2)));   /* INX BNE */
  e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x4302); e2(&a, 0xa9, 0x8f); e3(&a, 0x8d, 0x4303); e2(&a, 0xa9, 0x20); e3(&a, 0x8d, 0x4305); e2(&a, 0xa9, 0x00); e3(&a, 0x8d, 0x4306);
  e2(&a, 0xa9, 0x01); e3(&a, 0x8d, 0x420b);
  e3(&a, 0x4c, loop);
  Rig *r = calloc(1, sizeof *r); rig_init(r, model, &a, NULL, NULL);
  for (unsigned i = 0; i < 32; i++) r->rom[0xf00 + i] = (uint8_t)(i * 9 + 5);
  core_board_free(r->b); CHECK(core_board_init(r->b, CART_LOROM, r->rom, 0x10000, 0));   /* the DMA's data after the rig's load */
  core_board_attach_scpu(r->b, r->c); core_board_attach_ppu(r->b, r->p);
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c->part, &r->c->log); core_sched_add(&r->s, &r->p->part, &r->p->log); core_board_attach_sched(r->b, &r->s);
  CoreApu *ap = calloc(1, sizeof *ap);
  CHECK(core_apu_init(ap, (DevRef)r->ref));
  static const uint8_t spc[] = { 0xe4, 0xf4, 0xbc, 0xc4, 0xf5, 0x3d, 0xd8, 0xf6, 0xfc, 0xcb, 0xf7, 0x2f, 0xf3 };   /* MOV A,$F4; INC A; MOV $F5,A; INC X; MOV $F6,X; INC Y; MOV $F7,Y; BRA $0200 */
  memcpy(ap->apu->ram + 0x200, spc, sizeof spc);
  core_board_attach_apu(r->b, ap);
  CHECK(core_sched_add_linked(&r->s, &ap->part, &ap->log, &ap->link));
  Pin pin; qm_part_init(&pin.p, &k_pin_ops, QM_PART_SA1); core_log_init(&pin.log, 0);
  if (pinned) core_sched_add(&r->s, &pin.p, &pin.log);
  core_sched_recompute(&r->s);
  g_inner = r->c->bus; r->c->bus.read = tap_read; g_hash = 0xcbf29ce484222325ull; g_nport = 0;
  uint64_t steps = 0;
  while (core_log_clock(&r->c->log) < 1500000) { core_scpu_step(&r->s, &r->s.member[0], r->c); steps++; }
  out->hash = g_hash; out->nport = g_nport; out->steps = steps; out->services = r->s.services; out->idle = r->s.services_idle;
  out->apu_end = core_log_clock(&ap->log); out->link_calls = ap->link.calls; out->nlog = r->c->log.count;
  uint64_t h = 0xcbf29ce484222325ull;
  for (size_t i = 0; i < r->c->log.count; i++) { const QmEntry *e = &r->c->log.e[i]; h = (h ^ e->start) * 0x100000001b3ull; h = (h ^ e->length) * 0x100000001b3ull; h = (h ^ ((uint64_t)e->kind << 32 | e->arg)) * 0x100000001b3ull; }
  out->log_hash = h; h = 0xcbf29ce484222325ull;
  for (unsigned i = 0; i < 0x10000; i++) h = (h ^ ap->apu->ram[i]) * 0x100000001b3ull;
  out->ram_hash = h;
  core_log_free(&pin.log);
  core_apu_free(ap); free(ap);
  rig_free(r); free(r);
}
static void test_traffic(const char *model) {
  Traffic now, pin;
  run_traffic(model, 0, &now); run_traffic(model, 1, &pin);
  printf("  [%s] port reads %llu hash %016llx; steps %llu: services %llu (%.4f per step, %llu with nothing due); pinned: services %llu (%.4f per step, %llu with nothing due)\n",
         model, (unsigned long long)now.nport, (unsigned long long)now.hash, (unsigned long long)now.steps, (unsigned long long)now.services,
         (double)now.services / (double)now.steps, (unsigned long long)now.idle, (unsigned long long)pin.services, (double)pin.services / (double)pin.steps,
         (unsigned long long)pin.idle);
  CHECK(now.nport > 1000 && now.hash == pin.hash && now.nport == pin.nport);
  if (now.log_hash != pin.log_hash || now.ram_hash != pin.ram_hash || now.apu_end != pin.apu_end) fprintf(stderr, "  [%s] log %zu/%zu %d, apu ram %d, apu end %llu/%llu\n", model, now.nlog, pin.nlog, now.log_hash == pin.log_hash, now.ram_hash == pin.ram_hash, (unsigned long long)now.apu_end, (unsigned long long)pin.apu_end);
  CHECK(now.log_hash == pin.log_hash && now.nlog == pin.nlog && now.ram_hash == pin.ram_hash && now.apu_end == pin.apu_end);
  CHECK(now.idle == 0);   /* no service with nothing due */
  CHECK(now.services * 20 < now.steps);
}

/* ---- U11: the $F1 port clear (bits 4/5) against the CPU writes queued before it ----
 * bsnes v115 smp/io.cpp:96-122: the $F1 write syncs the CPU first (synchronizeCPU), then clears the CPU-side input ports: a CPU $2140 write is
 * erased iff it lands at or before the SMP's $F1 write. In the leaf's SPC-cycle terms (a queued write's target = the first SPC cycle that
 * sees it): erased iff target <= the opcode's start + the write's cycle (MOV dp,#imm $8F: 5 cycles, the write on cycle 4, smp/instructions.cpp
 * bsnes processor/spc700/instructions.cpp:288-293: opcode, immediate, address, load, store). mesence / fpga: their current rule (the queue drains at opcode starts only: erased iff
 * target <= the opcode's start). The rule is the EXECUTION model's (core_apu_exec_model): every (cost, exec) pair, its exec's rule.
 * MECHANICS: the rule is read from the execution model; its value per model is checked in tests/shapes/exec_model_values_test.c.
 * Checked at the leaf: $0200 MOV $F1,#$30 (from reset), a CPU write of $5A to port 0 queued at target S - 2 .. S + 8 (S = the opcode's start). */
static void test_f1clear(const char *cost, const char *exec) {
  const DevRef c = (DevRef)shape_ref_parse(cost, SHAPE_REF_BSNES), x = (DevRef)shape_ref_parse(exec, SHAPE_REF_BSNES);
  const int drain = shape_model_scpu(shape_model_find(exec))->apu_f1_drain;   /* the execution model's rule (its value: tests/shapes/exec_model_values_test.c) */
  unsigned bad = 0;
  for (int dt = -2; dt <= 8; dt++) {
    CoreApu *ap = calloc(1, sizeof *ap);
    CHECK(core_apu_init_pair(ap, c, x));
    Apu *apu = ap->apu;
    apu->ram[0x200] = 0x8f; apu->ram[0x201] = 0x30; apu->ram[0x202] = 0xf1; apu->ram[0x203] = 0x2f; apu->ram[0x204] = 0xfe;   /* MOV $F1,#$30; BRA $ */
    apu->spc->pc = 0x200;
    const uint64_t S = apu->portClock + apu->cpuCyclesLeft;
    if ((int64_t)S + dt < 0) { core_apu_free(ap); free(ap); continue; }
    CHECK(apu_enqueuePortWriteAt(apu, 0, 0x5a, S + (uint64_t)(int64_t)dt));
    apu_runCycles(apu, (uint32_t)S + 40u);
    const int erased = apu->inPorts[0] == 0, want = dt <= (drain ? 4 : 0);
    if (erased != want && bad++ < 4) fprintf(stderr, "  f1clear (cost %s, exec %s): write at S%+d %s, want %s\n", cost, exec, dt, erased ? "erased" : "kept", want ? "erased" : "kept");
    core_apu_free(ap); free(ap);
  }
  g_fail += bad != 0;
}

/* ---- APU-12: timer 2 and the $F1 write ----
 * bsnes v115 smp/io.cpp:96-111: timers 0 and 1 reset (stage 2 / 3) on the enable's 0 -> 1 edge; timer 2 on every $F1 write that is NOT that edge (the model's apu_timer2_quirk). Other
 * engines: every timer on the edge only. Checked at the leaf: $FC = 1 (a count per 16 SPC cycles), $F1 = $04 (enable), a delay long enough for several counts, $F1 = $04 again (no edge),
 * then T2OUT ($FF) read: 0 iff the second write reset the timer. The rule is read from the execution model (values: tests/shapes/exec_model_values_test.c). */
static void test_timer2(const char *cost, const char *exec) {
  const DevRef c = (DevRef)shape_ref_parse(cost, SHAPE_REF_BSNES), x = (DevRef)shape_ref_parse(exec, SHAPE_REF_BSNES);
  const int quirk = shape_model_scpu(shape_model_find(exec))->apu_timer2_quirk;
  CoreApu *ap = calloc(1, sizeof *ap);
  CHECK(core_apu_init_pair(ap, c, x));
  Apu *apu = ap->apu;
  static const uint8_t prog[] = {
    0x8f, 0x01, 0xfc,          /* MOV $FC,#1 */
    0x8f, 0x04, 0xf1,          /* MOV $F1,#4: timer 2 on */
    0x8f, 0x40, 0x10,          /* MOV $10,#$40: a delay of 64 passes of the loop */
    0x8f, 0x00, 0x11,          /* (padding: MOV $11,#0) */
    0xab, 0x10,                /* loop: INC $10 -> counts up to 0 (192 passes) */
    0xd0, 0xfc,               /*   BNE loop */
    0x8f, 0x04, 0xf1,          /* MOV $F1,#4 again: not an edge */
    0xe4, 0xff,                /* MOV A,$FF: T2OUT */
    0xc5, 0x00, 0x03,          /* MOV $0300,A */
    0x2f, 0xfe,                /* BRA $ */
  };
  memcpy(apu->ram + 0x200, prog, sizeof prog);
  apu->spc->pc = 0x200;
  apu_runCycles(apu, 6000);
  const uint8_t out = apu->ram[0x300];
  if ((out == 0) != (quirk != 0)) fprintf(stderr, "  timer2 (cost %s, exec %s): T2OUT after the second $F1 write = %u, want %s (apu_timer2_quirk %d)\n", cost, exec, out, quirk ? "0" : "non-zero", quirk);
  g_fail += (out == 0) != (quirk != 0);
  core_apu_free(ap); free(ap);
}

/* The S-DSP at a $F3 access (bsnes v115 smp/memory.cpp:12-35, timing.cpp:9-40): `MOV A,$F3` reads in its third cycle; the S-DSP has then run the clocks of the two cycles before it, and
 * those of the access's own cycle when the execution model's apu_dsp_lead is 1 (values: tests/shapes/exec_model_values_test.c). Counted on the leaf's DSP clock counter after the opcode ran. */
static void test_dsp_lead(const char *cost, const char *exec) {
  const DevRef c = (DevRef)shape_ref_parse(cost, SHAPE_REF_BSNES), x = (DevRef)shape_ref_parse(exec, SHAPE_REF_BSNES);
  const unsigned lead = shape_model_scpu(shape_model_find(exec))->apu_dsp_lead;
  CoreApu *ap = calloc(1, sizeof *ap);
  CHECK(core_apu_init_pair(ap, c, x));
  Apu *apu = ap->apu;
  static const uint8_t prog[] = { 0xe4, 0xf3, 0x2f, 0xfe };   /* MOV A,$F3 ; BRA $ */
  memcpy(apu->ram + 0x200, prog, sizeof prog);
  apu->spc->pc = 0x200;
  apu->cpuCyclesLeft = 0; apu->dspAhead = 0;
  const uint64_t c0 = dsp_referenceClocks();
  apu_cycle(apu);   /* runs the whole opcode; the DSP is brought to the access inside it */
  const uint64_t ran = dsp_referenceClocks() - c0;
  if (ran != 2u + lead) fprintf(stderr, "  dsp access (cost %s, exec %s): the S-DSP ran %llu clocks by a $F3 read in the third cycle, want %u (apu_dsp_lead %u)\n", cost, exec, (unsigned long long)ran, 2u + lead, lead);
  g_fail += ran != 2u + lead;
  core_apu_free(ap); free(ap);
}

/* APU-14: the S-DSP output stage casts each volume product to int16 before the sum (bsnes dsp/SPC_DSP.cpp:683-690 echo_output): -32768 * MVOL -128 >> 7 is
 * 32768, which wraps to -32768 (clamp16 of the uncast sum would give +32767). */
static void test_dsp_out_cast(void) {
  CoreApu *ap = calloc(1, sizeof *ap);
  CHECK(core_apu_init_pair(ap, (DevRef)shape_ref_parse("bsnes", SHAPE_REF_BSNES), (DevRef)shape_ref_parse("bsnes", SHAPE_REF_BSNES)));
  DspClock *c = &ap->apu->dsp->clk;
  c->step = 26; c->out[0] = -32768; c->regs[0x0c] = 0x80; c->regs[0x2c] = 0; c->echoIn[0] = 0;
  dsp_clock(ap->apu->dsp);
  if (c->out[0] != -32768) fprintf(stderr, "  dsp output cast: left out %d, want -32768\n", c->out[0]);
  g_fail += c->out[0] != -32768;
  core_apu_free(ap); free(ap);
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) test_ipl(models[i]);
  for (unsigned i = 0; i < 3; i++) test_traffic(models[i]);
  for (unsigned i = 0; i < 3; i++) for (unsigned j = 0; j < 3; j++) test_f1clear(models[i], models[j]);
  for (unsigned i = 0; i < 3; i++) for (unsigned j = 0; j < 3; j++) test_timer2(models[i], models[j]);
  for (unsigned i = 0; i < 3; i++) for (unsigned j = 0; j < 3; j++) test_dsp_lead(models[i], models[j]);
  test_dsp_out_cast();
  if (g_fail) { fprintf(stderr, "core apu: %d failures\n", g_fail); return 1; }
  printf("core apu: ok\n");
  return 0;
}
