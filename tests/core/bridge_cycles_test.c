#define _POSIX_C_SOURCE 200809L
/* A compiled instruction published from its RECORDED cycles (core_bridge_publish_insn_cycles: access types, addresses, MEMSEL per access) equals the
 * interpreted step (spec I6), bsnes, fpga and mesence:
 *   memsel   a $420D write inside an instruction changes the speed of the accesses after it only (bsnes sfc/cpu/memory.cpp: a cycle's speed is decided
 *            before its bus access). JSL in bank $81/$80/$01 with S = $420D (native): the PB push is the $420D write, the bank-operand fetch after
 *            it changes speed. MEMSEL starting 0 and 1.
 *   idleirq  the instruction after a CLI with an IRQ held pending (I set before the CLI): interp816 reads PC in place of the NOP's internal cycle
 *            (kIdleIrq); the recorded read is the idleIRQ variant's cycle, accepted, and the entry after it matches.
 *   refused  recorded types that are neither the entry's nor its variant's: core_fail, 0, nothing published.
 * Synthetic code only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)
static int g_refusals; static void count_refusal(const char *m) { (void)m; g_refusals++; }

/* a plain bus whose $420D write sets the S-CPU's MEMSEL (the board's register, reduced to the one bit) */
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus, inner; CoreBridge br; } Rig;
static uint8_t rb(void *ctx, uint32_t a) { Rig *r = ctx; return r->inner.read(r->inner.ctx, a); }
static bool pk(void *ctx, uint32_t a, uint8_t *o) { Rig *r = ctx; return r->inner.peek(r->inner.ctx, a, o); }
static void wb(void *ctx, uint32_t a, uint8_t v) {
  Rig *r = ctx;
  r->inner.write(r->inner.ctx, a, v);
  if ((a & 0x40ffff) == 0x420d && ((a >> 16) < 0x40 || ((a >> 16) >= 0x80 && (a >> 16) < 0xc0))) r->c.fast = v & 1;
}
static void rig_init(Rig *r, const ShapeModel *m, uint8_t pb, int fast) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->inner);
  r->bus = (CoreBus){ r, rb, wb, pk };
  const uint32_t pc = ((uint32_t)pb << 16) | 0x8000;
  r->pb.mem[pc] = 0x22; r->pb.mem[pc + 1] = 0x00; r->pb.mem[pc + 2] = 0x90; r->pb.mem[pc + 3] = pb;   /* JSL $pb9000 */
  core_scpu_init(&r->c, &r->bus, m); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  r->c.fast = fast;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
  CoreMachineState st; memset(&st, 0, sizeof st);
  st.pc24 = pc; st.sp = 0x420d; st.e = 0; st.flags = 0x34;
  core_bridge_handback(&r->br, &st);
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

static unsigned g_cases, g_changed;
static void one(const char *model, uint8_t pb, int fast) {
  const ShapeModel *m = shape_model_find(model);
  if (!m) { CHECK(m != NULL); return; }
  /* the interpreter: the reference */
  Rig a; rig_init(&a, m, pb, fast);
  core_scpu_step(&a.s, &a.s.member[0], &a.c);
  const uint32_t key = a.c.last_key; const unsigned n = a.c.rec.n;
  uint32_t addr[CORE_SCPU_MAX_CYCLES]; uint8_t fs[CORE_SCPU_MAX_CYCLES];
  for (unsigned i = 0; i < n; i++) { addr[i] = a.c.rec.cyc[i].addr; fs[i] = a.c.rec.cyc[i].fast; }
  g_changed += fs[0] != fs[n - 1];
  /* the compiled tier: the instruction already ran (its $420D write set MEMSEL); it hands the MEMSEL of each access */
  Rig b; rig_init(&b, m, pb, fast);
  b.c.fast = a.c.fast;   /* the compiled code's write happened before the publication */
  uint8_t ty[CORE_SCPU_MAX_CYCLES]; for (unsigned i = 0; i < n; i++) ty[i] = a.c.rec.cyc[i].type;
  CHECK(core_bridge_publish_insn_cycles(&b.br, key, 0, ty, addr, fs, n) != 0);
  CHECK(a.c.log.count == b.c.log.count);
  for (unsigned i = 0; i < a.c.log.count && i < b.c.log.count; i++) {
    const QmEntry *x = &a.c.log.e[i], *y = &b.c.log.e[i];
    if (x->start != y->start || x->length != y->length || x->arg != y->arg || x->reserved != y->reserved) {
      fprintf(stderr, "FAIL %s pb %02x fast %d: entry %u interp %llu+%llu %06x, compiled %llu+%llu %06x\n", model, pb, fast, i,
              (unsigned long long)x->start, (unsigned long long)x->length, x->arg, (unsigned long long)y->start, (unsigned long long)y->length, y->arg);
      g_fail++; break;
    }
  }
  CHECK(core_log_clock(&a.c.log) == core_log_clock(&b.c.log));
  /* fast = NULL is the old call: the current MEMSEL for every access */
  Rig c, d; rig_init(&c, m, pb, fast); rig_init(&d, m, pb, fast);
  CHECK(core_bridge_publish_insn_cycles(&c.br, key, 0, ty, addr, NULL, n) == core_bridge_publish_insn(&d.br, key, 0, addr, n));
  CHECK(c.c.log.count == d.c.log.count);
  rig_free(&c); rig_free(&d);
  g_cases++;
  rig_free(&a); rig_free(&b);
}

/* CLI (I set before, an IRQ line up) then NOP: the IRQ is held one instruction (bsnes samples I before CLI changes it), the NOP's internal cycle is
 * a read of PC, the entry follows the NOP. Interpreter: two steps and the entry. Compiled: the CLI stepped, the NOP run by the compiled code and
 * published from its recorded cycles, then the entry stepped. */
static void idleirq(const char *model, int fast) {
  const ShapeModel *m = shape_model_find(model);
  Rig r[2];
  for (int t = 0; t < 2; t++) {
    Rig *x = &r[t]; rig_init(x, m, 0x80, fast);
    x->pb.mem[0x808000] = 0x58; x->pb.mem[0x808001] = 0xea; x->pb.mem[0x808002] = 0xea;
    x->pb.mem[0xffee] = 0x00; x->pb.mem[0xffef] = 0x90; x->pb.mem[0x9000] = 0x40;
    x->c.cpu->sp = 0x1ff; x->c.cpu->i = true; x->c.cpu->irqWanted = true;
    core_scpu_step(&x->s, &x->s.member[0], &x->c);   /* CLI */
    CHECK(!x->c.cpu->i && x->c.cpu->irqWanted);
  }
  core_scpu_step(&r[0].s, &r[0].s.member[0], &r[0].c);   /* NOP, interpreted */
  const uint32_t key = r[0].c.last_key; const unsigned n = r[0].c.rec.n;
  uint8_t ty[CORE_SCPU_MAX_CYCLES], fs[CORE_SCPU_MAX_CYCLES]; uint32_t ad[CORE_SCPU_MAX_CYCLES];
  for (unsigned i = 0; i < n; i++) { ty[i] = r[0].c.rec.cyc[i].type; ad[i] = r[0].c.rec.cyc[i].addr; fs[i] = r[0].c.rec.cyc[i].fast; }
  CHECK(n == 2 && ty[1] == CORE_ACC_READ && ad[1] == 0x808002);   /* interp816's idleIRQ read */
  /* the compiled code runs the NOP (its effect, with the line up as it was), then publishes what it recorded */
  r[1].c.rec.n = 0; interp816_runOpcode(r[1].c.cpu);
  CHECK(core_bridge_publish_insn_cycles(&r[1].br, key, 0, ty, ad, fs, n) != 0);
  for (int t = 0; t < 2; t++) core_scpu_step(&r[t].s, &r[t].s.member[0], &r[t].c);   /* the entry */
  CHECK(r[0].c.log.count == r[1].c.log.count && r[0].c.log.count >= 2 + 2 + 8);
  for (unsigned i = 0; i < r[0].c.log.count && i < r[1].c.log.count; i++) {
    const QmEntry *x = &r[0].c.log.e[i], *y = &r[1].c.log.e[i];
    if (x->start != y->start || x->length != y->length || x->arg != y->arg || x->reserved != y->reserved) {
      fprintf(stderr, "FAIL idleirq %s fast %d: entry %u interp %llu+%llu %06x, compiled %llu+%llu %06x\n", model, fast, i,
              (unsigned long long)x->start, (unsigned long long)x->length, x->arg, (unsigned long long)y->start, (unsigned long long)y->length, y->arg);
      g_fail++; break;
    }
  }
  CHECK(r[0].c.cpu->pc == 0x9000 && r[1].c.cpu->pc == 0x9000);
  /* refused: the NOP's cycles with a write where the entry has none */
  Rig z; rig_init(&z, m, 0x80, fast);
  const uint8_t bad[2] = { CORE_ACC_READ, CORE_ACC_WRITE };
  g_refusals = 0; core_set_fail_handler(count_refusal);   /* the refusal is loud (core_fail): counted here in place of the default abort */
  CHECK(core_bridge_publish_insn_cycles(&z.br, key, 0, bad, ad, fs, n) == 0 && g_refusals == 1 && z.c.log.count == 0);
  core_set_fail_handler(NULL);
  g_cases++;
  rig_free(&r[0]); rig_free(&r[1]); rig_free(&z);
}

int main(void) {
  static const char *models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned mi = 0; mi < 3; mi++)
    for (int fast = 0; fast < 2; fast++) { one(models[mi], 0x81, fast); one(models[mi], 0x80, fast); one(models[mi], 0x01, fast); idleirq(models[mi], fast); }
  CHECK(g_changed == 9);   /* per model: MEMSEL 0 -> 1 (pb $81, $01) and 1 -> 0 (pb $80) inside the instruction */
  printf("bridge recorded cycles: %u cases (memsel, idleirq), %u with MEMSEL changed inside the instruction\n", g_cases, g_changed);
  if (g_fail) { printf("bridge recorded cycles: %d failures\n", g_fail); return 1; }
  printf("bridge recorded cycles: ok\n");
  return 0;
}
