#define _POSIX_C_SOURCE 200809L
/* MEMSEL per access in a compiled instruction (spec I6): a $420D write inside an instruction changes the speed of the accesses after it only
 * (bsnes sfc/cpu/memory.cpp: a cycle's speed is decided before its bus access). The interpreter's step records MEMSEL per access
 * (core_scpu_make_unit_speeds); the bridge takes the same per access from the compiled code (core_bridge_publish_insn_speeds, fast[i] = MEMSEL in
 * effect for access i). Case: JSL in bank $81 with S = $420D (native): the PB push (0x81, bit 0 set) is the $420D write, the bank-operand fetch at
 * $81:xxxx after it runs at fast ROM speed. Each model, both MEMSEL starting values, with and without the write turning it on: the compiled
 * publication equals the interpreted one entry by entry. Synthetic code only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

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
  const uint32_t key = a.c.last_key; const unsigned n = a.c.nrec;
  uint32_t addr[CORE_SCPU_MAX_CYCLES]; uint8_t fs[CORE_SCPU_MAX_CYCLES];
  for (unsigned i = 0; i < n; i++) { addr[i] = a.c.rec[i].addr; fs[i] = a.c.rec[i].fast; }
  g_changed += fs[0] != fs[n - 1];
  /* the compiled tier: the instruction already ran (its $420D write set MEMSEL); it hands the MEMSEL of each access */
  Rig b; rig_init(&b, m, pb, fast);
  b.c.fast = a.c.fast;   /* the compiled code's write happened before the publication */
  CHECK(core_bridge_publish_insn_speeds(&b.br, key, 0, addr, fs, n) != 0);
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
  CHECK(core_bridge_publish_insn_speeds(&c.br, key, 0, addr, NULL, n) == core_bridge_publish_insn(&d.br, key, 0, addr, n));
  CHECK(c.c.log.count == d.c.log.count);
  rig_free(&c); rig_free(&d);
  g_cases++;
  rig_free(&a); rig_free(&b);
}

int main(void) {
  static const char *models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned mi = 0; mi < 3; mi++)
    for (int fast = 0; fast < 2; fast++) { one(models[mi], 0x81, fast); one(models[mi], 0x80, fast); one(models[mi], 0x01, fast); }
  CHECK(g_changed == 9);   /* per model: MEMSEL 0 -> 1 (pb $81, $01) and 1 -> 0 (pb $80) inside the instruction */
  printf("bridge MEMSEL per access: %u cases, %u with MEMSEL changed inside the instruction\n", g_cases, g_changed);
  if (g_fail) { printf("bridge MEMSEL per access: %d failures\n", g_fail); return 1; }
  printf("bridge MEMSEL per access: ok\n");
  return 0;
}
