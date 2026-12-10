/* The mesence model's 65816 cycle lists against an independent model of MesenCE's access sequence (mesence_scpu_model.h, written from SnesCpu.*.h):
 * every opcode, mode (E, M1X1, M1X0, M0X1, M0X0) and extra (DL, CROSS, TAKEN), the idleIRQ variants, the interrupt entries; and the list of differences from the bsnes table,
 * named, each labeled behavior or timing (spec 6.2a), with a count that must equal the union of the overrides' keys. Pins: the cycle-list hash of the mesence table.
 * Run with SNESRECOMP_TIMING_REF unset. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape65.h"
#include "mesence_scpu_model.h"

#ifndef MESENCE_CYCLE_HASH
#define MESENCE_CYCLE_HASH 0x7811143f792363a7ull
#endif
static int fails;
#define expect(c, ...) do { if (!(c)) { if (fails++ < 30) { fprintf(stderr, "FAIL: "); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } } while (0)

static void kinds(const S65Shape *s, char *o) {
  unsigned n = 0;
  for (unsigned i = 0; i < s->sh.n; i++) {
    const AotCycle *c = &s->sh.c[i];
    o[n++] = c->kind == AOT_CY_FETCH_OP ? 'F' : c->kind == AOT_CY_FETCH_OPERAND ? 'O' : c->kind == AOT_CY_DATA_READ ? 'R'
           : c->kind == AOT_CY_DATA_WRITE ? (c->idx == S65_DUMMY_IDX ? 'D' : 'W') : c->kind == AOT_CY_STACK_READ ? 's' : c->kind == AOT_CY_STACK_WRITE ? 'p' : 'I';
  }
  o[n] = 0;
}
static void q_to_o(char *s) { for (; *s; s++) if (*s == 'q') *s = 'O'; }

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  ShapeModel *me = shape_model_find("mesence"), *b = shape_model_find("bsnes"), *f = shape_model_find("fpga");
  expect(me && b && f, "models");
  if (!me) return 1;
  const Shape65Table *tm = shape65_for(me), *tb = shape65_for(b), *tf = shape65_for(f);
  expect(me->n_insn_overrides == 4, "four named overrides, got %u", me->n_insn_overrides);
  {   /* bsnes and fpga share the base except fpga's own behavior-override keys (FPGA_WAI_THREE_INTERNALS: WAI; user decision 2026-12-09); mesence has its own copy */
    unsigned diff = 0;
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) {
      int ov = 0;
      for (unsigned i = 0; i < f->n_insn_overrides; i++) { const S65Override *o = &f->insn_overrides[i];
        if (o->axis == S65_OV_BEHAVIOR && (o->modes >> mode & 1u)) for (unsigned k = 0; k < o->nops; k++) ov |= o->ops[k] == op; }
      if (ov) continue;
      for (unsigned xs = 0; xs < 8; xs++) {
        const S65Shape *x = shape65_lookup(tb, S65_KEY(op, mode, S65_CLS_INSN, 0), xs), *y = shape65_lookup(tf, S65_KEY(op, mode, S65_CLS_INSN, 0), xs);
        diff += !(x->sh.n == y->sh.n && x->used == y->used && !memcmp(x->sh.c, y->sh.c, sizeof(AotCycle) * x->sh.n));
      }
    }
    expect(diff == 0 && shape65_shared_storage(tm) != shape65_shared_storage(tb), "bsnes and fpga share the base except fpga's override keys (%u differ); mesence has its own copy", diff);
  }

  /* (A) every key against the model */
  uint64_t h = 1469598103934665603ull; unsigned ndiff = 0, nvar = 0, nkeys = 0;
  unsigned diff_by_op[256]; memset(diff_by_op, 0, sizeof diff_by_op);
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) for (unsigned xs = 0; xs < 8; xs++) {
    char a[64], m[64], bs[64];
    const S65Shape *s = shape65_lookup(tm, S65_KEY(op, mode, S65_CLS_INSN, 0), xs);
    kinds(s, a);
    int mn;
    if (op == 0xcb) { strcpy(m, "F"); mn = 1; }                        /* WAI: RunOp 0xCB has no addressing mode (SnesCpu.Shared.h; Instructions.h:1181) */
    else if (op == 0xdb) { strcpy(m, "FI"); mn = 2; }                  /* STP: Imp only; the halted loop is not CPU cycles (SnesCpu.cpp:69-73) */
    else mn = mc_insn(op, mode, xs, 0, m);
    (void)mn;
    expect(!strcmp(a, m), "op %02x mode %u xs %u: table %s model %s", op, mode, xs, a, m);
    kinds(shape65_lookup(tb, S65_KEY(op, mode, S65_CLS_INSN, 0), xs), bs);
    if (strcmp(a, bs)) { ndiff++; diff_by_op[op]++; }
    for (const char *c = a; *c; c++) { h ^= (uint8_t)*c; h *= 1099511628211ull; } h ^= 0xff; h *= 1099511628211ull;
    nkeys++;
  }
  /* (B) the idleIRQ variants: the opcodes the model changes with an interrupt pending, the cycle that becomes a read of PC */
  for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < 5; mode++) {
    char p0[64], p1[64], a[64];
    if (op == 0xcb) continue;                                           /* WAI has no IdleOrRead */
    if (op == 0xdb) { strcpy(p0, "FI"); strcpy(p1, "Fq"); } else { mc_insn(op, mode, 0, 0, p0); mc_insn(op, mode, 0, 1, p1); }
    const int has = strcmp(p0, p1) != 0;
    expect(shape65_irq_idle_reads_pc(tm, (uint8_t)op, mode) == has, "op %02x mode %u: idle-IRQ variant table %d model %d", op, mode, shape65_irq_idle_reads_pc(tm, (uint8_t)op, mode), has);
    if (!has) { expect(shape65_irq_idle_cycle(tm, (uint8_t)op, mode) == -1, "op %02x no variant cycle", op); continue; }
    nvar++;
    kinds(shape65_lookup(tm, S65_KEY(op, mode, S65_CLS_INSN, S65_X_IRQ), 0), a);
    q_to_o(p1);
    expect(!strcmp(a, p1), "op %02x mode %u variant: table %s model %s", op, mode, a, p1);
    int first = -1; for (int i = 0; p0[i]; i++) if (p0[i] != p1[i]) { first = i; break; }
    expect(shape65_irq_idle_cycle(tm, (uint8_t)op, mode) == first, "op %02x variant cycle: table %d model %d", op, shape65_irq_idle_cycle(tm, (uint8_t)op, mode), first);
  }
  expect(nvar == 33u * 5u, "33 opcodes (bsnes's 31 plus XBA and STP) x 5 modes have the variant, got %u", nvar);
  expect(shape65_irq_idle_cycle(tb, 0xea, 1) == 1 && shape65_irq_idle_cycle(tm, 0xea, 1) == 1 && shape65_irq_idle_cycle(tm, 0xeb, 1) == 1 && shape65_irq_idle_cycle(tm, 0xdb, 1) == 1, "variant cycles");
  expect(!shape65_irq_idle_reads_pc(tb, 0xeb, 1) && !shape65_irq_idle_reads_pc(tb, 0xdb, 1), "bsnes has no variant for XBA and STP");

  /* (C) interrupt entries (SnesCpu.cpp:45-60, Instructions.h:523-551) and the wait entries */
  for (unsigned mode = 0; mode < 5; mode++) for (unsigned cls = S65_CLS_IRQ; cls <= S65_CLS_NMI; cls++) {
    char a[64], m[64]; kinds(shape65_lookup(tm, S65_KEY(0, mode, cls, 0), 0), a); mc_entry(mode, m); q_to_o(m); a[0] = a[0] == 'F' ? 'O' : a[0];
    expect(!strcmp(a, m), "entry class %u mode %u: table %s model %s", cls, mode, a, m);
  }
  for (unsigned mode = 0; mode < 5; mode++) for (unsigned cls = S65_CLS_WAI_IDLE; cls <= S65_CLS_STP_IDLE; cls++)
    expect(shape65_lookup(tm, S65_KEY(0, mode, cls, 0), 0)->sh.n == 1 && shape65_lookup(tm, S65_KEY(0, mode, cls, 0), 0)->sh.c[0].kind == AOT_CY_INTERNAL,
           "the wait entries are one internal cycle (a wait is published one cycle at a time: SnesCpu.cpp:63-86 ProcessHaltedState, one Idle() per Exec)");

  /* (D) the differences from bsnes are exactly the overrides' keys: 28 opcodes x E mode x 8 extras + WAI and STP x 5 modes x 8 */
  unsigned expect_diff = 28u * 8u + 2u * 5u * 8u;
  expect(ndiff == expect_diff, "304 keys differ from bsnes (224 dummy-write, 40 WAI, 40 STP), got %u (want %u)", ndiff, expect_diff);
  unsigned ops_diff = 0; for (unsigned op = 0; op < 256; op++) ops_diff += diff_by_op[op] != 0;
  expect(ops_diff == 30, "30 opcodes differ, got %u", ops_diff);
  for (unsigned i = 0; i < me->n_insn_overrides; i++) {
    const S65Override *o = &me->insn_overrides[i];
    expect(o->name && o->cite && o->bsnes && (o->axis == S65_OV_BEHAVIOR || o->axis == S65_OV_TIMING), "override %u names itself, cites MesenCE, says what bsnes does, has an axis", i);
    expect(strstr(o->cite, "Snes"), "override %s cites a MesenCE file", o->name);
  }
  expect(!me->insn_overrides[0].needs && me->insn_overrides[3].needs && !me->insn_overrides[1].needs, "interpreter-dependent overrides say what they need (the dummy write is the interpreter's own: no needs)");

  /* (E) the bsnes table is untouched; fpga re-pinned 2026-12-09 (was 0x198a531e4030c7c2) for FPGA_WAI_THREE_INTERNALS (user decision) */
  expect(shape65_hash(tb) == 0xd43f0132abef46e1ull && shape65_hash(tf) == 0x758ab88619279621ull, "bsnes %016llx fpga %016llx unchanged", (unsigned long long)shape65_hash(tb), (unsigned long long)shape65_hash(tf));
  /* (F) pin: the cycle-list hash of the mesence table */
  printf("mesence 65816 cycle lists: %u keys, %u differ from bsnes, hash %016llx\n", nkeys, ndiff, (unsigned long long)h);
  expect(h == MESENCE_CYCLE_HASH, "cycle-list hash %016llx (pinned %016llx)", (unsigned long long)h, (unsigned long long)MESENCE_CYCLE_HASH);
  if (fails) return 1;
  puts("mesence_scpu_shapes_test: PASS");
  return 0;
}
