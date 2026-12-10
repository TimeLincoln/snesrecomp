/* The S-CPU unit's instruction-behavior rows (insn_rules.h; designs/insn-behavior.md R1 idle rows, R3 switches): value-agnostic mechanics plus the cited value rows.
 * Mechanics: for bsnes, fpga and mesence the rows resolved from the unit (em_scpu_insn_rules) equal, byte for byte, the engine's compiled instance (insn_rules_data.h;
 * fpga takes the bsnes object); every row carries a citation; mesence holds only the rows that differ from the base, fpga none; one byte of a row moves the unit hash.
 * Values (the ONE place a value change shows up, with the unit's own citation text as evidence): each row below names the engine, the field, the value its reference gives and
 * a fragment the row's citation must contain (bsnes v115 / MesenCE file:line). A change to a row without its citation changing, or the reverse, fails here. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/em_scpu.h"
#include "snes/em_frame.h"

static int fails;
#define expect(c, m) do { if (!(c)) { if (fails++ < 40) fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); } } while (0)

static const InsnRules *compiled(const char *model) { return !strcmp(model, "mesence") ? &insn_rules_mesence : !strcmp(model, "fpga") ? &insn_rules_fpga : &insn_rules_bsnes; }

static void test_resolved_equals_compiled(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) {
    InsnRules r;
    const DevExecUnit *u = em_scpu_unit_for(models[i]);
    expect(u && em_scpu_insn_rules(u, &r), "the unit resolves every instruction-behavior row");
    expect(!memcmp(&r, compiled(models[i]), sizeof r), "the unit's resolved rows equal the engine's compiled instance");
  }
}

static void test_structure(void) {
  const DevExecUnit *b = em_scpu_unit_for("bsnes"), *f = em_scpu_unit_for("fpga"), *m = em_scpu_unit_for("mesence");
  const DevEmRule *rs[64];
  const unsigned k = em_unit_resolve(b, rs, 64);
  unsigned n = 0;
  for (unsigned i = 0; k != ~0u && i < k; i++)
    if (rs[i]->id >= SCPU_R_IR_IDLE_AFTER && rs[i]->id < SCPU_R_IR_END) { n++; expect(rs[i]->cite && strlen(rs[i]->cite) > 20 && rs[i]->name && *rs[i]->name, "every instruction-behavior row has a name and a citation"); }
  expect(n == 3 + 3 + 4 + IR_INT_KINDS, "the base holds 3 R1 rows, 3 R2 rows (opcode mode, RMW opcodes, mode programs) and 4 + 4 switches");
  unsigned fo = 0, fo_ok = 0, mo = 0, mo_ok = 0;
  for (unsigned i = 0; i < f->nrules; i++) { const uint32_t id = f->rules[i].id; if (id >= SCPU_R_IR_IDLE_AFTER && id < SCPU_R_IR_END) { fo++; fo_ok += id == SCPU_R_IR_PLB_E_PULL; expect(f->rules[i].cite && strstr(f->rules[i].cite, "held"), "an fpga override of an instruction-behavior row is a held row"); } }
  for (unsigned i = 0; i < m->nrules; i++) {
    const uint32_t id = m->rules[i].id;
    if (id < SCPU_R_IR_IDLE_AFTER || id >= SCPU_R_IR_END) continue;
    mo++;
    mo_ok += id == SCPU_R_IR_DPX_E_PTR || id == SCPU_R_IR_PLB_E_PULL || id == SCPU_R_IR_RMW_E_INTERNAL || id == SCPU_R_IR_ENTRY_ENDS_WAIT || id == SCPU_R_IR_INT_P + IR_INT_IRQ || id == SCPU_R_IR_INT_P + IR_INT_NMI;
    expect(m->rules[i].cite && strlen(m->rules[i].cite) > 20, "an override has a citation");
  }
  expect(fo == 1 && fo_ok == 1, "fpga overrides exactly plb_e_pull (held at the rule before the bsnes row); everything else it takes from the base");
  expect(mo == 6 && mo_ok == 6, "mesence overrides exactly dpx_e_ptr, rmw_e_internal, entry_ends_wait, plb_e_pull (held) and the IRQ/NMI pushed P");
  /* R1: the base rows are 50 / 31 / 7 opcodes (insn-behavior.md R1) */
  unsigned a = 0, q = 0, e = 0;
  for (unsigned o = 0; o < 256; o++) { a += insn_rules_bsnes.idle_after[o] != 0; q += insn_rules_bsnes.idle_irq[o] != 0; e += insn_rules_bsnes.idle_end[o] != 0; }
  expect(a == 50 && q == 31 && e == 7, "R1 rows: 50 after-opcode, 31 idleIRQ, 7 at-end opcodes");
  /* R2: every opcode has a mode, every program is well formed (names in range, ends inside the row), the opcodes of the RMW row are memory forms of the dp / abs modes */
  unsigned rmw = 0, bad = 0;
  for (unsigned o = 0; o < 256; o++) {
    bad += insn_rules_bsnes.op_mode[o] >= IR_NMODES;
    if (insn_rules_bsnes.op_rmw[o]) { rmw++; const unsigned md = insn_rules_bsnes.op_mode[o]; bad += !(md == IR_M_DP || md == IR_M_DPX || md == IR_M_ABS || md == IR_M_ABX_W); }
  }
  for (unsigned md = 0; md < IR_NMODES; md++) {
    unsigned i = 0;
    for (; i < IR_MAXSTEPS && insn_rules_bsnes.prog[md].step[i].kind; i++) {
      const IrStep *st = &insn_rules_bsnes.prog[md].step[i];
      bad += st->kind >= IR_NKINDS || st->cond >= IR_NCONDS || st->rule >= IR_NRULES;
    }
    for (unsigned j = i; j < IR_MAXSTEPS; j++) bad += insn_rules_bsnes.prog[md].step[j].kind != 0;   /* nothing after the end */
  }
  expect(bad == 0 && rmw == 28, "R2 rows: every opcode has a mode, 28 RMW opcodes in dp / dp,X / abs / abs,X forms, every program well formed");
}

/* a one-byte change of a row moves the unit hash (the rows are in the hash), and a model whose rows equal another's hashes as the sum of its rows */
static void test_hash(void) {
  static uint8_t idle[256];
  memcpy(idle, insn_rules_bsnes.idle_after, 256);
  DevEmRule rule[] = { EM_SCPU_ROWS(SCPU_R_IR_IDLE_AFTER, idle, 256, 1, "t", "test row of enough length") };
  DevExecUnit u = { EM_DEV_SCPU, "t", NULL, rule, 1, NULL };
  const uint64_t h0 = em_unit_hash(&u);
  idle[0x18] ^= 1;
  expect(em_unit_hash(&u) != h0, "one byte of an R1 row moves the unit hash");
  idle[0x18] ^= 1;
  expect(em_unit_hash(&u) == h0, "and back");
}

/* the cited value rows */
typedef struct { const char *model; uint32_t id; int64_t value; const char *cite; } ValueRow;
static const ValueRow value_rows[] = {
  { "bsnes",   SCPU_R_IR_DPX_E_PTR, IR_DPX_SUM16, "memory.cpp:52-55" },
  { "mesence", SCPU_R_IR_DPX_E_PTR, IR_DPX_SUM16_PREV_PAGE, "SnesCpu.Shared.h:508-533" },
  { "bsnes",   SCPU_R_IR_RMW_E_INTERNAL, IR_RMW_IDLE, "instructions-modify.cpp" },
  { "mesence", SCPU_R_IR_RMW_E_INTERNAL, IR_RMW_DUMMY_WRITE, "SnesCpu.cpp:98-111" },
  { "bsnes",   SCPU_R_IR_ENTRY_ENDS_WAIT, 1, "instructions-other.cpp:73-80" },
  { "mesence", SCPU_R_IR_ENTRY_ENDS_WAIT, 0, "SnesCpu.cpp:74-85" },
  { "bsnes",   SCPU_R_IR_INT_P + IR_INT_IRQ, 0x00ef, "instruction.cpp:7" },
  { "bsnes",   SCPU_R_IR_INT_P + IR_INT_NMI, 0x00ef, "instruction.cpp:7" },
  { "bsnes",   SCPU_R_IR_INT_P + IR_INT_BRK, 0x10ff, "instructions-other.cpp:54-65" },
  { "bsnes",   SCPU_R_IR_INT_P + IR_INT_COP, 0x00ff, "instructions-other.cpp:54-65" },
  { "mesence", SCPU_R_IR_INT_P + IR_INT_IRQ, 0x30ff, "SnesCpu.Instructions.h:531-534" },
  { "mesence", SCPU_R_IR_INT_P + IR_INT_NMI, 0x30ff, "SnesCpu.Instructions.h:531-534" },
  { "bsnes",   SCPU_R_IR_PLB_E_PULL, IR_PLB_WRAP_PAGE1, "instructions-other.cpp:205-211" },
  { "mesence", SCPU_R_IR_PLB_E_PULL, IR_PLB_PULLN, "held" },
  { "fpga",    SCPU_R_IR_PLB_E_PULL, IR_PLB_PULLN, "held" },
  { "bsnes",   SCPU_R_IR_IDLE_IRQ, -1, "memory.cpp:9 idleIRQ" },     /* rows: only the citation is checked */
  { "bsnes",   SCPU_R_IR_IDLE_AFTER, -1, "WDC W65C816S data sheet table 5-7" },
  { "bsnes",   SCPU_R_IR_IDLE_END, -1, "MVN/MVP" },
  { "bsnes",   SCPU_R_IR_OP_MODE, -1, "s_decodeClass" },
  { "bsnes",   SCPU_R_IR_OP_RMW, -1, "instructionBankIndexedModify8" },
  { "bsnes",   SCPU_R_IR_PROGS, -1, "readDirect/readBank/readLong/readStack" },
};
static void test_values(void) {
  for (unsigned i = 0; i < sizeof value_rows / sizeof value_rows[0]; i++) {
    const ValueRow *v = &value_rows[i];
    const DevEmRule *r;
    const DevExecUnit *u = em_scpu_unit_for(v->model);
    if (!emr_unit_find(u, v->id, &r, NULL)) { expect(0, "a cited value row is in the unit"); continue; }
    if (v->value != -1) expect(r->kind == EM_RK_VALUE && r->value == v->value, "a cited value row's value");
    expect(r->cite && strstr(r->cite, v->cite), "a cited value row's citation");
  }
}

int main(void) {
  test_resolved_equals_compiled(); test_structure(); test_hash(); test_values();
  printf("em_insn_rules: %d failure(s)\n", fails);
  return fails ? 1 : 0;
}
