/* shape65_facts: the 65816 shape-table facts the new compiler's front end reads (recompiler/newcore/shape_facts.py, designs/frontend.md §0).
 *
 * Game-independent and generated from the tables only (never written by hand, never derived from an addressing-mode rule in the compiler):
 *   MODEL <name> <hash16>               every registered model, in registry order (the hash names the table the facts came from)
 *   PAIR <behavior> <timing> <hash16>   every (behavior, timing) pair of the registered models, behavior-major in registry order: the hash of
 *                                       the pair's 65816 table (shape65_for_pair; a pure pair's is its MODEL hash). The module records them: the
 *                                       runner binds it only under a pair it lists, with the same hash (spec 6.9, 6.14)
 *   OP <op> <mode> <mask> <cycles>      per opcode and aot_shape_mode: the runtime extras that change the entry under ANY model (OR of
 *                                       shape65_extras_mask), and the most bus cycles of any of its entries (any model, any extras: a count
 *                                       of accesses, behavior not timing; for the block caps of core_bridge / d_compose)
 *   VAR <key8> <extras> <ngroups> <g0> <g1> ...   the behavior-variant keys (shape65_variant_keys over every model; timing ignored)
 *   RULES <model> <engine> <hash16>              the S-CPU unit's instruction-behavior rows of the model (insn_rules.h, em_engines.h SCPU_R_IR_*), resolved over its base; <engine> is the
 *                                       compiled interpreter instance whose rows equal them ("none": no variant runs these rows)
 *   IDLE <model> after|irq|end <op>:<n> ...   R1 idle rows (nonzero entries): internal cycles after the opcode fetch, the idleIRQ opcodes, internal cycles at the end
 *   SW <model> <name> <value>           R3 switches: dpx_e_ptr, rmw_e_internal, entry_ends_wait, plb_e_pull
 *   INTP <model> <kind> <and> <or>      the P byte an emulation-mode interrupt entry pushes: (P & and) | or, kind irq nmi brk cop
 *   OPMODE <model> <mode> x256          R2: the mode (IR_M_* name) of every opcode
 *   PROG <model> <mode> <step> ...      R2: the mode's step program, each step KIND:COND:RULE:ARG (IR_K_* / IR_C_* / IR_A_* names, the argument a number); an empty program has no row
 *   REF <op> <switch> ...               the switches an opcode reads (in emulation mode)
 *   END <nvar>
 * Built and run by shape_facts.py with the same sources the shape tests link. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape65.h"
#include "shape65_variants.h"
#include "em_engines.h"

#define X(n) #n,
static const char *const ir_mode_name[] = { IR_MODES(X) };
static const char *const ir_kind_name[] = { IR_KINDS(X) };
static const char *const ir_cond_name[] = { IR_CONDS(X) };
static const char *const ir_rule_name[] = { IR_RULES(X) };
#undef X

int main(void) {
  shape_models_register_builtins();
  const Shape65Table *t[S65V_MAX_MODELS];
  unsigned n = shape_model_count();
  if (n > S65V_MAX_MODELS) n = S65V_MAX_MODELS;
  for (unsigned i = 0; i < n; i++) {
    const ShapeModel *m = shape_model_at(i);
    t[i] = shape65_for(m);
    printf("MODEL %s %016llx\n", m->name, (unsigned long long)shape65_hash(t[i]));
  }
  for (unsigned i = 0; i < n; i++)
    for (unsigned j = 0; j < n; j++) {
      const ShapeModel *bm = shape_model_at(i), *tm = shape_model_at(j);
      const Shape65Table *p = shape65_for_pair(bm, tm);
      if (!p) return 1;
      printf("PAIR %s %s %016llx\n", bm->name, tm->name, (unsigned long long)shape65_hash(p));
    }
  for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
      unsigned mask = 0, cyc = 0;
      for (unsigned i = 0; i < n; i++) {
        mask |= shape65_extras_mask(t[i], (uint8_t)op, mode);
        for (unsigned x = 0; x < S65_X_COUNT; x++) {
          const S65Shape *s = shape65_lookup(t[i], S65_KEY(op, mode, S65_CLS_INSN, 0), x);
          if (s && s->sh.n > cyc) cyc = s->sh.n;
        }
      }
      printf("OP %u %u %u %u\n", op, mode, mask, cyc);
    }
  unsigned cap = 1u << 16;
  S65VariantKey *k = malloc(cap * sizeof *k);
  if (!k) return 1;
  const unsigned nk = shape65_variant_keys(t, n, k, cap);
  for (unsigned i = 0; i < nk && i < cap; i++) {
    printf("VAR %08X %u %u", k[i].key, k[i].extras, k[i].ngroups);
    for (unsigned j = 0; j < n; j++) printf(" %u", k[i].group[j]);
    putchar('\n');
  }
  for (unsigned i = 0; i < n; i++) {
    const ShapeModel *m = shape_model_at(i);
    InsnRules r;
    if (!em_scpu_insn_rules(em_scpu_unit_for(m->name), &r)) return 1;
    printf("RULES %s %s %016llx\n", m->name, !memcmp(&r, &insn_rules_bsnes, sizeof r) ? "bsnes" : !memcmp(&r, &insn_rules_mesence, sizeof r) ? "mesence" : !memcmp(&r, &insn_rules_fpga, sizeof r) ? "fpga" : "none", (unsigned long long)ir_hash(&r));
    const struct { const char *nm; const uint8_t *row; } rows[3] = { { "after", r.idle_after }, { "irq", r.idle_irq }, { "end", r.idle_end } };
    for (unsigned k = 0; k < 3; k++) {
      printf("IDLE %s %s", m->name, rows[k].nm);
      for (unsigned op = 0; op < 256; op++) if (rows[k].row[op]) printf(" %u:%u", op, rows[k].row[op]);
      putchar('\n');
    }
    printf("SW %s dpx_e_ptr %u\nSW %s rmw_e_internal %u\nSW %s entry_ends_wait %u\nSW %s plb_e_pull %u\n", m->name, r.dpx_e_ptr, m->name, r.rmw_e_internal, m->name, r.entry_ends_wait, m->name, r.plb_e_pull);
    printf("OPMODE %s", m->name);
    for (unsigned op = 0; op < 256; op++) printf(" %s", ir_mode_name[r.op_mode[op]]);
    putchar('\n');
    for (unsigned md = 0; md < IR_NMODES; md++) {
      if (!r.prog[md].step[0].kind) continue;
      printf("PROG %s %s", m->name, ir_mode_name[md]);
      for (unsigned i = 0; i < IR_MAXSTEPS && r.prog[md].step[i].kind; i++) {
        const IrStep *st = &r.prog[md].step[i];
        printf(" %s:%s:%s:%u", ir_kind_name[st->kind], ir_cond_name[st->cond], ir_rule_name[st->rule], st->arg);
      }
      putchar('\n');
    }
    static const char *const kinds[IR_INT_KINDS] = { "irq", "nmi", "brk", "cop" };
    for (unsigned k = 0; k < IR_INT_KINDS; k++) printf("INTP %s %s %u %u\n", m->name, kinds[k], r.int_p_and[k], r.int_p_or[k]);
  }
  for (unsigned op = 0; op < 256; op++) {
    const unsigned f = ir_op_refs(&insn_rules_bsnes, (uint8_t)op);
    if (!f) continue;
    printf("REF %u", op);
    if (f & IR_REF_DPX_E) printf(" dpx_e_ptr");
    if (f & IR_REF_RMW_E) printf(" rmw_e_internal");
    if (f & IR_REF_PLB_E) printf(" plb_e_pull");
    putchar('\n');
  }
  printf("END %u\n", nk);
  free(k);
  return 0;
}
