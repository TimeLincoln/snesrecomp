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
 *   END <nvar>
 * Built and run by shape_facts.py with the same sources the shape tests link. */
#include <stdio.h>
#include <stdlib.h>
#include "shape65.h"
#include "shape65_variants.h"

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
  printf("END %u\n", nk);
  free(k);
  return 0;
}
