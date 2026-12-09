/* shape65_variants.c: see shape65_variants.h. */
#include "shape65_variants.h"

int shape65_same_access(const S65Shape *a, const S65Shape *b) {
  if (!a || !b) return a == b;
  if (a->sh.n != b->sh.n || a->sh.n_data != b->sh.n_data || a->sh.n_stack != b->sh.n_stack || a->sh.len != b->sh.len || a->used != b->used) return 0;
  for (unsigned c = 0; c < a->sh.n; c++) {
    const AotCycle *x = &a->sh.c[c], *y = &b->sh.c[c];
    if (x->kind != y->kind || x->idx != y->idx || x->word != y->word || x->hi != y->hi) return 0;
  }
  return 1;
}

int shape65_access_string(const S65Shape *s, char *buf, size_t n) {
  if (!n) return 0;
  if (!s) { if (n > 1) { buf[0] = '-'; buf[1] = 0; return 1; } buf[0] = 0; return 0; }
  size_t k = 0;
  for (unsigned c = 0; c < s->sh.n && k + 1 < n; c++) {
    const AotCycle *a = &s->sh.c[c];
    char ch = 'I';
    switch (a->kind) {
    case AOT_CY_FETCH_OP: ch = 'F'; break;
    case AOT_CY_FETCH_OPERAND: ch = 'O'; break;
    case AOT_CY_DATA_READ: ch = 'R'; break;
    case AOT_CY_DATA_WRITE: ch = a->idx == S65_DUMMY_IDX ? 'w' : 'W'; break;
    case AOT_CY_STACK_READ: ch = 's'; break;
    case AOT_CY_STACK_WRITE: ch = 'p'; break;
    default: break;
    }
    buf[k++] = ch;
  }
  buf[k] = 0;
  return (int)k;
}

/* Group the models' entries for one (key, extras); 1 when they differ. */
static int differ(const Shape65Table *const *t, unsigned n, uint32_t key, unsigned extras, S65VariantKey *rec) {
  const S65Shape *rep[S65V_MAX_MODELS];
  unsigned ng = 0;
  for (unsigned i = 0; i < n; i++) {
    const S65Shape *s = shape65_lookup(t[i], key, extras);
    unsigned g = 0;
    while (g < ng && !shape65_same_access(rep[g], s)) g++;
    if (g == ng) rep[ng++] = s;
    rec->group[i] = (uint8_t)g;
  }
  rec->key = key; rec->extras = (uint8_t)extras; rec->ngroups = (uint8_t)ng;
  return ng > 1;
}

unsigned shape65_variant_keys(const Shape65Table *const *t, unsigned n, S65VariantKey *out, unsigned cap) {
  if (!n || n > S65V_MAX_MODELS) return 0;
  unsigned k = 0;
  S65VariantKey r;
#define EMIT() do { if (k < cap) out[k] = r; k++; } while (0)
  for (unsigned op = 0; op < 256; op++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
      for (unsigned x = 0; x < S65_X_COUNT; x++) {
        for (unsigned i = 0; i < S65V_MAX_MODELS; i++) r.group[i] = 0;
        if (differ(t, n, S65_KEY(op, mode, S65_CLS_INSN, 0), x, &r)) EMIT();
      }
      int any = 0;
      for (unsigned i = 0; i < n; i++) any |= shape65_irq_idle_reads_pc(t[i], (uint8_t)op, mode);
      if (any) {
        for (unsigned i = 0; i < S65V_MAX_MODELS; i++) r.group[i] = 0;
        if (differ(t, n, S65_KEY(op, mode, S65_CLS_INSN, S65_X_IRQ), 0, &r)) EMIT();
      }
    }
  for (unsigned cls = S65_CLS_IRQ; cls < S65_CLS_COUNT; cls++)
    for (unsigned mode = 0; mode < AOT_MODES; mode++) {
      for (unsigned i = 0; i < S65V_MAX_MODELS; i++) r.group[i] = 0;
      if (differ(t, n, S65_KEY(0, mode, cls, 0), 0, &r)) EMIT();
    }
#undef EMIT
  return k;
}

#ifdef S65V_MAIN
/* The generator's tool: one line per variant key over every registered behavior model (their pure tables), "key extras ngroups name=group...
 * name=sequence..." (build with -DS65V_MAIN; run_shapes_tests.sh builds and runs it). */
#include <stdio.h>
#include <stdlib.h>
int main(void) {
  shape_models_register_builtins();
  const Shape65Table *t[S65V_MAX_MODELS]; const ShapeModel *m[S65V_MAX_MODELS];
  unsigned n = shape_model_count();
  if (n > S65V_MAX_MODELS) n = S65V_MAX_MODELS;
  for (unsigned i = 0; i < n; i++) { m[i] = shape_model_at(i); t[i] = shape65_for(m[i]); }
  unsigned cap = 1u << 16; S65VariantKey *k = malloc(cap * sizeof *k);
  if (!k) return 1;
  const unsigned nk = shape65_variant_keys(t, n, k, cap);
  for (unsigned i = 0; i < nk && i < cap; i++) {
    printf("%08X %u %u", k[i].key, k[i].extras, k[i].ngroups);
    for (unsigned j = 0; j < n; j++) { char s[32]; shape65_access_string(shape65_lookup(t[j], k[i].key, k[i].extras), s, sizeof s); printf(" %s=%u:%s", m[j]->name, k[i].group[j], s); }
    putchar('\n');
  }
  fprintf(stderr, "%u variant keys over %u behavior models\n", nk, n);
  free(k);
  return 0;
}
#endif
