/* The SA-1's instruction tables of the bsnes and fpga models: see sa1_insn_shapes.h. */
#include "sa1_insn_shapes.h"
#include "sa1_mesence.h"
#include "device_shapes.h"
#include "../shape_model.h"
#include <stdlib.h>
#include <string.h>

/* The nominal SA-1 cycle: one SA-1 clock, 2 master clocks (sa1_timing.c SA1_E_CYCLE); the run-time costs are the bus row's. Private to these tables. */
static const ShapeBusRule k_bus[] = { { 0x00, 0xff, 0x0000, 0xffff, 2, 2 } };
/* One private model per behavior: the cycle lists are the behavior model's (its behavior-axis overrides, copied at first use: fpga's WAI; bsnes has none), the
 * nominal timing the SA-1's (user decision 2026-12-09: each model's SA-1 table is built from its own behavior's sequences). */
static ShapeModel k_model[2] = {
  { .name = "sa1.insn", .bus = k_bus, .nbus = 1, .internal_clocks = 2,
    .notes = "the SA-1's 65816 under bsnes behavior: every cycle one SA-1 clock nominally; access costs are run-time costs of the bus row's conflict model" },
  { .name = "sa1.insn.fpga", .bus = k_bus, .nbus = 1, .internal_clocks = 2,
    .notes = "the SA-1's 65816 under fpga behavior (the MiSTer 65816 core: bsnes plus WAI): every cycle one SA-1 clock nominally; access costs are run-time costs of the bus row's conflict model" },
};
static S65Override s_ov[2][16];
unsigned sa1_insn_behavior_overrides(const char *model, S65Override *buf, unsigned cap) {
  const ShapeModel *m = shape_model_find(model);
  unsigned n = 0;
  if (m) for (unsigned i = 0; i < m->n_insn_overrides; i++) if (m->insn_overrides[i].axis == S65_OV_BEHAVIOR) { if (n == cap) abort(); buf[n++] = m->insn_overrides[i]; }
  return n;
}

#define MAX_STEPS 17
static QmEdge s_edges[MAX_STEPS + 1][MAX_STEPS];
static unsigned s_nedges[MAX_STEPS + 1];
static const Shape65Table *s_base[2];   /* bsnes, fpga */
static S65Shape s_entry[2][AOT_MODES];   /* bsnes: the IRQ [0] and NMI [1] entries without the vector reads */
static uint64_t s_hash[2];
static int s_ready;

static void ready(void) {
  if (s_ready) return;
  s_ready = 1;
  for (unsigned r = 0; r < 2; r++) {
    k_model[r].n_insn_overrides = sa1_insn_behavior_overrides(r ? "fpga" : "bsnes", s_ov[r], 16);
    k_model[r].insn_overrides = k_model[r].n_insn_overrides ? s_ov[r] : NULL;
    s_base[r] = shape65_for(&k_model[r]);
    if (!s_base[r]) abort();
  }
  for (unsigned n = 0; n <= MAX_STEPS; n++) {
    const unsigned rows = n ? n : 1u;
    s_nedges[n] = rows;
    for (unsigned i = 0; i < rows; i++) s_edges[n][i] = (QmEdge){ 2u * i, i == 0 ? QM_ANY_EVENT : 0u, 0u, i == 0 ? QM_EDGE_MEMBER_END : 0u };
  }
  for (unsigned c = 0; c < 2; c++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
    const S65Shape *e = shape65_lookup(s_base[0], S65_KEY(0, mode, c ? S65_CLS_NMI : S65_CLS_IRQ, 0), 0);
    /* the shared entry ends with its vector read (one data access, a word: its last two cycles); anything else is a table this code does not know */
    if (!e || e->sh.n < 3 || e->sh.c[e->sh.n - 1].kind != AOT_CY_DATA_READ || e->sh.c[e->sh.n - 2].kind != AOT_CY_DATA_READ ||
        e->sh.c[e->sh.n - 1].idx != e->sh.c[e->sh.n - 2].idx || e->sh.n_data != e->sh.c[e->sh.n - 1].idx + 1u) abort();
    s_entry[c][mode] = *e;
    s_entry[c][mode].sh.n -= 2; s_entry[c][mode].sh.n_data -= 1; s_entry[c][mode].used = s_entry[c][mode].sh.n;
    memset(&s_entry[c][mode].sh.c[s_entry[c][mode].sh.n], 0, 2 * sizeof s_entry[c][mode].sh.c[0]);
  }
  for (unsigned r = 0; r < 2; r++) {   /* 0 bsnes, 1 fpga */
    uint64_t h = shape_hash_str(SHAPE_HASH_INIT, r ? "65816.sa1.fpga" : "65816.sa1.bsnes");
    h = shape_hash_mix(h, shape65_hash(s_base[r]));
    for (unsigned n = 0; n <= MAX_STEPS; n++)
      for (unsigned i = 0; i < s_nedges[n]; i++) { h = shape_hash_mix(h, s_edges[n][i].offset); h = shape_hash_mix(h, s_edges[n][i].cut_mask); h = shape_hash_mix(h, s_edges[n][i].flags); }
    if (!r) for (unsigned c = 0; c < 2; c++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
      const AotShape *s = &s_entry[c][mode].sh;
      h = shape_hash_mix(h, s->n);
      for (unsigned i = 0; i < s->n; i++) { h = shape_hash_mix(h, s->c[i].kind); h = shape_hash_mix(h, s->c[i].idx); }
    }
    s_hash[r] = h;
  }
}

static const S65Shape *lookup_ref(unsigned fpga, uint32_t key, unsigned extras) {
  ready();
  const unsigned cls = (key >> 11) & 7, mode = (key >> 8) & 7;
  if (!fpga && (cls == S65_CLS_IRQ || cls == S65_CLS_NMI) && mode < AOT_MODES && (key & 0xffu) == 0 && !(key >> 16)) {
    if (!shape65_lookup(s_base[0], key, extras)) return NULL;
    return &s_entry[cls == S65_CLS_NMI][mode];
  }
  return shape65_lookup(s_base[fpga], key, extras);
}
const S65Shape *sa1_insn_lookup(ShapeRef behavior, uint32_t key, unsigned extras) {
  if (behavior == SHAPE_REF_MESENCE) return shape65_lookup(sa1_mesence_insn_base(), key, extras);
  return lookup_ref(behavior == SHAPE_REF_FPGA, key, extras);
}
unsigned sa1_insn_extras_mask(uint8_t op, unsigned mode) { ready(); return shape65_extras_mask(s_base[0], op, mode); }
uint64_t sa1_insn_hash(ShapeRef ref) { if (ref == SHAPE_REF_MESENCE) return sa1_mesence_insn_hash(); ready(); return s_hash[ref == SHAPE_REF_FPGA]; }

static const void *desc_lookup_b(const void *t, uint32_t key, unsigned extras) { (void)t; return lookup_ref(0, key, extras); }
static const void *desc_lookup_f(const void *t, uint32_t key, unsigned extras) { (void)t; return lookup_ref(1, key, extras); }
static uint32_t len_of(const S65Shape *s) { return s ? 2u * s->sh.n : 0u; }
static uint32_t desc_length_b(const void *t, uint32_t key, unsigned extras) { (void)t; return len_of(lookup_ref(0, key, extras)); }
static uint32_t desc_length_f(const void *t, uint32_t key, unsigned extras) { (void)t; return len_of(lookup_ref(1, key, extras)); }
static const QmEdge *edges_of(const S65Shape *s, unsigned *n) {
  if (!s) { *n = 0; return NULL; }
  unsigned steps = s->sh.n;
  if (steps > MAX_STEPS) steps = MAX_STEPS;
  *n = s_nedges[steps];
  return s_edges[steps];
}
static const QmEdge *desc_edges_b(const void *t, uint32_t key, unsigned extras, unsigned *n) { (void)t; return edges_of(lookup_ref(0, key, extras), n); }
static const QmEdge *desc_edges_f(const void *t, uint32_t key, unsigned extras, unsigned *n) { (void)t; return edges_of(lookup_ref(1, key, extras), n); }
static QmShapeTable g_desc[2];
const QmShapeTable *sa1_insn_descriptor(ShapeRef ref) {
  if (ref == SHAPE_REF_MESENCE) return sa1_mesence_insn_descriptor();
  ready();
  const unsigned f = ref == SHAPE_REF_FPGA;
  if (!g_desc[f].name)
    g_desc[f] = f ? (QmShapeTable){ "65816.sa1.fpga", QM_SHAPE_INSN, shape65_nkeys(s_base[f]), s_hash[1], s_base[1], desc_lookup_f, desc_edges_f, desc_length_f, NULL }
                  : (QmShapeTable){ "65816.sa1.bsnes", QM_SHAPE_INSN, shape65_nkeys(s_base[f]), s_hash[0], s_base[0], desc_lookup_b, desc_edges_b, desc_length_b, NULL };
  return &g_desc[f];
}
int sa1_insn_register(void) {
  return device_shape_register("sa1", SHAPE_REF_BSNES, sa1_insn_descriptor(SHAPE_REF_BSNES)) | device_shape_register("sa1", SHAPE_REF_FPGA, sa1_insn_descriptor(SHAPE_REF_FPGA));
}
