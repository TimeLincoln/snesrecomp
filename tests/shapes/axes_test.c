/* Behavior and timing axes (spec 6.2a/6.2b) in the DMA and halt tables:
 *  - the behavior fields (flags, overrides) of every shape are equal in both references: every bsnes/fpga difference in these tables is timing;
 *  - the fields in which the two sets differ are exactly the ones ref_diffs() lists as in_old_core (and axis timing);
 *  - dma_shape_compose builds mixed presets: {bsnes behavior, fpga timing} has bsnes flags/overrides and fpga numbers, and the pure pairs
 *    reproduce the pure sets (hash-identical);
 *  - the per-axis environment switches override the combined one. */
#include "snes/shapes/dma_shape.h"
#include "snes/shape_model.h"
#include "snes/shapes/halt_shapes.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int fails;
#define expect(c, m) do { if (!(c)) { fails++; fprintf(stderr, "FAIL: %s\n", m); } } while (0)
const DmaShape *scpu_dma_shapes(ShapeRef, unsigned *); const DmaShape *sa1_dma_shapes(ShapeRef, unsigned *);
const DmaShape *sdd1_dma_shapes(ShapeRef, unsigned *); const DmaShape *cx4_dma_shapes(ShapeRef, unsigned *);

static void same_behavior(const char *dev, const DmaShape *(*f)(ShapeRef, unsigned *)) {
  unsigned nb, nf; const DmaShape *b = f(SHAPE_REF_BSNES, &nb), *x = f(SHAPE_REF_FPGA, &nf);
  expect(nb == nf, "same entries per reference");
  for (unsigned i = 0; i < nb; i++) {
    if (b[i].flags != x[i].flags || b[i].overrides != x[i].overrides) fprintf(stderr, "%s %s: behavior differs\n", dev, b[i].name);
    expect(b[i].flags == x[i].flags && b[i].overrides == x[i].overrides, "behavior fields equal across references");
    DmaShape m, n;
    dma_shape_compose(&b[i], &x[i], &m);   /* bsnes behavior, fpga timing */
    dma_shape_compose(&x[i], &b[i], &n);   /* fpga behavior, bsnes timing */
    expect(dma_shape_hash(0, &m) == dma_shape_hash(0, &x[i]) && dma_shape_hash(0, &n) == dma_shape_hash(0, &b[i]), "pure pairs reproduce the pure sets (behavior equal)");
    DmaShape fb = x[i]; fb.overrides |= 1u << 20;   /* a model with its own behavior override */
    dma_shape_compose(&fb, &b[i], &m);
    expect(m.overrides == fb.overrides && m.slot_clocks == b[i].slot_clocks && m.setup_clocks == b[i].setup_clocks && m.src_adjust_dst_ram == b[i].src_adjust_dst_ram, "mixed pair: behavior from one, numbers from the other");
  }
}
static unsigned differing_fields(const DmaShape *a, const DmaShape *b, const char **names, unsigned max) {
  unsigned n = 0;
#define F(x) if (memcmp(&a->x, &b->x, sizeof a->x) && n < max) names[n++] = #x
  F(clock_num); F(clock_den); F(align_offset); F(refresh_in_resume_rounding); F(align_grid); F(setup_clocks); F(setup_unplaced); F(edge_write_end); F(edge_next); F(edge_preempted); F(channel_clocks); F(slot_clocks);
  F(slot_by_kind); F(lead_by_kind); F(access_base); F(src_adjust_dst_ram); F(src_adjust_min_wait); F(reload_indirect_clocks); F(terminated_reads_alone);
  F(terminated_reads_later); F(halt_overhead_unplaced); F(unit_bytes); F(b_offset); F(end_grid_preempted); F(end_clocks); F(cut_setup); F(cut_slot); F(cut_end); F(edge_granularity); F(native.landing); F(native.nested); F(native.same_edge); F(native.device);
#undef F
  return n;
}
int main(void) {
  same_behavior("scpu", scpu_dma_shapes); same_behavior("sa1", sa1_dma_shapes); same_behavior("sdd1", sdd1_dma_shapes); same_behavior("cx4", cx4_dma_shapes);
  /* the numeric differences between the references, per device, against the list */
  const RefDiff *rd; const unsigned nrd = ref_diffs(&rd);
  const DmaShape *(*fn[4])(ShapeRef, unsigned *) = { scpu_dma_shapes, sa1_dma_shapes, sdd1_dma_shapes, cx4_dma_shapes };
  const char *dev[4] = { "scpu", "sa1", "sdd1", "cx4" };
  for (unsigned d = 0; d < 4; d++) {
    unsigned n; const DmaShape *b = fn[d](SHAPE_REF_BSNES, &n), *x = fn[d](SHAPE_REF_FPGA, &n);
    for (unsigned i = 0; i < n; i++) {
      const char *names[32]; const unsigned k = differing_fields(&b[i], &x[i], names, 32);
      for (unsigned j = 0; j < k; j++) {
        int listed = 0;
        for (unsigned r = 0; r < nrd; r++) if (!strcmp(rd[r].device, dev[d]) && rd[r].in_old_core && rd[r].axis == REF_DIFF_TIMING && !strcmp(rd[r].field, names[j])) listed = 1;
        if (!listed) fprintf(stderr, "%s %s: %s differs and is not listed\n", dev[d], b[i].name, names[j]);
        expect(listed, "every differing field is listed as timing");
      }
    }
  }
  /* and every in_old_core entry is a real difference: DMA field or halt native column */
  { unsigned hn; const HaltShape *hb = scpu_halt_shapes(SHAPE_REF_BSNES, &hn), *hf = scpu_halt_shapes(SHAPE_REF_FPGA, &hn);
    int dma_seen = 0, halt_seen = 0;
    for (unsigned i = 0; i < hn; i++) {
      if (hb[i].native_seen_read_lead != hf[i].native_seen_read_lead) halt_seen |= 1;
      if (hb[i].native_publish_rule != hf[i].native_publish_rule) halt_seen |= 2;
      /* the old-core columns are equal across references */
      expect(hb[i].seen_check_read_lead == hf[i].seen_check_read_lead && (hb[i].role == HALT_ROLE_REFRESH || hb[i].publish_rule == hf[i].publish_rule) && (hb[i].role == HALT_ROLE_HDMA_INIT || hb[i].init_event_cycles == hf[i].init_event_cycles) && hb[i].length_clocks == hf[i].length_clocks, "halt old-core columns equal across references (the positions differ by design: listed)");
    }
    unsigned n; const DmaShape *cb = cx4_dma_shapes(SHAPE_REF_BSNES, &n), *cf = cx4_dma_shapes(SHAPE_REF_FPGA, &n);
    dma_seen = cb[0].src_adjust_dst_ram != cf[0].src_adjust_dst_ram;
    expect(dma_seen && halt_seen == 3, "the listed differences exist in the tables"); }
  for (unsigned r = 0; r < nrd; r++) expect(rd[r].evidence && *rd[r].evidence && rd[r].bsnes && rd[r].fpga, "each difference has values and evidence");
  /* switches */
  unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_TIMING_REF");
  ShapePreset p = shape_preset_from_env(); expect(p.behavior == SHAPE_REF_BSNES && p.timing == SHAPE_REF_BSNES, "default bsnes pair");
  setenv("SNESRECOMP_TIMING_REF", "fpga", 1); p = shape_preset_from_env(); expect(p.behavior == SHAPE_REF_FPGA && p.timing == SHAPE_REF_FPGA, "combined fpga");
  setenv("SNESRECOMP_EXEC_MODEL", "bsnes", 1); p = shape_preset_from_env(); expect(p.behavior == SHAPE_REF_BSNES && p.timing == SHAPE_REF_FPGA, "per-axis behavior override");
  setenv("SNESRECOMP_COST_MODEL", "bsnes", 1); setenv("SNESRECOMP_EXEC_MODEL", "fpga", 1); p = shape_preset_from_env(); expect(p.behavior == SHAPE_REF_FPGA && p.timing == SHAPE_REF_BSNES, "per-axis timing override");
  setenv("SNESRECOMP_TIMING_REF", "junk", 1); unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL"); p = shape_preset_from_env(); expect(p.behavior == SHAPE_REF_BSNES, "unknown value is bsnes");
  if (fails) return 1;
  puts("axes_test: PASS");
  return 0;
}
