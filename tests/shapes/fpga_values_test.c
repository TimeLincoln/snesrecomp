/* The fpga timing tables take the fpga core's values where the old core never modeled them (spec 1.3a, D6, D3; facts/dma-fpga-sim.md):
 *   general DMA: set-up 2 (bsnes 8), the body starts at the first t = 7 mod 8 strictly after the preempted cycle's start (bsnes: t = 0 mod 8),
 *     refresh counted in the CPU resume rounding; HDMA fixed part 9 (bsnes 8);
 *   refresh request point 526 + (line_start & 7) (bsnes 538 - (line_start & 7)); HDMA line request = HBLANK rise at 1092 (bsnes 1104); HDMA init
 *     position measured around 24..31 (bsnes 12 + (line_start & 7)), assumed from the same facts;
 *   HDMA is seen at ONE point, cycle start + 3 clocks (SHP_CHK_START_PLUS), for every cycle kind and length; no end-of-cycle check, lag 1.
 * bsnes is unchanged. The checks of the HDMA rule are the facts file's cases: a request at clock 0..2 of a cycle halts after 2 cycle ends, at 3.. after 3. */
#include <stdio.h>
#include <string.h>
#include "snes/shape_model.h"
#include "snes/shapes/dma_shape.h"
#include "snes/shapes/halt_shapes.h"
#include "snes/shapes/device_shapes.h"

static int fails;
#define expect(c, m) do { if (!(c)) { fails++; fprintf(stderr, "FAIL line %d: %s\n", __LINE__, m); } } while (0)

static const DmaShape *dshape(ShapeRef r, uint8_t kind) { unsigned n; const DmaShape *t = scpu_dma_shapes(r, &n); return dma_shape_find(t, n, kind); }
static const HaltShape *hshape(ShapeRef r, HaltRole role) { unsigned n; const HaltShape *t = scpu_halt_shapes(r, &n); return halt_shape_find(t, n, role); }

static void test_dma(void) {
  const DmaShape *b = dshape(SHAPE_REF_BSNES, QM_UNIT_DMA_GENERAL), *f = dshape(SHAPE_REF_FPGA, QM_UNIT_DMA_GENERAL);
  expect(b->setup_clocks == 8 && b->align_offset == 0 && b->refresh_in_resume_rounding == 0, "bsnes general DMA unchanged");
  expect(f->setup_clocks == 2 && f->align_offset == 1 && f->refresh_in_resume_rounding == 1, "fpga: set-up 2, body at t = 7 mod 8, refresh in the resume rounding");
  expect(scpu_dma_shapes_hash(SHAPE_REF_BSNES) != scpu_dma_shapes_hash(SHAPE_REF_FPGA), "the references no longer share the table");
  /* stretch D = 2 + 8 nch + 8 N: nch = 1 n = 1 -> 18, nch = 1 n = 4 -> 42, nch = 2 N = 2 -> 34 (facts "General DMA") */
  uint32_t one[1] = { 1 }, four[1] = { 4 }, two2[2] = { 1, 1 };
  expect(f->setup_clocks + dma_shape_body_clocks(f, 1, one) == 18 && f->setup_clocks + dma_shape_body_clocks(f, 1, four) == 42 && f->setup_clocks + dma_shape_body_clocks(f, 2, two2) == 34, "fpga stretch D");
  expect(b->setup_clocks + dma_shape_body_clocks(b, 1, one) == 24, "bsnes stretch (8 + 8 + 8)");
  /* the start: first t = 7 mod 8 strictly after S: align in 1..8 */
  for (uint64_t s = 0; s < 16; s++) {
    uint64_t setup, tail;
    dma_shape_halt_clocks(f, s, 16, 6, &setup, &tail);
    const uint64_t align = setup - f->setup_clocks;
    expect(align >= 1 && align <= 8 && ((s + align) & 7) == 7, "fpga body starts at t = 7 mod 8 after S");
    dma_shape_halt_clocks(b, s, 16, 6, &setup, &tail);
    expect(((s + setup - b->setup_clocks) & 7) == 0, "bsnes body starts at t = 0 mod 8");
  }
  /* the halt total is the strict ceil to the preempted cycle's grid */
  { uint64_t s, t; const uint64_t tot = dma_shape_halt_clocks(f, 0, 16, 6, &s, &t); expect(tot % 6 == 0 && tot > s + 16 && t >= 1 && t <= 6, "tail 1..cc"); }
  /* HDMA fixed part */
  expect(dshape(SHAPE_REF_BSNES, QM_UNIT_DMA_HDMA)->setup_clocks == 8 && dshape(SHAPE_REF_FPGA, QM_UNIT_DMA_HDMA)->setup_clocks == 9, "HDMA fixed part 8 / 9");
  expect(dshape(SHAPE_REF_FPGA, QM_UNIT_DMA_HDMA)->halt_overhead_unplaced == dshape(SHAPE_REF_BSNES, QM_UNIT_DMA_HDMA)->halt_overhead_unplaced + 1, "unplaced overhead follows the fixed part");
}

static void test_halts(void) {
  for (uint64_t ls = 1364 * 3; ls < 1364 * 3 + 16; ls += 1) {
    expect(halt_shape_point_on_line(hshape(SHAPE_REF_BSNES, HALT_ROLE_REFRESH), ls) == ls + 538 - (ls & 7), "bsnes refresh point");
    expect(halt_shape_point_on_line(hshape(SHAPE_REF_FPGA, HALT_ROLE_REFRESH), ls) == ls + 526 + (ls & 7), "fpga refresh point 526 + (line_start & 7)");
  }
  expect(hshape(SHAPE_REF_BSNES, HALT_ROLE_HDMA_LINE)->pos_base == 1104 && hshape(SHAPE_REF_FPGA, HALT_ROLE_HDMA_LINE)->pos_base == 1092, "HDMA line request 1104 / 1092");
  expect(hshape(SHAPE_REF_BSNES, HALT_ROLE_HDMA_INIT)->pos_base == 12 && hshape(SHAPE_REF_FPGA, HALT_ROLE_HDMA_INIT)->pos_base == 24, "HDMA init position 12 / 24 (fpga assumed from 24..32)");
  expect(hshape(SHAPE_REF_FPGA, HALT_ROLE_REFRESH)->length_clocks == 40, "refresh 40");
}

/* the first row of the edge list, in offset order, that serves a request seen at `p` for `kind` (as qm_unit_find_edge_default) */
/* p is relative to the unit's start (negative: in the previous unit); prev_len = QmUnit.prev_cycle_len (0 unknown: the QM_EDGE_PREV_CYCLE rows are skipped) */
static int landing_prev(const QmEdge *e, unsigned n, int64_t p, QmKind kind, uint32_t prev_len, uint32_t *at) {
  const uint64_t bit = QM_EVENT_BIT(kind);
  for (unsigned i = 0; i < n; i++) {
    int64_t back = e[i].back;
    if (e[i].flags & QM_EDGE_PREV_CYCLE) { if (!prev_len) continue; back = (int64_t)e[i].back + prev_len - (e[i].flags >> 8); }
    if ((e[i].cut_mask & bit) && (int64_t)e[i].offset - back >= p) { *at = e[i].offset; return 1; }
  }
  return 0;
}
static int landing(const QmEdge *e, unsigned n, uint64_t p, QmKind kind, uint32_t *at) { return landing_prev(e, n, (int64_t)p, kind, 0, at); }
static void test_hdma_rule(void) {
  ShapeModel *f = shape_model_find("fpga"), *b = shape_model_find("bsnes");
  static const unsigned lens[][4] = { { 8, 8, 8, 8 }, { 6, 6, 6, 6 }, { 12, 6, 8, 12 }, { 6, 12, 6, 8 } };
  for (unsigned c = 0; c < 4; c++) {
    ShapeCyc cy[4]; uint32_t end[4]; uint32_t t = 0;
    for (unsigned j = 0; j < 4; j++) { cy[j] = (ShapeCyc){ (uint8_t)lens[c][j], (uint8_t)(j < 3), (uint8_t)(j == 3), 0, 1 }; t += lens[c][j]; end[j] = t; }
    QmEdge rows[64]; uint32_t length;
    const unsigned n = shape_policy_edges(f, cy, 4, rows, 64, &length);
    expect(n != ~0u && length == t, "fpga rows");
    for (unsigned j = 0; j + 2 < 4; j++) {
      const uint32_t start = j ? end[j - 1] : 0;
      for (uint32_t pos = 0; pos < lens[c][j]; pos++) {
        uint32_t at = 0;
        const int ok = landing(rows, n, start + pos, QM_EVENT_HALT_HDMA, &at);
        if (pos <= 2) expect(ok && at == end[j + 1], "request at clock 0..2: halt after 2 cycle ends (the end of the next cycle)");
        else expect(ok && at == end[j + 2], "request at clock 3..: halt after 3 cycle ends");
      }
    }
    /* a request in the previous unit's last cycle (prev_len 6, 8 or 12): clock 0..2 of it lands at the end of this unit's first cycle, clock 3.. at the end of the second */
    for (unsigned pl = 6; pl <= 12; pl += pl == 6 ? 2 : 4) for (uint32_t pos = 0; pos < pl; pos++) {
      uint32_t at = 0;
      expect(landing_prev(rows, n, (int64_t)pos - (int64_t)pl, QM_EVENT_HALT_HDMA, pl, &at) && at == (pos <= 2 ? end[0] : end[1]), "carried request: clock 0..2 of the previous last cycle lands after 1 more cycle end, 3.. after 2");
    }
    /* no end-of-cycle check and no 'read end - 4' point: every HDMA row's `back` reaches to a cycle start + 2, never a cycle end */
    for (unsigned i = 0; i < n; i++) if (rows[i].cut_mask & QM_EVENT_BIT(QM_EVENT_HALT_HDMA)) {
      const uint32_t chk = rows[i].offset - rows[i].back;   /* the latest request it serves */
      if (rows[i].flags & QM_EDGE_PREV_CYCLE) continue;   /* relative to the previous unit's last cycle start */
      int ok = 0; for (unsigned j = 0; j < 4; j++) ok |= chk == (j ? end[j - 1] : 0) + 2;
      expect(ok, "every fpga HDMA row serves requests up to a cycle start + 2");
    }
    /* refresh and DMA keep the end-of-cycle rule */
    uint32_t at = 0;
    expect(landing(rows, n, end[0], QM_EVENT_HALT_REFRESH, &at) && at == end[0], "fpga refresh lands at the first cycle end at or after the request");
  }
  /* bsnes keeps its END + READ_PRE rule: a request at a read's last 4 clocks is seen there */
  ShapeCyc cy[3] = { { 8, 1, 0, 0, 1 }, { 8, 1, 0, 0, 1 }, { 8, 1, 0, 0, 1 } }; QmEdge rows[32]; uint32_t length;
  const unsigned n = shape_policy_edges(b, cy, 3, rows, 32, &length);
  uint32_t at;
  expect(landing(rows, n, 8, QM_EVENT_HALT_HDMA, &at) && at == 16 && landing(rows, n, 9, QM_EVENT_HALT_HDMA, &at) && at == 24 && landing(rows, n, 12, QM_EVENT_HALT_HDMA, &at) && at == 24,
         "bsnes unchanged: seen at every cycle end (and a read's end - 4), taken at the end of the next cycle");
  { unsigned pre = 0; for (unsigned i = 0; i < n; i++) pre += rows[i].cut_mask & QM_EVENT_BIT(QM_EVENT_HALT_REFRESH) && rows[i].offset % 8 == 4; expect(pre == 3, "bsnes refresh keeps its mid-read rows (D7: the stall lands 4 clocks before a read's end)"); }
  expect(f->notes && strstr(f->notes, "D3") && strstr(f->notes, "verification"), "fpga model notes say the within-instruction landing is under verification (D3)");
  expect(f->notes && strstr(f->notes, "Assumed"), "the unmeasured fpga HDMA init and HDMA-during-DMA edges are noted as assumed");
}

int main(void) {
  test_dma(); test_halts(); test_hdma_rule();
  if (fails) return 1;
  puts("fpga_values_test: PASS");
  return 0;
}
