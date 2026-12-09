#include "dsp1_mesence.h"
#include <string.h>

const ChipClockRatio dsp1_mesence_ratio = { 21477270u, 7600000u };   /* SnesConsole.cpp:214 over NecDsp.cpp:42 */

static Dsp1ShapeTable g_t;
static int g_built;
const Dsp1ShapeTable *dsp1_mesence_table(void) {
  if (!g_built) {
    memset(&g_t, 0, sizeof g_t);
    g_t.which = (SnesTimingRef)2;   /* SHAPE_REF_MESENCE */
    for (unsigned c = 0; c < DSP1_CLASSES; c++) {
      g_t.shape[c].cycles = 1;   /* NecDsp.cpp:178 CycleCount++ after every class's handler (166-171) */
      /* step row (spec 5.3 STEP EDGES): Run() tests its target between instructions and every instruction is one step (NecDsp.cpp:166-178), so one row at offset 0 */
      g_t.nedge[c] = 1;
      g_t.edge[c][0] = (QmEdge){ 0, QM_ANY_EVENT, 0, QM_EDGE_MEMBER_END };
    }
    g_t.hash = dsp1_shape_table_hash(&g_t);
    g_built = 1;
  }
  return &g_t;
}

static const void *desc_lookup(const void *table, uint32_t key, unsigned extras) { (void)extras; return dsp1_shape_lookup(table, key); }
static uint32_t desc_length(const void *table, uint32_t key, unsigned extras) {
  (void)extras;
  const Dsp1Shape *s = dsp1_shape_lookup(table, key);
  return s ? (uint32_t)chip_to_master_floor(&dsp1_mesence_ratio, s->cycles) : 0;
}
static QmShapeTable g_desc;
const QmShapeTable *dsp1_mesence_descriptor(void) {
  if (!g_desc.name) {
    const Dsp1ShapeTable *t = dsp1_mesence_table();
    g_desc = (QmShapeTable){ "dsp1", QM_SHAPE_INSN, DSP1_CLASSES, t->hash, t, desc_lookup, dsp1_shape_edges, desc_length, NULL };
  }
  return &g_desc;
}
int dsp1_mesence_register(void) {
  DeviceShapeSet *s = device_shape_set("dsp1", SHAPE_REF_MESENCE);
  if (!s) return -1;
  s->ratio = dsp1_mesence_ratio;
  int bad = device_shape_register("dsp1", SHAPE_REF_MESENCE, dsp1_mesence_descriptor());
  bad |= device_shape_mark("dsp1", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}
