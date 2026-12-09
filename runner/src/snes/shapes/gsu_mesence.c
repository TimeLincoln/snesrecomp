#include "gsu_mesence.h"
#include <stdlib.h>
#include <string.h>

const ChipClockRatio gsu_mesence_ratio = { 1u, 1u };   /* Gsu.cpp:113-119: clockMultiplier = max(1, GsuClockSpeed / 100) = 1; Gsu.cpp:129: target = master clock * multiplier */

typedef struct GsuTable { Fx3ShapeTable *t; QmEdge *edge; uint32_t *first; uint8_t *n; uint64_t hash; } GsuTable;
static GsuTable g;
static int g_state;

uint64_t gsu_mesence_hash(const Fx3ShapeTable *t) {
  uint64_t h = fx3_shape_table_hash_ratio(t, &gsu_mesence_ratio);
  if (t == g.t) for (unsigned i = 0; i < t->nshape; i++) {
    h = chip_fnv(h, g.n[i], 1);
    for (unsigned e = 0; e < g.n[i]; e++) { const QmEdge *q = &g.edge[g.first[i] + e]; h = chip_fnv(h, q->offset, 4); h = chip_fnv(h, q->cut_mask, 8); h = chip_fnv(h, q->back, 4); h = chip_fnv(h, q->flags, 4); }
  }
  return h;
}

const Fx3ShapeTable *gsu_mesence_table(void) {
  if (g_state) return g_state > 0 ? g.t : NULL;
  g.t = fx3_shape_table_build_variant(1);
  if (!g.t) { g_state = -1; return NULL; }
  const Fx3ShapeTable *t = g.t;
  unsigned rows = 0;
  for (unsigned i = 0; i < t->nshape; i++) { unsigned steps = 0; for (unsigned j = 0; j < t->shape[i].n; j++) steps += t->pool[t->shape[i].first + j].kind == SFX_I_STEP; rows += 1 + steps; }
  g.edge = malloc(sizeof(QmEdge) * (rows ? rows : 1)); g.first = malloc(sizeof(uint32_t) * (t->nshape ? t->nshape : 1)); g.n = malloc(t->nshape ? t->nshape : 1);
  uint32_t at = 0;
  for (unsigned i = 0; i < t->nshape; i++) {
    const Fx3Shape *s = &t->shape[i];
    g.first[i] = at;
    g.edge[at++] = (QmEdge){ 0, QM_ANY_EVENT, 0, QM_EDGE_MEMBER_END };   /* the instruction start: Run() tests the target here (Gsu.cpp:131-133) */
    unsigned cum = 0, ne = 1;
    for (unsigned j = 0; j < s->n; j++) {
      const SfxItem *it = &t->pool[s->first + j];
      if (it->kind != SFX_I_STEP) continue;
      cum += it->clocks;
      if (cum < s->fixed_total) { g.edge[at++] = (QmEdge){ cum, 0, 0, QM_EDGE_RUNTIME }; ne++; }   /* between two Step() calls of the instruction: not cuttable; offset assumes idle buffers */
    }
    g.n[i] = (uint8_t)ne;
  }
  ((Fx3ShapeTable *)t)->hash = gsu_mesence_hash(t);
  g.hash = t->hash;
  g_state = 1;
  return g.t;
}

static const void *desc_lookup(const void *table, uint32_t key, unsigned extras) { return fx3_shape_lookup(table, key, extras); }
static uint32_t desc_length(const void *table, uint32_t key, unsigned extras) {
  const Fx3Shape *s = fx3_shape_lookup(table, key, extras);
  return s ? (uint32_t)chip_to_master_floor(&gsu_mesence_ratio, s->fixed_total) : 0;
}
static const QmEdge *desc_edges(const void *table, uint32_t key, unsigned extras, unsigned *n) {
  const Fx3ShapeTable *t = table;
  const Fx3Shape *s = fx3_shape_lookup(t, key, extras);
  if (!s) return NULL;
  const unsigned i = (unsigned)(s - t->shape);
  *n = g.n[i];
  return &g.edge[g.first[i]];
}
static QmShapeTable g_desc;
const QmShapeTable *gsu_mesence_descriptor(void) {
  const Fx3ShapeTable *t = gsu_mesence_table();
  if (t && !g_desc.name) g_desc = (QmShapeTable){ "gsu", QM_SHAPE_INSN, FX3_KEYS, t->hash, t, desc_lookup, desc_edges, desc_length, NULL };
  return t ? &g_desc : NULL;
}

/* ---- event rows: the FX3 rows (MesenCE's GSU rules) in GSU clocks, with the non-FX3 differences ---- */
#define MC "MesenCE Core/SNES/Coprocessors/GSU/"
static DevEntry s_rows[FX3_E_COUNT];
static DevTable s_ev;
static int s_ev_ready;
static void set(unsigned id, uint32_t length, uint32_t count, const char *src) { s_rows[id].length = length; s_rows[id].count = count; s_rows[id].source = src; }
const DevTable *gsu_mesence_event_table(void) {
  if (s_ev_ready) return &s_ev;
  const DevTable *f = fx3_event_table(DEV_REF_BSNES);
  memcpy(s_rows, f->e, sizeof s_rows);
  for (unsigned i = 0; i < FX3_E_COUNT; i++) if (s_rows[i].unit == DEV_U_FX3_CLOCK) s_rows[i].unit = DEV_U_GSU_CLOCK;   /* the same numbers, one unit = one master clock */
  set(FX3_E_CLOCK_MULT, 1, 0, MC "Gsu.cpp:113-119 (clockMultiplier = max(1, GsuClockSpeed / 100) = 1 without the FX3's x4), :129 (target = master clock * multiplier): one unit = one master clock");
  set(FX3_E_MERGE_CMD_COST, 0, 0, MC "Gsu.Instructions.cpp:205-209 (MERGE merges R7/R8 into the destination: no firmware command)");
  set(FX3_E_MERGE_C2P_NOP, 0, 0, MC "Gsu.Instructions.cpp:205-209 (no firmware commands)");
  set(FX3_E_MERGE_CLEAR_A, 0, 0, MC "Gsu.Instructions.cpp:205-209 (no firmware commands)");
  set(FX3_E_MERGE_CLEAR_B, 0, 0, MC "Gsu.Instructions.cpp:205-209 (no firmware commands)");
  set(FX3_E_MERGE_CLEAR_C, 0, 0, MC "Gsu.Instructions.cpp:205-209 (no firmware commands)");
  set(FX3_E_STOP_R15_ZERO, 0, 0, MC "Gsu.Instructions.cpp:7-11 (R15 = 0 only when _isFx3)");
  set(FX3_E_R15_READ_RUNNING, 1, 0, MC "Gsu.cpp:490-495 (the restriction ends in `_isFx3 && (...)`, so for a non-FX3 GSU it never applies: EVERY register reads normally while running; the Super FX core returns 0 as the manual says: behavior)");
  set(FX3_E_VCR, 0x04, 0, MC "Gsu.cpp:519 (_isFx3 ? $52 : $04)");
  set(FX3_E_ROM_BANK_MAX, 0x5f, 0, MC "Gsu.cpp:54 (_maxPrgRomBank = $5F; $6F only for the FX3)");
  set(FX3_E_CPU_ROM_CONFLICT, 1, 0, MC "Gsu.cpp:47-52,61-64 (GsuRomHandler: the S-CPU's ROM access is blocked or altered while the GSU owns the bus)");
  set(FX3_E_CPU_RAM_CONFLICT, 1, 0, MC "Gsu.cpp:38-43,59 (GsuRamHandler)");
  set(FX3_E_REGS_BASE, 0x3000, 0, MC "Gsu.cpp:65-67 (registers at $3000-$3FFF; $7000 for the FX3)");
  set(FX3_E_CART_TYPE, 0, 0, "not a chip rule: the header type of a GSU cartridge is not modeled");
  set(FX3_E_CART_TYPE_BATTERY, 0, 0, "not a chip rule: as cart_type");
  dev_table_init(&s_ev, "gsu-device/mesence", DEV_REF_MESENCE, QM_SHAPE_EVENT, s_rows, FX3_E_COUNT);
  s_ev_ready = 1;
  return &s_ev;
}

int gsu_mesence_register(void) {
  const QmShapeTable *d = gsu_mesence_descriptor();
  if (!d) return -1;
  DeviceShapeSet *s = device_shape_set("gsu", SHAPE_REF_MESENCE);
  if (!s) return -1;
  s->ratio = gsu_mesence_ratio;
  int bad = device_shape_register("gsu", SHAPE_REF_MESENCE, d);
  bad |= device_shape_register("gsu", SHAPE_REF_MESENCE, &gsu_mesence_event_table()->qm);
  bad |= device_shape_mark("gsu", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}
