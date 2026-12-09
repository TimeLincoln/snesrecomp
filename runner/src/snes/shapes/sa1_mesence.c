/* The SA-1 tables of the mesence model: see sa1_mesence.h. Instruction shapes = the shared 65816 cycle lists (shape65, interp816) with every cycle one SA-1 clock (2 master clocks), plus step edges and the
 * jump classes; the events, bus and DMA rows live next to their bsnes/fpga rows (sa1_timing.c, bus_timing.c, sa1_dma_shapes.c) and are registered together here. */
#include "sa1_mesence.h"
#include "bus_timing.h"
#include "dma_shape.h"
#include "sa1_insn_shapes.h"
#include "../shape_model.h"
#include <string.h>

const ChipClockRatio sa1_mesence_ratio = { 2, 1 };   /* Sa1.cpp:578: the SA-1 runs to master clock / 2 */

/* The model of the SA-1's 65816: one SA-1 clock per bus or internal cycle (Sa1Cpu::ProcessCpuCycle CycleCount++, Idle CycleCount++, Sa1Cpu.cpp:87-93, 127-150), 2 master clocks; the conflict delays are
 * run-time costs from the bus row (bus_timing.c), not part of the nominal length. No cut rules: the SA-1 takes events only between instructions (the edges below). Private to this table. */
static const ShapeBusRule k_sa1_bus[] = { { 0x00, 0xff, 0x0000, 0xffff, 2, 2 } };
static ShapeModel k_sa1_model = { .name = "sa1.mesence", .bus = k_sa1_bus, .nbus = 1, .internal_clocks = 2,
                                  .notes = "the SA-1's 65816 under MesenCE's timing: every cycle one SA-1 clock; SA-1 conflicts, jumps and branches are run-time costs of the bus row", .referee = "MesenCE" };

/* Step edges (spec 5.3): Sa1::Run tests the target before each Exec (578-590) and Exec runs the whole instruction (Sa1Cpu.cpp:37-48), so row 0 is the instruction start, cuttable by every event kind
 * (QM_EDGE_MEMBER_END), and every later cycle boundary is an explicit empty-mask row. An entry of no cycles (WAI/STP idle, whose wait is an event) has the one row. One list per cycle count. */
#define MAX_STEPS 17
static QmEdge s_edges[MAX_STEPS + 1][MAX_STEPS];
static unsigned s_nedges[MAX_STEPS + 1];
static const Shape65Table *s_base;
static uint64_t s_hash;
static int s_ready;

/* The opcodes that run IdleEndJump (SnesCpu.Instructions.h:418 JML, 424 JMP, 442 JSL, 449 JSR, 478 JSR (abs,X), 494 RTI, 506 RTL, 517 RTS) and IdleTakeBranch (219 BRL, 242 BranchRelative). */
unsigned sa1_mesence_jump_class(uint8_t op) {
  switch (op) {
    case 0x4c: case 0x6c: case 0x7c: case 0x5c: case 0xdc: case 0x22: case 0x20: case 0xfc: case 0x40: case 0x6b: case 0x60: return SA1_JC_END_JUMP;
    case 0x10: case 0x30: case 0x50: case 0x70: case 0x80: case 0x90: case 0xb0: case 0xd0: case 0xf0: case 0x82: return SA1_JC_BRANCH;
    default: return SA1_JC_NONE;
  }
}

static S65Override s_ov[16];
static void ready(void) {
  if (s_ready) return;
  s_ready = 1;
  /* the cycle lists are MesenCE's (the mesence model's behavior-axis overrides: E-mode RMW dummy write, WAI, STP, ...), the nominal timing the SA-1's (user
   * decision 2026-12-09: each model's SA-1 table from its own behavior's sequences) */
  k_sa1_model.n_insn_overrides = sa1_insn_behavior_overrides("mesence", s_ov, 16);
  k_sa1_model.insn_overrides = k_sa1_model.n_insn_overrides ? s_ov : NULL;
  s_base = shape65_for(&k_sa1_model);
  uint64_t h = shape_hash_mix(SHAPE_HASH_INIT, shape65_hash(s_base));
  for (unsigned n = 0; n <= MAX_STEPS; n++) {
    const unsigned rows = n ? n : 1u;
    s_nedges[n] = rows;
    for (unsigned i = 0; i < rows; i++) {
      s_edges[n][i] = (QmEdge){ 2u * i, i == 0 ? QM_ANY_EVENT : 0u, 0u, i == 0 ? QM_EDGE_MEMBER_END : 0u };
      h = shape_hash_mix(h, s_edges[n][i].offset); h = shape_hash_mix(h, s_edges[n][i].cut_mask); h = shape_hash_mix(h, s_edges[n][i].flags);
    }
  }
  for (unsigned op = 0; op < 256; op++) { h = shape_hash_mix(h, sa1_mesence_jump_class((uint8_t)op)); }
  h = shape_hash_mix(h, sa1_bus_timing_hash(SHAPE_REF_MESENCE));
  s_hash = h;
}
const Shape65Table *sa1_mesence_insn_base(void) { ready(); return s_base; }
uint64_t sa1_mesence_insn_hash(void) { ready(); return s_hash; }

static const void *desc_lookup(const void *table, uint32_t key, unsigned extras) { return shape65_lookup((const Shape65Table *)table, key, extras); }
static uint32_t desc_length(const void *table, uint32_t key, unsigned extras) { return shape65_length((const Shape65Table *)table, key, extras); }
static const QmEdge *desc_edges(const void *table, uint32_t key, unsigned extras, unsigned *n) {
  const Shape65Table *t = table;
  if (!shape65_lookup(t, key, extras)) { *n = 0; return NULL; }
  unsigned steps = shape65_length(t, key, extras) / 2u;
  if (steps > MAX_STEPS) steps = MAX_STEPS;
  *n = s_nedges[steps];
  return s_edges[steps];
}
static QmShapeTable g_desc;
const QmShapeTable *sa1_mesence_insn_descriptor(void) {
  ready();
  if (!s_base) return NULL;
  if (!g_desc.name) g_desc = (QmShapeTable){ "65816.sa1.mesence", QM_SHAPE_INSN, shape65_nkeys(s_base), s_hash, s_base, desc_lookup, desc_edges, desc_length, NULL };
  return &g_desc;
}

const DevTable *sa1_mesence_event_table(void) { return sa1_event_table(DEV_REF_MESENCE); }

int sa1_mesence_register(void) {
  const QmShapeTable *d = sa1_mesence_insn_descriptor();
  if (!d) return -1;
  DeviceShapeSet *s = device_shape_set("sa1", SHAPE_REF_MESENCE);
  if (!s) return -1;
  s->ratio = sa1_mesence_ratio;
  int bad = device_shape_register("sa1", SHAPE_REF_MESENCE, d);
  bad |= device_shape_register("sa1", SHAPE_REF_MESENCE, &sa1_mesence_event_table()->qm);
  bad |= sa1_bus_timing_register_mesence();
  bad |= sa1_dma_shapes_register_mesence();
  bad |= device_shape_mark("sa1", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}
