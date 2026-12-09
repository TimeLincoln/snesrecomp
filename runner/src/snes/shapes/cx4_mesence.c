#include "cx4_mesence.h"
#include <stdlib.h>
#include <string.h>

const ChipClockRatio cx4_mesence_ratio = { 21477270u, 20000000u };

/* Exec's groups: op = (opCode >> 8) & 0xFC (Cx4.Instructions.cpp:11-96). */
enum { G_NOP = 0, G_BRANCH_ALWAYS, G_BRANCH_COND, G_WAIT, G_SKIP, G_JSR_ALWAYS, G_JSR_COND, G_RTS, G_SRC, G_STORE, G_STOP };
static unsigned group_of(unsigned op /* already & 0xFC */) {
  switch (op) {
    case 0x08: return G_BRANCH_ALWAYS;                                  /* Exec:20 Branch(true): 261-270 */
    case 0x0C: case 0x10: case 0x14: case 0x18: return G_BRANCH_COND;   /* Exec:21-26 */
    case 0x1C: return G_WAIT;                                           /* Exec:27, WAIT 234-239 */
    case 0x24: return G_SKIP;                                           /* Exec:29, Skip 241-259 */
    case 0x28: return G_JSR_ALWAYS;                                     /* Exec:30, JSR(true) 272-282 */
    case 0x2C: case 0x30: case 0x34: case 0x38: return G_JSR_COND;      /* Exec:31-36 */
    case 0x3C: return G_RTS;                                            /* Exec:37, RTS 284-288 */
    /* operations that read GetSourceValue(param2): CMPR 48, CMP 50, Load 60, ADD 80, SUBR 88, SUB 90, SMUL 98, XNOR A0, XOR A8, AND B0, OR B8, SHR C0, ASR C8, ROR D0, SHL D8
     * (Exec:43-90; bodies 334-346, 367-375, 387-475, 476-546) */
    case 0x48: case 0x50: case 0x60: case 0x80: case 0x88: case 0x90: case 0x98: case 0xA0: case 0xA8: case 0xB0: case 0xB8:
    case 0xC0: case 0xC8: case 0xD0: case 0xD8: return G_SRC;
    case 0xE0: return G_STORE;                                          /* Exec:92, Store 628-635 */
    case 0xFC: return G_STOP;                                           /* Exec:95, Stop 637-644 */
    default: return G_NOP;                                              /* NOP groups and the immediate/RAM/ROM/register operations: no bus access, one step */
  }
}
/* the bus source a $2E / $2F register number starts (GetSourceValue 115-128, WriteRegister 189-202) */
static unsigned bus_of(unsigned reg) { return (reg & 0x7f) == 0x2e ? CX4_BUS_ROM : (reg & 0x7f) == 0x2f ? CX4_BUS_RAM : CX4_BUS_NONE; }

static int add_shape(Cx4ShapeTable *t, Cx4Shape s) {
  for (unsigned i = 0; i < t->nshape; i++) if (!memcmp(&t->shape[i], &s, sizeof s)) return (int)i;
  if (t->nshape >= CX4_SHAPE_MAX) return -1;
  t->shape[t->nshape] = s;
  return (int)t->nshape++;
}

static Cx4ShapeTable *build(Cx4ShapeTable *t) {
  t->which = (SnesTimingRef)2;   /* SHAPE_REF_MESENCE (outside the old two-value enum on purpose) */
  /* parameters: a started access leaves max(wait, 1) for a WAIT (Cx4.cpp:108-128); a page load is 512 reads of 1 + ROM wait (187-203, 251-263) */
  for (unsigned ws = 0; ws < 8; ws++) {
    t->ref.bus_pending[CX4_BUS_ROM][ws] = (uint8_t)(ws > 1 ? ws : 1);
    t->ref.bus_pending[CX4_BUS_RAM][ws] = (uint8_t)(ws > 1 ? ws : 1);
    t->ref.page_load[ws] = (uint16_t)(512u * (1u + ws));
  }
  for (unsigned op = 0; op < CX4_OPCODES; op++) {
    const unsigned g = group_of((op >> 8) & 0xfc), p1 = (op >> 8) & 3, p2 = op & 0xff;
    Cx4Shape sh[2]; memset(sh, 0, sizeof sh);
    for (unsigned v = 0; v < 2; v++) {
      sh[v].cycles = 1;
      switch (g) {
        case G_BRANCH_ALWAYS: case G_JSR_ALWAYS: case G_RTS: sh[v].cycles = 3; break;
        case G_BRANCH_COND: case G_JSR_COND: if (v) sh[v].cycles = 3; break;
        case G_SKIP: if (v) sh[v].cycles = 2; break;
        case G_WAIT: sh[v].waits_bus = 1; break;
        case G_SRC: sh[v].bus_src = (uint8_t)bus_of(p2); break;
        case G_STORE: if (p1 < 2) sh[v].bus_src = (uint8_t)bus_of(p2); break;
        case G_STOP: sh[v].halts = 1; break;
        default: break;
      }
    }
    const int a = add_shape(t, sh[0]), b = add_shape(t, sh[1]);
    if (a < 0 || b < 0) return NULL;
    t->index[op][0] = (uint8_t)a; t->index[op][1] = (uint8_t)b;
    t->mask[op] = sh[0].cycles != sh[1].cycles ? CX4_X_TAKEN : 0;
  }
  t->hash = cx4_shape_table_hash(t);
  return t;
}

uint64_t cx4_mesence_hash(const Cx4MesenceTable *t) {
  uint64_t h = cx4_shape_table_hash(&t->base);
  for (unsigned i = 0; i < t->base.nshape; i++) {
    h = chip_fnv(h, t->nedge[i], 1);
    for (unsigned e = 0; e < t->nedge[i]; e++) { h = chip_fnv(h, t->edge[i][e].offset, 4); h = chip_fnv(h, t->edge[i][e].cut_mask, 8); h = chip_fnv(h, t->edge[i][e].back, 4); h = chip_fnv(h, t->edge[i][e].flags, 4); }
  }
  h = chip_fnv(h, cx4_mesence_ratio.master_num, 8); h = chip_fnv(h, cx4_mesence_ratio.master_den, 8);
  return h;
}
static Cx4MesenceTable g_t;
static int g_state;   /* 0 not built, 1 ok, -1 failed */
const Cx4MesenceTable *cx4_mesence_full(void) {
  if (!g_state) {
    memset(&g_t, 0, sizeof g_t);
    if (!build(&g_t.base)) g_state = -1;
    else {
      for (unsigned i = 0; i < g_t.base.nshape; i++) {
        const Cx4Shape *s = &g_t.base.shape[i];
        unsigned n = 0;
        g_t.edge[i][n++] = (QmEdge){ 0, QM_ANY_EVENT, 0, QM_EDGE_MEMBER_END };   /* the instruction start: Run() tests the target here */
        if (s->cycles > 1) g_t.edge[i][n++] = (QmEdge){ (uint32_t)chip_to_master_floor(&cx4_mesence_ratio, (uint64_t)s->cycles - 1u), 0, 0, 0 };   /* between the extra Step and Exec's own Step(1): inside Exec */
        if (s->waits_bus) g_t.edge[i][n++] = (QmEdge){ 0, 0, 0, QM_EDGE_RUNTIME };   /* after WAIT's Step(pending delay): where depends on the access still pending */
        g_t.nedge[i] = (uint8_t)n;
      }
      g_t.hash = cx4_mesence_hash(&g_t);
      g_state = 1;
    }
  }
  return g_state > 0 ? &g_t : NULL;
}
const Cx4ShapeTable *cx4_mesence_table(void) { const Cx4MesenceTable *t = cx4_mesence_full(); return t ? &t->base : NULL; }

static const QmEdge *desc_edges(const void *table, uint32_t key, unsigned extras, unsigned *n) {
  const Cx4MesenceTable *t = table;
  if (key >= CX4_OPCODES) return NULL;
  const unsigned i = t->base.index[key][(extras & t->base.mask[key]) ? 1 : 0];
  *n = t->nedge[i];
  return t->edge[i];
}
static const void *desc_lookup(const void *table, uint32_t key, unsigned extras) { return key >= CX4_OPCODES ? NULL : cx4_shape_lookup(table, (uint16_t)key, extras); }
static uint32_t desc_length(const void *table, uint32_t key, unsigned extras) {
  const Cx4Shape *s = desc_lookup(table, key, extras);
  return s ? (uint32_t)chip_to_master_floor(&cx4_mesence_ratio, s->cycles) : 0;
}
static QmShapeTable g_desc;
const QmShapeTable *cx4_mesence_descriptor(void) {
  const Cx4MesenceTable *w = cx4_mesence_full();
  if (!w) return NULL;
  if (!g_desc.name) {
    unsigned count = 0;
    for (unsigned op = 0; op < CX4_OPCODES; op++) count += 1u + (w->base.mask[op] ? 1u : 0u);
    g_desc = (QmShapeTable){ "cx4", QM_SHAPE_INSN, count, w->hash, w, desc_lookup, desc_edges, desc_length, NULL };
  }
  return &g_desc;
}

int cx4_mesence_register(void) {
  const QmShapeTable *d = cx4_mesence_descriptor();
  if (!d) return -1;
  DeviceShapeSet *s = device_shape_set("cx4", SHAPE_REF_MESENCE);
  if (!s) return -1;
  s->ratio = cx4_mesence_ratio;
  int bad = device_shape_register("cx4", SHAPE_REF_MESENCE, d);
  bad |= device_shape_mark("cx4", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}
