#include "spc_mesence.h"
#include "apu_timing.h"
#include <stdlib.h>
#include <string.h>

/* master clocks per SPC cycle: SnesConsole.cpp:214 (21,477,270) over Spc.cpp:126 (_spcSampleRate 32000 * 64 half-cycles per second = 2 per cycle, so 1,024,000 cycles per second);
 * reduced by 10. */
const ChipClockRatio spc_mesence_ratio = { 2147727u, 102400u };

typedef struct SpcRule { const char *name, *seq, *cite; } SpcRule;
typedef struct SpcOpRow { uint8_t op; const char *addr, *opn; uint16_t line; } SpcOpRow;
#include "spc_mesence_rules.inc"
static const SpcOpRow kOps[256] = {
#include "spc_mesence_ops.inc"
};

static const SpcRule *find(const SpcRule *r, size_t n, const char *name) {
  for (size_t i = 0; i < n; i++) if (!strcmp(r[i].name, name)) return &r[i];
  return NULL;
}

static int build_shape(SpcShape *out, const char *addr, const char *op, int taken) {
  const SpcRule *a = find(kAddr, sizeof kAddr / sizeof kAddr[0], addr), *o = find(kOp, sizeof kOp / sizeof kOp[0], op);
  if (!a || !o) return -1;
  char seq[64];
  const char *bar = strchr(o->seq, '|');
  const size_t body = bar ? (size_t)(bar - o->seq) : strlen(o->seq);
  if (strlen(a->seq) + body + (bar ? strlen(bar + 1) : 0) + 2 > sizeof seq) return -1;
  strcpy(seq, "F"); strcat(seq, a->seq); strncat(seq, o->seq, body);
  if (taken && bar) strcat(seq, bar + 1);
  memset(out, 0, sizeof *out);
  unsigned cyc = 0;
  for (const char *p = seq; *p; p++) {
    unsigned cls = SPC_ACC_DATA, wr = 0, acc = 1;
    switch (*p) {
      case 'F': cls = SPC_ACC_FETCH; out->len++; break;
      case 'R': case 'X': case 'V': break;
      case 'W': wr = 1; break;
      case 'S': cls = SPC_ACC_STACK; wr = 1; break;
      case 'T': cls = SPC_ACC_STACK; break;
      case 'I': case 'D': acc = 0; break;
      case '.': continue;   /* a case number without a body: no cycle */
      default: return -1;
    }
    if (acc) { if (out->n_acc >= SPC_SHAPE_MAX_ACC) return -1; out->acc[out->n_acc++] = (SpcAccess){ (uint8_t)cyc, (uint8_t)wr, (uint8_t)cls }; }
    cyc++;
  }
  out->cycles = (uint8_t)cyc;
  return 0;
}

uint64_t spc_mesence_table_hash(const SpcMesenceTable *t) {
  uint64_t h = CHIP_FNV_INIT;
  for (unsigned op = 0; op < 256; op++) {
    h = chip_fnv(h, t->mask[op], 1);
    for (unsigned k = 0; k < 2; k++) {
      const SpcShape *s = &t->shape[op][k];
      h = chip_fnv(h, t->nedge[op][k], 1);
      for (unsigned e = 0; e < t->nedge[op][k]; e++) { h = chip_fnv(h, t->edge[op][k][e].offset, 4); h = chip_fnv(h, t->edge[op][k][e].cut_mask, 8); h = chip_fnv(h, t->edge[op][k][e].back, 4); h = chip_fnv(h, t->edge[op][k][e].flags, 4); }
      h = chip_fnv(h, s->cycles, 1); h = chip_fnv(h, s->len, 1); h = chip_fnv(h, s->n_acc, 1);
      for (unsigned i = 0; i < s->n_acc; i++) { h = chip_fnv(h, s->acc[i].cycle, 1); h = chip_fnv(h, s->acc[i].write, 1); h = chip_fnv(h, s->acc[i].cls, 1); }
    }
  }
  h = chip_fnv(h, spc_mesence_ratio.master_num, 8); h = chip_fnv(h, spc_mesence_ratio.master_den, 8);
  return h;
}

static SpcMesenceTable g_t;
static int g_built;
const SpcMesenceTable *spc_mesence_table(void) {
  if (g_built) return g_built > 0 ? &g_t : NULL;
  memset(&g_t, 0, sizeof g_t);
  for (unsigned i = 0; i < 256; i++) {
    const SpcOpRow *r = &kOps[i];
    if (r->op != i || build_shape(&g_t.shape[i][0], r->addr, r->opn, 0) || build_shape(&g_t.shape[i][1], r->addr, r->opn, 1)) { g_built = -1; return NULL; }
    g_t.mask[i] = g_t.shape[i][0].cycles != g_t.shape[i][1].cycles ? SPC_X_TAKEN : 0;
    for (unsigned k = 0; k < 2; k++) {
      const unsigned n = g_t.shape[i][k].cycles;
      if (n > SPC_MESENCE_MAX_STEPS) { g_built = -1; return NULL; }
      for (unsigned c = 0; c < n; c++)   /* the boundary before step c: the start of the opcode, then after each bus cycle */
        g_t.edge[i][k][c] = (QmEdge){ (uint32_t)chip_to_master_floor(&spc_mesence_ratio, c), QM_ANY_EVENT, 0, c == 0 ? QM_EDGE_MEMBER_END : 0u };
      g_t.nedge[i][k] = (uint8_t)n;
    }
  }
  g_t.hash = spc_mesence_table_hash(&g_t);
  g_built = 1;
  return &g_t;
}
const SpcShape *spc_mesence_lookup(const SpcMesenceTable *t, uint8_t opcode, unsigned extras) { return &t->shape[opcode][(extras & t->mask[opcode]) ? 1 : 0]; }

static const QmEdge *desc_edges(const void *table, uint32_t key, unsigned extras, unsigned *n) {
  const SpcMesenceTable *t = table;
  if (key > 255) return NULL;
  const unsigned k = (extras & t->mask[key]) ? 1u : 0u;
  *n = t->nedge[key][k];
  return t->edge[key][k];
}
static const void *desc_lookup(const void *table, uint32_t key, unsigned extras) { return key > 255 ? NULL : spc_mesence_lookup(table, (uint8_t)key, extras); }
static uint32_t desc_length(const void *table, uint32_t key, unsigned extras) {
  const SpcShape *s = desc_lookup(table, key, extras);
  return s ? (uint32_t)chip_to_master_floor(&spc_mesence_ratio, s->cycles) : 0;
}
static QmShapeTable g_desc;
const QmShapeTable *spc_mesence_descriptor(void) {
  const SpcMesenceTable *t = spc_mesence_table();
  if (!t) return NULL;
  if (!g_desc.name) {
    unsigned count = 256;
    for (unsigned op = 0; op < 256; op++) count += t->mask[op] ? 1u : 0u;
    g_desc = (QmShapeTable){ "spc700", QM_SHAPE_INSN, count, t->hash, t, desc_lookup, desc_edges, desc_length, NULL };
  }
  return &g_desc;
}

int spc_mesence_register(void) {
  const QmShapeTable *d = spc_mesence_descriptor();
  if (!d) return -1;
  DeviceShapeSet *s = device_shape_set("apu", SHAPE_REF_MESENCE);
  if (!s) return -1;
  s->ratio = spc_mesence_ratio;
  int bad = device_shape_register("apu", SHAPE_REF_MESENCE, d);
  bad |= device_shape_register("apu", SHAPE_REF_MESENCE, apu_event_shapes(DEV_REF_MESENCE));
  bad |= device_shape_mark("apu", SHAPE_REF_MESENCE, DSS_F_EXPERIMENTAL, "mesence", NULL);
  return bad;
}
