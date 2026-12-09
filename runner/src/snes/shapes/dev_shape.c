#include "dev_shape.h"
#include <stdio.h>

static uint64_t fnv(uint64_t h, uint64_t v, unsigned bytes) {
  for (unsigned i = 0; i < bytes; i++) { h ^= (uint8_t)(v >> (8 * i)); h *= 0x100000001b3ull; }
  return h;
}

uint64_t dev_table_hash(const DevEntry *e, uint32_t n) {
  uint64_t h = 0xcbf29ce484222325ull;
  h = fnv(h, n, 4);
  for (uint32_t i = 0; i < n; i++) {
    h = fnv(h, e[i].id, 2); h = fnv(h, e[i].anchor, 1); h = fnv(h, e[i].unit, 1); h = fnv(h, e[i].qm_kind, 1); h = fnv(h, e[i].flags, 1);
    h = fnv(h, (uint32_t)e[i].due, 4); h = fnv(h, e[i].length, 4); h = fnv(h, (uint32_t)e[i].visible, 4);
    h = fnv(h, e[i].period, 4); h = fnv(h, e[i].phase, 4); h = fnv(h, e[i].count, 4); h = fnv(h, e[i].nedges, 4);
    for (uint32_t k = 0; k < e[i].nedges; k++) { h = fnv(h, e[i].edges[k].offset, 4); h = fnv(h, e[i].edges[k].cut_mask, 8);
      h = fnv(h, e[i].edges[k].back, 4); h = fnv(h, e[i].edges[k].flags, 4); }
    for (const char *s = e[i].name; s && *s; s++) h = fnv(h, (uint8_t)*s, 1);
  }
  return h;
}

static const void *dev_lookup(const void *table, uint32_t key, unsigned extras) {
  (void)extras;
  return dev_entry((const DevTable *)table, key);
}
static const QmEdge *dev_edges(const void *table, uint32_t key, unsigned extras, unsigned *n) {
  (void)extras;
  const DevEntry *e = dev_entry((const DevTable *)table, key);
  if (n) *n = e ? e->nedges : 0;
  return e && e->nedges ? e->edges : (const QmEdge *)0;
}
uint64_t dev_unit_clocks(DevUnit u, uint64_t n) {
  switch (u) {
    case DEV_U_MASTER: return n;
    case DEV_U_SCPU_CYCLE: return n * 6u;
    case DEV_U_SA1_CYCLE: return n * 2u;
    case DEV_U_DOT: return n * 4u;
    case DEV_U_SPC_CYCLE: return dev_spc_to_master(n);
    case DEV_U_FX3_CLOCK: return n / 4u;
    case DEV_U_SPC_CYCLE_MESEN: return dev_spc_mesen_to_master(n);
    default: return n;
  }
}
static uint32_t dev_length(const void *table, uint32_t key, unsigned extras) {
  (void)extras;
  const DevEntry *e = dev_entry((const DevTable *)table, key);
  return e ? (uint32_t)dev_unit_clocks((DevUnit)e->unit, e->length) : 0u;
}

void dev_table_init(DevTable *t, const char *name, DevRef ref, QmShapeClass cls, const DevEntry *e, uint32_t n) {
  t->name = name; t->ref = ref; t->cls = cls; t->count = n; t->e = e; t->hash = dev_table_hash(e, n);
  t->qm.name = name; t->qm.cls = cls; t->qm.count = n; t->qm.hash = t->hash; t->qm.table = t;
  t->qm.lookup = dev_lookup; t->qm.edges = dev_edges; t->qm.length = dev_length;
}

uint64_t dev_fx3_units_to_master(uint64_t units, unsigned *quarters) { if (quarters) *quarters = (unsigned)(units % 4u); return units / 4u; }

uint64_t dev_spc_to_master(uint64_t c) {
  const uint64_t M = 21477272ull, H = 2050560ull;   /* H: half-cycles per second */
  const uint64_t half = 2u * c;
  return (half / H) * M + ((half % H) * M + H - 1) / H;
}
/* The mesence SPC: Cycle (half-cycles) advances 2 per bus cycle at 32000 * 64 half-cycles per second against the 21,477,270 Hz master clock (Spc.cpp:126, SnesConsole.cpp:214). */
uint64_t dev_spc_mesen_to_master(uint64_t c) {
  const uint64_t M = 21477270ull, H = 2048000ull;
  const uint64_t half = 2u * c;
  return (half / H) * M + ((half % H) * M + H - 1) / H;
}
uint64_t dev_master_to_spc_half(uint64_t m) {
  const uint64_t M = 21477272ull, H = 2050560ull;
  return (m / M) * H + (m % M) * H / M;
}

int dev_table_describe(const DevTable *t, char *buf, size_t n) {
  int w = snprintf(buf, n, "%s count=%u hash=%016llx\n", t->name, t->count, (unsigned long long)t->hash);
  for (uint32_t i = 0; i < t->count && w >= 0 && (size_t)w < n; i++) {
    const DevEntry *e = &t->e[i];
    w += snprintf(buf + w, n - (size_t)w, "%u %s a%u u%u due=%d len=%u vis=%d per=%u/%u n=%u f=%02x\n", e->id, e->name, e->anchor, e->unit, e->due,
                  e->length, e->visible, e->period, e->phase, e->count, e->flags);
  }
  return w;
}
