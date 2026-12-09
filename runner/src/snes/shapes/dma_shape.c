#include "dma_shape.h"
#include <string.h>

uint64_t dma_shape_hash(uint64_t h, const DmaShape *s) {
  h = shape_hash_str(h, s->name);
  h = shape_hash_mix(h, s->unit_kind); h = shape_hash_mix(h, s->edge_granularity);
  h = shape_hash_mix(h, s->flags); h = shape_hash_mix(h, s->overrides);
  h = shape_hash_mix(h, s->clock_num); h = shape_hash_mix(h, s->clock_den);
  h = shape_hash_mix(h, s->align_offset); h = shape_hash_mix(h, s->refresh_in_resume_rounding); h = shape_hash_mix(h, s->align_grid); h = shape_hash_mix(h, s->setup_clocks); h = shape_hash_mix(h, s->setup_unplaced);
  h = shape_hash_mix(h, s->edge_write_end); h = shape_hash_mix(h, s->edge_next); h = shape_hash_mix(h, s->edge_preempted);
  h = shape_hash_mix(h, s->channel_clocks); h = shape_hash_mix(h, s->slot_clocks);
  for (unsigned i = 0; i < 5; i++) { h = shape_hash_mix(h, s->slot_by_kind[i]); h = shape_hash_mix(h, s->lead_by_kind[i]); }
  h = shape_hash_mix(h, s->access_base); h = shape_hash_mix(h, (uint64_t)(int64_t)s->src_adjust_dst_ram); h = shape_hash_mix(h, s->src_adjust_min_wait);
  h = shape_hash_mix(h, s->reload_indirect_clocks); h = shape_hash_mix(h, s->terminated_reads_alone); h = shape_hash_mix(h, s->terminated_reads_later);
  h = shape_hash_mix(h, s->halt_overhead_unplaced);
  for (unsigned m = 0; m < 8; m++) { h = shape_hash_mix(h, s->unit_bytes[m]); for (unsigned k = 0; k < 4; k++) h = shape_hash_mix(h, s->b_offset[m][k]); }
  h = shape_hash_mix(h, s->end_grid_preempted); h = shape_hash_mix(h, s->end_clocks);
  h = shape_hash_mix(h, s->cut_setup); h = shape_hash_mix(h, s->cut_slot); h = shape_hash_mix(h, s->cut_end);
  return h;
}
uint64_t dma_shape_set_hash(const DmaShape *s, unsigned n) {
  uint64_t h = shape_hash_mix(SHAPE_HASH_INIT, n);
  for (unsigned i = 0; i < n; i++) h = dma_shape_hash(h, &s[i]);
  return h;
}
const DmaShape *dma_shape_find(const DmaShape *s, unsigned n, uint8_t unit_kind) {
  for (unsigned i = 0; i < n; i++) if (s[i].unit_kind == unit_kind) return &s[i];
  return NULL;
}

uint64_t dma_shape_body_clocks(const DmaShape *s, unsigned channels, const uint32_t *bytes) {
  uint64_t t = 0;
  for (unsigned c = 0; c < channels; c++) t += s->channel_clocks + (uint64_t)(bytes[c] ? bytes[c] : 0x10000u) * s->slot_clocks;
  return t;
}
uint64_t dma_shape_halt_clocks(const DmaShape *s, uint64_t start, uint64_t body, uint32_t preempted, uint64_t *setup_out, uint64_t *tail_out) {
  const uint64_t align = s->align_grid ? s->align_grid - ((start + s->align_offset) & (s->align_grid - 1u)) : 0u;
  const uint64_t setup = align + s->setup_clocks;
  const uint64_t t = setup + body;
  const uint64_t tail = s->end_grid_preempted ? (preempted ? preempted - t % preempted : 0u) : s->end_clocks;
  if (setup_out) *setup_out = setup;
  if (tail_out) *tail_out = tail;
  return t + tail;
}
uint64_t dma_shape_halt_unplaced(const DmaShape *s, uint64_t body) { return s->setup_unplaced + body; }

uint32_t dma_shape_hdma_line_work(const DmaShape *s, unsigned mode, int indirect, int transfer, int reload, int terminated, int later_live) {
  uint32_t c = 0;
  if (transfer) c += s->slot_clocks * s->unit_bytes[mode & 7];
  if (!reload) return c + s->channel_clocks;
  c += s->channel_clocks;
  if (indirect) c += terminated ? 8u * (later_live ? s->terminated_reads_later : s->terminated_reads_alone) : s->reload_indirect_clocks;
  return c;
}
uint32_t dma_shape_hdma_init_work(const DmaShape *s, int indirect, int terminated, int later_live) {
  return dma_shape_hdma_line_work(s, 0, indirect, 0, 1, terminated, later_live);
}
uint32_t dma_shape_hdma_halt_unplaced(const DmaShape *s, uint32_t work) { return work ? work + s->halt_overhead_unplaced : 0u; }

uint64_t dma_shape_find_edge(const DmaShape *s, uint64_t p, uint64_t setup_end, uint64_t end_start, uint64_t body, QmKind event_kind) {
  const uint64_t bit = QM_EVENT_BIT(event_kind);
  if (s->edge_granularity == DMA_EDGE_NONE) return UINT64_MAX;
  /* walk the three parts; a part whose mask lacks the kind has no edge inside it */
  const uint64_t lo[3] = { 0, setup_end, end_start }, hi[3] = { setup_end, end_start, body };
  const uint64_t mask[3] = { s->cut_setup, s->cut_slot, s->cut_end };
  for (unsigned part = 0; part < 3; part++) {
    if (!(mask[part] & bit) || hi[part] <= lo[part] || p >= hi[part]) continue;
    const uint64_t from = p > lo[part] ? p : lo[part];
    if (s->edge_granularity == DMA_EDGE_ANY_CLOCK || part != 1 || !s->slot_clocks) return from;
    const uint64_t k = (from - lo[part] + s->slot_clocks - 1u) / s->slot_clocks;   /* the next slot boundary at or after from */
    const uint64_t e = lo[part] + k * s->slot_clocks;
    if (e < hi[part]) return e;
  }
  return UINT64_MAX;
}
unsigned dma_shape_slot_edges(const DmaShape *s, uint64_t setup_end, unsigned slots, uint32_t slot, QmEdge *out, unsigned cap) {
  unsigned n = 0;
  for (unsigned i = 0; i <= slots && n < cap; i++) out[n++] = (QmEdge){ (uint32_t)(setup_end + (uint64_t)i * slot), s->cut_slot, 0, 0 };
  return n;
}

static const void *dma_lookup(const void *table, uint32_t key, unsigned extras) {
  (void)extras;
  const struct { const DmaShape *s; unsigned n; } *t = table;
  return dma_shape_find(t->s, t->n, (uint8_t)key);
}
void dma_shape_table(QmShapeTable *out, const char *name, const DmaShape *s, unsigned n, uint64_t hash) {
  static struct { const DmaShape *s; unsigned n; } view[16];
  static unsigned used;
  memset(out, 0, sizeof *out);
  out->name = name; out->cls = QM_SHAPE_DMA; out->count = n; out->hash = hash;
  if (used < 16) { view[used].s = s; view[used].n = n; out->table = &view[used++]; out->lookup = dma_lookup; }
}

void dma_shape_compose(const DmaShape *behavior, const DmaShape *timing, DmaShape *out) {
  *out = *timing;
  out->flags = behavior->flags;
  out->overrides = behavior->overrides;
}
