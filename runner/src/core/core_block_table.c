/* core_block_table.c: see core_block_table.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include <string.h>
#include "core_block_table.h"
#include "shape65.h"

#define BT_EDGE_CAP 4096u

const char *core_block_table_error(int code) {
  static const char *const k[] = { "ok", "unknown table version", "members outside the member array", "empty block", "source, image and validation disagree",
                                   "member pc outside its RAM image", "unknown shape id", "composition failed", "composed edges differ from the concatenation",
                                   "composed length differs from the members' own", "member-end rows not at the member ends", "rows unsorted or outside the block" };
  return code >= 0 && (unsigned)code < sizeof k / sizeof *k ? k[code] : "?";
}

static void issue(QmBlockTableCheck *o, int code, uint32_t block, uint32_t member, const char *model) {
  if (o->issues < QM_BT_MAX_ISSUES) o->first[o->issues] = (QmBlockTableIssue){ code, block, member, model };
  o->issues++;
}
static int same_edge(const QmEdge *a, const QmEdge *b) { return a->offset == b->offset && a->cut_mask == b->cut_mask && a->back == b->back && a->flags == b->flags; }

/* Structural checks only (ids, order, concatenation, member ends, lengths): composed at MEMSEL 0, slow ROM; MEMSEL is run-time and changes no structure. */
/* One block against one table: shape ids, then the composition. */
static void check_block(const QmBlockTable *bt, uint32_t bi, const QmShapeTable *t, const char *name, QmEdge *comp, QmEdge *ref, QmBlockTableCheck *o) {
  const QmBlockDef *d = &bt->block[bi];
  int shapes_ok = 1;
  for (uint32_t i = 0; i < d->member_count; i++) {
    const QmBlockMember *m = &d->member[i];
    if (!t->lookup || !qm_shape_lookup(t, m->shape_id, 0) || (m->rt_extras && !qm_shape_lookup(t, m->shape_id, m->rt_extras))) { issue(o, QM_BT_E_SHAPE, bi, i, name); shapes_ok = 0; }
  }
  if (!shapes_ok) return;
  uint64_t len = 0;
  const unsigned n = qm_block_compose_edges(t, d, 0, comp, BT_EDGE_CAP, &len, NULL);
  if (n == QM_COMPOSE_FAIL) { issue(o, QM_BT_E_COMPOSE, bi, 0, name); return; }
  for (unsigned k = 0; k < n; k++)
    if (comp[k].offset > len || (k && comp[k].offset < comp[k - 1].offset)) { issue(o, QM_BT_E_ORDER, bi, 0, name); return; }

  /* the members' own lists, concatenated (offsets shifted); a list with rows that need the previous unit (PREV_CYCLE, LAST_CYCLE) is resolved by
   * the composer, not concatenated: such a block is checked structurally like a compose-op table */
  int plain = !t->compose;
  unsigned nr = 0; uint64_t off = 0;
  for (uint32_t i = 0; plain && i < d->member_count; i++) {
    unsigned ne = 0; const QmEdge *e = t->edges ? t->edges(t->table, d->member[i].shape_id, 0, &ne) : NULL;
    if (!e) { if (nr >= BT_EDGE_CAP) { plain = 0; break; } ref[nr++] = (QmEdge){ (uint32_t)off, QM_ANY_EVENT, 0, 0 }; }
    for (unsigned j = 0; e && j < ne; j++) {
      if ((e[j].flags & (QM_EDGE_PREV_CYCLE | QM_EDGE_LAST_CYCLE)) || nr >= BT_EDGE_CAP) { plain = 0; break; }
      ref[nr] = e[j]; ref[nr].offset = (uint32_t)(off + e[j].offset); nr++;
    }
    off += t->length(t->table, d->member[i].shape_id, 0);
  }
  if (plain) {
    o->concat_checked++;
    int same = nr == n && off == len;
    for (unsigned k = 0; same && k < n; k++) same = same_edge(&comp[k], &ref[k]);
    if (!same) issue(o, QM_BT_E_CONCAT, bi, 0, name);
    return;
  }
  /* refined: lengths add up, one member-end row at each member end */
  o->refined_checked++;
  uint64_t sum = 0; unsigned k = 0;
  for (uint32_t i = 0; i < d->member_count; i++) {
    const QmBlockDef one = { d->source, d->validate, d->validate_arg, &d->member[i], 1 };
    uint64_t l1 = 0;
    if (qm_block_compose_edges(t, &one, 0, ref, BT_EDGE_CAP, &l1, NULL) == QM_COMPOSE_FAIL) { issue(o, QM_BT_E_COMPOSE, bi, i, name); return; }
    sum += l1;
    unsigned ends = 0;
    for (; k < n && comp[k].offset <= sum; k++)
      if (comp[k].flags & QM_EDGE_MEMBER_END) { if (comp[k].offset != sum) { issue(o, QM_BT_E_MEMBER_END, bi, i, name); return; } ends++; }
    if (ends != 1) { issue(o, QM_BT_E_MEMBER_END, bi, i, name); return; }
  }
  if (sum != len) issue(o, QM_BT_E_LENGTH, bi, 0, name);
}

int core_block_table_validate(const QmBlockTable *bt, const QmShapeTable *const *tables, const char *const *names, unsigned ntables, QmBlockTableCheck *out) {
  memset(out, 0, sizeof *out);
  out->models = ntables;
  if (bt->version != QM_BLOCK_TABLE_VERSION) { issue(out, QM_BT_E_VERSION, 0, 0, NULL); return 0; }
  QmEdge *buf = malloc(2u * BT_EDGE_CAP * sizeof *buf);
  if (!buf) { issue(out, QM_BT_E_COMPOSE, 0, 0, NULL); return 0; }
  for (uint32_t bi = 0; bi < bt->block_count; bi++) {
    const QmBlockDef *d = &bt->block[bi];
    out->blocks++;
    if (!d->member_count) { issue(out, QM_BT_E_EMPTY, bi, 0, NULL); continue; }
    if (d->member < bt->member || d->member + d->member_count > bt->member + bt->member_count) { issue(out, QM_BT_E_MEMBER_RANGE, bi, 0, NULL); continue; }
    out->members += d->member_count;
    const uint32_t im = bt->block_image ? bt->block_image[bi] : QM_BT_NO_IMAGE;
    if (d->source == QM_BLK_AOT_ROM) {
      if (im != QM_BT_NO_IMAGE || (d->validate != QM_BLKV_NONE && d->validate != QM_BLKV_ROM_MAPPING)) { issue(out, QM_BT_E_SOURCE, bi, 0, NULL); continue; }
    } else if (d->source == QM_BLK_RAM_IMAGE) {
      if (im == QM_BT_NO_IMAGE || im >= bt->image_count || d->validate == QM_BLKV_NONE || d->validate == QM_BLKV_ROM_MAPPING) { issue(out, QM_BT_E_SOURCE, bi, 0, NULL); continue; }
      const QmRamImageKey *k = &bt->image[im];
      int inside = 1;
      for (uint32_t i = 0; i < d->member_count && inside; i++) {
        const uint32_t pc = d->member[i].pc;
        if (pc < k->base || pc - k->base >= k->length) { issue(out, QM_BT_E_PC_IMAGE, bi, i, NULL); inside = 0; }
      }
      if (!inside) continue;
    } else { issue(out, QM_BT_E_SOURCE, bi, 0, NULL); continue; }   /* L2 and interpreter batches are built at run time, not stored */
    for (unsigned ti = 0; ti < ntables; ti++) check_block(bt, bi, tables[ti], names ? names[ti] : NULL, buf, buf + BT_EDGE_CAP, out);
  }
  free(buf);
  return out->issues == 0;
}

int core_block_table_validate_models(const QmBlockTable *bt, QmBlockTableCheck *out) {
  enum { MAXM = 16 };
  const QmShapeTable *tabs[MAXM]; const char *names[MAXM];
  unsigned n = shape_model_count();
  if (n > MAXM) n = MAXM;
  for (unsigned i = 0; i < n; i++) { const ShapeModel *m = shape_model_at(i); tabs[i] = shape65_desc(shape65_for(m)); names[i] = m->name; }
  return core_block_table_validate(bt, tabs, names, n, out);
}
#else
typedef int core_block_table_disabled;
#endif
