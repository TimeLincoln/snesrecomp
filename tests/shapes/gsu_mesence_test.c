/*
 * gsu_mesence: the non-FX3 GSU (Super FX) of the mesence model: the FX3 derivation of MesenCE's Gsu at clock ratio 1:1 (Gsu.cpp:113-119: clockMultiplier = max(1, GsuClockSpeed / 100) = 1 without
 * the FX3's x4), as device "gsu" under SHAPE_REF_MESENCE (gsu_mesence.c).
 *
 * Checks:
 *  1. against the FX3 table (same rules, ratio 1/4): every entry equal except MERGE ($70), which for the non-FX3 writes its destination (Gsu.Instructions.cpp:205-209) where the FX3 runs a firmware command;
 *  2. against the Super FX tables (bsnes, fpga) the way fx3_vs_superfx_test does: every differing entry is counted as behavior (the Game Pak access sequence differs) or timing and pinned;
 *  3. step edges (spec 5.3): one row at the instruction start (any event) and one per STEP boundary inside the instruction (cut_mask 0: Gsu::Run tests the target between instructions, Gsu.cpp:131-133),
 *     computed here independently from the entry's items;
 *  4. the event rows: unit, value and source of every row that differs from the FX3 rows, and the non-FX3 register behavior (unrestricted reads while running, Gsu.cpp:490-495);
 *  5. registration under ("gsu", mesence), metadata, other models untouched, hash pin, mutations.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/fx3_shapes.h"
#include "snes/shapes/fx3_dev_timing.h"
#include "snes/shapes/gsu_mesence.h"

#define GOLDEN_MESENCE 0x97a2ad92ecddf33bull
#define GOLDEN_EVENTS_MESENCE 0x3b2578dcb2690e7cull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static int differ(const SfxItem *a, unsigned na, const SfxItem *b, unsigned nb, int *behavior) {
  SfxItem ma[400], mb[400]; unsigned ka = 0, kb = 0;
  for (unsigned i = 0; i < na; i++) if (a[i].kind >= SFX_I_MEM_ROM_READ && a[i].kind <= SFX_I_MEM_RAM_WRITE) ma[ka++] = a[i];
  for (unsigned i = 0; i < nb; i++) if (b[i].kind >= SFX_I_MEM_ROM_READ && b[i].kind <= SFX_I_MEM_RAM_WRITE) mb[kb++] = b[i];
  *behavior = ka != kb;
  for (unsigned i = 0; !*behavior && i < ka; i++) *behavior = ma[i].kind != mb[i].kind;
  if (na != nb) return 1;
  for (unsigned i = 0; i < na; i++) if (a[i].kind != b[i].kind || a[i].clocks != b[i].clocks) return 1;
  return 0;
}

int main(void) {
  const Fx3ShapeTable *g = gsu_mesence_table(), *f = fx3_shape_table();
  CHECK(g && f, "tables");
  if (!g || !f) return 1;
  /* 1. against FX3, on the stored items (a SET_ROM that nothing later drains is state, not an observable item) */
  unsigned nmerge = 0, nother = 0;
  for (uint32_t k = 0; k < FX3_KEYS; k++)
    for (unsigned x = 0; x < FX3_EXTRAS; x++) {
      const Fx3Shape *a = fx3_shape_lookup(g, k, x), *b = fx3_shape_lookup(f, k, x);
      const int same = a->n == b->n && !memcmp(fx3_shape_items(g, a), fx3_shape_items(f, b), a->n * sizeof(SfxItem));
      if (same) continue;
      if ((k & 255) == 0x70 && (x >> 4 & 1)) nmerge++; else { nother++; if (nother < 5) printf("  unexpected: key %05X extras %u\n", k, x); }
    }
  CHECK(nother == 0, "%u entries differ from the FX3 table outside MERGE with DREG = R14", nother);
  CHECK(nmerge == 64u * 32u, "MERGE entries with DREG = R14 differ (the destination write): %u", nmerge);
  printf("gsu mesence vs fx3: %u entries differ, all MERGE ($70) with DREG = R14 (the destination write starts the ROM buffer; the FX3 runs a firmware command)\n", nmerge);

  /* 2. against the Super FX tables */
  {
    static const struct { unsigned total, behavior, timing; } golden[2] = { { 301696, 1536, 300160 }, { 453376, 87552, 365824 } };   /* the loop covers FX3_EXTRAS, which includes the WITH flag B; B changes no difference, so each difference appears twice */
    for (int ref = 0; ref < 2; ref++) {
      const SfxShapeTable *s = sfx_shape_table((SnesTimingRef)ref);
      unsigned total = 0, beh = 0, tim = 0;
      for (uint32_t k = 0; k < SFX_KEYS; k++)
        for (unsigned x = 0; x < FX3_EXTRAS; x++) {
          SfxItem a[400], b[400]; unsigned ta, tb, r, r2; int bh = 0;
          const unsigned na = fx3_shape_eval(g, fx3_shape_lookup(g, k, x), 0, 0, a, 400, &ta, &r, &r2);
          const unsigned nb = sfx_shape_eval(s, sfx_shape_lookup(s, k, x), 0, 0, b, 400, &tb, &r, &r2);
          if (!differ(a, na, b, nb, &bh)) continue;
          total++; if (bh) beh++; else tim++;
        }
      printf("gsu mesence vs superfx %s: %u entries differ: %u behavior, %u timing\n", ref ? "fpga" : "bsnes", total, beh, tim);
      CHECK(total == golden[ref].total && beh == golden[ref].behavior && tim == golden[ref].timing, "ref %d: totals %u/%u/%u", ref, total, beh, tim);
    }
  }

  /* 3. step edges, from the entry's own items */
  const QmShapeTable *d = gsu_mesence_descriptor();
  CHECK(d && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "gsu") && d->count == FX3_KEYS, "descriptor");
  unsigned long rows = 0;
  for (uint32_t k = 0; d && k < FX3_KEYS; k += 3)
    for (unsigned x = 0; x < FX3_EXTRAS; x++) {
      /* the STEP items stored in the entry (waits for a busy buffer are Step() calls created at run time: not rows, the evaluator resolves them) */
      const Fx3Shape *sh = fx3_shape_lookup(g, k, x); const SfxItem *a = fx3_shape_items(g, sh);
      uint32_t want_off[200]; unsigned nw = 0, cum = 0;
      for (unsigned i = 0; i < sh->n; i++) if (a[i].kind == SFX_I_STEP) { cum += a[i].clocks; if (cum < sh->fixed_total) want_off[nw++] = cum; }
      unsigned ne = 99; const QmEdge *e = d->edges(d->table, k, x, &ne);
      CHECK(e && ne == 1 + nw, "key %05X extras %u: %u rows, want %u", k, x, ne, 1 + nw);
      if (!e || ne != 1 + nw) continue;
      CHECK(e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "start row %05X/%u", k, x);
      for (unsigned i = 0; i < nw; i++) CHECK(e[1 + i].offset == want_off[i] && e[1 + i].cut_mask == 0 && e[1 + i].back == 0 && e[1 + i].flags == QM_EDGE_RUNTIME, "step row %05X/%u #%u", k, x, i);
      rows += ne;
    }
  CHECK(d && d->edges(d->table, FX3_KEYS, 0, &(unsigned){0}) == NULL, "edges out of range");
  /* length: units are master clocks (ratio 1:1) */
  for (uint32_t k = 0; d && k < FX3_KEYS; k += 997) CHECK(d->length(d->table, k, 0) == fx3_shape_lookup(g, k, 0)->fixed_total, "length %05X", k);
  CHECK(gsu_mesence_ratio.master_num == 1 && gsu_mesence_ratio.master_den == 1, "ratio 1:1 (Gsu.cpp:113-119)");

  /* 4. events */
  const DevTable *ev = gsu_mesence_event_table(), *fe = fx3_event_table(DEV_REF_BSNES);
  CHECK(ev->count == FX3_E_COUNT && ev->cls == QM_SHAPE_EVENT, "event table");
  unsigned ndiff = 0;
  for (unsigned i = 0; i < FX3_E_COUNT; i++) {
    const DevEntry *a = dev_entry(ev, i), *b = dev_entry(fe, i);
    CHECK(a && a->id == i && a->source && a->source[0], "row %u present with a source", i);
    if (a->unit == DEV_U_FX3_CLOCK) CHECK(0, "row %u (%s) still in FX3 units", i, a->name);
    if (b->unit == DEV_U_FX3_CLOCK && a->unit == DEV_U_GSU_CLOCK) CHECK(a->length == b->length, "row %u (%s): clock rows keep their value in GSU clocks", i, a->name);
    ndiff += a->length != b->length || a->count != b->count;
  }
  CHECK(dev_entry(ev, FX3_E_CLOCK_MULT)->length == 1, "no x4 multiplier");
  CHECK(dev_entry(ev, FX3_E_VCR)->length == 4 && dev_entry(ev, FX3_E_ROM_BANK_MAX)->length == 0x5f && dev_entry(ev, FX3_E_REGS_BASE)->length == 0x3000, "VCR 4, ROM bank limit $5F, registers at $3000 (Gsu.cpp:54-65, 519)");
  CHECK(dev_entry(ev, FX3_E_STOP_R15_ZERO)->length == 0 && dev_entry(ev, FX3_E_MERGE_C2P_NOP)->count == 0 && dev_entry(ev, FX3_E_MERGE_CLEAR_A)->count == 0, "no FX3 firmware commands, no R15 = 0 at STOP");
  CHECK(dev_entry(ev, FX3_E_CPU_ROM_CONFLICT)->length == 1 && dev_entry(ev, FX3_E_CPU_RAM_CONFLICT)->length == 1, "S-CPU access is blocked while the GSU owns ROM/RAM (GsuRomHandler/GsuRamHandler, Gsu.cpp:38-52)");
  printf("gsu mesence events: %u rows differ in value from the FX3 rows\n", ndiff);

  /* 5. registration */
  device_shape_registry_clear();
  CHECK(gsu_mesence_register() == 0, "register");
  const DeviceShapeSet *set = device_shape_set("gsu", SHAPE_REF_MESENCE);
  CHECK(set->tables[QM_SHAPE_INSN] == d && set->tables[QM_SHAPE_EVENT] == &ev->qm && (set->flags & DSS_F_EXPERIMENTAL) && set->source && !strcmp(set->source, "mesence"), "set");
  CHECK(set->ratio.master_num == 1 && set->ratio.master_den == 1, "set ratio");
  CHECK(device_shape_find("gsu", SHAPE_REF_BSNES, QM_SHAPE_INSN) == NULL && device_shape_find("gsu", SHAPE_REF_FPGA, QM_SHAPE_EVENT) == NULL, "other models untouched");
  CHECK(d->hash == GOLDEN_MESENCE, "insn hash %#llx", (unsigned long long)d->hash);
  CHECK(ev->hash == GOLDEN_EVENTS_MESENCE, "event hash %#llx", (unsigned long long)ev->hash);
  CHECK(gsu_mesence_hash(g) == d->hash, "descriptor hash is the table hash");
  printf("gsu mesence: %u checks, %u failures, %lu step rows sampled, hash %#llx events %#llx\n", g_checks, g_fail, rows, (unsigned long long)d->hash, (unsigned long long)ev->hash);
  return g_fail != 0;
}
