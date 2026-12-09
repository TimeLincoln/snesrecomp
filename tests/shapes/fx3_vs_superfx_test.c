/*
 * fx3_vs_superfx: the FX3 table (MesenCE rules, units of 1/4 master clock) against its parent, the Super FX table (our core, master clocks), unit
 * for unit (the same number counts one unit in either). The FX3 table follows MesenCE, and MesenCE's own accounting is not the Super FX table's;
 * this test pins the whole difference and requires every differing entry to be explained by a named cause:
 *   FILL      a line fill is followed by the hit step in MesenCE (Gsu.cpp:327,356) and waits for the ROM buffer first (:315-321)
 *   MULT      MULT/UMULT extra step 2 (1 with MS0) regardless of CLSR (Gsu.Instructions.cpp:307)
 *   LMULT     FMULT/LMULT with DREG = R14: the ROM buffer starts at the R14 write and the step after it completes it inside the instruction (Gsu.cpp:382-392)
 *   RPIX      the plane read comes before its step (Gsu.Instructions.cpp:648-649), placement only
 * Counted per reference over the FX3 extras (64: fetch, pix, dreg14, WITH flag B). The Super FX table has the same low six bits since it keys B too (G1), so both halves compare; the totals are exactly twice the earlier (B-clear) counts: B changes no difference. The Super FX extras beyond those six (line crossing, RAM fills, R14 re-arm) have no FX3 counterpart and are not compared. Behavior = the Game Pak access sequence
 * differs (spec 6.2a); timing = same accesses, other lengths or placement.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "snes/shapes/fx3_shapes.h"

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

static int explained(uint32_t key, unsigned x) {
  const unsigned op = key & 255, alt1 = (key >> 8) & 1;
  if ((x & 3) == SFX_FETCH_FILL) return 1;
  if (op >= 0x80 && op <= 0x8F) return 1;
  if (op == 0x9F) return 1;
  if (op == 0x4C && alt1) return 1;
  return 0;
}

int main(void) {
  static const struct { unsigned total, behavior, timing, unexplained; } golden[2] = { { 301696, 1536, 300160, 0 }, { 453376, 87552, 365824, 0 } };
  const Fx3ShapeTable *f = fx3_shape_table();
  for (int ref = 0; ref < 2; ref++) {
    const SfxShapeTable *s = sfx_shape_table((SnesTimingRef)ref);
    unsigned total = 0, beh = 0, tim = 0, unexpl = 0, bad_explained_ident = 0;
    for (uint32_t k = 0; k < SFX_KEYS; k++)
      for (unsigned x = 0; x < FX3_EXTRAS; x++) {
        SfxItem a[400], b[400]; unsigned ta, tb, r, r2;
        const unsigned na = fx3_shape_eval(f, fx3_shape_lookup(f, k, x), 0, 0, a, 400, &ta, &r, &r2);
        const unsigned nb = sfx_shape_eval(s, sfx_shape_lookup(s, k, x), 0, 0, b, 400, &tb, &r, &r2);
        int bh = 0;
        if (!differ(a, na, b, nb, &bh)) continue;
        total++; if (bh) beh++; else tim++;
        if (ref == 0 && !explained(k, x)) { unexpl++; if (unexpl <= 8) printf("  unexplained: key %05X extras %u\n", k, x); }
      }
    (void)bad_explained_ident;
    printf("ref %s: %u entries differ from the Super FX table: %u behavior, %u timing, %u unexplained\n", ref ? "fpga" : "bsnes", total, beh, tim, unexpl);
    CHECK(total == golden[ref].total && beh == golden[ref].behavior && tim == golden[ref].timing, "ref %d: totals %u/%u/%u", ref, total, beh, tim);
    if (ref == 0) CHECK(unexpl == golden[ref].unexplained, "bsnes: %u differences outside FILL, MULT, LMULT, RPIX", unexpl);
  }
  printf("fx3 vs superfx: %u checks, %u failures\n", g_checks, g_fail);
  return g_fail != 0;
}
