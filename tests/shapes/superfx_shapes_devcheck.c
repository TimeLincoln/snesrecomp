/*
 * superfx_shapes_devcheck: reconciles the Super FX instruction table with the device-side table (feat/shapes-devices,
 * runner/src/snes/shapes/superfx_dev_timing.*). Neither branch holds the other's files, so this is built only when the device
 * files are given: gcc ... -I<devices>/runner/src/snes/shapes tests/shapes/superfx_shapes_devcheck.c <devices>/.../dev_shape.c
 * <devices>/.../superfx_dev_timing.c + the instruction-table sources. No parameter is defined twice: the instruction table's
 * values come from the core; this test reads the device table's value for each overlapping event and requires equality.
 */
#include <stdio.h>
#include <string.h>
#include "snes/shapes/superfx_shapes.h"
#include "superfx_dev_timing.h"

static unsigned g_fail;
static unsigned val(DevRef r, unsigned id) { return sfx_event_table(r)->e[id].length; }
#define EQ(what, got, want) do { if ((got) != (want)) { g_fail++; printf("CONFLICT %s: instruction table %u, device table %u\n", what, (unsigned)(got), (unsigned)(want)); } else printf("ok       %s = %u\n", what, (unsigned)(got)); } while (0)

int main(void) {
  for (int r = 0; r < 2; r++) {
    const SfxShapeTable *t = sfx_shape_table((SnesTimingRef)r);
    const DevRef d = (DevRef)r;
    printf("-- %s\n", r ? "fpga" : "bsnes");
    for (unsigned c = 0; c < 2; c++) {
      char n[64];
      const SfxShape *hit = sfx_shape_lookup(t, sfx_key(0x01, 0, c, 0, 0), sfx_extras(SFX_FETCH_HIT, 0, 0));
      const SfxShape *fil = sfx_shape_lookup(t, sfx_key(0x01, 0, c, 0, 0), sfx_extras(SFX_FETCH_FILL, 0, 0));
      const SfxShape *rom = sfx_shape_lookup(t, sfx_key(0x01, 0, c, 0, 0), sfx_extras(SFX_FETCH_ROM, 0, 0));
      snprintf(n, sizeof n, "cache_hit_c%u", c); EQ(n, hit->fixed_total, val(d, c ? SFX_E_CACHE_HIT_C1 : SFX_E_CACHE_HIT_C0));
      snprintf(n, sizeof n, "access_c%u", c); EQ(n, rom->fixed_total, val(d, c ? SFX_E_ACCESS_C1 : SFX_E_ACCESS_C0));
      snprintf(n, sizeof n, "cache_fill_c%u", c); EQ(n, fil->fixed_total, val(d, c ? SFX_E_CACHE_FILL_C1 : SFX_E_CACHE_FILL_C0));
    }
  }
  printf("%u conflicts\n", g_fail);
  return g_fail != 0;
}
