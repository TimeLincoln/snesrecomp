/*
 * superfx_shapes_devcheck: the instruction table (superfx_shapes.*, generated from the core) is CHECKED AGAINST the device table
 * (superfx_dev_timing.*), which OWNS the parameters (spec 3.5/5.7). No parameter is defined twice: this test derives each overlapping value from
 * the instruction table's cycle lists and requires equality with the device table's entry, per CLSR and per reference. Any difference is
 * printed as a CONFLICT and fails the test; nothing is resolved silently.
 *
 * Compared (per reference, per CLSR): cache hit, uncached access, cache fill (fetch shapes); ROM-buffer latency (rom_after of a R14 write),
 * RAM store stall at issue and RAM store busy (STB), RAM load stall (LDB, LDW), plot plane access (PLOT flush), RPIX extra clocks, and the
 * PLOT background flag. Not comparable: the start delay (SFX_E_START_DELAY_*) happens at the S-CPU's write of the R15 high byte, outside any
 * instruction; it has no counterpart in the instruction table and is pinned against the core by superfx_dev_timing_test.
 */
#include <stdio.h>
#include <string.h>
#include "snes/shapes/superfx_shapes.h"
#include "superfx_dev_timing.h"

static unsigned g_fail, g_ok, g_note;
static unsigned val(DevRef r, unsigned id) { return sfx_event_table(r)->e[id].length; }
static unsigned flag(DevRef r, unsigned id) { return sfx_event_table(r)->e[id].length; }
#define EQ(what, got, want) do { if ((got) != (want)) { g_fail++; printf("CONFLICT %s: instruction table %u, device table %u\n", what, (unsigned)(got), (unsigned)(want)); } else { g_ok++; printf("ok       %s = %u\n", what, (unsigned)(got)); } } while (0)

static const SfxShape *shp(const SfxShapeTable *t, unsigned op, unsigned alt, unsigned clsr, unsigned fetch, unsigned pix, unsigned d14) {
  return sfx_shape_lookup(t, sfx_key(op, alt, clsr, 0, 0), sfx_extras(fetch, pix, d14));
}
static unsigned count_kind(const SfxShapeTable *t, const SfxShape *s, unsigned kind) {
  unsigned n = 0; const SfxItem *it = sfx_shape_items(t, s);
  for (unsigned i = 0; i < s->n; i++) n += it[i].kind == kind;
  return n;
}

int main(void) {
  for (int r = 0; r < 2; r++) {
    const SfxShapeTable *t = sfx_shape_table((SnesTimingRef)r);
    const DevRef d = (DevRef)r;
    printf("-- %s\n", r ? "fpga" : "bsnes");
    for (unsigned c = 0; c < 2; c++) {
      char n[128];
      const SfxShape *hit = shp(t, 0x01, 0, c, SFX_FETCH_HIT, 0, 0);
      const SfxShape *fil = shp(t, 0x01, 0, c, SFX_FETCH_FILL, 0, 0);
      const SfxShape *rom = shp(t, 0x01, 0, c, SFX_FETCH_ROM, 0, 0);
      snprintf(n, sizeof n, "cache_hit_c%u", c); EQ(n, hit->fixed_total, val(d, c ? SFX_E_CACHE_HIT_C1 : SFX_E_CACHE_HIT_C0));
      snprintf(n, sizeof n, "access_c%u", c); EQ(n, rom->fixed_total, val(d, c ? SFX_E_ACCESS_C1 : SFX_E_ACCESS_C0));
      snprintf(n, sizeof n, "cache_fill_c%u", c); EQ(n, fil->fixed_total, val(d, c ? SFX_E_CACHE_FILL_C1 : SFX_E_CACHE_FILL_C0));
      const unsigned base = hit->fixed_total;   /* the instruction's own fetch from the cache */

      /* ROM-buffer latency: an instruction that writes R14 (LSR with DREG == R14) leaves the buffer busy for the latency; with DREG != R14 it does not */
      const SfxShape *w14 = shp(t, 0x03, 0, c, SFX_FETCH_HIT, 0, 1), *n14 = shp(t, 0x03, 0, c, SFX_FETCH_HIT, 0, 0);
      snprintf(n, sizeof n, "rombuf_latency_c%u", c); EQ(n, w14->rom_after, val(d, c ? SFX_E_ROMBUF_LATENCY_C1 : SFX_E_ROMBUF_LATENCY_C0));
      snprintf(n, sizeof n, "rombuf_latency_c%u (no R14: none)", c); EQ(n, n14->rom_after, 0u);

      /* RAM store (STB, opcode 30 with ALT1): stall at issue = clocks beyond the plain fetch; busy afterwards = ram_after */
      const SfxShape *stb = shp(t, 0x30, 1, c, SFX_FETCH_HIT, 0, 0);
      snprintf(n, sizeof n, "ram_store_stall_c%u", c); EQ(n, stb->fixed_total - base, val(d, c ? SFX_E_RAM_STORE_STALL_C1 : SFX_E_RAM_STORE_STALL_C0));
      /* DEFINITION DIFFERENCE (not a conflict of values, listed): the device entry is the busy time write_ram_buffer sets (access minus the
       * clock enable under fpga); the instruction table's ram_after is what STB leaves, which is that plus the byte store's own clock
       * enable (superfx_core.inc write_ram_buffer comment "a byte one access plus a clock-enable (STB adds it)"). The relation is checked. */
      const unsigned busy = val(d, c ? SFX_E_RAM_STORE_BUSY_C1 : SFX_E_RAM_STORE_BUSY_C0), stall = val(d, c ? SFX_E_RAM_STORE_STALL_C1 : SFX_E_RAM_STORE_STALL_C0);
      if (stb->ram_after != busy) { g_note++; printf("note     ram_store_busy_c%u: STB leaves %u = device busy %u + clock enable %u (definition differs, relation holds)\n", c, stb->ram_after, busy, stall); }
      snprintf(n, sizeof n, "ram_store_busy_c%u (STB ram_after = busy + clock enable)", c); EQ(n, stb->ram_after, busy + stall);
      /* and a word store (STW) leaves busy + one more access under fpga (the high byte is queued behind the low byte's access); under bsnes
       * the second write restarts the busy time, so it leaves busy */
      const SfxShape *stw = shp(t, 0x30, 0, c, SFX_FETCH_HIT, 0, 0);
      snprintf(n, sizeof n, "ram_store_busy_c%u (STW ram_after: bsnes busy, fpga busy + access)", c); EQ(n, stw->ram_after, r ? busy + val(d, c ? SFX_E_ACCESS_C1 : SFX_E_ACCESS_C0) : busy);

      /* RAM load (LDB opcode 40 ALT1: one byte; LDW opcode 40: two): the stall the instruction adds to its fetch */
      const SfxShape *ldb = shp(t, 0x40, 1, c, SFX_FETCH_HIT, 0, 0), *ldw = shp(t, 0x40, 0, c, SFX_FETCH_HIT, 0, 0);
      snprintf(n, sizeof n, "ram_load_byte_c%u", c); EQ(n, ldb->fixed_total - base, val(d, c ? SFX_E_RAM_LOAD_BYTE_C1 : SFX_E_RAM_LOAD_BYTE_C0));
      snprintf(n, sizeof n, "ram_load_word_c%u", c); EQ(n, ldw->fixed_total - base, val(d, c ? SFX_E_RAM_LOAD_WORD_C1 : SFX_E_RAM_LOAD_WORD_C0));

      /* PLOT flush (pixel cache full): every plane write is one access. bsnes charges them at the flush (the plot_background flag is 0);
       * fpga runs them on the RAM unit: ram_after holds them and the instruction itself adds nothing */
      const SfxShape *pl = shp(t, 0x4c, 0, c, SFX_PIX_FLUSH_FULL ? SFX_FETCH_HIT : SFX_FETCH_HIT, SFX_PIX_FLUSH_FULL, 0);
      const unsigned planes = count_kind(t, pl, SFX_I_MEM_RAM_WRITE);
      const unsigned bg = pl->ram_after != 0;
      snprintf(n, sizeof n, "plot_background (c%u)", c); EQ(n, bg, flag(d, SFX_E_PLOT_BACKGROUND));
      snprintf(n, sizeof n, "plot_plane_c%u", c);
      EQ(n, planes ? (bg ? pl->ram_after : pl->fixed_total - base) / planes : 0u, val(d, c ? SFX_E_PLOT_PLANE_C1 : SFX_E_PLOT_PLANE_C0));

      /* RPIX (PLOT with ALT1, nothing pending): fetch + one plane access per bit plane read, plus the extra clocks the fpga adds */
      const SfxShape *rp = shp(t, 0x4c, 1, c, SFX_FETCH_HIT, SFX_PIX_NONE, 0);
      const unsigned reads = count_kind(t, rp, SFX_I_MEM_RAM_READ);
      const unsigned plane = val(d, c ? SFX_E_PLOT_PLANE_C1 : SFX_E_PLOT_PLANE_C0);
      snprintf(n, sizeof n, "rpix_extra_c%u", c); EQ(n, rp->fixed_total - base - reads * plane, val(d, c ? SFX_E_RPIX_EXTRA_C1 : SFX_E_RPIX_EXTRA_C0));
    }
  }
  printf("%u compared, %u conflicts, %u definition notes\n", g_ok + g_fail, g_fail, g_note);
  return g_fail != 0;
}
