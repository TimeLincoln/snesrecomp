/* Super FX device-side shape table (runner/src/snes/shapes/superfx_dev_timing.c) against the old core. superfx.c is included, so
 * both core variants (the bsnes and the fpga one, compiled side by side) are probed directly in every run: the start delay at the
 * R15 strobe, the cache hit and line-fill clocks (per-instruction consumed clocks of a program that fills the cache), the ROM
 * buffer latency, RAM load/store stalls and busy time, the pixel-cache flush, STOP and the IRQ. argv[1] picks the timing
 * reference the S-CPU-visible paths (superfx_cpu_write_io, run_one) use; the table of that reference is compared with them, and
 * both references' tables with the explicit variants. Synthetic programs only. */
#define _POSIX_C_SOURCE 200809L
#include "../../runner/src/snes/superfx.c"
#include "shapes/superfx_dev_timing.h"

uint32_t snes_saveload_get_version(void) { return 13; }
static uint8_t romb[1 << 17], ramb[1 << 16];
static int g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

static SuperFx *mk(unsigned clsr, uint8_t first, const char *ref) {
  setenv("SNESRECOMP_TIMING_REF", ref, 1);
  memset(romb, 0x01, sizeof romb); romb[0] = first; romb[0x60] = 0x00;
  memset(ramb, 0, sizeof ramb);
  SuperFx *fx = superfx_create(romb, sizeof romb, ramb, sizeof ramb);
  superfx_cpu_write_io(fx, 0x3039, (uint8_t)clsr); superfx_cpu_write_io(fx, 0x3037, 0); superfx_cpu_write_io(fx, 0x303a, 25);
  superfx_cpu_write_io(fx, 0x3038, 0); superfx_cpu_write_io(fx, 0x3034, 0); superfx_cpu_write_io(fx, 0x301e, 0);
  return fx;
}
#define V(ev, c) ((int64_t)dev_entry(sfx_event_table(R), SFX_E_##ev##_C0 + (c))->length)
#define W(ev) ((int64_t)dev_entry(sfx_event_table(R), SFX_E_##ev)->length)

static void probe_ref(DevRef R, const char *refname) {
  for (unsigned c = 0; c < 2; c++) {
    SuperFx *fx = mk(c, 0x02, refname);          /* CACHE, then NOPs: the code cache fills a line every 16 bytes */
    const int64_t before = fx->clock_credit;
    superfx_cpu_write_io(fx, 0x301f, 0x80);
    CHECK(-(fx->clock_credit - before) == V(START_DELAY, c));
    fx->clock_credit = 0;
    int64_t seq[40];
    unsigned n = 0;
    for (; n < 40 && (fx->sfr & SFR_G); n++) { const int64_t b = fx->clock_credit; run_one(fx); seq[n] = b - fx->clock_credit; }
    CHECK(n == 40);
    CHECK(seq[0] == V(ACCESS, c) && seq[1] == V(ACCESS, c));        /* the CACHE instruction's own fetches come from ROM */
    CHECK(seq[2] == V(CACHE_FILL, c));                                /* the first fetch in the line fills it */
    CHECK(seq[3] == V(CACHE_HIT, c) && seq[15] == V(CACHE_HIT, c));
    CHECK(seq[16] == V(CACHE_FILL, c) && seq[32] == V(CACHE_FILL, c));
    CHECK(V(CACHE_FILL, c) == 16 * V(ACCESS, c) + V(CACHE_FILL_OVERHEAD, c));
    superfx_destroy(fx);
    /* uncached: the program runs from ROM with the cache never enabled */
    fx = mk(c, 0x01, refname);
    superfx_cpu_write_io(fx, 0x301f, 0x80);
    fx->clock_credit = 0;
    for (unsigned i = 0; i < 8; i++) { const int64_t b = fx->clock_credit; run_one(fx); CHECK(b - fx->clock_credit == V(ACCESS, c)); }
    superfx_destroy(fx);
  }
}

/* the explicit core variants (both references in one run) */
static void probe_variants(void) {
  for (unsigned c = 0; c < 2; c++) {
    for (unsigned r = 0; r < 2; r++) {
      const DevRef R = (DevRef)r;
      SuperFx *fx = mk(c, 0x01, r ? "fpga" : "bsnes");
      /* ROM buffer */
      fx->romcl = 0;
      if (r) update_rom_buffer_fpga(fx); else update_rom_buffer_bsnes(fx);
      CHECK((int64_t)fx->romcl == V(ROMBUF_LATENCY, c));
      /* RAM store: stall at issue, then the unit's busy time */
      fx->ramcl = 0; fx->clock_credit = 0;
      if (r) write_ram_buffer_fpga(fx, 0x10, 0x55); else write_ram_buffer_bsnes(fx, 0x10, 0x55);
      CHECK(-fx->clock_credit == V(RAM_STORE_STALL, c));
      CHECK((int64_t)fx->ramcl == V(RAM_STORE_BUSY, c));
      /* RAM loads */
      fx->ramcl = 0; fx->clock_credit = 0;
      if (r) ram_load_stall_fpga(fx, 2); else ram_load_stall_bsnes(fx, 2);
      CHECK(-fx->clock_credit == V(RAM_LOAD_WORD, c));
      fx->clock_credit = 0;
      if (r) ram_load_stall_fpga(fx, 1); else ram_load_stall_bsnes(fx, 1);
      CHECK(-fx->clock_credit == V(RAM_LOAD_BYTE, c));
      /* pixel cache flush of a full 8-pixel group: bpp plane accesses, charged (bsnes) or left on the RAM unit (fpga) */
      fx->ramcl = 0; fx->clock_credit = 0;
      const unsigned planes = bpp(fx);
      memset(&fx->pixel[0], 0, sizeof fx->pixel[0]);
      fx->pixel[0].bitpend = 0xff;
      if (r) flush_pixel_fpga(fx, &fx->pixel[0]); else flush_pixel_bsnes(fx, &fx->pixel[0]);
      CHECK(planes && planes <= 8);
      if (!W(PLOT_BACKGROUND)) CHECK(-fx->clock_credit == (int64_t)planes * V(PLOT_PLANE, c) && fx->ramcl == 0);
      else CHECK(fx->clock_credit == 0 && (int64_t)fx->ramcl == (int64_t)planes * V(PLOT_PLANE, c));
      /* RPIX: plane reads plus the extra */
      fx->ramcl = 0; fx->clock_credit = 0;
      if (r) rpix_fpga(fx, 3, 4); else rpix_bsnes(fx, 3, 4);
      CHECK(-fx->clock_credit == (int64_t)planes * V(PLOT_PLANE, c) + V(RPIX_EXTRA, c));
      superfx_destroy(fx);
    }
  }
  /* an S-CPU write of R14: the buffer load starts (bsnes) or not (fpga) */
  for (unsigned r = 0; r < 2; r++) {
    SuperFx *fx = mk(0, 0x01, r ? "fpga" : "bsnes");
    fx->romcl = 0;
    superfx_cpu_write_io(fx, 0x301c, 0x34);
    CHECK((fx->romcl != 0) == (int)dev_entry(sfx_event_table((DevRef)r), SFX_E_ROMBUF_CPU_R14)->length);
    superfx_destroy(fx);
  }
  /* STOP: G falls and the IRQ is raised by the same instruction */
  for (unsigned r = 0; r < 2; r++) {
    SuperFx *fx = mk(0, 0x00, r ? "fpga" : "bsnes");
    superfx_cpu_write_io(fx, 0x301f, 0x80);
    fx->clock_credit = 0;
    CHECK(fx->sfr & SFR_G);
    for (unsigned i = 0; i < 4 && (fx->sfr & SFR_G); i++) run_one(fx);
    CHECK(!(fx->sfr & SFR_G) && fx->irq_pending && (fx->sfr & SFR_IRQ));
    CHECK(dev_entry(sfx_event_table((DevRef)r), SFX_E_STOP_IRQ)->length == 0);
    superfx_destroy(fx);
  }
}

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "bsnes";
  const DevRef ref = !strcmp(name, "fpga") ? DEV_REF_FPGA : DEV_REF_BSNES;
  probe_ref(ref, name);
  probe_variants();
  const QmShapeTable *q = sfx_event_shapes(ref);
  CHECK(q->cls == QM_SHAPE_EVENT && q->count == SFX_E_COUNT && !qm_shape_lookup(q, SFX_E_COUNT, 0));
  const DevTable *b = sfx_event_table(DEV_REF_BSNES), *f = sfx_event_table(DEV_REF_FPGA);
  CHECK(b->hash != f->hash);
  printf("superfx device hash bsnes %016llx fpga %016llx\n", (unsigned long long)b->hash, (unsigned long long)f->hash);
  CHECK(b->hash == 0x1229c5752927fed4ull && f->hash == 0xded48e384e71e78aull);   /* pinned */
  printf("superfx device timing [%s]: %d checks PASS\n", name, g_checks);
  return 0;
}
