/* ROM page table (cart.c cart_rom_pages_*): for every cart type and mapping, with synthetic images built here (no real
 * ROMs), cart_getRomPtr (answering from the table) equals cart_getRomPtr_ref (the per-access derivation) at every
 * bank:page edge and at a dense sample of addresses (every address for one cart); mapping-register writes rebuild exactly
 * the pages that map differently; a state load / reset rebuilds when the registers changed under the table.
 * The SA-1 Super MMC and the S-DD1 banking are small models here (the real chips are not linked): they select the same
 * regions by the same registers as sa1.c / sdd1.c, which is all the table depends on. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/cart.h"
#include "snes/snes.h"
#include "snes/sa1.h"
#include "snes/sdd1.h"

/* Take the SA-1 / S-DD1 entry points the cart reaches out of the shared inert stubs, then define them below. */
#define sa1_create stub_sa1_create
#define sa1_destroy stub_sa1_destroy
#define sa1_cpu_memory_ptr stub_sa1_cpu_memory_ptr
#define sa1_cpu_write stub_sa1_cpu_write
#define sdd1_create stub_sdd1_create
#define sdd1_destroy stub_sdd1_destroy
#define sdd1_lorom_window_offset stub_sdd1_lorom_window_offset
#define sdd1_mmc_offset stub_sdd1_mmc_offset
#define sdd1_write stub_sdd1_write
#include "cart_coprocessor_stubs.h"
#undef sa1_create
#undef sa1_destroy
#undef sa1_cpu_memory_ptr
#undef sa1_cpu_write
#undef sdd1_create
#undef sdd1_destroy
#undef sdd1_lorom_window_offset
#undef sdd1_mmc_offset
#undef sdd1_write

uint32_t g_interp816_cur_pc;
uint32_t snes_saveload_get_version(void) { return 0; }
void cpu_trace_offrails(const char *what, uint32_t addr) { (void)what; (void)addr; }
void superfx_saveload(SuperFx *f, struct SaveLoadInfo *s) { (void)f; (void)s; }
void superfx_saveload_flight(SuperFx *f, struct SaveLoadInfo *s, bool present) { (void)f; (void)s; (void)present; }
void cx4_saveload(Cx4 *c, struct SaveLoadInfo *s) { (void)c; (void)s; }
void dsp1_saveload(Dsp1 *d, struct SaveLoadInfo *s) { (void)d; (void)s; }
void sdd1_saveload(Sdd1 *d, struct SaveLoadInfo *s) { (void)d; (void)s; }
void sa1_saveload(Sa1 *d, struct SaveLoadInfo *s) { (void)d; (void)s; }
void cx4_reset(Cx4 *c) { (void)c; }
void dsp1_reset(Dsp1 *d) { (void)d; }
void superfx_reset(SuperFx *f) { (void)f; }

static int g_failures;
static Cart *g_cart;   /* the cart under test: the models below point into its image */

static void check(int cond, const char *what, unsigned bank, unsigned adr) {
  if (!cond) {
    if (g_failures < 40)
      fprintf(stderr, "FAIL: %s at $%02X:%04X\n", what, bank, adr);
    g_failures++;
  }
}

/* ---- S-DD1 model: the registers and the two offset functions, as sdd1.c ---- */
static Sdd1 g_sdd1;
void sdd1_reset(Sdd1 *s) { s->r4804 = 0; s->r4805 = 1; s->r4806 = 2; s->r4807 = 3; }
Sdd1 *sdd1_create(const uint8_t *r, uint32_t n, uint8_t *m, uint32_t sz) {
  (void)m; (void)sz;
  memset(&g_sdd1, 0, sizeof g_sdd1);
  g_sdd1.rom = r;
  g_sdd1.rom_size = n;
  return &g_sdd1;
}
void sdd1_destroy(Sdd1 *s) { (void)s; }
void sdd1_write(Sdd1 *s, uint16_t addr, uint8_t val) {
  switch (addr & 0xf) {
    case 4: s->r4804 = val & 0x8f; break;
    case 5: s->r4805 = val & 0x8f; break;
    case 6: s->r4806 = val & 0x8f; break;
    case 7: s->r4807 = val & 0x8f; break;
    default: break;
  }
}
uint32_t sdd1_mmc_offset(Sdd1 *s, uint32_t addr24) {
  const unsigned seg = (addr24 >> 20) & 3;
  const uint8_t page = seg == 0 ? s->r4804 : seg == 1 ? s->r4805 : seg == 2 ? s->r4806 : s->r4807;
  const uint32_t off = ((uint32_t)(page & 0x0f) << 20) | (addr24 & 0xFFFFF);
  return off < s->rom_size ? off : UINT32_MAX;
}
uint32_t sdd1_lorom_window_offset(Sdd1 *s, uint8_t bank, uint16_t adr) {
  if (adr < 0x8000) return UINT32_MAX;
  uint8_t canonical = bank & 0x7f;
  if (canonical >= 0x40) return UINT32_MAX;
  if (canonical >= 0x20) {
    if (bank < 0x80) { if (s->r4805 & 0x80) canonical &= 0x1f; }
    else { if (s->r4807 & 0x80) canonical &= 0x1f; }
  }
  const uint32_t off = ((uint32_t)canonical << 15) | (adr & 0x7fff);
  return off < s->rom_size ? off : UINT32_MAX;
}

/* ---- SA-1 model: Super MMC $2220-$2223, as sa1.c rom_logical_offset / rom_mmc_offset ---- */
struct Sa1 {
  bool bank_mode[4];
  uint8_t bank_select[4];
  bool vector_switch;      /* NMI/IRQ vector switches ($2209 bits): the bank 0 vector bytes are not ROM then */
  uint8_t iram[0x800];
  uint8_t bwram[0x40000];
};
static struct Sa1 g_sa1;
void sa1_reset(Sa1 *s) {
  memset(s->bank_mode, 0, sizeof s->bank_mode);
  s->bank_select[0] = 0; s->bank_select[1] = 1; s->bank_select[2] = 2; s->bank_select[3] = 3;
}
Sa1 *sa1_create(uint8_t *r, uint32_t n, uint8_t *m, uint32_t sz) {
  (void)r; (void)n; (void)m; (void)sz;
  memset(&g_sa1, 0, sizeof g_sa1);
  sa1_reset(&g_sa1);
  return &g_sa1;
}
void sa1_destroy(Sa1 *s) { (void)s; }
void sa1_cpu_write(Sa1 *s, uint8_t bank, uint16_t address, uint8_t data) {
  if ((bank & 0x7f) < 0x40 && address >= 0x2220 && address <= 0x2223) {
    s->bank_select[address - 0x2220] = data & 7u;
    s->bank_mode[address - 0x2220] = (data & 0x80) != 0;
  }
}
static uint32_t sa1_mirror(uint32_t a, uint32_t size) {
  if (!size) return 0;
  return (size & (size - 1)) == 0 ? (a & (size - 1)) : a % size;
}
uint8_t *sa1_cpu_memory_ptr(Sa1 *s, uint8_t bank, uint16_t address) {
  const uint8_t canonical = bank & 0x7f;
  const uint32_t rom_size = g_cart->romSize;
  if (canonical < 0x40 && address >= 0x3000 && address < 0x3800) return &s->iram[address & 0x7ff];
  if (canonical < 0x40 && address >= 0x6000 && address < 0x8000) return &s->bwram[address & 0x1fff];
  if (bank >= 0x40 && bank < 0x50) return &s->bwram[(((uint32_t)(bank - 0x40) << 16) | address) & 0x3ffff];
  if (s->vector_switch && canonical == 0 && address >= 0xffe0 && address < 0xfff0) return NULL;
  uint32_t logical;
  bool low;
  if (address >= 0x8000 && canonical < 0x40) {
    logical = ((bank & 0x80) ? 0x200000u : 0) | ((uint32_t)canonical << 15) | (address & 0x7fffu);
    low = true;
  } else if (bank >= 0xc0) {
    logical = ((uint32_t)(bank - 0xc0) << 16) | address;
    low = false;
  } else {
    return NULL;
  }
  const unsigned seg = (logical >> 20) & 3u;
  if (low && !s->bank_mode[seg]) return &g_cart->rom[sa1_mirror(logical, rom_size)];
  return &g_cart->rom[sa1_mirror(((uint32_t)(s->bank_select[seg] & 7u) << 20) | (logical & 0x0fffffu), rom_size)];
}

/* ---- the comparison ---- */
static uint8_t *table_ptr(Cart *c, unsigned bank, unsigned adr) { return cart_getRomPtr(c, (uint8_t)bank, (uint16_t)adr); }
static uint8_t *ref_ptr(Cart *c, unsigned bank, unsigned adr) { return cart_getRomPtr_ref(c, (uint8_t)bank, (uint16_t)adr); }

static void compare_at(Cart *c, const char *name, unsigned bank, unsigned adr) {
  uint8_t *t = table_ptr(c, bank, adr);
  uint8_t *r = ref_ptr(c, bank, adr);
  /* The class itself: a ROM page's bias reproduces the reference, a NONE page is NULL at every byte. */
  const unsigned idx = (bank << 3) | (adr >> 13);
  if ((c->romPageClass[idx] == CART_PAGE_NONE && r != NULL) ||
      (c->romPageClass[idx] == CART_PAGE_ROM && c->romPageBias[idx] && (r == NULL || (uint8_t *)(c->romPageBias[idx] + adr) != r))) {
    if (g_failures < 40) fprintf(stderr, "FAIL: %s page class %d wrong at $%02X:%04X\n", name, c->romPageClass[idx], bank, adr);
    g_failures++;
  }
  if (t != r) {
    if (g_failures < 40) fprintf(stderr, "FAIL: %s table %p != ref %p at $%02X:%04X\n", name, (void *)t, (void *)r, bank, adr);
    g_failures++;
  }
}

/* Sweep policy: by default three full sweeps of every address (all 16 MiB, bank 0-$FF x 0-$FFFF) in this test -- LoROM 512K after
 * load, S-DD1 after reset, SA-1 after reset -- and page edges plus a dense sample everywhere else (~0.5 s each full sweep). With
 * --full (or SNESRECOMP_FULL_SWEEP=1): every address for every type/size/RAM combination, after load, reset, state load and each
 * mapping event. */
static int g_full;

/* Every bank, every page edge and interior points, the special windows; `dense` also steps through every address. */
static void compare_cart(Cart *c, const char *name, int dense) {
  static const unsigned special[] = {0x2220, 0x2223, 0x3000, 0x37ff, 0x4800, 0x4807, 0x6000, 0x7fff, 0x8000, 0xffdf, 0xffe0,
                                     0xffef, 0xfff0, 0xffff};
  for (unsigned bank = 0; bank < 256; bank++) {
    for (unsigned page = 0; page < 8; page++) {
      const unsigned base = page << 13;
      const unsigned pts[] = {0, 1, 0x7ff, 0x800, 0x1000, 0x1001, 0x1ffe, 0x1fff};
      for (unsigned i = 0; i < sizeof pts / sizeof pts[0]; i++) compare_at(c, name, bank, base + pts[i]);
    }
    for (unsigned i = 0; i < sizeof special / sizeof special[0]; i++) compare_at(c, name, bank, special[i]);
    if (dense) {
      for (unsigned adr = 0; adr < 0x10000; adr++) compare_at(c, name, bank, adr);
    } else {
      for (unsigned adr = bank & 0x1f; adr < 0x10000; adr += 0x1f1) compare_at(c, name, bank, adr);
    }
  }
}

static uint8_t *g_image;

static void stream_nothing(SaveLoadInfo *info, void *data, size_t size) { (void)info; (void)data; (void)size; }

static void make_image(uint32_t size) {
  free(g_image);
  g_image = malloc(size);
  for (uint32_t i = 0; i < size; i++) g_image[i] = (uint8_t)(i * 31u + (i >> 8) * 7u + (i >> 16));
}

static Snes g_snes_fx;

static Cart *new_cart(int type, uint32_t rom_size, uint32_t ram_size) {
  static Cart cart;
  memset(&cart, 0, sizeof cart);
  memset(&g_snes_fx, 0, sizeof g_snes_fx);
  cart.snes = &g_snes_fx;
  g_snes_fx.cart = &cart;
  g_cart = &cart;
  make_image(rom_size);
  cart_load(&cart, type, g_image, (int)rom_size, (int)ram_size);
  return &cart;
}

/* A page the table must have claimed (so the fast path is exercised, not only the fallback). */
static void expect_class(Cart *c, unsigned bank, unsigned page, int cls, const char *what) {
  check(c->romPageClass[(bank << 3) | page] == cls, what, bank, page << 13);
  if (cls == CART_PAGE_ROM) check(c->romPageBias[(bank << 3) | page] != 0, what, bank, page << 13);
}

static void test_plain_types(void) {
  static const struct { int type; const char *name; uint32_t rom; } cfg[] = {
    {CART_LOROM, "LoROM 512K", 0x80000},      {CART_LOROM, "LoROM 3M", 0x300000},
    {CART_LOROM, "LoROM 1.5M non-power-of-2", 0x180000},
    {CART_HIROM, "HiROM 1M", 0x100000},       {CART_HIROM, "HiROM 4M", 0x400000},
    {CART_EXHIROM, "ExHiROM 6M", 0x600000},   {CART_EXLOROM, "ExLoROM 5M", 0x500000},
    {CART_CX4, "Cx4 1M", 0x100000},           {CART_DSP1, "DSP-1 LoROM 1M", 0x100000},
    {CART_DSP1, "DSP-1 LoROM 2M", 0x200000},  {CART_DSP1_HIROM, "DSP-1 HiROM 1M", 0x100000},
    {CART_SUPERFX, "Super FX 1M", 0x100000},  {CART_SDD1, "S-DD1 4M", 0x400000},
  };
  for (unsigned i = 0; i < sizeof cfg / sizeof cfg[0]; i++) {
    for (unsigned r = 0; r < 2; r++) {
      const uint32_t ram = r ? 0x2000 : 0;
      char name[96];
      snprintf(name, sizeof name, "%s ram=%u", cfg[i].name, (unsigned)ram);
      Cart *c = new_cart(cfg[i].type, cfg[i].rom, ram);
      if (cfg[i].type == CART_SDD1) sdd1_reset(c->sdd1);
      if (cfg[i].type == CART_SDD1) (void)cart_rom_pages_rebuild(c);
      const int once = i == 0 && r == 0;   /* the one full sweep of a plain cart (after load) */
      compare_cart(c, name, g_full || once);
      /* the same table reproduces the reference after a reset */
      cart_reset(c);
      compare_cart(c, name, g_full);
      cart_saveload(c, &(SaveLoadInfo){.func = stream_nothing});
      compare_cart(c, name, g_full);
    }
  }
  /* Class spot checks: the fast path is really taken where a plain cart maps ROM, and not where it cannot. */
  Cart *c = new_cart(CART_LOROM, 0x80000, 0);
  expect_class(c, 0x00, 4, CART_PAGE_ROM, "LoROM $00:8000 is ROM");
  expect_class(c, 0x80, 7, CART_PAGE_ROM, "LoROM $80:E000 is ROM");
  expect_class(c, 0x00, 0, CART_PAGE_NONE, "LoROM $00:0000 is no ROM");
  expect_class(c, 0x7e, 4, CART_PAGE_NONE, "WRAM bank is no ROM");
  expect_class(c, 0x40, 0, CART_PAGE_NONE, "LoROM <=2M lower half of $40 is open bus");
  c = new_cart(CART_HIROM, 0x100000, 0x2000);
  expect_class(c, 0xc0, 0, CART_PAGE_ROM, "HiROM $C0:0000 is ROM");
  expect_class(c, 0x40, 3, CART_PAGE_ROM, "HiROM $40:6000 is ROM");
  expect_class(c, 0x00, 3, CART_PAGE_NONE, "HiROM $00:6000 is not ROM");
  c = new_cart(CART_LOROM, 0x300000, 0x2000);
  expect_class(c, 0x70, 0, CART_PAGE_NONE, "LoROM SRAM bank is not ROM");
  /* A pointer from the table is the pointer the reference gives, into the cart's own image. */
  check(table_ptr(c, 0x00, 0x8000) == c->rom, "LoROM $00:8000 is file offset 0", 0, 0x8000);
}

static void snapshot(const Cart *c, uintptr_t *bias, uint8_t *cls) {
  memcpy(bias, c->romPageBias, sizeof c->romPageBias);
  memcpy(cls, c->romPageClass, sizeof c->romPageClass);
}

/* Pages whose entry differs between snapshot and now, counted inside and outside banks [lo, hi] (pages >= page_first). */
static void diff_pages(const Cart *c, const uintptr_t *bias, const uint8_t *cls, unsigned lo, unsigned hi, unsigned page_first,
                       unsigned *inside, unsigned *outside) {
  *inside = *outside = 0;
  for (unsigned i = 0; i < 2048; i++) {
    if (bias[i] == c->romPageBias[i] && cls[i] == c->romPageClass[i]) continue;
    const unsigned bank = i >> 3, page = i & 7;
    if (bank >= lo && bank <= hi && page >= page_first) (*inside)++; else (*outside)++;
  }
}

/* The table after the event equals a full rebuild of it. */
static void expect_equals_full_rebuild(Cart *c, const char *what) {
  static uintptr_t bias[2048];
  static uint8_t cls[2048];
  snapshot(c, bias, cls);
  (void)cart_rom_pages_rebuild(c);
  check(!memcmp(bias, c->romPageBias, sizeof bias) && !memcmp(cls, c->romPageClass, sizeof cls), what, 0, 0);
}

static void test_sdd1_registers(void) {
  static uintptr_t bias[2048];
  static uint8_t cls[2048];
  Cart *c = new_cart(CART_SDD1, 0x400000, 0);
  cart_reset(c);   /* $4804-$4807 = 0,1,2,3 */
  compare_cart(c, "S-DD1 reset", 1);
  expect_class(c, 0xc0, 0, CART_PAGE_ROM, "S-DD1 $C0:0000 is ROM");
  /* $4806 selects 1 MiB segment 2 = banks $E0-$EF: only those pages may change. */
  unsigned in, out;
  snapshot(c, bias, cls);
  cart_write(c, 0x00, 0x4806, 0x03);
  diff_pages(c, bias, cls, 0xe0, 0xef, 0, &in, &out);
  check(in == 8u * 16u && out == 0, "$4806 write rebuilds exactly banks $E0-$EF", in, out);
  check(table_ptr(c, 0xe0, 0x0000) == &c->rom[0x300000], "$E0:0000 maps 1 MiB page 3", 0xe0, 0);
  compare_cart(c, "S-DD1 after $4806", g_full);
  expect_equals_full_rebuild(c, "S-DD1 table equals a full rebuild after $4806");
  /* $4805 bit 7 aliases banks $20-$3F to the first 1 MiB, and moves segment 1 ($D0-$DF). */
  snapshot(c, bias, cls);
  cart_write(c, 0x00, 0x4805, 0x85);
  {
    unsigned changed_total = 0, changed_expected = 0;
    for (unsigned i = 0; i < 2048; i++)
      if (bias[i] != c->romPageBias[i] || cls[i] != c->romPageClass[i]) {
        changed_total++;
        const unsigned bank = i >> 3, page = i & 7;
        if ((bank >= 0xd0 && bank <= 0xdf) || (bank >= 0x20 && bank <= 0x3f && page >= 4)) changed_expected++;
      }
    check(changed_total == changed_expected && changed_total > 0, "$4805 write changes only the pages it maps", changed_total, changed_expected);
  }
  check(table_ptr(c, 0x20, 0x8000) == &c->rom[0x0000], "$20:8000 aliases the first 1 MiB when $4805 bit 7 is set", 0x20, 0x8000);
  compare_cart(c, "S-DD1 after $4805", g_full);
  expect_equals_full_rebuild(c, "S-DD1 table equals a full rebuild after $4805");
  /* A write that selects what is already selected rebuilds nothing. */
  snapshot(c, bias, cls);
  cart_write(c, 0x00, 0x4805, 0x85);
  diff_pages(c, bias, cls, 0, 255, 0, &in, &out);
  check(in + out == 0, "an unchanged bank register changes no page", in, out);
  /* $4807 bit 7 does the same for $A0-$BF. */
  cart_write(c, 0x00, 0x4807, 0x82);
  compare_cart(c, "S-DD1 after $4807", g_full);
  expect_equals_full_rebuild(c, "S-DD1 table equals a full rebuild after $4807");
  /* A register outside $4804-$4807 changes nothing in the table. */
  snapshot(c, bias, cls);
  cart_write(c, 0x00, 0x4800, 0xff);
  diff_pages(c, bias, cls, 0, 255, 0, &in, &out);
  check(in + out == 0, "$4800 write changes no page", in, out);

  /* State load: registers changed under the table (as a load does), then the load rebuilds. */
  g_sdd1.r4804 = 0x03;
  g_sdd1.r4807 = 0x00;
  SaveLoadInfo sli;
  memset(&sli, 0, sizeof sli);
  sli.func = stream_nothing;   /* the models stream nothing; cart_saveload only refreshes the table after them */
  cart_saveload(c, &sli);
  compare_cart(c, "S-DD1 after state load", g_full);
  expect_equals_full_rebuild(c, "S-DD1 table equals a full rebuild after a state load");
  check(table_ptr(c, 0xc0, 0x0000) == &c->rom[0x300000], "state load moved $C0 to page 3", 0xc0, 0);
  /* Reset restores the power-on mapping. */
  cart_reset(c);
  compare_cart(c, "S-DD1 after reset", g_full);
  expect_equals_full_rebuild(c, "S-DD1 table equals a full rebuild after reset");
}

static void test_sa1_registers(void) {
  static uintptr_t bias[2048];
  static uint8_t cls[2048];
  Cart *c = new_cart(CART_SA1, 0x400000, 0x40000);
  cart_reset(c);
  compare_cart(c, "SA-1 reset", 1);
  expect_class(c, 0x00, 4, CART_PAGE_ROM, "SA-1 $00:8000 is ROM");
  expect_class(c, 0xc0, 0, CART_PAGE_ROM, "SA-1 $C0:0000 is ROM");
  expect_class(c, 0x00, 7, CART_PAGE_SLOW, "SA-1 $00:E000 keeps the reference (vector switches)");
  expect_class(c, 0x00, 1, CART_PAGE_SLOW, "SA-1 $00:2000 keeps the reference (registers, I-RAM)");
  expect_class(c, 0x40, 0, CART_PAGE_SLOW, "SA-1 $40:0000 keeps the reference (BW-RAM)");
  /* $2222 selects segment 2: high window $E0-$EF, and the low window banks $80-$9F once its bank mode bit is set. */
  unsigned in, out;
  snapshot(c, bias, cls);
  cart_write(c, 0x00, 0x2222, 0x01);   /* page 1 of the 4 MiB image, mode bit clear: low window unchanged */
  diff_pages(c, bias, cls, 0xe0, 0xef, 0, &in, &out);
  check(in == 8u * 16u && out == 0, "$2222 write rebuilds exactly banks $E0-$EF", in, out);
  check(table_ptr(c, 0xe0, 0x0000) == &c->rom[0x100000], "$E0:0000 maps 1 MiB page 1", 0xe0, 0);
  compare_cart(c, "SA-1 after $2222", g_full);
  expect_equals_full_rebuild(c, "SA-1 table equals a full rebuild after $2222");
  snapshot(c, bias, cls);
  cart_write(c, 0x80, 0x2222, 0x83);   /* mode bit set: banks $80-$9F follow the selection too */
  {
    unsigned changed_total = 0, changed_expected = 0;
    for (unsigned i = 0; i < 2048; i++)
      if (bias[i] != c->romPageBias[i] || cls[i] != c->romPageClass[i]) {
        changed_total++;
        const unsigned bank = i >> 3, page = i & 7;
        if ((bank >= 0xe0 && bank <= 0xef) || (bank >= 0x80 && bank <= 0x9f && page >= 4)) changed_expected++;
      }
    check(changed_total == changed_expected && changed_total > 0, "$2222 mode write changes only the pages it maps", changed_total, changed_expected);
  }
  compare_cart(c, "SA-1 after $2222 mode", g_full);
  expect_equals_full_rebuild(c, "SA-1 table equals a full rebuild after $2222 mode");
  /* An SA-1 register write that is not a bank register leaves the table alone. */
  snapshot(c, bias, cls);
  cart_write(c, 0x00, 0x2224, 0x03);
  diff_pages(c, bias, cls, 0, 255, 0, &in, &out);
  check(in + out == 0, "$2224 write changes no page", in, out);
  /* Vector switches: the bank 0 vector bytes are not ROM; those pages never entered the table. */
  g_sa1.vector_switch = true;
  compare_cart(c, "SA-1 vector switch", g_full);
  g_sa1.vector_switch = false;
  /* State load with the registers changed under the table. */
  g_sa1.bank_select[0] = 5;
  g_sa1.bank_mode[3] = true;
  g_sa1.bank_select[3] = 6;
  SaveLoadInfo sli;
  memset(&sli, 0, sizeof sli);
  sli.func = stream_nothing;
  cart_saveload(c, &sli);
  compare_cart(c, "SA-1 after state load", g_full);
  expect_equals_full_rebuild(c, "SA-1 table equals a full rebuild after a state load");
  cart_reset(c);
  compare_cart(c, "SA-1 after reset", g_full);
  expect_equals_full_rebuild(c, "SA-1 table equals a full rebuild after reset");
}

static void test_load_replaces_table(void) {
  Cart *c = new_cart(CART_HIROM, 0x100000, 0);
  expect_class(c, 0xc0, 0, CART_PAGE_ROM, "first image mapped");
  uint8_t *first = table_ptr(c, 0xc0, 0);
  cart_load(c, CART_LOROM, g_image, 0x80000, 0);
  expect_class(c, 0xc0, 0, CART_PAGE_NONE, "reloading as LoROM drops the HiROM mapping");
  check(c->romPagePlain == 1, "plain flag follows the type", 0, 0);
  (void)first;
  compare_cart(c, "reloaded LoROM", 0);
}

int main(int argc, char **argv) {
  const char *e = getenv("SNESRECOMP_FULL_SWEEP");
  g_full = (e && *e && *e != '0');
  for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "--full")) g_full = 1;
  test_plain_types();
  test_sdd1_registers();
  test_sa1_registers();
  test_load_replaces_table();
  free(g_image);
  if (g_failures) { fprintf(stderr, "%d failure(s)\n", g_failures); return 1; }
  puts("cart_rom_page_table_test: PASS");
  return 0;
}
