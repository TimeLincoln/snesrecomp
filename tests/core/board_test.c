#define _POSIX_C_SOURCE 200809L
/* The plain-board bus on the new core (core_board.h): a synthetic program (assembled here, no game code) runs on the S-CPU wrapper over
 * real WRAM (direct, the low mirror and the $2180-$2183 port), the cartridge leaf in each plain map (LoROM, HiROM, ExHiROM, ExLoROM:
 * ROM, SRAM), open bus, and MEMSEL. Every published bus cycle's length must be the timing model's bus row for its address at the MEMSEL
 * state of that moment (the board only sets MEMSEL; no length is computed here or in the board). Under bsnes, fpga and mesence. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_board.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}     /* host locks (desktop host): no host here */
void RtlApuUnlock(void) {}

static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Map { const char *name; int type; uint32_t rom_size, ram_size; uint32_t sram24, probe24; int unmapped_probe; } Map;
static const Map k_maps[] = {
  { "lorom",   CART_LOROM,   0x10000,  0x2000, 0x700005, 0x018123, 1 },
  { "hirom",   CART_HIROM,   0x20000,  0x2000, 0x206005, 0xc11234, 0 },
  { "exhirom", CART_EXHIROM, 0x800000, 0x2000, 0x206005, 0x401234, 0 },
  { "exlorom", CART_EXLOROM, 0x800000, 0x2000, 0x700005, 0x018123, 0 },
};

static uint32_t rom_offset(const Map *m, uint32_t a24) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24;
  switch (m->type) {
    case CART_LOROM: return ((((uint32_t)bank & 0x7f) << 15) | (adr & 0x7fffu)) % m->rom_size;
    case CART_HIROM: return ((((uint32_t)bank & 0x3f) << 16) | adr) % m->rom_size;
    case CART_EXHIROM: return cart_exhirom_rom_offset(bank, adr) % m->rom_size;
    default: return cart_exlorom_rom_offset(bank, adr) % m->rom_size;
  }
}

/* a tiny assembler */
typedef struct Asm { uint8_t b[256]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void e4(Asm *a, uint8_t op, uint32_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); e1(a, (uint8_t)(x >> 16)); }

/* returns the address of the final loop (bank $80) */
static uint32_t assemble(const Map *m, Asm *a) {
  a->n = 0;
  e1(a, 0x18); e1(a, 0xfb);                                  /* CLC XCE: native, A and X 8-bit */
  e2(a, 0xa9, 0x5a); e4(a, 0x8f, 0x7e1234);                  /* LDA #$5A STA $7E1234 */
  e4(a, 0xaf, 0x001234); e4(a, 0x8f, 0x7e0010);              /* LDA $001234 (low mirror) STA $7E0010 */
  e2(a, 0xa9, 0x00); e3(a, 0x8d, 0x2181);                    /* port address $1:0100 */
  e2(a, 0xa9, 0x01); e3(a, 0x8d, 0x2182); e3(a, 0x8d, 0x2183);
  e2(a, 0xa9, 0xa1); e3(a, 0x8d, 0x2180);                    /* two writes through the port */
  e2(a, 0xa9, 0xa2); e3(a, 0x8d, 0x2180);
  e2(a, 0xa9, 0x00); e3(a, 0x8d, 0x2181);                    /* back to $1:0100, read both through the port */
  e3(a, 0xad, 0x2180); e4(a, 0x8f, 0x7e0011);
  e3(a, 0xad, 0x2180); e4(a, 0x8f, 0x7e0012);
  e3(a, 0xad, 0x2000); e4(a, 0x8f, 0x7e0013);                /* unmapped: open bus = the last byte fetched ($20) */
  e3(a, 0xad, 0x4500); e4(a, 0x8f, 0x7e0014);                /* unmapped: $45 */
  e2(a, 0xa9, 0xc3); e4(a, 0x8f, m->sram24);                 /* SRAM write, read back */
  e4(a, 0xaf, m->sram24); e4(a, 0x8f, 0x7e0015);
  e4(a, 0xaf, m->probe24); e4(a, 0x8f, 0x7e0016);            /* a ROM byte through the map */
  if (m->unmapped_probe) { e4(a, 0xaf, 0x400000); e4(a, 0x8f, 0x7e0017); }   /* LoROM <= 2 MiB: $40:0000 is open bus ($40) */
  e2(a, 0xa9, 0x01); e3(a, 0x8d, 0x420d);                    /* MEMSEL: fast banks */
  const uint32_t next = 0x808000u + a->n + 4;
  e4(a, 0x5c, next);                                         /* JML into bank $80 */
  e4(a, 0xaf, 0x7e1234); e4(a, 0x8f, 0x7e0018);              /* runs at the fast speed where the rows say so */
  const uint32_t loop = 0x808000u + a->n;
  e3(a, 0x4c, (uint16_t)loop);                               /* JMP loop */
  return loop;
}

static void run_map(const char *model, const Map *mp) {
  const ShapeModel *m = shape_model_find(model);
  CHECK(m != NULL); if (!m) return;
  uint8_t *rom = calloc(mp->rom_size, 1);
  Asm a; const uint32_t loop = assemble(mp, &a);
  for (unsigned i = 0; i < a.n; i++) { rom[rom_offset(mp, 0x008000u + i)] = a.b[i]; rom[rom_offset(mp, 0x808000u + i)] = a.b[i]; }
  rom[rom_offset(mp, mp->probe24)] = 0x99;
  {   /* the header declares the RAM (8 KiB): the bsnes model sizes the cartridge RAM from the header (row cart_ram_header), the others keep the size given */
    const uint32_t h = mp->type == CART_LOROM ? 0x7fb0u : mp->type == CART_HIROM ? 0xffb0u : mp->type == CART_EXLOROM ? 0x407fb0u : 0x40ffb0u;
    rom[h + 0x28] = 3;
  }
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CoreSched s;
  CHECK(core_board_init(b, mp->type, rom, mp->rom_size, mp->ram_size));
  CHECK(core_scpu_init(c, &b->bus, m));
  core_board_attach_scpu(b, c);
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  unsigned steps = 0;
  while ((((uint32_t)c->cpu->k << 16) | c->cpu->pc) != loop && steps < 400) { core_scpu_step(&s, &s.member[0], c); steps++; }
  CHECK(steps < 400);
  const uint8_t *w = b->wram;
  CHECK(w[0x1234] == 0x5a && w[0x10] == 0x5a);
  CHECK(w[0x10100] == 0xa1 && w[0x10101] == 0xa2 && w[0x11] == 0xa1 && w[0x12] == 0xa2);
  CHECK(b->wram_adr == 0x10102);
  CHECK(w[0x13] == 0x20 && w[0x14] == 0x45);
  CHECK(w[0x15] == 0xc3 && w[0x16] == 0x99);
  if (mp->unmapped_probe) CHECK(w[0x17] == 0x40);
  CHECK(w[0x18] == 0x5a);
  /* timing: every published bus cycle is the model's row for its address at the MEMSEL state of its moment */
  int memsel = 0; unsigned bad = 0, fast_seen = 0; uint64_t t = 0;
  for (size_t i = 0; i < c->log.count; i++) {
    const QmEntry *e = &c->log.e[i];
    const unsigned want = e->reserved == CORE_ACC_IDLE ? m->internal_clocks : shape_bus_clocks(m, e->arg, memsel);
    if (e->length != want || e->start != t) { if (bad++ < 3) fprintf(stderr, "  [%s/%s] entry %zu adr %06x len %llu want %u\n", model, mp->name, i, e->arg, (unsigned long long)e->length, want); }
    if (e->reserved != CORE_ACC_IDLE && memsel && shape_bus_clocks(m, e->arg, 1) != shape_bus_clocks(m, e->arg, 0)) fast_seen++;
    if (e->reserved == CORE_ACC_WRITE && (e->arg & 0x40ffff) == 0x420d) memsel = 1;
    t = e->start + e->length;
  }
  CHECK(bad == 0);
  CHECK(fast_seen > 0);   /* the fast rows were used after the $420D write */
  /* a peek never touches the port (decode reads operands without side effects) */
  uint8_t v; const uint32_t before = b->wram_adr;
  CHECK(!b->bus.peek(b->bus.ctx, 0x002180, &v) && b->wram_adr == before);
  CHECK(b->bus.peek(b->bus.ctx, 0x7e1234, &v) && v == 0x5a);
  core_scpu_free(c); core_board_free(b); free(c); free(b); free(rom);
}

/* MEMSEL written inside an instruction (bsnes sfc/cpu/memory.cpp:48-80: a cycle's speed is decided before its bus write; io.cpp:237-239 sets
 * fastROM at the write): the accesses after the write take the new speed, the write and the ones before the old. JSR ($8030,X) in bank $80
 * with S = $420E pushes PCH to $420E and PCL ($23, odd) to $420D, then fetches AAH and reads the new PC from bank $80: those three are fast. */
static void test_memsel_mid_instruction(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  const Map *mp = &k_maps[0];
  uint8_t *rom = calloc(mp->rom_size, 1);
  static const uint8_t k_start[] = { 0x18, 0xfb, 0xc2, 0x30, 0xa9, 0x0e, 0x42, 0x1b, 0xa2, 0x00, 0x00, 0x5c, 0x21, 0x80, 0x80 };   /* CLC XCE REP #$30 LDA #$420E TCS LDX #0 JML $808021 */
  memcpy(rom, k_start, sizeof k_start);
  rom[0x21] = 0xfc; rom[0x22] = 0x30; rom[0x23] = 0x80;   /* $80:8021 JSR ($8030,X): pushes $8023 */
  rom[0x30] = 0x40; rom[0x31] = 0x80;                     /* -> $8040 */
  rom[0x40] = 0x80; rom[0x41] = 0xfe;                     /* BRA * */
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CoreSched s;
  CHECK(core_board_init(b, mp->type, rom, mp->rom_size, mp->ram_size));
  CHECK(core_scpu_init(c, &b->bus, m));
  core_board_attach_scpu(b, c);
  core_sched_init(&s); core_sched_add(&s, &c->part, &c->log);
  core_scpu_set_pc(c, 0x008000); c->cpu->sp = 0x1ff;
  unsigned steps = 0;
  while ((((uint32_t)c->cpu->k << 16) | c->cpu->pc) != 0x808040u && steps < 40) { core_scpu_step(&s, &s.member[0], c); steps++; }
  CHECK(steps < 40 && b->memsel == 1);
  int memsel = 0; unsigned bad = 0, fast_after = 0; uint64_t t = 0;
  for (size_t i = 0; i < c->log.count; i++) {
    const QmEntry *e = &c->log.e[i];
    const unsigned want = e->reserved == CORE_ACC_IDLE ? m->internal_clocks : shape_bus_clocks(m, e->arg, memsel);
    if (e->length != want || e->start != t) { if (bad++ < 3) fprintf(stderr, "  [%s] memsel mid-instruction: entry %zu adr %06x len %llu want %u\n", model, i, e->arg, (unsigned long long)e->length, want); }
    if (memsel && e->reserved != CORE_ACC_IDLE && shape_bus_clocks(m, e->arg, 1) != shape_bus_clocks(m, e->arg, 0)) fast_after++;
    if (e->reserved == CORE_ACC_WRITE && (e->arg & 0x40ffff) == 0x420d) memsel = 1;
    t = e->start + e->length;
  }
  CHECK(bad == 0);
  CHECK(fast_after == 3);   /* AAH and the two new-PC reads */
  core_scpu_free(c); core_board_free(b); free(c); free(b); free(rom);
}

int main(void) {
  shape_models_register_builtins();
  static const char *models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) { for (unsigned j = 0; j < sizeof k_maps / sizeof k_maps[0]; j++) run_map(models[i], &k_maps[j]); test_memsel_mid_instruction(models[i]); }
  if (g_fail) { fprintf(stderr, "core board: %d failures\n", g_fail); return 1; }
  printf("core board: ok\n"); return 0;
}
