/* Cx4 behavior variants as include files (spec 6.2i): runner/src/snes/cx4_behavior_bsnes.inc and cx4_behavior_mesence.inc, the shared core compiled once per variant
 * (cx4_core.inc) into cx4_*_bsnes and cx4_*_mesence, the active one chosen at cx4_create by the ops table from the behavior axis.
 * The test includes cx4.c itself so it can reach both variants in one process and the chip's state.
 *  1. selection: SNESRECOMP_EXEC_MODEL / SNESRECOMP_TIMING_REF resolve to the ops table at create time (bsnes default, fpga uses the bsnes variant, unknown is bsnes);
 *  2. LD P,src (MesenCE Cx4.Instructions.cpp:367-375, GetSourceValue): mesence reads the source like the other Load destinations, P = value & 0x7FFF, and sources $2E/$2F
 *     start a bus access (Cx4.Instructions.cpp GetSourceValue case 0x2E/0x2F); bsnes keeps the leaf's 4-bit GPR index (cx4.c LD P,Rn);
 *  3. DMA lock rule (Cx4.cpp:225-232): mesence wedges the bus when a handler is missing, the two handler types are equal, or the destination is ROM; bsnes only ROM->ROM and RAM->RAM;
 *  4. DMA cut after each byte (Cx4.cpp:240-242): one cx4_main_mesence call moves one byte and costs that byte's two Steps; bsnes runs the whole transfer in one call;
 *  5. savestate: bsnes' stream is the leaf's, mesence adds its DMA position only. */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../runner/src/snes/cx4.c"

static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", what, __LINE__); fails++; } } while (0)

static uint8_t rom[0x10000], ram[0x40000];
static Cx4 *make(const char *behavior) {
  if (behavior) setenv("SNESRECOMP_EXEC_MODEL", behavior, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  Cx4 *c = cx4_create(rom, sizeof rom, ram, sizeof ram);
  assert(c);
  return c;
}

enum Space { ROM, RAM, DRAM, NONE };
static const uint32_t base_addr[4] = { 0x008000u, 0x700000u, 0x006000u, 0x400000u };

/* the register read the opcode's source field names, as MesenCE GetSourceValue gives it (the constants and the GPRs; the registers the test sets) */
static uint32_t mc_source(const Cx4 *c, unsigned src) {
  switch (src & 0x7f) {
    case 0x01: return (uint32_t)((c->r.mul >> 24) & 0xffffffu);
    case 0x02: return (uint32_t)(c->r.mul & 0xffffffu);
    case 0x03: return c->r.mdr;
    case 0x08: return c->r.rom;
    case 0x0c: return c->r.ram;
    case 0x13: return c->r.mar;
    case 0x1c: return c->r.dpr;
    case 0x20: return c->r.pc;
    case 0x28: return c->r.p;
    case 0x2e: case 0x2f: return 0;
    case 0x50: return 0; case 0x51: return 0xffffff; case 0x52: return 0x00ff00; case 0x53: return 0xff0000; case 0x54: return 0x00ffff; case 0x55: return 0xffff00;
    case 0x56: return 0x800000; case 0x57: return 0x7fffff; case 0x58: return 0x008000; case 0x59: return 0x007fff; case 0x5a: return 0xff7fff; case 0x5b: return 0xffff7f;
    case 0x5c: return 0x010000; case 0x5d: return 0xfeffff; case 0x5e: return 0x000100; case 0x5f: return 0x00feff;
    default: return ((src & 0x70) == 0x60 || (src & 0x70) == 0x70) ? c->r.gpr[src & 0xf] : 0;
  }
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF");
  /* 1. selection */
  { Cx4 *c = make(NULL); EXPECT(c->ops == &s_cx4_ops_bsnes && !strcmp(c->ops->name, "bsnes"), "default: bsnes variant"); cx4_destroy(c); }
  { Cx4 *c = make("mesence"); EXPECT(c->ops == &s_cx4_ops_mesence && !strcmp(c->ops->name, "mesence"), "SNESRECOMP_EXEC_MODEL=mesence"); cx4_destroy(c); }
  { Cx4 *c = make("fpga"); EXPECT(c->ops == &s_cx4_ops_bsnes, "fpga behavior uses the bsnes variant (its fpga branches)"); cx4_destroy(c); }
  { Cx4 *c = make("bogus"); EXPECT(c->ops == &s_cx4_ops_bsnes, "unknown value is bsnes"); cx4_destroy(c); }
  setenv("SNESRECOMP_TIMING_REF", "mesence", 1);
  { Cx4 *c = make(NULL); EXPECT(c->ops == &s_cx4_ops_mesence, "the combined switch selects mesence"); cx4_destroy(c); }
  { Cx4 *c = make("bsnes"); EXPECT(c->ops == &s_cx4_ops_bsnes, "the axis switch overrides the combined one"); cx4_destroy(c); }
  unsetenv("SNESRECOMP_TIMING_REF");

  /* 2. LD P,src: the four opcodes of the task and every source of the field */
  static const uint16_t ldp_ops[4] = { 0x632e, 0x632f, 0x63ae, 0x63af };
  for (unsigned v = 0; v < 2; v++) {
    Cx4 *c = make(v ? "mesence" : "bsnes");
    for (unsigned k = 0; k < 4 + 128; k++) {
      const uint16_t op = k < 4 ? ldp_ops[k] : (uint16_t)(0x6300u | (k - 4));
      for (unsigned i = 0; i < 16; i++) c->r.gpr[i] = 0x123456u + i * 0x111111u;
      c->r.mar = 0xabcdefu; c->r.mdr = 0x654321u; c->r.mul = 0x112233445566ull; c->r.p = 0x1111; c->r.pc = 0x42; c->r.dpr = 0x9876; c->r.a = 0xaaaaaa;
      c->io.wait.rom = 5; c->io.wait.ram = 2; c->io.bus.enable = c->io.bus.reading = 0; c->io.bus.pending = 0;
      const unsigned src = op & 0x7f;
      const uint32_t want_mesence = mc_source(c, src) & 0x7fffu;
      const uint16_t want_bsnes = (uint16_t)(c->r.gpr[op & 0xf] & 0x7fffu);
      if (v) cx4_execute_opcode_mesence(c, op); else cx4_execute_opcode_bsnes(c, op);
      if (v) {
        EXPECT(c->r.p == want_mesence, "mesence LD P,src = GetSourceValue(src) & 0x7FFF");
        if (src == 0x2e || src == 0x2f) EXPECT(c->io.bus.enable && c->io.bus.reading && c->io.bus.pending == 1 + (src == 0x2e ? 5 : 2) && c->io.bus.address == 0xabcdefu, "mesence LD P,$2E/$2F starts a bus read of MAR");
        else EXPECT(!c->io.bus.enable, "mesence LD P of another source starts no bus access");
      } else {
        EXPECT(c->r.p == want_bsnes && !c->io.bus.enable, "bsnes LD P takes the 4-bit GPR index and starts no bus access");
      }
    }
    cx4_destroy(c);
  }

  /* 3 + 4. DMA: lock rule and one byte per call */
  static const struct { enum Space src, dst; } pairs[] = { {ROM, DRAM}, {ROM, RAM}, {RAM, DRAM}, {RAM, ROM}, {DRAM, RAM}, {DRAM, ROM}, {ROM, ROM}, {RAM, RAM}, {DRAM, DRAM}, {NONE, RAM}, {ROM, NONE} };
  for (unsigned v = 0; v < 2; v++)
    for (unsigned p = 0; p < sizeof pairs / sizeof *pairs; p++) {
      Cx4 *c = make(v ? "mesence" : "bsnes");
      c->io.wait.rom = 3; c->io.wait.ram = 1;
      memset(rom, 0x5a, sizeof rom);
      for (unsigned i = 0; i < 16; i++) rom[i] = (uint8_t)(0x10 + i);
      c->io.halt = 1;
      c->io.dma.enable = 1; c->io.dma.source = base_addr[pairs[p].src]; c->io.dma.target = base_addr[pairs[p].dst] + (pairs[p].dst == ROM ? 0x1000u : 0x100u); c->io.dma.length = 4;
      const enum Space s = pairs[p].src, d = pairs[p].dst;
      const int leaf_locks = (s == ROM && d == ROM) || (s == RAM && d == RAM);
      const int mesence_locks = s == NONE || d == NONE || s == d || d == ROM || (s == DRAM && d == DRAM);
      const int want_lock = v ? mesence_locks : leaf_locks;
      if (v == 0 && (s == NONE || d == NONE)) { cx4_destroy(c); continue; }   /* the leaf has no unmapped class: not part of its rule */
      const uint64_t c0 = c->consumed;
      v ? cx4_main_mesence(c) : cx4_main_bsnes(c);
      EXPECT(!!c->io.lock == want_lock, v ? "mesence lock rule" : "bsnes lock rule");
      if (!want_lock) {
        const uint32_t ws = (s == ROM ? 1u + 3u : s == RAM ? 1u + 1u : 1u) + (d == ROM ? 1u + 3u : d == RAM ? 1u + 1u : 1u);
        if (v) {
          EXPECT(c->consumed - c0 == ws && c->io.dma.enable && c->dma_pos == 1, "mesence: one byte (source Step, destination Step) per call, cuttable after it");
          for (int k = 0; k < 3; k++) cx4_main_mesence(c);
          EXPECT(!c->io.dma.enable && c->dma_pos == 0 && c->consumed - c0 == 4u * ws, "mesence: four calls finish four bytes");
        } else {
          EXPECT(!c->io.dma.enable && c->consumed - c0 == 4u * ws, "bsnes: the whole transfer in one call");
        }
        if (d == RAM && s == ROM) EXPECT(ram[0x100] == 0x10 && ram[0x103] == 0x13, "the four bytes arrived");
      } else if (v) {
        EXPECT(!c->io.dma.enable && c->dma_pos == 0, "mesence: a locked transfer is disabled and its position cleared (Cx4.cpp:228-231)");
      }
      cx4_destroy(c);
    }

  /* 5. savestate */
  for (unsigned v = 0; v < 2; v++) {
    Cx4 *c = make(v ? "mesence" : "bsnes");
    size_t n = 0;
    struct { SaveLoadInfo sli; size_t *n; } w;
    memset(&w, 0, sizeof w); w.n = &n;
    void count(SaveLoadInfo *i, void *d, size_t sz) { (void)d; (void)i; n += sz; }
    w.sli.func = count;
    cx4_saveload(c, &w.sli);
    const size_t leaf = sizeof c->programRAM + sizeof c->dataRAM + sizeof c->r + sizeof c->io + sizeof c->stack + sizeof c->irq_line + sizeof c->budget + sizeof c->frac;
    EXPECT(n == (v ? leaf + sizeof c->dma_pos : leaf), v ? "mesence stream = leaf stream + the DMA position" : "bsnes stream is the leaf's, unchanged");
    cx4_destroy(c);
  }
  { /* a mesence transfer interrupted after two bytes, saved and loaded into a new core, finishes the same */
    Cx4 *a = make("mesence"), *b = make("mesence");
    for (unsigned i = 0; i < 16; i++) rom[i] = (uint8_t)(0x10 + i);
    a->io.halt = 1; a->io.dma.enable = 1; a->io.dma.source = 0x008000u; a->io.dma.target = 0x700100u; a->io.dma.length = 6;
    cx4_main_mesence(a); cx4_main_mesence(a);
    static uint8_t buf[8192]; size_t wr = 0, rd = 0;
    void save(SaveLoadInfo *i, void *d, size_t sz) { (void)i; memcpy(buf + wr, d, sz); wr += sz; }
    void load(SaveLoadInfo *i, void *d, size_t sz) { (void)i; memcpy(d, buf + rd, sz); rd += sz; }
    SaveLoadInfo s1 = { .func = save }, s2 = { .func = load, .loading = true };
    cx4_saveload(a, &s1); cx4_saveload(b, &s2);
    EXPECT(b->dma_pos == 2 && wr == rd, "the DMA position round-trips");
    for (int k = 0; k < 4; k++) { cx4_main_mesence(a); cx4_main_mesence(b); }
    EXPECT(!b->io.dma.enable && !a->io.dma.enable && !memcmp(&a->io, &b->io, sizeof a->io) && !memcmp(ram, ram, 1), "both finish with the same state");
    cx4_destroy(a); cx4_destroy(b);
  }
  if (fails) { fprintf(stderr, "cx4_behavior_test: %d of %d checks failed\n", fails, checks); return 1; }
  printf("cx4_behavior_test: PASS (%d checks)\n", checks);
  return 0;
}
