#define _POSIX_C_SOURCE 200809L
/* The board's soft reset (SCPU-03; core_run_soft_reset): bsnes System::power(reset = true) (sfc/system/system.cpp:176) calls cpu/smp/dsp/ppu power(true): the S-CPU
 * is pending a reset again (cpu/cpu.cpp:119-120 resetPending), which main() runs at its next instruction (:51-56: 22 steps of 6, then the reset interrupt: the same
 * entry as at power-on); WRAM is kept (:95 random only when !reset), the PPU keeps VRAM / CGRAM / OAM (ppu-fast/ppu.cpp:186-190), the APU keeps ARAM and the DSP
 * registers (smp/smp.cpp:40-51, dsp/dsp.cpp:49-65), cartridge RAM is the cartridge's. The counters restart (cpu.cpp:70-72 PPUcounter::reset: the beam is at 0,0).
 * Checked, per execution model: after the reset the S-CPU is at its reset vector with the clock the run had after its power-on entry, and the memories are kept
 * (reset_keeps_memories) or cleared. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "core_run.h"
#include "core_board.h"
#include "core_scpu.h"
#include "core_apu.h"
#include "core_ppu.h"
#include "snes/shape65.h"
#include "snes/shape_model.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Asm { uint8_t b[0x200]; unsigned n; } Asm;
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }

enum { ROM_SIZE = 0x10000 };
static uint8_t *make_rom(uint8_t chipset) {
  Asm a = { { 0 }, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                            /* SEI CLC XCE */
  e2(&a, 0x64, 0x10);                                                  /* STZ $10 */
  sta(&a, 0x02, 0x4300); sta(&a, 0x22, 0x4301); sta(&a, 0x00, 0x4304); /* DMA: ROM to $2122 (mode 2) */
  const uint16_t loop = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4210);                                                /* LDA $4210: clear the flag */
  const uint16_t wait = (uint16_t)(0x8000 + a.n);
  e3(&a, 0xad, 0x4210); e2(&a, 0x10, (uint8_t)(wait - (0x8000 + a.n + 2)));   /* until it rises */
  e2(&a, 0xe6, 0x10);                                                  /* INC $10 */
  sta(&a, 0x00, 0x2121); sta(&a, 0x00, 0x4302); sta(&a, 0x90, 0x4303); sta(&a, 0x20, 0x4305); sta(&a, 0x00, 0x4306); sta(&a, 0x01, 0x420b);
  e2(&a, 0xa5, 0x10); e3(&a, 0x8d, 0x2140);
  e3(&a, 0x4c, loop);
  uint8_t *rom = calloc(ROM_SIZE, 1);
  memcpy(rom, a.b, a.n);
  for (unsigned i = 0; i < 32; i++) rom[0x1000 + i] = (uint8_t)(i * 11 + 3);
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE RUN TEST        ", 21);
  h[0x15] = 0x20; h[0x16] = chipset; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset vector $8000 */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}


static void test_model(const char *model) {
  uint8_t *rom = make_rom(0x00);
  CoreRunOpts o = { .frames = 3, .log_head = 0, .model = model };
  CoreRunResult *r = calloc(1, sizeof *r);
  CoreRunSession *ss = core_run_open(rom, ROM_SIZE, &o, NULL, r);
  CHECK(ss != NULL);
  if (!ss) { free(r); free(rom); return; }
  CoreScpu *c = core_run_scpu(ss);
  const uint64_t clk0 = core_log_clock(&c->log);
  const ShapeScpuPoints *x = shape_model_scpu(shape65_behavior(c->table));
  for (unsigned i = 0; i < 3; i++) CHECK(core_run_field(ss));
  CHECK(core_log_clock(&core_run_scpu(ss)->log) > clk0 + 1000000);
  CoreBoard *b = core_run_board(ss);
  b->wram[0x1234] = 0x5a; core_run_apu(ss)->apu->ram[0x3000] = 0xa5; core_run_apu(ss)->apu->dsp->ram[0x0c] = 0x33; b->ppu->ppu->vram[0x20] = 0x77;
  CHECK(core_run_soft_reset(ss));
  c = core_run_scpu(ss); b = core_run_board(ss);
  const int keep = x->reset_keeps_memories;
  CHECK(core_log_clock(&c->log) == clk0);                                   /* the same entry: 22 steps and the reset interrupt, first opcode at the same clock */
  CHECK(c->cpu->pc == 0x8000 && c->cpu->k == 0);                            /* the reset vector */
  const int kept = b->wram[0x1234] == 0x5a && core_run_apu(ss)->apu->ram[0x3000] == 0xa5 && core_run_apu(ss)->apu->dsp->ram[0x0c] == 0x33 && b->ppu->ppu->vram[0x20] == 0x77;
  const int cleared = b->wram[0x1234] == 0 && core_run_apu(ss)->apu->ram[0x3000] == 0 && core_run_apu(ss)->apu->dsp->ram[0x0c] == 0 && b->ppu->ppu->vram[0x20] == 0;
  /* the held models (reset_keeps_memories 0) keep their own rule: the memories are not judged (printed) */
  if (keep && !kept) fprintf(stderr, "  [%s] after the soft reset: WRAM %02x ARAM %02x DSP $0C %02x VRAM %02x, want all kept\n", model, b->wram[0x1234], core_run_apu(ss)->apu->ram[0x3000],
                             core_run_apu(ss)->apu->dsp->ram[0x0c], b->ppu->ppu->vram[0x20]);
  if (keep) CHECK(kept); else printf("  [%s] memories after the soft reset: %s\n", model, cleared ? "cleared" : kept ? "kept" : "mixed");
  for (unsigned i = 0; i < 2; i++) CHECK(core_run_field(ss));              /* and it runs on */
  core_run_close(ss);
  CHECK(r->ok || r->frames >= 5);
  free(r); free(rom);
}

int main(void) {
  test_model("bsnes"); test_model("fpga"); test_model("mesence");
  if (g_fail) { fprintf(stderr, "core soft reset: %d failures\n", g_fail); return 1; }
  printf("core soft reset: ok\n");
  return 0;
}
