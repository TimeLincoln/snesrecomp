/* Super FX behavior variants as include files (spec 6.2i): runner/src/snes/superfx_behavior_bsnes.inc (the base) and superfx_behavior_mesence.inc (the overrides), the core
 * (superfx_core.inc) compiled once per timing reference and variant, the active variant chosen at superfx_create by the ops table from the behavior axis.
 * The test includes superfx.c itself so it can reach both variants in one process and the chip's state.
 *
 * The mesence checks compare the core with an independent transcription of MesenCE's GSU (Core/SNES/Coprocessors/GSU/Gsu.cpp, GsuRamHandler.h, GsuRomHandler.h, GsuTypes.h of
 * nesdev-org/MesenCE 7756516; behavior only, written here from the rules, not copied), the `Mc` model below:
 *  1. selection: SNESRECOMP_EXEC_MODEL / SNESRECOMP_TIMING_REF resolve to the ops table at create time;
 *  2. the S-CPU's writes: dropped while running except SFR and SCMR (Gsu.cpp:539-542), the shared register latch (546-561), SFR bits 1-5 only and no $3031 case (567-580),
 *     SCMR releasing the halt flags (598-619), the cache RAM (621-628) - random sequences, every register compared after each write;
 *  3. the S-CPU's reads of every address ($3000-$32ff) and the S-CPU's view of Game Pak RAM / ROM while the GSU owns it (GsuRamHandler.h, GsuRomHandler.h);
 *  4. the GSU's own bus: ROM $00-$5F, RAM $70-$71 only, the rest reads 0 (Gsu.cpp:96-100, 283-309), and the halt flags of the RON / RAN rule (425-441);
 *  5. the run: an instruction runs whole and starts on any credit left, the GSU stops between instructions while a halt flag is set and goes on when SCMR grants the bit
 *     (Gsu.cpp:126-138), an idle GSU spends its credit exactly;
 *  6. the savestate: the bsnes stream is unchanged, mesence adds its latch and flags. */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../runner/src/snes/superfx.c"

static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { if (fails < 40) fprintf(stderr, "FAIL: %s (line %d)\n", what, __LINE__); fails++; } } while (0)

enum { kRom = 65536, kRam = 32768 };
static uint8_t rom[kRom], ram[kRam];
static SuperFx *make(const char *behavior) {
  if (behavior) setenv("SNESRECOMP_EXEC_MODEL", behavior, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  SuperFx *f = superfx_create(rom, sizeof rom, ram, sizeof ram);
  assert(f);
  return f;
}

/* ---- the model: the part of MesenCE's GSU the S-CPU and the GSU's bus see ---- */
typedef struct {
  uint16_t R[16]; uint8_t latch;
  bool zero, carry, sign, overflow, running, romPending, alt1, alt2, prefix, irq;
  uint8_t pbr, romBank, ramBank; uint16_t cacheBase;
  bool bramEnabled, irqDisabled, highSpeed, clockSelect; uint8_t screenBase;
  uint8_t gradient, height; bool ramAccess, romAccess;
  bool waitRam, waitRom; uint8_t romDelay;
  uint8_t cache[512]; bool cacheValid[32];
} Mc;

static void mc_invalidate(Mc *m) { memset(m->cacheValid, 0, sizeof m->cacheValid); }
static void mc_write(Mc *m, uint32_t addr, uint8_t value) {
  addr &= 0x33FF;
  if (m->running && addr != 0x3030 && addr != 0x303A) return;          /* Gsu.cpp:539-542 */
  if (addr <= 0x301f) {
    if (!(addr & 1)) m->latch = value;                                    /* 546-549 */
    else {
      const unsigned reg = (addr >> 1) & 0x0f;
      m->R[reg] = (uint16_t)((value << 8) | m->latch);                     /* 554 */
      if (reg == 14) { m->romPending = true; m->romDelay = m->clockSelect ? 5 : 6; }
      else if (addr == 0x301f) m->running = true;
    }
    return;
  }
  switch (addr) {
  case 0x3030: {                                                           /* 567-580 */
    const bool running = m->running;
    m->zero = value & 0x02; m->carry = value & 0x04; m->sign = value & 0x08; m->overflow = value & 0x10; m->running = value & 0x20;
    if (running && !m->running) { m->cacheBase = 0; mc_invalidate(m); }
    break;
  }
  case 0x3033: m->bramEnabled = value & 1; break;
  case 0x3034: m->pbr = value & 0x7f; mc_invalidate(m); break;
  case 0x3037: m->highSpeed = value & 0x20; m->irqDisabled = value & 0x80; break;
  case 0x3038: m->screenBase = value; break;
  case 0x3039: m->clockSelect = value & 1; break;
  case 0x303A:                                                              /* 598-619 */
    m->gradient = value & 3; m->height = (uint8_t)(((value & 4) >> 2) | ((value & 0x20) >> 4));
    m->ramAccess = value & 0x08; m->romAccess = value & 0x10;
    if (m->ramAccess) m->waitRam = false;
    if (m->romAccess) m->waitRom = false;
    break;
  }
  if (addr >= 0x3100 && addr <= 0x32ff) {                                  /* 621-628 */
    const uint16_t c = (uint16_t)((m->cacheBase + (addr - 0x3100)) & 0x1ff);
    m->cache[c] = value;
    if ((c & 0xf) == 0xf) m->cacheValid[c >> 4] = true;
  }
}
static uint8_t mc_read(Mc *m, uint32_t addr) {
  addr &= 0x33FF;
  if (addr <= 0x301f) return (addr & 1) ? (uint8_t)(m->R[(addr >> 1) & 15] >> 8) : (uint8_t)m->R[(addr >> 1) & 15];
  switch (addr) {
  case 0x3030: return (uint8_t)((m->zero << 1) | (m->carry << 2) | (m->sign << 3) | (m->overflow << 4) | (m->running << 5) | (m->romPending << 6));   /* GsuTypes.h:20-28 */
  case 0x3031: { const uint8_t v = (uint8_t)((m->alt1 << 0) | (m->alt2 << 1) | (m->prefix << 4) | (m->irq << 7)); m->irq = false; return v; }                 /* :30-38; 507-512 */
  case 0x3034: return m->pbr;
  case 0x3036: return m->romBank;
  case 0x303B: return 0x04;
  case 0x303C: return m->ramBank;
  case 0x303E: return (uint8_t)m->cacheBase;
  case 0x303F: return (uint8_t)(m->cacheBase >> 8);
  }
  if (addr >= 0x3100 && addr <= 0x32ff) return m->cache[(m->cacheBase + (addr - 0x3100)) & 0x1ff];
  return 0;
}
/* the GSU's bus: ROM banks $00-$5F (both halves of $00-$3F), RAM $70-$71, else nothing (Gsu.cpp:96-100) */
static bool mc_gsu_mapped(uint32_t addr, bool *is_ram) {
  const unsigned bank = (addr >> 16) & 0xff;
  *is_ram = bank == 0x70 || bank == 0x71;
  return bank <= 0x5f || *is_ram;
}

static uint32_t g_seed = 12345;
static uint32_t rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }

/* the core's state against the model's */
static bool same_state(const SuperFx *f, const Mc *m, const char **what) {
#define DIFFER(w) do { *what = w; return false; } while (0)
  for (unsigned i = 0; i < 16; i++) if (f->r[i].data != m->R[i]) DIFFER("register");
  if (f->mes.latch != m->latch) DIFFER("latch");
  const uint16_t s = f->sfr;
  if (!!(s & SFR_Z) != m->zero || !!(s & SFR_CY) != m->carry || !!(s & SFR_S) != m->sign || !!(s & SFR_OV) != m->overflow || !!(s & SFR_G) != m->running) DIFFER("SFR low flags");
  if (!!(s & SFR_R) != m->romPending) DIFFER("SFR.R (ROM buffer pending)");
  if (!!(s & SFR_ALT1) != m->alt1 || !!(s & SFR_ALT2) != m->alt2 || !!(s & SFR_B) != m->prefix || !!(s & SFR_IRQ) != m->irq) DIFFER("SFR high flags");
  if (s & ~(SFR_Z | SFR_CY | SFR_S | SFR_OV | SFR_G | SFR_R | SFR_ALT1 | SFR_ALT2 | SFR_B | SFR_IRQ)) DIFFER("SFR stray bit (the S-CPU cannot set bits 0, 7, 10, 11, 13, 14)");
  if (f->pbr != m->pbr || f->cbr != m->cacheBase) DIFFER("PBR / CBR");
  if ((f->bramr & 1) != m->bramEnabled || f->scbr != m->screenBase || f->clsr != m->clockSelect) DIFFER("BRAMR / SCBR / CLSR");
  if (!!(f->cfgr & 0x80) != m->irqDisabled || !!(f->cfgr & 0x20) != m->highSpeed) DIFFER("CFGR");
  const uint8_t scmr = (uint8_t)(m->gradient | ((m->height & 1) << 2) | (m->ramAccess << 3) | (m->romAccess << 4) | ((m->height >> 1) << 5));
  if (f->scmr != scmr) DIFFER("SCMR");
  if (!!f->mes.wait_ram != m->waitRam || !!f->mes.wait_rom != m->waitRom) DIFFER("halt flags");
  if (m->romPending && f->romcl != m->romDelay) DIFFER("ROM buffer delay");
  if (memcmp(f->cache, m->cache, sizeof m->cache)) DIFFER("cache RAM");
  for (unsigned i = 0; i < 32; i++) if (f->cache_valid[i] != m->cacheValid[i]) DIFFER("cache valid");
#undef DIFFER
  return true;
}

static void sync_in(SuperFx *f, Mc *m) {   /* start both from the same random state */
  memset(m, 0, sizeof *m);
  for (unsigned i = 0; i < 16; i++) { f->r[i].data = m->R[i] = (uint16_t)rnd(); f->r[i].modified = false; }
  f->mes.latch = m->latch = (uint8_t)rnd();
  f->mes.wait_ram = m->waitRam = rnd() & 1; f->mes.wait_rom = m->waitRom = rnd() & 1;
  m->pbr = f->pbr = (uint8_t)(rnd() & 0x7f); m->cacheBase = f->cbr = (uint16_t)rnd();
  m->romBank = f->rombr = (uint8_t)rnd(); m->ramBank = f->rambr = (uint8_t)rnd();
  m->alt1 = rnd() & 1; m->alt2 = rnd() & 1; m->prefix = rnd() & 1; m->irq = rnd() & 1;
  f->sfr = (uint16_t)((m->alt1 ? SFR_ALT1 : 0) | (m->alt2 ? SFR_ALT2 : 0) | (m->prefix ? SFR_B : 0) | (m->irq ? SFR_IRQ : 0));
  for (unsigned i = 0; i < 512; i++) f->cache[i] = m->cache[i] = (uint8_t)rnd();
  for (unsigned i = 0; i < 32; i++) f->cache_valid[i] = m->cacheValid[i] = rnd() & 1;
  m->running = rnd() & 1; if (m->running) f->sfr |= SFR_G;
  f->romcl = f->ramcl = 0; f->bramr = f->scbr = f->clsr = f->cfgr = f->scmr = 0;
  /* the model's bits that start non-zero: SCMR and the others written once through the S-CPU path, as a game would */
}

static uint16_t pick_addr(void) {
  const unsigned k = rnd() % 16;
  if (k < 5) return (uint16_t)(0x3000 + rnd() % 32);
  if (k < 8) return (uint16_t)(0x3100 + rnd() % 0x200);
  static const uint16_t special[] = { 0x3030, 0x3031, 0x3033, 0x3034, 0x3036, 0x3037, 0x3038, 0x3039, 0x303a, 0x303b, 0x303c, 0x303e, 0x303f, 0x3032, 0x3035, 0x303d };
  return special[rnd() % (sizeof special / sizeof *special)];
}

/* the instruction fetches of the run tests: IBT R1,#5 ; IBT R2,#6 ; STOP ; NOP at ROM offset 0 = bank $00 address $8000 (outside the cache window at CBR 0) */
static const uint8_t program[] = { 0xa1, 0x05, 0xa2, 0x06, 0x00, 0x01 };
static void go(SuperFx *f, uint8_t scmr) {
  superfx_cpu_write_io(f, 0x303a, scmr);
  superfx_cpu_write_io(f, 0x301e, 0x00);
  superfx_cpu_write_io(f, 0x301f, 0x80);
}

static size_t g_bytes;
static void count_func(SaveLoadInfo *sli, void *data, size_t n) { (void)sli; (void)data; g_bytes += n; }

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF");
  memcpy(rom, program, sizeof program);

  /* 1. selection */
  { SuperFx *f = make(NULL); EXPECT(f->ops == &s_sfx_ops_bsnes && !strcmp(f->ops->name, "bsnes") && !f->mesence, "default: bsnes variant"); superfx_destroy(f); }
  { SuperFx *f = make("mesence"); EXPECT(f->ops == &s_sfx_ops_mesence && !strcmp(f->ops->name, "mesence") && f->mesence, "SNESRECOMP_EXEC_MODEL=mesence"); superfx_destroy(f); }
  { SuperFx *f = make("fpga"); EXPECT(f->ops == &s_sfx_ops_bsnes, "fpga behavior uses the bsnes variant (its fpga branches)"); superfx_destroy(f); }
  { SuperFx *f = make("bogus"); EXPECT(f->ops == &s_sfx_ops_bsnes, "unknown value is bsnes"); superfx_destroy(f); }
  setenv("SNESRECOMP_TIMING_REF", "mesence", 1);
  { SuperFx *f = make(NULL); EXPECT(f->ops == &s_sfx_ops_mesence, "the combined switch selects mesence"); superfx_destroy(f); }
  { SuperFx *f = make("bsnes"); EXPECT(f->ops == &s_sfx_ops_bsnes, "the axis switch overrides the combined one"); superfx_destroy(f); }
  setenv("SNESRECOMP_TIMING_REF", "fpga", 1);
  { SuperFx *f = make("mesence"); EXPECT(f->ops == &s_sfx_ops_mesence && f->fpga, "mesence behavior with the fpga timing reference"); superfx_destroy(f); }
  unsetenv("SNESRECOMP_TIMING_REF");
  { SuperFx *f = make("mesence"); superfx_reset(f); EXPECT(f->ops == &s_sfx_ops_mesence && f->mesence, "a reset keeps the variant"); superfx_destroy(f); }

  /* 2. the S-CPU's writes: random sequences against the model; the bsnes variant must differ (the test has teeth) */
  unsigned bsnes_differs = 0;
  for (unsigned v = 0; v < 2; v++) {
    SuperFx *f = make(v ? "bsnes" : "mesence");
    for (unsigned round = 0; round < 400; round++) {
      Mc m; sync_in(f, &m);
      for (unsigned k = 0; k < 60; k++) {
        const uint16_t a = pick_addr(); const uint8_t d = (uint8_t)rnd();
        if (a == 0x3031 || a == 0x3030) { /* both keep the high / low flags as drawn: no special handling */ }
        superfx_cpu_write_io(f, a, d); mc_write(&m, a, d);
        const char *what = "";
        const bool same = same_state(f, &m, &what);
        if (v == 0) { EXPECT(same, what); if (!same) { fprintf(stderr, "  after a write of $%02X to $%04X (round %u step %u)\n", d, a, round, k); round = 400; break; } }
        else if (!same) bsnes_differs++;
      }
    }
    superfx_destroy(f);
  }
  EXPECT(bsnes_differs > 1000, "the bsnes variant takes every write the mesence model drops (the comparison distinguishes the variants)");

  /* 3. the S-CPU's reads, every address of $3000-$32ff */
  { SuperFx *f = make("mesence");
    for (unsigned round = 0; round < 300; round++) {
      Mc m; sync_in(f, &m);
      for (unsigned a = 0x3000; a <= 0x32ff; a++) {
        const uint8_t want = mc_read(&m, (uint32_t)a), got = superfx_cpu_read_io(f, (uint16_t)a);
        if (got != want) { EXPECT(0, "S-CPU register read"); fprintf(stderr, "  $%04X: core %02X model %02X\n", a, got, want); round = 300; break; }
      }
      const char *what = ""; EXPECT(same_state(f, &m, &what), "state after the reads (the $3031 read clears the IRQ flag)");
    }
    /* the Game Pak views while the GSU runs: RAM answers 0 with RAN (the handler's TODO), a write is dropped; ROM shows the pseudo vector with RON (GsuRomHandler.h:20-33) */
    for (unsigned k = 0; k < 64; k++) {
      const bool run = k & 1, ran = k & 2, ron = k & 4;
      f->sfr = run ? SFR_G : 0; f->scmr = (uint8_t)((ran ? 0x08 : 0) | (ron ? 0x10 : 0)); memset(ram, 0x5a, sizeof ram);
      const uint8_t open = 0xc3;
      EXPECT(superfx_cpu_read_ram(f, 0x123, open) == ((run && ran) ? 0x00 : 0x5a), "S-CPU RAM read: 0 while running with RAN");
      superfx_cpu_write_ram(f, 0x124, 0xa5);
      EXPECT(ram[0x124] == ((run && ran) ? 0x5a : 0xa5), "S-CPU RAM write dropped while running with RAN");
      for (unsigned a = 0; a < 16; a++) {
        static const uint8_t vec[16] = { 0,1,0,1,4,1,0,1,0,1,8,1,0,1,12,1 };   /* odd: 1; 4: 4; $A: 8; $E: $C; else 0 */
        rom[0x4000 + a] = 0x77;
        const uint8_t want = (run && ron) ? vec[a] : 0x77;
        EXPECT(superfx_cpu_read_rom(f, 0x4000 + a, 0) == want, "S-CPU ROM view while running with RON");
      }
    }
    superfx_destroy(f);
    memcpy(rom, program, sizeof program); memset(rom + sizeof program, 0, 16);
  }

  /* 4. the GSU's own bus and the halt flags */
  { SuperFx *f = make("mesence");
    for (unsigned i = 0; i < kRom; i++) rom[i] = (uint8_t)(i * 7 + (i >> 8));
    for (unsigned i = 0; i < kRam; i++) ram[i] = (uint8_t)(i * 13 + 1);
    for (unsigned scmr = 0; scmr < 4; scmr++) {
      f->scmr = (uint8_t)(scmr << 3);
      for (unsigned bank = 0; bank < 256; bank++) for (unsigned k = 0; k < 24; k++) {
        const uint32_t addr = ((uint32_t)bank << 16) | (k < 8 ? k * 0x2001u + 3 : (uint16_t)rnd());
        f->mes.wait_ram = f->mes.wait_rom = 0;
        bool is_ram; const bool mapped = mc_gsu_mapped(addr, &is_ram);
        uint8_t want = 0;
        if (mapped) want = is_ram ? ram[addr & (kRam - 1)] : (bank <= 0x3f ? rom[(((addr & 0x3f0000u) >> 1) | (addr & 0x7fffu)) & (kRom - 1)] : rom[addr & (kRom - 1)]);
        EXPECT(gsu_read_mesence(f, addr) == want, "GSU bus read map");
        /* a read of a bank above $5F is a RAM-class access (the program-bank rule), below it a ROM-class one */
        const bool ram_class = bank > 0x5f;
        EXPECT(f->mes.wait_ram == (ram_class && !(f->scmr & 8)) && f->mes.wait_rom == (!ram_class && !(f->scmr & 0x10)), "halt flag set by a read of the access class when its bit is clear");
        f->mes.wait_ram = f->mes.wait_rom = 0;
        const uint8_t old = mapped && is_ram ? ram[addr & (kRam - 1)] : 0;
        gsu_write_mesence(f, addr, 0xe7);
        if (mapped && is_ram) { EXPECT(ram[addr & (kRam - 1)] == 0xe7, "GSU RAM write ($70-$71)"); ram[addr & (kRam - 1)] = old; }
        EXPECT(f->mes.wait_ram == !(f->scmr & 8) && !f->mes.wait_rom, "halt flag set by every write when RAN is clear");
      }
    }
    /* banks $60-$6F and $72-$7F: the bsnes variant maps them to RAM, this one does not */
    { SuperFx *b = make("bsnes"); b->scmr = 0x18; f->scmr = 0x18;
      EXPECT(gsu_read_bsnes(b, 0x600005u) == ram[5] && gsu_read_mesence(f, 0x600005u) == 0, "bank $60 reads RAM in bsnes, 0 in mesence");
      superfx_destroy(b); }
    superfx_destroy(f);
    memset(rom, 0, sizeof rom); memcpy(rom, program, sizeof program);
  }

  /* 5. the run */
  { /* (a) RON clear: the first fetch sets the flag, the instruction in progress finishes, nothing more starts; SCMR granting RON resumes the program */
    SuperFx *f = make("mesence"); memset(ram, 0, sizeof ram);
    go(f, 0x00); superfx_sync(f, 100000);
    EXPECT((f->sfr & SFR_G) && f->instruction_count == 1 && f->mes.wait_rom && !f->mes.wait_ram && f->r[1].data == 0, "RON clear: the instruction in progress finishes, the GSU halts after it");
    EXPECT(f->clock_credit == 0, "a halted GSU spends its credit");
    superfx_cpu_write_io(f, 0x303a, 0x08);   /* RAN only: still halted */
    superfx_sync(f, 200000);
    EXPECT(f->instruction_count == 1 && f->mes.wait_rom, "granting the other resource does not release the halt");
    superfx_cpu_write_io(f, 0x303a, 0x18);
    EXPECT(!f->mes.wait_rom, "SCMR with RON releases the halt");
    superfx_sync(f, 300000);
    EXPECT(!(f->sfr & SFR_G) && f->r[1].data == 5 && f->r[2].data == 6, "the program runs to STOP once RON is granted");
    superfx_destroy(f);
    /* the bsnes variant: stalled inside the fetch (the first fetch is not completed before the grant): same program result, different place */
    f = make("bsnes"); go(f, 0x00); superfx_sync(f, 100000);
    EXPECT((f->sfr & SFR_G) && f->r[1].data == 0, "bsnes: halted too");
    superfx_destroy(f);
  }
  { /* (b) granularity: whole instructions, started on any credit left */
    SuperFx *f = make("mesence"); go(f, 0x18);
    superfx_sync(f, 1);
    EXPECT(f->instruction_count == 1 && !f->flight.st.active && f->clock_credit == 1 - 6 && f->pipeline == 0xa1, "one clock of credit: the first instruction runs whole (6 clocks), in debt");
    superfx_sync(f, 8);   /* credit 7 - 5 = 2 > 0: the next instruction starts, runs whole */
    EXPECT(f->instruction_count == 2 && f->r[1].data == 5 && !f->flight.st.active && f->clock_credit == 2 - 12, "credit 2: IBT runs whole (12 clocks)");
    superfx_sync(f, 10);  /* credit still negative: nothing starts */
    EXPECT(f->instruction_count == 2, "no instruction starts on a negative credit");
    superfx_destroy(f);
    f = make("bsnes"); go(f, 0x18); superfx_sync(f, 1); superfx_sync(f, 8);
    EXPECT(f->flight.st.active && f->r[1].data != 5, "bsnes: the instruction is in flight at the step boundary (the contrast)");
    superfx_destroy(f);
    for (unsigned t = 0; t < 2; t++) {   /* the timing reference changes the clocks, not the granularity */
      if (t) setenv("SNESRECOMP_TIMING_REF", "fpga", 1);
      f = make("mesence"); go(f, 0x18); superfx_sync(f, t ? 4 : 1);   /* fpga: G rises 3 clocks after the strobe */
      EXPECT(f->instruction_count == 1 && !f->flight.st.active, t ? "mesence behavior, fpga timing: whole instructions" : "mesence behavior, bsnes timing: whole instructions");
      superfx_sync(f, 100000);
      EXPECT(!(f->sfr & SFR_G) && f->r[2].data == 6, "program completes");
      superfx_destroy(f);
      unsetenv("SNESRECOMP_TIMING_REF");
    }
  }
  { /* (c) idle: the credit is spent exactly, draining the ROM buffer (Gsu.h Step) */
    SuperFx *f = make("mesence");
    superfx_cpu_write_io(f, 0x303a, 0x18);
    superfx_cpu_write_io(f, 0x301c, 0x34); superfx_cpu_write_io(f, 0x301d, 0x00);
    superfx_cpu_write_io(f, 0x301e, 0x00); superfx_cpu_write_io(f, 0x301f, 0x00);   /* R14 high byte: the ROM buffer starts; but R15's high byte starts the GSU */
    superfx_cpu_write_io(f, 0x3030, 0x00);   /* G clear again */
    superfx_sync(f, 0); f->master_clock = 0; f->clock_credit = 0;
    superfx_cpu_write_io(f, 0x301c, 0x34); superfx_cpu_write_io(f, 0x301d, 0x00);   /* R14 = $0034: ROM read of (ROMBR:R14) after 6 clocks */
    EXPECT(f->romcl == 6 && (f->sfr & SFR_R), "R14 write starts the ROM buffer");
    f->rombr = 0; superfx_sync(f, 3);
    EXPECT(f->romcl == 3 && f->clock_credit == 0, "idle: 3 clocks spent exactly (no quantum of 6)");
    superfx_sync(f, 10);
    EXPECT(f->romcl == 0 && !(f->sfr & SFR_R) && f->romdr == rom[0x34] && f->clock_credit == 0, "idle: the buffer completes and reads the byte");
    superfx_destroy(f);
    f = make("bsnes"); superfx_cpu_write_io(f, 0x303a, 0x18); superfx_cpu_write_io(f, 0x301d, 0x00); superfx_cpu_write_io(f, 0x301c, 0x34);
    f->master_clock = 0; f->clock_credit = 0; superfx_sync(f, 3);
    EXPECT(f->clock_credit == -3, "bsnes: the idle quantum is 6 clocks (the contrast)");
    superfx_destroy(f);
  }
  { /* (d) R14's low byte alone starts nothing in mesence (the latch), and does in bsnes */
    SuperFx *f = make("mesence"); superfx_cpu_write_io(f, 0x303a, 0x18);
    superfx_cpu_write_io(f, 0x301c, 0x11);
    EXPECT(f->romcl == 0 && f->r[14].data == 0 && f->mes.latch == 0x11, "mesence: a low byte only fills the latch");
    superfx_cpu_write_io(f, 0x300a, 0x22);
    superfx_cpu_write_io(f, 0x300b, 0x33);
    EXPECT(f->r[5].data == 0x3322 && f->r[14].data == 0, "the high byte stores (value << 8) | the last low byte written to any register");
    superfx_destroy(f);
    f = make("bsnes"); superfx_cpu_write_io(f, 0x301c, 0x11);
    EXPECT(f->romcl != 0 && f->r[14].data == 0x11, "bsnes: the low byte is stored at once and starts the ROM buffer");
    superfx_destroy(f);
  }

  /* 6. the savestate: the bsnes stream is the old one, mesence adds latch and flags */
  { size_t n[2];
    for (unsigned v = 0; v < 2; v++) {
      SuperFx *f = make(v ? "mesence" : "bsnes"); SaveLoadInfo sli = { count_func, NULL, false };
      g_bytes = 0; superfx_saveload(f, &sli); superfx_saveload_flight(f, &sli, true); n[v] = g_bytes;
      g_bytes = 0; superfx_saveload(f, &sli); superfx_saveload_flight(f, &sli, false); EXPECT(g_bytes == n[v] - (v ? sizeof f->mes : 0) - sizeof f->flight.st, "older file layout: no flight block, no variant block");
      superfx_destroy(f);
    }
    EXPECT(n[1] == n[0] + sizeof(SuperFxMesenceState), "mesence writes its 4 bytes after the instruction in progress; bsnes writes none");
  }

  printf("superfx_behavior_variant_test: %d checks, %d failures\n", checks, fails);
  return fails ? 1 : 0;
}
