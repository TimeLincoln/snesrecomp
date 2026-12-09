/* The SA-1's interrupt entry: the log it makes must not depend on which side emits the entry's first two cycles (the read of
 * the program counter and the internal cycle; bsnes WDC65816::interrupt). An SA-1 IRQ and an SA-1 NMI are taken in native and
 * in emulation mode, the chip stepped one clock at a time; every step's clock, the registers and the stack are hashed, and
 * the hash per timing model is pinned. The pins were taken before those two cycles moved from sa1.c into interp816, so the
 * move is proven to change nothing (SNESRECOMP_SA1_TIMING=accurate|fast|hybrid; one run per model). */
#define _POSIX_C_SOURCE 200112L /* setenv */
#include "../../runner/src/snes/sa1.c"

#include <stdio.h>

uint32_t snes_saveload_get_version(void) { return 13; }

enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE];

static uint64_t fnv(uint64_t h, uint64_t v) {
  for (int i = 0; i < 8; i++) { h ^= (v >> (8 * i)) & 0xff; h *= 1099511628211ull; }
  return h;
}

/* kind 0 IRQ, 1 NMI; native selects CLC;XCE first; `at` is the clock the request is raised. */
static uint64_t scene(int kind, bool native, uint64_t at, const char *label) {
  static uint8_t bwram[BWRAM_SIZE];
  memset(bwram, 0, sizeof bwram);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00); sa1_cpu_write(chip, 0, 0x2204, 0x80);   /* reset vector $8000 */
  sa1_cpu_write(chip, 0, 0x2205, 0x00); sa1_cpu_write(chip, 0, 0x2206, 0x82);   /* NMI vector $8200 */
  sa1_cpu_write(chip, 0, 0x2207, 0x00); sa1_cpu_write(chip, 0, 0x2208, 0x81);   /* IRQ vector $8100 */
  sa1_cpu_write(chip, 0, 0x2200, 0);
  io_write_sa1(chip, 0x222a, 0xff);
  io_write_sa1(chip, 0x2227, 0x80);
  sa1_set_cpu_bus_address(chip, 0x7e0000);
  io_write_sa1(chip, 0x220a, kind ? 0x10 : 0x80);   /* the SA-1's own NMI / IRQ enable */
  memset(rom, 0xea, 0x100);                                   /* NOPs at $8000 */
  if (native) { rom[0] = 0x18; rom[1] = 0xfb; rom[2] = 0x58; } /* CLC; XCE; CLI */
  else rom[0] = 0x58;                                        /* CLI */
  uint64_t h = 1469598103934665603ull;
  const uint64_t end = 600;
  bool raised = false;
  for (uint64_t t = 1; t <= end; t++) {
    if (!raised && t >= at) { sa1_cpu_write(chip, 0, 0x2200, kind ? 0x10 : 0x80); raised = true; }
    sa1_sync(chip, t);
    h = fnv(h, chip->master_clock); h = fnv(h, chip->instructions); h = fnv(h, chip->step.partial);
    h = fnv(h, chip->cpu->pc); h = fnv(h, chip->cpu->sp); h = fnv(h, interp816_getFlags(chip->cpu)); h = fnv(h, chip->cpu->k);
    h = fnv(h, chip->step.count);
  }
  for (unsigned i = 0; i < 0x200; i++) h = fnv(h, chip->iram[i]);
  /* the handler really ran: the vector's NOPs, past the entry */
  const uint16_t pc = chip->cpu->pc;
  const bool in_handler = pc >= (kind ? 0x8200 : 0x8100) && pc < (kind ? 0x8300 : 0x8200);
  printf("  %s: pc %04x sp %04x handler %d clock %llu\n", label, pc, chip->cpu->sp, in_handler, (unsigned long long)chip->master_clock);
  sa1_destroy(chip);
  if (!in_handler) { fprintf(stderr, "FAIL: %s did not reach its handler\n", label); exit(1); }
  return h;
}

int main(void) {
  memset(rom + 0x100, 0xea, 0x200);   /* IRQ handler at $8100 and NMI handler at $8200: NOPs */
  uint64_t hn[2] = {1469598103934665603ull, 1469598103934665603ull};   /* [native] */
  static const uint64_t ats[] = {58, 83, 120, 171};
  for (int kind = 0; kind < 2; kind++)
    for (int native = 0; native < 2; native++)
      for (unsigned a = 0; a < sizeof ats / sizeof ats[0]; a++) {
        char label[64];
        snprintf(label, sizeof label, "%s %s at %llu", kind ? "NMI" : "IRQ", native ? "native" : "emulation", (unsigned long long)ats[a]);
        hn[native] = fnv(hn[native], scene(kind, native, ats[a], label));
      }
  const Sa1Timing m = sa1_timing();
  const char *name = m == SA1_TIMING_ACCURATE ? "accurate" : m == SA1_TIMING_FAST ? "fast" : "hybrid";
  printf("sa1_interrupt_entry: model %s native %016llx emulation %016llx\n", name, (unsigned long long)hn[1], (unsigned long long)hn[0]);
  /* pins: native mode as before the entry's read(PC)+idle moved into interp816; emulation mode as after the emulation-mode
   * entry follows bsnes (3 bytes, B clear, emulation vectors) */
  static const struct { const char *model; uint64_t native, emulation; } pin[] = {
    {"accurate", 0x276737a76e77ddc4ull, 0x7ea2db9d49dad104ull},
    {"fast", 0x564fcf2397ef8007ull, 0x629504fb64bc178bull},
    {"hybrid", 0x48e77e4c30921122ull, 0x117c298f0a816e20ull},
  };
  int bad = 0;
  for (unsigned i = 0; i < sizeof pin / sizeof pin[0]; i++)
    if (!strcmp(pin[i].model, name) && (pin[i].native != hn[1] || pin[i].emulation != hn[0])) {
      fprintf(stderr, "FAIL: %s model: the entry's log changed (native %016llx, emulation %016llx)\n", name,
              (unsigned long long)hn[1], (unsigned long long)hn[0]);
      bad = 1;
    }
  if (bad) return 1;
  printf("sa1_interrupt_entry: ok\n");
  return 0;
}
