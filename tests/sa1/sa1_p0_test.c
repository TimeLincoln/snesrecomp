/* SA-1 measurement tooling (sa1_p0.h): default off and identical to the unmeasured run, the per-instruction trace hash
 * (stable across runs, changed by one cycle), and the block / quiet-check / wait-loop counters. Built against sa1.c. */
#define _POSIX_C_SOURCE 200112L /* setenv */
#include "../../runner/src/snes/sa1.c"

uint32_t snes_saveload_get_version(void) { return 13; }
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx, uint8_t e, unsigned cycles) {
  (void)processor; (void)pc; (void)mx; (void)e; (void)cycles;
}

static int fails;
static void check(int ok, const char *what) {
  if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}

enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE];

/* A few blocks: I-RAM and BW-RAM accesses, a counted loop, a call, a register access (stays interpreted), then a
 * jump to itself (the wait loop). */
static const uint8_t program[] = {
  0x18, 0xfb,                   /* 8000 CLC; XCE           */
  0xc2, 0x30,                   /* 8002 REP #$30           */
  0xa9, 0x34, 0x12,             /* 8004 LDA #$1234         */
  0x8d, 0x00, 0x30,             /* 8007 STA $3000          */
  0x8f, 0x00, 0x00, 0x40,       /* 800A STA $400000        */
  0xe2, 0x20,                   /* 800E SEP #$20           */
  0xa2, 0x03, 0x00,             /* 8010 LDX #$0003         */
  0xbd, 0x00, 0x30,             /* 8013 LDA $3000,X        */
  0x9d, 0x10, 0x30,             /* 8016 STA $3010,X        */
  0xca,                         /* 8019 DEX                */
  0x10, 0xf7,                   /* 801A BPL $8013          */
  0x20, 0x40, 0x80,             /* 801C JSR $8040          */
  0x4c, 0x1f, 0x80,             /* 801F JMP $801F          */
};
static const uint8_t subroutine[] = {
  0xa9, 0x05,                   /* 8040 LDA #$05           */
  0x8d, 0x51, 0x22,             /* 8042 STA $2251          */
  0x60,                         /* 8045 RTS                */
};

static Sa1 *boot(uint8_t *bwram) {
  memset(bwram, 0, BWRAM_SIZE);
  memcpy(rom + 0x0000, program, sizeof program);
  memcpy(rom + 0x0040, subroutine, sizeof subroutine);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00);   /* reset vector $8000 */
  sa1_cpu_write(chip, 0, 0x2204, 0x80);
  sa1_cpu_write(chip, 0, 0x2200, 0);      /* run */
  io_write_sa1(chip, 0x222a, 0xff);
  io_write_sa1(chip, 0x2227, 0x80);
  return chip;
}

/* The S-CPU runs 6-clock cycles on `address` for `until` clocks; the SA-1 is run beside it, a few cycles behind. */
static void scpu_run(Sa1 *chip, uint32_t address, uint64_t until, uint64_t extra_at) {
  for (uint64_t t = 0; t < until; t += 6) {
    sa1_note_cpu_cycle(chip, t, 6, t == extra_at ? 0x008000u : address, SA1_CPU_CYCLE_BUS);
    if (t % 60 == 54) sa1_sync(chip, t - 12);
  }
  sa1_sync(chip, until - 12);
}

typedef struct Out { uint64_t clock, instructions, hash; } Out;
static Out run(uint32_t scpu_address, uint64_t until, const char *trace) {
  static uint8_t bw[BWRAM_SIZE];
  if (trace) setenv("SNESRECOMP_SA1_TRACE_HASH", trace, 1); else unsetenv("SNESRECOMP_SA1_TRACE_HASH");
  Sa1 *chip = boot(bw);
  scpu_run(chip, scpu_address, until, UINT64_MAX);
  Out o = {chip->master_clock, chip->instructions, p0.hash};
  sa1_destroy(chip);
  return o;
}

int main(void) {
  unsetenv("SNESRECOMP_SA1_P0_STATS");
  unsetenv("SNESRECOMP_SA1_P0_LOOPPCS");
  const uint32_t on_other = 0x7e0000, on_rom = 0x008000;
  const uint64_t until = 20000;

  /* off by default, and measuring changes nothing */
  const Out plain = run(on_other, until, NULL);
  check(g_sa1_p0 == 0, "default off");
  const Out plain_rom = run(on_rom, until, NULL);
  const Out t1 = run(on_other, until, "/dev/null");
  check(g_sa1_p0 == P0_TRACE, "trace hash on");
  check(t1.clock == plain.clock && t1.instructions == plain.instructions, "trace hash: the run is the same");
  const Out t2 = run(on_other, until, "/dev/null");
  check(t1.hash == t2.hash && t1.hash != 0, "trace hash stable across two runs");
  const Out t3 = run(on_rom, until, "/dev/null");
  check(t3.clock == plain_rom.clock && t3.instructions == plain_rom.instructions, "trace hash: S-CPU on ROM, the run is the same");
  check(t3.hash != t1.hash, "trace hash changes when the S-CPU's cycles (and so the SA-1's) differ");
  {   /* one cycle later in one instruction: an S-CPU ROM cycle at the very clock of one SA-1 ROM access */
    static uint8_t bw[BWRAM_SIZE];
    setenv("SNESRECOMP_SA1_TRACE_HASH", "/dev/null", 1);
    Sa1 *chip = boot(bw);
    scpu_run(chip, on_other, until, 3000);   /* one cycle of the S-CPU on ROM among the others */
    check(p0.hash != t1.hash, "one S-CPU cycle on ROM changes the hash");
    sa1_destroy(chip);
  }

  /* counters, S-CPU on another memory: the blocks are quiet */
  setenv("SNESRECOMP_SA1_P0_STATS", "/dev/null", 1);
  unsetenv("SNESRECOMP_SA1_TRACE_HASH");
  {
    static uint8_t bw[BWRAM_SIZE];
    Sa1 *chip = boot(bw);
    check(g_sa1_p0 == P0_STATS, "stats on");
    scpu_run(chip, on_other, until, UINT64_MAX);
    check(chip->master_clock == plain.clock && chip->instructions == plain.instructions, "stats: the run is the same");
    uint64_t blocks = 0, ins = 0, hits = 0, hist = 0, special = 0;
    for (int c = 0; c < P0_NCLS; c++) {
      for (int m = 0; m < 8; m++) { blocks += p0.cell[c][m].n; ins += p0.cell[c][m].ins; hits += p0.cell[c][m].hit_q; }
      for (int h = 0; h < P0_HIST; h++) hist += p0.hist_n[c][h];
    }
    for (int k = 0; k < P0_SPECIAL; k++) special += p0.special_n[k];
    check(blocks > 3 && blocks == p0.blocks && blocks == hist, "block count = histogram");
    check(ins + special == p0.instr, "instructions in blocks + interpreted-only ones = committed");
    check(p0.instr + p0.skipped_instr == chip->instructions, "committed + skipped = executed");
    check(p0.special_n[0] >= 1, "the register access is interpreted-only");
    check(hits > 0, "S-CPU off the SA-1's memories: some block is quiet");
    check(p0.hit_but_waited == 0, "no quiet block waited");
    check(p0.skipped_instr > 0 && p0.skips > 0, "the jump-to-itself loop is skipped and counted");
    FILE *f = tmpfile();
    p0_report(f);
    rewind(f);
    char line[512];
    int saw_split = 0, saw_quiet = 0;
    while (fgets(line, sizeof line, f)) { saw_split += !!strstr(line, "wait-loop split"); saw_quiet += !!strstr(line, "single-region"); }
    fclose(f);
    check(saw_split && saw_quiet, "report has the tables");
    sa1_destroy(chip);
  }
  /* S-CPU on ROM: no block that reads ROM is quiet */
  {
    static uint8_t bw[BWRAM_SIZE];
    Sa1 *chip = boot(bw);
    scpu_run(chip, on_rom, until, UINT64_MAX);
    uint64_t rom_hits = 0, rom_n = 0;
    for (int c = 0; c < P0_NCLS; c++) { rom_hits += p0.region[c][0].hit_q; rom_n += p0.region[c][0].n; }
    check(rom_n > 0 && rom_hits == 0, "S-CPU on ROM: the ROM check says no");
    check(p0.hit_but_waited == 0, "no quiet block waited (S-CPU on ROM)");
    check(p0.cause[0][P0_Q_ENTRY_ON_MEM].n > 0, "cause: S-CPU cycle on the block's memory");
    sa1_destroy(chip);
  }
  unsetenv("SNESRECOMP_SA1_P0_STATS");
  if (!fails) puts("sa1_p0_test: ok");
  return fails ? 1 : 0;
}
