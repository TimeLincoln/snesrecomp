/* SA-1 normal DMA as a bus master of its own (accurate model; run once per SNESRECOMP_SA1_TIMING
 * mode: fast and hybrid still move a transfer at once). Built against sa1.c itself to see the
 * transfer in progress. Cycle counts are SA-1 cycles (2 master clocks). */
#define _POSIX_C_SOURCE 200112L /* setenv */
#include "../../runner/src/snes/sa1.c"

#include <stdio.h>

/* sa1.c reads the savestate version (snes.c): one that saves the transfer. */
uint32_t snes_saveload_get_version(void) { return 15; }

typedef struct Snapshot {
  SaveLoadInfo io;
  unsigned char bytes[16384];
  size_t position;
  bool load;
} Snapshot;
static void snapshot_data(SaveLoadInfo *io, void *data, size_t size) {
  Snapshot *snapshot = (Snapshot *)io;
  if (size > sizeof(snapshot->bytes) - snapshot->position) exit(90);
  if (snapshot->load) memcpy(data, snapshot->bytes + snapshot->position, size);
  else memcpy(snapshot->bytes + snapshot->position, data, size);
  snapshot->position += size;
}

static int fails;
static char what[192];
static void check(int condition, const char *text) {
  if (!condition) { fprintf(stderr, "FAIL: %s\n", text); fails++; }
}
#define EXPECT(got, want, ...) do { long long g_ = (long long)(got), w_ = (long long)(want); \
    snprintf(what, sizeof what, __VA_ARGS__); \
    if (g_ != w_) { fprintf(stderr, "  got %lld, want %lld: ", g_, w_); } \
    check(g_ == w_, what); } while (0)

enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000, BYTES = 16 };
static uint8_t rom[ROM_SIZE];

/* DCNT ($2230) values: enable, priority, source (0 ROM, 1 BW-RAM, 2 I-RAM), destination BW-RAM. */
enum { DMA_EN = 0x80, DMA_PRIO = 0x40, SRC_BW = 0x01, SRC_I = 0x02, DST_BW = 0x04 };

static void fill_rom(void) {
  for (unsigned i = 0; i < 0x100; i++) rom[0x1000 + i] = (uint8_t)(0xa0 + i);   /* $00:9000 */
}

/* An SA-1 that runs `code` at $00:8000 (or stays in reset with none), the S-CPU at `cpu_address`
 * in `length`-clock cycles (none logged for 0). */
static Sa1 *boot(uint8_t *bwram, const uint8_t *code, size_t size) {
  memset(bwram, 0, BWRAM_SIZE);
  memset(rom, 0, 0x1000);
  if (code) memcpy(rom, code, size);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00);
  sa1_cpu_write(chip, 0, 0x2204, 0x80);
  if (code) sa1_cpu_write(chip, 0, 0x2200, 0);
  io_write_sa1(chip, 0x222a, 0xff);
  io_write_sa1(chip, 0x2227, 0x80);
  sa1_set_cpu_bus_address(chip, 0x7e0000);
  return chip;
}

/* The S-CPU's cycles up to a little past `t`, as it would log them running ahead of the SA-1. */
static void log_cpu(Sa1 *chip, uint32_t address, uint32_t length, uint64_t *logged, uint64_t t) {
  for (; *logged < t + 64; *logged += length)
    sa1_note_cpu_cycle(chip, *logged, length, address, SA1_CPU_CYCLE_BUS);
}

/* The S-CPU starts a transfer of BYTES at clock `at` (the SA-1 CPU in reset): from ROM $00:9000,
 * BW-RAM $000100 or I-RAM $0100, to I-RAM $0200 or BW-RAM $000200. */
static void start(Sa1 *chip, uint8_t dcnt, uint64_t at) {
  sa1_sync(chip, at);
  const uint8_t source = dcnt & 3;
  io_write_sa1(chip, 0x2230, dcnt);
  io_write_sa1(chip, 0x2238, BYTES);
  io_write_sa1(chip, 0x2239, 0);
  io_write_sa1(chip, 0x2232, 0x00);
  io_write_sa1(chip, 0x2233, source == 0 ? 0x90 : 0x01);
  io_write_sa1(chip, 0x2234, 0x00);
  io_write_sa1(chip, 0x2235, 0x00);
  io_write_sa1(chip, 0x2236, 0x02);
  if (dcnt & DST_BW) io_write_sa1(chip, 0x2237, 0x00);
}

/* SA-1 cycles a transfer takes from its start to its last byte's end. */
static long long transfer(uint8_t dcnt, uint32_t cpu_address, uint32_t length) {
  static uint8_t bwram[BWRAM_SIZE];
  Sa1 *chip = boot(bwram, NULL, 0);
  uint64_t logged = 0;
  if (length) log_cpu(chip, cpu_address, length, &logged, 100);
  start(chip, dcnt, 100);
  for (uint64_t t = 101; chip->dma.active && t < 3000; t++) {
    if (length) log_cpu(chip, cpu_address, length, &logged, t);
    sa1_sync(chip, t);
  }
  long long cycles = chip->dma.active ? -1 : (long long)(chip->dma.end - chip->dma.start) / 2;
  sa1_destroy(chip);
  return cycles;
}

static void bus_rules(void) {
  const uint8_t rom_i = DMA_EN, rom_bw = DMA_EN | DST_BW, i_bw = DMA_EN | SRC_I | DST_BW,
                bw_i = DMA_EN | SRC_BW;
  /* ROM to I-RAM: the first word read (2 cycles), then a byte a cycle (hardware: 10.1 MHz). */
  EXPECT(transfer(rom_i, 0, 0), 2 + BYTES, "ROM->I-RAM, S-CPU in WRAM");
  /* With BW-RAM: a byte per BW-RAM access, two cycles (hardware: 5.6 MHz). */
  EXPECT(transfer(rom_bw, 0, 0), 2 + 2 * BYTES, "ROM->BW-RAM");
  EXPECT(transfer(i_bw, 0, 0), 2 * BYTES, "I-RAM->BW-RAM");
  EXPECT(transfer(bw_i, 0, 0), 2 * BYTES, "BW-RAM->I-RAM");
  /* The S-CPU first (8-clock cycles; the transfer starts at clock 100, in a cycle's second half).
   * On ROM it leaves one word read per cycle: two bytes per 4 SA-1 cycles. */
  EXPECT(transfer(rom_i, 0x008000, 8), 2 * BYTES + 2, "ROM->I-RAM, S-CPU on ROM");
  /* On BW-RAM it leaves the first 4 clocks of each cycle, one BW-RAM access: a byte per 4. */
  EXPECT(transfer(i_bw, 0x400000, 8), 4 * BYTES, "I-RAM->BW-RAM, S-CPU on BW-RAM");
  /* On I-RAM it holds the last 4 clocks: a BW-RAM transfer takes I-RAM in the other cycle of its
   * pair (only its first pair, wholly in the held half, slips a cycle); from ROM, the I-RAM
   * writes go two per 4 cycles. */
  EXPECT(transfer(i_bw, 0x003000, 8), 2 * BYTES + 1, "I-RAM->BW-RAM, S-CPU on I-RAM");
  EXPECT(transfer(rom_i, 0x003000, 8), 2 * BYTES, "ROM->I-RAM, S-CPU on I-RAM");

  /* Bytes land as their slots end; the interrupt flag and the count at the last one. */
  static uint8_t bwram[BWRAM_SIZE];
  Sa1 *chip = boot(bwram, NULL, 0);
  fill_rom();
  start(chip, rom_i, 100);
  sa1_sync(chip, 100 + 2 * (2 + 4));
  check(chip->iram[0x203] == 0xa3 && chip->iram[0x204] == 0, "four bytes after six cycles");
  check(!chip->io.dma_irq_flag && chip->io.dma_count == BYTES - 4, "count left, no interrupt yet");
  sa1_sync(chip, 100 + 2 * (2 + BYTES));
  check(chip->iram[0x20f] == 0xaf && chip->io.dma_irq_flag && chip->io.dma_count == 0,
        "all bytes, interrupt flag at the last");
  /* Clearing DCNT's enable stops a transfer: no more bytes, no interrupt. */
  io_write_sa1(chip, 0x220b, 0x20);
  memset(chip->iram + 0x200, 0, BYTES);
  start(chip, rom_i, 200);
  sa1_sync(chip, 200 + 2 * (2 + 4));
  io_write_sa1(chip, 0x2230, 0);
  sa1_sync(chip, 400);
  check(chip->iram[0x203] == 0xa3 && chip->iram[0x204] == 0 && !chip->io.dma_irq_flag,
        "stopped by DCNT");
  sa1_destroy(chip);
}

/* The SA-1 CPU starts a transfer of BYTES (DCNT `dcnt`) and then runs `body` in a loop; I-RAM
 * $3100 counts its passes. */
static size_t program(uint8_t *out, uint8_t dcnt, const uint8_t *body, size_t body_size) {
  const uint8_t source = dcnt & 3;
  const uint8_t head[] = {
    0x18, 0xfb, 0xe2, 0x30,                               /* CLC; XCE; SEP #$30 */
    0xa9, dcnt, 0x8d, 0x30, 0x22,                         /* DCNT */
    0xa9, BYTES, 0x8d, 0x38, 0x22, 0x9c, 0x39, 0x22,      /* DTC */
    0x9c, 0x32, 0x22, 0xa9, source == 0 ? 0x90 : 0x01, 0x8d, 0x33, 0x22, 0x9c, 0x34, 0x22, /* SDA */
    0x9c, 0x35, 0x22, 0xa9, 0x02, 0x8d, 0x36, 0x22,       /* DDA */
  };
  size_t n = sizeof head;
  memcpy(out, head, n);
  if (dcnt & DST_BW) { const uint8_t bank[] = {0x9c, 0x37, 0x22}; memcpy(out + n, bank, 3); n += 3; }
  const size_t loop = n;
  memcpy(out + n, body, body_size);
  n += body_size;
  const uint8_t tail[] = {0xee, 0x00, 0x31, 0x4c, (uint8_t)(0x8000 + loop), (uint8_t)((0x8000 + loop) >> 8)};
  memcpy(out + n, tail, sizeof tail);
  return n + sizeof tail;
}

/* Loop passes the CPU makes while the transfer runs, and the transfer's length in cycles. */
typedef struct Run { long long passes, cycles, instructions; } Run;
static Run run_with(uint8_t dcnt, const uint8_t *body, size_t body_size) {
  static uint8_t bwram[BWRAM_SIZE], code[128];
  const size_t size = program(code, dcnt, body, body_size);
  Sa1 *chip = boot(bwram, code, size);
  fill_rom();
  uint64_t t = 0;
  while (!chip->dma.kind && t < 2000) sa1_sync(chip, ++t);
  const uint8_t first = chip->iram[0x100];
  const uint64_t done = chip->instructions;
  while (chip->dma.active && t < 4000) sa1_sync(chip, ++t);
  Run r = {(uint8_t)(chip->iram[0x100] - first), (long long)(chip->dma.end - chip->dma.start) / 2,
           (long long)(chip->instructions - done)};
  if (chip->dma.active || !chip->dma.end) r.cycles = -1;
  sa1_destroy(chip);
  return r;
}

static void cpu_rules(void) {
  const uint8_t i_bw = DMA_EN | SRC_I | DST_BW;
  static const uint8_t lda_iram[] = {0xad, 0x00, 0x30};          /* LDA $3000 */
  static const uint8_t lda_bw[] = {0xaf, 0x00, 0x10, 0x40};      /* LDA $401000 */
  static const uint8_t nop[] = {0xea};
  /* A ROM source: no ROM for the CPU (its loop is in ROM) until the end, and the words it held
   * are lost (hardware: the speed test's wait loop makes one pass per ROM transfer). */
  Run r = run_with(DMA_EN, nop, sizeof nop);
  EXPECT(r.cycles, 2 + BYTES, "ROM->I-RAM beside a ROM loop: length");
  EXPECT(r.instructions, 0, "ROM->I-RAM: not even the NOP in the word held runs");
  r = run_with(DMA_EN | DST_BW, nop, sizeof nop);
  EXPECT(r.instructions, 0, "ROM->BW-RAM: the CPU waits");
  r = run_with(DMA_EN | SRC_I | DST_BW, nop, sizeof nop);
  check(r.passes >= 2, "I-RAM->BW-RAM: the ROM loop runs on");
  /* I-RAM shared with a BW-RAM transfer: neither waits, priority or not (hardware: the core runs
   * at full speed through I-RAM/BW-RAM transfers, which run as fast as ROM->BW-RAM). */
  for (int prio = 0; prio < 2; prio++) {
    r = run_with((uint8_t)(i_bw | (prio ? DMA_PRIO : 0)), lda_iram, sizeof lda_iram);
    EXPECT(r.cycles, 2 * BYTES, "I-RAM->BW-RAM beside an I-RAM loop (DPRIO %d): length", prio);
    check(r.passes >= 2, "the I-RAM loop runs on");
  }
  /* BW-RAM: with DPRIO the transfer first, the CPU's BW-RAM load waits for its end ... */
  r = run_with(i_bw | DMA_PRIO, lda_bw, sizeof lda_bw);
  EXPECT(r.cycles, 2 * BYTES, "BW-RAM loop, DPRIO: transfer unhindered");
  EXPECT(r.passes, 0, "BW-RAM loop, DPRIO: the CPU waits");
  /* ... without it the CPU's access first, and the transfer slips past it. */
  r = run_with(i_bw, lda_bw, sizeof lda_bw);
  check(r.cycles > 2 * BYTES && r.passes >= 2, "BW-RAM loop, no DPRIO: the CPU first");
}

/* Running to a clock in one sync, one clock at a time and across a savestate taken in the middle
 * of the transfer all give the same machine (a CPU going first on BW-RAM, DPRIO off). */
static bool same(const Sa1 *a, const Sa1 *b) {
  size_t regs = offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a);
  return a->master_clock == b->master_clock && !memcmp(&a->cpu->a, &b->cpu->a, regs) &&
         !memcmp(a->iram, b->iram, sizeof(a->iram)) && !memcmp(a->bwram, b->bwram, BWRAM_SIZE) &&
         !memcmp(&a->dma, &b->dma, sizeof(a->dma)) && !memcmp(&a->io, &b->io, sizeof(a->io));
}

static void stepping(uint8_t dcnt, const uint8_t *body, size_t body_size, const char *label) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE], bw_c[BWRAM_SIZE], code[128];
  const size_t size = program(code, dcnt, body, body_size);
  Sa1 *a = boot(bw_a, code, size), *b = boot(bw_b, code, size), *c = boot(bw_c, code, size);
  fill_rom();
  const uint64_t end = 600;
  uint64_t logged_a = 0, logged_b = 0, logged_c = 0;
  log_cpu(a, 0x003000, 6, &logged_a, end);
  sa1_sync(a, end);
  bool saved = false;
  for (uint64_t t = 1; t <= end; t++) {
    log_cpu(b, 0x003000, 6, &logged_b, t);
    sa1_sync(b, t);
    if (!saved && b->dma.active && b->dma.left == BYTES / 2) {
      saved = true;
      Snapshot s = {.io = {.func = snapshot_data}};
      sa1_saveload(b, &s.io);
      s.position = 0;
      s.load = true;
      s.io.loading = true;
      sa1_saveload(c, &s.io);
      memcpy(c->bwram, b->bwram, BWRAM_SIZE);
      logged_c = logged_b;   /* the S-CPU's log is the host's, not saved */
      c->cpu_ring_count = b->cpu_ring_count;
      c->cpu_ring_first = b->cpu_ring_first;
      memcpy(c->cpu_ring, b->cpu_ring, sizeof(c->cpu_ring));
      memcpy(c->cpu_ring_on, b->cpu_ring_on, sizeof(c->cpu_ring_on));
      snprintf(what, sizeof what, "%s: state after load", label);
      check(same(b, c), what);
    }
  }
  log_cpu(c, 0x003000, 6, &logged_c, end);
  sa1_sync(c, end);
  snprintf(what, sizeof what, "%s: saved mid-transfer", label);
  check(saved, what);
  snprintf(what, sizeof what, "%s: one sync = clock-by-clock", label);
  check(same(a, b), what);
  snprintf(what, sizeof what, "%s: loaded mid-transfer = straight run", label);
  check(same(a, c), what);
  if (!same(a, c)) fprintf(stderr, "  clock %llu/%llu pc %04x/%04x dma %d io %d iram %d bw %d\n",
      (unsigned long long)a->master_clock, (unsigned long long)c->master_clock, a->cpu->pc, c->cpu->pc,
      memcmp(&a->dma, &c->dma, sizeof a->dma), memcmp(&a->io, &c->io, sizeof a->io),
      memcmp(a->iram, c->iram, 2048), memcmp(a->bwram, c->bwram, BWRAM_SIZE));
  snprintf(what, sizeof what, "%s: transfer done", label);
  check(!a->dma.active && a->io.dma_irq_flag, what);
  sa1_destroy(a); sa1_destroy(b); sa1_destroy(c);
}

/* The end interrupt wakes a WAI after the last byte. */
static void end_interrupt(void) {
  static uint8_t bwram[BWRAM_SIZE], code[128];
  static const uint8_t wai[] = {0xcb};
  size_t size = program(code, DMA_EN | SRC_I | DST_BW, wai, sizeof wai);
  /* IRQ vector $8100: STP (only the clock it starts at matters). */
  Sa1 *chip = boot(bwram, code, size);
  rom[0x100] = 0xdb;
  sa1_cpu_write(chip, 0, 0x2207, 0x00);
  sa1_cpu_write(chip, 0, 0x2208, 0x81);
  io_write_sa1(chip, 0x220a, 0x20);   /* DMA interrupt */
  chip->cpu->i = false;
  uint64_t t = 0;
  while (chip->cpu->pc < 0x8100 && t < 2000) sa1_sync(chip, ++t);
  check(chip->dma.end && !chip->dma.active, "WAI woken by the end interrupt");
  check(t > chip->dma.end, "not before the last byte");
  sa1_sync(chip, t + 100);
  check(chip->dma.kind == SA1_DMA_NONE, "a finished transfer is retired once the CPU is past it");
  sa1_destroy(chip);
}

/* A state holds machine state only (rule 5): extra_cycles is the leftover of the last instruction's bus waits (it depends on the
 * bus address the S-CPU's sync had last learned, so on the sync path), zeroed where the next instruction starts. Two chips that
 * differ only in it save the same bytes, and a load leaves it zero. */
static void leftover_not_saved(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  Sa1 *a = boot(bw_a, NULL, 0), *b = boot(bw_b, NULL, 0);
  a->extra_cycles = 0x2b9f8;
  b->extra_cycles = 0x5647e7;
  static Snapshot sa, sb;
  memset(&sa, 0, sizeof sa); memset(&sb, 0, sizeof sb);
  sa.io.func = sb.io.func = snapshot_data;
  sa1_saveload(a, &sa.io);
  sa1_saveload(b, &sb.io);
  check(sa.position == sb.position && !memcmp(sa.bytes, sb.bytes, sa.position), "states differing only in extra_cycles are equal");
  EXPECT(a->extra_cycles, 0x2b9f8, "a save leaves extra_cycles as it is");
  sa.position = 0; sa.load = true; sa.io.loading = true;
  b->extra_cycles = 9;
  sa1_saveload(b, &sa.io);
  EXPECT(b->extra_cycles, 0, "a load leaves extra_cycles zero");
  sa1_destroy(a);
  sa1_destroy(b);
}

/* The event log of an instruction stopped part-way: only a read has a value. An internal cycle's slot held what an earlier
 * instruction left there (which differs by tier, the compiled one not recording events), so a state held it. Two chips that
 * differ only in such leftovers save the same bytes. */
static void event_value_leftover(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  Sa1 *chip[2] = {boot(bw_a, NULL, 0), boot(bw_b, NULL, 0)};
  static Snapshot snap[2];
  for (int n = 0; n < 2; n++) {
    Sa1 *c = chip[n];
    memset(c->step.value, n ? 0x5a : 0x22, sizeof c->step.value);
    c->ev_index = 0; c->ev_clock = c->step.start = 0; c->ev_target = 1000000; c->ev_stopped = false; c->step.count = 0;
    for (int i = 0; i < 3; i++) EXPECT(sa1_event(c, 1, false), 0, "an internal cycle is made");
    c->step.value[1] = 0x77;   /* a read among them */
    c->step.partial = true;
    memset(&snap[n], 0, sizeof snap[n]);
    snap[n].io.func = snapshot_data;
    sa1_saveload(c, &snap[n].io);
  }
  check(snap[0].position == snap[1].position && !memcmp(snap[0].bytes, snap[1].bytes, snap[0].position),
        "states differing only in the values of internal cycles are equal");
  sa1_destroy(chip[0]);
  sa1_destroy(chip[1]);
}

int main(void) {
  fill_rom();
  leftover_not_saved();
  event_value_leftover();
  setenv("SNESRECOMP_SA1_CYCLE_CHECK", "1", 1);
  if (sa1_timing() != SA1_TIMING_ACCURATE) {
    /* The other models move a transfer at the register write. */
    static uint8_t bwram[BWRAM_SIZE];
    Sa1 *chip = boot(bwram, NULL, 0);
    start(chip, DMA_EN | SRC_I | DST_BW, 10);
    check(!chip->dma.active && chip->io.dma_irq_flag, "transfer made at once");
    sa1_destroy(chip);
    if (fails) return 1;
    printf("sa1_dma_test: PASS (%s)\n", sa1_timing() == SA1_TIMING_FAST ? "fast" : "hybrid");
    return 0;
  }
  bus_rules();
  cpu_rules();
  end_interrupt();
  static const uint8_t lda_bw[] = {0xaf, 0x00, 0x10, 0x40};
  static const uint8_t lda_iram[] = {0xad, 0x00, 0x30, 0xad, 0x01, 0x30};
  stepping(DMA_EN | SRC_I | DST_BW, lda_bw, sizeof lda_bw, "I-RAM->BW-RAM, CPU on BW-RAM");
  stepping(DMA_EN | SRC_I | DST_BW | DMA_PRIO, lda_bw, sizeof lda_bw, "I-RAM->BW-RAM, DPRIO");
  stepping(DMA_EN | SRC_BW, lda_iram, sizeof lda_iram, "BW-RAM->I-RAM, CPU on I-RAM");
  check(s_cycle_mismatches == 0, "every instruction's cycles add up");
  if (fails) return 1;
  puts("sa1_dma_test: PASS (accurate)");
  return 0;
}
