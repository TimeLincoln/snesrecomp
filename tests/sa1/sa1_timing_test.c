/* Timed SA-1 models (SNESRECOMP_SA1_TIMING=accurate or fast; run once per
 * mode). Built against sa1.c itself to see the instruction in progress. */
#define _POSIX_C_SOURCE 200112L /* setenv */
#include "../../runner/src/snes/sa1.c"
#include "../../runner/src/snes/sa1_dev.h"

#include <stdio.h>

/* sa1.c reads the savestate version (snes.c). */
uint32_t snes_saveload_get_version(void) { return 13; }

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
static void check(int condition, const char *what) {
  if (!condition) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}

enum { ROM_SIZE = 0x10000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE];

/* Mixed program at $00:8000: I-RAM and BW-RAM loads, stores and
 * read-modify-writes, indexed loops, the arithmetic unit, a call, the stack,
 * and a jump to itself at the end. */
static const uint8_t program[] = {
  0x18, 0xfb,                   /* 8000 CLC; XCE           */
  0xc2, 0x30,                   /* 8002 REP #$30           */
  0xa9, 0x34, 0x12,             /* 8004 LDA #$1234         */
  0x8d, 0x00, 0x30,             /* 8007 STA $3000          */
  0xee, 0x00, 0x30,             /* 800A INC $3000          */
  0x8f, 0x00, 0x00, 0x40,       /* 800D STA $400000        */
  0xaf, 0x00, 0x00, 0x40,       /* 8011 LDA $400000        */
  0xe2, 0x20,                   /* 8015 SEP #$20           */
  0xa2, 0x03, 0x00,             /* 8017 LDX #$0003         */
  0xbd, 0x00, 0x30,             /* 801A LDA $3000,X        */
  0x9d, 0x10, 0x30,             /* 801D STA $3010,X        */
  0xca,                         /* 8020 DEX                */
  0x10, 0xf7,                   /* 8021 BPL $801A          */
  0x20, 0x40, 0x80,             /* 8023 JSR $8040          */
  0x48, 0x68,                   /* 8026 PHA; PLA           */
  0x0e, 0x00, 0x30,             /* 8028 ASL $3000          */
  0x4c, 0x2b, 0x80,             /* 802B JMP $802B          */
};
static const uint8_t subroutine[] = {
  0xa9, 0x05,                   /* 8040 LDA #$05           */
  0x8d, 0x51, 0x22,             /* 8042 STA $2251          */
  0x9c, 0x52, 0x22,             /* 8045 STZ $2252          */
  0x8d, 0x53, 0x22,             /* 8048 STA $2253          */
  0x9c, 0x54, 0x22,             /* 804B STZ $2254          */
  0xad, 0x06, 0x23,             /* 804E LDA $2306          */
  0x8d, 0x20, 0x30,             /* 8051 STA $3020          */
  0x60,                         /* 8054 RTS                */
};

static Sa1 *boot(uint8_t *bwram, uint32_t cpu_bus_address) {
  memset(bwram, 0, BWRAM_SIZE);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, 0x00);   /* reset vector $8000 */
  sa1_cpu_write(chip, 0, 0x2204, 0x80);
  sa1_cpu_write(chip, 0, 0x2207, 0x00);   /* IRQ vector $8100 */
  sa1_cpu_write(chip, 0, 0x2208, 0x81);
  sa1_cpu_write(chip, 0, 0x2200, 0);      /* run */
  io_write_sa1(chip, 0x222a, 0xff);       /* I-RAM writable */
  io_write_sa1(chip, 0x2227, 0x80);       /* BW-RAM writable */
  sa1_set_cpu_bus_address(chip, cpu_bus_address);
  return chip;
}

static bool same(const Sa1 *a, const Sa1 *b) {
  size_t regs = offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a);
  return a->master_clock == b->master_clock && a->instructions == b->instructions &&
         a->step.partial == b->step.partial &&
         !memcmp(&a->cpu->a, &b->cpu->a, regs) &&
         !memcmp(a->iram, b->iram, sizeof(a->iram)) &&
         !memcmp(a->bwram, b->bwram, BWRAM_SIZE) &&
         a->h_counter == b->h_counter;
}

/* Running to a clock in one sync, one clock at a time (the instruction in
 * progress stopped, rewound and replayed at every clock) and across a
 * savestate taken part-way through an instruction all give the same machine;
 * and every instruction's bus and internal cycles add up to its 65816 count. */
static void stepping(uint32_t cpu_bus_address, const char *label) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE], bw_c[BWRAM_SIZE];
  const uint64_t end = 1200;
  Sa1 *a = boot(bw_a, cpu_bus_address), *b = boot(bw_b, cpu_bus_address);
  Sa1 *c = boot(bw_c, cpu_bus_address);
  sa1_sync(a, end);
  int partials = 0;
  uint64_t checks = s_cycle_checks, mismatches = s_cycle_mismatches;
  for (uint64_t t = 1; t <= end; t++) {
    sa1_sync(b, t);
    partials += b->step.partial;
    if (t == 777) {   /* a savestate wherever this clock falls */
      Snapshot s = {.io = {.func = snapshot_data}};
      /* a save does not touch execution: the loop engine, the recorded instruction and the grants are as they were */
      Sa1Loop loop_before = b->loop;
      const bool tpl_before = b->tpl_ok;
      uint64_t grants_before[8];
      memcpy(grants_before, b->grant_from, sizeof b->grant_from);
      memcpy(grants_before + 4, b->grant_until, sizeof b->grant_until);
      sa1_saveload(b, &s.io);
      check(!memcmp(&loop_before, &b->loop, sizeof loop_before) && tpl_before == b->tpl_ok &&
            !memcmp(grants_before, b->grant_from, sizeof b->grant_from) && !memcmp(grants_before + 4, b->grant_until, sizeof b->grant_until),
            "a save leaves the loop engine, the recorded instruction and the grants alone");
      s.position = 0;
      s.load = true;
      s.io.loading = true;
      /* a load drops the engine's caches: dirty ones in the target are gone after it */
      c->loop.head_valid = true; c->loop.visits = 7; c->tpl_ok = true; c->grant_from[1] = 1; c->grant_until[1] = 99;
      sa1_saveload(c, &s.io);
      check(!c->loop.head_valid && !c->loop.visits && !c->tpl_ok && !c->grant_until[1], "a load drops the loop engine, the recorded instruction and the grants");
      memcpy(c->bwram, b->bwram, BWRAM_SIZE);
      check(same(b, c), "state after load");
    }
  }
  sa1_sync(c, end);
  char what[96];
  snprintf(what, sizeof what, "%s: one sync = clock-by-clock", label);
  check(same(a, b), what);
  snprintf(what, sizeof what, "%s: loaded part-way = straight run", label);
  check(same(a, c), what);
  snprintf(what, sizeof what, "%s: cycles add up (%llu instructions)", label,
           (unsigned long long)(s_cycle_checks - checks));
  check(s_cycle_checks - checks > 40 && s_cycle_mismatches == mismatches, what);
  snprintf(what, sizeof what, "%s: syncs stopped inside instructions", label);
  check(partials > 0, what);
  check(a->cpu->pc == 0x802b, "program ran to its end");
  check(a->iram[0x20] == 25, "arithmetic unit result stored");
  check(a->iram[0] == (uint8_t)(0x35 << 1), "read-modify-writes made once");
  sa1_destroy(a); sa1_destroy(b);
}

/* Clocks one instruction takes from a fresh boot with the given first bytes. */
static uint64_t clocks_of(const uint8_t *code, size_t size, uint32_t cpu_bus_address) {
  static uint8_t bwram[BWRAM_SIZE];
  uint8_t saved[16];
  memcpy(saved, rom, size);
  memcpy(rom, code, size);
  Sa1 *chip = boot(bwram, cpu_bus_address);
  uint64_t t = 0;
  while (chip->instructions == 0) sa1_sync(chip, ++t);
  uint64_t clocks = chip->master_clock;
  sa1_destroy(chip);
  memcpy(rom, saved, size);
  return clocks;
}

/* SA-1 cycles one pass of a loop at `org` takes, once settled, while the S-CPU runs `length`-clock
 * cycles on `cpu_address` (`kind`; none logged for length 0, the S-CPU then in WRAM). The loop
 * is entered with a JMP from the boot code. */
static unsigned loop_cycles(const uint8_t *code, size_t size, uint16_t org, uint32_t cpu_address,
                            uint32_t length, Sa1CpuCycleKind kind) {
  static uint8_t bwram[BWRAM_SIZE];
  static uint8_t saved[ROM_SIZE];
  memcpy(saved, rom, ROM_SIZE);
  memset(rom, 0, ROM_SIZE);
  static const uint8_t entry[] = {0x18, 0xfb, 0xc2, 0x20, 0xe2, 0x10, 0xa2, 0xff, 0x9a, 0x4c};
  memcpy(rom, entry, sizeof entry);   /* CLC; XCE; REP #$20; SEP #$10; LDX #$FF; TXS; JMP org */
  rom[sizeof entry] = (uint8_t)org;
  rom[sizeof entry + 1] = (uint8_t)(org >> 8);
  memcpy(rom + (org - 0x8000u), code, size);
  Sa1 *chip = boot(bwram, length ? cpu_address : 0x7e0000);
  uint64_t logged = 0, t = 0, starts[8];
  unsigned n = 0;
  while (n < 8 && t < 100000) {
    if (length)
      for (; logged < t + 256; logged += length) sa1_note_cpu_cycle(chip, logged, length, cpu_address, kind);
    sa1_sync(chip, t += 2);
    const uint64_t start = chip->step.partial ? chip->step.start : chip->master_clock;
    if (chip->cpu->pc == org && (n == 0 || start != starts[n - 1])) starts[n++] = start;
  }
  sa1_destroy(chip);
  memcpy(rom, saved, ROM_SIZE);
  if (n < 8) return 0;
  /* Settled: the last passes agree (an odd period alternates, so take two). */
  return (unsigned)((starts[7] - starts[5]) / 2 / SA1_MASTER_CLOCKS_PER_CPU_CYCLE);
}

static unsigned loop_on(const uint8_t *code, size_t size, uint16_t org, uint32_t cpu_address,
                        uint32_t length) {
  return loop_cycles(code, size, org, cpu_address, length, SA1_CPU_CYCLE_BUS);
}

/* The accurate model's rules, from hardware (the SA-1 speed test's published results and
 * logic-analyzer captures of a cartridge running it). Loop lengths are in SA-1 cycles. */
static void hardware_rules(void) {
  char what[160];
#define EXPECT(got, want, ...) do { unsigned g_ = (got); snprintf(what, sizeof what, __VA_ARGS__); \
    if (g_ != (want)) { fprintf(stderr, "  got %u, want %u: ", g_, (unsigned)(want)); } check(g_ == (want), what); } while (0)
  /* ADC #$0000 x4 (16-bit), JMP back: 15 one-cycle bytes. The ROM is read a 16-bit word per
   * two cycles, ahead of use; a jump re-reads, so the JMP costs one more cycle. */
  static const uint8_t adc4[] = {0x69,0,0, 0x69,0,0, 0x69,0,0, 0x69,1,0, 0x4c,0x00,0x81};
  EXPECT(loop_on(adc4, sizeof adc4, 0x8100, 0, 0), 16, "ROM loop, S-CPU off ROM");
  /* From an odd address: the first byte waits on the word read, the rest is ahead. */
  static const uint8_t adc4_odd[] = {0x69,0,0, 0x69,0,0, 0x69,0,0, 0x69,1,0, 0x4c,0x01,0x81};
  EXPECT(loop_on(adc4_odd, sizeof adc4_odd, 0x8101, 0, 0), 17, "ROM loop at an odd address");
  /* S-CPU on ROM in 8-clock cycles: it has the ROM for the last 4 clocks of each, the SA-1 one
   * word per 8 clocks: one byte per two cycles. */
  EXPECT(loop_on(adc4, sizeof adc4, 0x8100, 0x008000, 8), 32, "ROM loop, S-CPU on ROM (8-clock cycles)");
  /* In DRAM refresh (five 8-clock cycles) with the S-CPU's address on ROM, the SA-1 has the
   * ROM only in each first half; with it on WRAM, all of it (the speed test's ROM loop with the
   * S-CPU in WRAM runs at its full 15/16 speed on hardware, refreshes and all). */
  EXPECT(loop_cycles(adc4, sizeof adc4, 0x8100, 0x008000, 40, SA1_CPU_CYCLE_REFRESH), 32,
         "ROM loop through refresh, S-CPU address on ROM");
  EXPECT(loop_cycles(adc4, sizeof adc4, 0x8100, 0x7e0000, 40, SA1_CPU_CYCLE_REFRESH), 16,
         "ROM loop through refresh, S-CPU address on WRAM");
  /* A general DMA on ROM: 8-clock slots held like the S-CPU's. */
  EXPECT(loop_cycles(adc4, sizeof adc4, 0x8100, 0x008000, 8, SA1_CPU_CYCLE_DMA), 32,
         "ROM loop, DMA reading ROM");
  /* BRA back: a taken branch reads its target during its internal cycle. */
  static const uint8_t bra[] = {0x80,0, 0x80,0, 0x80,0, 0x69,1,0, 0x80,0xf5};
  EXPECT(loop_on(bra, sizeof bra, 0x8100, 0, 0), 15, "BRA loop");
  EXPECT(loop_on(bra, sizeof bra, 0x8100, 0x008000, 8), 24, "BRA loop, S-CPU on ROM");
  /* RTS and RTL return through I-RAM pushes. */
  static const uint8_t rts[] = {0x62,0xfc,0xff, 0x69,0x01,0x00, 0x60};   /* PER *+2; ADC #1; RTS */
  EXPECT(loop_on(rts, sizeof rts, 0x8100, 0, 0), 16, "RTS loop");
  EXPECT(loop_on(rts, sizeof rts, 0x8100, 0x008000, 8), 20, "RTS loop, S-CPU on ROM");
  /* I-RAM: the S-CPU holds it for the last 4 clocks of its cycle. LDA $3000 x4 (16-bit), JMP. */
  static const uint8_t lda_iram[] = {0xad,0,0x30, 0xad,0,0x30, 0xad,0,0x30, 0xad,0,0x30, 0x4c,0x00,0x81};
  const unsigned iram_free = loop_on(lda_iram, sizeof lda_iram, 0x8100, 0, 0);
  EXPECT(iram_free, 24, "I-RAM loads, S-CPU off I-RAM");
  EXPECT(loop_on(lda_iram, sizeof lda_iram, 0x8100, 0x003000, 8), 28,
         "I-RAM loads, S-CPU on I-RAM (8-clock cycles)");
  /* BW-RAM: two SA-1 cycles in a row, free of the S-CPU's last 4 clocks. */
  static const uint8_t lda_bw[] = {0xaf,0,0,0x40, 0xaf,0,0,0x40, 0x4c,0x00,0x81};
  EXPECT(loop_on(lda_bw, sizeof lda_bw, 0x8100, 0, 0), 20, "BW-RAM loads, S-CPU off BW-RAM");
  /* Each byte waits for the first half of an S-CPU cycle: 4 cycles a byte. */
  EXPECT(loop_on(lda_bw, sizeof lda_bw, 0x8100, 0x400000, 8), 28, "BW-RAM loads, S-CPU on BW-RAM");
#undef EXPECT
}

/* The ring lookup (binary search over the logged cycles, cursors kept between lookups) answers
 * like the plain scan over the ring, for logs in order, out of order, merged DMA runs, a ring
 * that has wrapped, odd clocks, and lookups before, among and after the logged cycles. */
static uint32_t s_rand = 12345;
static uint32_t rnd(uint32_t n) {
  s_rand = s_rand * 1664525u + 1013904223u;
  return (s_rand >> 8) % n;
}

/* The S-CPU's log as the console writes it: an instruction's cycles as it runs (one in a while after
 * a DRAM refresh), then, when a halt (HDMA) was placed inside the instruction after one of its cycles,
 * the halt and its slots, and the cycle that comes next. `model` is the log worked out here from the
 * same events: the cycles after a halt come after it, the halt's slots in the gap, the next cycle
 * where the clock stands, before a halt that begins after it. */
typedef struct { uint64_t start, end; uint8_t kind, memory; } ModelCycle;
#define note(...) sa1_note_cpu_cycle(__VA_ARGS__)
static ModelCycle model[4096];
static unsigned model_count;

static bool model_holds(const Sa1 *chip, int memory, uint64_t t0, uint64_t t1) {
  /* the plain scan of the model, as the log's lookup is defined (sa1.c: cpu_holds_scan) */
  const unsigned n = model_count, oldest = chip->cpu_ring_first;
  bool logged = false;
  const ModelCycle *latest = NULL;
  for (unsigned i = n; i > oldest; --i) {
    const ModelCycle *m = &model[i - 1];
    if (m->kind == SA1_CPU_CYCLE_BUS && (!latest || m->end > latest->end)) latest = m;
    if (m->end + SA1_CPU_RING_REACH < t0) break;
    if (m->start >= t1 || m->end <= t0) continue;
    logged = true;
    Sa1CpuCycle c = {.start = m->start, .end = m->end, .length = (uint32_t)(m->end - m->start),
                     .kind = m->kind, .memory = m->memory};
    if (cycle_holds(&c, memory, t0, t1)) return true;
  }
  if (logged) return false;
  Sa1CpuCycle l;
  if (latest) l = (Sa1CpuCycle){.start = latest->start, .end = latest->end, .length = (uint32_t)(latest->end - latest->start),
                                .kind = latest->kind, .memory = latest->memory};
  return cpu_holds_unlogged(chip, memory, t0, t1, latest ? &l : NULL);
}

static void ring_lookup(void) {
  static const uint32_t lengths[] = {6, 8, 12};
  static const uint32_t addresses[] = {0x7e0000, 0x008000, 0x003000, 0x400000, 0xc00000, 0x006000};
  uint64_t checks = 0, mismatches = 0, halts = 0, order_faults = 0;
  for (int scenario = 0; scenario < 30; scenario++) {
    static uint8_t bwram[BWRAM_SIZE];
    Sa1 *chip = boot(bwram, addresses[rnd(6)]);
    const bool few = scenario % 3 == 2;   /* the S-CPU stays off I-RAM and BW-RAM */
    const unsigned wrap = scenario % 2 ? 150 : 600;   /* instructions: 600 wraps the ring */
    uint64_t clock = rnd(2) ? 0 : 1000;
    model_count = 0;
    note(chip, clock, 6, 0x7e0000, SA1_CPU_CYCLE_NEXT);
    for (unsigned insn = 0; insn < wrap; insn++) {
      /* the instruction: 1-4 cycles from `clock`; its first replaces the NEXT cycle */
      const unsigned cycles = 1 + rnd(4), halt_after = rnd(4) == 0 ? rnd(cycles) : cycles;
      uint64_t at = clock, halt_at = 0;
      uint32_t halt_len = 0;
      if (model_count && model[model_count - 1].start >= clock) model_count--;   /* the NEXT cycle goes */
      /* The cycles are published in time order as they are made: a halt that comes after cycle `halt_after` is published
       * (with its stretches) before the cycles that follow it, which start after it. Nothing already published moves. */
      const unsigned slots = 1 + rnd(4);
      for (unsigned k = 0; k < cycles; k++) {
        const uint32_t length = lengths[rnd(3)];
        const uint32_t address = addresses[few ? (unsigned[]){0, 1, 4}[rnd(3)] : rnd(6)];
        note(chip, at, length, address, SA1_CPU_CYCLE_BUS);
        model[model_count++] = (ModelCycle){at, at + length, SA1_CPU_CYCLE_BUS, (uint8_t)cpu_memory(address)};
        at += length;
        if (k == halt_after) {   /* the halt takes the bus after this cycle */
          halt_at = at;
          halt_len = 18 + 8 * slots + (uint32_t)rnd(7);
          halts++;
          note(chip, halt_at, halt_len, 0, SA1_CPU_CYCLE_HALT);
          for (unsigned m = 0; m < slots; m++) note(chip, halt_at + 12 + 8 * m, 8, 0x400000, SA1_CPU_CYCLE_DMA);
          /* the slots on one memory make one entry */
          model[model_count++] = (ModelCycle){halt_at + 12, halt_at + 12 + 8 * slots, SA1_CPU_CYCLE_DMA,
                                              (uint8_t)cpu_memory(0x400000)};
          at += halt_len;
        }
      }
      const uint32_t next_length = lengths[rnd(3)];
      note(chip, at, next_length, 0x7e0000, SA1_CPU_CYCLE_NEXT);
      model[model_count++] = (ModelCycle){at, at + next_length, SA1_CPU_CYCLE_BUS, (uint8_t)cpu_memory(0x7e0000)};
      clock = at;
      /* the log is the model's: same cycles in the same order (the model keeps `kind` as the log does) */
      {
        const unsigned n = model_count, oldest = chip->cpu_ring_first;
        if (chip->cpu_ring_count != n) { if (!order_faults) fprintf(stderr, "count %u vs model %u insn %u scenario %d\n", chip->cpu_ring_count, n, insn, scenario); order_faults++; }
        else
          for (unsigned i = oldest; i < n; i++) {
            const Sa1CpuCycle *c = &chip->cpu_ring[i % SA1_CPU_RING];
            if (c->start != model[i].start || c->end != model[i].end || c->kind != model[i].kind) { if (!order_faults) fprintf(stderr, "cycle %u: log %llu-%llu k%d vs model %llu-%llu k%d (n=%u insn %u sc %d)\n", i, (unsigned long long)c->start, (unsigned long long)c->end, c->kind, (unsigned long long)model[i].start, (unsigned long long)model[i].end, model[i].kind, n, insn, scenario); order_faults++; break; }
            if (i > oldest && chip->cpu_ring[(i - 1) % SA1_CPU_RING].end > c->start) order_faults++;
          }
      }
      {   /* the per-memory counts the lookup's filter uses */
        uint32_t on[4] = {0, 0, 0, 0};
        for (unsigned i = chip->cpu_ring_first; i < chip->cpu_ring_count; i++)
          on[chip->cpu_ring[i % SA1_CPU_RING].memory]++;
        for (int m = 0; m < 4; m++) if (on[m] != chip->cpu_ring_on[m]) order_faults++;
      }
      for (int q = 0; q < 8; q++) {
        const uint64_t from = clock > 900 ? clock - 900 : 0;
        const uint64_t t0 = from + rnd((uint32_t)(clock - from) + 40) + (rnd(4) ? 0 : rnd(900));
        const uint64_t step = rnd(5) ? 2 : 1 + rnd(40);
        const int memory = 1 + (int)rnd(3);
        checks++;
        const bool want = model_holds(chip, memory, t0, t0 + step);
        if (cpu_holds(chip, memory, t0, t0 + step) != want) mismatches++;
        if (cpu_holds_scan(chip, memory, t0, t0 + step) != want) mismatches++;
      }
    }
    sa1_destroy(chip);
  }
  char what[96];
  snprintf(what, sizeof what, "log lookup = model scan (%llu lookups, %llu halts)", (unsigned long long)checks,
           (unsigned long long)halts);
  check(mismatches == 0 && checks > 20000 && halts > 1000, what);
  check(order_faults == 0, "the log is in time order, one cycle at a time, as the instructions and halts give it");
}

/* A WAI: the S-CPU idles in 6-clock cycles on the address of its last cycle, from the end of the
 * instruction's own cycles until its wake; one open entry, closed at the wake. The lookups inside
 * are answered from it, not from the predicted next fetch or the latest cycle repeated. */
static void idle_wait(void) {
  static uint8_t bwram[BWRAM_SIZE];
  Sa1 *chip = boot(bwram, 0x7e0000);
  note(chip, 1000, 8, 0x008000, SA1_CPU_CYCLE_BUS);          /* WAI's opcode fetch, on ROM */
  note(chip, 1008, 6, 0x008000, SA1_CPU_CYCLE_BUS);          /* its two internal cycles */
  note(chip, 1014, 6, 0x008000, SA1_CPU_CYCLE_BUS);
  note(chip, 1020, 8, 0x7e0000, SA1_CPU_CYCLE_NEXT);         /* the next fetch as predicted: WRAM */
  note(chip, 1020, 6, 0, SA1_CPU_CYCLE_IDLE);
  check(chip->cpu_ring_count == 3, "the wait takes the predicted next fetch out of the log");
  /* ROM: the S-CPU holds the last 2 clocks of each 6-clock cycle (1020 + 6k) */
  check(cpu_holds(chip, SA1_MEM_ROM, 1024, 1026) && !cpu_holds(chip, SA1_MEM_ROM, 1020, 1024), "wait: ROM held in each cycle's last 2 clocks");
  check(cpu_holds(chip, SA1_MEM_ROM, 1020 + 6 * 500 + 4, 1020 + 6 * 500 + 6), "wait: open, far from its start");
  check(!cpu_holds(chip, SA1_MEM_ROM, 1020 + 6 * 500, 1020 + 6 * 500 + 4), "wait: ROM free in the first 4 clocks");
  check(!cpu_holds(chip, SA1_MEM_IRAM, 1030, 1050) && !cpu_holds(chip, SA1_MEM_BWRAM, 1030, 1050), "wait: other memories free");
  /* HDMA in the wait: its slots are logged, and win inside their clocks */
  note(chip, 1100, 8, 0x400000, SA1_CPU_CYCLE_DMA);
  check(cpu_holds(chip, SA1_MEM_BWRAM, 1104, 1108) && !cpu_holds(chip, SA1_MEM_ROM, 1104, 1108), "wait: a DMA slot inside it holds its memory");
  check(cpu_holds(chip, SA1_MEM_ROM, 1132, 1134), "wait: ROM held again after the slot");
  note(chip, 1200, 0, 0, SA1_CPU_CYCLE_IDLE_END);
  check(chip->idle_count == 1 && !chip->idle[0].open && chip->idle[0].end == 1200, "the wake closes the entry");
  uint64_t mismatches = 0;
  for (int q = 0; q < 4000; q++) {
    const uint64_t t0 = 990 + rnd(300), step = rnd(3) ? 2 : 1 + rnd(30);
    const int memory = 1 + (int)rnd(3);
    if (cpu_holds(chip, memory, t0, t0 + step) != cpu_holds_scan(chip, memory, t0, t0 + step)) mismatches++;
  }
  check(mismatches == 0, "wait: lookup = scan");
  /* a BUS cycle that follows a wait never closed ends it */
  note(chip, 3000, 6, 0, SA1_CPU_CYCLE_IDLE);
  check(chip->idle[1].open, "second wait open");
  note(chip, 3100, 8, 0x7e0000, SA1_CPU_CYCLE_BUS);
  check(!chip->idle[1].open && chip->idle[1].end == 3100, "the S-CPU running again closes the wait");
  sa1_destroy(chip);
}

/* A general DMA ($420B): the opcode fetch after the write runs before the DMA, and the CPU clock charges it
 * after the halt, so the interpreter logs it, predicted and then for real, before the DMA's slots that
 * were logged first; the log stays in order with no cycle inside the run. */
static void dma_fetch_order(void) {
  static uint8_t bwram[BWRAM_SIZE];
  Sa1 *chip = boot(bwram, 0x7e0000);
  note(chip, 1000, 6, 0x00420b, SA1_CPU_CYCLE_BUS);                      /* the write */
  note(chip, 1012, 8, 0x008000, SA1_CPU_CYCLE_NEXT);                     /* the predicted fetch, published first (in order) */
  note(chip, 1020, 536, 0, SA1_CPU_CYCLE_HALT);                          /* halt from the end of the fetch + tail */
  for (int k = 0; k < 4; k++) note(chip, 1032 + 8 * k, 8, 0xc00000 + k, SA1_CPU_CYCLE_DMA);
  check(chip->cpu_ring_count == 3 && chip->cpu_ring[2 % SA1_CPU_RING].kind == SA1_CPU_CYCLE_DMA, "the predicted fetch goes in before the DMA run");
  note(chip, 1012, 8, 0x008000, SA1_CPU_CYCLE_BUS);                      /* the instruction's own first cycle */
  check(chip->cpu_ring_count == 3, "the first cycle replaces the predicted fetch that lies before the run");
  note(chip, 1556, 8, 0x008001, SA1_CPU_CYCLE_BUS);                      /* the second cycle, after the DMA */
  uint64_t overlaps = 0;
  for (uint32_t i = 1; i < chip->cpu_ring_count; i++)
    if (chip->cpu_ring[(i - 1) % SA1_CPU_RING].end > chip->cpu_ring[i % SA1_CPU_RING].start) overlaps++;
  check(overlaps == 0 && chip->cpu_ring_count == 4, "no cycle overlaps the DMA run");
  check(chip->cpu_ring[1].start == 1012 && chip->cpu_ring[2].start == 1032 && chip->cpu_ring[2].end == 1064, "fetch, run, second cycle in order");
  check(cpu_holds(chip, SA1_MEM_ROM, 1016, 1018) && cpu_holds(chip, SA1_MEM_ROM, 1036, 1038) && !cpu_holds(chip, SA1_MEM_ROM, 1032, 1036), "lookups on both");
  sa1_destroy(chip);
}

/* A state load a frame back (rewind) or a reset restarts the log (cpu_log_restart -> sa1_cpu_log_reset): the ring, the idle spans and
 * the predicted fetch go, and what is appended after equals a fresh log from that clock. Nothing is inferred from the clocks. */
static void log_restart(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  Sa1 *a = boot(bw_a, 0x7e0000), *b = boot(bw_b, 0x7e0000);
  uint64_t t = 400000;
  for (int i = 0; i < 50; i++, t += 8) note(a, t, 8, 0x008000 + i, SA1_CPU_CYCLE_BUS);
  note(a, t, 8, 0x008100, SA1_CPU_CYCLE_NEXT);
  note(a, t + 8, 6, 0, SA1_CPU_CYCLE_IDLE);
  sa1_cpu_log_reset(a);
  check(a->cpu_ring_count == 0 && a->idle_count == 0 && !a->has_predicted, "restart: ring, idle spans and prediction are gone");
  const uint64_t back = 400000 - 357368;   /* one frame back */
  uint64_t u = back;
  for (int i = 0; i < 40; i++, u += 8) { note(a, u, 8, 0x00a000 + i, SA1_CPU_CYCLE_BUS); note(b, u, 8, 0x00a000 + i, SA1_CPU_CYCLE_BUS); }
  bool same = a->cpu_ring_count == b->cpu_ring_count;
  for (uint32_t i = 0; same && i < a->cpu_ring_count; i++)
    same = a->cpu_ring[i % SA1_CPU_RING].start == b->cpu_ring[i % SA1_CPU_RING].start &&
           a->cpu_ring[i % SA1_CPU_RING].end == b->cpu_ring[i % SA1_CPU_RING].end;
  check(same && a->cpu_ring_count == 40, "after a restart the ring equals a fresh run from that clock");
  sa1_destroy(a); sa1_destroy(b);
}

/* The S-CPU's cycles as the interpreter logs them: `count` contiguous 6-clock BUS cycles on `address` from `*at`. */
static void log_cycles(Sa1 *chip, uint64_t *at, int count, uint32_t address) {
  for (int i = 0; i < count; i++, *at += 6) sa1_note_cpu_cycle(chip, *at, 6, address, SA1_CPU_CYCLE_BUS);
}

/* Lazy catch-up: while the S-CPU runs on logged cycles its syncs only record the clock; the SA-1 runs when the S-CPU
 * reads or writes what the SA-1 can change, reads its IRQ line (enabled), or the log would wrap; at a hole in the log or
 * in a wait it runs at once. Each case is held against a twin that syncs at every call. */
static void lazy_sync(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  char what[96];
  for (int scene = 0; scene < 7; scene++) {
    Sa1 *lazy = boot(bw_a, 0x808000), *twin = boot(bw_b, 0x808000);
    twin->eager = true;
    uint64_t at = 0;
    log_cycles(lazy, &at, 200, 0x808000);
    uint64_t at2 = 0;
    log_cycles(twin, &at2, 200, 0x808000);
    sa1_sync_at(lazy, 20, 0x808000); sa1_sync_at(twin, 20, 0x808000);   /* the log's start is a hole: this one runs at once */
    const uint64_t before = lazy->master_clock;
    for (uint64_t t = 60; t < 1100; t += 60) { sa1_sync_at(lazy, t, 0x808000); sa1_sync_at(twin, t, 0x808000); }
    snprintf(what, sizeof what, "scene %d: syncs inside the log are left (SA-1 at %llu)", scene, (unsigned long long)lazy->master_clock);
    check(lazy->deferred && lazy->master_clock == before && twin->master_clock > 800, what);
    check(!twin->deferred, "twin never defers");
    switch (scene) {
    case 0: sa1_cpu_read(lazy, 0, 0x8000, 0xff); sa1_cpu_read(twin, 0, 0x8000, 0xff);
            check(lazy->deferred, "a ROM read leaves the SA-1 behind"); break;
    case 1: check(sa1_cpu_read(lazy, 0, 0x2300, 0xff) == sa1_cpu_read(twin, 0, 0x2300, 0xff), "register read equal");
            check(!lazy->deferred, "a register read catches up"); break;
    case 2: check(sa1_cpu_read(lazy, 0, 0x3000, 0xff) == sa1_cpu_read(twin, 0, 0x3000, 0xff) && !lazy->deferred, "an I-RAM read catches up"); break;
    case 3: sa1_cpu_write(lazy, 0, 0x3010, 0x5a); sa1_cpu_write(twin, 0, 0x3010, 0x5a);
            check(!lazy->deferred, "an I-RAM write catches up"); break;
    case 4: check(sa1_cpu_read(lazy, 0x40, 0x0000, 0xff) == sa1_cpu_read(twin, 0x40, 0x0000, 0xff) && !lazy->deferred, "a BW-RAM read catches up"); break;
    case 5: /* the IRQ line is only looked at while it can be up */
            check(!sa1_cpu_irq_pending(lazy) && lazy->deferred, "IRQ line with both enables off: no catch-up");
            lazy->io.cpu_irq_enable = twin->io.cpu_irq_enable = true;
            (void)sa1_cpu_irq_pending(lazy);
            check(!lazy->deferred, "IRQ line with its enable on catches up");
            check(sa1_cpu_irq_pending(lazy) == sa1_cpu_irq_pending(twin), "IRQ line equal"); break;
    case 6: { /* the hole after a wait: the sync after it runs at once, the way a twin that synced at every call saw it */
            sa1_note_cpu_cycle(lazy, 1200, 6, 0x808000, SA1_CPU_CYCLE_IDLE); sa1_note_cpu_cycle(twin, 1200, 6, 0x808000, SA1_CPU_CYCLE_IDLE);
            uint64_t gap_at = 1500, gap_at2 = 1500;
            log_cycles(lazy, &gap_at, 40, 0x808000); log_cycles(twin, &gap_at2, 40, 0x808000);
            sa1_sync_at(lazy, 1600, 0x7e0000); sa1_sync_at(twin, 1600, 0x7e0000);
            check(!lazy->deferred && lazy->gap_pending == twin->gap_pending, "a sync after a hole in the log runs at once");
            sa1_sync_at(lazy, 1700, 0x7e0000); sa1_sync_at(twin, 1700, 0x7e0000);
            check(!lazy->deferred || lazy->master_clock > 1500, "calls stay eager until the SA-1 is past the hole"); break; }
    }
    sa1_catch_up(lazy);
    snprintf(what, sizeof what, "scene %d: lazy = every-call sync", scene);
    check(same(lazy, twin), what);
    sa1_destroy(lazy); sa1_destroy(twin);
  }
  /* J7: a gap in a running log (no wait, no boot) is no longer noted: DMA/HDMA set-up, tail, halt and refresh are stretches in
   * the log, so a hole there would be a missing stretch, and it does not hold the calls eager */
  {
    Sa1 *lazy = boot(bw_a, 0x808000);
    uint64_t at = 0, later = 1500;
    log_cycles(lazy, &at, 200, 0x808000);
    sa1_sync_at(lazy, 20, 0x808000);
    log_cycles(lazy, &later, 40, 0x808000);
    check(!lazy->gap_pending, "a hole inside a running log is not noted");
    sa1_sync_at(lazy, 1600, 0x7e0000);
    check(lazy->deferred, "a sync inside the log after such a hole is left");
    sa1_destroy(lazy);
  }
  /* the log would wrap: the SA-1 is caught up first, and ends where the twin does */
  {
    Sa1 *lazy = boot(bw_a, 0x808000), *twin = boot(bw_b, 0x808000);
    twin->eager = true;
    uint64_t a = 0, b = 0;
    for (int i = 0; i < 6; i++) {
      log_cycles(lazy, &a, 300, 0x808000); log_cycles(twin, &b, 300, 0x808000);
      sa1_sync_at(lazy, a, 0x808000); sa1_sync_at(twin, b, 0x808000);
    }
    check(lazy->master_clock > 4000 && lazy->cpu_ring_count - lazy->cpu_ring_first <= SA1_CPU_RING, "the log wrapped with the SA-1 caught up first");
    sa1_catch_up(lazy);
    check(same(lazy, twin), "after a wrap: lazy = every-call sync");
    sa1_destroy(lazy); sa1_destroy(twin);
  }
}


static Sa1 *boot_at(uint8_t *bwram, uint32_t cpu_bus_address, uint16_t vector);

/* One S-CPU instruction as the interpreter logs it: the next fetch is predicted and the sync call of the boundary comes;
 * then the instruction's own cycles. `stall` clocks pass before its first cycle (a refresh or DMA), so the prediction
 * is wrong; 0 repeats it. */
static void scpu_instruction(Sa1 *chip, uint64_t *at, uint32_t pc, uint64_t stall) {
  note(chip, *at, 8, pc, SA1_CPU_CYCLE_NEXT);
  sa1_sync_at(chip, *at, pc);
  *at += stall;
  note(chip, *at, 8, pc, SA1_CPU_CYCLE_BUS);
  *at += 8;
  note(chip, *at, 6, 0x7e0000 + (pc & 0xff), SA1_CPU_CYCLE_BUS);
  *at += 6;
}

/* The sync call at an instruction boundary has the predicted next fetch at the end of the log. It is left (the SA-1 not
 * run) while the next instruction repeats the prediction; when it does not, the SA-1 is run first, on the log as the call
 * had it. Every point where the chip is looked at (a read, the IRQ line) gives what a twin that runs at every call gives. */
static void lazy_boundary(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  char what[112];
  memset(rom + 0x900, 0xea, 100);                                                       /* 8900: 100 NOPs, then raise the S-CPU's IRQ */
  static const uint8_t raise[] = {0xa9, 0x80, 0x8d, 0x09, 0x22, 0x4c, 0x69, 0x89};
  memcpy(rom + 0x964, raise, sizeof raise);
  for (int scene = 0; scene < 5; scene++) {
    const uint16_t vector = scene >= 3 ? 0x8900 : 0x8000;
    Sa1 *lazy = boot_at(bw_a, 0x808000, vector), *twin = boot_at(bw_b, 0x808000, vector);
    if (scene >= 3) lazy->io.cpu_irq_enable = twin->io.cpu_irq_enable = true;
    twin->eager = true;
    uint64_t at = 0, at2 = 0;
    log_cycles(lazy, &at, 20, 0x808000); log_cycles(twin, &at2, 20, 0x808000);
    sa1_sync_at(lazy, 20, 0x808000); sa1_sync_at(twin, 20, 0x808000);
    const uint64_t before = lazy->master_clock;
    int line_low = 0, line_high = 0;
    for (int i = 0; i < 60; i++) {
      /* scene 1: a refresh-sized stall before the first cycle of every 7th instruction (the prediction stays in the log as
       * a cycle, the next one comes after it); scene 2: a short one at the 40th (the prediction is dropped) */
      const uint64_t stall = scene == 1 && i % 7 == 6 ? 40 : scene == 2 && i == 40 ? 4 : 0;
      scpu_instruction(lazy, &at, 0x808000 + 4 * i, stall);
      scpu_instruction(twin, &at2, 0x808000 + 4 * i, stall);
      if (scene >= 3) {
        const bool a = sa1_cpu_irq_pending(lazy), b = sa1_cpu_irq_pending(twin);
        if (a != b) { snprintf(what, sizeof what, "scene %d: IRQ line differs at instruction %d", scene, i); check(0, what); }
        if (a) line_high++; else line_low++;
      } else if (scene == 0 && i == 30) {
        snprintf(what, sizeof what, "scene 0: boundary calls over repeated predictions are left (SA-1 at %llu, twin %llu)", (unsigned long long)lazy->master_clock, (unsigned long long)twin->master_clock);
        check(lazy->deferred && lazy->master_clock == before && twin->master_clock > before + 100, what);
      }
      if (scene == 2 && i == 40) {   /* the wrong prediction: the SA-1 was brought to the call before the prediction went */
        check(!lazy->deferred && same(lazy, twin), "a prediction that is not repeated: the SA-1 is run to the call, as the twin ran it");
      }
    }
    if (scene >= 3) {
      snprintf(what, sizeof what, "scene %d: the IRQ line goes up during the run (low %d, high %d)", scene, line_low, line_high);
      check(line_low > 0 && line_high > 0, what);
    }
    if (scene == 4) {   /* a later read sees the entry as it became */
      check(sa1_cpu_read(lazy, 0, 0x2301, 0xff) == sa1_cpu_read(twin, 0, 0x2301, 0xff), "scene 4: register read after the run equal");
    }
    if (scene == 0) {   /* the margin: a call that close to the end of the log runs at once, one SA1_LAZY_MARGIN before it is left */
      const uint64_t end = lazy->cpu_ring[(lazy->cpu_ring_count - 1) % SA1_CPU_RING].end;
      sa1_sync_at(lazy, end - SA1_LAZY_MARGIN, 0x808000); sa1_sync_at(twin, end - SA1_LAZY_MARGIN, 0x808000);
      check(lazy->deferred, "a call a margin before the end of the log is left");
      sa1_sync_at(lazy, end - SA1_LAZY_MARGIN + 2, 0x808000); sa1_sync_at(twin, end - SA1_LAZY_MARGIN + 2, 0x808000);
      check(!lazy->deferred && same(lazy, twin), "a call closer to the end of the log runs at once, as the twin does");
      check(sa1_cpu_read(lazy, 0, 0x3000, 0xff) == sa1_cpu_read(twin, 0, 0x3000, 0xff) && !lazy->deferred, "scene 0: an I-RAM read catches up");
    }
    sa1_catch_up(lazy);
    snprintf(what, sizeof what, "scene %d: boundary calls, lazy = every-call sync (SA-1 clock %llu)", scene, (unsigned long long)lazy->master_clock);
    check(same(lazy, twin), what);
    sa1_destroy(lazy); sa1_destroy(twin);
  }
}

/* ---- Wait-loop skip: a run with the detector against a twin that never skips ---------------------------------------- */

static bool same_deep(const Sa1 *a, const Sa1 *b) {
  return same(a, b) && a->v_counter == b->v_counter && !memcmp(&a->io, &b->io, sizeof a->io) &&
         !memcmp(&a->fetch, &b->fetch, sizeof a->fetch) && a->step.pending == b->step.pending &&
         a->step.pending_polled == b->step.pending_polled && a->open_bus == b->open_bus &&
         a->interrupt_vector_kind == b->interrupt_vector_kind && a->sync_clock == b->sync_clock;
}

static Sa1 *boot_at(uint8_t *bwram, uint32_t cpu_bus_address, uint16_t vector) {
  memset(bwram, 0, BWRAM_SIZE);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, (uint8_t)vector);
  sa1_cpu_write(chip, 0, 0x2204, (uint8_t)(vector >> 8));
  sa1_cpu_write(chip, 0, 0x2207, 0x00);   /* IRQ vector $8100 */
  sa1_cpu_write(chip, 0, 0x2208, 0x81);
  sa1_cpu_write(chip, 0, 0x2200, 0);
  sa1_cpu_write(chip, 0, 0x2229, 0xff);   /* I-RAM writable by the S-CPU */
  io_write_sa1(chip, 0x222a, 0xff);
  io_write_sa1(chip, 0x2227, 0x80);
  sa1_set_cpu_bus_address(chip, cpu_bus_address);
  return chip;
}

/* The S-CPU's log: contiguous 6-clock cycles on ROM (`irregular`: cycles of 6 and 8 clocks at random; `wait`: a WAI on
 * ROM from clock 600, open) up to `end`. */
static bool s_replay_only;    /* the skip run in a scene replays iterations only (no closed form) */
static uint64_t s_touch_at;   /* env 6, 7, 9: where the S-CPU touches ROM (a cycle, a DMA's slots) */
static void loop_log(Sa1 *chip, uint64_t end, int env) {
  uint64_t at = 0;
  if (env >= 4) {   /* the S-CPU runs: on WRAM (4), on BW-RAM (5), on WRAM but for a cycle on ROM (6) or a DMA from ROM (7) at s_touch_at, or with a 40-clock hole there (8) */
    while (at < end) {
      uint32_t address = env == 5 ? 0x400000 : env == 9 ? 0x008000 : 0x7e0000, len = 6;
      Sa1CpuCycleKind kind = SA1_CPU_CYCLE_BUS;
      if (env == 9 && at >= s_touch_at && at < s_touch_at + 6) { note(chip, at, 40, 0x002100, SA1_CPU_CYCLE_DMA); at += 40; continue; }   /* a DMA's set-up: the bus is held, nothing on a shared memory */
      if (env == 10) { address = at % 48 < 24 ? 0x008000 : 0x7e0000; }   /* the S-CPU on ROM for four cycles, then away for four (busy edges) */
      if (env == 8 && at >= s_touch_at && at < s_touch_at + 6) { at += 40; continue; }   /* a hole: unlogged clocks, answered by the bus address (ROM) */
      if (env >= 6 && env < 8 && at >= s_touch_at && at < s_touch_at + 6) { address = 0x008000; if (env == 7) len = 64, kind = SA1_CPU_CYCLE_DMA; }
      note(chip, at, len, address, kind);
      at += len;
    }
    return;
  }
  if (env == 1 || env == 3) {
    const uint32_t address = env == 1 ? 0x008000 : 0x7e0000;   /* the wait is on ROM (shared) or on WRAM (nothing the SA-1 shares) */
    for (; at < 600; at += 6) note(chip, at, 6, address, SA1_CPU_CYCLE_BUS);
    note(chip, at, 6, 0, SA1_CPU_CYCLE_IDLE);
    return;
  }
  while (at < end) {
    const uint32_t len = env == 2 ? (rnd(3) ? 6u : 8u) : 6u;
    note(chip, at, len, 0x008000, SA1_CPU_CYCLE_BUS);
    at += len;
  }
}

/* Loop `kind` (0: poll a flag; 1: poll and store; 2: poll with interrupts on) on a log `env`, run in syncs of uneven
 * steps to `end`; at `when` the S-CPU does `act` (0 nothing, 1 sets the polled byte, 2 requests an IRQ, 3 sets a timer
 * that matches). Returns the chip. */
typedef struct { uint64_t instructions, cycles, insns_total, cycles_total, page_cycles; } Tally;
static Sa1 *loop_scene(uint8_t *bwram, int kind, int env, bool skip, uint64_t when, int act, uint64_t end, Tally *tally) {
  static const uint16_t entry[] = {0x8200, 0x8300, 0x8400, 0x8500, 0x8600, 0x8700, 0x0000};
  Sa1 *chip = boot_at(bwram, 0x008000, entry[kind]);
  if (kind == 6) { static const uint8_t poll_iram[] = {0xa5, 0x10, 0xf0, 0xfc, 0x4c, 0x04, 0x00}; memcpy(chip->iram, poll_iram, sizeof poll_iram); }   /* the poll in I-RAM */
  chip->noskip = !skip;
  chip->noclosed = skip && s_replay_only;
  chip->eager = true;
  const Tally before = {interp816_domain_insns(INTERP816_DOMAIN_SA1), interp816_domain_cycles(INTERP816_DOMAIN_SA1),
                        interp816_insns_total(), interp816_cycles_total(), interp816_page_cycles(0x82) + interp816_page_cycles(0x83) + interp816_page_cycles(0x84)};
  s_rand = 777;
  loop_log(chip, end + 400, env);
  if (act == 2) io_write_sa1(chip, 0x220a, 0x80);              /* SA-1 IRQ enable (the SA-1's own register) */
  if (act == 3) {
    if (kind != 4) io_write_sa1(chip, 0x220a, 0x40);           /* timer IRQ enable (kind 4 polls the flag instead) */
    io_write_sa1(chip, 0x2212, (uint8_t)((when - 1364) / 4));  /* H and V target: line 1, so the match is at clock `when` */
    io_write_sa1(chip, 0x2213, 0);
    io_write_sa1(chip, 0x2214, 1);
    io_write_sa1(chip, 0x2215, 0);
    io_write_sa1(chip, 0x2210, 3);
  }
  bool done = !act || act == 3;   /* the timer matches by itself */
  uint64_t t = 0;
  while (t < end) {
    t += 97 + (t % 7) * 61;
    if (!done && t >= when) {
      sa1_sync(chip, when);
      if (act == 1) sa1_cpu_write(chip, 0, 0x3010, 1);
      if (act == 2) sa1_cpu_write(chip, 0, 0x2200, 0x80);           /* request an IRQ */
      done = true;
      t = when;
    }
    sa1_sync(chip, t < end ? t : end);
  }
  tally->instructions = interp816_domain_insns(INTERP816_DOMAIN_SA1) - before.instructions;
  tally->cycles = interp816_domain_cycles(INTERP816_DOMAIN_SA1) - before.cycles;
  tally->insns_total = interp816_insns_total() - before.insns_total;
  tally->cycles_total = interp816_cycles_total() - before.cycles_total;
  tally->page_cycles = interp816_page_cycles(0x82) + interp816_page_cycles(0x83) + interp816_page_cycles(0x84) - before.page_cycles;
  return chip;
}

/* the loop's bytes: from `entry_of` to `loop_end` */
static uint16_t entry_of(int kind) { return kind == 0 ? 0x8200 : kind == 1 ? 0x8300 : kind == 2 ? 0x8401 : kind == 3 ? 0x8501 : 0x8600; }
static uint16_t loop_end(int kind) { return kind == 0 ? 0x8203 : kind == 1 ? 0x8305 : kind == 2 ? 0x8404 : kind == 3 ? 0x8504 : 0x8606; }

static void wait_loop_skip(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  char what[160];
  struct { int kind, env, act; uint64_t when; int skips; const char *name; } scenes[] = {
    {0, 0, 0, 0, 1,  "flag poll on contiguous log, runs on"},
    {0, 1, 0, 0, 1,  "flag poll in an S-CPU wait on ROM"},
    {0, 3, 0, 0, 1,  "flag poll in an S-CPU wait on WRAM"},
    {0, 2, 0, 0, -1, "flag poll on an irregular log"},   /* the fast model has no waits: skipped; else only where the log repeats */
    {1, 0, 0, 0, 0,  "a loop that stores is not skipped"},
    {1, 1, 0, 0, 0,  "a loop that stores in a wait is not skipped"},
    {2, 0, 0, 0, 1,  "flag poll with interrupts on"},
    {3, 0, 0, 0, 1,  "flag poll from an odd address"},
    {3, 1, 0, 0, 1,  "flag poll from an odd address in an S-CPU wait"},
    {4, 0, 0, 0, 1,  "register poll"},
    {5, 0, 0, 0, 1,  "branch to the next word"},
    {5, 1, 0, 0, 1,  "branch to the next word in an S-CPU wait"},
    {0, 4, 0, 0, 1,  "ROM loop, S-CPU running on WRAM"},
    {0, 5, 0, 0, 1,  "ROM loop, S-CPU running on BW-RAM"},
    {6, 4, 0, 0, 1,  "I-RAM loop, S-CPU running on WRAM"},
    {6, 5, 0, 0, 1,  "I-RAM loop, S-CPU running on BW-RAM"},
    {5, 5, 0, 0, 1,  "branch to the next word, S-CPU running on BW-RAM"},
  };
  for (unsigned i = 0; i < sizeof scenes / sizeof scenes[0]; i++) {
    Tally ta, tb;
    Sa1 *a = loop_scene(bw_a, scenes[i].kind, scenes[i].env, false, scenes[i].when, scenes[i].act, 5000, &ta);
    Sa1 *b = loop_scene(bw_b, scenes[i].kind, scenes[i].env, true, scenes[i].when, scenes[i].act, 5000, &tb);
    snprintf(what, sizeof what, "loop skip, %s: equal to the twin (clock %llu/%llu, %llu/%llu instructions)", scenes[i].name,
             (unsigned long long)a->master_clock, (unsigned long long)b->master_clock, (unsigned long long)a->instructions, (unsigned long long)b->instructions);
    check(same_deep(a, b), what);
    snprintf(what, sizeof what, "loop skip, %s: tallies equal", scenes[i].name);
    check(ta.instructions == tb.instructions && ta.cycles == tb.cycles && ta.insns_total == tb.insns_total &&
          ta.cycles_total == tb.cycles_total && ta.page_cycles == tb.page_cycles, what);
    snprintf(what, sizeof what, "loop skip, %s: %s (%llu skips, %llu clocks)", scenes[i].name,
             scenes[i].skips > 0 ? "skipped" : "not skipped", (unsigned long long)b->loop_skips, (unsigned long long)b->loop_clocks);
    check(a->loop_skips == 0 && (scenes[i].skips < 0 || (b->loop_skips > 0) == (scenes[i].skips > 0)), what);
    sa1_destroy(a); sa1_destroy(b);
  }
  /* the S-CPU touches ROM (a cycle; a DMA's slots) once, at clocks all over the window: the stretch ends there (equal to the twin, which waits at the touch) */
  for (int env = 6; env <= 8; env++) {
    for (int kind = 0; kind <= 6; kind += kind == 0 ? 5 : 1) {   /* kinds 0, 5, 6 */
      unsigned skipped = 0, n = 0;
      for (uint64_t when = 1500; when < 1500 + 60 * 7; when += 7) {
        Tally ta, tb;
        s_touch_at = when;
        Sa1 *a = loop_scene(bw_a, kind, env, false, 0, 0, 5000, &ta);
        Sa1 *b = loop_scene(bw_b, kind, env, true, 0, 0, 5000, &tb);
        snprintf(what, sizeof what, "loop %d, S-CPU %s ROM at %llu: twin (clock %llu/%llu, %llu/%llu instructions)", kind,
                 env == 6 ? "touches" : env == 7 ? "DMA from" : "hole before", (unsigned long long)when, (unsigned long long)a->master_clock,
                 (unsigned long long)b->master_clock, (unsigned long long)a->instructions, (unsigned long long)b->instructions);
        check(same_deep(a, b) && ta.instructions == tb.instructions && ta.cycles == tb.cycles && ta.page_cycles == tb.page_cycles, what);
        n++;
        skipped += b->loop_skips > 0;
        sa1_destroy(a); sa1_destroy(b);
      }
      snprintf(what, sizeof what, "loop %d, S-CPU %s ROM: skipped before it (%u of %u)", kind, env == 6 ? "touches" : env == 7 ? "DMA from" : "hole before", skipped, n);
      check(skipped == n || kind == 6 ? skipped > 0 : false, what);
    }
  }
  /* an exit: the S-CPU sets the polled byte / requests an IRQ / the timer matches (an IRQ, or a flag the loop polls), at clocks
   * all over the skipped stretch */
  static const char *acts[] = {"", "byte set", "IRQ requested", "timer match"};
  static const int kinds[3][2] = {{0, 3}, {2, 2}, {2, 4}};
  unsigned exits = 0, exits_after_skip = 0, exits_by[4] = {0, 0, 0, 0};
  for (int act = 1; act <= 3; act++) {
    for (int env = 0; env < 4; env += env == 1 ? 2 : 1) {   /* logs 0, 1 and 3 */
      for (int variant = 0; variant < 2; variant++) {
        const int kind = kinds[act - 1][variant];
        if (kind == 2 && variant == 1 && act != 3) continue;
        for (uint64_t when = 1500; when < 1500 + 52 * 13; when += 13) {
          Tally ta, tb;
          Sa1 *a = loop_scene(bw_a, kind, env, false, when, act, 4000, &ta);
          Sa1 *b = loop_scene(bw_b, kind, env, true, when, act, 4000, &tb);
          snprintf(what, sizeof what, "loop %d exit by %s at %llu (log %d): twin (clock %llu/%llu, %llu/%llu instructions, pc %04x/%04x)", kind, acts[act],
                   (unsigned long long)when, env, (unsigned long long)a->master_clock, (unsigned long long)b->master_clock,
                   (unsigned long long)a->instructions, (unsigned long long)b->instructions, a->cpu->pc, b->cpu->pc);
          check(same_deep(a, b) && ta.instructions == tb.instructions && ta.cycles == tb.cycles && ta.page_cycles == tb.page_cycles, what);
          const bool left = a->cpu->pc < entry_of(kind) || a->cpu->pc > loop_end(kind);
          exits_by[act] += left;
          exits += left;
          exits_after_skip += b->loop_skips > 0 && left;
          sa1_destroy(a); sa1_destroy(b);
        }
      }
    }
  }
  snprintf(what, sizeof what, "loop exits happened after skips (%u exits, %u after a skip; by byte/IRQ/timer %u/%u/%u)", exits, exits_after_skip, exits_by[1], exits_by[2], exits_by[3]);
  check(exits > 100 && exits_after_skip > 100 && exits_by[1] > 20 && exits_by[2] > 20 && exits_by[3] > 20, what);
}

/* Iteration replay (no closed-form skip): every iteration of a verified loop is timed from the loop's recorded cycles against
 * the S-CPU's log, and the run equals the twin that steps every instruction: registers, clocks, instruction and cycle counts.
 * Logs: contiguous ROM, irregular ROM, a wait, the S-CPU away, on BW-RAM, one touch of ROM, a DMA from ROM, a hole, a DMA's
 * set-up stretch in a ROM stream, and the S-CPU on ROM for four cycles in eight (busy edges, no free stretch at all). */
static void wait_loop_replay(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  char what[200];
  s_replay_only = true;
  uint64_t replays_total = 0;
  for (int env = 0; env <= 10; env++) {
    for (int kind = 0; kind <= 6; kind++) {
      if (kind == 1 || kind == 2 || kind == 4) continue;
      unsigned replayed = 0, n = 0;
      for (uint64_t when = 1500; when < 1500 + (env >= 6 && env != 10 ? 40 : 3) * 9; when += 9) {
        Tally ta, tb;
        s_touch_at = when;
        Sa1 *a = loop_scene(bw_a, kind, env, false, 0, 0, 5000, &ta);
        Sa1 *b = loop_scene(bw_b, kind, env, true, 0, 0, 5000, &tb);
        snprintf(what, sizeof what, "replay, loop %d on log %d (touch %llu): twin (clock %llu/%llu, %llu/%llu instructions, tallies %llu/%llu)", kind, env,
                 (unsigned long long)when, (unsigned long long)a->master_clock, (unsigned long long)b->master_clock,
                 (unsigned long long)a->instructions, (unsigned long long)b->instructions, (unsigned long long)ta.cycles, (unsigned long long)tb.cycles);
        check(same_deep(a, b) && ta.instructions == tb.instructions && ta.cycles == tb.cycles && ta.insns_total == tb.insns_total &&
              ta.page_cycles == tb.page_cycles && b->loop_skips == 0, what);
        n++;
        replayed += b->replay_iters > 0;
        replays_total += b->replay_iters;
        sa1_destroy(a); sa1_destroy(b);
      }
      if (sa1_timing() == SA1_TIMING_ACCURATE && kind != 5 && env != 1 && env != 3)
        { snprintf(what, sizeof what, "replay, loop %d on log %d: iterations were replayed (%u of %u runs)", kind, env, replayed, n); check(replayed > 0, what); }
    }
  }
  /* exits: a write that the loop reads, an IRQ, a timer match, at clocks all over the replayed stretch, on logs that are busy
   * (irregular ROM, four cycles of eight, a DMA set-up inside) */
  static const char *acts[] = {"", "byte set", "IRQ requested", "timer match"};
  static const int kinds[3][2] = {{0, 3}, {2, 2}, {2, 4}};
  unsigned exits = 0, exits_after_replay = 0;
  for (int act = 1; act <= 3; act++) {
    for (int env = 0; env < 11; env += env == 2 ? 6 : env == 8 ? 1 : 2) {   /* logs 0, 2, 8, 9, 10 */
      for (int variant = 0; variant < 2; variant++) {
        const int kind = kinds[act - 1][variant];
        if (kind == 2 && variant == 1 && act != 3) continue;
        for (uint64_t when = 1500; when < 1500 + 40 * 13; when += 13) {
          Tally ta, tb;
          s_touch_at = 2500;
          Sa1 *a = loop_scene(bw_a, kind, env, false, when, act, 4000, &ta);
          Sa1 *b = loop_scene(bw_b, kind, env, true, when, act, 4000, &tb);
          snprintf(what, sizeof what, "replay, loop %d exit by %s at %llu (log %d): twin (clock %llu/%llu, %llu/%llu instructions, pc %04x/%04x)", kind, acts[act],
                   (unsigned long long)when, env, (unsigned long long)a->master_clock, (unsigned long long)b->master_clock,
                   (unsigned long long)a->instructions, (unsigned long long)b->instructions, a->cpu->pc, b->cpu->pc);
          check(same_deep(a, b) && ta.instructions == tb.instructions && ta.cycles == tb.cycles && ta.page_cycles == tb.page_cycles, what);
          const bool left = a->cpu->pc < entry_of(kind) || a->cpu->pc > loop_end(kind);
          exits += left;
          exits_after_replay += b->replay_iters > 0 && left;
          sa1_destroy(a); sa1_destroy(b);
        }
      }
    }
  }
  snprintf(what, sizeof what, "replay: loop exits after replayed iterations (%u exits, %u after a replay; %llu iterations replayed in all)", exits, exits_after_replay, (unsigned long long)replays_total);
  check(exits > 100 && exits_after_replay > 100, what);
  s_replay_only = false;
}


/* Observers answered by a loop known to repeat (loop_cert): a lazy chip against a twin that never defers and never skips,
 * with the S-CPU doing things at uneven clocks: its IRQ line, reads and writes of I-RAM that the loop does not read, then a
 * write the loop reads (the exit). Every answer and the end state equal the twin's. */
static void loop_cert_scene(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  char what[200];
  unsigned answered = 0, exits = 0;
  for (int kind = 0; kind <= 6; kind += 6) {
    for (int env = 4; env <= 5; env++) {
      for (uint64_t when = 1700; when < 1700 + 40 * 11; when += 11) {
        Sa1 *chip[2];
        for (int w = 0; w < 2; w++) {
          chip[w] = boot_at(w ? bw_b : bw_a, 0x7e0000, kind == 0 ? 0x8200 : 0x0000);
          if (kind == 6) { static const uint8_t poll_iram[] = {0xa5, 0x10, 0xf0, 0xfc, 0x4c, 0x04, 0x00}; memcpy(chip[w]->iram, poll_iram, sizeof poll_iram); }
          chip[w]->noskip = w == 0;
          chip[w]->eager = w == 0;
          s_rand = 777;
          loop_log(chip[w], 6000, env);
          sa1_cpu_write(chip[w], 0, 0x2209, 0x80);   /* the S-CPU's IRQ enable: its line is looked at */
        }
        bool bad = false;
        uint64_t t = 0;
        bool exited = false;
        for (int step = 0; t < 4000 && !bad; step++) {
          t += 53 + (uint64_t)(step % 5) * 17;
          uint8_t got[2][2] = {{0, 0}, {0, 0}};
          bool irq[2] = {false, false};
          for (int w = 0; w < 2; w++) {
            sa1_sync_at(chip[w], t, 0x7e0000);
            switch (step % 4) {
            case 0: irq[w] = sa1_cpu_irq_pending(chip[w]); break;
            case 1: got[w][0] = sa1_cpu_read(chip[w], 0, 0x3020, 0xff); got[w][1] = sa1_cpu_read(chip[w], 0, 0x3010, 0xff); break;
            case 2: sa1_cpu_write(chip[w], 0, 0x3030, (uint8_t)step); break;
            default: if (!exited && t >= when) sa1_cpu_write(chip[w], 0, 0x3010, 1); break;
            }
          }
          if (step % 4 == 3 && !exited && t >= when) exited = true;
          bad = irq[0] != irq[1] || got[0][0] != got[1][0] || got[0][1] != got[1][1] || chip[0]->iram[0x30] != chip[1]->iram[0x30];
        }
        sa1_catch_up(chip[0]); sa1_catch_up(chip[1]);
        sa1_sync(chip[0], 4400); sa1_sync(chip[1], 4400);
        snprintf(what, sizeof what, "loop cert, loop %d, log %d, exit at %llu: answers and end state equal the twin's (clock %llu/%llu, %llu/%llu instructions)", kind, env,
                 (unsigned long long)when, (unsigned long long)chip[0]->master_clock, (unsigned long long)chip[1]->master_clock,
                 (unsigned long long)chip[0]->instructions, (unsigned long long)chip[1]->instructions);
        check(!bad && same_deep(chip[0], chip[1]), what);
        answered += chip[1]->loop_skips > 0;
        exits += chip[1]->cpu->pc < 0x8200 || chip[1]->cpu->pc > 0x8203 ? 1 : 0;
        sa1_destroy(chip[0]); sa1_destroy(chip[1]);
      }
    }
  }
  snprintf(what, sizeof what, "loop cert: observers were answered without catching up (%llu answered, %llu refused), loops skipped in %u scenes",
           (unsigned long long)s_cert_ok, (unsigned long long)s_cert_no, answered);
  check(s_cert_ok > 1000 && answered > 50, what);
  (void)exits;
}

static void timer_match_model(void) {
  /* timer_clocks_to_match against the timer run clock by clock, and timer_skip against timer_advance */
  static uint8_t bwram[BWRAM_SIZE];
  Sa1 *chip = boot(bwram, 0x7e0000);
  unsigned bad = 0;
  for (int q = 0; q < 3000; q++) {
    chip->io.timer_linear = rnd(4) == 0;
    chip->io.timer_h_enable = rnd(4) != 0;
    chip->io.timer_v_enable = rnd(2);
    chip->io.timer_irq_flag = false;
    const uint32_t hp = chip->io.timer_linear ? 2048 : 1364, vp = chip->io.timer_linear ? 512 : 262;
    chip->h_counter = rnd(hp);
    chip->v_counter = (uint16_t)rnd(vp);
    chip->io.h_count_target = (uint16_t)rnd(hp / 4 + 8);
    chip->io.v_count_target = (uint16_t)rnd(vp + 8);
    const uint64_t d = timer_clocks_to_match(chip);
    Sa1 copy = *chip;
    uint64_t n = 0;
    while (!chip->io.timer_irq_flag && n < 3 * hp) { timer_advance(chip, 1); n++; }
    if (d != UINT64_MAX && d <= 3 * hp ? !(chip->io.timer_irq_flag && n == d) : chip->io.timer_irq_flag) bad++;
    /* no match inside a stretch: the closed form lands where the clock-by-clock timer does */
    if (d > 1) {
      const uint64_t span = d == UINT64_MAX ? 5000 : d - 1;
      Sa1 a = copy, b = copy;
      for (uint64_t c = 0; c < span; c++) timer_advance(&a, 1);
      timer_skip(&b, span);
      if (a.h_counter != b.h_counter || a.v_counter != b.v_counter || a.io.timer_irq_flag != b.io.timer_irq_flag || b.io.timer_irq_flag != copy.io.timer_irq_flag) bad++;
    }
  }
  check(bad == 0, "timer: clocks to the match and the skip equal the clock-by-clock timer");
  sa1_destroy(chip);
}

/* HCR / VCR are latched at the $2302 read's cycle (bsnes sa1/io.cpp:44-49, memory.cpp read(): the cycle's step(), then readIOSA1), not at the start of the
 * instruction that reads them (SA1-12). LDA $2302 ends with that read, so the counters at the instruction's end are the ones the read saw. */
static void hcr_latch(void) {
  static uint8_t bwram[BWRAM_SIZE];
  static const uint8_t lda[] = {0xad, 0x02, 0x23, 0x80, 0xfe};   /* 8000 LDA $2302; BRA * */
  uint8_t saved[sizeof lda];
  memcpy(saved, rom, sizeof saved); memcpy(rom, lda, sizeof lda);
  Sa1 *chip = boot(bwram, 0x7e0000);
  sa1_dev_set_hcr_at_read(chip, 1);   /* the bsnes execution model's row */
  for (uint64_t t = 1; t < 400 && chip->instructions < 1; t++) sa1_sync(chip, t);
  check(chip->instructions == 1 && chip->h_counter > 0 && chip->h_counter < 1000, "hcr_latch: the program ran its LDA");
  check(chip->io.latched_h_count == (chip->h_counter >> 2), "HCR is latched at the read's cycle (the counters at the LDA's end), not at the instruction's start");
  memcpy(rom, saved, sizeof saved);
}

int main(void) {
  memcpy(rom, program, sizeof program);
  memcpy(rom + 0x40, subroutine, sizeof subroutine);
  memset(rom + 0x100, 0xea, 0x10);        /* IRQ handler: NOPs */
  static const uint8_t poll[] = {0xa5, 0x10, 0xf0, 0xfc, 0x4c, 0x04, 0x82};             /* 8200 LDA $10; BEQ $8200; JMP * */
  static const uint8_t poll_store[] = {0xa5, 0x10, 0x85, 0x11, 0xf0, 0xfa, 0x4c, 0x06, 0x83};
  static const uint8_t poll_irq[] = {0x58, 0xa5, 0x10, 0xf0, 0xfc, 0x4c, 0x05, 0x84};   /* 8400 CLI; LDA $10; BEQ $8401 */
  static const uint8_t poll_odd[] = {0xea, 0xa5, 0x10, 0xf0, 0xfc, 0x4c, 0x05, 0x85};   /* 8500 NOP; 8501 LDA $10; BEQ $8501 */
  static const uint8_t poll_reg[] = {0xad, 0x01, 0x23, 0x29, 0x40, 0xf0, 0xf9, 0x4c, 0x07, 0x86};   /* 8600 LDA $2301; AND #$40; BEQ $8600 */
  static const uint8_t branch_next[] = {0x80, 0x00, 0x4c, 0x00, 0x87};   /* 8700 BRA $8702; 8702 JMP $8700: the branch goes to the word read next */
  memcpy(rom + 0x700, branch_next, sizeof branch_next);
  memcpy(rom + 0x500, poll_odd, sizeof poll_odd);
  memcpy(rom + 0x600, poll_reg, sizeof poll_reg);
  memcpy(rom + 0x200, poll, sizeof poll);
  memcpy(rom + 0x300, poll_store, sizeof poll_store);
  memcpy(rom + 0x400, poll_irq, sizeof poll_irq);
  setenv("SNESRECOMP_SA1_CYCLE_CHECK", "1", 1);
  bool accurate = sa1_timing() == SA1_TIMING_ACCURATE;
  if (sa1_timing() == SA1_TIMING_HYBRID) {
    puts("sa1_timing_test: SKIP (hybrid model)");
    return 0;
  }

  if (accurate) ring_lookup();
  if (accurate) idle_wait();
  if (accurate) dma_fetch_order();
  if (accurate) log_restart();
  hcr_latch();
  stepping(0x7e0000, "S-CPU in WRAM");
  stepping(0x008000, "S-CPU on ROM");
  stepping(0x003000, "S-CPU on I-RAM");

  /* Fast model: bus cycles only, ROM one SA-1 cycle (2 clocks), BW-RAM two, and a jump into
   * ROM one more; no waits on the S-CPU. */
  if (!accurate) {
    static const uint8_t nop[] = {0xea};
    check(clocks_of(nop, 1, 0x7e0000) == 4, "NOP: 2 cycles");
    check(clocks_of(nop, 1, 0x008000) == 4, "NOP with the S-CPU on ROM");
    static const uint8_t lda_bwram[] = {0xaf, 0x00, 0x00, 0x40};
    check(clocks_of(lda_bwram, 4, 0x006000) == 2 * (4 + 2), "LDA long from BW-RAM");
    static const uint8_t jmp_rom[] = {0x4c, 0x10, 0x80};
    static const uint8_t jmp_iram[] = {0x4c, 0x00, 0x30};
    check(clocks_of(jmp_rom, 3, 0x7e0000) == 2 * 4, "JMP into ROM");
    check(clocks_of(jmp_iram, 3, 0x7e0000) == 2 * 3, "JMP into I-RAM");
  } else {
    hardware_rules();
  }

  /* The interrupt is polled at the start of an instruction's last cycle:
   * one raised after that is taken an instruction later. */
  {
    static uint8_t bwram[BWRAM_SIZE];
    static const uint8_t nops[] = {0xea, 0xea, 0xea, 0xea};
    char what_irq[64];
    uint8_t saved[4];
    memcpy(saved, rom, 4);
    memcpy(rom, nops, 4);
    const uint64_t nop = clocks_of(nops, 1, 0x7e0000);
    Sa1 *chip = boot(bwram, 0x7e0000);
    chip->cpu->i = false;
    io_write_sa1(chip, 0x220a, 0x80);       /* SA-1 IRQ from the S-CPU */
    sa1_sync(chip, nop - 1);                /* NOP 1: its poll at its last cycle's start */
    sa1_cpu_write(chip, 0, 0x2200, 0x80);   /* S-CPU raises the IRQ just after */
    sa1_sync(chip, nop + 4);                /* NOP 2 runs */
    check(chip->cpu->pc == 0x8002, "IRQ raised after the poll waits one instruction");
    sa1_sync(chip, 40);
    check(chip->cpu->pc >= 0x8100 && chip->cpu->pc < 0x8110, "IRQ then taken");
    if (accurate) {
      /* The interrupt entry: the program counter's read (a ROM word read, 2 cycles: the
       * controller does not have it ahead), an internal cycle, four pushes to I-RAM and two
       * cycles for the vector (logic-analyzer captures; the speed test's RTI loops). */
      sa1_destroy(chip);
      chip = boot(bwram, 0x7e0000);
      chip->cpu->i = false;
      chip->cpu->e = false;                  /* native mode: four pushes (PB too); the emulation-mode entry stacks three and takes 7 */
      io_write_sa1(chip, 0x220a, 0x80);
      sa1_cpu_write(chip, 0, 0x2200, 0x80);
      uint64_t t = 0, entry = 0;
      while (chip->cpu->pc != 0x8100 && t < 400) {
        sa1_sync(chip, ++t);
        if (chip->step.partial && chip->step.interrupt && !entry) entry = chip->step.start;
      }
      while ((chip->step.partial || chip->master_clock == entry) && t < 400) sa1_sync(chip, ++t);
      const uint64_t done = chip->step.partial ? chip->step.start : chip->master_clock;
      snprintf(what_irq, sizeof what_irq, "IRQ entry: %llu cycles", (unsigned long long)(done - entry) / 2);
      check(done - entry == 18, what_irq);
    }
    sa1_destroy(chip);
    memcpy(rom, saved, 4);
  }

  /* An instruction stopped between the two bytes of a 16-bit store and
   * finished later does not store its first byte again: the S-CPU's write
   * in between stays. */
  {
    static uint8_t bwram[BWRAM_SIZE];
    static const uint8_t code[] = {
      0x18, 0xfb, 0xc2, 0x20,     /* CLC; XCE; REP #$20 */
      0xa9, 0x34, 0x12,           /* LDA #$1234 */
      0x8d, 0x00, 0x30,           /* STA $3000 */
      0xea, 0xea,
    };
    uint8_t saved[sizeof code];
    memcpy(saved, rom, sizeof code);
    memcpy(rom, code, sizeof code);
    Sa1 *chip = boot(bwram, 0x7e0000);
    sa1_cpu_write(chip, 0, 0x2229, 0xff);   /* I-RAM writable by the S-CPU */
    uint64_t t = 0;
    while (!(chip->step.partial && chip->step.snapshot.pc == 0x8007 && chip->step.count == 4) && t < 200)
      sa1_sync(chip, ++t);
    check(chip->iram[0] == 0x34 && chip->iram[1] == 0x00, "stopped between the two bytes");
    sa1_cpu_write(chip, 0, 0x3000, 0x77);
    sa1_sync(chip, t + 20);
    check(chip->iram[0] == 0x77 && chip->iram[1] == 0x12, "first byte not stored again");
    sa1_destroy(chip);
    memcpy(rom, saved, sizeof code);
  }

  if (accurate) lazy_sync();
  if (accurate) lazy_boundary();
  wait_loop_skip();
  if (accurate) wait_loop_replay();
  loop_cert_scene();
  timer_match_model();

  if (fails) return 1;
  printf("sa1_timing_test: PASS (%s)\n", accurate ? "accurate" : "fast");
  return 0;
}
