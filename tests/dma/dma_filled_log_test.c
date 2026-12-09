/* J7, the S-CPU side of the filled log (designs/architecture.md rule 1a): what snes.c logs to the cartridge's cycle log
 * (Cart::noteCpuCycle, the SA-1's view of the S-CPU's bus) for a general DMA, an HDMA line and the refresh inside a long DMA.
 *   no argument / "plain": SNESRECOMP_REFRESH_AT_BEAM=0 (no refresh point in the model)
 *   "refresh":             SNESRECOMP_REFRESH_AT_BEAM=1; run under SNESRECOMP_TIMING_REF=bsnes and =fpga (the refresh point
 *                          is one for both today, so the answers must be the same).
 * Expected clocks come from the model's own rule (snes_dma_halt_clocks: align + 8 set-up, 8 per channel, 8 per byte, tail to
 * the preempted cycle's grid), not from the code under test's output. */
#define SNES_TEST_CPU_MASTER_NOW 1
#define main hdma_harness_main
#include "hdma_timing_test.c"
#undef main
#include "snes/sa1.h"
#include "snes/cart.h"
#include <assert.h>

typedef struct { uint64_t start; uint32_t length; uint32_t address; int kind; } Rec;
static Rec rec[2048];
static unsigned nrec;
static void note(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind) {
  (void)cart;
  assert(nrec < sizeof rec / sizeof *rec);
  rec[nrec++] = (Rec){start, length, address, kind};
}

/* the stall of a refresh that the interpreted instruction which started the DMA has published itself (snes.c: interp_bridge_sa1_log_shift) */
static uint32_t s_log_shift;
uint32_t interp_bridge_sa1_log_shift(void) { return s_log_shift; }

static uint64_t s_charged;
static void charge(Snes *snes, uint64_t clocks) {
  s_charged += clocks;
  g_cpu.master_cycles += clocks;
  snes_sync_master_clock(snes, g_cpu.master_cycles);
}
static bool edge_hook(uint16_t adr, SnesDmaEdge *edge) { (void)adr; *edge = (SnesDmaEdge){24, 6, 6}; return true; }
static uint64_t s_hdma_trigger;
static bool hdma_hook(uint64_t trigger, uint64_t *start, uint32_t *preempted) {
  s_hdma_trigger = trigger; *start = trigger + 2; *preempted = 8; return true;
}

static Snes s;
static Cart cart;
static void channel_setup(int ch, uint16_t src, unsigned bytes) {
  const uint16_t r = (uint16_t)(0x4300 + ch * 16);
  dma_write(s.dma, r, 0x00);
  dma_write(s.dma, r + 1, 0x18);
  dma_write(s.dma, r + 2, src & 255);
  dma_write(s.dma, r + 3, src >> 8);
  dma_write(s.dma, r + 4, 0x7e);
  dma_write(s.dma, r + 5, (uint8_t)bytes);
  dma_write(s.dma, r + 6, (uint8_t)(bytes >> 8));
}
static void machine(uint64_t line, unsigned v, unsigned h) {
  memset(&s, 0, sizeof s);
  memset(ram, 0, sizeof ram);
  memset(&cart, 0, sizeof cart);
  cart.noteCpuCycle = note;
  s.cart = &cart;
  s.ram = ram;
  s.dma = dma_init(&s);
  assert(s.dma);
  dma_reset(s.dma);
  s.vPos = (uint16_t)v;
  s.hPos = (uint16_t)h;
  s.beamMasterLast = g_cpu.master_cycles = line + h;
  nrec = 0;
  s_charged = 0;
}

static int fails;
static void expect(int ok, const char *what) { if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; } }

/* Whether the recorded entries from `from` on follow one another with no clock between. */
static bool contiguous(unsigned from, unsigned to) {
  for (unsigned i = from + 1; i < to; i++)
    if (rec[i].start != rec[i - 1].start + rec[i - 1].length) return false;
  return true;
}

/* A DMA of `n0` bytes on channel 0 and `n1` on channel 1 (0: unused), $420B written at the clock `begin`. */
static void general(uint64_t begin, unsigned n0, unsigned n1, uint64_t *halt_start, uint64_t *halt_len, uint64_t *setup, uint64_t *tail) {
  machine(begin - 100, 10, 100);
  channel_setup(0, 0x0200, n0);
  uint8_t mask = 1;
  uint64_t body = 8 + 8ull * n0;
  if (n1) { channel_setup(1, 0x0800, n1); mask |= 2; body += 8 + 8ull * n1; }
  const uint64_t start = begin + 24 + 6;   /* the edge hook: write ends 24 in, the next cycle 6 */
  *halt_len = snes_dma_halt_clocks(start, body, 6, setup, tail);
  *halt_start = start;
  snes_writeReg(&s, 0x420b, mask);
  assert(g_cpu.master_cycles == begin + s_charged);
  dma_free(s.dma);
}

static void test_general(void) {
  /* 5 bytes on 2 channels (3 + 2), at every phase of the 8-clock grid: HALT, then contiguous DMA stretches. */
  for (unsigned phase = 0; phase < 8; phase += 2) {
    const uint64_t begin = 4000000u + phase;
    uint64_t hs, hl, setup, tail;
    general(begin, 3, 2, &hs, &hl, &setup, &tail);
    expect(nrec >= 3 && rec[0].kind == SA1_CPU_CYCLE_HALT && rec[0].start == hs && rec[0].length == hl, "the halt is logged first, from the DMA's start, for the whole stretch");
    unsigned first = 1;
    expect(rec[first].kind == SA1_CPU_CYCLE_DMA && rec[first].start == hs && rec[first].length == setup && rec[first].address == 0x002100u,
          "set-up (alignment + 8) is a stretch on the hold address from the DMA's start");
    expect(nrec == 1 + 1 + (2 + 5) + 1, "set-up, 2 channel overheads, 5 byte slots, tail");
    uint64_t t = hs + setup;
    unsigned ok = 1;
    for (unsigned i = 0; i < 7; i++) {
      const Rec *r = &rec[2 + i];
      if (r->kind != SA1_CPU_CYCLE_DMA || r->start != t || r->length != 8 || r->address == 0x002100u) ok = 0;
      t += 8;
    }
    expect(ok, "each channel overhead and byte is an 8-clock slot on its A-bus address, back to back after the set-up");
    const Rec *last = &rec[nrec - 1];
    expect(last->kind == SA1_CPU_CYCLE_DMA && last->address == 0x002100u && last->start == t && last->length == tail && last->start + last->length == hs + hl,
          "the tail is a stretch from the last byte to the halt's end");
    expect(contiguous(1, nrec), "no hole between set-up, slots and tail");
    expect(tail >= 1 && tail <= 6, "tail is 1..cc clocks");
  }
  /* 300 bytes, one channel: per-byte count scales, set-up and tail do not */
  uint64_t hs, hl, setup, tail;
  general(4000000, 300, 0, &hs, &hl, &setup, &tail);
  expect(nrec == 1 + 1 + (1 + 300) + 1 && contiguous(1, nrec) && rec[nrec - 1].start + rec[nrec - 1].length == hs + hl, "300 bytes: one stretch per byte, still no hole");
}

/* One HDMA line (a channel of mode 0, table at $0100, 5 lines): the host places the halt `after` clocks past the request
 * at H=1104; the halt is logged and the stretches between its bus slots, and its end, are filled. */
static void test_hdma(void) {
  g_snes_hdma_edge_hook = hdma_hook;
  const uint64_t line = 6000000u;
  machine(line, 10, 1000);
  ram[0x100] = 0x05; ram[0x101] = 0x44; ram[0x102] = 0x00;
  dma_write(s.dma, 0x4300, 0x00);
  dma_write(s.dma, 0x4301, 0x26);
  dma_write(s.dma, 0x4302, 0x00);
  dma_write(s.dma, 0x4303, 0x01);
  dma_write(s.dma, 0x4304, 0x7e);
  dma_startDma(s.dma, 0x01, true);
  dma_initHdma(s.dma);
  nrec = 0;
  snes_sync_master_clock(&s, g_cpu.master_cycles + 200);
  dma_free(s.dma);
  expect(s_hdma_trigger == line + 1104u, "the line's request is at H=1104");
  expect(nrec >= 2 && rec[0].kind == SA1_CPU_CYCLE_HALT && rec[0].start == line + 1104u + 2u, "the HDMA halt starts where the host placed it");
  const uint64_t halt_end = rec[0].start + rec[0].length;
  expect(contiguous(1, nrec), "HDMA halt: stretches have no hole between them");
  expect(rec[1].start == rec[0].start && rec[nrec - 1].start + rec[nrec - 1].length == halt_end, "HDMA halt: the stretches cover the halt from its start to its end");
  unsigned dma = 0;
  for (unsigned i = 1; i < nrec; i++) dma += rec[i].kind == SA1_CPU_CYCLE_DMA;
  expect(dma == nrec - 1, "all of them are DMA stretches");
  g_snes_hdma_edge_hook = NULL;
}

/* An HDMA line that arrives while a general DMA runs (the request at H=1104 inside the transfer): the halts are entries on the
 * timeline at their cycle, the HDMA cuts the DMA stretch it lands in. The log is DMA part, HDMA, the rest of the DMA, in cycle
 * order with no overlap and no hole, and ends where the clock will (the DMA's halt and the HDMA's, together). */
static void test_hdma_in_dma(void) {
  g_snes_hdma_edge_hook = hdma_hook;
  g_snes_dma_edge_hook = edge_hook;
  for (unsigned n = 6; n <= 26; n += 5) {   /* the transfer's start-up or one of its bytes holds the bus at the request */
    const uint64_t line = 9000000u;
    const uint64_t begin = line + 1040u - 8u * (n % 3u);
    machine(line, 10, 1000);
    cart.logPublishes = true;   /* a board that keeps the log in order */
    s.hPos = (uint16_t)(begin - line); s.beamMasterLast = g_cpu.master_cycles = begin;
    ram[0x100] = 0x05; ram[0x101] = 0x44; ram[0x102] = 0x00;
    dma_write(s.dma, 0x4310, 0x00);
    dma_write(s.dma, 0x4311, 0x26);
    dma_write(s.dma, 0x4312, 0x00);
    dma_write(s.dma, 0x4313, 0x01);
    dma_write(s.dma, 0x4314, 0x7e);
    dma_startDma(s.dma, 0x02, true);
    dma_initHdma(s.dma);
    channel_setup(0, 0x0200, n);
    nrec = 0;
    snes_writeReg(&s, 0x420b, 0x01);
    dma_free(s.dma);
    unsigned halts = 0, held = 0;
    bool ordered = true, abut = true;
    for (unsigned i = 0; i < nrec; i++) {
      if (rec[i].kind == SA1_CPU_CYCLE_HALT) { halts++; continue; }
      if (held && rec[i].start != rec[held - 1].start + rec[held - 1].length) abut = false;
      if (held && rec[i].start < rec[held - 1].start) ordered = false;
      held = i + 1;
    }
    expect(halts == 2, "an HDMA halt comes during the general DMA's");
    expect(ordered, "HDMA in a DMA: the log is in start order");
    expect(abut, "HDMA in a DMA: no overlap and no hole between the stretches");
  }
  g_snes_hdma_edge_hook = NULL;
}

/* The refresh point of the line starting at `line`. */
static uint64_t refresh_point(uint64_t line) { return line + 538u - (line & 7u); }

static void test_refresh(void) {
  g_snes_dma_edge_hook = edge_hook;
  for (unsigned phase = 0; phase < 8; phase += 2) {
    const uint64_t line = 8000000u + phase;
    const uint64_t begin = line + 100;
    const uint64_t point = refresh_point(line);
    uint64_t hs, hl, setup, tail;
    /* 100 bytes: the transfer reaches H=538 and holds the bus past it */
    general(begin, 100, 0, &hs, &hl, &setup, &tail);
    unsigned refreshes = 0, cut = 0;
    uint64_t sum_dma = 0, refresh_at = 0;
    for (unsigned i = 1; i < nrec; i++) {
      if (rec[i].kind == SA1_CPU_CYCLE_REFRESH) { refreshes++; refresh_at = rec[i].start; expect(rec[i].length == 40, "a refresh stretch is 40 clocks"); }
      else { sum_dma += rec[i].length; if (rec[i].length != 8 && rec[i].address != 0x002100u) cut++; }
    }
    expect(refreshes == 1, "one refresh inside the long DMA");
    expect(refresh_at == point, "the refresh is logged at the model's point (538 - line start & 7 into the line)");
    expect(sum_dma == hl, "the DMA stretches around it add up to the halt: the refresh takes nothing from them, adds 40");
    expect(s_charged == hl + 40, "the refresh is charged to the clock at its point, inside the DMA (a halt like any other)");
    expect(cut <= 2, "the refresh splits at most the one slot it falls in, into two parts");
    expect(rec[nrec - 1].start + rec[nrec - 1].length == hs + hl + 40, "the log ends 40 clocks after the halt: where the clock will be once the refresh is charged");
    expect(contiguous(1, nrec), "no hole around the refresh");
    /* the stretch before the point ends at it, the one after starts 40 later */
    for (unsigned i = 1; i + 1 < nrec; i++)
      if (rec[i].kind == SA1_CPU_CYCLE_REFRESH)
        expect(rec[i - 1].start + rec[i - 1].length == point && rec[i + 1].start == point + 40, "neighbours of the refresh abut it");
    /* 4 bytes: ends long before the point, nothing is refreshed or split */
    general(begin, 4, 0, &hs, &hl, &setup, &tail);
    unsigned any = 0;
    for (unsigned i = 0; i < nrec; i++) any += rec[i].kind == SA1_CPU_CYCLE_REFRESH;
    expect(any == 0 && nrec == 1 + 1 + (1 + 4) + 1 && contiguous(1, nrec), "a short DMA that ends before the point has no refresh stretch");
  }
  g_snes_dma_edge_hook = NULL;
}

/* A DMA long enough to span several refresh points, with an HDMA line inside it. Every refresh is a halt at its true cycle (the
 * point of its line): the DMA stretch before it ends at the point, the next begins 40 clocks later. The clock is charged for each
 * of them as they come, so it stays where the hardware's is: it ends at the DMA's own halt plus the refreshes plus the HDMA's. The
 * HDMA line cuts the byte slot its request falls in (DMA part, HDMA, the rest), and the request is found at its true cycle: the
 * line's H=1104, not later by the refreshes taken before it. */
static void test_refresh_hdma(void) {
  g_snes_hdma_edge_hook = hdma_hook;
  g_snes_dma_edge_hook = edge_hook;
  for (unsigned phase = 0; phase < 8; phase += 4) {
    const uint64_t line0 = 9000000u + phase, begin = line0 + 100;
    machine(line0, 10, 100);
    s.hPos = 100; s.beamMasterLast = g_cpu.master_cycles = begin;
    cart.logPublishes = true;
    ram[0x100] = 0x85; ram[0x101] = 1; ram[0x102] = 2; ram[0x103] = 3; ram[0x104] = 4; ram[0x105] = 5; ram[0x106] = 0x00;  /* five lines, repeated */
    dma_write(s.dma, 0x4310, 0x00); dma_write(s.dma, 0x4311, 0x26); dma_write(s.dma, 0x4312, 0x00);
    dma_write(s.dma, 0x4313, 0x01); dma_write(s.dma, 0x4314, 0x7e);
    dma_startDma(s.dma, 0x02, true);
    dma_initHdma(s.dma);
    channel_setup(0, 0x0200, 900);
    nrec = 0;
    const uint64_t start = begin + 24 + 6;
    uint64_t setup, tail;
    const uint64_t hl = snes_dma_halt_clocks(start, 8 + 8ull * 900, 6, &setup, &tail);
    snes_writeReg(&s, 0x420b, 0x01);
    dma_free(s.dma);
    unsigned refreshes = 0, halts = 0, held = 0, k = 0;
    bool ordered = true, abut = true, at_points = true;
    uint64_t hdma_len = 0;
    bool hdma_true = true;
    for (unsigned i = 0; i < nrec; i++) {
      if (rec[i].kind == SA1_CPU_CYCLE_HALT) { if (halts++) { hdma_len += rec[i].length; if (rec[i].start != line0 + 1364u * (halts - 2u) + 1104u + 30u) hdma_true = false; } continue; }
      if (held && rec[i].start != rec[held - 1].start + rec[held - 1].length) abut = false;
      if (held && rec[i].start < rec[held - 1].start) ordered = false;
      held = i + 1;
      if (rec[i].kind == SA1_CPU_CYCLE_REFRESH) { if (rec[i].start != refresh_point(line0 + 1364u * k++)) at_points = false; refreshes++; }
    }
    expect(refreshes >= 5, "the DMA spans five or more refresh points");
    expect(at_points, "each refresh entry starts at its line's refresh point");
    expect(ordered && abut, "refreshes and the HDMA cut the DMA with no overlap and no hole");
    expect(halts >= 5, "an HDMA line came each line of the DMA (the first halt is the DMA's)");
    expect(hdma_true, "every HDMA line is found at its true cycle (H=1104 and the DMA's lead), not later by the refreshes before it");
    expect(s_charged == hl + 40ull * refreshes + hdma_len, "the clock is charged the DMA, each refresh and the HDMA as they come");
    expect(rec[nrec - 1].start + rec[nrec - 1].length == begin + 30 + s_charged, "the log ends where the clock does");
  }
  g_snes_hdma_edge_hook = NULL;
}

/* The instruction that started the DMA published the refresh stall that falls in its last cycles itself (the log's time is ahead of the
 * clock by it, in the DMA's lead). The DMA does not publish it again, but charges it to the clock, which now catches up with the log:
 * the lead gives up those 40 clocks, and the log still ends where the clock does. */
static void test_refresh_logged(void) {
  g_snes_dma_edge_hook = edge_hook;
  const uint64_t line0 = 9100000u, point = refresh_point(line0), begin = point - 10u;
  machine(line0, 10, 100);
  s.hPos = (uint16_t)(begin - line0); s.beamMasterLast = g_cpu.master_cycles = begin;
  channel_setup(0, 0x0200, 100);
  s_log_shift = 40;
  nrec = 0;
  snes_writeReg(&s, 0x420b, 0x01);
  s_log_shift = 0;
  dma_free(s.dma);
  unsigned refreshes = 0;
  for (unsigned i = 0; i < nrec; i++) refreshes += rec[i].kind == SA1_CPU_CYCLE_REFRESH;
  expect(refreshes == 0, "the stall the instruction published is not published again");
  expect(rec[nrec - 1].start + rec[nrec - 1].length == begin + 30 + s_charged, "the log ends where the clock does, the instruction's own stall (40) being in the lead");
  g_snes_dma_edge_hook = NULL;
}

int main(int argc, char **argv) {
  const bool refresh = argc > 1 && !strcmp(argv[1], "refresh");
  setenv("SNESRECOMP_REFRESH_AT_BEAM", refresh ? "1" : "0", 1);
  snes_set_master_clock_charge_hook(charge);
  g_snes_dma_edge_hook = edge_hook;
  if (refresh) { test_refresh(); test_refresh_hdma(); test_refresh_logged(); }
  else { test_general(); test_hdma(); test_hdma_in_dma(); }
  if (fails) return 1;
  printf("DMA filled log (%s): PASS\n", refresh ? "refresh" : "plain");
  return 0;
}
