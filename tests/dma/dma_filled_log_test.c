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
    expect(s_charged == hl, "the refresh is not in the DMA's own clock charge (it is charged by the watermark afterwards)");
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

int main(int argc, char **argv) {
  const bool refresh = argc > 1 && !strcmp(argv[1], "refresh");
  setenv("SNESRECOMP_REFRESH_AT_BEAM", refresh ? "1" : "0", 1);
  snes_set_master_clock_charge_hook(charge);
  g_snes_dma_edge_hook = edge_hook;
  if (refresh) test_refresh();
  else { test_general(); test_hdma(); }
  if (fails) return 1;
  printf("DMA filled log (%s): PASS\n", refresh ? "refresh" : "plain");
  return 0;
}
