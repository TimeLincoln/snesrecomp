/* The S-CPU's DMA shapes (runner/src/snes/shapes/scpu_dma_shapes.c) against the old core: every table-derived number is compared with what
 * snes.c/dma.c charge or log for the same case (the old core is the referee, run through the harness of tests/dma), per timing reference.
 *   no argument: general DMA placed by the edge hook (all phases, channel sets, preempted speeds), the entries of its log, HDMA work for
 *                every mode/indirect/line state, B-bus offsets of every mode, edges (HDMA cuts a slot at its request clock, not at a slot boundary)
 *   "noalign":   SNESRECOMP_DMA_ALIGN=0: the flat set-up stand-in (12)
 *   "refresh":   SNESRECOMP_REFRESH_AT_BEAM=1: a refresh cuts a slot at its point (any clock)
 * Each run is made under SNESRECOMP_TIMING_REF=bsnes and =fpga by the runner script (the old core's S-CPU DMA ignores it: same answers). */
/* harness: tests/dma/hdma_timing_test.c (stubs) and the log helpers of tests/dma/dma_filled_log_test.c (copied: that file owns a main) */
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
__attribute__((unused)) static bool contiguous(unsigned from, unsigned to) {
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

#include "snes/shapes/device_shapes.h"
#include "snes/shapes/dma_shape.h"
#include "snes/shapes/shape_ref.h"
#include <inttypes.h>

#define PIN_SCPU_DMA_HASH 0xc25b9551ac15639bull
#define PIN_SCPU_DMA_FPGA_HASH 0x7de32038ee1fb9edull

static SnesDmaEdge s_e2;
static bool edge_hook2(uint16_t adr, SnesDmaEdge *edge) { (void)adr; *edge = s_e2; return true; }

static const DmaShape *shape_of(uint8_t kind) { unsigned n; const DmaShape *t = scpu_dma_shapes(SHAPE_REF_BSNES, &n); return dma_shape_find(t, n, kind); }

/* A general DMA of n0 (and n1) bytes, $420B written at `begin`, the start edge `e`: the log must equal the entries the table gives. */
static void check_general(uint64_t begin, unsigned n0, unsigned n1, SnesDmaEdge e) {
  const DmaShape *g = shape_of(QM_UNIT_DMA_GENERAL);
  s_e2 = e;
  g_snes_dma_edge_hook = edge_hook2;
  machine(begin - 100, 10, 100);
  channel_setup(0, 0x0200, n0);
  uint8_t mask = 1;
  uint32_t bytes[2] = { n0, n1 };
  unsigned nch = 1;
  if (n1) { channel_setup(1, 0x0800, n1); mask |= 2; nch = 2; }
  const uint64_t body = dma_shape_body_clocks(g, nch, bytes);
  const uint64_t start = begin + e.write_end + e.next;
  uint64_t setup, tail;
  const uint64_t halt = dma_shape_halt_clocks(g, start, body, e.preempted, &setup, &tail);
  snes_writeReg(&s, 0x420b, mask);
  expect(s_charged == halt, "the clock is charged the table's halt");
  /* entries: HALT, set-up hold, then per channel its overhead and its bytes, then the tail hold */
  unsigned i = 0;
  expect(nrec > 3 && rec[i].kind == SA1_CPU_CYCLE_HALT && rec[i].start == start && rec[i].length == halt, "HALT entry = start, table halt"); i++;
  expect(rec[i].kind == SA1_CPU_CYCLE_DMA && rec[i].length == setup && rec[i].address == 0x002100u, "set-up hold = table set-up"); i++;
  uint64_t t = start + setup;
  for (unsigned c = 0; c < nch; c++) {
    expect(rec[i].start == t && rec[i].length == g->channel_clocks, "channel overhead = table"); t += rec[i].length; i++;
    for (uint32_t b = 0; b < (bytes[c] ? bytes[c] : 0x10000u); b++, i++) {
      if (i >= nrec || rec[i].start != t || rec[i].length != g->slot_clocks) { expect(0, "byte slot = table"); return; }
      t += g->slot_clocks;
    }
  }
  expect(i + 1 == nrec && rec[i].start == t && rec[i].length == tail && t + tail == start + halt, "tail hold = table tail, ends at the halt's end");
  dma_free(s.dma);
}

static void test_general_table(void) {
  static const SnesDmaEdge edges[] = { {24,6,6}, {30,8,8}, {30,8,6}, {30,6,8}, {36,12,6} };
  for (unsigned k = 0; k < sizeof edges / sizeof *edges; k++)
    for (unsigned phase = 0; phase < 8; phase += 2)
      for (unsigned shape = 0; shape < 4; shape++) {
        static const unsigned n0s[] = { 1, 3, 7, 16 }, n1s[] = { 0, 2, 0, 5 };
        check_general(4000000u + phase, n0s[shape], n1s[shape], edges[k]);
      }
  /* the table's default edge is the one the old core falls back to */
  const DmaShape *g = shape_of(QM_UNIT_DMA_GENERAL);
  expect(g->edge_write_end == 24 && g->edge_next == 6 && g->edge_preempted == 6, "default edge {24,6,6}");
}

/* B-bus pattern and unit length of every mode: the registers a DMA of 1..9 bytes writes, from the table's b_offset. */
static void test_modes(void) {
  const DmaShape *g = shape_of(QM_UNIT_DMA_GENERAL);
  for (unsigned mode = 0; mode < 8; mode++)
    for (unsigned n = 1; n <= 9; n++) {
      machine(5000000u, 10, 100);
      memset(ppu_regs, 0, sizeof ppu_regs);
      for (unsigned i = 0; i < n; i++) ram[0x200 + i] = (uint8_t)(0x11 * (i + 1));
      channel_setup(0, 0x0200, n);
      dma_write(s.dma, 0x4300, (uint8_t)mode);
      dma_write(s.dma, 0x4301, 0x10);
      snes_writeReg(&s, 0x420b, 1);
      uint8_t want[0x40] = {0};
      for (unsigned i = 0; i < n; i++) want[0x10 + g->b_offset[mode][i & 3]] = ram[0x200 + i];
      expect(!memcmp(ppu_regs + 0x10, want + 0x10, 4), "B-bus registers after the DMA = table's offsets");
      dma_free(s.dma);
    }
}

/* HDMA: bus work per line and per init, for every mode, direct and indirect, through the lines of a table. */
typedef struct { unsigned mode; int indirect; } HdmaCfg;
static void test_hdma_work(void) {
  const DmaShape *h = shape_of(QM_UNIT_DMA_HDMA);
  for (unsigned mode = 0; mode < 8; mode++)
    for (int indirect = 0; indirect < 2; indirect++)
      for (int partner = 0; partner < 2; partner++) {   /* partner: a second, direct channel stays live after this one terminates */
        machine(6000000u, 10, 100);
        memset(ram, 0, sizeof ram);
        /* channel 0: counter 0x02 (data once, hold), counter 0x83 (data each of 3 lines), counter 0x01 (one line), 0x00 end.
         * direct: the data follows its counter; indirect: counters are followed by a 2-byte address into $0400. */
        unsigned p = 0x100;
        const unsigned len = h->unit_bytes[mode];
        static const uint8_t counters[3] = { 0x02, 0x83, 0x01 };
        for (unsigned c = 0; c < 3; c++) {
          ram[p++] = counters[c];
          if (indirect) { ram[p++] = (uint8_t)(0x00 + 0x10 * c); ram[p++] = 0x04; }
          else for (unsigned b = 0; b < len * ((counters[c] & 0x80) ? (counters[c] & 0x7fu) : 1u); b++) ram[p++] = (uint8_t)(c * 16 + b);   /* a repeat counter carries one unit per line */
        }
        ram[p++] = 0x00; if (indirect) ram[p++] = 0x00;
        dma_write(s.dma, 0x4300, (uint8_t)((indirect ? 0x40 : 0) | mode));
        dma_write(s.dma, 0x4301, 0x10);
        dma_write(s.dma, 0x4302, 0x00); dma_write(s.dma, 0x4303, 0x01); dma_write(s.dma, 0x4304, 0x7e);
        dma_write(s.dma, 0x4307, 0x7e);
        uint8_t hdmaen = 1;
        if (partner) {   /* channel 1: direct, mode 0, one long repeat run */
          unsigned q = 0x300; ram[q++] = 0xff; ram[q++] = 1; ram[q++] = 0x00;
          dma_write(s.dma, 0x4310, 0x00); dma_write(s.dma, 0x4311, 0x30);
          dma_write(s.dma, 0x4312, 0x00); dma_write(s.dma, 0x4313, 0x03); dma_write(s.dma, 0x4314, 0x7e);
          hdmaen = 3;
        }
        dma_startDma(s.dma, hdmaen, true);
        /* init: counter 0x02 is non-zero, so never terminated at init */
        uint32_t w = dma_initHdmaWork(s.dma);
        uint32_t want = dma_shape_hdma_init_work(h, indirect, 0, 0) + (partner ? dma_shape_hdma_init_work(h, 0, 0, 0) : 0);
        expect(w == want, "HDMA init work = table");
        /* lines: per-channel state machine of the counters (repeat bit, count, reload at count 0) */
        int rep0 = 0x02, tr0 = 1, term0 = 0, idx0 = 0;
        int rep1 = 0xff, tr1 = 1, term1 = 0;
        for (unsigned line = 0; line < 8 && (!term0 || (partner && !term1)); line++) {
          uint32_t w1 = dma_doHdmaWork(s.dma), exp1 = 0;
          if (!term0) {
            const int transfer = tr0;
            rep0--; tr0 = (rep0 & 0x80) != 0;
            const int reload = (rep0 & 0x7f) == 0;
            int terminated = 0;
            if (reload) { idx0++; terminated = idx0 >= 3; rep0 = terminated ? 0 : counters[idx0]; tr0 = !terminated; }
            exp1 += dma_shape_hdma_line_work(h, mode, indirect, transfer, reload, terminated, partner && !term1);
            if (terminated) term0 = 1;
          }
          if (partner && !term1) {
            const int transfer = tr1;
            rep1--; tr1 = (rep1 & 0x80) != 0;
            const int reload = (rep1 & 0x7f) == 0;
            int terminated = 0;
            if (reload) { terminated = 1; rep1 = 0; }
            exp1 += dma_shape_hdma_line_work(h, 0, 0, transfer, reload, terminated, 0);
            if (terminated) term1 = 1;
          }
          if (w1 != exp1) { fprintf(stderr, "mode %u ind %d partner %d line %u: old %u table %u\n", mode, indirect, partner, line, w1, exp1); expect(0, "HDMA line work = table"); }
        }
        dma_free(s.dma);
      }
  /* the unplaced halt is work + 18 (dma_initHdmaWithClocks / dma_doHdmaWithClocks) */
  expect(dma_shape_hdma_halt_unplaced(h, 24) == 42 && dma_shape_hdma_halt_unplaced(h, 0) == 0, "unplaced HDMA halt = work + 18, none for no work");
}

/* Edges: a slot is cut at any clock (not at slot boundaries) by an HDMA request and by a refresh; IRQ/NMI never. */
static void test_edges(void) {
  const DmaShape *g = shape_of(QM_UNIT_DMA_GENERAL), *h = shape_of(QM_UNIT_DMA_HDMA);
  expect(g->edge_granularity == DMA_EDGE_ANY_CLOCK && h->edge_granularity == DMA_EDGE_NONE, "granularity: general any clock, HDMA atomic");
  expect(!(g->cut_slot & (QM_EVENT_BIT(QM_EVENT_IRQ) | QM_EVENT_BIT(QM_EVENT_NMI))), "no IRQ/NMI cut");
  const uint64_t hd = QM_EVENT_BIT(QM_EVENT_HALT_HDMA), rf = QM_EVENT_BIT(QM_EVENT_HALT_REFRESH);
  expect((g->cut_slot & hd) && (g->cut_slot & rf) && (g->cut_setup & hd) && (g->cut_end & rf), "general DMA cut by HDMA and refresh in every part");
  expect(!h->cut_slot && !h->cut_setup && !h->cut_end, "HDMA is not cut");
  /* find_edge: any clock inside slots, none for an interrupt, none inside HDMA */
  expect(dma_shape_find_edge(g, 13, 8, 100, 120, QM_EVENT_HALT_HDMA) == 13, "HDMA cut lands at its own clock inside a slot");
  expect(dma_shape_find_edge(g, 13, 8, 100, 120, QM_EVENT_IRQ) == UINT64_MAX, "an IRQ never cuts");
  expect(dma_shape_find_edge(h, 13, 8, 100, 120, QM_EVENT_HALT_REFRESH) == UINT64_MAX, "nothing cuts an HDMA");
  /* old core: HDMA-in-DMA cut slot parts (test_hdma_in_dma's setup) leave a stretch that is not a whole slot */
  g_snes_hdma_edge_hook = hdma_hook;
  g_snes_dma_edge_hook = edge_hook;
  const uint64_t line = 9000000u, begin = line + 1040u;
  machine(line, 10, 1000);
  cart.logPublishes = true;
  s.hPos = (uint16_t)(begin - line); s.beamMasterLast = g_cpu.master_cycles = begin;
  ram[0x100] = 0x05; ram[0x101] = 0x44; ram[0x102] = 0x00;
  dma_write(s.dma, 0x4310, 0x00); dma_write(s.dma, 0x4311, 0x26); dma_write(s.dma, 0x4312, 0x00);
  dma_write(s.dma, 0x4313, 0x01); dma_write(s.dma, 0x4314, 0x7e);
  dma_startDma(s.dma, 0x02, true);
  dma_initHdma(s.dma);
  channel_setup(0, 0x0200, 16);
  nrec = 0;
  snes_writeReg(&s, 0x420b, 0x01);
  unsigned partial = 0;
  for (unsigned i = 0; i < nrec; i++)
    if (rec[i].kind == SA1_CPU_CYCLE_DMA && rec[i].address != 0x002100u && rec[i].length != g->slot_clocks) partial++;
  expect(partial >= 2, "the HDMA request cuts a slot at its own clock: two partial slot parts");
  dma_free(s.dma);
  g_snes_hdma_edge_hook = NULL; g_snes_dma_edge_hook = NULL;
}

/* SNESRECOMP_REFRESH_AT_BEAM=1: a refresh point inside the DMA cuts the slot it falls in at the point (any clock). */
static void test_refresh_edge(void) {
  const DmaShape *g = shape_of(QM_UNIT_DMA_GENERAL);
  g_snes_dma_edge_hook = edge_hook;
  for (unsigned phase = 0; phase < 8; phase += 2) {
    const uint64_t line = 8000000u + phase, begin = line + 100, point = line + 538u - (line & 7u);
    uint64_t hs, hl, setup, tail;
    general(begin, 100, 0, &hs, &hl, &setup, &tail);
    const uint64_t setup_end = setup, end_start = setup + g->channel_clocks + 100ull * g->slot_clocks;
    const uint64_t e = dma_shape_find_edge(g, point - hs, setup_end, end_start, hl, QM_EVENT_HALT_REFRESH);
    expect(e == point - hs, "table: the refresh cuts at its own clock");
    unsigned at = 0;
    for (unsigned i = 0; i < nrec; i++) if (rec[i].kind == SA1_CPU_CYCLE_REFRESH && rec[i].start == hs + e && rec[i].length == 40) at++;
    expect(at == 1, "old core: the 40-clock refresh entry starts at the edge the table gives");
  }
  g_snes_dma_edge_hook = NULL;
}

static void test_descriptors(void) {
  device_shape_registry_clear();
  expect(scpu_dma_shapes_register() == 0, "register scpu");
  const QmShapeTable *b = device_shape_find("scpu", SHAPE_REF_BSNES, QM_SHAPE_DMA), *f = device_shape_find("scpu", SHAPE_REF_FPGA, QM_SHAPE_DMA);
  expect(b && f && b != f && b->hash != f->hash && scpu_dma_shapes(SHAPE_REF_BSNES, NULL) != scpu_dma_shapes(SHAPE_REF_FPGA, NULL) && strcmp(b->name, f->name), "own descriptor, storage and hash per reference (the fpga set has the fpga core's values)");
  expect(f && f->hash == scpu_dma_shapes_hash(SHAPE_REF_FPGA), "fpga descriptor hash = table hash");
  expect(b && b->hash == scpu_dma_shapes_hash(SHAPE_REF_BSNES), "descriptor hash = table hash");
  fprintf(stderr, "scpu dma hash %016" PRIx64 "\n", scpu_dma_shapes_hash(SHAPE_REF_BSNES));
  fprintf(stderr, "scpu dma fpga hash %016" PRIx64 "\n", scpu_dma_shapes_hash(SHAPE_REF_FPGA));
  expect(scpu_dma_shapes_hash(SHAPE_REF_BSNES) == PIN_SCPU_DMA_HASH && scpu_dma_shapes_hash(SHAPE_REF_FPGA) == PIN_SCPU_DMA_FPGA_HASH, "the S-CPU DMA table hashes are pinned");
}

int main(int argc, char **argv) {
  const char *mode = argc > 1 ? argv[1] : "";
  snes_set_master_clock_charge_hook(charge);
  if (!strcmp(mode, "refresh")) {
    setenv("SNESRECOMP_REFRESH_AT_BEAM", "1", 1);
    test_refresh_edge();
  } else if (!strcmp(mode, "noalign")) {
    setenv("SNESRECOMP_DMA_ALIGN", "0", 1);
    setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
    const DmaShape *g = shape_of(QM_UNIT_DMA_GENERAL);
    machine(3000000u, 10, 100);
    channel_setup(0, 0x0200, 5);
    uint32_t bytes[1] = { 5 };
    snes_writeReg(&s, 0x420b, 1);
    expect(s_charged == dma_shape_halt_unplaced(g, dma_shape_body_clocks(g, 1, bytes)), "unplaced DMA charge = set-up stand-in (12) + body");
    dma_free(s.dma);
  } else {
    setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
    test_general_table(); test_modes(); test_hdma_work(); test_edges(); test_descriptors();
  }
  if (fails) return 1;
  printf("scpu_dma_shapes_test (%s): PASS\n", *mode ? mode : "main");
  return 0;
}
