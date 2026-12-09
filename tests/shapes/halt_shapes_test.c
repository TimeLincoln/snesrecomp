/* The S-CPU's halt shapes (runner/src/snes/shapes/halt_shapes.c) against the old core, per timing reference: refresh length and point rule
 * (snes_next_refresh, the short line, the refresh entry inside a DMA), the HDMA line and init positions (the bridge's request hook sees the
 * trigger), their lengths (placed: align + set-up + work + tail, from the HDMA unit shape; unplaced: work + 18), and the delay the HDMA init
 * event gives a general DMA start. The edge rules against the access in flight are probed in halt_edge_test.c.
 *   no argument: the positions and lengths   "refresh": REFRESH_AT_BEAM=1 cases   (each under SNESRECOMP_TIMING_REF=bsnes and =fpga) */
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
__attribute__((unused)) static bool hdma_hook(uint64_t trigger, uint64_t *start, uint32_t *preempted) {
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
#include "snes/shapes/halt_shapes.h"
#include <inttypes.h>

#define PIN_HALT_BSNES_HASH 0x6ead4965eaac9873ull
#define PIN_HALT_FPGA_HASH 0xb554db29c6ebc28eull

static const HaltShape *H(ShapeRef ref, HaltRole role) { unsigned n; const HaltShape *t = scpu_halt_shapes(ref, &n); return halt_shape_find(t, n, role); }
static const DmaShape *D(uint8_t kind) { unsigned n; const DmaShape *t = scpu_dma_shapes(SHAPE_REF_BSNES, &n); return dma_shape_find(t, n, kind); }

extern Snes *g_snes;
static uint64_t old_next_refresh(uint64_t line, unsigned v, bool parity, uint64_t after) {
  memset(&s, 0, sizeof s);
  s.vPos = (uint16_t)v; s.hPos = 0; s.fieldParity = parity; s.beamMasterLast = line;
  return snes_next_refresh(&s, after);
}

static void test_refresh_point(ShapeRef ref) {
  const HaltShape *r = H(ref, HALT_ROLE_REFRESH);
  expect(r && r->length_clocks == 40 && r->pos_base == 538, "refresh row");
  for (unsigned phase = 0; phase < 8; phase++)
    for (unsigned k = 0; k < 4; k++) {
      const uint64_t line = 8000000u + phase + 1364u * k;
      const uint64_t afters[] = { line, line + 100, line + 537 - (line & 7), line + 538 - (line & 7) - 1, line + 538 - (line & 7), line + 1363 };
      for (unsigned i = 0; i < sizeof afters / sizeof *afters; i++) {
        const uint64_t want = halt_shape_next_point(r, line, 1364, afters[i]), got = old_next_refresh(line, 10, false, afters[i]);
        if (want != got) fprintf(stderr, "line %llu after %llu: old %llu table %llu\n", (unsigned long long)line, (unsigned long long)afters[i], (unsigned long long)got, (unsigned long long)want);
        expect(want == got, "refresh point = table rule");
      }
    }
  /* the short line: V=240 of a field with the parity set lasts 1360 */
  for (unsigned phase = 0; phase < 8; phase += 2) {
    const uint64_t line = 9000000u + phase;
    const uint32_t len = halt_shape_line_clocks(r, 240, 1, 0, 1);
    expect(len == 1360 && halt_shape_line_clocks(r, 240, 0, 0, 1) == 1364 && halt_shape_line_clocks(r, 240, 1, 1, 1) == 1364 && halt_shape_line_clocks(r, 10, 1, 0, 1) == 1364, "line lengths");
    const uint64_t after = line + 538 - (line & 7);
    const uint64_t want = halt_shape_next_point(r, line, len, after), got = old_next_refresh(line, 240, true, after);
    expect(want == got, "the point after the short line's own is on the next line, 1360 later");
  }
}

/* The request hook sees where the walk asks for the HDMA: hdma_run as in tests/dma/dma_edge_test.c (a table of 5 one-byte lines). */
static uint64_t s_hline, s_htrig, s_hafter; static uint32_t s_hcc; static bool s_hknown;
static bool my_hdma_hook(uint64_t trigger, uint64_t *start, uint32_t *preempted) {
  s_htrig = trigger;
  if (!s_hknown) return false;
  *start = trigger + s_hafter; *preempted = s_hcc; return true;
}
static uint64_t hdma_probe(unsigned v, unsigned h, uint32_t walk, int indirect_unused) {
  (void)indirect_unused;
  machine(s_hline, v, h);
  s.hdmaBeamOff = false;
  ram[0x100] = 0x05; ram[0x101] = 0x44; ram[0x102] = 0x00;
  dma_write(s.dma, 0x4300, 0x00); dma_write(s.dma, 0x4301, 0x26);
  dma_write(s.dma, 0x4302, 0x00); dma_write(s.dma, 0x4303, 0x01); dma_write(s.dma, 0x4304, 0x7e);
  dma_startDma(s.dma, 0x01, true);
  dma_initHdma(s.dma);
  s_charged = 0; s_htrig = 0;
  snes_sync_master_clock(&s, g_cpu.master_cycles + walk);
  dma_free(s.dma);
  return s_charged;
}

static void test_hdma_halts(ShapeRef ref) {
  const HaltShape *ln = H(ref, HALT_ROLE_HDMA_LINE), *in = H(ref, HALT_ROLE_HDMA_INIT);
  const DmaShape *hd = D(QM_UNIT_DMA_HDMA);
  g_snes_hdma_edge_hook = my_hdma_hook;
  /* line: request at H = 1104; work = one live channel, mode 0, a transfer line: 8 + 8 */
  const uint32_t line_work = dma_shape_hdma_line_work(hd, 0, 0, 1, 0, 0, 0);
  s_hline = 2000000u;
  s_hknown = false;
  expect(hdma_probe(10, 1000, 200, 0) == dma_shape_hdma_halt_unplaced(hd, line_work) && s_htrig == s_hline + ln->pos_base, "HDMA line: request at the table's H, unplaced halt = work + 18");
  s_hknown = true;
  for (s_hafter = 0; s_hafter < 16; s_hafter += 2)
    for (s_hcc = 6; s_hcc <= 12; s_hcc += 2) {
      if (s_hcc == 10) continue;
      const uint64_t got = hdma_probe(10, 1000, 200, 0);
      const uint64_t want = dma_shape_halt_clocks(hd, s_hline + ln->pos_base + s_hafter, line_work, s_hcc, NULL, NULL);
      expect(s_htrig == s_hline + ln->pos_base && got == want, "HDMA line: placed halt = align + set-up + work + tail");
    }
  /* field init at line 0 (V=261 crossing): H = 12 + (line 0 start & 7); work = one table load (8) */
  const uint32_t init_work = dma_shape_hdma_init_work(hd, 0, 0, 0);
  for (unsigned phase = 0; phase < 8; phase += 2) {
    const unsigned h = 1300u;
    s_hline = 2000000u + phase;
    const uint64_t line0 = s_hline + 1364u;
    const uint64_t request = halt_shape_point_on_line(in, line0);
    s_hknown = false;
    expect(hdma_probe(261, h, (uint32_t)(request - s_hline) - h, 0) == dma_shape_hdma_halt_unplaced(hd, init_work) && s_htrig == request, "HDMA init: request at the table's point, unplaced = work + 18");
    s_hknown = true; s_hafter = 6; s_hcc = 8;
    expect(hdma_probe(261, h, (uint32_t)(request - s_hline) - h + 40u, 0) == dma_shape_halt_clocks(hd, request + 6u, init_work, 8, NULL, NULL), "HDMA init: placed halt");
  }
  g_snes_hdma_edge_hook = NULL;
}

/* The HDMA init event delays a pending general DMA start in the OLD core (snes.c $420B handler, a MesenCE measurement). bsnes has no such rule: its
 * dmaEdge() serves a pending HDMA and a pending DMA together, HDMA first (cpu/timing.cpp:179-202), so the bsnes row carries no delay (the fpga row keeps the
 * old core's). The old core's own values are checked here against the fpga row as the model of that rule; the departure is counted. */
static void test_dma_start_delay(ShapeRef ref) {
  const HaltShape *in = H(ref, HALT_ROLE_HDMA_INIT), *old = H(SHAPE_REF_FPGA, HALT_ROLE_HDMA_INIT);
  g_snes_dma_edge_hook = edge_hook;
  unsigned seen[3] = {0, 0, 0}, departs = 0;
  for (unsigned phase = 0; phase < 8; phase += 2)
    for (int off = -100; off < 90; off += 2) {   /* before line 0 (V=261) and after it (V=0) */
      const uint64_t line0 = 7000000u + phase, begin = line0 + (uint64_t)(int64_t)off;
      if (off >= 0) machine(line0, 0, (unsigned)off); else machine(line0 - 1364u, 261, (unsigned)(1364 + off));
      channel_setup(0, 0x0200, 3);
      snes_writeReg(&s, 0x420b, 1);
      const uint64_t start0 = begin + 24 + 6;
      const uint64_t ev = halt_shape_point_on_line(in, line0);
      const uint32_t delay_old = halt_shape_dma_start_delay(old, ev, start0 - 6 - 6, start0 - 6, start0);
      const uint32_t delay = halt_shape_dma_start_delay(in, ev, start0 - 6 - 6, start0 - 6, start0);
      seen[delay_old == 0 ? 0 : delay_old == 6 ? 1 : 2]++;
      if (!(nrec && rec[0].kind == SA1_CPU_CYCLE_HALT && rec[0].start == start0 + delay_old)) {
        fprintf(stderr, "phase %u off %d: old start %llu model %llu\n", phase, off, nrec ? (unsigned long long)rec[0].start : 0ull, (unsigned long long)(start0 + delay_old));
        expect(0, "the old core's DMA start = write + edge + its init-event delay");
      }
      expect(delay == 0, "the bsnes table has no init-event delay");
      if (delay != delay_old) departs++;
      dma_free(s.dma);
    }
  fprintf(stderr, "delay grid (old core): none %u, 6: %u, 12: %u; the bsnes table differs at %u points\n", seen[0], seen[1], seen[2], departs);
  expect(seen[0] && seen[1] && seen[2], "the probe grid hits no delay, 6 and 12");
  g_snes_dma_edge_hook = NULL;
}

/* A refresh inside a DMA: its entry is the table's length, and it adds that to the charge. */
static void test_refresh_in_dma(ShapeRef ref) {
  const HaltShape *r = H(ref, HALT_ROLE_REFRESH);
  g_snes_dma_edge_hook = edge_hook;
  for (unsigned phase = 0; phase < 8; phase += 2) {
    const uint64_t line = 8000000u + phase, begin = line + 100;
    uint64_t hs, hl, setup, tail;
    general(begin, 100, 0, &hs, &hl, &setup, &tail);
    unsigned found = 0;
    for (unsigned i = 0; i < nrec; i++)
      if (rec[i].kind == SA1_CPU_CYCLE_REFRESH) { found++; expect(rec[i].length == r->length_clocks && rec[i].start == halt_shape_point_on_line(r, line), "refresh entry: table length at the table's point"); }
    expect(found == 1 && s_charged == hl + r->length_clocks, "the refresh adds the table's length to the charge");
  }
  g_snes_dma_edge_hook = NULL;
}

static void test_descriptors(void) {
  device_shape_registry_clear();
  expect(scpu_halt_shapes_register() == 0, "register scpu halts");
  const QmShapeTable *b = device_shape_find("scpu", SHAPE_REF_BSNES, QM_SHAPE_HALT), *f = device_shape_find("scpu", SHAPE_REF_FPGA, QM_SHAPE_HALT);
  expect(b && f && b->hash == scpu_halt_shapes_hash(SHAPE_REF_BSNES) && f->hash == scpu_halt_shapes_hash(SHAPE_REF_FPGA) && b->hash != f->hash && scpu_halt_shapes(SHAPE_REF_BSNES, NULL) != scpu_halt_shapes(SHAPE_REF_FPGA, NULL), "own descriptor, table and hash per reference");
  fprintf(stderr, "halt hashes bsnes %016" PRIx64 " fpga %016" PRIx64 "\n", scpu_halt_shapes_hash(SHAPE_REF_BSNES), scpu_halt_shapes_hash(SHAPE_REF_FPGA));
  expect(scpu_halt_shapes_hash(SHAPE_REF_BSNES) == PIN_HALT_BSNES_HASH && scpu_halt_shapes_hash(SHAPE_REF_FPGA) == PIN_HALT_FPGA_HASH, "the halt table hashes are pinned");
  /* the differences between the references, as columns */
  unsigned n; const HaltShape *tb = scpu_halt_shapes(SHAPE_REF_BSNES, &n), *tf = scpu_halt_shapes(SHAPE_REF_FPGA, &n);
  expect(halt_shape_native_modeled(&tb[0]) == 1 && halt_shape_native_modeled(&tf[0]) == 0, "refresh: the bsnes row is bsnes's own rule (check lead 4, published mid-read); the fpga row keeps the old core's columns beside the fpga's native ones (check lead, publication)");
  expect(tb[2].native_seen_read_lead == tb[2].seen_check_read_lead && tf[2].native_seen_read_lead != tf[2].seen_check_read_lead, "HDMA line: the old core's 4-before-read-end check is bsnes's rule, not the fpga's");
}

int main(int argc, char **argv) {
  const char *mode = argc > 1 ? argv[1] : "";
  /* the old core is the reference of the BSNES table whatever the environment says (it never reads the reference for the S-CPU halts); the fpga table
   * takes the fpga core's values and is checked in fpga_values_test.c */
  const ShapeRef ref = SHAPE_REF_BSNES;
  setenv("SNESRECOMP_SHORT_LINE", "1", 1);   /* read once by snes.c: the short line is on for the whole run */
  snes_set_master_clock_charge_hook(charge);
  if (!strcmp(mode, "refresh")) {
    setenv("SNESRECOMP_REFRESH_AT_BEAM", "1", 1);
    test_refresh_in_dma(ref);
  } else {
    setenv("SNESRECOMP_REFRESH_AT_BEAM", "1", 1);
    test_refresh_point(ref);
    setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
    test_hdma_halts(ref);
    test_dma_start_delay(ref);
    test_descriptors();
  }
  if (fails) return 1;
  printf("halt_shapes_test (%s, %s): PASS\n", *mode ? mode : "main", shape_ref_name(ref));
  return 0;
}
