/* SA-1 device shape tables (runner/src/snes/shapes/sa1_timing.c) against the old core: sa1.c is included so the register handlers
 * and the reference timer are probed directly. Arithmetic and bit port: read the result with no clock between the write and the
 * read (latency 0); timer: step the reference timer one master clock at a time and take the clock of the first flag for many
 * modes, compared with the table's evaluator; messages: flags and the S-CPU line at the write. Run under both references: sa1.c
 * has no reference branch, the tables share one content. */
#define _POSIX_C_SOURCE 200112L
#define SNESRECOMP_SA1_TIMER_TEST 1
#include "../../runner/src/snes/sa1.c"
#include "shapes/sa1_timing.h"

uint32_t snes_saveload_get_version(void) { return 13; }
/* the log-hash digest is not under test: a stand-in keeps the shared-core dependency of runner/src/sha256.c out of this harness */
void sha256_compute(const uint8_t *data, size_t len, uint8_t out[32]) { (void)data; (void)len; memset(out, 0, 32); }
static int g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

static Sa1 *mk(void) {
  static uint8_t rom[0x10000], bwram[0x2000];
  Sa1 *s = sa1_create(rom, sizeof rom, bwram, sizeof bwram);
  CHECK(s);
  return s;
}
static void wr(Sa1 *s, uint16_t a, uint8_t v) { io_write_sa1(s, a, v); }
static uint64_t result(Sa1 *s) {
  uint64_t r = 0;
  for (unsigned i = 0; i < 5; i++) r |= (uint64_t)io_read_sa1(s, (uint16_t)(0x2306 + i)) << (8 * i);
  return r;
}
static void setab(Sa1 *s, uint16_t a, uint16_t b) { wr(s, 0x2251, (uint8_t)a); wr(s, 0x2252, (uint8_t)(a >> 8)); wr(s, 0x2253, (uint8_t)b); wr(s, 0x2254, (uint8_t)(b >> 8)); }

static void probe_arith(DevRef ref) {
  const DevTable *t = sa1_event_table(ref);
  Sa1 *s = mk();
  const uint64_t clk = s->master_clock;
  wr(s, 0x2250, 0);                      /* multiply */
  wr(s, 0x2251, 0xff); wr(s, 0x2252, 0x7f); wr(s, 0x2253, 0x02); wr(s, 0x2254, 0x00);
  CHECK(result(s) == 0xfffeu && s->master_clock == clk && dev_entry(t, SA1_E_ARITH_MUL)->due == 0 && dev_entry(t, SA1_E_ARITH_MUL)->length == 0);
  wr(s, 0x2250, 1);                      /* divide */
  setab(s, 100, 7);
  CHECK((result(s) & 0xffffffffu) == (14u | (2u << 16)) && s->master_clock == clk && dev_entry(t, SA1_E_ARITH_DIV)->length == 0);
  wr(s, 0x2250, 2);                      /* cumulative */
  setab(s, 3, 5); setab(s, 3, 5);
  CHECK(result(s) == 30 && !(io_read_sa1(s, 0x230b) & 0x80) && s->master_clock == clk && dev_entry(t, SA1_E_ARITH_MAC)->length == 0);
  unsigned ovf = 0;
  for (unsigned i = 0; i < 1100 && !ovf; i++) { setab(s, 0x7fff, 0x7fff); ovf = io_read_sa1(s, 0x230b) & 0x80; }
  CHECK(ovf && s->master_clock == clk);  /* the overflow bit shows at the same instant as the sum */
  /* variable-length port: the pointer moves at once (write, auto-increment off) or after the high-byte read (on) */
  s = mk();
  wr(s, 0x2259, 0x00); wr(s, 0x225a, 0x00); wr(s, 0x225b, 0x00);
  wr(s, 0x2258, 0x05);                   /* length 5, no auto-increment: advance at the write */
  CHECK(s->io.variable_bit == 5 && s->io.variable_address == 0);
  wr(s, 0x2258, 0x80 | 0x0b);            /* auto-increment, length 11 */
  const unsigned b0 = s->io.variable_bit; const uint32_t a0 = s->io.variable_address;
  (void)io_read_sa1(s, 0x230c);
  CHECK(s->io.variable_bit == b0 && s->io.variable_address == a0);
  (void)io_read_sa1(s, 0x230d);
  CHECK(((s->io.variable_address - a0) * 8 + s->io.variable_bit) - b0 == 11u);
}

static void probe_timer(DevRef ref) {
  const DevTable *t = sa1_event_table(ref);
  static const struct { int h, v, lin; unsigned hc, vc; } cfg[] = {
    {1, 0, 0, 50, 0}, {1, 0, 0, 0, 0}, {1, 0, 0, 340, 0}, {1, 0, 0, 341, 0}, {0, 1, 0, 0, 3}, {0, 1, 0, 0, 0}, {0, 1, 0, 0, 261}, {0, 1, 0, 0, 262},
    {1, 1, 0, 100, 2}, {1, 1, 0, 0, 2}, {1, 1, 0, 7, 0}, {1, 1, 0, 0, 0},
    {1, 0, 1, 450, 0}, {1, 0, 1, 511, 0}, {0, 1, 1, 0, 5}, {0, 1, 1, 0, 0}, {1, 1, 1, 300, 3}, {0, 1, 1, 0, 511}, {0, 1, 1, 0, 512},
  };
  for (unsigned c = 0; c < sizeof cfg / sizeof cfg[0]; c++) {
    Sa1 *s = mk();
    s->io.timer_h_enable = cfg[c].h; s->io.timer_v_enable = cfg[c].v; s->io.timer_linear = cfg[c].lin;
    s->io.h_count_target = (uint16_t)cfg[c].hc; s->io.v_count_target = (uint16_t)cfg[c].vc;
    wr(s, 0x2211, 0);
    CHECK(s->h_counter == 0 && s->v_counter == 0);
    const uint64_t want = sa1_timer_first_match(ref, cfg[c].h, cfg[c].v, cfg[c].hc, cfg[c].vc, cfg[c].lin);
    uint64_t got = UINT64_MAX;
    const uint64_t limit = 2u * 512u * 2048u + 10u;
    uint64_t n = 0;
    while (n < limit) {
      /* big jumps while far from the answer keep the run short; single steps near it give the exact clock */
      uint32_t step = 1;
      if (want != UINT64_MAX && want > n + 4096u) step = (uint32_t)(want - n - 4096u > 100000u ? 100000u : want - n - 4096u);
      if (want == UINT64_MAX) step = 100000u;
      Sa1 before = *s;
      timer_advance_reference(s, step);
      n += step;
      if (s->io.timer_irq_flag) {
        if (step > 1) { *s = before; n -= step; step = 1; /* redo one clock at a time */
          for (uint32_t k = 0; k < before.io.timer_linear * 0 + 1000000u; k++) { timer_advance_reference(s, 1); n++; if (s->io.timer_irq_flag) break; }
        }
        got = n;
        break;
      }
    }
    if (got != want) fprintf(stderr, "cfg %u: got %llu want %llu\n", c, (unsigned long long)got, (unsigned long long)want);
    CHECK(got == want);
    /* the same configuration in the native span timer: equal flag clock (timer_span_test proves the general case) */
    if (want != UINT64_MAX) {
      Sa1 *n2 = mk();
      n2->io.timer_h_enable = cfg[c].h; n2->io.timer_v_enable = cfg[c].v; n2->io.timer_linear = cfg[c].lin;
      n2->io.h_count_target = (uint16_t)cfg[c].hc; n2->io.v_count_target = (uint16_t)cfg[c].vc;
      wr(n2, 0x2211, 0);
      timer_advance_native(n2, (uint32_t)want - 1u); CHECK(!n2->io.timer_irq_flag);
      timer_advance_native(n2, 1u); CHECK(n2->io.timer_irq_flag);
    }
  }
  CHECK(dev_entry(t, SA1_E_TIMER_READ_LATCH)->due == 0);
  /* $2302 latches H as count >> 2 */
  Sa1 *s = mk(); wr(s, 0x2211, 0); timer_advance_reference(s, 403);
  CHECK(io_read_sa1(s, 0x2302) == 100 && (io_read_sa1(s, 0x2303) | io_read_sa1(s, 0x2304)) == 0);
}

static void probe_messages(DevRef ref) {
  const DevTable *t = sa1_event_table(ref);
  Sa1 *s = mk();
  io_write_cpu(s, 0x2200, 0x80);                  /* S-CPU -> SA-1 IRQ */
  CHECK(s->io.sa1_irq_flag && (io_read_sa1(s, 0x2301) & 0x80) && dev_entry(t, SA1_E_MSG_SCPU_TO_SA1_IRQ)->due == 0);
  io_write_cpu(s, 0x2200, 0x10);
  CHECK(s->io.sa1_nmi_flag && dev_entry(t, SA1_E_MSG_SCPU_TO_SA1_NMI)->due == 0);
  io_write_sa1(s, 0x220b, 0x90);
  CHECK(!s->io.sa1_irq_flag && !s->io.sa1_nmi_flag && dev_entry(t, SA1_E_MSG_FLAG_CLEAR)->due == 0);
  io_write_cpu(s, 0x2201, 0x80);                  /* enable the SA-1 -> S-CPU IRQ */
  CHECK(!sa1_irq_line_now(s));
  io_write_sa1(s, 0x2209, 0x80);
  CHECK(s->io.cpu_irq_flag && sa1_irq_line_now(s) && (io_read_cpu(s, 0x2300, 0) & 0x80) && dev_entry(t, SA1_E_MSG_SA1_TO_SCPU_IRQ)->due == 0);
  io_write_cpu(s, 0x2202, 0x80);
  CHECK(!s->io.cpu_irq_flag && !sa1_irq_line_now(s));
  CHECK(dev_entry(t, SA1_E_SYNC_MARGIN)->length == SA1_LAZY_MARGIN && dev_entry(t, SA1_E_CYCLE)->length == SA1_MASTER_CLOCKS_PER_CPU_CYCLE);
}

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "bsnes";
  const DevRef ref = !strcmp(name, "fpga") ? DEV_REF_FPGA : DEV_REF_BSNES;
  setenv("SNESRECOMP_TIMING_REF", name, 1);
  probe_arith(ref);
  probe_timer(ref);
  probe_messages(ref);
  const QmShapeTable *q = sa1_event_shapes(ref);
  CHECK(q->cls == QM_SHAPE_EVENT && q->count == SA1_E_COUNT && qm_shape_lookup(q, SA1_E_TIMER_FLAG, 0) && !qm_shape_lookup(q, SA1_E_COUNT, 0));
  CHECK(sa1_event_shapes(DEV_REF_BSNES)->hash == sa1_event_shapes(DEV_REF_FPGA)->hash);
  printf("sa1 events hash %016llx\n", (unsigned long long)q->hash);
  CHECK(q->hash == 0x0befa6836478f8d9ull);   /* pinned */
  printf("sa1 timing [%s]: %d checks PASS\n", name, g_checks);
  return 0;
}
