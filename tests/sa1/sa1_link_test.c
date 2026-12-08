/* The SA-1's side of the two-way queue: the S-CPU's IRQ line changes are announced on the chip's link at the SA-1's own clock
 * (update_snes_irq): a flag the SA-1 raises, a flag or an enable the S-CPU writes. Entries are consumed at their time; a pulse
 * nobody consumed is cut. The core is included so the test can drive the register writes. */
#include "../../runner/src/snes/sa1.c"

uint32_t snes_saveload_get_version(void) { return 13; }
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx,
                                   uint8_t e, unsigned cycles) {
  (void)processor; (void)pc; (void)mx; (void)e; (void)cycles;
}

static int fails;
static void check(int ok, const char *what) {
  if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}

int main(void) {
  static uint8_t rom[0x100000], bw[0x8000];
  static AnnounceChannel link;
  Sa1 *s = sa1_create(rom, sizeof rom, bw, sizeof bw);
  memset(&link, 0, sizeof link);
  sa1_set_link(s, &link);

  s->sync_clock = 1000;
  io_write_sa1(s, 0x2209, 0x80);                       /* the SA-1 raises its flag, the S-CPU has not enabled it: no line */
  check(link.count == 0, "a flag raised with the enable clear is no line change");
  io_write_cpu(s, 0x2201, 0x80);                       /* the S-CPU enables it: the line rises at that clock */
  check(link.count == 1 && announce_irq_due(&link) == 1000, "the enable makes the line rise at the S-CPU write's clock");
  check(announce_consume_level(&link, 999) == 0, "not due before its time");
  check(announce_consume_level(&link, 1000) == 1 && link.wire == 1, "consumed at its time");
  check(sa1_irq_line_now(s), "the polled line agrees");

  s->sync_clock = 1500;
  io_write_cpu(s, 0x2202, 0x80);                       /* the S-CPU clears the flag: the line falls */
  check(link.count == 1 && announce_irq_due(&link) == 1500, "the clear is announced at its clock");
  check(announce_consume_level(&link, 1500) == 0 && !sa1_irq_line_now(s), "consumed: the line is low");

  s->sync_clock = 2000;
  io_write_sa1(s, 0x2209, 0x80);                       /* a raise, then a clear before the S-CPU consumed it: nothing could see the pulse */
  s->sync_clock = 2100;
  io_write_cpu(s, 0x2202, 0x80);
  check(link.count == 0 && link.wire == 0, "an unconsumed pulse is cut");

  /* the character-conversion DMA flag is the second source of the same line */
  s->sync_clock = 3000;
  io_write_cpu(s, 0x2201, 0x20 | 0x80);
  dma_cc1_begin(s);
  check(link.count == 1 && link.e[link.head].value == 1 && link.e[link.head].time == 3000, "the DMA flag raises the line at the SA-1's clock");
  (void)announce_consume_level(&link, 3000);
  io_write_cpu(s, 0x2202, 0x20);                       /* clears the DMA flag only: the line falls */
  check(sa1_irq_line_now(s) == false && announce_irq_due(&link) == 3000, "clearing the DMA flag lowers the line (entry never earlier than the frontier)");
  (void)announce_consume_level(&link, 3000);

  /* no link (SNESRECOMP_TWO_WAY=0): nothing is published, nothing else changes */
  sa1_set_link(s, NULL);
  link.count = 0;
  io_write_sa1(s, 0x2209, 0x80);
  check(link.count == 0 && sa1_irq_line_now(s), "without a link the line is the flags alone");

  sa1_destroy(s);
  if (!fails) puts("sa1_link_test: ok");
  return fails ? 1 : 0;
}
