/* sa1_quiescent: when nothing the SA-1 does or has pending can change what
 * the S-CPU sees. The core is included so the test can set its state. */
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
  Sa1 *s = sa1_create(rom, sizeof rom, bw, sizeof bw);
  check(sa1_quiescent(NULL), "no SA-1");
  check(sa1_quiescent(s), "reset at power-on");
  s->io.sa1_reset = false;
  check(!sa1_quiescent(s), "running CPU");
  s->io.sa1_ready = true;
  check(sa1_quiescent(s), "held by the wait bit");
  s->io.sa1_ready = false;

  s->cpu->stopped = true;
  check(sa1_quiescent(s), "STP");
  s->deferred = true;
  check(!sa1_quiescent(s), "STP but the model is behind (deferred sync)");
  s->deferred = false;
  s->cpu->stopped = false;

  s->cpu->waiting = true;
  check(sa1_quiescent(s), "WAI with nothing to wake it");
  s->io.timer_h_enable = true;
  check(!sa1_quiescent(s), "WAI with the H timer armed");
  s->io.timer_h_enable = false; s->io.timer_v_enable = true;
  check(!sa1_quiescent(s), "WAI with the V timer armed");
  s->io.timer_v_enable = false;
  s->cpu->irqWanted = true;
  check(!sa1_quiescent(s), "WAI with an IRQ wanted");
  s->cpu->irqWanted = false;
  s->io.sa1_irq_enable = true; s->io.sa1_irq_flag = true;
  check(!sa1_quiescent(s), "WAI with an enabled S-CPU-raised flag set");
  s->io.sa1_irq_flag = false; s->io.sa1_irq_enable = false;
  s->dma.active = true;
  check(!sa1_quiescent(s), "WAI during a DMA");
  s->dma.active = false;
  s->dma.kind = 1;
  check(!sa1_quiescent(s), "DMA not yet retired");
  s->dma.kind = 0;
  check(sa1_quiescent(s), "WAI again");

  s->io.cpu_irq_enable = true; s->io.cpu_irq_flag = true;
  check(!sa1_quiescent(s), "the S-CPU's IRQ line is asserted");
  s->io.sa1_reset = true;
  check(!sa1_quiescent(s), "the S-CPU's IRQ line is asserted, even in reset");
  s->io.cpu_irq_flag = false;
  check(sa1_quiescent(s), "reset, line clear");
  sa1_destroy(s);
  if (!fails) puts("sa1_quiet_test: ok");
  return fails ? 1 : 0;
}
