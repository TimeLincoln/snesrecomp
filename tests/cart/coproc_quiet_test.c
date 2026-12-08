/* cart_coproc_quiet_until: per chip, "idle" is unlimited, "running" is `now`,
 * and the DSP's next status change bounds a pending HLE delay. The chip sources
 * are included so the tests can set internal state directly. */
#include "../../runner/src/snes/superfx.c"
#define kSnesMasterHz kSnesMasterHz_cx4
#include "../../runner/src/snes/cx4.c"
#undef kSnesMasterHz
#include "../../runner/src/snes/dsp1.c"
#include "../../runner/src/snes/sdd1.c"
#include "../../runner/src/snes/cart.c"

/* sa1.c reads the savestate version (snes.c); these tests save none. */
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

static void test_sdd1(void) {
  static uint8_t rom[0x100000];
  Sdd1 *s = sdd1_create(rom, sizeof rom, NULL, 0);
  check(sdd1_quiet_until(s, 100) == UINT64_MAX, "sdd1 idle is unlimited");
  s->dma_state[3].active = true;
  check(sdd1_quiet_until(s, 100) == 100, "sdd1 DMA session open -> now");
  s->dma_state[3].active = false;
  s->r4800 = s->r4801 = 0xff;
  check(sdd1_quiet_until(s, 100) == UINT64_MAX, "sdd1 enabled but no session is unlimited");
  sdd1_dma_init(s, 2, 0xC00000, 16);
  check(sdd1_quiet_until(s, 100) == 100, "sdd1 sdd1_dma_init opens a session");
  sdd1_destroy(s);
}

static void test_cx4(void) {
  static uint8_t rom[0x100000], ram[0x2000];
  Cx4 *c = cx4_create(rom, sizeof rom, ram, sizeof ram);
  check(cx4_quiet_until(c, 100) == UINT64_MAX, "cx4 halted is unlimited");
  c->io.halt = 0;
  check(cx4_quiet_until(c, 100) == 100, "cx4 running -> now");
  c->io.halt = 1;
  c->io.dma.enable = 1;
  check(cx4_quiet_until(c, 100) == 100, "cx4 DMA -> now");
  c->io.dma.enable = 0; c->io.cache.enable = 1;
  check(cx4_quiet_until(c, 100) == 100, "cx4 cache load -> now");
  c->io.cache.enable = 0; c->io.suspend.enable = 1;
  check(cx4_quiet_until(c, 100) == 100, "cx4 suspended -> now");
  c->io.suspend.enable = 0; c->irq_line = 1;
  check(cx4_quiet_until(c, 100) == 100, "cx4 IRQ asserted -> now");
  c->irq_line = 0; c->io.lock = 1;
  check(cx4_quiet_until(c, 100) == 100, "cx4 locked -> now");
  c->io.lock = 0;
  check(cx4_quiet_until(c, 100) == UINT64_MAX, "cx4 idle again is unlimited");
  /* the register path that starts it: $7F4F with the DSP halted */
  cx4_write(c, 0x7f4f, 0);
  check(cx4_quiet_until(c, 100) == 100, "cx4 started by $7F4F -> now");
  cx4_destroy(c);
}

static void test_superfx(void) {
  static uint8_t rom[0x10000], ram[0x10000];
  SuperFx *f = superfx_create(rom, sizeof rom, ram, sizeof ram);
  check(superfx_quiet_until(f, 100) == UINT64_MAX, "gsu stopped is unlimited");
  f->sfr |= SFR_G;
  check(superfx_quiet_until(f, 100) == 100, "gsu running -> now");
  f->sfr &= (uint16_t)~SFR_G;
  f->romcl = 3;
  check(superfx_quiet_until(f, 100) == 100, "gsu ROM access pending -> now");
  f->romcl = 0; f->ramcl = 3;
  check(superfx_quiet_until(f, 100) == 100, "gsu RAM write pending -> now");
  f->ramcl = 0; f->irq_pending = true;
  check(superfx_quiet_until(f, 100) == 100, "gsu IRQ pending -> now");
  f->irq_pending = false;
  check(superfx_quiet_until(f, 100) == UINT64_MAX, "gsu idle again is unlimited");
  superfx_cpu_write_io(f, 0x301f, 0);   /* writing R15 starts it */
  check(superfx_quiet_until(f, 100) == 100, "gsu started by R15 write -> now");
  superfx_destroy(f);
}

static uint32_t jump_op(unsigned brch, unsigned target) {
  return (2u << 22) | ((uint32_t)brch << 13) | ((target & 0x7ffu) << 2);
}

static void test_dsp1_lle(void) {
  Dsp1 *d = dsp1_create();
  d->hle_active = 0;
  check(dsp1_quiet_until(d, 100) == UINT64_MAX, "dsp1 without firmware is unlimited");
  d->firmware_ok = 1;
  d->r.pc = 5;
  d->programROM[5] = jump_op(0x0be, 5);                  /* JRQM self */
  d->r.sr.rqm = 1;
  check(dsp1_quiet_until(d, 100) == UINT64_MAX, "dsp1 JRQM self, RQM set: waiting for the host");
  d->r.sr.rqm = 0;
  check(dsp1_quiet_until(d, 100) == 100, "dsp1 JRQM self, RQM clear: leaves the loop -> now");
  d->programROM[5] = jump_op(0x0bc, 5);                  /* JNRQM self */
  check(dsp1_quiet_until(d, 100) == UINT64_MAX, "dsp1 JNRQM self, RQM clear: waiting");
  d->r.sr.rqm = 1;
  check(dsp1_quiet_until(d, 100) == 100, "dsp1 JNRQM self, RQM set -> now");
  d->programROM[5] = jump_op(0x0bc, 6);
  d->r.sr.rqm = 0;
  check(dsp1_quiet_until(d, 100) == 100, "dsp1 jump elsewhere -> now");
  d->programROM[5] = jump_op(0x100, 5);                  /* JMP self */
  check(dsp1_quiet_until(d, 100) == UINT64_MAX, "dsp1 JMP self is unlimited");
  d->programROM[5] = 0;                                  /* an OP instruction */
  check(dsp1_quiet_until(d, 100) == 100, "dsp1 executing a program -> now");
  dsp1_destroy(d);
}

static void test_dsp1_hle(void) {
  Dsp1 *d = dsp1_create();
  d->hle_active = 1;
  d->last_master = 1000;
  d->frac = 0;
  d->hle.delay_cycles = 0;
  check(dsp1_quiet_until(d, 1000) == UINT64_MAX, "dsp1 HLE with no delay waits on the host");
  d->hle.delay_cycles = 76;                    /* 76 DSP cycles = 215 master clocks (ceil) */
  const uint64_t at = dsp1_quiet_until(d, 1000);
  /* the first delta whose cycle count reaches the delay, as dsp1_sync computes it */
  uint64_t delta = 0;
  while ((delta * 7600000ull) / 21477272ull < 76) delta++;
  check(at == 1000 + delta, "dsp1 HLE delay ends at last_master + ceil(delay*master/dsp)");
  d->frac = 20000000;                          /* the carried remainder shortens it */
  uint64_t d2 = 0;
  while ((d2 * 7600000ull + 20000000ull) / 21477272ull < 76) d2++;
  check(dsp1_quiet_until(d, 1000) == 1000 + d2, "dsp1 HLE delay counts the fraction");
  check(dsp1_quiet_until(d, 5000) == 5000, "dsp1 HLE delay already due -> now");
  /* the bound is exact: syncing to it raises RQM, one clock before does not */
  d->frac = 0; d->hle.delay_cycles = 76; d->r.sr.rqm = 0;
  dsp1_sync(d, 1000 + delta - 1);
  check(d->r.sr.rqm == 0 && d->hle.delay_cycles != 0, "dsp1 HLE: not ready one clock before");
  dsp1_sync(d, 1000 + delta);
  check(d->r.sr.rqm == 1 && d->hle.delay_cycles == 0, "dsp1 HLE: ready at the bound");
  dsp1_destroy(d);
}

static void test_cart(void) {
  static uint8_t rom[0x100000], ram[0x10000];
  Cart cart; memset(&cart, 0, sizeof cart);
  check(cart_coproc_quiet_until(&cart, 7) == UINT64_MAX, "no coprocessor is unlimited");
  check(cart_coproc_quiet_until(NULL, 7) == UINT64_MAX, "null cart is unlimited");
  cart.sdd1 = sdd1_create(rom, sizeof rom, NULL, 0);
  cart.cx4 = cx4_create(rom, sizeof rom, ram, 0x2000);
  cart.superfx = superfx_create(rom, sizeof rom, ram, sizeof ram);
  cart.dsp1 = dsp1_create();
  cart.dsp1->hle_active = 1;
  check(cart_coproc_quiet_until(&cart, 7) == UINT64_MAX, "all idle is unlimited");
  cart.dsp1->last_master = 100; cart.dsp1->hle.delay_cycles = 76;
  const uint64_t dq = dsp1_quiet_until(cart.dsp1, 7);
  check(cart_coproc_quiet_until(&cart, 7) == dq && dq > 100, "the earliest chip wins (dsp1 delay)");
  cart.cx4->io.halt = 0;
  check(cart_coproc_quiet_until(&cart, 7) == 7, "a running chip wins over a finite one");
  cart.cx4->io.halt = 1;
  /* SA-1: held in reset at power-on; the S-CPU releases it through $2200 */
  static uint8_t bw[0x8000];
  cart.sa1 = sa1_create(rom, sizeof rom, bw, sizeof bw);
  check(cart_coproc_quiet_until(&cart, 7) == dq, "SA-1 in reset adds no bound");
  sa1_cpu_write(cart.sa1, 0, 0x2200, 0x00);            /* run */
  check(cart_coproc_quiet_until(&cart, 7) == 7, "a released SA-1 -> now");
  sa1_cpu_write(cart.sa1, 0, 0x2200, 0x40);            /* held by the wait bit */
  check(cart_coproc_quiet_until(&cart, 7) == dq, "a held SA-1 adds no bound");
  sa1_cpu_write(cart.sa1, 0, 0x2200, 0x20);            /* reset */
  check(cart_coproc_quiet_until(&cart, 7) == dq, "an SA-1 in reset adds no bound");
  /* A loop that only reads the APU ports or the beam registers (the port wait, the beam wait) is bounded by the chips' IRQ lines,
   * not by an SA-1 that runs: with both of its S-CPU IRQ enables clear the line stays low however the SA-1 runs. */
  sa1_cpu_write(cart.sa1, 0, 0x2200, 0x00);            /* run */
  check(cart_coproc_quiet_until(&cart, 7) == 7, "running SA-1 bounds a loop that reads shared memory");
  check(cart_coproc_irq_quiet_until(&cart, 7) == dq, "running SA-1, IRQ enables clear: the IRQ horizon is the other chips'");
  sa1_cpu_write(cart.sa1, 0, 0x2200, 0x20);
  sa1_destroy(cart.sa1);
}

int main(void) {
  test_sdd1(); test_cx4(); test_superfx(); test_dsp1_lle(); test_dsp1_hle();
  test_cart();
  if (!fails) puts("coproc_quiet_test: ok");
  return fails ? 1 : 0;
}
