/* The Cx4 hookup of the S-CPU's signal wait (snes/chip_wait.h; cx4.c cx4_wait_hook) and the cart's table
 * (cart.c cart_wait_find / cart_wait_hold, the SNESRECOMP_ANNOUNCE_OFF switch). Checked against the stepwise chip (one sync per clock):
 *  - Cx4: V is the first clock at which the stepwise chip reads status bit 6 (running) clear; up to V - 1 the held chip reads it set and equals
 *    the stepwise chip synced to V - 1 (so the later catch-up composes); the halt, its line and its effects are not taken early;
 *  - a limit before the halt: no change (CW_NEVER);
 *  - the table covers $7F5E (mask $40) for the Cx4 and respects the switch.
 * No game data: synthetic programs. */
#include "../../runner/src/snes/superfx.c"
#define kSnesMasterHz kSnesMasterHz_cx4
#include "../../runner/src/snes/cx4.c"
#undef kSnesMasterHz
#include "../../runner/src/snes/dsp1.c"
#include "../../runner/src/snes/sdd1.c"
#include "../../runner/src/snes/cart.c"

uint32_t snes_saveload_get_version(void) { return 13; }
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx, uint8_t e, unsigned cycles) {
  (void)processor; (void)pc; (void)mx; (void)e; (void)cycles;
}

static int fails;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static uint8_t cx4_rom[0x8000];
static int same_cx4(const Cx4 *a, const Cx4 *b) {
  Cx4 ca = *a, cb = *b;
  ca.link = cb.link = NULL; ca.ram = cb.ram = NULL;
  ca.ev_prev = cb.ev_prev = 0; ca.ev_cons0 = cb.ev_cons0 = 0; ca.ev_budget_in = cb.ev_budget_in = 0; ca.ev_frac_in = cb.ev_frac_in = 0;   /* bus-log anchors */
  const int r = !memcmp(&ca, &cb, sizeof ca);
  return r;
}
static Cx4 *make_cx4(uint8_t *ram, unsigned nops) {
  Cx4 *c = cx4_create(cx4_rom, sizeof cx4_rom, ram, 0x2000);
  (void)nops;
  cx4_write(c, 0x7f50, 0x11);
  cx4_write(c, 0x7f49, 0); cx4_write(c, 0x7f4a, 0x80); cx4_write(c, 0x7f4b, 0);   /* the program at $00:8000 = ROM offset 0 */
  cx4_write(c, 0x7f4d, 0);
  cx4_write(c, 0x7f4f, 0);   /* start at page 0, address 0 */
  return c;
}
static int cx4_running_bit(Cx4 *c) { return (cx4_read(c, 0x7f5e) & 0x40) != 0; }

static void test_cx4(void) {
  const ChipWaitHook *h = &cx4_wait_hook;
  const unsigned nops[3] = {20, 120, 240};
  for (unsigned v = 0; v < 3; v++) {
    memset(cx4_rom, 0, sizeof cx4_rom);
    for (unsigned w = nops[v]; w < sizeof cx4_rom / 2; w++) { cx4_rom[w * 2] = 0x00; cx4_rom[w * 2 + 1] = 0xfc; }   /* HALT after the NOPs */
    static uint8_t ram[5][0x2000];
    Cx4 *step = make_cx4(ram[0], nops[v]), *held = make_cx4(ram[1], nops[v]);
    if (step->fpga) { CHECK(!h->present(step)); cx4_destroy(step); cx4_destroy(held); return; }   /* the fpga status byte has other sources: not covered */
    CHECK(h->present(step));
    uint64_t first_clear = 0;
    for (uint64_t t = 1; t < 200000 && !first_clear; t++) { cx4_sync(step, t); if (!cx4_running_bit(step)) first_clear = t; }
    CHECK(first_clear > 50);
    const uint64_t vv = h->hold(held, 0, 200000);
    CHECK(vv == first_clear);
    CHECK(cx4_running_bit(held));
    CHECK(h->hold(held, 0, 200000) == vv);                 /* idempotent */
    Cx4 *ref = make_cx4(ram[2], nops[v]);
    cx4_sync(ref, vv - 1);
    CHECK(cx4_running_bit(ref));
    cx4_sync(held, vv - 1);
    CHECK(cx4_running_bit(held) && same_cx4(ref, held));
    cx4_sync(ref, vv); cx4_sync(held, vv);
    CHECK(!cx4_running_bit(ref) && !cx4_running_bit(held) && same_cx4(ref, held));
    cx4_sync(ref, vv + 3000); cx4_sync(held, vv + 3000);
    CHECK(same_cx4(ref, held));
    CHECK(h->hold(held, vv + 3000, vv + 9000) == vv + 3000);   /* halted: the change is behind the S-CPU */
    /* a limit before the halt */
    Cx4 *a = make_cx4(ram[3], nops[v]), *b = make_cx4(ram[4], nops[v]);
    const uint64_t lim = first_clear / 2;
    CHECK(h->hold(b, 0, lim) == CW_NEVER);
    CHECK(cx4_running_bit(b));
    cx4_sync(a, lim);
    cx4_sync(a, first_clear + 100); cx4_sync(b, first_clear + 100);
    CHECK(same_cx4(a, b) && !cx4_running_bit(a));
    cx4_destroy(step); cx4_destroy(held); cx4_destroy(ref); cx4_destroy(a); cx4_destroy(b);
  }
  CHECK(h->nranges == 1 && h->ranges[0].lo == 0x7f5e && h->ranges[0].mask == 0x40 && !strcmp(h->name, "cx4"));
  Cx4 *idle = cx4_create(cx4_rom, sizeof cx4_rom, NULL, 0);
  CHECK(!h->present(idle));                                /* not running */
  cx4_destroy(idle);
}

static void test_cart_table(void) {
  static Cart cart; static uint8_t ram[0x2000];
  memset(&cart, 0, sizeof cart);
  memset(cx4_rom, 0, sizeof cx4_rom); cx4_rom[2] = 0x00; cx4_rom[3] = 0xfc;
  cart.type = CART_CX4; cart.ram = ram; cart.ramSize = 0x2000; cart.rom = cx4_rom; cart.romSize = sizeof cx4_rom;
  cart.cx4 = make_cx4(ram, 1);
  if (cart.cx4->fpga) { cx4_destroy(cart.cx4); return; }
  setenv("SNESRECOMP_ANNOUNCE_OFF", "gsu", 1);   /* read once, at the first lookup */
  uint8_t mask = 0;
  CHECK(cart_wait_find(&cart, 0x007f5e, &mask) && mask == 0x40);   /* the cx4 stays on */
  CHECK(!cart_wait_find(&cart, 0x007f5d, &mask));
  CHECK(!cart_wait_find(&cart, 0x003030, &mask));          /* the gsu is switched off (and not on this board) */
  CHECK(cart_wait_off("gsu") && !cart_wait_off("cx4"));
  cx4_destroy(cart.cx4);
}

int main(void) {
  test_cx4();
  test_cart_table();
  if (fails) { fprintf(stderr, "signal_wait_chips_test: %d failure(s)\n", fails); return 1; }
  puts("cx4 signal wait: ok");
  return 0;
}
