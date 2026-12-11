/* The port device layer (joypad.c PortSet; the rows of dev_port.h): the protocol mechanics under every row set. The row values are given here as parameters (the reference values are the
 * engines' rows, checked in tests/shapes/exec_model_values_test.c and the em_cases); this test says what each row DOES. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "joypad.h"

static int fails;
#define CHECK(c, m) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); fails++; } } while (0)

static uint16_t word(unsigned bit) { return (uint16_t)(1u << (15 - bit)); }   /* serial order: bit 15 = B ... */
#define UP 0x0800u
#define DOWN 0x0400u
#define LEFT 0x0200u
#define RIGHT 0x0100u

int main(void) {
  for (unsigned row = 0; row < 16; row++) {
    const PortRules r = { (uint8_t)(row & 1), (uint8_t)(row >> 1 & 1), (uint8_t)(row >> 2 & 1), (uint8_t)(row >> 3 & 1), (uint8_t)(row >> 1 & 1) };
    PortSet ps;
    port_set_init(&ps, &r);
    port_set_buttons(&ps, 0, (uint16_t)(word(0) | word(3) | word(8) | word(11)));
    port_strobe(&ps, 1); port_strobe(&ps, 0);
    for (unsigned i = 0; i < 16; i++) CHECK((port_clock(&ps, 0) & 1u) == (i == 0 || i == 3 || i == 8 || i == 11), "a latched pad shifts its buttons out in the serial order");
    CHECK((port_clock(&ps, 0) & 1u) == r.post_data && (port_clock(&ps, 0) & 1u) == r.post_data, "after 16 clocks the post_data row");
    CHECK((port_clock(&ps, 0) >> 1 & 1u) == r.data2, "the data2 row on a pad's second line");
    /* the latch line: the same level does nothing, a change restarts the counters, the fall takes the buttons */
    port_strobe(&ps, 0);
    CHECK((port_clock(&ps, 0) & 1u) == r.post_data, "a write of the same level does not restart the counters");
    port_set_buttons(&ps, 0, 0);
    port_strobe(&ps, 1);
    CHECK((port_clock(&ps, 0) & 1u) == (r.live_b ? 0u : 1u), "latch high: the live B (row 1) or the latched B (row 0), no advance");
    port_set_buttons(&ps, 0, word(0));
    CHECK((port_clock(&ps, 0) & 1u) == 1u, "latch high returns without advancing (B pressed now, and as latched earlier)");
    port_strobe(&ps, 0);
    CHECK((port_clock(&ps, 0) & 1u) == 1u, "the fall took the buttons");
    /* an empty port */
    port_set_device(&ps, 1, PORT_DEV_NONE);
    port_set_buttons(&ps, 1, 0xffff);
    for (unsigned i = 0; i < 20; i++) CHECK(port_clock(&ps, 1) == (r.empty_data ? 3u : 0u), "an empty port reads the empty_data row on both lines, clock after clock");
    port_strobe(&ps, 1);
    CHECK(port_clock(&ps, 1) == (r.empty_data ? 3u : 0u), "... latch high too");
    /* the automatic read = latch and 16 clocks of the devices */
    PortSet a, b; uint16_t reg[4], man[4] = { 0, 0, 0, 0 };
    port_set_init(&a, &r); port_set_init(&b, &r);
    port_set_device(&a, 1, PORT_DEV_NONE); port_set_device(&b, 1, PORT_DEV_NONE);
    for (unsigned p = 0; p < 2; p++) { port_set_buttons(&a, p, (uint16_t)(0x9a35 + p)); port_set_buttons(&b, p, (uint16_t)(0x9a35 + p)); }
    port_strobe(&b, 1); port_strobe(&b, 0);
    for (unsigned i = 0; i < 16; i++) for (unsigned p = 0; p < 2; p++) { const unsigned d = port_clock(&b, p); man[p] = (uint16_t)(man[p] << 1 | (d & 1u)); man[2 + p] = (uint16_t)(man[2 + p] << 1 | (d >> 1 & 1u)); }
    port_strobe(&a, 1);   /* the latch line as the program left it: the automatic read leaves it */
    port_auto_read(&a, reg);
    CHECK(!memcmp(reg, man, sizeof reg) && a.strobe == 1, "the automatic read's registers equal 16 manual clocks; the latch line is left as it was");
    /* opposite directions */
    port_set_init(&a, &r);
    port_set_buttons(&a, 0, (uint16_t)(UP | DOWN | LEFT | RIGHT | word(0)));
    port_strobe(&a, 1); port_strobe(&a, 0);
    unsigned got = 0; for (unsigned i = 0; i < 16; i++) got |= (port_clock(&a, 0) & 1u) << i;
    CHECK(((got >> 4) & 0xfu) == (r.dpad_exclusive ? 0u : 0xfu), "opposite directions read as released (row 1) or pressed (row 0)");
    port_set_buttons(&a, 0, UP | LEFT); port_strobe(&a, 1); port_strobe(&a, 0);
    got = 0; for (unsigned i = 0; i < 16; i++) got |= (port_clock(&a, 0) & 1u) << i;
    CHECK(((got >> 4) & 0xfu) == 0x5u, "single directions are never dropped");
    /* WRIO */
    port_iobit_write(&a, 0x40);
    CHECK(port_iobit_read(&a) == 0x40, "the WRIO byte reads back");
  }
  if (fails) { printf("port_set_test: %d failures\n", fails); return 1; }
  printf("port_set_test: ok\n");
  return 0;
}
