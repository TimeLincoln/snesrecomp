/* Bus class table (cart.h cart_bus_class): for every address of the 24-bit space and every cart type, the table answers
 * exactly what the former per-access classifiers answered. The old functions are copied here verbatim (is_hw_reg from
 * cpu_state.c; bridge_is_apu_port, bridge_continuous_read, the system-bank part of bridge_read_is_stable from interp_bridge.c). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/cart.h"
#include "snes/snes.h"
#include "snes/bus_class.inc"   /* this program has no cpu_state.c: its own definition */

static int g_failures;

static int old_is_hw_reg(uint8_t bank, uint16_t addr) {
  if (addr < 0x2000 || addr >= 0x6000) return 0;
  if (bank <= 0x3F) return 1;
  if (bank >= 0x80 && bank <= 0xBF) return 1;
  return 0;
}

static int old_is_apu_port(uint32_t adr) {
  uint16_t a = (uint16_t)(adr & 0xFFFF);
  if (a < 0x2140 || a > 0x217F) return 0;
  uint8_t bank = (uint8_t)((adr >> 16) & 0xFF);
  return bank <= 0x3F || (bank >= 0x80 && bank <= 0xBF);
}

static int old_continuous_read(const Cart *cart, uint32_t adr) {
  uint8_t bank = (uint8_t)(adr >> 16); uint16_t a = (uint16_t)adr;
  if (!(bank <= 0x3f || (bank >= 0x80 && bank <= 0xbf))) {
    if (cart && cart->type == CART_SDD1) return 1;
    return 0;
  }
  if (a < 0x2000) return 1;
  if (a >= 0x2134 && a < 0x2180) return 1;
  if (a >= 0x3000 && a < 0x3300) return 1;
  if (a == 0x4016 || a == 0x4017 || a == 0x4212) return 1;
  return 0;
}

/* bridge_read_is_stable's decisions before the cart is asked: 1 stable, 0 volatile, -1 undecided (ROM region). */
static int old_stable_prefix(uint32_t adr) {
  const uint8_t bank = (uint8_t)(adr >> 16);
  const uint16_t a = (uint16_t)adr;
  if (bank == 0x7E || bank == 0x7F) return 1;
  const int system = bank < 0x40 || (bank >= 0x80 && bank < 0xC0);
  if (system && a < 0x2000) return 1;
  if (system && a < 0x8000) return 0;
  return -1;
}

static int new_stable_prefix(uint32_t adr) {
  const uint8_t bank = (uint8_t)(adr >> 16);
  const uint16_t a = (uint16_t)adr;
  if (bank == 0x7E || bank == 0x7F) return 1;
  const unsigned cls = cart_bus_class(bank, a);
  if (cls & BUS_LOWWRAM) return 1;
  if (cls & BUS_SYSIO) return 0;
  return -1;
}

int main(int argc, char **argv) {
  /* Default: every address for LoROM and S-DD1 (the one cart-dependent answer); --full or SNESRECOMP_FULL_SWEEP=1: every type. */
  const char *e = getenv("SNESRECOMP_FULL_SWEEP");
  int full = e && *e && *e != '0';
  for (int i = 1; i < argc; i++) if (!strcmp(argv[i], "--full")) full = 1;
  static const int types[] = {0, CART_LOROM, CART_HIROM, CART_SUPERFX, CART_CX4, CART_DSP1, CART_DSP1_HIROM, CART_SA1,
                              CART_SDD1, CART_EXHIROM, CART_EXLOROM};
  static Cart cart;
  cart_bus_class_init();
  for (unsigned t = 0; t < sizeof types / sizeof types[0]; t++) {
    cart.type = (uint8_t)types[t];
    const uint32_t step = (full || types[t] == CART_LOROM || types[t] == CART_SDD1) ? 1u : 0x101u;
    for (uint32_t adr = 0; adr < 0x1000000u; adr += step) {
      const uint8_t bank = (uint8_t)(adr >> 16);
      const uint16_t a = (uint16_t)adr;
      const unsigned cls = cart_bus_class(bank, a);
      int bad = 0;
      bad |= ((cls & BUS_HW) != 0) != old_is_hw_reg(bank, a);
      bad |= ((cls & BUS_APU) != 0) != old_is_apu_port(adr);
      bad |= cart_bus_continuous(&cart, bank, a) != old_continuous_read(&cart, adr);
      bad |= new_stable_prefix(adr) != old_stable_prefix(adr);
      /* the table equals its per-access derivation (the compile-switch-off path) for the system banks */
      if (cart_bus_is_system(bank)) bad |= cls != cart_bus_class_sys_ref(a);
      else bad |= cls != 0;
      if (bad) {
        if (g_failures < 40) fprintf(stderr, "FAIL: type %d $%02X:%04X class %02x\n", types[t], bank, a, cls);
        g_failures++;
      }
    }
  }
  /* no cart at all (bridge before a cart is loaded) */
  for (uint32_t adr = 0; adr < 0x1000000u; adr += 0x101)
    if (cart_bus_continuous(NULL, (uint8_t)(adr >> 16), (uint16_t)adr) != old_continuous_read(NULL, adr)) g_failures++;
  if (g_failures) { fprintf(stderr, "%d failure(s)\n", g_failures); return 1; }
  puts("bus_class_table_test: PASS");
  return 0;
}
