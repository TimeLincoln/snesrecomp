/* The Super FX hookup of the S-CPU's signal wait (snes/chip_wait.h, superfx.c superfx_wait_hook): the hold runs the chip once to just before
 * its STOP and reports V, the first clock a read of $3030 sees G clear. Checked against the stepwise chip (one sync per clock):
 *  - V is the first clock at which the stepwise chip reads G clear, on both timing references;
 *  - up to V - 1 the held chip reads G set (and so does the stepwise chip), and syncing both to V, then on, leaves identical state;
 *  - a limit before the STOP: no change (CW_NEVER) and the held chip equals the stepwise chip synced to the limit;
 *  - the hold is idempotent; a stopped chip reports the change as already behind the S-CPU;
 *  - the hookup covers $3030 only (mask $20), only while the GSU runs.
 * No game ROM: a synthetic program (INC R1 repeated, then STOP). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/superfx.h"
#include "snes/chip_wait.h"

static int failures;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

enum { kRomSize = 65536, kRamSize = 65536, kIncs = 200 };

static SuperFx *make(uint8_t *rom, uint8_t *ram, int fpga) {
  SuperFx *fx = superfx_create(rom, kRomSize, ram, kRamSize);
  fx->fpga = fpga != 0;
  superfx_cpu_write_io(fx, 0x303a, 0x18);   /* ROM and RAM granted to the GSU */
  superfx_cpu_write_io(fx, 0x301e, 0);
  superfx_cpu_write_io(fx, 0x301f, 0);   /* R15 = 0: the GSU runs */
  return fx;
}
static int running(SuperFx *f) { return (superfx_cpu_read_io(f, 0x3030) & 0x20) != 0; }
static int same(const SuperFx *a, const SuperFx *b) {
  if (!a->fpga) {
    /* bsnes: an instruction the S-CPU's time is inside is held as its first state plus a step count, and the held chip is
     * at an instruction boundary: the two are equal in what the S-CPU can read (registers, status, RAM) and in time. */
    SuperFx *x = (SuperFx *)a, *y = (SuperFx *)b;
    for (unsigned r = 0x3000; r < 0x3040; r++) if (r != 0x3031 && superfx_cpu_read_io(x, r) != superfx_cpu_read_io(y, r)) return 0;
    return x->master_clock == y->master_clock && !memcmp(a->ram, b->ram, a->ram_size);
  }
  SuperFx copy = *b;
  copy.ram = a->ram; copy.rom = a->rom; copy.link = a->link;
  return !memcmp(a, &copy, sizeof *a) && !memcmp(a->ram, b->ram, a->ram_size);
}

int main(void) {
  uint8_t *rom = calloc(kRomSize, 1), *ram[6];
  for (int i = 0; i < 6; i++) ram[i] = calloc(kRamSize, 1);
  if (!rom) return 2;
  memset(rom, 0xd1, kIncs);   /* INC R1 x kIncs, then STOP (zero bytes) */
  const ChipWaitHook *h = &superfx_wait_hook;

  for (int fpga = 0; fpga < 2; fpga++) {
    SuperFx *step = make(rom, ram[0], fpga), *held = make(rom, ram[1], fpga);
    CHECK(h->present(step) && h->present(held));
    /* the stepwise chip: the first clock at which a read sees G clear */
    uint64_t first_clear = 0;
    for (uint64_t t = 1; t < 400000 && !first_clear; t++) { superfx_sync(step, t); if (!running(step)) first_clear = t; }
    CHECK(first_clear > 100);
    const uint64_t v = h->hold(held, 0, 400000);
    CHECK(v == first_clear);
    CHECK(running(held));                       /* held before the STOP: G still set */
    CHECK(fpga ? held->master_clock + 6 == v : held->master_clock < v);   /* bsnes: the chip waits where its STOP's fetch step begins */
    CHECK(h->hold(held, 0, 400000) == v);        /* idempotent */
    SuperFx *ref = make(rom, ram[2], fpga);
    superfx_sync(ref, v - 1);
    CHECK(running(ref));
    superfx_sync(held, v - 1);                   /* a read at v - 1: no change yet, state equals the stepwise one */
    CHECK(running(held) && same(ref, held));
    superfx_sync(ref, v); superfx_sync(held, v);
    CHECK(!running(ref) && !running(held) && same(ref, held));
    superfx_sync(ref, v + 5000); superfx_sync(held, v + 5000);
    CHECK(same(ref, held));
    CHECK(h->hold(held, v + 5000, v + 9000) == v + 5000);   /* stopped: the change is behind the S-CPU */

    /* a limit before the STOP */
    SuperFx *a = make(rom, ram[3], fpga), *b = make(rom, ram[4], fpga);
    const uint64_t lim = first_clear / 2;
    CHECK(h->hold(b, 0, lim) == CW_NEVER);
    for (uint64_t t = 1; t <= lim; t++) superfx_sync(a, t);
    CHECK(b->master_clock == lim && running(b));
    superfx_sync(b, lim); superfx_sync(a, lim);
    CHECK(same(a, b));
    superfx_sync(a, first_clear + 100); superfx_sync(b, first_clear + 100);
    CHECK(same(a, b) && !running(a));
    superfx_destroy(step); superfx_destroy(held); superfx_destroy(ref); superfx_destroy(a); superfx_destroy(b);
  }

  /* coverage: $3030 only, mask $20; a stopped chip is not present */
  CHECK(h->nranges == 1 && h->ranges[0].lo == 0x3030 && h->ranges[0].hi == 0x3031 && h->ranges[0].mask == 0x20);
  SuperFx *idle = superfx_create(rom, kRomSize, ram[5], kRamSize);
  CHECK(!h->present(idle));
  superfx_destroy(idle);
  CHECK(!strcmp(h->name, "gsu"));

  free(rom); for (int i = 0; i < 6; i++) free(ram[i]);
  if (failures) { fprintf(stderr, "signal_wait_test: %d failure(s)\n", failures); return 1; }
  puts("superfx signal wait: ok");
  return 0;
}
