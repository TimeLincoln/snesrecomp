#define _POSIX_C_SOURCE 200809L
/* The SA-1's device interface for the new core (snes/sa1_dev.h), on a leaf made by sa1_create with a synthetic ROM (no game data):
 *   - the SA-1 side of the bus, untimed: I-RAM and BW-RAM written and read back, ROM through the MMC, the S-CPU's view of the same bytes
 *     (sa1_cpu_read) and the reverse;
 *   - the arithmetic unit through its registers: multiply $1234 * $0056, divide 1000 / 7;
 *   - the normal DMA ROM -> I-RAM moved one byte at a time (sa1_dev_dma_byte), the end flag raising the CPU's IRQ line with the DMA IRQ
 *     enabled (sa1_dev_raise_lines, sa1_dev_poll; the vector kind is the IRQ's);
 *   - the timer: H match at HCNT 100 (400 clocks in), sa1_dev_timer_to_match and the flag after sa1_dev_timer_advance;
 *   - the reset hold ($2200 bit 5) and the instruction count;
 *   - the behavior variants (sa1_dev_select_behavior; the pair is (behavior, timing n/a): the device interface takes no time): bsnes, the result at the
 *     $2254 write and the timer running; mesence, the result only once 5 (multiply, divide) or 6 (cumulative sum) SA-1 clocks have passed since the
 *     write, seen at the next result read, and no H/V timer (no match, no flag, $2302-$2305 open bus). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/sa1_dev.h"
#include "snes/interp816.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static uint32_t result32(Sa1 *s) { uint32_t r = 0; for (unsigned i = 0; i < 4; i++) r |= (uint32_t)sa1_dev_read(s, 0x002306 + i) << (8 * i); return r; }
/* one operation, its $2254 write 10 master clocks after its first register write; the result read `after` SA-1 clocks (2 master clocks each) later;
 * each call 100 master clocks after the last */
static uint64_t g_at = 2000;
static uint32_t op_after(Sa1 *s, uint8_t mode, uint16_t a, uint16_t b, unsigned after) {
  g_at += 100;
  sa1_dev_set_clock(s, g_at - 10);
  sa1_dev_write(s, 0x002250, mode);
  sa1_dev_write(s, 0x002251, (uint8_t)a); sa1_dev_write(s, 0x002252, (uint8_t)(a >> 8)); sa1_dev_write(s, 0x002253, (uint8_t)b);
  sa1_dev_set_clock(s, g_at);
  sa1_dev_write(s, 0x002254, (uint8_t)(b >> 8));
  sa1_dev_set_clock(s, g_at + 2u * after);
  return result32(s);
}
/* The jump costs per behavior against the references as written (independent of the includes):
 *  bsnes memory.cpp:6-19 idleJump (into ROM: a step, a step more on rom.conflict()), idleBranch (odd target: idleJump); called by JMP/JML/JSR/JSL/RTS/RTL/RTI
 *  (instructions-pc.cpp), taken branches and BRL; not by the SA-1's interrupt entry (SA1::interrupt, sa1/sa1.cpp:45-55, replaces the 65816's whose last step is idleJump, instruction.cpp:13);
 *  MesenCE Sa1Cpu.cpp:98-120 IdleEndJump (into ROM +1, +1 more when the S-CPU's class is ROM), IdleTakeBranch (odd ROM target +1); no entry cost;
 *  fpga (MiSTer RTL): none. */
static const uint8_t k_end_jump[] = { 0x4c, 0x5c, 0x6c, 0x7c, 0xdc, 0x20, 0x22, 0xfc, 0x60, 0x6b, 0x40 };
static const uint8_t k_branch[] = { 0x10, 0x30, 0x50, 0x70, 0x90, 0xb0, 0xd0, 0xf0, 0x80, 0x82 };
static int in_list(const uint8_t *l, unsigned n, uint8_t op) { for (unsigned i = 0; i < n; i++) if (l[i] == op) return 1; return 0; }
static void test_jumps(uint8_t *rom, uint8_t *bw) {
  static const uint32_t targets[] = { 0x008000, 0x008001, 0x80ffff, 0xc01234, 0xc01235, 0x003001, 0x003000, 0x006001, 0x400001, 0x000101, 0x7e0001 };
  for (int b = 0; b < 3; b++) {
    const SnesBehaviorRef ref = b == 0 ? SNES_BEHAVIOR_BSNES : b == 1 ? SNES_BEHAVIOR_MESENCE : SNES_BEHAVIOR_FPGA;
    Sa1 *s = sa1_create(rom, 0x10000, bw, 0x2000);
    sa1_dev_select_behavior(s, ref);
    unsigned checked = 0, nonzero = 0;
    for (int entry = 0; entry < 2; entry++) for (unsigned op = 0; op < 256; op++) for (int taken = 0; taken < 2; taken++)
      for (unsigned ti = 0; ti < sizeof targets / sizeof *targets; ti++) {
        if (entry && op) continue;
        const uint32_t t = targets[ti];
        const int rom_t = (t & 0x408000) == 0x008000 || (t & 0xc00000) == 0xc00000;
        const int ej = in_list(k_end_jump, sizeof k_end_jump, (uint8_t)op), br = in_list(k_branch, sizeof k_branch, (uint8_t)op);
        unsigned want_base = 0, want_conf = 0;
        if (b == 0 && rom_t && !entry && (ej || (br && taken && (t & 1)))) { want_base = 1; want_conf = 1; }
        if (b == 1 && rom_t && !entry && ej) { want_base = 1; want_conf = 1; }
        if (b == 1 && rom_t && !entry && br && taken && (t & 1)) want_base = 1;
        unsigned conf = 99;
        const unsigned base = sa1_dev_jump_extra(s, (uint8_t)op, entry, taken, t, &conf);
        CHECK(base == want_base && conf == want_conf);
        checked++; nonzero += base != 0;
      }
    printf("  [behavior %s, timing n/a] jump costs: %u cases, %u with a cost\n", b == 0 ? "bsnes" : b == 1 ? "mesence" : "fpga", checked, nonzero);
    sa1_destroy(s);
  }
}
/* A same-memory normal DMA (I-RAM -> I-RAM, BW-RAM -> BW-RAM), started from the SA-1's side and from the S-CPU's: bsnes and mesence copy nothing and end at once
 * (the DMA flag, CFR bit 5), the addresses stepped on by the count; fpga (the leaf) copies. */
static void test_same_memory_dma(uint8_t *rom, uint8_t *bw) {
  for (int b = 0; b < 3; b++) for (int side = 0; side < 2; side++) for (int bwk = 0; bwk < 2; bwk++) {
    const SnesBehaviorRef ref = b == 0 ? SNES_BEHAVIOR_BSNES : b == 1 ? SNES_BEHAVIOR_MESENCE : SNES_BEHAVIOR_FPGA;
    Sa1 *s = sa1_create(rom, 0x10000, bw, 0x2000);
    sa1_dev_select_behavior(s, ref);
    sa1_cpu_write(s, 0x00, 0x2200, 0x00);
    sa1_cpu_write(s, 0x00, 0x2226, 0x80); sa1_dev_write(s, 0x002227, 0x80); sa1_cpu_write(s, 0x00, 0x2228, 0x00);   /* BW-RAM writes enabled, nothing protected */
    sa1_cpu_write(s, 0x00, 0x2229, 0xff); sa1_dev_write(s, 0x00222a, 0xff);                                        /* I-RAM writes enabled */
    const uint32_t src = bwk ? 0x400100u : 0x000100u, dst = bwk ? 0x400200u : 0x000200u;   /* SA-1 addresses: BW-RAM bank $40, I-RAM */
    for (unsigned i = 0; i < 16; i++) { sa1_dev_write(s, src + i, (uint8_t)(0xa0 + i)); sa1_dev_write(s, dst + i, 0x11); }
    sa1_dev_write(s, 0x002230, (uint8_t)(0x80 | (bwk ? 0x05 : 0x02)));   /* enable, source BW-RAM (1) + dest BW-RAM, or source I-RAM (2) + dest I-RAM */
    sa1_dev_write(s, 0x002232, (uint8_t)src); sa1_dev_write(s, 0x002233, (uint8_t)(src >> 8)); sa1_dev_write(s, 0x002234, (uint8_t)(src >> 16));
    sa1_dev_write(s, 0x002238, 16); sa1_dev_write(s, 0x002239, 0);
    sa1_dev_write(s, 0x002235, (uint8_t)dst);
    if (bwk) { sa1_dev_write(s, 0x002236, (uint8_t)(dst >> 8));
               if (side) sa1_dev_cpu_write(s, 0x00, 0x2237, (uint8_t)(dst >> 16)); else sa1_dev_write(s, 0x002237, (uint8_t)(dst >> 16)); }
    else if (side) sa1_dev_cpu_write(s, 0x00, 0x2236, (uint8_t)(dst >> 8)); else sa1_dev_write(s, 0x002236, (uint8_t)(dst >> 8));
    while (sa1_dev_dma_active(s)) sa1_dev_dma_byte(s, sa1_dev_dma_clock(s, NULL) + 4);   /* the leaf's transfer, if it started one */
    unsigned copied = 0;
    for (unsigned i = 0; i < 16; i++) copied += sa1_dev_read(s, dst + i) == (uint8_t)(0xa0 + i);
    const int flag = (sa1_dev_read(s, 0x002301) & 0x20) != 0;
    CHECK(copied == (b == 2 ? 16u : 0u));
    CHECK(flag);
    printf("  [behavior %s, timing n/a] same-memory DMA %s from the %s: %u of 16 copied, flag %d\n", b == 0 ? "bsnes" : b == 1 ? "mesence" : "fpga",
           bwk ? "BW->BW" : "I->I", side ? "S-CPU" : "SA-1", copied, flag);
    sa1_destroy(s);
  }
}
static void test_behavior(uint8_t *rom, uint8_t *bw) {
  for (int m = 0; m < 2; m++) {
    Sa1 *s = sa1_create(rom, 0x10000, bw, 0x2000);
    const char *name = sa1_dev_select_behavior(s, m ? SNES_BEHAVIOR_MESENCE : SNES_BEHAVIOR_BSNES);
    CHECK(!strcmp(name, m ? "mesence" : "bsnes"));
    sa1_cpu_write(s, 0x00, 0x2200, 0x00);
    /* multiply: bsnes at once; mesence after 5 SA-1 clocks (4: the old result, here 0) */
    CHECK(op_after(s, 0x00, 0x1234, 0x0056, 0) == (m ? 0u : 0x1234u * 0x56u));
    CHECK(op_after(s, 0x00, 0x0003, 0x0007, 4) == (m ? 0x1234u * 0x56u : 21u));   /* mesence: the previous operation completed at this one's first math write */
    CHECK(op_after(s, 0x00, 0x0003, 0x0007, 5) == 21u);
    /* divide 1000 / 7: 5 SA-1 clocks */
    CHECK(op_after(s, 0x01, 1000, 7, 4) == (m ? 21u : (6u << 16 | 142u)));
    CHECK(op_after(s, 0x01, 1000, 7, 5) == (6u << 16 | 142u));
    /* cumulative sum 3 * 4: 6 SA-1 clocks (the $2250 write with bit 1 clears the sum) */
    CHECK(op_after(s, 0x02, 3, 4, 5) == (m ? 0u : 12u));
    CHECK(op_after(s, 0x02, 3, 4, 6) == 12u);
    /* the timer: H match at HCNT 100 */
    sa1_dev_write(s, 0x002212, 100); sa1_dev_write(s, 0x002213, 0x00); sa1_dev_write(s, 0x002211, 0x00); sa1_dev_write(s, 0x002210, 0x01);
    sa1_dev_write(s, 0x00220a, 0x40);
    CHECK(sa1_dev_timer_to_match(s) == (m ? UINT64_MAX : 400u));
    sa1_dev_timer_advance(s, 402);
    CHECK(sa1_dev_poll(s, false) == (m ? SA1_DEV_IRQ_NONE : SA1_DEV_IRQ_IRQ));
    const uint8_t cfr = sa1_dev_read(s, 0x002301);
    CHECK(((cfr & 0x40) != 0) == !m);
    const uint8_t h = sa1_dev_read(s, 0x002302);
    CHECK(m ? h == cfr : h == 100);   /* mesence: open bus (the value of the read before); bsnes: the latched H count, 402 clocks >> 2 */
    printf("  [behavior %s, timing n/a] math latency and timer ok\n", name);
    sa1_destroy(s);
  }
}

int main(void) {
  enum { ROM_SIZE = 0x10000, BW_SIZE = 0x2000 };
  uint8_t *rom = calloc(ROM_SIZE, 1), *bw = calloc(BW_SIZE, 1);
  for (unsigned i = 0; i < 16; i++) rom[0x1000 + i] = (uint8_t)(i * 13 + 7);   /* $00:9000 */
  Sa1 *s = sa1_create(rom, ROM_SIZE, bw, BW_SIZE);
  CHECK(s != NULL);
  if (!s) return 1;
  sa1_reset(s);
  CHECK(sa1_dev_cpu(s) != NULL);
  /* reset holds the CPU until the S-CPU releases it */
  CHECK(sa1_dev_held(s));
  sa1_cpu_write(s, 0x00, 0x2200, 0x00);
  CHECK(!sa1_dev_held(s));
  /* memories: write enables (SA-1 side), then I-RAM and BW-RAM both ways */
  sa1_dev_write(s, 0x002227, 0x80); sa1_dev_write(s, 0x00222a, 0xff);
  sa1_cpu_write(s, 0x00, 0x2226, 0x80); sa1_cpu_write(s, 0x00, 0x2229, 0xff);
  sa1_dev_write(s, 0x003000, 0xa5); sa1_dev_write(s, 0x000010, 0x3c);
  CHECK(sa1_dev_read(s, 0x003000) == 0xa5);
  CHECK(sa1_cpu_read(s, 0x00, 0x3000, 0) == 0xa5);
  CHECK(sa1_cpu_read(s, 0x00, 0x3010, 0) == 0x3c);   /* SA-1 $0010 is I-RAM $10 */
  sa1_dev_write(s, 0x400100, 0x5a);
  CHECK(sa1_dev_read(s, 0x400100) == 0x5a);
  CHECK(sa1_cpu_read(s, 0x40, 0x0100, 0) == 0x5a);
  sa1_cpu_write(s, 0x00, 0x3002, 0x77);
  CHECK(sa1_dev_read(s, 0x003002) == 0x77);
  CHECK(sa1_dev_read(s, 0x009000) == 7 && sa1_dev_read(s, 0x009001) == 20);   /* ROM through the MMC (bank $00 = the first MB) */
  /* arithmetic: multiply, divide */
  sa1_dev_write(s, 0x002250, 0x00); sa1_dev_write(s, 0x002251, 0x34); sa1_dev_write(s, 0x002252, 0x12);
  sa1_dev_write(s, 0x002253, 0x56); sa1_dev_write(s, 0x002254, 0x00);
  uint32_t prod = 0;
  for (unsigned i = 0; i < 4; i++) prod |= (uint32_t)sa1_dev_read(s, 0x002306 + i) << (8 * i);
  CHECK(prod == 0x1234u * 0x56u);
  sa1_dev_write(s, 0x002250, 0x01); sa1_dev_write(s, 0x002251, 0xe8); sa1_dev_write(s, 0x002252, 0x03);
  sa1_dev_write(s, 0x002253, 0x07); sa1_dev_write(s, 0x002254, 0x00);
  CHECK(sa1_dev_read(s, 0x002306) == 1000 / 7 && sa1_dev_read(s, 0x002308) == 1000 % 7);
  /* normal DMA ROM $00:9000 -> I-RAM $0100, 16 bytes; the DMA IRQ enabled */
  sa1_dev_set_clock(s, 1000);
  sa1_dev_write(s, 0x00220a, 0x20);   /* CIE: DMA IRQ */
  sa1_dev_write(s, 0x002230, 0x80);
  sa1_dev_write(s, 0x002232, 0x00); sa1_dev_write(s, 0x002233, 0x90); sa1_dev_write(s, 0x002234, 0x00);
  sa1_dev_write(s, 0x002238, 0x10); sa1_dev_write(s, 0x002239, 0x00);
  sa1_dev_write(s, 0x002235, 0x00); sa1_dev_write(s, 0x002236, 0x01);   /* the destination's high byte starts it */
  CHECK(sa1_dev_dma_active(s) && sa1_dev_dma_kind(s) == SA1_DEV_DMA_ROM_IRAM && sa1_dev_dma_left(s) == 16);
  sa1_dev_raise_lines(s);
  CHECK(sa1_dev_poll(s, false) == SA1_DEV_IRQ_NONE);
  unsigned moved = 0;
  while (sa1_dev_dma_active(s) && moved < 32) sa1_dev_dma_byte(s, 1000 + 2 * ++moved);
  CHECK(moved == 16 && sa1_dev_dma_left(s) == 0);
  CHECK(sa1_dev_read(s, 0x000100) == 7 && sa1_dev_read(s, 0x00010f) == 15 * 13 + 7);
  CHECK(sa1_dev_poll(s, false) == SA1_DEV_IRQ_IRQ && sa1_dev_poll(s, true) == SA1_DEV_IRQ_NONE);
  sa1_dev_raise_lines(s);
  CHECK(sa1_dev_cpu(s)->irqWanted);
  sa1_dev_write(s, 0x00220b, 0x20);   /* clear the DMA flag */
  sa1_dev_write(s, 0x002230, 0x00);
  CHECK(sa1_dev_poll(s, false) == SA1_DEV_IRQ_NONE);
  /* timer: H match at HCNT 100 (H counts in master clocks, HCNT in units of 4) */
  sa1_dev_write(s, 0x002212, 100); sa1_dev_write(s, 0x002213, 0x00);
  sa1_dev_write(s, 0x002211, 0x00);   /* counters reset */
  sa1_dev_write(s, 0x002210, 0x01);   /* H enable */
  sa1_dev_write(s, 0x00220a, 0x40);   /* CIE: timer IRQ */
  const uint64_t to = sa1_dev_timer_to_match(s);
  CHECK(to == 400);
  sa1_dev_timer_advance(s, (uint32_t)(to - 2));
  CHECK(sa1_dev_poll(s, false) == SA1_DEV_IRQ_NONE);
  sa1_dev_timer_advance(s, 4);
  CHECK(sa1_dev_poll(s, false) == SA1_DEV_IRQ_IRQ);
  /* the instruction count */
  const uint64_t n0 = sa1_dev_instructions(s);
  sa1_dev_count_instruction(s, 0x008000);
  CHECK(sa1_dev_instructions(s) == n0 + 1);
  sa1_destroy(s);
  test_behavior(rom, bw);
  test_jumps(rom, bw);
  test_same_memory_dma(rom, bw);
  free(rom); free(bw);
  if (g_fail) { fprintf(stderr, "sa1 device interface: %d failures\n", g_fail); return 1; }
  printf("sa1 device interface: ok\n");
  return 0;
}
