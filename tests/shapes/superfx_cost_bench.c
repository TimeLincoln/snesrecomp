/*
 * superfx_cost_bench: cost of the Super FX core on a synthetic GSU program (no game code or data), for measurement only.
 * A tight loop of mixed ALU / ROM / RAM instructions run for a fixed number of master clocks under three S-CPU access patterns:
 *   0: no S-CPU access while it runs      1: the S-CPU reads SFR every `period` clocks      2: the S-CPU writes R2 and a cache byte every `period` clocks
 * Usage: superfx_cost_bench PATTERN CLOCKS [PERIOD]   (SNESRECOMP_TIMING_REF=fpga selects the fpga variant). Prints a checksum of the final state.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "superfx.h"

static uint8_t g_rom[1 << 17], g_ram[1 << 16];
int main(int argc, char **argv) {
  if (argc < 3) return 2;
  const int pattern = atoi(argv[1]); const uint64_t total = strtoull(argv[2], NULL, 10);
  const unsigned period = argc > 3 ? (unsigned)atoi(argv[3]) : 100;
  memset(g_rom, 0x01, sizeof g_rom);
  static const uint8_t prog[] = {
    0x00,             /* 0: NOP (start) */
    0x52,             /* 1: ADD R2 */
    0x34,             /* 2: STW (R4) */
    0x44,             /* 3: LDW (R4) */
    0xEF,             /* 4: GETB */
    0xD5,             /* 5: INC R5 */
    0x03,             /* 6: LSR */
    0x05, 0xF8,       /* 7: BRA 1 */
    0x01,             /* 9: NOP (delay slot) */
  };
  memcpy(g_rom, prog, sizeof prog);
  SuperFx *f = superfx_create(g_rom, sizeof g_rom, g_ram, sizeof g_ram);
  superfx_cpu_write_io(f, 0x3039, 0); superfx_cpu_write_io(f, 0x3037, 0); superfx_cpu_write_io(f, 0x303a, 0x18);
  superfx_cpu_write_io(f, 0x3038, 0); superfx_cpu_write_io(f, 0x3034, 0);
  superfx_cpu_write_io(f, 0x3004, 1); superfx_cpu_write_io(f, 0x3008, 0x20); superfx_cpu_write_io(f, 0x300e, 0x10);
  superfx_cpu_write_io(f, 0x301e, 1); superfx_cpu_write_io(f, 0x301f, 0);   /* R15 := 1: the GSU starts */
  uint64_t t = 0, polls = 0, sum = 0;
  if (pattern == 0) { while (t < total) { t += 1000000; superfx_sync(f, t); } }   /* syncs only: sync_loop caps one call at 2M instructions */
  else {
    while (t < total) {
      t += period; superfx_sync(f, t);
      if (pattern == 1) { sum += superfx_cpu_read_io(f, 0x3030); polls++; }
      else { superfx_cpu_write_io(f, 0x3004, (uint8_t)(t >> 3)); superfx_cpu_write_io(f, 0x3110 + (unsigned)((t >> 2) & 0xef), (uint8_t)t); polls += 2; }
    }
  }
  for (unsigned i = 0; i < 16; i++) sum = sum * 31 + superfx_reg(f, i);
  for (unsigned i = 0; i < 64; i++) sum = sum * 31 + g_ram[i];
  printf("pattern %d clocks %llu accesses %llu insns %llu checksum %llx\n", pattern, (unsigned long long)total, (unsigned long long)polls, (unsigned long long)f->instruction_count, (unsigned long long)sum);
  superfx_destroy(f);
  return 0;
}
