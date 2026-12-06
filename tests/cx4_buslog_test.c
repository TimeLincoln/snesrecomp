/* Cx4 bus/event log: default off, opt-in via SNESRECOMP_CX4_BUSLOG, and
 * observation only (the log never changes what the emulated chip does). */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/cx4.h"

#ifdef _WIN32
static void set_env(const char *k, const char *v) { _putenv_s(k, v ? v : ""); }
#else
static void set_env(const char *k, const char *v) {
  if (v) setenv(k, v, 1); else unsetenv(k);
}
#endif

static uint32_t run_program(Cx4 *c, int log_access) {
  cx4_sync(c, 128);
  cx4_write(c, 0x7f49, 0); cx4_write(c, 0x7f4a, 0x80); cx4_write(c, 0x7f4b, 0);
  if (log_access) cx4_buslog_access(c, 128, 0, 0x7f4f, 0, 1);
  cx4_write(c, 0x7f4f, 0);
  uint64_t clock;
  for (clock = 256; clock < 1000000; clock += 128) {
    cx4_sync(c, clock);
    if (!(cx4_read(c, 0x7f5e) & 0xc0)) break;
  }
  assert(clock < 1000000);
  return (uint32_t)clock;
}

int main(int argc, char **argv) {
  const char *path = argc > 1 ? argv[1] : "cx4_buslog_test.log";
  uint8_t rom[32768] = {0};
  /* LD A,3; SHL A,8; ST RAM,A; LD A,0; WRRAM byte0,A; HALT. */
  const uint16_t prog[] = {0x6403, 0xdc08, 0xe00c, 0x6400, 0xe800, 0xfc00};
  for (unsigned i = 0; i < 6; i++) {
    rom[i * 2] = (uint8_t)prog[i]; rom[i * 2 + 1] = (uint8_t)(prog[i] >> 8);
  }

  /* Off by default: no log, and a null/disabled device ignores the call. */
  set_env("SNESRECOMP_CX4_BUSLOG", NULL);
  Cx4 *off = cx4_create(rom, sizeof rom, NULL, 0);
  assert(off);
  const uint32_t t_off = run_program(off, 1);
  const uint8_t ram_off = cx4_read(off, 0x6001);
  cx4_destroy(off);
  cx4_buslog_access(NULL, 0, 0, 0, 0, 0);

  remove(path);
  set_env("SNESRECOMP_CX4_BUSLOG", path);
  Cx4 *on = cx4_create(rom, sizeof rom, NULL, 0);
  assert(on);
  const uint32_t t_on = run_program(on, 1);
  assert(t_on == t_off && cx4_read(on, 0x6001) == ram_off);
  cx4_destroy(on);

  FILE *f = fopen(path, "r");
  assert(f);
  char line[256];
  int header = 0, write = 0, cache_end = 0, halt = 0;
  uint64_t halt_clock = 0;
  while (fgets(line, sizeof line, f)) {
    if (!strncmp(line, "# cx4 buslog v1", 15)) header++;
    if (!strncmp(line, "W 128 00:7F4F 00", 16)) write++;
    if (!strncmp(line, "E ", 2) && strstr(line, "cache_end")) cache_end++;
    if (!strncmp(line, "E ", 2) && strstr(line, " halt irq=")) {
      halt++;
      halt_clock = strtoull(line + 2, NULL, 10);
    }
  }
  fclose(f);
  assert(header == 1 && write == 1 && cache_end == 1 && halt == 1);
  /* The cache page load (256 words x (1+3) cycles) comes before the program:
   * the halt lands after ~1030 Cx4 cycles = ~1100 master clocks. */
  assert(halt_clock > 128 + 1000 && halt_clock <= t_on);
  remove(path);
  puts("cx4_buslog_test: PASS");
  return 0;
}
