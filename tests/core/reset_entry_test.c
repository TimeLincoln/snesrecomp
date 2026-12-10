#define _POSIX_C_SOURCE 200809L
/* The S-CPU's reset entry (spec 6.2: a sequence, a latency and the register state after it are execution model; the step lengths are the cost
 * model's). A session (core_run_open) runs it before the first instruction, under the run's pair. What each model's reference does (behavior
 * references only, nothing copied):
 *   bsnes    sfc/cpu/cpu.cpp main() resetPending: 22 x step<6,0>() (no bus cycle), then interrupt() (processor/wdc65816/instruction.cpp:1-14) with
 *            the power-on state (wdc65816.cpp:17-35: PC 000000, S 01FF, P 34, E 1): read(PC) 000000, idle, three pushes WRITTEN at S (PC.h 00,
 *            PC.l 00, P & ~0x10 = 24; E mode: S.l--), read 00FFFC, read 00FFFD: the first instruction after 22*6 + 8+6+3*8+2*8 = 186 clocks, S = 01FC.
 *   mesence  SnesConsole.cpp:144-148 + SnesMemoryManager.cpp:187-192 IncMasterClockStartup: 93 master-clock steps of 2 clocks with no CPU cycle;
 *            SnesCpu.Shared.h:1-14 PowerOn: PC from the vector by a peek (no bus cycle), S 01FF, P 34, E 1: the first instruction at 186, S = 01FF.
 *   fpga     facts/fpga-reset-points.md (MiSTer 3ac236a, GHDL whole-console bench): 150 clocks held in reset (CPU.vhd:268-305), a partial 3-clock
 *            fetch of 00:0000 (the 8-clock divider runs from release), an internal cycle, three suppressed pushes as READS at S (S starts 0100:
 *            0100, 01FF, 01FE), the vector reads: the first instruction at 199, S = 01FD. (Caveat from the facts: the MiSTer line start vs bsnes
 *            hcounter 0 is not established.)
 * Checked per pair, named (X, X) and mixed (execution model X, cost model Y; the mixed pair takes X's sequence with Y's step lengths, which are
 * equal for these three on the reset's cycles): the S-CPU clock at the first instruction, the registers there, WRAM $01FD-$01FF (bsnes writes
 * the pushes), the reset entry's log entries (kind, address, length) and the first instruction's start at that clock; the reference trace
 * anchors at the end of the entry (no C or V record of the entry; the first C record is the first opcode fetch, gap 0). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "core_scpu.h"
#include "core_board.h"
#include "interp816.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

/* a minimal LoROM: SEI, then BRA * at $8000 */
static uint8_t *rom_make(void) {
  uint8_t *rom = calloc(0x10000, 1);
  rom[0] = 0x78; rom[1] = 0x80; rom[2] = 0xfe;
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE RESET ENTRY     ", 21);
  h[0x15] = 0x20; h[0x17] = 0x06; h[0x19] = 1;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;
  uint32_t sum = 0; for (unsigned i = 0; i < 0x10000; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

typedef struct Cyc { char k; uint32_t a; unsigned len; } Cyc;
typedef struct Doc { const char *exec; unsigned clock; uint16_t s; uint8_t w1fd; Cyc seq[32]; unsigned nseq; } Doc;
#define I6 { 'I', 0, 6 }
static const Doc k_bsnes = { "bsnes", 186, 0x01fc, 0x24,
  { I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6, I6,
    { 'R', 0x000000, 8 }, { 'I', 0, 6 }, { 'W', 0x0001ff, 8 }, { 'W', 0x0001fe, 8 }, { 'W', 0x0001fd, 8 }, { 'R', 0x00fffc, 8 }, { 'R', 0x00fffd, 8 } }, 29 };
static const Doc k_fpga = { "fpga", 199, 0x01fd, 0x00,
  { { 'I', 0, 150 }, { 'R', 0x000000, 3 }, { 'I', 0, 6 }, { 'R', 0x000100, 8 }, { 'R', 0x0001ff, 8 }, { 'R', 0x0001fe, 8 }, { 'R', 0x00fffc, 8 }, { 'R', 0x00fffd, 8 } }, 8 };
#define M2 { 'I', 0, 2 }
static const Doc k_mesence = { "mesence", 186, 0x01ff, 0x00,
  { M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2, M2 }, 32 };   /* the first 32 of 93 */

static char kind_of(const QmEntry *e) { return e->reserved == CORE_ACC_READ ? 'R' : e->reserved == CORE_ACC_WRITE ? 'W' : e->reserved == CORE_ACC_IDLE ? 'I' : '?'; }

/* one session of the pair: model named (both axes) or NULL (the axis switches, set by the caller) */
static void check_pair(const char *what, const char *model, const Doc *d, const uint8_t *rom) {
  CoreRunResult *r = calloc(1, sizeof *r);
  CoreRunOpts o = { .frames = 1, .model = model, .log_head = 64 };
  CoreRunSession *s = core_run_open(rom, 0x10000, &o, NULL, r);
  CHECK(s != NULL);
  if (!s) { fprintf(stderr, "  [%s] open failed: %s\n", what, r->fail); free(r); return; }
  CoreScpu *c = core_run_scpu(s);
  const Interp816 *cpu = c->cpu;
  const uint64_t clock = core_log_clock(&c->log);
  const uint8_t *wram = core_run_board(s)->wram;
  const unsigned p = interp816_getFlags((Interp816 *)cpu);
  printf("  [%s] (%s, %s): first instruction at clock %llu, pc %02x%04x S %04x P %02x E %u D %04x DB %02x, WRAM $01FD-$01FF %02x %02x %02x "
         "(documented: clock %u, S %04x, $01FD %02x)\n", what, r->behavior, r->timing, (unsigned long long)clock, cpu->k, cpu->pc, cpu->sp, p, cpu->e ? 1u : 0u,
         cpu->dp, cpu->db, wram[0x1fd], wram[0x1fe], wram[0x1ff], d->clock, d->s, d->w1fd);
  CHECK(!strcmp(r->behavior, d->exec));
  CHECK(clock == d->clock);
  CHECK(cpu->sp == d->s && p == 0x34 && cpu->e && cpu->dp == 0 && cpu->db == 0 && cpu->k == 0 && cpu->pc == 0x8000);
  CHECK((cpu->a & 0xff) == 0 && (cpu->x & 0xff) == 0 && (cpu->y & 0xff) == 0);
  CHECK(wram[0x1fd] == d->w1fd && wram[0x1fe] == 0 && wram[0x1ff] == 0);
  CHECK(core_run_field(s));
  /* the log from clock 0: the entry's cycles, then the first instruction (SEI's fetch at $008000) at the documented clock */
  unsigned bad = 0, i = 0, j = 0; uint64_t t = 0;
  for (; i < d->nseq && j < r->nhead; i++, j++) {
    QmEntry m = r->head[j];   /* a long hold under another model's cut rules may be published in pieces (core_scpu.c reset_hold): one hold */
    while (d->seq[i].k == 'I' && kind_of(&m) == 'I' && m.length < d->seq[i].len && j + 1 < r->nhead && kind_of(&r->head[j + 1]) == 'I'
           && r->head[j + 1].start == m.start + m.length) m.length += r->head[++j].length;
    const QmEntry *e = &m;
    if (kind_of(e) != d->seq[i].k || (d->seq[i].k != 'I' && e->arg != d->seq[i].a) || e->length != d->seq[i].len || e->start != t) {
      if (!bad++) fprintf(stderr, "  [%s] log entry %u: %c %06x len %llu at %llu, documented %c %06x len %u at %llu\n", what, i, kind_of(e), (unsigned)e->arg,
                          (unsigned long long)e->length, (unsigned long long)e->start, d->seq[i].k, (unsigned)d->seq[i].a, d->seq[i].len, (unsigned long long)t);
    }
    t = e->start + e->length;
  }
  CHECK(i == d->nseq && !bad);
  if (d->nseq < 32 || d == &k_fpga || d == &k_bsnes) {   /* the whole entry is in the head: the next entry is the first instruction's fetch */
    const QmEntry *e = j < r->nhead ? &r->head[j] : NULL;
    CHECK(e && kind_of(e) == 'R' && e->arg == 0x008000 && e->start == d->clock);
  }
  core_run_close(s);
  free(r);
}

/* the reference trace: anchored at the end of the entry (designs/references.md: the references' records start there) */
static void check_trace(const uint8_t *rom, const char *dir) {
  char dig[600], str[600];
  snprintf(dig, sizeof dig, "%s/reset_entry.dig", dir); snprintf(str, sizeof str, "%s/reset_entry.stream", dir);
  setenv("SNESRECOMP_REF_TRACE", dig, 1); setenv("SNESRECOMP_REF_STREAM", str, 1); setenv("SNESRECOMP_REF_FROM", "1", 1); setenv("SNESRECOMP_REF_COUNT", "1", 1);
  CoreRunResult *r = calloc(1, sizeof *r);
  CoreRunOpts o = { .frames = 1, .model = "bsnes" };
  CHECK(core_run_rom(rom, 0x10000, &o, r) == 1 && r->ok);
  unsetenv("SNESRECOMP_REF_TRACE"); unsetenv("SNESRECOMP_REF_STREAM"); unsetenv("SNESRECOMP_REF_FROM"); unsetenv("SNESRECOMP_REF_COUNT");
  FILE *f = fopen(str, "r");
  CHECK(f != NULL);
  char first_c[200] = "", first_v[200] = "", first_x[200] = "", ln[200];
  while (f && fgets(ln, sizeof ln, f)) {
    if (ln[0] == 'C' && !first_c[0]) snprintf(first_c, sizeof first_c, "%s", ln);
    if (ln[0] == 'V' && !first_v[0]) snprintf(first_v, sizeof first_v, "%s", ln);
    if (ln[0] == 'X' && !first_x[0]) snprintf(first_x, sizeof first_x, "%s", ln);
  }
  if (f) fclose(f);
  printf("  [trace, bsnes] first records: %.*s / %.*s / %.*s\n", (int)strcspn(first_c, "\n"), first_c, (int)strcspn(first_v, "\n"), first_v,
         (int)strcspn(first_x, "\n"), first_x);
  CHECK(!strcmp(first_c, "C R 008000 8 0\n"));
  CHECK(!strcmp(first_v, "V R 008000 78\n"));
  CHECK(!strncmp(first_x, "X 008001 0000 0000 0000 01fc 0000 00 34 1", 40));
  char *dg = NULL; size_t n = 0;
  if ((f = fopen(dig, "r"))) { dg = calloc(1, 1 << 16); n = fread(dg, 1, (1 << 16) - 1, f); fclose(f); }
  CHECK(dg && n && strstr(dg, "H anchor pc=008000 beam=0,186"));
  free(dg); free(r);
  remove(dig); remove(str);
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL");
  uint8_t *rom = rom_make();
  check_pair("named", "bsnes", &k_bsnes, rom);
  check_pair("named", "fpga", &k_fpga, rom);
  check_pair("named", "mesence", &k_mesence, rom);
  static const struct { const char *exec, *cost; const Doc *d; } mixed[] = {
    { "bsnes", "fpga", &k_bsnes }, { "bsnes", "mesence", &k_bsnes }, { "fpga", "bsnes", &k_fpga }, { "fpga", "mesence", &k_fpga },
    { "mesence", "bsnes", &k_mesence }, { "mesence", "fpga", &k_mesence } };
  for (unsigned i = 0; i < sizeof mixed / sizeof mixed[0]; i++) {
    setenv("SNESRECOMP_EXEC_MODEL", mixed[i].exec, 1); setenv("SNESRECOMP_COST_MODEL", mixed[i].cost, 1);
    check_pair("mixed", NULL, mixed[i].d, rom);
  }
  unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL");
  const char *tmp = getenv("TMPDIR");
  check_trace(rom, tmp && *tmp ? tmp : "/tmp");
  free(rom);
  if (g_fail) { fprintf(stderr, "core reset entry: %d failures\n", g_fail); return 1; }
  printf("core reset entry: ok\n");
  return 0;
}
