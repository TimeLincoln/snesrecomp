#define _POSIX_C_SOURCE 200809L
/* An S-CPU read of SA-1 space sees the SA-1 as of the read's clock (spec 4.2 / 4.6, option A, user 2026-12-09): the S-CPU's step is published up to
 * the read's sample point, the SA-1 runs to its last whole instruction ending at or before that clock, and the read sees what it did.
 *
 * A synthetic SA-1 ROM (assembled here, no game data) through core_run_rom on the SA-1 board, interpreted tier, per (behavior, timing) pair:
 *   - the SA-1 enables its I-RAM writes, counts Y down from n (a delay that moves its write's phase), then writes a flag to I-RAM $3000;
 *   - the S-CPU releases the SA-1 and polls $3000 (INX; LDA $3000; BEQ), then stores the iteration count X in WRAM $10.
 * The expected iteration is computed from the run's own clocks: the S-CPU's reads of $3000 (the field dump's log entries; a read samples
 * SCPU_E_ACCESS_SAMPLE clocks into its cycle, from the model's event table) and the end of the SA-1's STA (the SA-1 edge trace,
 * SNESRECOMP_SA1_EDGE_TRACE: the instruction's end edge). The S-CPU's step is published up to its unit's last edge at or before the read's sample
 * point (publication cuts a unit only at its shape's edges), so the read sees the SA-1's instructions that end by that edge: the first read that
 * samples at or after the STA's end sees the flag, or, when the STA ends inside that read's own cycle (after its start, by its sample point) and the
 * model's shape has no edge there, the next read (the S-CPU's read cycle is not published before the read).
 * Each run is a child process (the edge trace is opened once per process). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include "core_run.h"
#include "snes/shape_model.h"
#include "snes/shapes/scpu_timing.h"
#include "snes/shapes/dev_shape.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { ROM_SIZE = 0x10000, SCPU_ORG = 0x0000, SA1_ORG = 0x0800 };
typedef struct Asm { uint8_t *rom; unsigned at; } Asm;
static uint16_t here(const Asm *a) { return (uint16_t)(0x8000 + a->at); }
static void e1(Asm *a, uint8_t x) { a->rom[a->at++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }
static void bra_to(Asm *a, uint8_t op, uint16_t target) { e2(a, op, (uint8_t)(target - (here(a) + 2))); }

static uint16_t g_sta_pc;   /* the SA-1's STA $3000 */
static uint8_t *make_rom(uint8_t n) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm s = { rom, SCPU_ORG };
  sta(&s, (uint8_t)(0x8000 + SA1_ORG), 0x2203); sta(&s, (uint8_t)((0x8000 + SA1_ORG) >> 8), 0x2204);   /* CRV */
  e3(&s, 0x9c, 0x2200);                                   /* STZ $2200: the SA-1 runs */
  e2(&s, 0xa2, 0x00);                                     /* LDX #0 */
  const uint16_t poll = here(&s);
  e1(&s, 0xe8); e3(&s, 0xad, 0x3000); bra_to(&s, 0xf0, poll);   /* INX; LDA $3000; BEQ poll */
  e3(&s, 0x8e, 0x0010);                                   /* STX $10 */
  const uint16_t done = here(&s); bra_to(&s, 0x80, done);
  Asm a = { rom, SA1_ORG };
  sta(&a, 0xff, 0x222a);                                  /* the SA-1's I-RAM writes enabled */
  e2(&a, 0xa0, n);                                        /* LDY #n */
  const uint16_t d = here(&a); e1(&a, 0x88); bra_to(&a, 0xd0, d);   /* DEY; BNE */
  e2(&a, 0xa9, 0x5a); g_sta_pc = here(&a); e3(&a, 0x8d, 0x3000);    /* the flag */
  const uint16_t idle = here(&a); bra_to(&a, 0x80, idle);
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE SA1 READ TEST   ", 21);
  h[0x15] = 0x23; h[0x16] = 0x35; h[0x17] = 0x06; h[0x18] = 0x03; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;
  rom[0x7ffc] = (uint8_t)(0x8000 + SCPU_ORG); rom[0x7ffd] = (uint8_t)((0x8000 + SCPU_ORG) >> 8);
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

/* one run in a child: 0 = the expected iteration saw the flag; prints both */
static int one(const char *model, uint8_t n, const char *dir) {
  char trace[512], dump[512];
  snprintf(trace, sizeof trace, "%s/sa1-%s-%u.txt", dir, model, n); snprintf(dump, sizeof dump, "%s/scpu-%s-%u.txt", dir, model, n);
  setenv("SNESRECOMP_SA1_EDGE_TRACE", trace, 1);
  uint8_t *rom = make_rom(n);
  FILE *df = fopen(dump, "w");
  CoreRunOpts o = { .frames = 1, .log_head = 0, .model = model, .dump_field = 1, .dump = df };
  static CoreRunResult r;
  const int ran = core_run_rom(rom, ROM_SIZE, &o, &r);
  fclose(df);
  if (!ran || !r.ok) { fprintf(stderr, "  [%s n=%u] run failed: %s\n", model, n, r.fail); return 1; }
  const unsigned seen = r.wram[0x10];
  /* the end of the SA-1's STA */
  FILE *f = fopen(trace, "r"); char line[512]; uint64_t sta_end = 0;
  while (f && fgets(line, sizeof line, f)) {
    unsigned long long k, clk; unsigned pc;
    if (sscanf(line, "%llu %x %llu", &k, &pc, &clk) == 3 && pc == g_sta_pc) { sta_end = clk; break; }
  }
  if (f) fclose(f);
  /* the S-CPU's reads of $3000: a cycle's pieces are contiguous entries with the address (a prefix cuts one); its clock = start + the sample point */
  const ShapeModel *m = shape_model_find(model);
  const uint32_t point = (uint32_t)dev_entry(scpu_event_table_model(shape_ref_parse(m->name, SHAPE_REF_BSNES)), SCPU_E_ACCESS_SAMPLE)->due;
  f = fopen(dump, "r");
  unsigned expect = 0, reads = 0; uint64_t prev_end = 0, expect_start = 0; int in_read = 0;
  while (f && fgets(line, sizeof line, f)) {
    unsigned long long st, len; unsigned kind, addr, acc;
    if (line[0] != 'E' || sscanf(line + 2, "%llu %llu %x %x %u", &st, &len, &kind, &addr, &acc) != 5) { continue; }
    const int rd = addr == 0x003000 && acc == 1;
    if (rd && !(in_read && st == prev_end)) {   /* a new read cycle */
      reads++;
      if (!expect && sta_end && st + point >= sta_end) { expect = reads; expect_start = st; }
    }
    in_read = rd; prev_end = st + len;
  }
  if (f) fclose(f);
  free(rom);
  printf("  [behavior %s, timing %s] n=%u: the SA-1's flag write ends at %llu; read %u of $3000 is the first that samples at or after it (cycle start %llu, sample +%u); the S-CPU saw it at read %u%s\n",
         model, model, n, (unsigned long long)sta_end, expect, (unsigned long long)expect_start, point, seen, seen == expect ? "" : expect_start < sta_end && seen == expect + 1 ? " (the STA ends inside that read's cycle, after its last edge)" : "  <-- differs");
  const int in_cycle = expect_start < sta_end;   /* the STA ends inside the expected read's cycle */
  return !(sta_end && expect && (seen == expect || (in_cycle && seen == expect + 1)));
}

int main(void) {
  static const char *models[3] = { "bsnes", "fpga", "mesence" };
  char dir[] = "/tmp/sa1_read_testXXXXXX";
  if (!mkdtemp(dir)) { perror("mkdtemp"); return 1; }
  for (int m = 0; m < 3; m++)
    for (uint8_t n = 200; n < 208; n++) {
      fflush(stdout);
      const pid_t pid = fork();
      if (pid == 0) { setenv("SNESRECOMP_EXEC_MODEL", models[m], 1); const int rc = one(models[m], n, dir); fflush(stdout); fflush(stderr); _exit(rc); }
      int st = 0; waitpid(pid, &st, 0);
      CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);
    }
  char cmd[600]; snprintf(cmd, sizeof cmd, "rm -rf '%s'", dir); if (system(cmd) != 0) {}
  printf("core sa1 read: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail != 0;
}
