/* The reference trace of the new core (core_reftrace.h; snesrecomp-ci designs/references.md): the same records and per-field digests as the bsnes
 * and MesenCE reference harnesses, switched on by SNESRECOMP_REF_TRACE (read once when a session opens). On input_rom.h's synthetic ROM:
 *   1. off: no digest file is written, and the run equals a run with the trace on (frame, log, clock, steps): the trace changes nothing;
 *   2. the digest file has one F line per field, numbered from 1, and the same run twice gives the same file;
 *   3. the stream window (SNESRECOMP_REF_STREAM, _FROM, _COUNT) holds exactly the lines the window's field digests hash: per record type, the FNV-1a
 *      over the stream's lines and their count equal the F line's x=, c=, v=;
 *   4. every bus cycle is one C record: the field's lengths and gaps add up to the clock between the field ends of fields 2 and 3 (the beam lines
 *      give the clocks), and its R and W records are its V records;
 *   5. the input script (SNESRECOMP_REF_INPUT) on the game-frame clock: the word of field n is the script at game frame g+1 (g: the fields before
 *      that read a controller); the ROM's auto-joypad record of each field shows it, and the F line's input= names it;
 *   6. the power-on image (SNESRECOMP_REF_WRAM): loaded before the first instruction; a byte the ROM never writes keeps it. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "input_rom.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { N = 6 };
static char g_dir[512];
static void path(char *out, size_t n, const char *name) { snprintf(out, n, "%s/%s", g_dir, name); }
static void clear_env(void) {
  const char *const v[] = { "SNESRECOMP_REF_TRACE", "SNESRECOMP_REF_STREAM", "SNESRECOMP_REF_FROM", "SNESRECOMP_REF_COUNT", "SNESRECOMP_REF_INPUT",
                            "SNESRECOMP_REF_WRAM", "SNESRECOMP_REF_SRAM", "SNESRECOMP_REF_IRAM" };
  for (unsigned i = 0; i < sizeof v / sizeof *v; i++) unsetenv(v[i]);
}
static void run(const uint8_t *rom, CoreRunResult *r) {
  CoreRunOpts o = { .frames = N, .log_head = 4, .model = "bsnes" };
  CHECK(core_run_rom(rom, INPUT_ROM_SIZE, &o, r) == 1 && r->ok);
}
static char *slurp(const char *p, size_t *len) {
  FILE *f = fopen(p, "rb"); if (!f) return NULL;
  fseek(f, 0, SEEK_END); const long n = ftell(f); fseek(f, 0, SEEK_SET);
  char *b = malloc((size_t)n + 1); const size_t got = fread(b, 1, (size_t)n, f); fclose(f); b[got] = 0;
  if (len) *len = got;
  return b;
}
typedef struct Field { unsigned n; unsigned long long xh, xn, ch, cn, vh, vn, wram; unsigned v, h, input; } Field;
static unsigned fields_of(const char *dig, Field *f, unsigned max) {
  unsigned k = 0;
  for (const char *l = dig; l && *l && k < max; l = strchr(l, '\n') ? strchr(l, '\n') + 1 : NULL) {
    if (l[0] != 'F') continue;
    Field x; memset(&x, 0, sizeof x);
    if (sscanf(l, "F %u x=%llx:%llu c=%llx:%llu v=%llx:%llu wram=%llx", &x.n, &x.xh, &x.xn, &x.ch, &x.cn, &x.vh, &x.vn, &x.wram) != 8) continue;
    const char *b = strstr(l, "beam="), *in = strstr(l, "input=");
    if (!b || !in || sscanf(b, "beam=%u,%u", &x.v, &x.h) != 2 || sscanf(in, "input=%x", &x.input) != 1) continue;
    f[k++] = x;
  }
  return k;
}
static uint64_t fnv(uint64_t h, const void *p, size_t n) { const uint8_t *b = p; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

int main(void) {
  snprintf(g_dir, sizeof g_dir, "%s", getenv("TMPDIR") && *getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
  char d1[600], d2[600], st[600], in[600], wr[600];
  path(d1, sizeof d1, "reftrace_test_1.dig"); path(d2, sizeof d2, "reftrace_test_2.dig"); path(st, sizeof st, "reftrace_test.stream");
  path(in, sizeof in, "reftrace_test.input"); path(wr, sizeof wr, "reftrace_test.wram");
  remove(d1); remove(d2); remove(st);
  uint8_t *rom = input_rom_make();
  (void)input_rom_expect;   /* the header's checker: input_test's; this test reads the records itself */
  CoreRunResult *off = calloc(1, sizeof *off), *on = calloc(1, sizeof *on), *again = calloc(1, sizeof *again);

  /* 1. off, then on */
  clear_env();
  run(rom, off);
  FILE *probe = fopen(d1, "rb"); CHECK(probe == NULL); if (probe) fclose(probe);
  setenv("SNESRECOMP_REF_TRACE", d1, 1); setenv("SNESRECOMP_REF_STREAM", st, 1); setenv("SNESRECOMP_REF_FROM", "2", 1); setenv("SNESRECOMP_REF_COUNT", "2", 1);
  run(rom, on);
  CHECK(on->frame_hash == off->frame_hash && on->log_hash == off->log_hash && on->clock == off->clock && on->steps == off->steps);

  /* 2. one F line per field, the same twice */
  size_t n1 = 0, n2 = 0;
  char *dig = slurp(d1, &n1);
  CHECK(dig != NULL);
  Field f[N + 2]; const unsigned nf = fields_of(dig, f, N + 2);
  CHECK(nf == N);
  for (unsigned i = 0; i < nf; i++) CHECK(f[i].n == i + 1 && f[i].xn > 0 && f[i].cn >= f[i].xn && f[i].vn > 0);
  setenv("SNESRECOMP_REF_TRACE", d2, 1); unsetenv("SNESRECOMP_REF_STREAM");
  run(rom, again);
  char *dig2 = slurp(d2, &n2);
  CHECK(dig2 && n1 == n2 && !memcmp(dig, dig2, n1));

  /* 3. the stream window = fields 2 and 3, hashed per type as their F lines; 4. the C records add up, R/W = V */
  char *s = slurp(st, NULL);
  CHECK(s != NULL);
  uint64_t h[2][3], n[2][3], span[2] = { 0, 0 }, rw[2] = { 0, 0 };
  for (int w = 0; w < 2; w++) for (int t = 0; t < 3; t++) { h[w][t] = 0xcbf29ce484222325ull; n[w][t] = 0; }
  int w = 0;
  for (char *l = s; l && *l; ) {
    char *e = strchr(l, '\n'); const size_t len = e ? (size_t)(e - l) + 1 : strlen(l);
    if (l[0] == '#') { if (!strncmp(l, "# field 3", 9)) w = 1; }
    else {
      const int t = l[0] == 'X' ? 0 : l[0] == 'C' ? 1 : l[0] == 'V' ? 2 : -1;
      CHECK(t >= 0);
      if (t >= 0) { h[w][t] = fnv(h[w][t], l, len); n[w][t]++; }
      if (t == 1) { char k; unsigned a; unsigned long long ln, gap; if (sscanf(l, "C %c %x %llu %llu", &k, &a, &ln, &gap) == 4) { span[w] += ln + gap; rw[w] += k != 'I'; } }
    }
    l = e ? e + 1 : NULL;
  }
  if (nf == N) for (int i = 0; i < 2; i++) {
    const Field *x = &f[1 + i];
    CHECK(h[i][0] == x->xh && n[i][0] == x->xn);
    CHECK(h[i][1] == x->ch && n[i][1] == x->cn);
    CHECK(h[i][2] == x->vh && n[i][2] == x->vn);
    CHECK(rw[i] == x->vn);
  }
  /* field 3's records span the clocks from field 2's end to field 3's end (1364 clocks a line, 262 lines, within a refresh and the short line) */
  if (nf == N) {
    const long long t2 = (long long)f[1].v * 1364 + f[1].h, t3 = (long long)f[2].v * 1364 + f[2].h + 262ll * 1364;
    const long long d = (long long)span[1] - (t3 - t2);   /* the field ends at a step end: a halt placed after its last cycle (a refresh) and the short line move it a little */
    CHECK(d > -64 && d < 64);
    if (!(d > -64 && d < 64)) fprintf(stderr, "  span %llu, beams %u,%u -> %u,%u\n", (unsigned long long)span[1], f[1].v, f[1].h, f[2].v, f[2].h);
  }

  /* 5. the input script on the game-frame clock (the ROM reads its pads every field: g = n - 1) */
  FILE *sf = fopen(in, "w");
  fputs("ports pad pad\n# frame buttons\n1 A\n3 B\n4 -\n5 2:X\n", sf); fclose(sf);
  setenv("SNESRECOMP_REF_TRACE", d1, 1); setenv("SNESRECOMP_REF_INPUT", in, 1);
  CoreRunResult *ri = calloc(1, sizeof *ri);
  run(rom, ri);
  free(dig); dig = slurp(d1, NULL);
  const unsigned nfi = fields_of(dig, f, N + 2);
  static const unsigned want[N] = { 0x100, 0x100, 0x001, 0x000, 0x000, 0x000 };   /* A, A, B, none, (pad 2 X), none */
  CHECK(nfi == N);
  for (unsigned i = 0; i < nfi && i < N; i++) {
    CHECK(f[i].input == want[i]);
    const uint8_t *rec = &ri->wram[INPUT_ROM_REC + INPUT_ROM_STRIDE * i];
    if (i + 1 < N) {   /* the last field's NMI may not have finished its record */
      CHECK(rec[0] == (want[i] & 0x100 ? 0x80 : 0) && rec[1] == (want[i] & 1 ? 0x80 : 0));
      CHECK(rec[2] == (i == 4 ? 0x40 : 0));   /* field 5: pad 2's X ($421A bit 6) */
    }
  }
  unsetenv("SNESRECOMP_REF_INPUT");

  /* 6. the power-on image */
  uint8_t *img = malloc(0x20000);
  for (unsigned i = 0; i < 0x20000; i++) img[i] = (uint8_t)(i * 7 + 3);
  FILE *wf = fopen(wr, "wb"); fwrite(img, 1, 0x20000, wf); fclose(wf);
  setenv("SNESRECOMP_REF_WRAM", wr, 1);
  CoreRunResult *rw2 = calloc(1, sizeof *rw2);
  run(rom, rw2);
  CHECK(rw2->wram[0x1f000] == img[0x1f000] && rw2->wram[0x1ffff] == img[0x1ffff]);
  CHECK(off->wram[0x1f000] == 0);
  free(dig); dig = slurp(d1, NULL);
  CHECK(dig && strstr(dig, "H image wram bytes=131072 read=131072"));

  clear_env();
  remove(d1); remove(d2); remove(st); remove(in); remove(wr);
  free(img); free(dig); free(dig2); free(s); free(off); free(on); free(again); free(ri); free(rw2); free(rom);
  if (g_fail) { fprintf(stderr, "core reftrace: %d failures\n", g_fail); return 1; }
  printf("core reftrace: ok (%u fields, x %llu c %llu v %llu in field 2)\n", N, nf == N ? f[1].xn : 0ull, nf == N ? f[1].cn : 0ull, nf == N ? f[1].vn : 0ull);
  return 0;
}
