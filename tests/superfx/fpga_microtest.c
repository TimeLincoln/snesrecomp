/* SNESRECOMP_TIMING_REF=fpga: the Super FX core against the numbers the MiSTer GSU core measured (GHDL simulation, not
 * needed here) for 89 synthetic programs at both clock speeds, kept in fpga_microtests.txt (see its header). Each program
 * runs through superfx.c with the S-CPU event stream of the measurement; results (registers, RAM, S-CPU read values,
 * retired instructions, SFR/PBR/CBR/COLR/ROMDR) and the run duration, SFR.G rise to fall relative to the minimal STOP
 * program at the same clock, must equal the measured ones. Programs the FPGA does not run to a STOP are listed there
 * with a "skip" reason (documented as not mimicked). The synthetic programs contain no game content.
 *
 * usage: fpga_microtest [path/to/fpga_microtests.txt] */
#include "../../runner/src/snes/superfx.c"

static uint8_t romb[1 << 17], ramb[1 << 16];

typedef struct Result {
  int64_t go1, go0;
  int ins;
  uint16_t regs[16];
  uint16_t sfr;
  uint8_t pbr, colr, romdr;
  uint16_t cbr;
  uint8_t mem[4096];
  int nreads;
  int reads[256];
} Result;

typedef struct Test {
  char name[64];
  int clsr;
  char *rom0, *rom2000, *ev;
  char skip[160];
  int noreads;
  int has_exp;
  int64_t dur;
  int ins;
  uint16_t regs[16];
  char misc[96];
  char *mem, *reads;
  Result got;
  int64_t got_dur;
} Test;

static void advance(SuperFx *fx, uint64_t to, Result *r) {
  for (;;) {
    if (!(fx->sfr & SFR_G)) { if (to > fx->master_clock) fx->master_clock = to; break; }
    if (fx->master_clock >= to) break;
    fx->clock_credit = 0;
    run_one(fx);
    uint32_t cr = (uint32_t)(-fx->clock_credit);
    fx->master_clock += cr; fx->clock_credit = 0;
    r->ins++;
    if (!(fx->sfr & SFR_G)) r->go0 = (int64_t)fx->master_clock;
  }
}

static void hex_into(uint8_t *dst, const char *h) {
  for (; h[0] && h[1] && h[0] != '\n'; h += 2) {
    unsigned v; sscanf((char[]){h[0], h[1], 0}, "%x", &v); *dst++ = (uint8_t)v;
  }
}

static void run_test(Test *t) {
  Result *r = &t->got;
  memset(r, 0, sizeof *r);
  r->go1 = -1; r->go0 = -1;
  memset(romb, 0xff, sizeof romb); memset(ramb, 0, sizeof ramb);
  hex_into(romb, t->rom0); hex_into(romb + 0x2000, t->rom2000);
  SuperFx *fx = superfx_create(romb, sizeof romb, ramb, sizeof ramb);
  uint64_t tm = 0; int len = 8;
  char *ev = strdup(t->ev), *save = NULL;
  for (char *line = strtok_r(ev, "|", &save); line; line = strtok_r(NULL, "|", &save)) {
    char c = line[0]; int a = 0, d = 0;
    if (c == 'L') sscanf(line + 1, "%d", &len);
    else if (c == 'I') { sscanf(line + 1, "%d", &a); tm += (uint64_t)a; advance(fx, tm, r); }
    else if (c == 'W' || c == 'R') {
      sscanf(line + 1, "%d %d", &a, &d); tm += (uint64_t)len; advance(fx, tm, r);
      uint8_t bank = (uint8_t)(a >> 16); uint16_t adr = a & 0xffff;
      if (c == 'W') {
        if (adr >= 0x3000 && adr < 0x3300) {
          int wasg = !!(fx->sfr & SFR_G);
          superfx_cpu_write_io(fx, adr, (uint8_t)d);
          if (!wasg && (fx->sfr & SFR_G)) {   /* a start delay is negative credit: G rises later */
            fx->master_clock = tm + (fx->clock_credit < 0 ? (uint64_t)-fx->clock_credit : 0);
            fx->clock_credit = 0;
            if (r->go1 < 0) r->go1 = (int64_t)fx->master_clock;
          }
        } else if (bank == 0x70 || bank == 0x71)
          superfx_cpu_write_ram(fx, ((uint32_t)(bank & 1) << 16) | adr, (uint8_t)d);
      } else {
        uint8_t v;
        if (adr >= 0x3000 && adr < 0x3300) v = superfx_cpu_read_io(fx, adr);
        else if (bank == 0x70 || bank == 0x71) v = superfx_cpu_read_ram(fx, ((uint32_t)(bank & 1) << 16) | adr, 0);
        else {
          uint32_t off = bank < 0x40 ? ((uint32_t)bank << 15) | (adr & 0x7fff)
                                     : ((uint32_t)(bank - 0x40) << 16) | adr;
          v = superfx_cpu_read_rom(fx, off, 0);
        }
        if (r->nreads < 256) r->reads[r->nreads++] = v;
      }
    }
  }
  free(ev);
  tm += 200; advance(fx, tm, r);
  for (int i = 0; i < 16; i++) r->regs[i] = rv(fx, i);
  r->sfr = fx->sfr; r->pbr = fx->pbr; r->cbr = fx->cbr; r->colr = fx->colr; r->romdr = fx->romdr;
  if (fx->ramcl) step_clocks(fx, SFX_K_WAIT, fx->ramcl);
  memcpy(r->mem, ramb, sizeof r->mem);
  superfx_destroy(fx);
}

static char *dupstr(const char *s) { return strdup(s); }

int main(int argc, char **argv) {
  const char *path = argc > 1 ? argv[1] : "tests/superfx/fpga_microtests.txt";
  setenv("SNESRECOMP_TIMING_REF", "fpga", 1);
  FILE *f = fopen(path, "r");
  if (!f) { fprintf(stderr, "cannot open %s\n", path); return 2; }
  static Test tests[256]; int n = 0;
  static char line[1 << 16];
  Test *t = NULL;
  while (fgets(line, sizeof line, f)) {
    size_t l = strlen(line);
    while (l && (line[l - 1] == '\n' || line[l - 1] == '\r')) line[--l] = 0;
    if (line[0] == '#' || !line[0]) continue;
    if (!strncmp(line, "test ", 5)) {
      t = &tests[n++];
      memset(t, 0, sizeof *t);
      sscanf(line + 5, "%63s clsr=%d", t->name, &t->clsr);
    } else if (!t) continue;
    else if (!strncmp(line, "rom0 ", 5)) t->rom0 = dupstr(line + 5);
    else if (!strncmp(line, "rom2000 ", 8)) t->rom2000 = dupstr(line + 8);
    else if (!strncmp(line, "rom2000", 7)) t->rom2000 = dupstr("");
    else if (!strncmp(line, "ev ", 3)) t->ev = dupstr(line + 3);
    else if (!strncmp(line, "skip ", 5)) snprintf(t->skip, sizeof t->skip, "%.150s", line + 5);
    else if (!strncmp(line, "dur ", 4)) { t->has_exp = 1; t->dur = atoll(line + 4); }
    else if (!strncmp(line, "ins ", 4)) t->ins = atoi(line + 4);
    else if (!strncmp(line, "regs ", 5)) {
      const char *p = line + 5;
      for (int i = 0; i < 16; i++) { unsigned v; int k; sscanf(p, "%x%n", &v, &k); t->regs[i] = (uint16_t)v; p += k; }
    } else if (!strncmp(line, "misc ", 5)) snprintf(t->misc, sizeof t->misc, "%.90s", line + 5);
    else if (!strncmp(line, "mem", 3)) t->mem = dupstr(line[3] ? line + 4 : "");
    else if (!strncmp(line, "noreads", 7)) t->noreads = 1;
    else if (!strncmp(line, "reads", 5)) t->reads = dupstr(line[5] ? line + 6 : "");
  }
  fclose(f);
  /* baselines: the STOP-only programs */
  int64_t base[2] = {-1, -1};
  for (int i = 0; i < n; i++) {
    run_test(&tests[i]);
    if (!strncmp(tests[i].name, "stop_c", 6))
      base[tests[i].clsr] = tests[i].got.go0 - tests[i].got.go1;
  }
  int fails = 0, ran = 0, skipped = 0;
  for (int i = 0; i < n; i++) {
    Test *x = &tests[i]; Result *r = &x->got;
    if (x->skip[0]) { skipped++; continue; }
    ran++;
    char bad[512]; bad[0] = 0;
#define NOTE(...) snprintf(bad + strlen(bad), sizeof bad - strlen(bad), __VA_ARGS__)
    int64_t dur = (r->go1 < 0 || r->go0 < 0 || base[x->clsr] < 0) ? INT64_MIN : r->go0 - r->go1 - base[x->clsr];
    if (dur != x->dur) NOTE(" duration %lld (want %lld);", (long long)dur, (long long)x->dur);
    if (r->ins != x->ins) NOTE(" instructions %d (want %d);", r->ins, x->ins);
    for (int k = 0; k < 16; k++) if (r->regs[k] != x->regs[k]) NOTE(" R%d %04x (want %04x);", k, r->regs[k], x->regs[k]);
    char misc[96];
    snprintf(misc, sizeof misc, "SFR=%x PBR=%x CBR=%x COLR=%x ROMDR=%x", r->sfr, r->pbr, r->cbr, r->colr, r->romdr);
    if (strcmp(misc, x->misc)) NOTE(" misc [%s] (want [%s]);", misc, x->misc);
    uint8_t want_mem[4096] = {0};
    for (const char *p = x->mem; *p;) {
      unsigned a, v; int k;
      if (sscanf(p, "%x:%x%n", &a, &v, &k) != 2) break;
      if (a < sizeof want_mem) want_mem[a] = (uint8_t)v;
      p += k; while (*p == ' ') p++;
    }
    if (memcmp(want_mem, r->mem, sizeof want_mem)) {
      unsigned a = 0; while (want_mem[a] == r->mem[a]) a++;
      NOTE(" RAM[%x]=%02x (want %02x);", a, r->mem[a], want_mem[a]);
    }
    int nr = 0, rbad = 0;
    for (const char *p = x->reads; *p;) {
      int v, k;
      if (sscanf(p, "%d%n", &v, &k) != 1) break;
      if (nr >= r->nreads || r->reads[nr] != v) rbad = 1;
      nr++; p += k; while (*p == ' ') p++;
    }
    if (!x->noreads && (nr != r->nreads || rbad)) NOTE(" S-CPU read values differ;");
    if (bad[0]) { fprintf(stderr, "FAIL %s:%s\n", x->name, bad); fails++; }
  }
  printf("fpga_microtest: %d programs compared, %d skipped (not mimicked), %d differ\n", ran, skipped, fails);
  return fails != 0;
}
