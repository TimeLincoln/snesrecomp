/* core_reftrace.c: see core_reftrace.h. Compiled only with SNESRECOMP_NEW_CORE. */
#define _POSIX_C_SOURCE 200809L
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "core_reftrace.h"
#include "core_log.h"
#include "core_scpu.h"
#include "interp816.h"

#define FNV0 0xcbf29ce484222325ull
static uint64_t fnv(uint64_t h, const void *p, size_t n) { const uint8_t *b = p; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

typedef struct RefStep { long frame; int pad; uint16_t b; } RefStep;
struct CoreRefTrace {
  FILE *dig, *str;
  unsigned from, count, field;
  uint64_t h[3], n[3];
  uint64_t prev_end; int first;
  int pend; QmEntry pe; uint64_t pe_end;   /* the cycle being merged (its pieces) */
  CoreCursor cur; int attached;            /* on the S-CPU's log */
  CoreBus inner;
  uint64_t pic; int pic_valid;
  int read_mark; unsigned gframes;
  RefStep *steps; size_t nsteps, next; uint16_t held[4]; int have_input, port1_none, port2_none, ports_set;
  const char *wram, *sram, *iram;
  int sa1;                                 /* an SA-1 cart: the reference hashes its BW-RAM and I-RAM even when empty (the FNV basis), refPatch refField */
  int anchored;                            /* records start at the anchor */
  uint64_t in_cycle;                       /* QM_EVENT_BIT mask of the halts counted into the cycle they end (core_reftrace_in_cycle) */
};

static void line(CoreRefTrace *t, int s, const char *b, int n) {
  if (!t->anchored) return;
  t->h[s] = fnv(t->h[s], b, (size_t)n); t->n[s]++;
  if (t->str && t->field + 1 >= t->from && t->field + 1 < t->from + t->count) fwrite(b, 1, (size_t)n, t->str);
}

/* ---- input script (the bsnes harness's parser) ---- */
static uint16_t buttons(const char *s) {
  static const char *const names[12] = { "B", "Y", "SELECT", "START", "UP", "DOWN", "LEFT", "RIGHT", "A", "X", "L", "R" };
  uint16_t m = 0;
  while (*s) {
    while (*s == '+' || *s == ' ' || *s == '\t') s++;
    size_t n = 0; while (s[n] && s[n] != '+' && s[n] != ' ' && s[n] != '\t' && s[n] != '\r' && s[n] != '\n') n++;
    if (!n) break;
    for (unsigned i = 0; i < 12; i++) if (strlen(names[i]) == n && !strncasecmp(s, names[i], n)) { m |= (uint16_t)(1u << i); break; }
    s += n;
  }
  return m;
}
static void advance(CoreRefTrace *t, long frame) {
  while (t->next < t->nsteps && t->steps[t->next].frame <= frame) { t->held[t->steps[t->next].pad] = t->steps[t->next].b; t->next++; }
}
static int load_input(CoreRefTrace *t, const char *p) {
  FILE *f = fopen(p, "rb"); if (!f) return 0;
  size_t cap = 64; t->steps = malloc(cap * sizeof *t->steps);
  char ln[512];
  while (t->steps && fgets(ln, sizeof ln, f)) {
    char *c = strchr(ln, '#'); if (c) *c = 0;
    char *q = ln; while (*q == ' ' || *q == '\t') q++;
    if (!*q || *q == '\n' || *q == '\r') continue;
    if (!strncmp(q, "ports", 5)) { char a[16] = "", b[16] = ""; sscanf(q + 5, "%15s %15s", a, b); t->port1_none = !strcmp(a, "none"); t->port2_none = !strcmp(b, "none"); t->ports_set = 1; continue; }
    char *end; const long fr = strtol(q, &end, 10); if (end == q) continue; q = end;
    while (*q == ' ' || *q == '\t') q++;
    int pad = 0; if (q[0] >= '1' && q[0] <= '4' && q[1] == ':') { pad = q[0] - '1'; q += 2; }
    while (*q == ' ' || *q == '\t') q++;
    if (t->nsteps == cap) { cap *= 2; RefStep *n = realloc(t->steps, cap * sizeof *n); if (!n) break; t->steps = n; }
    t->steps[t->nsteps++] = (RefStep){ fr, pad, (uint16_t)(*q == '-' ? 0 : buttons(q)) };
  }
  fclose(f);
  if (!t->steps) return 0;
  for (size_t i = 1; i < t->nsteps; i++) {   /* stable: by frame, then pad */
    RefStep s = t->steps[i]; size_t j = i;
    while (j && (t->steps[j - 1].frame > s.frame || (t->steps[j - 1].frame == s.frame && t->steps[j - 1].pad > s.pad))) { t->steps[j] = t->steps[j - 1]; j--; }
    t->steps[j] = s;
  }
  t->have_input = 1;
  advance(t, 1);
  return 1;
}

static unsigned env_u(const char *n) { const char *v = getenv(n); return v && *v ? (unsigned)strtoul(v, NULL, 10) : 0; }
static const char *env_s(const char *n) { const char *v = getenv(n); return v && *v ? v : NULL; }
CoreRefTrace *core_reftrace_from_env(char *err, size_t errn) {
  const char *d = env_s("SNESRECOMP_REF_TRACE");
  if (err && errn) err[0] = 0;
  if (!d) return NULL;
  CoreRefTrace *t = calloc(1, sizeof *t);
  if (!t) { snprintf(err, errn, "ref trace: out of memory"); return NULL; }
  for (int i = 0; i < 3; i++) t->h[i] = FNV0;
  t->first = 1;
  if (!(t->dig = fopen(d, "w"))) { snprintf(err, errn, "ref trace: cannot write %s", d); free(t); return NULL; }
  const char *s = env_s("SNESRECOMP_REF_STREAM");
  if (s && !(t->str = fopen(s, "w"))) { snprintf(err, errn, "ref trace: cannot write %s", s); core_reftrace_free(t); return NULL; }
  t->from = env_u("SNESRECOMP_REF_FROM"); t->count = env_u("SNESRECOMP_REF_COUNT");
  if (t->str && !t->from) t->from = 1;
  if (t->str && !t->count) t->count = ~0u - t->from;
  const char *in = env_s("SNESRECOMP_REF_INPUT");
  if (in && !load_input(t, in)) { snprintf(err, errn, "ref trace: cannot read the input script %s", in); core_reftrace_free(t); return NULL; }
  t->wram = env_s("SNESRECOMP_REF_WRAM"); t->sram = env_s("SNESRECOMP_REF_SRAM"); t->iram = env_s("SNESRECOMP_REF_IRAM");
  return t;
}
void core_reftrace_free(CoreRefTrace *t) {
  if (!t) return;
  if (t->attached) core_cursor_detach(&t->cur);
  if (t->dig) fclose(t->dig);
  if (t->str) fclose(t->str);
  free(t->steps); free(t);
}
static void drain(CoreRefTrace *t);
void core_reftrace_in_cycle(CoreRefTrace *t, uint64_t kinds) { t->in_cycle = kinds; }
void core_reftrace_anchor(CoreRefTrace *t, Interp816 *cpu, unsigned v, unsigned h) {
  drain(t);   /* the entry's cycles: dropped (line() is off until here) */
  t->pend = 0; t->first = 1; t->anchored = 1;
  fprintf(t->dig, "H anchor pc=%06x beam=%u,%u\n", ((unsigned)cpu->k << 16) | cpu->pc, v, h);
  fflush(t->dig);
}
void core_reftrace_note(CoreRefTrace *t, const char *l) { fprintf(t->dig, "H %s\n", l); fflush(t->dig); }

/* ---- V: the S-CPU's bus ---- */
static uint8_t ref_read(void *ctx, uint32_t a) {
  CoreRefTrace *t = ctx;
  const uint8_t v = t->inner.read(t->inner.ctx, a);
  if ((a & 0x40fffe) == 0x4016 || (a & 0x40fff8) == 0x4218) t->read_mark = 1;
  char b[32]; const int n = snprintf(b, sizeof b, "V R %06x %02x\n", (unsigned)a, (unsigned)v);
  line(t, 2, b, n);
  return v;
}
static void ref_write(void *ctx, uint32_t a, uint8_t v) {
  CoreRefTrace *t = ctx;
  char b[32]; const int n = snprintf(b, sizeof b, "V W %06x %02x\n", (unsigned)a, (unsigned)v);
  line(t, 2, b, n);
  t->inner.write(t->inner.ctx, a, v);
}
static bool ref_peek(void *ctx, uint32_t a, uint8_t *out) { CoreRefTrace *t = ctx; return t->inner.peek(t->inner.ctx, a, out); }
void core_reftrace_wrap_bus(CoreRefTrace *t, CoreBus *bus) {
  t->inner = *bus;
  bus->ctx = t; bus->read = ref_read; bus->write = ref_write; bus->peek = bus->peek ? ref_peek : NULL;
}

static void load_image(CoreRefTrace *t, const char *path, uint8_t *mem, size_t size, const char *what) {
  if (!path) return;
  if (!mem || !size) { fprintf(t->dig, "H image %s: no such memory on this board (%s not loaded)\n", what, path); return; }
  FILE *f = fopen(path, "rb");
  if (!f) { fprintf(t->dig, "H image %s: cannot read %s\n", what, path); return; }
  memset(mem, 0, size);
  const size_t got = fread(mem, 1, size, f); fclose(f);
  fprintf(t->dig, "H image %s bytes=%u read=%u\n", what, (unsigned)size, (unsigned)got);
}
void core_reftrace_poweron(CoreRefTrace *t, uint8_t *wram, size_t wram_size, uint8_t *sram, size_t sram_size, uint8_t *iram, size_t iram_size, int sa1) {
  t->sa1 = sa1;
  load_image(t, t->wram, wram, wram_size, "wram");
  load_image(t, t->sram, sram, sram_size, sa1 ? "bwram" : "sram");
  if (sa1) load_image(t, t->iram, iram, iram_size, "iram");
  if (t->have_input && (t->port1_none || t->port2_none)) fprintf(t->dig, "H ports %s %s: a port set to none has no device on the board (its data line reads 0)\n", t->port1_none ? "none" : "pad", t->port2_none ? "none" : "pad");
  fflush(t->dig);
}

/* ---- X ---- */
static void drain(CoreRefTrace *t);
static void flush(CoreRefTrace *t);
void core_reftrace_edge(CoreRefTrace *t, Interp816 *cpu) {
  drain(t); flush(t);   /* the instruction's cycles: complete at its edge */
  char b[96];
  const int n = snprintf(b, sizeof b, "X %06x %04x %04x %04x %04x %04x %02x %02x %u\n", ((unsigned)cpu->k << 16) | cpu->pc, cpu->a, cpu->x, cpu->y, cpu->sp,
                         cpu->dp, cpu->db, interp816_getFlags(cpu), cpu->e ? 1u : 0u);
  line(t, 0, b, n);
}

/* ---- C ---- */
static void flush(CoreRefTrace *t) {
  if (!t->pend) return;
  t->pend = 0;
  const char k = t->pe.reserved == CORE_ACC_READ ? 'R' : t->pe.reserved == CORE_ACC_WRITE ? 'W' : 'I';
  const uint64_t gap = t->first ? 0 : t->pe.start - t->prev_end;
  t->first = 0; t->prev_end = t->pe_end;
  char b[96];
  const int n = snprintf(b, sizeof b, "C %c %06x %llu %llu\n", k, k == 'I' ? 0u : (unsigned)t->pe.arg, (unsigned long long)(t->pe_end - t->pe.start), (unsigned long long)gap);
  line(t, 1, b, n);
}
static void log_entry(CoreRefTrace *t, const QmEntry *e) {
  if (e->kind != QM_UNIT_INSN) {
    /* a halt that is part of the cycle in progress or just ended (it starts at that cycle's end so far): the record runs to its end */
    if (t->pend && e->kind >= 0x80u && e->kind < 0xc0u && (t->in_cycle & QM_EVENT_BIT(e->kind)) && e->start == t->pe_end) { t->pe_end += e->length; return; }
    if (e->kind == QM_EVENT_WAIT) fprintf(t->dig, "H wait laps skipped at %llu: not comparable record by record\n", (unsigned long long)e->start);
    return;   /* halts (DMA, HDMA, refresh) fall in the gaps; nothing else is a bus cycle */
  }
  /* the second piece of a cycle cut by an event: the same cycle index, not at its cycle's start (unit_offset > the cycle's start; a unit's cycle 0 starts at 0) */
  if (t->pend && e->pos == t->pe.pos && e->unit_offset != 0 && e->unit_offset > t->pe.unit_offset) { t->pe_end = e->start + e->length; return; }
  flush(t);
  t->pend = 1; t->pe = *e; t->pe_end = e->start + e->length;
}

static void drain(CoreRefTrace *t) { QmEntry e; if (t->attached) while (core_cursor_next(&t->cur, &e)) log_entry(t, &e); }
void core_reftrace_attach(CoreRefTrace *t, CoreLog *log) { if (t->attached) core_cursor_detach(&t->cur); core_cursor_attach(&t->cur, log); t->attached = 1; }
void core_reftrace_detach(CoreRefTrace *t) { if (t->attached) { drain(t); core_cursor_detach(&t->cur); } t->attached = 0; }

void core_reftrace_unanchor(CoreRefTrace *t) { drain(t); flush(t); t->anchored = 0; }
void core_reftrace_loaded(CoreRefTrace *t) { t->pend = 0; t->first = 1; }

void core_reftrace_picture(CoreRefTrace *t, const uint32_t *px, unsigned w, unsigned h) {
  uint64_t x = FNV0;
  for (unsigned y = 0; y < 224; y++) for (unsigned i = 0; i < 256; i++) {
    const uint32_t c = y < h && i < w ? px[(size_t)y * w + i] : 0;
    const uint16_t v = (uint16_t)(((c >> 19) & 31) << 10 | ((c >> 11) & 31) << 5 | ((c >> 3) & 31));
    x = fnv(x, &v, 2);
  }
  t->pic = x; t->pic_valid = 1;
}

static uint64_t mh(const uint8_t *p, size_t n) { return p && n ? fnv(FNV0, p, n) : 0; }
static uint64_t mh_chip(const uint8_t *p, size_t n) { return fnv(FNV0, p, p ? n : 0); }   /* an SA-1 cart's BW-RAM / I-RAM: hashed whatever the size */
void core_reftrace_field(CoreRefTrace *t, const CoreRefMem *m, unsigned v, unsigned h) {
  drain(t); flush(t);
  t->field++;
  const uint64_t oam = m->oam ? fnv(fnv(FNV0, m->oam, m->oam_size), m->oam_hi, m->oam_hi_size) : 0;
  fprintf(t->dig, "F %u x=%016llx:%llu c=%016llx:%llu v=%016llx:%llu wram=%016llx vram=%016llx cgram=%016llx oam=%016llx sram=%016llx iram=%016llx pic=%016llx beam=%u,%u input=%03x\n",
          t->field, (unsigned long long)t->h[0], (unsigned long long)t->n[0], (unsigned long long)t->h[1], (unsigned long long)t->n[1],
          (unsigned long long)t->h[2], (unsigned long long)t->n[2], (unsigned long long)mh(m->wram, m->wram_size), (unsigned long long)mh(m->vram, m->vram_size),
          (unsigned long long)mh(m->cgram, m->cgram_size), (unsigned long long)oam, (unsigned long long)(t->sa1 ? mh_chip(m->sram, m->sram_size) : mh(m->sram, m->sram_size)),
          (unsigned long long)(t->sa1 ? mh_chip(m->iram, m->iram_size) : mh(m->iram, m->iram_size)), (unsigned long long)(t->pic_valid ? t->pic : 0), v, h, (unsigned)t->held[0]);
  for (int i = 0; i < 3; i++) { t->h[i] = FNV0; t->n[i] = 0; }
  if (t->str && t->field + 1 == t->from) fprintf(t->str, "# field %u\n", t->field + 1);
  if (t->str && t->field + 1 > t->from && t->field + 1 < t->from + t->count) fprintf(t->str, "# field %u\n", t->field + 1);
  if (t->read_mark) t->gframes++;
  t->read_mark = 0;
  advance(t, (long)t->gframes + 1);
  fflush(t->dig);
  if (t->str && t->field + 1 >= t->from + t->count) fflush(t->str);
}
int core_reftrace_ports(const CoreRefTrace *t, unsigned none[2]) {
  if (!t->ports_set) return 0;
  none[0] = (unsigned)t->port1_none; none[1] = (unsigned)t->port2_none;
  return 1;
}
int core_reftrace_input(const CoreRefTrace *t, uint32_t *word) {
  if (!t->have_input) return 0;
  *word = (uint32_t)(t->held[0] & 0xfff) | (uint32_t)(t->port2_none ? 0 : t->held[1] & 0xfff) << 12;
  return 1;
}
#else
typedef int core_reftrace_disabled;
#endif
