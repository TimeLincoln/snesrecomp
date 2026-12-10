/* ih_golden.c: loader of the golden trace file (format in the file's header and refs/insn-trace/gen.cpp). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ih_golden.h"

uint8_t ih_golden_pack_p(const IhRegs *g) { return (uint8_t)(g->n << 7 | g->v << 6 | g->mf << 5 | g->xf << 4 | g->d << 3 | g->i << 2 | g->z << 1 | g->c); }

static void unpack(IhRegs *r, unsigned a, unsigned x, unsigned y, unsigned s, unsigned pc, unsigned d, unsigned k, unsigned b, unsigned p, unsigned e) {
  r->a = (uint16_t)a; r->x = (uint16_t)x; r->y = (uint16_t)y; r->sp = (uint16_t)s; r->pc = (uint16_t)pc; r->dp = (uint16_t)d; r->k = (uint8_t)k; r->db = (uint8_t)b;
  r->n = p >> 7 & 1; r->v = p >> 6 & 1; r->mf = p >> 5 & 1; r->xf = p >> 4 & 1; r->d = p >> 3 & 1; r->i = p >> 2 & 1; r->z = p >> 1 & 1; r->c = p & 1; r->e = e & 1;
}

IhGold *ih_golden_load(const char *path, size_t *count) {
  FILE *f = fopen(path, "r");
  if (!f) { fprintf(stderr, "cannot open golden trace %s\n", path); return NULL; }
  size_t cap = 1024, n = 0;
  IhGold *g = malloc(cap * sizeof *g);
  char *line = malloc(1 << 14);
  if (!g || !line) { fclose(f); free(g); free(line); return NULL; }
  size_t lineno = 0;
  while (fgets(line, 1 << 14, f)) {
    lineno++;
    if (line[0] == '#' || line[0] == '\n') continue;
    if (n == cap) { cap *= 2; g = realloc(g, cap * sizeof *g); if (!g) { fclose(f); free(line); return NULL; } }
    IhGold *c = &g[n];
    memset(c, 0, sizeof *c);
    unsigned a, x, y, s, pc, d, k, b, p, e, q, pos = 0;
    char kind, eq[4];
    if (sscanf(line, "%c %3s %x %x %x %x %x %x %x %x %x ;%n", &kind, eq, &a, &x, &y, &s, &pc, &d, &k, &b, &p, (int *)&pos) != 11 || strlen(eq) != 2) goto bad;
    e = eq[0] - '0'; q = eq[1] - '0';
    c->kind = kind; c->pending = q;
    unpack(&c->in, a, x, y, s, pc, d, k, b, p, e);
    const char *t = line + pos;
    for (;;) {
      while (*t == ' ') t++;
      if (*t == ';') { t++; break; }
      if (c->n >= IH_MAXEV) goto bad;
      IhEv *ev = &c->ev[c->n++];
      if (*t == 'I') { *ev = (IhEv){IH_EV_I, 0, 0}; t++; }
      else if (*t == 'R' || *t == 'W') {
        char *end; const unsigned long adr = strtoul(t + 1, &end, 16);
        if (*end != '=') goto bad;
        const unsigned long v = strtoul(end + 1, &end, 16);
        *ev = (IhEv){*t == 'R' ? IH_EV_R : IH_EV_W, (uint8_t)v, (uint32_t)adr};
        t = end;
      } else goto bad;
    }
    if (sscanf(t, "%x %x %x %x %x %x %x %x %x %x", &a, &x, &y, &s, &pc, &d, &k, &b, &p, &e) != 10) goto bad;
    unpack(&c->out, a, x, y, s, pc, d, k, b, p, e);
    n++;
    continue;
  bad:
    fprintf(stderr, "golden trace %s: malformed line %zu\n", path, lineno);
    fclose(f); free(g); free(line); return NULL;
  }
  fclose(f); free(line);
  *count = n;
  return g;
}
