/*
 * SA-1 instruction-edge trace (lockstep tooling, designs/sa1-compile.md "Lockstep").
 *
 * Included by sa1.c after the Sa1 struct. SNESRECOMP_SA1_EDGE_TRACE=FILE[,bw=N] writes one line per SA-1 instruction edge,
 * from the one function both tiers end an instruction with (sa1_step_end), so a compiled run and a run with
 * SNESRECOMP_SA1_COMPILED=0 print comparable files (tools/sa1_edge_diff.py names the first differing line):
 *   instr pc24 clock A X Y S D DB P e pending iram_hash bw_hash
 * `iram_hash` covers the 2 KiB I-RAM at every edge; BW-RAM is hashed every `bw` edges (default 4096, 0 = never) and the line
 * carries the last one, so a BW-RAM difference shows within `bw` edges and the diff tool then bisects with bw=1.
 * A window keeps a trace small: `,from=N,count=M` prints only edges with instruction number in [N, N+M) (count 0 = no end), and the
 * file is closed when the window ends.
 * Off (no env): one pointer test in sa1_step_end, nothing else. Not part of any saved state.
 */
#ifndef SNESRECOMP_SA1_EDGE_TRACE_H
#define SNESRECOMP_SA1_EDGE_TRACE_H

static FILE *g_sa1_edge_trace;
static uint32_t g_sa1_edge_bw_every = 4096;
static uint64_t g_sa1_edge_bw_hash;
static uint64_t g_sa1_edge_from, g_sa1_edge_count;   /* the window (instruction numbers) */

static uint64_t sa1_edge_fnv(uint64_t h, const uint8_t *p, size_t n) {
  for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
  return h;
}

static void sa1_edge_trace_init(void) {
  static int done;
  if (done) return;
  done = 1;
  const char *spec = getenv("SNESRECOMP_SA1_EDGE_TRACE");
  if (!spec || !*spec) return;
  char path[1024];
  size_t n = 0;
  while (spec[n] && spec[n] != ',' && n + 1 < sizeof path) { path[n] = spec[n]; n++; }
  path[n] = 0;
  const char *bw = strstr(spec, ",bw=");
  if (bw) g_sa1_edge_bw_every = (uint32_t)strtoul(bw + 4, NULL, 10);
  const char *fr = strstr(spec, ",from="), *ct = strstr(spec, ",count=");
  if (fr) g_sa1_edge_from = strtoull(fr + 6, NULL, 10);
  if (ct) g_sa1_edge_count = strtoull(ct + 7, NULL, 10);
  g_sa1_edge_trace = fopen(path, "w");
}

static void sa1_edge_trace_line(Sa1 *sa1, uint32_t pc24) {
  const Interp816 *c = sa1->cpu;
  if (sa1->instructions < g_sa1_edge_from) return;
  if (g_sa1_edge_count && sa1->instructions >= g_sa1_edge_from + g_sa1_edge_count) {
    fclose(g_sa1_edge_trace);
    g_sa1_edge_trace = NULL;
    return;
  }
  /* The line is printed after the instruction: pc24 is the instruction that ran, the registers and clock are the edge after it. */
  if (g_sa1_edge_bw_every && sa1->bwram && sa1->bwram_size && sa1->instructions % g_sa1_edge_bw_every == 0)
    g_sa1_edge_bw_hash = sa1_edge_fnv(1469598103934665603ull, sa1->bwram, sa1->bwram_size);
  const uint64_t ih = sa1_edge_fnv(1469598103934665603ull, sa1->iram, sizeof sa1->iram);
  const unsigned p = (unsigned)(c->c | c->z << 1 | c->i << 2 | c->d << 3 | c->xf << 4 | c->mf << 5 | c->v << 6 | c->n << 7);
  fprintf(g_sa1_edge_trace, "%llu %06X %llu %04X %04X %04X %04X %04X %02X %02X %u %u %016llx %016llx\n",
          (unsigned long long)sa1->instructions, pc24, (unsigned long long)sa1->master_clock, c->a, c->x, c->y, c->sp, c->dp,
          c->db, p, (unsigned)c->e, (unsigned)sa1->step.pending, (unsigned long long)ih,
          (unsigned long long)g_sa1_edge_bw_hash);
}

#endif
