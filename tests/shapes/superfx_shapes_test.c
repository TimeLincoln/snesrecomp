/*
 * superfx_shapes: the Super FX shape table equals the core, per timing reference.
 *
 * Random contexts (opcode, prefix state, clock select, multiplier mode, pixel depth, fetch source, pixel-cache state, random registers
 * and memory, random ROM/RAM buffer remaining times) run one instruction on the real core (built with SNESRECOMP_SUPERFX_PROBE); the
 * table's items evaluated for the same buffer state must equal what the core did: every STEP's clocks, the total, the buffer state
 * after, and with idle buffers every Game Pak access in order. Each timing reference has its own descriptor and pinned hash; the
 * bsnes/fpga differences are classified (the access sequence differs: behavior; only lengths and placement differ: timing).
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/superfx_shapes.h"

#define GOLDEN_BSNES 0x7db992d0cc30abd7ull
#define GOLDEN_FPGA  0x924f2e7627fa9074ull
#define GOLDEN_DIFF_BEHAVIOR 43008u
#define GOLDEN_DIFF_TIMING 270720u

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint64_t rng = 0x243f6a8885a308d3ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

static unsigned steps_only(const SfxItem *in, unsigned n, SfxItem *out) {
  unsigned k = 0;
  for (unsigned i = 0; i < n; i++) if (in[i].kind == SFX_I_STEP) out[k++] = in[i];
  return k;
}

static void check_ref(SnesTimingRef ref, unsigned long long golden) {
  const char *nm = ref == SNES_TIMING_REF_FPGA ? "fpga" : "bsnes";
  const SfxShapeTable *t = sfx_shape_table(ref);
  CHECK(t != NULL, "%s table built", nm);
  if (!t) return;
  CHECK(t->hash == golden, "%s hash %#llx", nm, (unsigned long long)t->hash);
  SfxProbe *p = sfx_probe_new(ref);
  unsigned mism_buf = 0;
  for (unsigned trial = 0; trial < 60000; trial++) {
    const uint32_t key = sfx_key(rnd() & 255, rnd() & 3, rnd() & 1, rnd() & 1, rnd() & 3);
    const unsigned extras = sfx_extras_full(rnd() % SFX_FETCHES, rnd() % SFX_PIXES, rnd() & 1, rnd() & 1, rnd() % SFX_EXTS, rnd() & 1);
    unsigned rr = rnd() % 3 ? 0 : 1 + rnd() % 14, ar = rnd() % 3 ? 0 : 1 + rnd() % 14;
    /* fpga, an operand fetched uncached in mid-instruction (ext X2/X3_UNCACHED[_RAM]): the core restores the RAM unit's busy time after an operand
     * fetch (pipe_ram_operand) and starts uncached ROM fetches one clock-enable early while the ROM buffer loads, so a busy buffer is waited for twice /
     * costs a different step; a shape holds one wait per buffer. Exact for idle buffers only (the bsnes table is exact at every state). */
    { const unsigned e = (extras >> 6) & 15; if (ref == SNES_TIMING_REF_FPGA && (e == SFX_EXT_X2_UNCACHED || e == SFX_EXT_X3_UNCACHED || e == SFX_EXT_X2_UNCACHED_RAM || e == SFX_EXT_X3_UNCACHED_RAM)) rr = ar = 0; }
    uint64_t seed = rng; (void)seed;
    sfx_probe_setup(p, key, extras, rr, ar, &rng);
    SfxItem got[256]; unsigned n = 0, cost = 0, ra = 0, aa = 0;
    const int ok = sfx_probe_run(p, got, 256, &n, &cost, &ra, &aa);
    CHECK(ok, "%s key %05X extras %u: probe run", nm, key, extras);
    if (!ok) continue;
    const SfxShape *s = sfx_shape_lookup(t, key, extras);
    CHECK(s != NULL, "%s key %05X extras %u: no shape", nm, key, extras);
    if (!s) continue;
    SfxItem want[256]; unsigned total = 0, rom_after = 0, ram_after = 0;
    const unsigned wn = sfx_shape_eval(t, s, rr, ar, want, 256, &total, &rom_after, &ram_after);
    SfxItem g[256], w[256];
    const unsigned gs = steps_only(got, n, g), wsn = steps_only(want, wn, w);
    int same = gs == wsn && total == cost && rom_after == ra && ram_after == aa;
    for (unsigned i = 0; same && i < gs; i++) same = g[i].clocks == w[i].clocks;
    if (!rr && !ar) {   /* idle buffers: the whole access sequence too */
      same = same && n == wn;
      for (unsigned i = 0; same && i < n; i++) same = got[i].kind == want[i].kind && got[i].clocks == want[i].clocks;
    }
    if (!same && ++mism_buf <= 12) {
      printf("  %s key %05X (op %02X alt %u clsr %u ms0 %u md %u) extras %u rom_rem %u ram_rem %u: core cost %u steps %u after %u/%u; table total %u steps %u after %u/%u\n",
             nm, key, key & 255, (key >> 8) & 3, (key >> 10) & 1, (key >> 11) & 1, key >> 12, extras, rr, ar, cost, gs, ra, aa, total, wsn, rom_after, ram_after);
    }
    CHECK(same, "%s trial %u mismatch", nm, trial);
  }
  sfx_probe_free(p);

  /* every key has a shape for every extras */
  unsigned missing = 0;
  for (uint32_t k = 0; k < SFX_KEYS; k++) for (unsigned x = 0; x < SFX_EXTRAS; x++) missing += sfx_shape_lookup(t, k, x) == NULL;
  CHECK(!missing, "%s: %u missing entries", nm, missing);

  const QmShapeTable *d = sfx_shape_descriptor(ref);
  CHECK(d && d->hash == t->hash && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "gsu") && d->table == t, "%s descriptor", nm);
  unsigned ne = 0; const QmEdge *e = d->edges(d->table, sfx_key(0x10, 0, 0, 0, 0), 0, &ne);
  CHECK(e && ne == 1 && e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "%s edges", nm);
  CHECK(d->lookup(d->table, SFX_KEYS, 0) == NULL, "%s lookup out of range", nm);
  DeviceShapeSet *set = sfx_shape_set(ref);
  CHECK(set->tables[QM_SHAPE_INSN] == d && set->ref == ref, "%s set", nm);

  /* a mutated step changes the hash */
  SfxShapeTable *m = malloc(sizeof *m); *m = *t;   /* the index is 64 MB: not a stack object */
  SfxItem *pool = malloc(sizeof(SfxItem) * t->npool); memcpy(pool, t->pool, sizeof(SfxItem) * t->npool); m->pool = pool;
  for (unsigned i = 0; i < m->npool; i++) if (pool[i].kind == SFX_I_STEP) { pool[i].clocks++; break; }
  CHECK(sfx_shape_table_hash(m) != t->hash, "%s mutation changes hash", nm);
  free(pool); free(m);
}

/* bsnes vs fpga: classify the entries that differ */
static void classify(const SfxShapeTable *b, const SfxShapeTable *f, unsigned *behavior, unsigned *timing) {
  *behavior = *timing = 0;
  for (uint32_t k = 0; k < SFX_KEYS; k++) for (unsigned x = 0; x < SFX_EXTRAS; x++) {
    const SfxShape *sb = sfx_shape_lookup(b, k, x), *sf = sfx_shape_lookup(f, k, x);
    const SfxItem *ib = sfx_shape_items(b, sb), *iff = sfx_shape_items(f, sf);
    unsigned diff = sb->n != sf->n;
    for (unsigned i = 0; !diff && i < sb->n; i++) diff = memcmp(&ib[i], &iff[i], sizeof(SfxItem)) != 0;
    if (!diff) continue;
    /* behavior: the sequence of Game Pak accesses (kind and order) differs; timing: same accesses, other lengths or placement */
    SfxItem a[64], c[64]; unsigned na = 0, nc = 0;
    for (unsigned i = 0; i < sb->n; i++) if (ib[i].kind >= SFX_I_MEM_ROM_READ && ib[i].kind <= SFX_I_MEM_RAM_WRITE) a[na++] = ib[i];
    for (unsigned i = 0; i < sf->n; i++) if (iff[i].kind >= SFX_I_MEM_ROM_READ && iff[i].kind <= SFX_I_MEM_RAM_WRITE) c[nc++] = iff[i];
    int beh = na != nc;
    for (unsigned i = 0; !beh && i < na; i++) beh = a[i].kind != c[i].kind;
    if (beh) (*behavior)++; else (*timing)++;
  }
}

int main(void) {
  check_ref(SNES_TIMING_REF_BSNES, GOLDEN_BSNES);
  check_ref(SNES_TIMING_REF_FPGA, GOLDEN_FPGA);
  const SfxShapeTable *b = sfx_shape_table(SNES_TIMING_REF_BSNES), *f = sfx_shape_table(SNES_TIMING_REF_FPGA);
  unsigned beh = 0, tim = 0;
  if (b && f) {
    classify(b, f, &beh, &tim);
    printf("bsnes/fpga differing entries: %u behavior (access sequence differs), %u timing (lengths/placement only)\n", beh, tim);
    CHECK(beh == GOLDEN_DIFF_BEHAVIOR && tim == GOLDEN_DIFF_TIMING, "difference classes %u/%u", beh, tim);
    CHECK(b->hash != f->hash, "references hash differently");
  }
  printf("superfx shapes: %u checks, %u failures, bsnes %#llx fpga %#llx\n", g_checks, g_fail, b ? (unsigned long long)b->hash : 0ull, f ? (unsigned long long)f->hash : 0ull);
  return g_fail != 0;
}
