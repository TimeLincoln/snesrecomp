/* ih_compiled.c: the compiled tier of the tier-equality test (ih_tier.h), replacing the stub: the program is compiled by the new emitter and
 * run as native code (spec I6; designs/new-emitter.md §5).
 *
 * Compile: the bytes the S-CPU sees at $80:8000-$80:FFBF (code over the background) go through tests/interp/ih_compile.py (the real analyzer,
 * the front end, recompiler/newcore/emit.py) to a C module, built with -DCE_EDGE_HOOK as a shared object and loaded; modules are cached by
 * (window bytes, entry state). Run: the fixture's pair; the module bound to its S-CPU (core_compiled.h) publishing instruction by instruction,
 * the fixture's step bookkeeping at every member's begin and end (ih_step_begin / ih_step_end), so the trace is comparable entry by entry and
 * edge by edge. Where the module hands back (an interrupt to take, code it does not have, a mode or generation check, WAI/STP/COP/BRK) the
 * interpreter makes the next step, then the module is entered again where it has an entry.
 *
 * The mixed policy (ih_compiled_set_mix): the first `at` steps on one tier, the rest on the other (the hand-back test, both directions, at
 * every edge). IH_ROOT (the tree) and IH_WORK (a work directory) come from the build. */
#define _GNU_SOURCE
#pragma GCC diagnostic ignored "-Wformat-truncation"   /* paths and messages are cut to their buffers on purpose */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "ih_tier.h"
#include "ih_compiled.h"
#include "core_compiled.h"

#ifndef IH_ROOT
#error "IH_ROOT (the source tree) must be defined"
#endif
#ifndef IH_WORK
#error "IH_WORK (a work directory) must be defined"
#endif
#define WIN_BASE 0x808000u
#define WIN_LEN 0x7fc0u

#define IH_ENTRY_CAP(nsteps) ((nsteps) * 64u + 4096u)
typedef struct ModCache { uint64_t hash; uint32_t entry; void *dl; const CeModule *mod; } ModCache;
static ModCache g_cache[1024]; static unsigned g_ncache;   /* one per distinct window and entry state of a test process */
static IhMix g_mix = { IH_MIX_NONE, 0, 0 };
static IhCompiledStats g_stats;
static char g_last_err[300];

void ih_compiled_set_mix(IhMix m) { g_mix = m; }
static char g_ram[1024];
static int g_pin = -1;
static char g_live[256];
void ih_compiled_set_live(const char *pcs) { snprintf(g_live, sizeof g_live, "%s", pcs ? pcs : ""); }
void ih_compiled_set_pin(int pin) { g_pin = pin; }
void ih_compiled_set_ram(const char *cfg) { snprintf(g_ram, sizeof g_ram, "%s", cfg ? cfg : ""); }
const IhCompiledStats *ih_compiled_stats(void) { return &g_stats; }
void ih_compiled_reset_stats(void) { memset(&g_stats, 0, sizeof g_stats); }
const char *ih_compiled_error(void) { return g_last_err; }

static uint64_t fnv(const uint8_t *b, size_t n, uint64_t h) { for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 1099511628211ull; } return h; }

const CeModule *ih_compiled_module(Ih *h, uint32_t pc24, int e, int m, int x) {
  uint8_t *win = malloc(WIN_LEN);
  for (uint32_t i = 0; i < WIN_LEN; i++) win[i] = ih_peek(h, WIN_BASE + i);
  const uint32_t ent = (pc24 << 3) | (uint32_t)(e << 2 | m << 1 | x);
  const uint64_t hash = fnv((const uint8_t *)g_live, strlen(g_live), fnv((const uint8_t *)g_ram, strlen(g_ram), fnv(win, WIN_LEN, 1469598103934665603ull ^ ent))) ^ (uint64_t)(g_pin + 1) * 0x9e3779b97f4a7c15ull;
  for (unsigned i = 0; i < g_ncache; i++) if (g_cache[i].hash == hash && g_cache[i].entry == ent) { free(win); return g_cache[i].mod; }
  if (g_ncache == sizeof g_cache / sizeof *g_cache) { free(win); snprintf(g_last_err, sizeof g_last_err, "module cache full"); return NULL; }
  char dir[512], path[700], cmd[3000], name[40];
  snprintf(name, sizeof name, "ce_m%016llx", (unsigned long long)hash);
  mkdir(IH_WORK, 0755);
  snprintf(dir, sizeof dir, "%s/%s", IH_WORK, name);
  mkdir(dir, 0755);
  snprintf(path, sizeof path, "%s/rom.bin", dir);
  FILE *f = fopen(path, "wb");
  if (!f || fwrite(win, 1, WIN_LEN, f) != WIN_LEN) { if (f) fclose(f); free(win); snprintf(g_last_err, sizeof g_last_err, "cannot write %s", path); return NULL; }
  fclose(f); free(win);
  char ramarg[600] = "";
  if (g_ram[0]) {
    snprintf(path, sizeof path, "%s/ram_images.cfg", dir);
    FILE *rf = fopen(path, "w");
    if (!rf) { snprintf(g_last_err, sizeof g_last_err, "cannot write %s", path); return NULL; }
    fputs(g_ram, rf); fclose(rf);
    snprintf(ramarg, sizeof ramarg, " --ram %s", path);
  }
  char livearg[300] = "";
  if (g_live[0]) snprintf(livearg, sizeof livearg, " --live %s", g_live);
  snprintf(cmd, sizeof cmd, "python3 -I %s/tests/interp/ih_compile.py %s %s %s %06X %d %d %d%s%s > %s/compile.log 2>&1", IH_ROOT, IH_ROOT, dir, name, pc24, e, m, x, ramarg, livearg, dir);
  if (system(cmd) != 0) { snprintf(g_last_err, sizeof g_last_err, "compile failed: see %s/compile.log", dir); return NULL; }
  char pinarg[40] = "";
  if (g_pin >= 0) snprintf(pinarg, sizeof pinarg, " -DCE_PIN_BEHAVIOR=%d", g_pin);
  snprintf(cmd, sizeof cmd, "${CC:-gcc} -std=c11 -O1 -fPIC -shared -Wall -Wextra -Werror -Wno-unused-parameter -Wno-unused-label -DSNESRECOMP_NEW_CORE -DCE_EDGE_HOOK%s "
           "-I %s/runner/src/snes -I %s/runner/src/snes/queue -I %s/runner/src/core %s/%s.c -o %s/%s.so >> %s/compile.log 2>&1",
           pinarg, IH_ROOT, IH_ROOT, IH_ROOT, dir, name, dir, name, dir);
  if (system(cmd) != 0) { snprintf(g_last_err, sizeof g_last_err, "C compile failed: see %s/compile.log", dir); return NULL; }
  snprintf(path, sizeof path, "%s/%s.so", dir, name);
  void *dl = dlopen(path, RTLD_NOW | RTLD_LOCAL);
  if (!dl) { snprintf(g_last_err, sizeof g_last_err, "dlopen: %s", dlerror()); return NULL; }
  const CeModule *mod = dlsym(dl, name);
  if (!mod) { snprintf(g_last_err, sizeof g_last_err, "no module symbol in %s", path); return NULL; }
  g_cache[g_ncache++] = (ModCache){ hash, ent, dl, mod };
  return mod;
}

/* ---- the run ---- */
typedef struct Run { Ih *h; CeCtx *x; unsigned steps, nsteps, limit; int failed; } Run;
static void hook(void *ctx, int phase, uint32_t pc24) {
  Run *r = ctx;
  if (phase == CE_HOOK_BEGIN) {
    const Interp816 *c = r->x->cpu;
    if ((((uint32_t)c->k << 16) | c->pc) != pc24) { snprintf(g_last_err, sizeof g_last_err, "compiled member at %06x with PB:PC %02x:%04x", pc24, c->k, c->pc); r->failed = 1; }
    ih_step_begin(r->h);
    return;
  }
  r->steps++;
  g_stats.compiled_steps++;
  if (!ih_step_end(r->h)) r->failed = 1;
  if (r->x->merged) ih_mark_partial(r->h);   /* inside a block published merged: its clock is the block's, later */
  /* a guard: a run that does not stop fails loudly instead of growing the log (every step publishes at most a few dozen entries) */
  if (ih_nentries(r->h) > IH_ENTRY_CAP(r->nsteps)) { snprintf(g_last_err, sizeof g_last_err, "compiled run exceeded %u log entries", IH_ENTRY_CAP(r->nsteps)); r->failed = 1; }
  if (r->failed || r->steps >= r->limit) { r->x->stop = 1; r->x->limit = 0; }
}

int ih_compiled_drive(Ih *h, const CeModule *mod, unsigned nsteps, IhMix mix, CeStats *st) {
  CeCtx *x = calloc(1, sizeof *x);
  if (!ce_bind(x, mod, ih_sched(h), ih_member(h), ih_scpu(h))) { free(x); snprintf(g_last_err, sizeof g_last_err, "ce_bind failed"); return 0; }
  x->publish_blocks = mix.blocks;
  Run r = { h, x, 0, nsteps, nsteps, 0 };
  x->hook = hook; x->hook_ctx = &r;
  int ok = 1;
  unsigned rounds = 0;
  while (r.steps < nsteps && ok) {
    if (++rounds > 4 * nsteps + 16 || ih_nentries(h) > IH_ENTRY_CAP(nsteps)) { snprintf(g_last_err, sizeof g_last_err, "compiled drive made no progress"); ok = 0; break; }
    /* which tier makes the next step(s) */
    int compiled = 1; unsigned until = nsteps;
    if (mix.kind == IH_MIX_COMPILED_FIRST) { compiled = r.steps < mix.at; until = compiled ? mix.at : nsteps; }
    else if (mix.kind == IH_MIX_INTERP_FIRST) { compiled = r.steps >= mix.at; until = compiled ? nsteps : mix.at; }
    if (compiled && ce_can_enter(x)) {
      r.limit = until; x->stop = 0;
      const unsigned before = r.steps;
      const int code = ce_enter(x);
      g_stats.exits[code < CE_EXIT_COUNT ? code : 0]++;
      if (r.failed || code == CE_EXIT_FAIL) { ok = 0; break; }
      if (code == CE_EXIT_STEPS || r.steps >= until) continue;
      (void)before;
    } else if (compiled) {
      g_stats.no_entry++;
    }
    /* the interpreter's step (a hand-back, or the interpreted part of a mixed run) */
    if (r.steps >= nsteps) break;
    ok = ih_step(h);
    r.steps++;
    g_stats.interp_steps++;
  }
  ih_sync_log(h);   /* a merged block flushed at the last exit was published after the last step's end */
  g_stats.blocks += x->st.blocks; g_stats.block_members += x->st.block_members; g_stats.refused += x->st.refused; g_stats.demoted += x->st.demoted;
  if (st) *st = x->st;
  ce_unbind(x);
  free(x);
  return ok;
}

static int compiled_run(const IhTierBackend *self, const IhProgram *p, IhTrace *out) {
  (void)self;
  memset(out, 0, sizeof *out);
  Ih *h = ih_new(p->behavior, p->timing);
  if (!h) { snprintf(out->err, sizeof out->err, "cannot make the pair: %s", ih_new_error()); return 0; }
  ih_reset(h);
  ih_mem_background(h, p->bg_fill ? IH_BG_FILL : IH_BG_HASH, p->bg);
  ih_load(h, p->load_addr, p->code, p->ncode);
  ih_set_regs(h, &p->regs); ih_set_fast(h, p->fast);
  for (unsigned i = 0; i < p->nev; i++) {
    switch (p->ev[i].kind) {
    case IH_EVT_IRQ: ih_script_irq(h, p->ev[i].due, 1); break;
    case IH_EVT_NMI: ih_script_nmi(h, p->ev[i].due, 1); break;
    case IH_EVT_REFRESH: ih_script_halt(h, IH_HALT_REFRESH, p->ev[i].due, 0); break;
    case IH_EVT_HDMA: ih_script_halt(h, IH_HALT_HDMA_LINE, p->ev[i].due, 8); break;
    }
  }
  const uint32_t pc24 = ((uint32_t)p->regs.k << 16) | p->regs.pc;
  const CeModule *mod = ih_compiled_module(h, pc24, p->regs.e, p->regs.e || p->regs.mf, p->regs.e || p->regs.xf);
  if (!mod) { snprintf(out->err, sizeof out->err, "no module: %s", g_last_err); ih_free(h); return 0; }
  const int ok = ih_compiled_drive(h, mod, p->nsteps, g_mix, NULL);
  snprintf(out->err, sizeof out->err, "%s", ih_error(h));
  if (!ok && !out->err[0]) snprintf(out->err, sizeof out->err, "compiled: %s", g_last_err);   /* a refusal of the backend's own (bind, no progress) */
  out->nentry = ih_nentries(h); out->entry = malloc((out->nentry + 1) * sizeof *out->entry); memcpy(out->entry, ih_entries(h), out->nentry * sizeof *out->entry);
  out->nbus = ih_nbus(h); out->bus = malloc((out->nbus + 1) * sizeof *out->bus); memcpy(out->bus, ih_bus(h), out->nbus * sizeof *out->bus);
  out->npoint = ih_nsteps(h) + 1; out->point = malloc(out->npoint * sizeof *out->point);
  for (unsigned i = 0; i < out->npoint; i++) out->point[i] = *ih_point(h, i);
  ih_free(h);
  return 1;
}
static const IhTierBackend k_compiled = { "compiled (new emitter)", 0, compiled_run };
const IhTierBackend *ih_backend_compiled(void) { return &k_compiled; }
