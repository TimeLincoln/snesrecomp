/* The Super FX sync loop makes one compare per instruction (rule 6): PC hooks select a hooked step, a STOP that
 * raises a presentation replay pulls the loop's floor, and the 2,000,000 guard is a loop of its own for a credit
 * large enough to bind it. Every scenario here runs the same GSU program through the reference loop (the
 * per-instruction tests of old: guard counter, pc_hook_count test inside the step, pending tests after every
 * instruction) and through superfx_sync, and requires the same registers, caches, clocks, credit, RAM, hook calls
 * and the same clock at every replay completion. The trace ring is checked with the crash-log switch off and on.
 * No game ROM required. superfx.c is included whole to reach its static core. */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/superfx.c"

static int failures;
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); \
  fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); failures++; } } while (0)

enum { kRomSize = 65536, kRamSize = 65536 };

/* The loop as it was before this change. */
static void ref_loop(SuperFx *f) {
  unsigned guard = 0;
  const int64_t floor_ = f->fpga ? 6 : 1;   /* bsnes: the GSU runs while it is behind the S-CPU and stops at the step that reaches it */
  while (f->clock_credit >= floor_ && guard++ < 2000000) {
    if (f->fpga) run_one_fpga(f); else sfx_run_bsnes(f, true, false);
    if (f->presentation && f->presentation->pending)
      finish_presentation_replay(f);
    if (f->ws_replay_pending)
      finish_widescreen_replay(f);
    f->replay_due = 0; /* the old loop had no such flag: keep the reference's copy clear */
  }
}
static void ref_sync(SuperFx *f, uint64_t master) {
  if (master < f->master_clock) { f->master_clock = master; f->clock_credit = 0; return; }
  f->clock_credit += (int64_t)(master - f->master_clock);
  f->master_clock = master;
  ref_loop(f);
}

typedef struct Rig { SuperFx *f; uint8_t *rom, *ram; unsigned hook_calls; } Rig;

static Rig make(const uint8_t *program, size_t n, bool fpga) {
  Rig r;
  r.rom = calloc(kRomSize, 1);
  r.ram = calloc(kRamSize, 1);
  if (!r.rom || !r.ram) abort();
  memcpy(r.rom, program, n);
  r.f = superfx_create(r.rom, kRomSize, r.ram, kRamSize);
  if (!r.f) abort();
  r.f->fpga = fpga;
  r.hook_calls = 0;
  return r;
}
static void destroy(Rig *r) { superfx_destroy(r->f); free(r->rom); free(r->ram); }
static void start(Rig *r) {
  superfx_cpu_write_io(r->f, 0x303a, 0x18);   /* the GSU waits while SCMR does not grant it ROM and RAM */
  superfx_cpu_write_io(r->f, 0x301e, 0);
  superfx_cpu_write_io(r->f, 0x301f, 0);
}

static void same(const Rig *a, const Rig *b, const char *what) {
  const size_t len = offsetof(SuperFx, instruction_count) + sizeof(uint64_t) - offsetof(SuperFx, r);
  CHECK(memcmp((const uint8_t *)a->f + offsetof(SuperFx, r), (const uint8_t *)b->f + offsetof(SuperFx, r), len) == 0,
        "%s: GSU state differs (credit %lld/%lld clock %llu/%llu insns %llu/%llu)", what,
        (long long)a->f->clock_credit, (long long)b->f->clock_credit,
        (unsigned long long)a->f->master_clock, (unsigned long long)b->f->master_clock,
        (unsigned long long)a->f->instruction_count, (unsigned long long)b->f->instruction_count);
  CHECK(memcmp(a->ram, b->ram, kRamSize) == 0, "%s: RAM differs", what);
  CHECK(a->hook_calls == b->hook_calls, "%s: hook calls %u/%u", what, a->hook_calls, b->hook_calls);
  CHECK(a->f->pipeline_pc == b->f->pipeline_pc && a->f->replay_due == 0 && b->f->replay_due == 0,
        "%s: pipeline pc or replay flag differs", what);
}

/* A loop with a delay slot, a RAM store and a STOP reached after a bounded count is not expressible without a
 * counter register, so the finite program is: the pc_hook test's. */
static const uint8_t finite[] = {0xd1, 0x05, 0x02, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0x00, 0x01};
/* inc r1 ; inc r2 ; bra $00 ; nop (delay slot): never stops. */
static const uint8_t spin[] = {0xd1, 0xd2, 0x05, 0xfc, 0x01};

static const uint64_t kSteps[] = {1, 2, 5, 6, 7, 11, 29, 97, 1000, 20000};

static void run_steps(Rig *a, Rig *b, uint64_t step, uint64_t total, const char *what) {
  start(a); start(b);
  for (uint64_t t = step; t <= total || t == step; t += step) { /* at least one sync even when the step exceeds the total */
    ref_sync(a->f, a->f->master_clock + step);
    superfx_sync(b->f, b->f->master_clock + step);
  }
  same(a, b, what);
}

static void test_plain(void) {
  for (int fpga = 0; fpga < 2; fpga++)
    for (unsigned i = 0; i < sizeof(kSteps) / sizeof(kSteps[0]); i++) {
      Rig a = make(finite, sizeof finite, fpga), b = make(finite, sizeof finite, fpga);
      run_steps(&a, &b, kSteps[i], 3000, fpga ? "plain fpga" : "plain bsnes");
      /* a second job on the same cores */
      run_steps(&a, &b, kSteps[i], 3000, fpga ? "plain fpga second job" : "plain bsnes second job");
      destroy(&a); destroy(&b);
    }
}

static void count_hook(SuperFx *fx, uint32_t pc24, void *context) {
  (void)fx; (void)pc24;
  ++*(unsigned *)context;
}
static void redirect_hook(SuperFx *fx, uint32_t pc24, void *context) {
  (void)pc24;
  ++*(unsigned *)context;
  superfx_hook_redirect(fx, 0x0008);
}
/* A hook that removes every hook, so the loop continues with none. */
static void drop_hooks_hook(SuperFx *fx, uint32_t pc24, void *context) {
  (void)pc24;
  ++*(unsigned *)context;
  superfx_clear_pc_hooks(fx);
}

static void test_hooks(void) {
  for (int fpga = 0; fpga < 2; fpga++)
    for (unsigned i = 0; i < sizeof(kSteps) / sizeof(kSteps[0]); i++) {
      Rig a = make(finite, sizeof finite, fpga), b = make(finite, sizeof finite, fpga);
      CHECK(superfx_set_pc_hook(a.f, 5, count_hook, &a.hook_calls) && superfx_set_pc_hook(b.f, 5, count_hook, &b.hook_calls),
            "install count hook");
      CHECK(superfx_set_pc_hook(a.f, 6, redirect_hook, &a.hook_calls) && superfx_set_pc_hook(b.f, 6, redirect_hook, &b.hook_calls),
            "install redirect hook");
      run_steps(&a, &b, kSteps[i], 3000, "hooked");
      CHECK(a.hook_calls == 2, "hooked: expected 2 hook calls, got %u", a.hook_calls);
      destroy(&a); destroy(&b);

      /* hooks removed by a hook while the loop runs, and installed between syncs */
      Rig c = make(finite, sizeof finite, fpga), d = make(finite, sizeof finite, fpga);
      CHECK(superfx_set_pc_hook(c.f, 5, drop_hooks_hook, &c.hook_calls) && superfx_set_pc_hook(d.f, 5, drop_hooks_hook, &d.hook_calls),
            "install dropping hook");
      CHECK(superfx_set_pc_hook(c.f, 8, count_hook, &c.hook_calls) && superfx_set_pc_hook(d.f, 8, count_hook, &d.hook_calls),
            "install second hook");
      run_steps(&c, &d, kSteps[i], 3000, "hook removes the hooks");
      CHECK(c.hook_calls == 1, "dropping hook: expected 1 call (the later hook is gone), got %u", c.hook_calls);
      /* a hook added after the cores went idle takes effect on the next job */
      CHECK(superfx_set_pc_hook(c.f, 6, count_hook, &c.hook_calls) && superfx_set_pc_hook(d.f, 6, count_hook, &d.hook_calls),
            "install after idle");
      run_steps(&c, &d, kSteps[i], 3000, "hook added between jobs");
      destroy(&c); destroy(&d);
    }
}

/* Presentation replay: raised by STOP, run at the instruction edge of the STOP whatever credit is left. */
static Rig *g_cur;
static unsigned g_completions;
static int64_t g_credit_at[64];
static uint64_t g_master_at[64], g_insn_at[64];
static bool prepare_cb(void *context, const SuperFx *source, uint8_t *ram) {
  (void)context; (void)source; ram[0x100] = 1; return true;
}
static void complete_cb(void *context, const SuperFx *result) {
  (void)context; (void)result;
  if (g_completions < 64) {
    g_credit_at[g_completions] = g_cur->f->clock_credit;
    g_master_at[g_completions] = g_cur->f->master_clock;
    g_insn_at[g_completions] = g_cur->f->instruction_count;
  }
  g_completions++;
}

static void test_replay(void) {
  /* r3 = $100 holds the address LM-style loads use; the program plots and stops, as the opt-in test's does. */
  static const uint8_t replay_prog[] = {0x43, 0x4e, 0x4c, 0xe1, 0x3d, 0x4c, 0x00, 0x01, 0x01, 0x01};
  for (int fpga = 0; fpga < 2; fpga++)
    for (uint64_t step = 1; step <= 41; step += (step < 8 ? 1 : 11)) {
      Rig r[2];
      unsigned completions[2];
      int64_t credit[2][64];
      uint64_t master[2][64], insn[2][64];
      for (int which = 0; which < 2; which++) {
        r[which] = make(replay_prog, sizeof replay_prog, fpga);
        superfx_set_enhancement_mode(r[which].f, kSuperFxEnhancement_PresentationReplay);
        CHECK(superfx_set_presentation_replay(r[which].f, 0, 0, prepare_cb, complete_cb, NULL), "configure replay");
        r[which].f->r[3].data = 0x100; r[which].f->colr = 3; r[which].f->r[1].data = 4; r[which].f->r[2].data = 3;
        r[which].ram[0x100] = 3;
        g_cur = &r[which]; g_completions = 0;
        start(&r[which]);
        for (uint64_t t = 0; t < 600; t += step) {
          if (which == 0) ref_sync(r[which].f, r[which].f->master_clock + step);
          else superfx_sync(r[which].f, r[which].f->master_clock + step);
        }
        completions[which] = g_completions;
        memcpy(credit[which], g_credit_at, sizeof g_credit_at);
        memcpy(master[which], g_master_at, sizeof g_master_at);
        memcpy(insn[which], g_insn_at, sizeof g_insn_at);
      }
      CHECK(completions[0] == 1 && completions[1] == 1, "replay completions %u/%u (step %llu)", completions[0],
            completions[1], (unsigned long long)step);
      CHECK(credit[0][0] == credit[1][0] && master[0][0] == master[1][0] && insn[0][0] == insn[1][0],
            "replay completes at a different clock: credit %lld/%lld master %llu/%llu insns %llu/%llu (step %llu)",
            (long long)credit[0][0], (long long)credit[1][0], (unsigned long long)master[0][0],
            (unsigned long long)master[1][0], (unsigned long long)insn[0][0], (unsigned long long)insn[1][0],
            (unsigned long long)step);
      same(&r[0], &r[1], "replay");
      destroy(&r[0]); destroy(&r[1]);
    }
}

/* The widescreen replay is raised by the same instruction, through the same flag. */
static void test_widescreen_flag(void) {
  static const uint8_t stop[] = {0x00, 0x01};
  Rig r = make(stop, sizeof stop, false);
  r.f->enhancement_mode = kSuperFxEnhancement_WidescreenLinearProjection;
  start(&r);                       /* GO: the program is just STOP */
  r.f->ws_render_active = true;
  for (int i = 0; i < 4 && (r.f->sfr & SFR_G); i++) run_one_plain_bsnes(r.f);
  CHECK(r.f->ws_replay_pending && r.f->replay_due == 1, "STOP with a widescreen task must raise the replay and the due flag");
  CHECK(!(r.f->sfr & SFR_G) && !r.f->ws_render_active, "STOP ends the task");
  destroy(&r);
}

/* Credit past the guard: both loops stop after exactly 2,000,000 instructions and leave the rest of the credit. */
static void test_guard(void) {
  for (int fpga = 0; fpga < 2; fpga++) {
    Rig a = make(spin, sizeof spin, fpga), b = make(spin, sizeof spin, fpga);
    start(&a); start(&b);
    const uint64_t big = 40u * 1000u * 1000u;
    ref_sync(a.f, a.f->master_clock + big);
    superfx_sync(b.f, b.f->master_clock + big);
    CHECK(a.f->instruction_count == 2000000, "reference guard ran %llu",
          (unsigned long long)a.f->instruction_count);
    same(&a, &b, "guard");
    /* just below the point where the guard could bind: the fast loop alone runs it, to the credit's end */
    Rig c = make(spin, sizeof spin, fpga), d = make(spin, sizeof spin, fpga);
    start(&c); start(&d);
    ref_sync(c.f, c.f->master_clock + 2000005u);
    superfx_sync(d.f, d.f->master_clock + 2000005u);
    same(&c, &d, "credit at the guard threshold");
    destroy(&a); destroy(&b); destroy(&c); destroy(&d);
  }
}

/* The crash-log switch selects the traced loop: the trace ring is written only then, and registers, caches, clocks, credit,
 * RAM and the instruction counter are identical to the untraced loop over the same sync pattern. */
static void test_trace(void) {
  for (int fpga = 0; fpga < 2; fpga++)
    for (unsigned i = 0; i < sizeof(kSteps) / sizeof(kSteps[0]); i++) {
      Rig a = make(finite, sizeof finite, fpga), b = make(finite, sizeof finite, fpga);
      start(&a); start(&b);
      for (uint64_t t = kSteps[i]; t <= 3000; t += kSteps[i]) {
        superfx_set_trace(0); superfx_sync(a.f, a.f->master_clock + kSteps[i]);
        superfx_set_trace(1); superfx_sync(b.f, b.f->master_clock + kSteps[i]);
      }
      same(&a, &b, "trace off vs on");
      destroy(&a); destroy(&b);
    }
  superfx_set_trace(0);
  Rig r = make(finite, sizeof finite, false);
  start(&r);
  superfx_sync(r.f, 3000);
  CHECK(r.f->instruction_count > 5, "instruction counter advances (%llu)", (unsigned long long)r.f->instruction_count);
  int any = 0;
  for (unsigned i = 0; i < 256; i++) any |= r.f->trace[i].sequence != 0;
  CHECK(!any && !superfx_trace_enabled(), "trace ring is untouched with the crash log off");
  superfx_set_trace(1);
  Rig q = make(finite, sizeof finite, false);
  start(&q);
  superfx_sync(q.f, 3000);
  const SuperFxTraceEntry *last = &q.f->trace[q.f->instruction_count & 255];
  CHECK(superfx_trace_enabled() && last->sequence == q.f->instruction_count && last->opcode == 0x00,
        "trace ring holds the last instruction (STOP) with the crash log on");
  superfx_set_trace(0);
  destroy(&r); destroy(&q);
}

int main(void) {
  test_plain();
  test_hooks();
  test_replay();
  test_widescreen_flag();
  test_guard();
  test_trace();
  if (failures) { fprintf(stderr, "superfx loop variants: %d failure(s)\n", failures); return 1; }
  printf("superfx loop variants: all scenarios identical to the per-instruction loop\n");
  return 0;
}
