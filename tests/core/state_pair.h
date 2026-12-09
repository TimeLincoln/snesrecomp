/* state_pair.h: the pair switch on a state load (core_run.h core_run_save_state / core_run_load_state; spec I10, 6.14; DECIDED (user, 2026-12-09)
 * §13 Q2), shared by model_pair_test.c (the plain board, with a compiled module) and sa1_test.c (the SA-1 board). Included after the test's CHECK.
 *
 * Run A runs `a_fields` fields under pair A and saves. Run B runs `b_fields` fields under pair B (B != A), loads A's state and runs `after` fields:
 * the load switches B to A's pair (one log line naming both). Run C runs `a_fields + after` fields under A throughout. B's end must equal C's: the
 * clock, PB:PC, WRAM, PPU memory, the steps run after the load, the compiled steps after the load (the module bound again under A, or refused under
 * A as C refuses it), cuts by the session the load rebuilt (sp_merged: the S-CPU's current-block record, spec 6.15), and the pair B reports. A pair is a model name (both axes) or NULL with the axis switches already set by the caller (mixed). */
#ifndef STATE_PAIR_H
#define STATE_PAIR_H
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "saveload.h"

typedef struct SpBuf { SaveLoadInfo sli; uint8_t *p; size_t n, cap, pos; int bad; } SpBuf;
static void sp_func(SaveLoadInfo *s, void *d, size_t n) {
  SpBuf *b = (SpBuf *)s;
  if (s->loading) { if (b->pos + n <= b->n) memcpy(d, b->p + b->pos, n); else b->bad = 1; b->pos += n; return; }
  if (b->n + n > b->cap) { b->cap = (b->n + n) * 2; b->p = realloc(b->p, b->cap); }
  memcpy(b->p + b->n, d, n); b->n += n;
}
static char sp_info[1024]; static unsigned sp_ninfo;
static void sp_on_info(const char *m) { if (strstr(m, "save state:")) { sp_ninfo++; snprintf(sp_info, sizeof sp_info, "%s", m); } }

typedef struct SpRun { CoreRunResult *r; uint64_t steps_at, compiled_at; } SpRun;
static int sp_merged;   /* sessions run with merged blocks allowed (an SA-1 board: the S-CPU's current-block record cuts and resumes them) */
/* one session: `before` fields, then a save into `save` or a load from `load` (either may be NULL), then `after` fields */
static int sp_session(const char *model, const CeModule *mod, const uint8_t *rom, size_t len, unsigned before, SpBuf *save, SpBuf *load, unsigned after, SpRun *out) {
  CoreRunOpts o = { .frames = before + after, .model = model, .module = mod, .merged = sp_merged };
  out->r = calloc(1, sizeof *out->r);
  CoreRunSession *s = core_run_open(rom, len, &o, NULL, out->r);
  if (!s) return 0;
  int ok = 1;
  for (unsigned i = 0; i < before && ok; i++) ok = core_run_field(s);
  out->steps_at = out->r->compiled_steps + out->r->interp_steps; out->compiled_at = out->r->compiled_steps;
  if (ok && save) { memset(save, 0, sizeof *save); save->sli.func = sp_func; save->sli.loading = false; ok = core_run_save_state(s, &save->sli); }
  if (ok && load) { load->sli.func = sp_func; load->sli.loading = true; load->pos = 0; load->bad = 0; ok = core_run_load_state(s, &load->sli) && !load->bad && load->pos == load->n; }
  for (unsigned i = 0; i < after && ok; i++) ok = core_run_field(s);
  core_run_close(s);
  return ok && out->r->ok;
}
/* a_model / b_model: model names (NULL: the switches; set them before, `a_env` names the pair for the messages) */
static void state_pair_switch(const char *what, const char *a_model, const char *a_beh, const char *a_tim, const char *b_model, const CeModule *mod,
                              const uint8_t *rom, size_t len, unsigned a_fields, unsigned b_fields, unsigned after) {
  SpBuf st; SpRun A, B, C;
  memset(&st, 0, sizeof st);
  CHECK(sp_session(a_model, mod, rom, len, a_fields, &st, NULL, 0, &A));
  CHECK(sp_session(a_model, mod, rom, len, a_fields + after, NULL, NULL, 0, &C));
  sp_ninfo = 0; sp_info[0] = 0;
  core_set_info_handler(sp_on_info);
  const int bok = sp_session(b_model, mod, rom, len, b_fields, NULL, &st, after, &B);
  core_set_info_handler(NULL);
  if (!bok) fprintf(stderr, "  [%s] the run that loads failed: %s\n", what, B.r->fail);
  CHECK(bok);
  char want[96]; snprintf(want, sizeof want, "saved under (%s, %s)", a_beh, a_tim);
  if (sp_ninfo != 1 || !strstr(sp_info, want)) fprintf(stderr, "  [%s] log lines %u, last \"%s\" (want \"%s\")\n", what, sp_ninfo, sp_info, want);
  CHECK(sp_ninfo == 1 && strstr(sp_info, want));
  const CoreRunResult *b = B.r, *c = C.r;
  const uint64_t b_steps = b->steps - B.steps_at, c_steps = c->steps - A.steps_at, b_comp = b->compiled_steps - B.compiled_at, c_comp = c->compiled_steps - A.compiled_at;
  const int same = b->clock == c->clock && b->pc == c->pc && b->wram_hash == c->wram_hash && b->ppu_hash == c->ppu_hash && b->frame_hash == c->frame_hash
                   && b_steps == c_steps && b_comp == c_comp && !strcmp(b->behavior, c->behavior) && !strcmp(b->timing, c->timing)
                   && b->sa1_clock == c->sa1_clock;
  /* merged on an SA-1 board: the record and CoreScpu.cycles_read are there again after the switch. A session's counts are added when it closes, so
   * the cuts after the load are B's total less a run of B's fields alone (D), and must equal C's total less A's (the run that stayed) */
  uint64_t cuts_after = 0;
  if (sp_merged) {
    SpRun D;
    CHECK(sp_session(b_model, mod, rom, len, b_fields, NULL, NULL, 0, &D));
    cuts_after = b->block_cuts - D.r->block_cuts;
    if (cuts_after != c->block_cuts - A.r->block_cuts) fprintf(stderr, "  [%s] cuts after the load %llu, the run that stayed %llu\n", what,
                                                              (unsigned long long)cuts_after, (unsigned long long)(c->block_cuts - A.r->block_cuts));
    CHECK(cuts_after > 0 && cuts_after == c->block_cuts - A.r->block_cuts);
    free(D.r);
  }
  if (!same)
    fprintf(stderr, "  [%s] after the load: clock %llu pc %06x frame %016llx steps %llu compiled %llu pair (%s, %s); stayed: clock %llu pc %06x frame %016llx steps %llu compiled %llu pair (%s, %s)\n",
            what, (unsigned long long)b->clock, (unsigned)b->pc, (unsigned long long)b->frame_hash, (unsigned long long)b_steps, (unsigned long long)b_comp, b->behavior, b->timing,
            (unsigned long long)c->clock, (unsigned)c->pc, (unsigned long long)c->frame_hash, (unsigned long long)c_steps, (unsigned long long)c_comp, c->behavior, c->timing);
  CHECK(same && !strcmp(b->behavior, a_beh) && !strcmp(b->timing, a_tim));
  printf("  [%s] loaded into a %s run: continues under (%s, %s), %llu steps (%llu compiled, %llu block cuts) after the load, clock %llu frame %016llx = the run that stayed; log: %s\n",
         what, b_model ? b_model : "switch-selected", b->behavior, b->timing, (unsigned long long)b_steps, (unsigned long long)b_comp,
         (unsigned long long)cuts_after, (unsigned long long)b->clock,
         (unsigned long long)b->frame_hash, sp_info);
  free(A.r); free(B.r); free(C.r); free(st.p);
}
#endif
