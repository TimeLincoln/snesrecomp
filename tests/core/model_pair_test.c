#define _POSIX_C_SOURCE 200809L
/* A model is a (behavior, timing) pair (spec 6.2a, 6.2b, 6.2f): a model named to the core (core_scpu_init's model, CoreRunOpts.model, --model) sets both
 * axes, so the interpreter runs that model's behavior variant, the compiled module binds that variant, and the S-CPU table is
 * shape65_for_pair(behavior, timing). The program is an emulation-mode read-modify-write (INC dp, INC abs): bsnes runs an internal cycle before the
 * write, MesenCE a dummy write of the old value (insn_rules.h rmw_e_internal), so the cycle types tell the two behaviors apart.
 * Per model (bsnes, fpga, mesence):
 *   - core_scpu_init with the model: the interpreter's variant is the one the table's behavior model runs (bsnes for bsnes and fpga, mesence for mesence);
 *   - each step of the program: the recorded cycle types equal the table entry's, cycle by cycle;
 *   - core_run_rom (CoreRunOpts.model) interpreted and with a compiled module (per instruction and merged): the frame checksum, the log hash, the clock
 *     and the steps are equal, and most steps ran compiled;
 *   - the result and the CLI's "core run:" line name the pair that ran (behavior, timing, interpreter variant);
 *   - a named model is both axes whatever the axis switches say; without one the switches select the pair, mixed pairs included;
 *   - the process's behavior switch is the same after the runs.
 * IH_ROOT (the tree) and RC_WORK (a work directory) come from the build, as for run_compiled_test.c (its module build is reused). */
#define RUN_COMPILED_TEST_PARTS_ONLY
#include "run_compiled_test.c"
#include "core_scpu.h"
#include "snes/em_frame.h"
#include "state_pair.h"

static const uint8_t k_rig[] = { 0xe6, 0x10, 0xee, 0x00, 0x03, 0x4c, 0x00, 0x80 };   /* 8000: INC $10  INC $0300  JMP $8000 (emulation mode: reset leaves E=1) */

static const char *variant_of(ShapeRef r) { return r == SHAPE_REF_MESENCE ? "mesence" : r == SHAPE_REF_FPGA ? "fpga" : "bsnes"; }   /* behavior_variant.h bv_interp_name */

static void test_rig(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  CHECK(m != NULL); if (!m) return;
  CorePlainBus pb; CoreBus bus; CoreScpu c; CoreSched s;
  CHECK(core_plain_bus_init(&pb, &bus));
  memcpy(pb.mem + 0x8000, k_rig, sizeof k_rig); pb.mem[0xfffc] = 0x00; pb.mem[0xfffd] = 0x80;
  if (!core_scpu_init(&c, &bus, m)) { CHECK(0); core_plain_bus_free(&pb); return; }
  core_sched_init(&s); core_sched_add(&s, &c.part, &c.log);
  core_scpu_set_pc(&c, 0x008000); c.cpu->sp = 0x1ff;
  /* the pair: the table's behavior model is the named one, and the interpreter runs its variant */
  const ShapeSource src = shape65_entry_source(c.table, S65_KEY(0xe6, 0, S65_CLS_INSN, 0), 0);
  CHECK(src.behavior == shape_model_ref(m) && src.timing == shape_model_ref(m));
  const char *ops = c.cpu->ops ? c.cpu->ops->name : "(none)";
  if (strcmp(ops, variant_of(src.behavior))) fprintf(stderr, "  [%s] the interpreter runs the %s variant, the table's behavior is %s\n", model, ops, variant_of(src.behavior));
  CHECK(!strcmp(ops, variant_of(shape_model_ref(m))));
  /* every step: the recorded cycle types are the table entry's */
  unsigned bad = 0, writes = 0;
  for (unsigned i = 0; i < 12; i++) {
    const uint8_t op = pb.mem[((uint32_t)c.cpu->k << 16) | c.cpu->pc];
    const unsigned mode = aot_shape_mode(c.cpu->e, c.cpu->mf, c.cpu->xf);
    uint32_t extras = 0;
    if (op == 0xe6 && c.cpu->dp & 0xff) extras |= S65_X_DL;
    core_scpu_step(&s, &s.member[0], &c);
    const S65Shape *sh = shape65_lookup(c.table, S65_KEY(op, mode, S65_CLS_INSN, 0), extras);
    CHECK(sh != NULL); if (!sh) break;
    int same = sh->sh.n == c.rec.n;
    for (unsigned k = 0; same && k < c.rec.n; k++) same = c.rec.cyc[k].type == core_scpu_kind_type(sh->sh.c[k].kind);
    for (unsigned k = 0; k < c.rec.n; k++) writes += c.rec.cyc[k].type == CORE_ACC_WRITE;
    if (!same && bad++ < 2) {
      fprintf(stderr, "  [%s] opcode %02x mode %u: recorded", model, op, mode);
      for (unsigned k = 0; k < c.rec.n; k++) fprintf(stderr, " %u", c.rec.cyc[k].type);
      fprintf(stderr, "; table");
      for (unsigned k = 0; k < sh->sh.n; k++) fprintf(stderr, " %u", core_scpu_kind_type(sh->sh.c[k].kind));
      fprintf(stderr, "\n");
    }
  }
  CHECK(bad == 0);
  CHECK(c.cpu->e && pb.mem[0x10] == 4 && pb.mem[0x300] == 4);   /* four laps, still in emulation mode */
  CHECK(writes == (!strcmp(model, "mesence") ? 16u : 8u));          /* a dummy write before each of the eight writes under mesence only */
  printf("  [%s] rig: interpreter %s, table behavior %s, %u writes in 12 steps, types %s\n", model, ops, variant_of(src.behavior), writes, bad ? "DIFFER" : "equal");
  core_scpu_free(&c); core_plain_bus_free(&pb);
}

enum { PNMI = 0x9000 };
static uint8_t *make_pair_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); sta(&a, 0x80, 0x4200);                                 /* SEI, NMI on; emulation mode throughout */
  const uint16_t loop = here(&a);
  e2(&a, 0xe6, 0x10); e3(&a, 0xee, 0x0300);                           /* INC $10 INC $0300 */
  e3(&a, 0x4c, loop);
  a.n = PNMI - 0x8000;
  e2(&a, 0xe6, 0x11); e3(&a, 0xad, 0x4210); e1(&a, 0x40);              /* NMI: INC $11 LDA $4210 RTI */
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE MODEL PAIR      ", 21);
  h[0x15] = 0x20; h[0x16] = 0x00; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset $8000 */
  rom[0x7ffa] = (uint8_t)PNMI; rom[0x7ffb] = (uint8_t)(PNMI >> 8);     /* emulation NMI */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

/* model NULL: the pair the switches select (behavior, timing: set here and restored by the caller) */
static void test_run(const char *model, const char *behavior, const char *timing, const uint8_t *rom, const CeModule *mod, const char *rom_path) {
  enum { N = 4 };
  const char *name = model ? model : behavior;
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  CoreRunOpts oi = { .frames = N, .model = model }, oc = oi, om = oi;
  oc.module = mod; oc.merged = 0; om.module = mod; om.merged = 1;
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, ri) == 1 && ri->ok && ri->frames == N && ri->wram[0x11] >= N - 2);
  if (!ri->ok) fprintf(stderr, "  [%s] interpreted run failed: %s\n", model, ri->fail);
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1 && rc->ok);
  if (!rc->ok) fprintf(stderr, "  [%s] compiled run failed: %s\n", model, rc->fail);
  CHECK(core_run_rom(rom, ROM_SIZE, &om, rm) == 1 && rm->ok);
  if (!rm->ok) fprintf(stderr, "  [%s] merged run failed: %s\n", model, rm->fail);
  CHECK(rc->frame_hash == ri->frame_hash && rc->wram_hash == ri->wram_hash && rc->log_hash == ri->log_hash && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->clock == ri->clock && rm->steps == ri->steps);
  CHECK(rc->compiled_steps * 10 > rc->steps * 9 && rc->exits[CE_EXIT_FAIL] == 0);
  /* the pair that ran, as the result and the CLI say it */
  const char *variant = !strcmp(behavior, "mesence") ? "mesence" : !strcmp(behavior, "fpga") ? "fpga" : "bsnes";
  const CoreRunResult *const rs[3] = { ri, rc, rm };
  for (unsigned k = 0; k < 3; k++) CHECK(!strcmp(rs[k]->behavior, behavior) && !strcmp(rs[k]->timing, timing) && !strcmp(rs[k]->interp, variant));
  char want[240]; snprintf(want, sizeof want, "execution model %s, cost model %s, interpreter %s, S-CPU unit %016llx, S-CPU cost table %016llx\n", behavior, timing, variant,
           (unsigned long long)em_unit_hash(em_exec_unit(EM_DEV_SCPU, shape_model_find(behavior))), (unsigned long long)em_cost_hash(em_cost_table(EM_DEV_SCPU, shape_model_find(timing))));
  char so[700]; snprintf(so, sizeof so, "%s/pair/ce_module.so", RC_WORK);
  char *argm[] = { "core_run", "--frames", "2", "--model", (char *)model, "--module", so, (char *)rom_path, NULL };
  char *arge[] = { "core_run", "--frames", "2", "--module", so, (char *)rom_path, NULL };
  FILE *out = tmpfile();
  CHECK(out && core_run_main(model ? 8 : 6, model ? argm : arge, out) == 0);
  char *o = out ? slurp(out) : NULL;
  if (!o || !strstr(o, want)) fprintf(stderr, "  [%s] the CLI line does not say \"%s\": %s", name, want, o ? o : "(none)\n");
  CHECK(o && strstr(o, want));
  /* the options --exec-model / --cost-model name the two halves (spec 6.10): the same run as the model (both halves) or the switches (the pair), line for line */
  char *argx[] = { "core_run", "--frames", "2", "--exec-model", (char *)behavior, "--cost-model", (char *)timing, "--module", so, (char *)rom_path, NULL };
  FILE *outx = tmpfile();
  CHECK(outx && core_run_main(10, argx, outx) == 0);
  char *ox = outx ? slurp(outx) : NULL;
  if (!ox || !o || strcmp(ox, o)) fprintf(stderr, "  [%s] --exec-model %s --cost-model %s gives another run than %s:\n%s", name, behavior, timing, model ? "--model" : "the switches", ox ? ox : "(none)\n");
  CHECK(ox && o && !strcmp(ox, o));
  free(ox); if (outx) fclose(outx);
  free(o); if (out) fclose(out);
  printf("  [%s] execution model %s, cost model %s, interpreter %s; run: %llu steps (%llu compiled), frame %016llx log %016llx clock %llu, interpreted = compiled = merged\n", name, ri->behavior, ri->timing, ri->interp,
         (unsigned long long)ri->steps, (unsigned long long)rc->compiled_steps, (unsigned long long)ri->frame_hash, (unsigned long long)ri->log_hash,
         (unsigned long long)ri->clock);
  free(ri); free(rc); free(rm);
}

/* Binding by pair and table hash (spec 6.9, 6.14; fix/module-pair-bind): the runner binds a module only under a (behavior, timing) pair the module lists, with
 * the hash its table has in this build. A module without the run's pair (a module of the bsnes behavior run under fpga: the same interpreter variant, another
 * execution model), or with a stale table hash, is refused: one log line naming both pairs, and the run is interpreted (equal to the interpreted run, no
 * compiled step). A matching module binds (no refusal line). */
static char g_info[1024]; static unsigned g_ninfo;
static void on_info(const char *m) { if (strstr(m, "compiled:")) { g_ninfo++; snprintf(g_info, sizeof g_info, "%s", m); } }
static void refused_run(const char *what, const char *model, const CeModule *mod, const uint8_t *rom, const char *want1, const char *want2) {
  enum { N = 3 };
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc);
  CoreRunOpts oi = { .frames = N, .model = model }, oc = oi;
  oc.module = mod;
  g_ninfo = 0; g_info[0] = 0;
  core_set_info_handler(on_info);
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, ri) == 1 && ri->ok);
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1 && rc->ok);
  core_set_info_handler(NULL);
  const int fell_back = rc->compiled_steps == 0 && rc->interp_steps == rc->steps;
  const int equal = rc->frame_hash == ri->frame_hash && rc->log_hash == ri->log_hash && rc->clock == ri->clock && rc->steps == ri->steps;
  if (!fell_back) fprintf(stderr, "  [%s under %s] the module was bound: %llu compiled steps\n", what, model, (unsigned long long)rc->compiled_steps);
  CHECK(fell_back && equal);
  if (g_ninfo != 1 || !strstr(g_info, want1) || !strstr(g_info, want2)) fprintf(stderr, "  [%s under %s] log lines %u, last \"%s\" (want \"%s\" and \"%s\")\n", what, model, g_ninfo, g_info, want1, want2);
  CHECK(g_ninfo == 1 && strstr(g_info, want1) && strstr(g_info, want2));
  printf("  [%s under %s] refused, interpreted: %llu steps, frame %016llx = interpreted; log: %s\n", what, model, (unsigned long long)rc->steps, (unsigned long long)rc->frame_hash, g_info);
  free(ri); free(rc);
}
static void test_binding(const CeModule *mod, const uint8_t *rom) {
  CHECK(mod->npair == 9 && mod->pair != NULL);
  if (mod->npair != 9 || !mod->pair) return;
  /* a matching module binds: no refusal line, the run mostly compiled */
  {
    CoreRunResult *rc = calloc(1, sizeof *rc); CoreRunOpts oc = { .frames = 2, .model = "fpga", .module = mod };
    g_ninfo = 0; core_set_info_handler(on_info);
    CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1 && rc->ok && rc->compiled_steps * 10 > rc->steps * 9);
    core_set_info_handler(NULL);
    CHECK(g_ninfo == 0);
    free(rc);
  }
  /* the module of the bsnes behavior only (its pairs (bsnes, *)) under fpga: same interpreter variant, another execution model */
  CePair only[9]; unsigned n = 0;
  for (unsigned i = 0; i < mod->npair; i++) if (!strcmp(mod->pair[i].behavior, "bsnes")) only[n++] = mod->pair[i];
  CeModule bs = *mod; bs.pair = only; bs.npair = n;
  refused_run("bsnes module", "fpga", &bs, rom, "(fpga, fpga)", "(bsnes, bsnes)");
  /* a stale table hash: the module's (bsnes, bsnes) row names a table this build does not have */
  CePair stale[9]; memcpy(stale, mod->pair, sizeof stale);
  for (unsigned i = 0; i < 9; i++) if (!strcmp(stale[i].behavior, "bsnes") && !strcmp(stale[i].timing, "bsnes")) stale[i].hash ^= 1;
  CeModule st = *mod; st.pair = stale;
  refused_run("stale hash", "bsnes", &st, rom, "(bsnes, bsnes)", "hash");
}

/* A module records the hash of the instruction-behavior rows it was built under (per model); it binds only under the same rows (insn-behavior.md section 3). Unchanged rows bind; a
 * changed row (a copy of the module's record with one bit flipped: as if the unit's row had changed since the build) is refused with the reason. */
static void test_bind_rows(const CeModule *mod) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) {
    const ShapeModel *m = shape_model_find(models[i]);
    CorePlainBus pb; CoreBus bus; CoreScpu c;
    CHECK(core_plain_bus_init(&pb, &bus));
    if (!core_scpu_init(&c, &bus, m)) { CHECK(0); core_plain_bus_free(&pb); continue; }
    char why[400] = "";
    const int bm = ce_module_match(mod, &c, why, sizeof why);
    CHECK(bm >= 0);
    CHECK(mod->rules && mod->rules[bm >= 0 ? bm : 0] == ir_hash(interp816_rules(c.cpu)));
    uint64_t mut[8]; CHECK(mod->nmodel <= 8);
    memcpy(mut, mod->rules, mod->nmodel * sizeof mut[0]);
    if (bm >= 0) mut[bm] ^= 1;
    CeModule m2 = *mod; m2.rules = mut;
    CHECK(bm >= 0 && ce_module_match(&m2, &c, why, sizeof why) == -1 && strstr(why, "instruction-behavior rows"));
    m2.rules = NULL;
    CHECK(ce_module_match(&m2, &c, why, sizeof why) == -1);
    core_plain_bus_free(&pb);
  }
}

int main(void) {
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  const char *before = getenv("SNESRECOMP_EXEC_MODEL");
  char *keep = before ? strdup(before) : NULL;
  for (unsigned i = 0; i < 3; i++) test_rig(models[i]);
  uint8_t *rom = make_pair_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "pair", NULL);
  CHECK(mod != NULL);
  if (mod) {
    test_binding(mod, rom);
    test_bind_rows(mod);
    /* a state loaded under another pair: the run switches to the state's pair (its tables, interpreter variant, the module bound again) and equals
     * the run that stayed under it (spec I10, 6.14, §13 Q2) */
    state_pair_switch("(fpga, fpga) state", "fpga", "fpga", "fpga", "bsnes", mod, rom, ROM_SIZE, 3, 2, 3);
    state_pair_switch("(mesence, mesence) state", "mesence", "mesence", "mesence", "fpga", mod, rom, ROM_SIZE, 2, 3, 2);
    setenv("SNESRECOMP_EXEC_MODEL", "bsnes", 1); setenv("SNESRECOMP_COST_MODEL", "mesence", 1);   /* a mixed pair, by the switches */
    state_pair_switch("(bsnes, mesence) state", NULL, "bsnes", "mesence", "fpga", mod, rom, ROM_SIZE, 2, 2, 3);
    if (keep) setenv("SNESRECOMP_EXEC_MODEL", keep, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
    unsetenv("SNESRECOMP_COST_MODEL");
    for (unsigned i = 0; i < 3; i++) test_run(models[i], models[i], models[i], rom, mod, rom_path);
    const char *after = getenv("SNESRECOMP_EXEC_MODEL");
    CHECK((!keep && !after) || (keep && after && !strcmp(keep, after)));   /* the named models left the process's switch as it was */
    /* a named model is both axes, whatever the axis switches say */
    setenv("SNESRECOMP_EXEC_MODEL", "bsnes", 1); setenv("SNESRECOMP_COST_MODEL", "fpga", 1);
    test_run("mesence", "mesence", "mesence", rom, mod, rom_path);
    /* no model: the pair the switches select, mixed pairs included */
    setenv("SNESRECOMP_EXEC_MODEL", "mesence", 1); setenv("SNESRECOMP_COST_MODEL", "bsnes", 1);
    test_run(NULL, "mesence", "bsnes", rom, mod, rom_path);
    setenv("SNESRECOMP_EXEC_MODEL", "bsnes", 1); setenv("SNESRECOMP_COST_MODEL", "mesence", 1);
    test_run(NULL, "bsnes", "mesence", rom, mod, rom_path);
    if (keep) setenv("SNESRECOMP_EXEC_MODEL", keep, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
    unsetenv("SNESRECOMP_COST_MODEL");
  }
  free(keep); free(rom);
  if (g_fail) { fprintf(stderr, "core model pair: %d failures\n", g_fail); return 1; }
  printf("core model pair: ok\n");
  return 0;
}
