/* The neutral execution-model header (runner/src/snes/em_model.h) and the engines' units against it (refactor/em-neutral).
 *  - completeness: each engine's S-CPU unit gives every header row exactly once, has no base, no rule outside the header, a citation per rule; a unit that lacks a row, gives one
 *    twice, adds one the header does not have, or has a base FAILS (the check is run on such units here);
 *  - resolved identity: the resolved view of each engine's unit (count of visible rules and em_unit_hash, which covers every id, kind, value and record byte of that view) equals
 *    the view the units had before the refactor, when fpga and mesence inherited the bsnes base (the pins are the values of that tree, 8f9bf3d5);
 *  - neutral: no header text names an engine or a reference;
 *  - case field: each header row names its targeted case (probe ROM id + golden trace path). The rows that existed when the field was introduced are the FROZEN BACKLOG below (they
 *    may lack a case); any row not in it must have both; a backlog row that has a case must be removed from the backlog (the list only shrinks). */
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape_model.h"
#include "em_model.h"
#include "em_scpu.h"

static int fails;
#define expect(c, m) do { if (!(c)) { if (fails++ < 60) fprintf(stderr, "FAIL: %s (line %d)\n", m, __LINE__); } } while (0)

static void report(const char *what, uint32_t id, void *ctx) { fprintf(stderr, "  [%s] %s: row %#x\n", (const char *)ctx, what, id); }
static void quiet(const char *what, uint32_t id, void *ctx) { (void)what; (void)id; (void)ctx; }

/* ---- the frozen backlog: the S-CPU rows of the header as of its introduction (they have no case yet) ---- */
static const uint32_t k_backlog_scpu[] = {
  SCPU_R_SEQ_PROBE, SCPU_R_EXTRAS, SCPU_R_IDLE_IRQ_EXTRA, SCPU_R_DUMMY_WRITE_STARTS, SCPU_R_STOP_BLOCKED,
  SCPU_R_CUT + EM_SCPU_CUT_HDMA, SCPU_R_CUT + EM_SCPU_CUT_DMA, SCPU_R_CUT + EM_SCPU_CUT_REFRESH, SCPU_R_CUT + EM_SCPU_CUT_IRQ, SCPU_R_CUT + EM_SCPU_CUT_NMI, SCPU_R_CUT + EM_SCPU_CUT_NMI_ENABLE,
  SCPU_R_INSN_WAI_A, SCPU_R_INSN_WAI_B, SCPU_R_INSN_STP, SCPU_R_INSN_IDLE_IRQ_FIRST,
  SCPU_R_IR_IDLE_AFTER, SCPU_R_IR_IDLE_IRQ, SCPU_R_IR_IDLE_END, SCPU_R_IR_OP_MODE, SCPU_R_IR_OP_RMW, SCPU_R_IR_PROGS,
  SCPU_R_IR_DPX_E_PTR, SCPU_R_IR_RMW_E_INTERNAL, SCPU_R_IR_ENTRY_ENDS_WAIT, SCPU_R_IR_PLB_E_PULL,
  SCPU_R_IR_INT_P + 0, SCPU_R_IR_INT_P + 1, SCPU_R_IR_INT_P + 2, SCPU_R_IR_INT_P + 3,
};
static int in_backlog(EmDevice d, uint32_t id) {
  if (d != EM_DEV_SCPU) return 0;
  for (unsigned i = 0; i < sizeof k_backlog_scpu / sizeof k_backlog_scpu[0]; i++) if (k_backlog_scpu[i] == id) return 1;
  return 0;
}
/* The case check of one device's header rows: the number of rows that violate it (a row outside the backlog without a probe and a trace; a backlog row that has a case). */
static unsigned case_violations(const EmModelDev *md, unsigned *without_case, int verbose) {
  unsigned bad = 0, none = 0;
  for (unsigned i = 0; i < md->nrows; i++) {
    const EmRowDef *r = &md->rows[i];
    const int has = r->case_probe && *r->case_probe && r->case_trace && *r->case_trace;
    none += !has;
    if (!has && !in_backlog(md->dev, r->id)) { bad++; if (verbose) fprintf(stderr, "  row %#x (%s) is new and has no case\n", r->id, r->name); }
    if (has && in_backlog(md->dev, r->id)) { bad++; if (verbose) fprintf(stderr, "  row %#x (%s) has a case: remove it from the backlog\n", r->id, r->name); }
  }
  if (without_case) *without_case = none;
  return bad;
}

static int has_word(const char *s, const char *w) {
  const size_t n = strlen(w);
  for (; *s; s++) { size_t i = 0; while (i < n && s[i] && tolower((unsigned char)s[i]) == tolower((unsigned char)w[i])) i++; if (i == n) return 1; }
  return 0;
}

int main(void) {
  shape_models_register_builtins();
  static const char *const eng[3] = { "bsnes", "fpga", "mesence" };
  /* the resolved views before the refactor (tree 8f9bf3d5): visible rules and unit hash */
  static const struct { unsigned rules; uint64_t hash; } pre[3] = { { 22, 0x6c83894829cfdba3ull }, { 23, 0xaf3229c4436f731bull }, { 28, 0x483e9ce319093b48ull } };

  const EmModelDev *hd = em_model_device(EM_DEV_SCPU);
  expect(hd && hd->nrows == 29 && !em_model_device(EM_DEV_DMA), "the header has the S-CPU's 29 rows, no other device yet");
  for (unsigned i = 0; hd && i < hd->nrows; i++) {
    const EmRowDef *r = &hd->rows[i];
    expect(r->name && *r->name && r->desc && strlen(r->desc) > 20 && (r->kind == EM_RK_VALUE || r->kind == EM_RK_ROWS) && r->case_probe && r->case_trace, "a header row has an id, name, kind, description and case fields");
    for (unsigned j = 0; j < i; j++) expect(hd->rows[j].id != r->id && strcmp(hd->rows[j].name, r->name), "header ids and names are distinct");
    static const char *const banned[] = { "bsnes", "mesence", "mesen", "fpga", "mister", "v115", ".cpp", ".vhd", "snes9x", "ares" };
    for (unsigned w = 0; w < sizeof banned / sizeof banned[0]; w++) expect(!has_word(r->name, banned[w]) && !has_word(r->desc, banned[w]), "the header names no engine and cites no source");
  }

  /* completeness and resolved identity per engine */
  for (unsigned e = 0; e < 3; e++) {
    const ShapeModel *m = shape_model_find(eng[e]);
    const DevExecUnit *u = em_exec_unit(EM_DEV_SCPU, m);
    expect(u && !u->base && em_model_check_unit(em_scpu_unit_for(eng[e]), report, (void *)eng[e]) == 0, "the engine's unit gives every header row exactly once (and has no base, no foreign rule)");
    const DevEmRule *rs[64];
    const unsigned k = em_unit_resolve(u, rs, 64);
    expect(k == pre[e].rules, "the resolved view has the rules it had before the refactor");
    expect(em_unit_hash(u) == pre[e].hash, "the unit hash (every id, kind, value and record byte of the resolved view) equals the pre-refactor value");
    for (unsigned i = 0; i < hd->nrows; i++) {   /* every row is a rule of this unit's own: a value (or a tombstone) and a citation */
      const DevEmRule *own = NULL; unsigned n = 0;
      for (unsigned r = 0; r < u->nrules; r++) if (u->rules[r].id == hd->rows[i].id) { own = &u->rules[r]; n++; }
      expect(n == 1 && own && own->cite && *own->cite && own->name && *own->name, "a row is given once with a name and a citation");
    }
  }
  /* the engines' tombstones and inherited rows are visible in the citation text */
  {
    unsigned inh[3] = { 0, 0, 0 }, none[3] = { 0, 0, 0 };
    for (unsigned e = 0; e < 3; e++) {
      const DevExecUnit *u = em_scpu_unit_for(eng[e]);
      for (unsigned r = 0; r < u->nrules; r++) {
        inh[e] += u->rules[r].cite && !strncmp(u->rules[r].cite, "inherited from the bsnes base before em-neutral; not verified for ", 66);
        inh[e] += u->rules[r].cite && !strncmp(u->rules[r].cite, "no such rule in ", 16) && strstr(u->rules[r].cite, "inherited from it before em-neutral");
        none[e] += u->rules[r].kind == EM_RK_REMOVED;
      }
    }
    expect(inh[0] == 0, "bsnes inherits nothing");
    expect(inh[1] == 23 && inh[2] == 12, "rows taken only by inheriting the bsnes base before em-neutral: fpga 23 (17 values + 6 absent), mesence 12 (11 values + 1 absent)");
    expect(none[0] == 7 && none[1] == 6 && none[2] == 1, "tombstones (the engine has no such rule): bsnes 7, fpga 6, mesence 1");
  }

  /* the check itself fails on an incomplete, duplicated, foreign or based unit */
  {
    const DevExecUnit *b = em_scpu_unit_for("bsnes");
    DevExecUnit u = *b;
    u.nrules = b->nrules - 1;   /* the last row is missing */
    expect(em_model_check_unit(&u, quiet, NULL) == 1, "a unit that lacks a row fails");
    DevEmRule dup[64]; memcpy(dup, b->rules, b->nrules * sizeof dup[0]); dup[b->nrules] = b->rules[0];
    u = *b; u.rules = dup; u.nrules = b->nrules + 1;
    expect(em_model_check_unit(&u, quiet, NULL) == 1, "a unit that gives a row twice fails");
    memcpy(dup, b->rules, b->nrules * sizeof dup[0]); dup[0].id = 0x7777;
    u = *b; u.rules = dup;
    expect(em_model_check_unit(&u, quiet, NULL) == 2, "a unit with a rule outside the header (and so a row missing) fails");
    u = *b; u.base = b;
    expect(em_model_check_unit(&u, quiet, NULL) == 1, "a unit with a base fails");
    memcpy(dup, b->rules, b->nrules * sizeof dup[0]); dup[0].cite = "";
    u = *b; u.rules = dup;
    expect(em_model_check_unit(&u, quiet, NULL) == 1, "a rule without a citation fails");
  }

  /* the case field: today's rows are the frozen backlog */
  {
    unsigned none = 0;
    expect(case_violations(hd, &none, 1) == 0, "every header row outside the frozen backlog has a case");
    expect(none == hd->nrows && hd->nrows == sizeof k_backlog_scpu / sizeof k_backlog_scpu[0], "the backlog is the 29 rows of today, none has a case yet");
    /* the mechanism: a new row without a case is a violation, with a case it is not, a backlog row with a case is a violation */
    static EmRowDef fake[3];
    fake[0] = hd->rows[0]; fake[1] = hd->rows[0]; fake[1].id = 0x999; fake[2] = hd->rows[0]; fake[2].id = 0x998;
    fake[2].case_probe = "probe-x"; fake[2].case_trace = "tests/interp/golden/x.trace";
    EmModelDev fd = { EM_DEV_SCPU, fake, 2 };
    expect(case_violations(&fd, NULL, 0) == 1, "a new row without a case fails the check");
    fake[1].case_probe = "probe-y"; fake[1].case_trace = "tests/interp/golden/y.trace";
    expect(case_violations(&fd, NULL, 0) == 0, "a new row with a probe and a trace passes");
    fake[0].case_probe = "probe-z"; fake[0].case_trace = "tests/interp/golden/z.trace";
    expect(case_violations(&fd, NULL, 0) == 1, "a backlog row that gained a case must leave the backlog");
  }
  if (fails) { fprintf(stderr, "em_model: %d failures\n", fails); return 1; }
  printf("em_model: ok\n");
  return 0;
}
