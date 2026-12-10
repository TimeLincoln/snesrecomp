/* The neutral execution-model header (runner/src/snes/em_model.h) and the engines' units against it (refactor/em-neutral).
 *  - completeness: each engine's S-CPU unit gives every header row exactly once, has no base, no rule outside the header, a citation per rule; a unit that lacks a row, gives one
 *    twice, adds one the header does not have, or has a base FAILS (the check is run on such units here);
 *  - resolved identity: the resolved view of each engine's unit restricted to the 29 S-CPU rows of the header's first phase (count of visible rules and em_unit_hash, which covers
 *    every id, kind, value and record byte of that view) equals the view the units had before em-neutral, when fpga and mesence inherited the bsnes base (the pins are the values of
 *    that tree, 8f9bf3d5); the whole units (the S-CPU's with the behavior rows of em-neutral2, the DMA, refresh, PPU, APU and SA-1 units) have their own pins;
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
#include "em_devices.h"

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
/* the behavior rows moved under the header by em-neutral2 (they are the old ShapeScpuPoints / ShapeModel fields, not new behavior): also in the frozen backlog */
static const uint32_t k_backlog_scpu2[] = {
  SCPU_R_NMI_SEEN, SCPU_R_JOY, SCPU_R_READ_SAMPLE, SCPU_R_RDNMI, SCPU_R_POWER_REGS, SCPU_R_OPEN_BUS, SCPU_R_TIMEUP_KEEP, SCPU_R_WRIO_LATCH, SCPU_R_IRQ_LOCK, SCPU_R_IRQ_SHORT_END,
  SCPU_R_RESET_ENTRY, SCPU_R_HALTS_IN_CYCLE, SCPU_R_HALTS_AFTER_SAMPLE, SCPU_R_SRAM_POWER, SCPU_R_RESET_KEEPS_MEMORIES,
};
static const uint32_t k_backlog_dma[] = { DMA_R_NATIVE_GENERAL, DMA_R_NATIVE_HDMA };
static const uint32_t k_backlog_refresh[] = { REFRESH_R_BEFORE_DMA, REFRESH_R_BEFORE_WRITE };
static const uint32_t k_backlog_ppu[] = { PPU_R_INIDISP_OAM_RESET, PPU_R_INTERLACE_LINE, PPU_R_ACCESS_RULE, PPU_R_POWER_INIDISP, PPU_R_HDMA_VRAM_BLOCK, PPU_R_FIELD_POWER, PPU_R_POWER_OAM_Y,
                                         PPU_R_CGRAM_15BIT, PPU_R_VRAM_READ_GATE };
static const uint32_t k_backlog_apu[] = { APU_R_F1_DRAIN, APU_R_POWER_SP, APU_R_POWER_FLG, APU_R_POWER_PSW, APU_R_TIMER2_QUIRK, APU_R_DSP_LEAD, APU_R_ECHO_INT16 };
static const uint32_t k_backlog_sa1[] = { SA1_R_IRAM_PROTECT, SA1_R_HCR_AT_READ };
#define IN(list) do { for (unsigned i = 0; i < sizeof list / sizeof list[0]; i++) if (list[i] == id) return 1; } while (0)
static int in_backlog(EmDevice d, uint32_t id) {
  switch (d) {
    case EM_DEV_SCPU: IN(k_backlog_scpu); IN(k_backlog_scpu2); return 0;
    case EM_DEV_DMA: IN(k_backlog_dma); return 0;
    case EM_DEV_REFRESH: IN(k_backlog_refresh); return 0;
    case EM_DEV_PPU: IN(k_backlog_ppu); return 0;
    case EM_DEV_APU: IN(k_backlog_apu); return 0;
    case EM_DEV_SA1: IN(k_backlog_sa1); return 0;
    default: return 0;
  }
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

  /* the units of the engines, per device: the S-CPU's (em_scpu.h) and the others' (em_devices.h) */
  static const EmDevice devs[6] = { EM_DEV_SCPU, EM_DEV_DMA, EM_DEV_REFRESH, EM_DEV_PPU, EM_DEV_APU, EM_DEV_SA1 };
  static const unsigned nrows_dev[6] = { 47, 4, 2, 9, 7, 4 };   /* the S-CPU's 29 rows of the first phase + the 15 behavior rows of em-neutral2 */
  /* the whole units' hashes (em_unit_hash of the resolved view; the S-CPU's moved when the behavior rows were added: old values above) and their visible rule counts, recorded at em-neutral2 */
  static const struct { unsigned rules; uint64_t hash; } post[6][3] = {
    { { 40, 0x3e68da1eeb83d862ull }, { 41, 0x50fb8ac20d6be5e1ull }, { 46, 0x8161189225253ca0ull } },   /* S-CPU (pass 6: + timeup_withdraws_sampled, halt_age_from_due, pad_dpad_exclusive; after halt_age_from_due: 39 / 0x146be9ce1afbebcc, 40 / 0xc712c3bdd12a314a, 45 / 0xf0fb4273afe8879f; was was 38 / 0x86119640d355eac9, 39 / 0xcd4891e4e6116f3a, 44 / 0x94f314dee5ec1837 after timeup_withdraws_sampled alone; was 37 / 0xf6bdcc370aaae9bc, 38 / 0x0daba68b5ca892a2, 43 / 0x7008b5a1d321fb4b) */
    { { 4, 0x88348441bb38371dull }, { 2, 0x972f5b355b8a8181ull }, { 2, 0x972f5b355b8a8181ull } },   /* DMA (pass 6: + dma.sets_mar, dma.preempts_wait_cycle; was 2 / 0xd4d2e9b896d06d20, 0 / 0x392209f14dea4c24 twice; after dma.sets_mar alone 3 / 0x98cab7346bef322a, 1 / 0x5d27446fd99fde87 twice) */
    { { 2, 0x6959ddb84e062326ull }, { 2, 0x93ec037611b04d86ull }, { 2, 0x93ec037611b04d86ull } },   /* refresh */
    { { 9, 0xc3c55c127bc6cb51ull }, { 9, 0x1e16c22740b6104eull }, { 9, 0x1686ddc9dba78e8cull } },   /* PPU */
    { { 7, 0x1587f2872d8c1e0aull }, { 7, 0xaa956fc3f47e2927ull }, { 7, 0xaa956fc3f47e2927ull } },   /* APU */
    { { 4, 0x633d8079c57e75a1ull }, { 4, 0xac16155585ec6da1ull }, { 4, 0xac16155585ec6da1ull } },   /* SA-1 (pass 6: + sa1_irq_poll_at_last_cycle, sa1_vector_override_bank0_only; was 2 / 0x941a817eb7cbf8e0, 2 / 0xbeaca73c7b762340 x2) */
  };
  const EmModelDev *hd = em_model_device(EM_DEV_SCPU);
  expect(hd && hd->nrows == 47 && em_model_device(EM_DEV_DMA) && !em_model_device(EM_DEV_CX4), "the header has the S-CPU's 44 rows and the DMA, refresh, PPU, APU and SA-1 groups");
  for (unsigned di = 0; di < 6; di++) {
    const EmModelDev *md = em_model_device(devs[di]);
    expect(md && md->nrows == nrows_dev[di], "the device's header group has its rows");
    for (unsigned i = 0; md && i < md->nrows; i++) {
      const EmRowDef *r = &md->rows[i];
      expect(r->name && *r->name && r->desc && strlen(r->desc) > 20 && (r->kind == EM_RK_VALUE || r->kind == EM_RK_ROWS) && r->case_probe && r->case_trace, "a header row has an id, name, kind, description and case fields");
      for (unsigned j = 0; j < i; j++) expect(md->rows[j].id != r->id && strcmp(md->rows[j].name, r->name), "header ids and names are distinct");
      static const char *const banned[] = { "bsnes", "mesence", "mesen", "fpga", "mister", "v115", ".cpp", ".vhd", "snes9x", "ares" };
      for (unsigned w = 0; w < sizeof banned / sizeof banned[0]; w++) expect(!has_word(r->name, banned[w]) && !has_word(r->desc, banned[w]), "the header names no engine and cites no source");
    }
  }

  /* completeness per engine and device; the S-CPU's resolved identity */
  static const uint32_t *const old_rows = k_backlog_scpu;
  for (unsigned e = 0; e < 3; e++) {
    const ShapeModel *m = shape_model_find(eng[e]);
    for (unsigned di = 0; di < 6; di++) {
      const EmModelDev *md = em_model_device(devs[di]);
      const DevExecUnit *u = em_exec_unit(devs[di], m);
      const DevExecUnit *own = devs[di] == EM_DEV_SCPU ? em_scpu_unit_for(eng[e]) : em_dev_unit_for(devs[di], eng[e]);
      expect(u && !u->base && own && em_model_check_unit(own, report, (void *)eng[e]) == 0, "the engine's unit gives every header row exactly once (and has no base, no foreign rule)");
      for (unsigned i = 0; i < md->nrows; i++) {   /* every row is a rule of this unit's own: a value (or a tombstone) and a citation */
        const DevEmRule *r1 = NULL; unsigned n = 0;
        for (unsigned r = 0; r < u->nrules; r++) if (u->rules[r].id == md->rows[i].id) { r1 = &u->rules[r]; n++; }
        expect(n == 1 && r1 && r1->cite && *r1->cite && r1->name && *r1->name, "a row is given once with a name and a citation");
      }
      const DevEmRule *rs[64];
      const unsigned k = em_unit_resolve(u, rs, 64);
      const uint64_t h = em_unit_hash(u);
      if (post[di][e].hash) expect(k == post[di][e].rules && h == post[di][e].hash, "the whole unit's visible rules and hash are the recorded ones");
      else printf("RECORD %s %s rules=%u hash=%016llx\n", eng[e], em_device_name(devs[di]), k, (unsigned long long)h);
    }
    /* the S-CPU's first-phase rows: the unit restricted to them is the view the units had before the refactor */
    {
      const DevExecUnit *u = em_exec_unit(EM_DEV_SCPU, m);
      DevEmRule sub[64]; unsigned ns = 0;
      for (unsigned r = 0; r < u->nrules; r++)
        for (unsigned q = 0; q < 29; q++) if (old_rows[q] == u->rules[r].id) { sub[ns++] = u->rules[r]; break; }
      DevExecUnit su = *u; su.rules = sub; su.nrules = ns;
      const DevEmRule *rs[64];
      expect(ns == 29, "the first-phase subset has the 29 rows");
      expect(em_unit_resolve(&su, rs, 64) == pre[e].rules, "the first-phase rows have the rules they had before the refactor");
      expect(em_unit_hash(&su) == pre[e].hash, "their hash (every id, kind, value and record byte of the resolved view) equals the pre-refactor value");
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
    unsigned total = 0;
    for (unsigned di = 0; di < 6; di++) {
      const EmModelDev *md = em_model_device(devs[di]);
      unsigned none = 0;
      expect(case_violations(md, &none, 1) == 0, "every header row outside the frozen backlog has a case");
      expect(none == md->nrows - (devs[di] == EM_DEV_SA1 || devs[di] == EM_DEV_DMA ? 2u : devs[di] == EM_DEV_SCPU ? 3u : 0u), "the backlog rows have no case yet; the rows added since have one (pass 6: dma.sets_mar, timeup_withdraws_sampled, sa1_irq_poll_at_last_cycle, sa1_vector_override_bank0_only, dma.preempts_wait_cycle, halt_age_from_due, pad_dpad_exclusive)");
      total += md->nrows;
    }
    expect(total == sizeof k_backlog_scpu / sizeof k_backlog_scpu[0] + sizeof k_backlog_scpu2 / sizeof k_backlog_scpu2[0] + 2 + 2 + 9 + 7 + 2 + 7 && total == 73, "the header has the 66 backlog rows (S-CPU 44, DMA 2, refresh 2, PPU 9, APU 7, SA-1 2) and the rows of pass 6 (dma.sets_mar, timeup_withdraws_sampled, ..., dma.preempts_wait_cycle)");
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
