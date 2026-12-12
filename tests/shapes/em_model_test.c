/* The neutral execution-model header (runner/src/snes/em_model.h) and the engines' units against it (refactor/em-neutral).
 *  - completeness: each engine's S-CPU unit gives every header row exactly once, has no base, no rule outside the header, a citation per rule; a unit that lacks a row, gives one
 *    twice, adds one the header does not have, or has a base FAILS (the check is run on such units here);
 *  - resolved identity: the resolved view of each engine's unit restricted to the 29 S-CPU rows of the header's first phase (count of visible rules and em_unit_hash, which covers
 *    every id, kind, value and record byte of that view) equals the view the units had before em-neutral, when fpga and mesence inherited the bsnes base (the pins are the values of
 *    that tree, 8f9bf3d5); the whole units (the S-CPU's with the behavior rows of em-neutral2, the DMA, refresh, PPU, APU and SA-1 units) have their own pins;
 *  - neutral: no header text names an engine or a reference (the rows, the sections, the cost headers, and the text of the device and cost header files themselves);
 *  - per device header (refactor/em-neutral3b: dev_*.h, cost_*.h; seven devices): the row list, the cost-table header it requires, and for a device CPU the three sections (entry classes, edge rows,
 *    block data: defined, or pending with the step that brings them); each engine is ONE object (em_engine_*) with a unit for EVERY device and the cost tables the cost headers require; a device an
 *    engine lacks is a declared stub (unsupported, or borrowed from a named engine) and the completeness check accepts nothing else;
 *  - case field: each header row names its targeted case (probe ROM id + golden trace path). The rows that existed when the field was introduced are the FROZEN BACKLOG below (they
 *    may lack a case); any row not in it must have both; a backlog row that has a case must be removed from the backlog (the list only shrinks). */
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "shape_model.h"
#include "em_model.h"
#include "em_engines.h"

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
/* the rows moved under the header by em-neutral3b from the shape tables (halt_shapes.c native columns, scpu_dma_shapes.c placement rules, fx3_shapes.c behavior list): old table columns, not new
 * behavior; they have no case yet, like the rows of the lists above. (The lists above are unchanged.) */
static const uint32_t k_moved3b_dma[] = { DMA_R_HALT_TRIGGERS };
static const uint32_t k_moved3b_ppu[] = { PPU_R_COUNTER };
static const uint32_t k_moved3b_fx3[] = { FX3_R_1, FX3_R_2, FX3_R_3, FX3_R_4, FX3_R_5, FX3_R_6, FX3_R_7, FX3_R_8, FX3_R_9, FX3_R_10, FX3_R_11, FX3_R_12, FX3_R_13, FX3_R_14, FX3_R_19 };
#define IN(list) do { for (unsigned i = 0; i < sizeof list / sizeof list[0]; i++) if (list[i] == id) return 1; } while (0)
static int in_backlog(EmDevice d, uint32_t id) {
  switch (d) {
    case EM_DEV_SCPU: IN(k_backlog_scpu); IN(k_backlog_scpu2); return 0;
    case EM_DEV_DMA: IN(k_backlog_dma); IN(k_moved3b_dma); return 0;
    case EM_DEV_REFRESH: IN(k_backlog_refresh); return 0;
    case EM_DEV_PPU: IN(k_backlog_ppu); IN(k_moved3b_ppu); return 0;
    case EM_DEV_APU: IN(k_backlog_apu); return 0;
    case EM_DEV_SA1: IN(k_backlog_sa1); return 0;
    case EM_DEV_FX3: IN(k_moved3b_fx3); return 0;   /* the port device: every row has a case */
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

  /* the units of the engines, per device: every device's (the engine headers, em_engines.h) */
  static const EmDevice devs[13] = { EM_DEV_SCPU, EM_DEV_DMA, EM_DEV_REFRESH, EM_DEV_PPU, EM_DEV_APU, EM_DEV_SA1, EM_DEV_FX3, EM_DEV_PORT, EM_DEV_SFX, EM_DEV_CX4, EM_DEV_DSP1, EM_DEV_SDD1, EM_DEV_MSU1 };
  static const unsigned nrows_dev[13] = { 51, 5, 2, 13, 10, 9, 15, 5, 3, 4, 2, 4, 10 };   /* the S-CPU's 29 rows of the first phase + the 15 behavior rows of em-neutral2 */
  /* the whole units' hashes (em_unit_hash of the resolved view; the S-CPU's moved when the behavior rows were added: old values above) and their visible rule counts, recorded at em-neutral2 */
  static const struct { unsigned rules; uint64_t hash; } post[13][3] = {
    { { 44, 0x5d9386c76888ffb1ull }, { 44, 0x7a4f9c6bd84f5d3full }, { 49, 0x0d9995fba0ebe07aull } },   /* S-CPU (irq_after_nmi: bsnes 1, fpga / mesence a tombstone, so only the bsnes unit moved; before: 43 / 0xd6416417d8af3590; port device: pad_dpad_exclusive moved to dev_port.h, same values; before: 43 / 0xa0584311db0a242d, 44 / 0xd9551384903e93e3, 49 / 0x61bc54b784d0d6b6; bsnes pass 12: + cart_ram_header (bsnes 1, fpga / mesence 0 held); before: 42 / 0x39555b765c1c7cd4, 43 / 0xd5dc21bb169c30cf, 48 / 0xcce1cb043dc07be2; bsnes pass 7: + lorom_low_half (bsnes 0, fpga / mesence 1 held) and chip_irq_at_sync (bsnes 1, fpga / mesence 0 held); after lorom_low_half only: 41 / 0x9e25cfc94504cfa4, 42 / 0x0b7fa551c68b75fa, 47 / 0xb8d06d4c8efe86bb; before: 40 / 0x3e68da1eeb83d862, 41 / 0x50fb8ac20d6be5e1, 46 / 0x8161189225253ca0; pass 6: + timeup_withdraws_sampled, halt_age_from_due, pad_dpad_exclusive; after halt_age_from_due: 39 / 0x146be9ce1afbebcc, 40 / 0xc712c3bdd12a314a, 45 / 0xf0fb4273afe8879f; was was 38 / 0x86119640d355eac9, 39 / 0xcd4891e4e6116f3a, 44 / 0x94f314dee5ec1837 after timeup_withdraws_sampled alone; was 37 / 0xf6bdcc370aaae9bc, 38 / 0x0daba68b5ca892a2, 43 / 0x7008b5a1d321fb4b) */
    { { 5, 0xba53f70e73b61613ull }, { 5, 0x0209c0446f3b0263ull }, { 5, 0x7aa37549dc8f6303ull } },   /* DMA (bsnes landing end_lands (refresh at the tail end): was 0x5bfca66837ba3acc; em-neutral3b: + dma.halt_triggers in all three, the fpga and mesence placement rules moved here from the DMA shape table: values instead of tombstones) */
    { { 2, 0x6959ddb84e062326ull }, { 2, 0x93ec037611b04d86ull }, { 2, 0x93ec037611b04d86ull } },   /* refresh */
    { { 13, 0x2650fba78558045full }, { 13, 0x044e75c6d7a2ed04ull }, { 13, 0x83bc42eacf40da41ull } },   /* PPU (bsnes pass 10: + ppu_obj_over_vblank, ppu_obj_over_layer (bsnes 1, fpga / mesence 0 held) (before: 11 / 0x039ec274f8c56d00, 11 / 0x61ece478f45e25f3, 11 / 0x3ad3b910afb2dad2); bsnes pass 9: interlace_line bsnes 128 -> 0 (before: 11 / 0xa81c96aa368fbe80); bsnes pass 8: + ppu_field_at_sync (bsnes 1, fpga / mesence 0 held); before: 10 / 0x085cc4a6a70af96a, 10 / 0xe338861231cf9880, 10 / 0x812aef6ec55daf25; em-neutral3b: + ppu_counter) */
    { { 10, 0x4d2cd81df316338cull }, { 10, 0x688175ef7ba47780ull }, { 10, 0x688175ef7ba47780ull } },   /* APU (bsnes pass 9: + apu_port_write_ahead (bsnes 1, fpga / mesence 0 held); before: 9 / 0x10cd40f4d760c225, 9 / 0x9c81ee12bdfe9668 x2; bsnes pass 8: + apu_dsp_ram_sync (bsnes 1, fpga / mesence 0 held); before: 8 / 0xf27291f05604234d, 8 / 0xebafba2f4d954961 x2; bsnes pass 7: + apu_wait_scaled (bsnes 1, fpga / mesence 0 held); before: 7 / 0x1587f2872d8c1e0a, 7 / 0xaa956fc3f47e2927 (fpga, mesence)) */
    { { 9, 0x32a5eba70f4f8668ull }, { 9, 0xad265ded839b80c9ull }, { 9, 0xad265ded839b80c9ull } },   /* SA-1 (sa1_line_at_poll: + 1 row (bsnes 1, fpga / mesence 0 held); before: 8 / 0x16d6eaf7a43bf920, 8 / 0xec59c7bc2a03e920 x2) (bsnes pass 11: + sa1_reset_regs, sa1_bwram_banks (bsnes 0, fpga / mesence 1 held) (before: 6 / 0x2884a5303c62bec1, 6 / 0x8ff1ea444930e121 x2); bsnes pass 10: + sa1_bwram_protect (bsnes 0, fpga / mesence 1 held); before: 5 / 0x373c50e829a5fec5, 5 / 0x98585510cfe31c64 x2; device-CPU step 2: + sa1_catchup_edge; was 4 / 0x633d8079c57e75a1, 4 / 0xac16155585ec6da1 x2) */
    { { 0, 0x4f0ee3c20cbd3eaeull }, { 0, 0x4f0ee3c20cbd3eaeull }, { 15, 0x50bd353e3cf0881dull } },   /* FX3: bsnes and fpga are declared stubs (borrowed from mesence): no rule */
    { { 5, 0x4a7f9b5d272be02dull }, { 5, 0xee6617d89888290cull }, { 5, 0xee6617d89888290cull } },   /* port (dev_port.h: pad_dpad_exclusive moved here from the S-CPU, + empty_data, post_data, live_b, data2: new device section) */
    { { 3, 0x1a7be7a9262ff1e0ull }, { 0, 0xea23f4293ad533e3ull }, { 0, 0xea23f4293ad533e3ull } },   /* Super FX (dev_gsu.h: new device; bsnes holds gsu_catchup_edge, gsu_line_sync, gsu_line_at_poll, fpga and mesence are declared stubs borrowed from bsnes) */
    { { 4, 0x0da47f1c47ab4ca2ull }, { 0, 0x9b25de6127c01ba2ull }, { 0, 0x9b25de6127c01ba2ull } },   /* Cx4 (dev_cx4.h: new device; bsnes holds cx4_catchup_edge, cx4_line_sync, cx4_line_at_poll, cx4_busy_rom_open, fpga and mesence are declared stubs borrowed from bsnes) */
    { { 2, 0xd81d0ecab98903edull }, { 0, 0x0010cdf9f9a8266dull }, { 0, 0x0010cdf9f9a8266dull } },   /* DSP-1 (dev_dsp1.h: new device; bsnes holds dsp1_catchup_edge, dsp1_access_sync, fpga and mesence are declared stubs borrowed from bsnes) */
    { { 4, 0x67830061ddcd9aacull }, { 0, 0xb112b831e6930e2cull }, { 0, 0xb112b831e6930e2cull } },   /* S-DD1 (dev_sdd1.h: new device; bsnes holds sdd1_decode_at, sdd1_match, sdd1_map, sdd1_io_window, fpga and mesence are declared stubs borrowed from bsnes) */
    { { 10, 0xfdf77bd9675e748eull }, { 0, 0x9e0cf98a1fd256efull }, { 0, 0x9e0cf98a1fd256efull } },   /* MSU-1 (dev_msu1.h: new device; bsnes holds msu1_id_status, msu1_busy, msu1_data_port, msu1_track_open, msu1_select, msu1_control, msu1_resume, msu1_sample_clock, msu1_end, msu1_volume, fpga and mesence are declared stubs borrowed from bsnes) */
  };
  const EmModelDev *hd = em_model_device(EM_DEV_SCPU);
  expect(hd && hd->nrows == 51 && em_model_device(EM_DEV_DMA) && em_model_device(EM_DEV_CX4) && em_model_device(EM_DEV_DSP1), "the header has the S-CPU's 44 rows and the DMA, refresh, PPU, APU and SA-1 groups");
  expect(EM_SPEC_NDEV == 13, "thirteen device headers (S-CPU, DMA, refresh, PPU, APU, SA-1, FX3, port, Super FX, Cx4, DSP-1, S-DD1, MSU-1)");
  for (unsigned di = 0; di < 13; di++) {
    const EmModelDev *md = em_model_device(devs[di]);
    expect(md && em_spec_device(di) == devs[di], "the spec lists the devices in order");
    expect(em_model_check_spec(md, report, (void *)"spec") == 0, "a device header names its cost-table header, defines (or schedules) the sections of a device CPU, has distinct rows");
    expect(md && md->cost && (md->kind == EM_DK_CPU) == (devs[di] == EM_DEV_SCPU || devs[di] == EM_DEV_APU || devs[di] == EM_DEV_SA1 || devs[di] == EM_DEV_FX3 || devs[di] == EM_DEV_SFX || devs[di] == EM_DEV_CX4 || devs[di] == EM_DEV_DSP1 || devs[di] == EM_DEV_MSU1), "the device CPUs are S-CPU, SA-1, APU, FX3, Super FX, Cx4, DSP-1, MSU-1");
    {   /* the sections and the cost header are neutral too */
      static const char *const banned[] = { "bsnes", "mesence", "mesen", "fpga", "mister", "v115", ".cpp", ".vhd", "snes9x", "ares" };
      const char *txt[6] = { md->id, md->entry_classes.where, md->edge_rows.where, md->block_data.where, md->cost->name, md->cost->tables };
      for (unsigned s = 0; s < 6; s++) for (unsigned w = 0; txt[s] && w < sizeof banned / sizeof banned[0]; w++) expect(!has_word(txt[s], banned[w]), "the sections and the cost header name no engine");
      for (unsigned s = 0; md->cost->kind == EM_COST_SEGMENTS && s < md->cost->nsegs; s++)
        for (unsigned w = 0; w < sizeof banned / sizeof banned[0]; w++) expect(!has_word(md->cost->segs[s].name, banned[w]) && !has_word(md->cost->segs[s].desc, banned[w]), "a cost segment names no engine");
    }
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
    {   /* the engine is ONE object: a unit for every device header and the cost tables the cost headers require; a device it lacks is a declared stub */
      const EmEngine *eo = em_engine_find(eng[e]);
      expect(eo && !strcmp(eo->name, eng[e]) && em_model_check_engine(eo, report, (void *)eng[e]) == 0, "the engine object implements every device header and its cost headers");
      unsigned stubs = 0;
      for (unsigned di = 0; eo && di < 13; di++) stubs += eo->unit[devs[di]]->stub != 0;
      expect(stubs == (e == 0 ? 1u : e == 1 ? 6u : 5u), "the stubs: FX3 under bsnes and fpga, the Super FX, the Cx4, the DSP-1, the S-DD1 and the MSU-1 under fpga and mesence");
      expect(e == 2 || (eo->unit[EM_DEV_FX3]->stub == EM_STUB_BORROWED && !strcmp(eo->unit[EM_DEV_FX3]->stub_from, "mesence") && em_engine_borrowed_from(eo->unit[EM_DEV_FX3], eo) == em_engine_find("mesence")), "FX3 under bsnes and fpga is borrowed from mesence");
      expect(e != 2 || (eo->unit[EM_DEV_FX3]->stub == 0 && eo->unit[EM_DEV_FX3]->nrules == 15 && em_engine_borrowed_from(eo->unit[EM_DEV_FX3], eo) == eo), "FX3 under mesence holds its 15 rows");
    }
    for (unsigned di = 0; di < 13; di++) {
      const EmModelDev *md = em_model_device(devs[di]);
      const DevExecUnit *u = em_exec_unit(devs[di], m);
      const DevExecUnit *own = em_engine_unit(eng[e], devs[di]);
      expect(u && !u->base && own && em_model_check_unit(own, report, (void *)eng[e]) == 0, "the engine's unit gives every header row exactly once (and has no base, no foreign rule)");
      expect(u && own && u->stub == own->stub && u->nrules == own->nrules, "the model slot carries the unit's rows and its stub declaration");
      for (unsigned i = 0; !own->stub && i < md->nrows; i++) {   /* every row is a rule of this unit's own: a value (or a tombstone) and a citation */
        const DevEmRule *r1 = NULL; unsigned n = 0;
        for (unsigned r = 0; r < u->nrules; r++) if (u->rules[r].id == md->rows[i].id) { r1 = &u->rules[r]; n++; }
        expect(n == 1 && r1 && r1->cite && *r1->cite && r1->name && *r1->name, "a row is given once with a name and a citation");
      }
      const DevEmRule *rs[64];
      const unsigned k = em_unit_resolve(u, rs, 64);
      const uint64_t h = em_unit_hash(u);   /* a stub unit hashes as a unit with no rule */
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
    expect(none[0] == 7 && none[1] == 7 && none[2] == 2, "tombstones (the engine has no such rule): bsnes 7, fpga 7, mesence 2 (irq_after_nmi)");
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
    for (unsigned di = 0; di < 13; di++) {
      const EmModelDev *md = em_model_device(devs[di]);
      unsigned none = 0;
      expect(case_violations(md, &none, 1) == 0, "every header row outside the frozen backlog has a case");
      expect(none == md->nrows - (devs[di] == EM_DEV_CX4 ? 4u : devs[di] == EM_DEV_SDD1 ? 4u : devs[di] == EM_DEV_MSU1 ? 10u : devs[di] == EM_DEV_DSP1 ? 2u : devs[di] == EM_DEV_SFX ? 3u : devs[di] == EM_DEV_SA1 ? 7u : devs[di] == EM_DEV_DMA ? 2u : devs[di] == EM_DEV_SCPU ? 7u : devs[di] == EM_DEV_PORT ? 5u : devs[di] == EM_DEV_APU ? 3u : devs[di] == EM_DEV_PPU ? 3u : 0u), "the backlog rows have no case yet; the rows added since have one (pass 6: dma.sets_mar, timeup_withdraws_sampled, sa1_irq_poll_at_last_cycle, sa1_vector_override_bank0_only, dma.preempts_wait_cycle, halt_age_from_due, pad_dpad_exclusive, lorom_low_half, apu_wait_scaled, chip_irq_at_sync; pass 8: apu_dsp_ram_sync, ppu_field_at_sync; pass 9: apu_port_write_ahead; pass 10: ppu_obj_over_vblank, ppu_obj_over_layer, sa1_bwram_protect; pass 11: sa1_reset_regs, sa1_bwram_banks; pass 12: cart_ram_header; device-CPU step 2: sa1_catchup_edge; sa1_line_at_poll; irq_power_time; irq_after_nmi)");
      total += md->nrows;
    }
    expect(total == sizeof k_backlog_scpu / sizeof k_backlog_scpu[0] + sizeof k_backlog_scpu2 / sizeof k_backlog_scpu2[0] + 2 + 2 + 9 + 7 + 2 + 14 + 17 + 3 + 2 + 1 + 4 + 3 + 1 + 4 + 2 + 1 + 1 + 4 + 10 && total == 133,
           "the header has the 66 frozen backlog rows (S-CPU 44, DMA 2, refresh 2, PPU 9, APU 7, SA-1 2), the 19 rows added since (pass 6, sa1_catchup_edge, pass 7, pass 8 x2, pass 9, pass 10 x3, pass 11 x2, pass 12, each with a case) and the 17 rows moved from the shape tables by em-neutral3b (dma.halt_triggers, ppu_counter, 15 FX3)");
    /* the mechanism: a new row without a case is a violation, with a case it is not, a backlog row with a case is a violation */
    static EmRowDef fake[3];
    fake[0] = hd->rows[0]; fake[1] = hd->rows[0]; fake[1].id = 0x999; fake[2] = hd->rows[0]; fake[2].id = 0x998;
    fake[2].case_probe = "probe-x"; fake[2].case_trace = "tests/interp/golden/x.trace";
    EmModelDev fd = { EM_DEV_SCPU, fake, 2, "scpu", EM_DK_CPU, NULL, { 0, NULL }, { 0, NULL }, { 0, NULL } };
    expect(case_violations(&fd, NULL, 0) == 1, "a new row without a case fails the check");
    fake[1].case_probe = "probe-y"; fake[1].case_trace = "tests/interp/golden/y.trace";
    expect(case_violations(&fd, NULL, 0) == 0, "a new row with a probe and a trace passes");
    fake[0].case_probe = "probe-z"; fake[0].case_trace = "tests/interp/golden/z.trace";
    expect(case_violations(&fd, NULL, 0) == 1, "a backlog row that gained a case must leave the backlog");
  }
  /* the stubs: an engine without a device declares it; nothing else passes */
  {
    const EmEngine *b = &em_engine_bsnes;
    EmEngine fake = *b;
    DevExecUnit un = EM_STUB_UNIT(EM_DEV_SA1, "fake", EM_STUB_UNSUPPORTED, NULL), bo = EM_STUB_UNIT(EM_DEV_SA1, "fake", EM_STUB_BORROWED, "mesence");
    fake.name = "fake";
    fake.unit[EM_DEV_SA1] = &un;
    expect(em_model_check_engine(&fake, quiet, NULL) == 0, "a device declared unsupported passes");
    fake.unit[EM_DEV_SA1] = &bo;
    expect(em_model_check_engine(&fake, quiet, NULL) == 0, "a device borrowed from a named engine passes");
    bo.stub_from = "fake";
    expect(em_model_check_engine(&fake, quiet, NULL) == 1, "a device borrowed from the engine itself fails");
    bo.stub_from = NULL;
    expect(em_model_check_engine(&fake, quiet, NULL) == 1, "a borrowed stub that names no engine fails");
    bo.stub_from = "mesence"; bo.stub = 7;
    expect(em_model_check_engine(&fake, quiet, NULL) == 1, "an unknown stub kind fails");
    bo.stub = 0; bo.stub_from = NULL;
    expect(em_model_check_engine(&fake, quiet, NULL) > 0, "a unit with no rule and no declaration fails (a missing device is not a stub)");
    bo.stub = EM_STUB_BORROWED; bo.stub_from = "mesence"; bo.rules = b->unit[EM_DEV_SA1]->rules; bo.nrules = 1;
    expect(em_model_check_engine(&fake, quiet, NULL) == 1, "a stub that holds a rule fails");
    fake.unit[EM_DEV_SA1] = NULL;
    expect(em_model_check_engine(&fake, quiet, NULL) == 1, "an engine without a unit for a device header fails");
    fake.unit[EM_DEV_SA1] = b->unit[EM_DEV_SA1];
    fake.unit[EM_DEV_DMA] = b->unit[EM_DEV_SA1];
    expect(em_model_check_engine(&fake, quiet, NULL) > 0, "a unit of another device fails");
    fake = *b; fake.cost[EM_DEV_SCPU] = NULL;
    expect(em_model_check_engine(&fake, quiet, NULL) == 1, "an engine without the S-CPU cost table fails");
    /* a cost table that lacks a required segment, or has a segment the header does not name */
    static const DevCostRow bad_row[] = { { 99, 0, 1, "x" } };
    const DevCostTable noint = { EM_DEV_SCPU, "fake", NULL, bad_row, 1, 0, 0, NULL };
    expect(em_model_check_cost(&cost_scpu_spec, &noint, quiet, NULL) == 6, "a table without the required segments and with a foreign one fails (5 missing, 1 foreign)");
    expect(em_model_check_cost(&cost_scpu_spec, &em_scpu_cost_fpga, quiet, NULL) == 0, "a table with no row of its own passes through its base");
    EmCostSpec cs = cost_dma_spec; DevCostTable withrows = { EM_DEV_DMA, "fake", NULL, bad_row, 1, 0, 0, NULL };
    expect(em_model_check_cost(&cs, NULL, quiet, NULL) == 0 && em_model_check_cost(&cs, &withrows, quiet, NULL) == 1, "a shape-table cost header takes no rows");
    /* a device header without sections or a cost header fails */
    EmModelDev md = dev_sa1_spec;
    md.edge_rows.state = EM_SEC_NONE;
    expect(em_model_check_spec(&md, quiet, NULL) == 1, "a device CPU header without an edge-row section fails");
    md = dev_sa1_spec; md.cost = NULL;
    expect(em_model_check_spec(&md, quiet, NULL) == 1, "a device header without a cost header fails");
    md = dev_sa1_spec; md.block_data.where = "";
    expect(em_model_check_spec(&md, quiet, NULL) == 1, "a pending section that names no step fails");
    md = dev_dma_spec; md.entry_classes.state = EM_SEC_NONE;
    expect(em_model_check_spec(&md, quiet, NULL) == 0, "a device that is not a CPU needs no sections");
  }
  /* the device and cost header files are neutral: no engine name, no reference (the text of the files, comments included) */
#ifdef SNES_SRC_DIR
  {
    static const char *const files[] = { "dev_spec.h", "dev_scpu.h", "dev_dma.h", "dev_refresh.h", "dev_ppu.h", "dev_apu.h", "dev_sa1.h", "dev_fx3.h", "cost_scpu.h", "cost_devices.h" };
    static const char *const banned[] = { "bsnes", "mesence", "mesen", "fpga", "mister", "v115", ".cpp", ".vhd", "snes9x", "ares" };
    for (unsigned f = 0; f < sizeof files / sizeof files[0]; f++) {
      char path[512]; snprintf(path, sizeof path, "%s/%s", SNES_SRC_DIR, files[f]);
      FILE *fp = fopen(path, "rb");
      expect(fp != NULL, "a device or cost header file is readable");
      if (!fp) continue;
      char *buf = malloc(1 << 20); size_t n = fread(buf, 1, (1 << 20) - 1, fp); buf[n] = 0; fclose(fp);
      for (unsigned w = 0; w < sizeof banned / sizeof banned[0]; w++) if (has_word(buf, banned[w])) { fprintf(stderr, "  %s names '%s'\n", files[f], banned[w]); expect(0, "a device or cost header file names no engine and cites no source"); }
      free(buf);
    }
  }
#endif
  if (fails) { fprintf(stderr, "em_model: %d failures\n", fails); return 1; }
  printf("em_model: ok\n");
  return 0;
}
