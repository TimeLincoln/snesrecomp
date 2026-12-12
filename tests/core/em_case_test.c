#define _POSIX_C_SOURCE 200809L
/* The targeted cases of the execution-model rows (runner/src/snes/em_model.h: each row's case_probe / case_trace). A case is a small probe ROM aimed at one behavior (source:
 * tests/core/em_cases/<probe>/gen.py, image probe.sfc) and the stored golden of the reference's run of it (bsnes v115, the probe build of snesrecomp-ci refs/bsnes-probes: golden.dig =
 * the F lines of its per-field digest: the CPU register records x, the bus cycles' clocks and lengths c, the bus values v, WRAM / VRAM / CGRAM / OAM / SRAM / I-RAM and the picture).
 * The core runs the probe on the bsnes execution model (SNESRECOMP_REF_TRACE, the gate's digest format) and every digest field of each golden field line must be equal.
 * Checked: each header row that names a case has an entry here whose probe and golden exist, and each entry here is named by a row; the run equals the golden. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "saveload.h"
#include "snes/em_model.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
typedef struct Buf { SaveLoadInfo sli; uint8_t *p; size_t n, cap, pos; } Buf;   /* a memory stream for the state's save and load */
static void buf_func(SaveLoadInfo *s, void *d, size_t n) {
  Buf *b = (Buf *)s;
  if (s->loading) { if (b->pos + n <= b->n) memcpy(d, b->p + b->pos, n); b->pos += n; return; }
  if (b->n + n > b->cap) { b->cap = (b->n + n) * 2; b->p = realloc(b->p, b->cap); }
  memcpy(b->p + b->n, d, n); b->n += n;
}
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

#ifndef IH_ROOT
#error "IH_ROOT: the tree's root"
#endif
/* the cases: probe id (the header's case_probe), the probe image, the golden (the header's case_trace), the fields compared (the golden's F lines) */
/* input: the case's input script (NULL: none) */
static const struct { const char *probe, *rom, *golden; unsigned fields; const char *input; } k_cases[] = {
  { "sa1_dma_mar", "tests/core/em_cases/sa1_dma_mar/probe.sfc", "tests/core/em_cases/sa1_dma_mar/golden.dig", 6, NULL },
  { "irq_read_sampled", "tests/core/em_cases/irq_read_sampled/probe.sfc", "tests/core/em_cases/irq_read_sampled/golden.dig", 6, NULL },
  { "sa1_irq_poll", "tests/core/em_cases/sa1_irq_poll/probe.sfc", "tests/core/em_cases/sa1_irq_poll/golden.dig", 20, NULL },
  { "dma_wait_cycle", "tests/core/em_cases/dma_wait_cycle/probe.sfc", "tests/core/em_cases/dma_wait_cycle/golden.dig", 4, NULL },
  { "halt_age_prefix", "tests/core/em_cases/halt_age_prefix/probe.sfc", "tests/core/em_cases/halt_age_prefix/golden.dig", 4, NULL },
  { "pad_dpad", "tests/core/em_cases/pad_dpad/probe.sfc", "tests/core/em_cases/pad_dpad/golden.dig", 9, "tests/core/em_cases/pad_dpad/input.txt" },
  { "sa1_sync_points", "tests/core/em_cases/sa1_sync_points/probe.sfc", "tests/core/em_cases/sa1_sync_points/golden.dig", 6, NULL },   /* structural: no row (bsnes-only conflict walk) */
  { "mosaic_counter", "tests/core/em_cases/mosaic_counter/probe.sfc", "tests/core/em_cases/mosaic_counter/golden.dig", 8, NULL },   /* structural: no row (the PPU leaf's mosaic counter) */
  { "sa1_vector_override", "tests/core/em_cases/sa1_vector_override/probe.sfc", "tests/core/em_cases/sa1_vector_override/golden.dig", 3, NULL },
  { "sa1_cut_write", "tests/core/em_cases/sa1_cut_write/probe.sfc", "tests/core/em_cases/sa1_cut_write/golden.dig", 12, NULL },
  { "sa1_cut_read_ahead", "tests/core/em_cases/sa1_cut_read_ahead/probe.sfc", "tests/core/em_cases/sa1_cut_read_ahead/golden.dig", 12, NULL },   /* guards of sa1_catchup_edge: no row of their own */
  { "sa1_cut_irq_poll", "tests/core/em_cases/sa1_cut_irq_poll/probe.sfc", "tests/core/em_cases/sa1_cut_irq_poll/golden.dig", 12, NULL },
  { "sa1_line_sync", "tests/core/em_cases/sa1_line_sync/probe.sfc", "tests/core/em_cases/sa1_line_sync/golden.dig", 4, NULL },
  { "lorom_low_half", "tests/core/em_cases/lorom_low_half/probe.sfc", "tests/core/em_cases/lorom_low_half/golden.dig", 4, NULL },
  { "cart_ram_header", "tests/core/em_cases/cart_ram_header/probe.sfc", "tests/core/em_cases/cart_ram_header/golden.dig", 4, NULL },
  { "spc_test_write", "tests/core/em_cases/spc_test_write/probe.sfc", "tests/core/em_cases/spc_test_write/golden.dig", 6, NULL },
  { "spc_echo_ram", "tests/core/em_cases/spc_echo_ram/probe.sfc", "tests/core/em_cases/spc_echo_ram/golden.dig", 6, NULL },
  { "ppu_field_sync", "tests/core/em_cases/ppu_field_sync/probe.sfc", "tests/core/em_cases/ppu_field_sync/golden.dig", 6, NULL },
  { "spc_port_ahead", "tests/core/em_cases/spc_port_ahead/probe.sfc", "tests/core/em_cases/spc_port_ahead/golden.dig", 6, NULL },
  { "sa1_cut_entry", "tests/core/em_cases/sa1_cut_entry/probe.sfc", "tests/core/em_cases/sa1_cut_entry/golden.dig", 12, NULL },
  { "ppu_obj_over", "tests/core/em_cases/ppu_obj_over/probe.sfc", "tests/core/em_cases/ppu_obj_over/golden.dig", 6, NULL },
  { "ppu_obj_layer", "tests/core/em_cases/ppu_obj_layer/probe.sfc", "tests/core/em_cases/ppu_obj_layer/golden.dig", 6, NULL },
  { "sa1_bwram_protect", "tests/core/em_cases/sa1_bwram_protect/probe.sfc", "tests/core/em_cases/sa1_bwram_protect/golden.dig", 6, NULL },
  { "sa1_dma_line", "tests/core/em_cases/sa1_dma_line/probe.sfc", "tests/core/em_cases/sa1_dma_line/golden.dig", 8, NULL },   /* structural: no row (the line synchronization inside a DMA's first steps) */
  { "sa1_hcr_read", "tests/core/em_cases/sa1_hcr_read/probe.sfc", "tests/core/em_cases/sa1_hcr_read/golden.dig", 4, NULL },   /* structural: the row sa1_hcr_at_read has no case of its own (backlog) */
  { "sa1_bwram_banks", "tests/core/em_cases/sa1_bwram_banks/probe.sfc", "tests/core/em_cases/sa1_bwram_banks/golden.dig", 6, NULL },
  { "gsu_step_cut", "tests/core/em_cases/gsu_step_cut/probe.sfc", "tests/core/em_cases/gsu_step_cut/golden.dig", 12, NULL },   /* row gsu_catchup_edge (dev_gsu.h) */
  { "gsu_irq_poll", "tests/core/em_cases/gsu_irq_poll/probe.sfc", "tests/core/em_cases/gsu_irq_poll/golden.dig", 12, NULL },   /* rows gsu_line_sync, gsu_line_at_poll (dev_gsu.h) */
  { "dma_end_refresh", "tests/core/em_cases/dma_end_refresh/probe.sfc", "tests/core/em_cases/dma_end_refresh/golden.dig", 6, NULL },   /* structural: the row dma.native_general (landing end_lands) is a backlog row */
  { "cx4_step_cut", "tests/core/em_cases/cx4_step_cut/probe.sfc", "tests/core/em_cases/cx4_step_cut/golden.dig", 12, NULL },   /* row cx4_catchup_edge (dev_cx4.h) */
  { "cx4_irq_poll", "tests/core/em_cases/cx4_irq_poll/probe.sfc", "tests/core/em_cases/cx4_irq_poll/golden.dig", 12, NULL },   /* rows cx4_line_sync, cx4_line_at_poll (dev_cx4.h) */
  { "cx4_busy_rom", "tests/core/em_cases/cx4_busy_rom/probe.sfc", "tests/core/em_cases/cx4_busy_rom/golden.dig", 12, NULL },   /* row cx4_busy_rom_open (dev_cx4.h) */
  { "sa1_line_poll", "tests/core/em_cases/sa1_line_poll/probe.sfc", "tests/core/em_cases/sa1_line_poll/golden.dig", 50, NULL },   /* row sa1_line_at_poll (dev_sa1.h) */
  { "sa1_reset_regs", "tests/core/em_cases/sa1_reset_regs/probe.sfc", "tests/core/em_cases/sa1_reset_regs/golden.dig", 6, NULL },
  { "port_none", "tests/core/em_cases/port_none/probe.sfc", "tests/core/em_cases/port_none/golden.dig", 8, "tests/core/em_cases/port_none/input.txt" },
  { "port_post16", "tests/core/em_cases/port_post16/probe.sfc", "tests/core/em_cases/port_post16/golden.dig", 8, "tests/core/em_cases/port_post16/input.txt" },
  { "port_live_b", "tests/core/em_cases/port_live_b/probe.sfc", "tests/core/em_cases/port_live_b/golden.dig", 8, "tests/core/em_cases/port_live_b/input.txt" },
  { "port_data2", "tests/core/em_cases/port_data2/probe.sfc", "tests/core/em_cases/port_data2/golden.dig", 8, "tests/core/em_cases/port_data2/input.txt" },
  { "dsp1_insn_cut", "tests/core/em_cases/dsp1_insn_cut/probe.sfc", "tests/core/em_cases/dsp1_insn_cut/golden.dig", 12, NULL },   /* row dsp1_catchup_edge (dev_dsp1.h); needs the firmware */
  { "irq_power_time", "tests/core/em_cases/irq_power_time/probe.sfc", "tests/core/em_cases/irq_power_time/golden.dig", 24, NULL },   /* row irq_power_time (dev_scpu.h) */
  { "irq_after_nmi", "tests/core/em_cases/irq_after_nmi/probe.sfc", "tests/core/em_cases/irq_after_nmi/golden.dig", 14, NULL },   /* row irq_after_nmi (dev_scpu.h) */
  { "dsp1_access_sync", "tests/core/em_cases/dsp1_access_sync/probe.sfc", "tests/core/em_cases/dsp1_access_sync/golden.dig", 12, NULL },   /* row dsp1_access_sync (dev_dsp1.h); needs the firmware */
  { "sdd1_decode_read", "tests/core/em_cases/sdd1_decode_read/probe.sfc", "tests/core/em_cases/sdd1_decode_read/golden.dig", 12, NULL },   /* row sdd1_decode_at (dev_sdd1.h) */
  { "sdd1_match", "tests/core/em_cases/sdd1_match/probe.sfc", "tests/core/em_cases/sdd1_match/golden.dig", 12, NULL },   /* row sdd1_match (dev_sdd1.h) */
  { "sdd1_map", "tests/core/em_cases/sdd1_map/probe.sfc", "tests/core/em_cases/sdd1_map/golden.dig", 12, NULL },   /* row sdd1_map (dev_sdd1.h) */
  { "sdd1_io_window", "tests/core/em_cases/sdd1_io_window/probe.sfc", "tests/core/em_cases/sdd1_io_window/golden.dig", 12, NULL },   /* row sdd1_io_window (dev_sdd1.h) */
  { "msu1_regs", "tests/core/em_cases/msu1_regs/probe.sfc", "tests/core/em_cases/msu1_regs/golden.dig", 12, NULL },   /* rows msu1_id_status, msu1_busy (dev_msu1.h); probe.msu / probe-<n>.pcm beside the ROM, golden.msu the stream */
  { "msu1_data", "tests/core/em_cases/msu1_data/probe.sfc", "tests/core/em_cases/msu1_data/golden.dig", 12, NULL },   /* row msu1_data_port (dev_msu1.h) */
  { "msu1_track", "tests/core/em_cases/msu1_track/probe.sfc", "tests/core/em_cases/msu1_track/golden.dig", 12, NULL },   /* rows msu1_track_open, msu1_select, msu1_control (dev_msu1.h) */
  { "msu1_resume", "tests/core/em_cases/msu1_resume/probe.sfc", "tests/core/em_cases/msu1_resume/golden.dig", 12, NULL },   /* row msu1_resume (dev_msu1.h) */
  { "msu1_play", "tests/core/em_cases/msu1_play/probe.sfc", "tests/core/em_cases/msu1_play/golden.dig", 12, NULL },   /* rows msu1_sample_clock, msu1_end (dev_msu1.h) */
  { "msu1_volume", "tests/core/em_cases/msu1_volume/probe.sfc", "tests/core/em_cases/msu1_volume/golden.dig", 12, NULL },   /* row msu1_volume (dev_msu1.h) */
  { "msu1_loop", "tests/core/em_cases/msu1_loop/probe.sfc", "tests/core/em_cases/msu1_loop/golden.dig", 12, NULL },   /* rows msu1_loop_offset, msu1_partial_frame (dev_msu1.h) */
  { "msu1_ctl", "tests/core/em_cases/msu1_ctl/probe.sfc", "tests/core/em_cases/msu1_ctl/golden.dig", 12, NULL },   /* rows msu1_play_control, msu1_resume_slot (dev_msu1.h) */
  { "msu1_phase", "tests/core/em_cases/msu1_phase/probe.sfc", "tests/core/em_cases/msu1_phase/golden.dig", 12, NULL },   /* row msu1_tick_phase (dev_msu1.h) */
  { "msu1_empty", "tests/core/em_cases/msu1_empty/probe.sfc", "tests/core/em_cases/msu1_empty/golden.dig", 12, NULL },   /* row msu1_data_empty (dev_msu1.h) */
  { "msu1_window", "tests/core/em_cases/msu1_window/probe.sfc", "tests/core/em_cases/msu1_window/golden.dig", 12, NULL },   /* row msu1_window (dev_msu1.h) */
  { "msu1_reset", "tests/core/em_cases/msu1_reset/probe.sfc", "tests/core/em_cases/msu1_reset/golden.dig", 12, NULL },   /* row msu1_reset (dev_msu1.h), run options below */
  { "msu1_state", "tests/core/em_cases/msu1_state/probe.sfc", "tests/core/em_cases/msu1_state/golden.dig", 14, NULL },   /* row msu1_state (dev_msu1.h), run options below */
  { "scpu_reset", "tests/core/em_cases/scpu_reset/probe.sfc", "tests/core/em_cases/scpu_reset/golden.dig", 12, NULL },   /* structural: no row (the S-CPU soft reset, run options below) */
  { "scpu_state", "tests/core/em_cases/scpu_state/probe.sfc", "tests/core/em_cases/scpu_state/golden.dig", 12, "tests/core/em_cases/scpu_state/input.txt" },   /* structural: no row (the state load, run options below) */
};
enum { NCASES = sizeof k_cases / sizeof k_cases[0] };
/* reset_after: the field after which the case's console is reset (the reference's reset button, fe2 FE2_RESET_AFTER, between fields); save_after / load_after: the field after which the state is saved and the one after which it is
 * restored (FE2_SAVE_AFTER / FE2_LOAD_AFTER); skip: a mask of golden lines not compared (bit n-1: line n): the reference ends a run's call at the V-blank, so the field it resets or loads in is a different slice of time
 * than the core's (which resets and loads between whole fields). The cases that reset the console or save and restore a state (the others run straight); a case not listed: all four 0 */
static const struct { const char *probe; unsigned reset_after, save_after, load_after, skip; } k_run[] = {
  { "msu1_reset", 3, 0, 0, 0x04 },   /* reset after field 3; line 3 (the field reset in) is not compared; the stream is counted since the reset */
  { "msu1_state", 0, 2, 7, 0x40 },   /* state saved after field 2, restored after field 7; line 7 (the field restored in) is not compared */
  { "scpu_reset", 3, 0, 0, 0x04 },   /* reset after field 3; line 3 not compared; the first full field after it is (no entry records in it: the reference records the entry in the field of the reset) */
  { "scpu_state", 0, 2, 7, 0x40 },   /* state saved after field 2, restored after field 7; line 7 not compared; line 8 is (its first cycle has gap 0: the reference's cycle clock runs across a load) */
};
typedef struct RunOpt { unsigned reset_after, save_after, load_after, skip; } RunOpt;
static RunOpt run_opt(const char *probe) {
  RunOpt o = { 0, 0, 0, 0 };
  for (unsigned i = 0; i < sizeof k_run / sizeof k_run[0]; i++) if (!strcmp(k_run[i].probe, probe)) { o.reset_after = k_run[i].reset_after; o.save_after = k_run[i].save_after; o.load_after = k_run[i].load_after; o.skip = k_run[i].skip; }
  return o;
}

static char *slurp(const char *p, size_t *len) {
  FILE *f = fopen(p, "rb"); if (!f) return NULL;
  fseek(f, 0, SEEK_END); const long n = ftell(f); fseek(f, 0, SEEK_SET);
  char *b = malloc((size_t)n + 1); const size_t got = fread(b, 1, (size_t)n, f); fclose(f); b[got] = 0;
  if (len) *len = got;
  return b;
}
/* the first `n` F lines of a digest file, as one string (header lines and the rest are not compared) */
static char *flines(const char *text, unsigned n, unsigned skip) {
  char *out = calloc(1, strlen(text) + 1); unsigned line = 0;   /* skip: a mask of the F lines (bit n-1: the n-th) left out */
  for (const char *l = text; l && *l && line < n;) {
    const char *e = strchr(l, '\n'); const size_t len = e ? (size_t)(e - l) : strlen(l);
    if (l[0] == 'F' && l[1] == ' ') { if (!(line < 32 && (skip >> line & 1u))) { strncat(out, l, len); strcat(out, "\n"); } line++; }
    l = e ? e + 1 : NULL;
  }
  return out;
}
/* the DSP-1 cases run the chip's program: the firmware (not in the repo) is SNESRECOMP_DSP1_ROM or the reference's copy; none: the case is skipped */
static int dsp1_firmware(void) {
  const char *e = getenv("SNESRECOMP_DSP1_ROM");
  if (e && *e) return 1;
  const char *h = getenv("HOME"); char p[512];
  if (!h) return 0;
  snprintf(p, sizeof p, "%s/Projects/smw-hackrecomp/work-refs/firmware/dsp/dsp1b.rom", h);
  FILE *f = fopen(p, "rb"); if (!f) return 0;
  fclose(f); setenv("SNESRECOMP_DSP1_ROM", p, 1); return 1;
}
static void run_case(unsigned i) {
  char rom[512], gold[512], dig[512];
  if (!strncmp(k_cases[i].probe, "dsp1_", 5) && !dsp1_firmware()) { printf("em_case_test: SKIP %s (no DSP-1 firmware: SNESRECOMP_DSP1_ROM)\n", k_cases[i].probe); return; }
  snprintf(rom, sizeof rom, "%s/%s", IH_ROOT, k_cases[i].rom); snprintf(gold, sizeof gold, "%s/%s", IH_ROOT, k_cases[i].golden);
  snprintf(dig, sizeof dig, "%s/em_case_%s.dig", getenv("TMPDIR") && *getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp", k_cases[i].probe);
  size_t rl = 0, gl = 0;
  uint8_t *img = (uint8_t *)slurp(rom, &rl); char *g = slurp(gold, &gl);
  CHECK(img != NULL && rl > 0 && g != NULL && gl > 0);
  if (!img || !g) { free(img); free(g); return; }
  CHECK(gl < 16384);   /* a golden is KBs */
  remove(dig);
  setenv("SNESRECOMP_REF_TRACE", dig, 1);
  char inp[512];
  if (k_cases[i].input) { snprintf(inp, sizeof inp, "%s/%s", IH_ROOT, k_cases[i].input); setenv("SNESRECOMP_REF_INPUT", inp, 1); }
  CoreRunOpts o = { .frames = k_cases[i].fields, .log_head = 0, .model = "bsnes" };
  const int msu = !strncmp(k_cases[i].probe, "msu1_", 5);   /* an MSU-1 case: the data file and the tracks sit beside the probe ROM (probe.msu, probe-<n>.pcm), the chip's stream is compared with golden.msu */
  char msu_base[512];
  if (msu) { snprintf(msu_base, sizeof msu_base, "%s", rom); char *dot = strrchr(msu_base, '.'); if (dot) *dot = 0; o.msu1_base = msu_base; }
  CoreRunResult *r = calloc(1, sizeof *r);
  const RunOpt ro = run_opt(k_cases[i].probe);
  if (!ro.reset_after && !ro.save_after) CHECK(core_run_rom(img, rl, &o, r) == 1 && r->ok);
  else {   /* a session: reset after a field, or a state saved after one field and restored after another */
    CoreRunSession *ss = core_run_open(img, rl, &o, NULL, r);
    Buf st; memset(&st, 0, sizeof st); st.sli.func = buf_func;
    int good = ss != NULL;
    for (unsigned f = 1; good && f <= k_cases[i].fields; f++) {
      good = core_run_field(ss);
      if (good && f == ro.reset_after) good = core_run_soft_reset(ss);
      if (good && f == ro.save_after) { st.sli.loading = false; good = core_run_save_state(ss, &st.sli); }
      if (good && f == ro.load_after) { st.sli.loading = true; st.pos = 0; good = core_run_load_state(ss, &st.sli) && st.pos == st.n; }
    }
    if (ss) core_run_close(ss);
    free(st.p);
    CHECK(good && r->ok);
  }
  unsetenv("SNESRECOMP_REF_TRACE"); unsetenv("SNESRECOMP_REF_INPUT");
  char *ours = slurp(dig, NULL);
  CHECK(ours != NULL);
  if (ours) {
    char *a = flines(g, k_cases[i].fields, ro.skip), *b = flines(ours, k_cases[i].fields, ro.skip);
    unsigned ng = 0; for (const char *p = a; *p; p++) ng += *p == '\n';
    CHECK(ng + __builtin_popcount(ro.skip) == k_cases[i].fields);
    if (strcmp(a, b)) { fprintf(stderr, "FAIL case %s: the run differs from the golden\n--- golden\n%s--- ours\n%s", k_cases[i].probe, a, b); g_fail++; }
    free(a); free(b);
  }
  if (msu) {   /* golden.msu: "m frames=<n> fnv=<hex>", the probe build's stream (the FNV-1a 64 over each frame's float pair) */
    char gm[512], *t; size_t tl = 0;
    snprintf(gm, sizeof gm, "%s", gold); char *sl = strrchr(gm, '/'); if (sl) snprintf(sl + 1, sizeof gm - (size_t)(sl + 1 - gm), "golden.msu");
    t = slurp(gm, &tl);
    CHECK(t != NULL);
    if (t) {
      char want[96]; snprintf(want, sizeof want, "m frames=%llu fnv=%016llx\n", (unsigned long long)r->msu1_frames, (unsigned long long)r->msu1_hash);
      if (strcmp(t, want)) { fprintf(stderr, "FAIL case %s: the MSU-1 stream differs from golden.msu\n--- golden\n%s--- ours\n%s", k_cases[i].probe, t, want); g_fail++; }
      free(t);
    }
  }
  free(ours); free(img); free(g); free(r); remove(dig);
}

int main(void) {
  unsigned seen[NCASES] = { 0 };
  static const EmDevice devs[12] = { EM_DEV_SCPU, EM_DEV_DMA, EM_DEV_REFRESH, EM_DEV_PPU, EM_DEV_APU, EM_DEV_SA1, EM_DEV_PORT, EM_DEV_SFX, EM_DEV_CX4, EM_DEV_DSP1, EM_DEV_SDD1, EM_DEV_MSU1 };
  for (unsigned d = 0; d < 12; d++) {
    const EmModelDev *md = em_model_device(devs[d]);
    for (unsigned i = 0; md && i < md->nrows; i++) {
      const EmRowDef *row = &md->rows[i];
      if (!row->case_probe || !*row->case_probe) continue;
      unsigned c = 0;
      while (c < NCASES && strcmp(k_cases[c].probe, row->case_probe)) c++;
      CHECK(c < NCASES);
      if (c >= NCASES) continue;
      CHECK(row->case_trace && !strcmp(row->case_trace, k_cases[c].golden));
      seen[c]++;
    }
  }
  static const char *const k_structural[] = { "sa1_sync_points", "mosaic_counter", "sa1_cut_read_ahead", "sa1_cut_irq_poll", "sa1_cut_entry", "sa1_dma_line", "sa1_hcr_read", "dma_end_refresh", "scpu_reset", "scpu_state" };   /* cases no row names */
  for (unsigned c = 0; c < NCASES; c++) {
    unsigned st = 0;
    for (unsigned j = 0; j < sizeof k_structural / sizeof k_structural[0]; j++) st += !strcmp(k_cases[c].probe, k_structural[j]);
    CHECK(seen[c] >= 1 || (seen[c] == 0 && st));   /* a case is named by a row; one case may serve rows of one mechanism (gsu_irq_poll: gsu_line_sync, gsu_line_at_poll) */
    run_case(c);
  }
  if (g_fail) { fprintf(stderr, "em_case_test: %d failures\n", g_fail); return 1; }
  printf("em_case_test: ok (%u cases)\n", (unsigned)NCASES);
  return 0;
}
