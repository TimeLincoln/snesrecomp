/* interp harness: per-model checks of the S-CPU on the new core, written from each model's source facts (ih_rules.h), not from the registry.
 *
 *   samples   the interrupt sample points at the boundaries (facts/dma-fpga-sim.md "idleIRQ"): IRQ pending at the last cycle iff due <= start + 0 (bsnes) or
 *             + 4 (fpga); NMI iff due <= start + 0 (bsnes) or - 1 (fpga); taken at this instruction's end with the last cycle a read of PC, else held to the next
 *   halts     a refresh and an HDMA line due at every clock across a mixed instruction stream: the halt lands where the model's check points say (bsnes: every
 *             cycle end and 4 clocks before a read's end; fpga: the refresh at a cycle end, the HDMA 3 clocks after a cycle start; HDMA after one whole further
 *             cycle), cuts the cycle there, and everything after it shifts by the halt's own length
 *   mesence   the MesenCE behavior variant of interp816 (feat/interp-mesence): activates when this build has it (interp816_behavior_mesence.inc on the include
 *             path), else it is skipped with a note. First case: an E-mode 8-bit read-modify-write records its modify cycle as a dummy WRITE of the old value
 *             (the mesence 65816 table: MesenCE IdleOrDummyWrite), for all 28 opcodes, table cycle kinds against the recorded cycles. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ih_fixture.h"
#include "ih_rules.h"
#include "ih_util.h"

static int g_models_fail;

static unsigned entry_class(const Ih *h, unsigned step) { return (ih_point(h, step + 1)->key >> 11) & 7; }
static int is_entry(const Ih *h, unsigned step) { const unsigned c = entry_class(h, step); return c == S65_CLS_IRQ || c == S65_CLS_NMI; }

/* ---- sample points at the boundaries ---- */
static void test_samples(const char *beh, const char *tim) {
  IhCount cnt = { 0, 0 };
  Ih *h = ih_new(beh, tim);
  if (!h) { fprintf(stderr, "FAIL: %s x %s: %s\n", beh, tim, ih_new_error()); g_models_fail++; return; }
  for (unsigned fast = 0; fast < 2; fast++)
    for (unsigned nmi = 0; nmi < 2; nmi++) {
      const unsigned len = fast ? 6 : 8;                   /* the NOP's fetch in bank $80 */
      const int s = (int)len;                              /* start of the NOP's last cycle (its internal cycle) */
      const int off = nmi ? ih_nmi_sample(tim) : ih_irq_sample(tim);
      for (int d = s + off - 6; d <= s + off + 6; d++) {
        if (d < 0) continue;
        ih_reset(h); ih_mem_background(h, IH_BG_FILL, 0xea);
        IhRegs r = ih_regs(h); r.e = false; r.mf = r.xf = true; r.i = false; r.k = 0x80; r.pc = 0x8000; r.sp = 0x1ff; ih_set_regs(h, &r); ih_set_fast(h, (int)fast);
        if (nmi) ih_script_nmi(h, (uint64_t)d, 1); else ih_script_irq(h, (uint64_t)d, 1);
        ih_run(h, 2);
        const int taken = d <= s + off;                    /* the independent rule */
        const IhEntry *e = ih_entries(h);
        IH_EXPECT(&cnt, is_entry(h, 1) == taken, "%s x %s fast=%u %s due %d (last cycle starts %d): entry after the first NOP = %d, expected %d", beh, tim, fast, nmi ? "NMI" : "IRQ", d, s, is_entry(h, 1), taken);
        IH_EXPECT(&cnt, (e[1].type == IH_EV_R) == taken && e[1].length == (taken ? len : 6u), "%s x %s fast=%u %s due %d: last cycle type %u len %llu, expected %s", beh, tim, fast, nmi ? "NMI" : "IRQ", d, e[1].type, (unsigned long long)e[1].length, taken ? "a read of PC" : "an internal cycle");
      }
    }
  ih_report("models samples", beh, tim, &cnt);
  g_models_fail += cnt.departures != 0;
  ih_free(h);
}

/* ---- halts across a mixed stream ---- */
static const uint8_t k_stream[] = {
  0xa9, 0x01,             /* LDA #1 */
  0x8d, 0x00, 0x03,       /* STA $0300 */
  0xee, 0x00, 0x03,       /* INC $0300 (read, internal, write) */
  0xea,                   /* NOP */
  0x18, 0x69, 0x02,       /* CLC ADC #2 */
  0xa5, 0x10,             /* LDA $10 */
  0x48, 0x68,             /* PHA PLA */
  0xd0, 0x01, 0xea,       /* BNE +1 (taken) */
  0xbd, 0x00, 0x20,       /* LDA $2000,X (an I/O-speed read) */
  0x9d, 0x00, 0x7e,       /* STA $7e00,X */
  0x4c, 0x00, 0x80        /* JMP $8000 */
};
static void setup_stream(Ih *h, int fast) {
  ih_reset(h); ih_mem_background(h, IH_BG_FILL, 0x00);
  ih_load(h, 0x808000, k_stream, sizeof k_stream);
  IhRegs r = ih_regs(h); r.e = false; r.mf = r.xf = true; r.k = 0x80; r.pc = 0x8000; r.sp = 0x1ff; r.dp = 0; r.x = 0; ih_set_regs(h, &r); ih_set_fast(h, fast);
}
static void test_halts(const char *beh, const char *tim, int refresh) {
  IhCount cnt = { 0, 0 };
  Ih *h = ih_new(beh, tim);
  if (!h) { fprintf(stderr, "FAIL: %s x %s: %s\n", beh, tim, ih_new_error()); g_models_fail++; return; }
  const unsigned nsteps = 24;
  for (int fast = 0; fast < 2; fast++) {
    setup_stream(h, fast);
    ih_run(h, nsteps);
    const unsigned nb = ih_nentries(h);
    IhEntry *base = malloc(nb * sizeof *base); memcpy(base, ih_entries(h), nb * sizeof *base);
    IhCyc *cy = malloc(nb * sizeof *cy);
    for (unsigned i = 0; i < nb; i++) cy[i] = (IhCyc){ base[i].start, (unsigned)base[i].length, base[i].type == IH_EV_R, base[i].type == IH_EV_W };
    const uint64_t total = base[nb - 1].start + base[nb - 1].length;
    for (uint64_t due = 1; due + 80 < total; due++) {   /* a request is seen by a check STRICTLY after its due time (the sampling flop / step check reads the line as it was before the check); due 0 is the already-pending case at the log start, not a mid-stream landing */
      /* the independent landing rule: the first check point after the due time, then `lag` whole cycles further */
      int land_c = -1, undetermined = 0; uint64_t land_t = 0; unsigned lag = 0;
      for (unsigned c = 0; c < nb && land_c < 0; c++) {
        uint64_t chk[2]; int exact; const unsigned nc = ih_halt_checks(tim, refresh, &cy[c], chk, &lag, &exact);
        for (unsigned q = 0; q < nc; q++) if (chk[q] == due && !exact) undetermined = 1;
        for (unsigned q = 0; q < nc && land_c < 0; q++) if (chk[q] > due) { land_c = (int)c; land_t = chk[q]; }
      }
      if (land_c < 0 || undetermined) continue;
      if (lag) { if ((unsigned)land_c + lag >= nb) continue; land_c += (int)lag; land_t = cy[land_c].start + cy[land_c].len; }
      setup_stream(h, fast);
      ih_script_halt(h, refresh ? IH_HALT_REFRESH : IH_HALT_HDMA_LINE, due, 8);
      ih_run(h, nsteps + 2);
      /* expected entries: the baseline cycles with the halt inserted at land_t, the cycle it cuts split there, the rest shifted by the halt's length */
      const IhEntry *e = ih_entries(h); const unsigned n = ih_nentries(h);
      unsigned hi = n; for (unsigned i = 0; i < n; i++) if (e[i].event) { hi = i; break; }
      if (hi == n) { IH_DEPART(&cnt, "%s x %s %s due %llu fast=%d: no halt entry published (expected landing at %llu)", beh, tim, refresh ? "refresh" : "hdma", (unsigned long long)due, fast, (unsigned long long)land_t); continue; }
      const uint64_t hl = e[hi].length;
      int ok = e[hi].start == land_t && hl > 0 && e[hi].kind == (refresh ? QM_EVENT_HALT_REFRESH : QM_EVENT_HALT_HDMA);
      if (!ok) { IH_DEPART(&cnt, "%s x %s %s due %llu fast=%d: halt entry at %llu kind %u len %llu, expected landing %llu", beh, tim, refresh ? "refresh" : "hdma", (unsigned long long)due, fast, (unsigned long long)e[hi].start, e[hi].kind, (unsigned long long)hl, (unsigned long long)land_t); continue; }
      unsigned xi = 0; int placed = 0;
      for (unsigned c = 0; c < nb && ok; c++) {
        const uint64_t s = cy[c].start, en = s + cy[c].len;
        uint64_t pieces[2][2]; unsigned np = 0;   /* (unshifted start, length) */
        if (land_t > s && land_t < en) { pieces[np][0] = s; pieces[np++][1] = land_t - s; pieces[np][0] = land_t; pieces[np++][1] = en - land_t; }
        else { pieces[np][0] = s; pieces[np++][1] = cy[c].len; }
        for (unsigned q = 0; q < np && ok; q++) {
          if (!placed && pieces[q][0] >= land_t) { if (xi != hi) ok = 0; xi++; placed = 1; }
          const uint64_t want_start = pieces[q][0] + (placed ? hl : 0);
          if (xi >= n || e[xi].event || e[xi].start != want_start || e[xi].length != pieces[q][1] || e[xi].addr != base[c].addr || e[xi].type != base[c].type) ok = 0;
          xi++;
        }
        if (!ok) IH_DEPART(&cnt, "%s x %s %s due %llu fast=%d: cycle %u after the halt is not the baseline cycle shifted by %llu", beh, tim, refresh ? "refresh" : "hdma", (unsigned long long)due, fast, c, (unsigned long long)hl);
      }
      if (ok) ih_check_ok(&cnt);
    }
    free(base); free(cy);
  }
  ih_report(refresh ? "models halts (refresh)" : "models halts (hdma)", beh, tim, &cnt);
  g_models_fail += cnt.departures != 0;
  ih_free(h);
}

/* ---- mesence placeholder ---- */
static const uint8_t k_rmw8[] = { 0x04, 0x06, 0x0c, 0x0e, 0x14, 0x16, 0x1c, 0x1e, 0x26, 0x2e, 0x36, 0x3e, 0x46, 0x4e, 0x56, 0x5e, 0x66, 0x6e, 0x76, 0x7e,
                                  0xc6, 0xce, 0xd6, 0xde, 0xe6, 0xee, 0xf6, 0xfe };
static void test_mesence(void) {
  if (!ih_have_mesence_behavior()) {
    printf("interp harness models mesence: SKIPPED (not a failure): this build's interp816 has no mesence behavior variant (interp816_behavior_mesence.inc absent: "
           "feat/interp-mesence is not merged). Activates by itself when the file is on the include path.\n");
    return;
  }
  IhCount cnt = { 0, 0 };
  Ih *h = ih_new("mesence", "mesence");
  if (!h) { fprintf(stderr, "FAIL: mesence x mesence: %s\n", ih_new_error()); g_models_fail++; return; }
  const ShapeModel *mm = shape_model_find("mesence");
  const Shape65Table *tab = shape65_for_pair(mm, mm);
  unsigned with_dummy = 0;
  for (unsigned i = 0; i < sizeof k_rmw8; i++)
    for (unsigned fast = 0; fast < 2; fast++) {
      const uint8_t op = k_rmw8[i];
      ih_reset(h); ih_mem_background(h, IH_BG_HASH, 0x77 + i);
      IhRegs r = ih_regs(h); r.e = true; r.mf = r.xf = true; r.k = 0x80; r.pc = 0x8100; r.sp = 0x1f0; r.dp = 0x1200; r.x = 0x10; r.db = 0x7e; r.a = 0x5a; ih_set_regs(h, &r); ih_set_fast(h, (int)fast);
      const uint8_t code[3] = { op, 0x24, 0x31 }; ih_load(h, 0x808100, code, 3);
      if (!ih_step(h)) { IH_DEPART(&cnt, "mesence E RMW %02x: core failure: %s", op, ih_error(h)); continue; }
      const IhPoint *pt = ih_point(h, 1);
      const S65Shape *sh = shape65_lookup(tab, S65_KEY(op, 0, S65_CLS_INSN, 0), pt->extras);
      if (!sh || sh->sh.n != pt->nentries) { IH_DEPART(&cnt, "mesence E RMW %02x: table entry has %u cycles, recorded %u", op, sh ? sh->sh.n : 0, pt->nentries); continue; }
      const IhEntry *e = ih_entries(h); const IhBus *bus = ih_bus(h);
      unsigned bi = 0, dummy_at = ~0u;
      for (unsigned c = 0; c < sh->sh.n; c++) {
        const unsigned k = sh->sh.c[c].kind;
        const uint8_t want = k == AOT_CY_INTERNAL ? IH_EV_I : (k == AOT_CY_DATA_WRITE || k == AOT_CY_STACK_WRITE) ? IH_EV_W : IH_EV_R;
        IH_EXPECT(&cnt, e[c].type == want, "mesence E RMW %02x: cycle %u table kind %u wants type %u, recorded %u", op, c, k, want, e[c].type);
        if (k == AOT_CY_DATA_WRITE && sh->sh.c[c].idx == S65_DUMMY_IDX) dummy_at = c;
        if (e[c].type != IH_EV_I) bi++;
      }
      (void)bi;
      if (dummy_at == ~0u) { IH_DEPART(&cnt, "mesence E RMW %02x: the table has no dummy write cycle", op); continue; }
      with_dummy++;
      /* the dummy write: the old value, at the address just read, 8 clocks in WRAM/slow ROM terms (the data bank is $7e) */
      unsigned wb = 0, rb = 0, seen = 0; for (unsigned c = 0; c < dummy_at; c++) if (e[c].type != IH_EV_I) { seen++; if (e[c].type == IH_EV_R) rb = seen - 1; }
      wb = seen;
      IH_EXPECT(&cnt, e[dummy_at].type == IH_EV_W && e[dummy_at].addr == bus[rb].addr && bus[wb].type == IH_EV_W && bus[wb].value == bus[rb].value && e[dummy_at].length == ih_bus_clocks(e[dummy_at].addr, (int)fast),
                "mesence E RMW %02x: the modify cycle is type %u adr %06x len %llu (read %06x=%02x); want a write of the old value, %u clocks", op, e[dummy_at].type, e[dummy_at].addr, (unsigned long long)e[dummy_at].length, bus[rb].addr, bus[rb].value, ih_bus_clocks(e[dummy_at].addr, (int)fast));
    }
  IH_EXPECT(&cnt, with_dummy == 2 * sizeof k_rmw8, "mesence E RMW: %u of %zu cases had a dummy write cycle in the table", with_dummy, 2 * sizeof k_rmw8);
  ih_report("models mesence (E-mode 8-bit RMW dummy write, 28 opcodes)", "mesence", "mesence", &cnt);
  g_models_fail += cnt.departures != 0;
  ih_free(h);
}

int main(void) {
  static const char *const pairs[][2] = { { "bsnes", "bsnes" }, { "fpga", "fpga" }, { "bsnes", "fpga" }, { "fpga", "bsnes" } };
  for (unsigned i = 0; i < sizeof pairs / sizeof *pairs; i++) {
    test_samples(pairs[i][0], pairs[i][1]);
    test_halts(pairs[i][0], pairs[i][1], 1);
    test_halts(pairs[i][0], pairs[i][1], 0);
  }
  test_mesence();
  printf("interp harness models: %lu checks, %lu departures\n", ih_total.checks, ih_total.departures);
  return g_models_fail || ih_total.departures ? 1 : 0;
}
