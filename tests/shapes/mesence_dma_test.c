/* The mesence S-CPU DMA, HDMA, refresh, halt, PPU-counter and event tables against an independent simulation of MesenCE's mechanism (behavior only; the cites are MesenCE files in the table comments):
 *   (A) formulas: the stand-alone halt (align 8 - (clock & 7), set-up 8, channels, bytes, tail `speed - counter % speed`), the HDMA work, the nested charge;
 *   (B) landing: ProcessPendingTransfers calls (SnesDmaController.cpp:380-417) simulated through a unit with the start delay; a refresh at its own clock;
 *   (C) fields of the halt rows, the PPU counter columns, the auto-joypad and IRQ rows;
 *   (D) hash pins and the differences from bsnes, each labeled behavior or timing. */
#include "snes/shapes/dma_shape.h"
#include "snes/shapes/halt_shapes.h"
#include "snes/shapes/scpu_timing.h"
#include "snes/shape_model.h"
#include "snes/shapes/device_shapes.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef MESENCE_DMA_HASH
#define MESENCE_DMA_HASH 0x11f11473f57ada9cull
#define MESENCE_HALT_HASH 0xcc3517174836e2a7ull
#endif
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); } } while (0)
static uint64_t rng = 0x243f6a8885a308d3ull;
static uint32_t rnd(uint32_t n) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)((rng >> 11) % n); }
#define M SHAPE_REF_MESENCE
static const DmaShape *D(uint8_t kind) { unsigned n; const DmaShape *t = scpu_dma_shapes_ruled(M, &n); return dma_shape_find(t, n, kind); }
static const HaltShape *H(HaltRole r) { unsigned n; const HaltShape *t = scpu_halt_shapes(M, &n); return halt_shape_find(t, n, r); }

/* ---- the simulation: a general DMA as MesenCE runs it. Time is relative to the unit's first clock. */
typedef struct { unsigned nch; uint32_t bytes[8]; unsigned align, tail; } Unit;
static uint64_t ends(const Unit *u, uint64_t *calls, unsigned *ncalls, uint64_t *slots_end) {
  uint64_t t = u->align + 8; unsigned n = 0;
  calls[n++] = t;                                            /* ProcessPendingTransfers after the set-up's IncMasterClock8 (:380 area, DMA branch) */
  for (unsigned c = 0; c < u->nch; c++) {
    t += 8; calls[n++] = t;                                  /* RunDma: IncMasterClock8, ProcessPendingTransfers (:80-83) */
    for (uint32_t b = 0; b < u->bytes[c]; b++) { t += 8; calls[n++] = t; }   /* per byte (:87-103) */
  }
  *ncalls = n; *slots_end = t; return t + u->tail;
}
/* An HDMA request fired by the step reaching clock p: _hdmaPending + _dmaStartDelay (BeginHdmaTransfer, :364-371). */
static uint64_t sim_hdma(const Unit *u, int64_t p) {
  uint64_t calls[96]; unsigned n; uint64_t se; ends(u, calls, &n, &se);
  int pending = 0, delay = 0;
  for (unsigned i = 0; i < n; i++) {
    if (p <= (int64_t)calls[i] && !pending) { pending = 1; delay = 1; }
    if (pending && delay) delay = 0;                          /* ProcessPendingTransfers: the first call after the request only clears the delay (:392-395) */
    else if (pending) return calls[i];                        /* the HDMA runs (:397-399) */
  }
  return UINT64_MAX;
}
static void layout(const DmaShape *s, const Unit *u, DmaLayout *L) { dma_shape_layout_general(s, u->align, u->nch, u->bytes, u->tail, L); }

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  const DmaShape *g = D(QM_UNIT_DMA_GENERAL), *h = D(QM_UNIT_DMA_HDMA), *gb, *hb;
  { unsigned n; const DmaShape *b = scpu_dma_shapes_ruled(SHAPE_REF_BSNES, &n); gb = dma_shape_find(b, n, QM_UNIT_DMA_GENERAL); hb = dma_shape_find(b, n, QM_UNIT_DMA_HDMA); }
  CHECK(g && h && gb && hb && g != gb, "tables");
  if (!g || !h) return 1;

  /* (A) formulas ------------------------------------------------------------------------------------------------------------------------ */
  for (unsigned it = 0; it < 5000; it++) {
    const uint64_t start = rnd(4096) * 2u; const unsigned sp[3] = { 6, 8, 12 }, speed = sp[rnd(3)];
    const unsigned nch = 1 + rnd(8); uint32_t bytes[8]; for (unsigned c = 0; c < nch; c++) bytes[c] = 1 + rnd(40);
    const uint64_t body = dma_shape_body_clocks(g, nch, bytes);
    uint64_t counter = 8 - (start & 7); counter += 8; for (unsigned c = 0; c < nch; c++) counter += 8 + 8ull * bytes[c];   /* :210-214, :373, :74-107 */
    const uint64_t tail = speed - counter % speed;                                                                          /* :217-222 */
    CHECK(dma_shape_halt_clocks(g, start, body, speed, NULL, NULL) == counter + tail, "halt: start %llu speed %u", (unsigned long long)start, speed);
    /* a nested HDMA: no align, 8 + work counted, no tail (:258-263) */
    const uint64_t work = 8ull * (1 + rnd(12)); uint64_t counted;
    const uint64_t nt = dma_shape_nested_clocks(h, start, work, &counted);
    CHECK(nt == 8 + work && counted == 8 + work, "nested HDMA charge %llu counted %llu", (unsigned long long)nt, (unsigned long long)counted);
    const uint64_t tot = dma_shape_halt_clocks_nested(g, start, body, speed, nt, counted, NULL, NULL);
    const uint64_t c2 = counter + 8 + work; CHECK(tot == c2 + (speed - c2 % speed), "host with a nested HDMA");
    /* a stand-alone HDMA (needSync true): align + 8 + work + tail */
    const uint64_t hs = dma_shape_halt_clocks(h, start, work, speed, NULL, NULL);
    const uint64_t hc = (8 - (start & 7)) + 8 + work; CHECK(hs == hc + (speed - hc % speed), "stand-alone HDMA");
  }
  CHECK(g->refresh_in_resume_rounding == 0 && h->refresh_in_resume_rounding == 0, "a refresh stall is not in the counter (IncMasterClock40 does not touch _dmaClockCounter)");
  CHECK(dma_shape_hdma_line_work(h, 0, 0, 1, 1, 0, 0) == 16 && dma_shape_hdma_line_work(h, 3, 0, 1, 1, 0, 0) == 40 && dma_shape_hdma_line_work(h, 0, 1, 1, 1, 0, 0) == 8 + 8 + 16,
        "HDMA line work: counter 8, 8 per byte, 16 for a new indirect address (:249-350)");
  CHECK(dma_shape_hdma_line_work(h, 0, 1, 0, 1, 1, 0) == 8 + 8 * 1 && dma_shape_hdma_line_work(h, 0, 1, 0, 1, 1, 1) == 8 + 8 * 2,
        "terminated indirect counter: alone one read (the oddity :310-319), with a later channel two");
  /* gap 6: at INIT (InitHdmaChannels :109-178) a terminated indirect counter reads the counter and ONE byte (:152-156) whether or not a later channel is live; bsnes/fpga: two when one is */
  CHECK(dma_shape_hdma_init_work(h, 1, 1, 0) == 16 && dma_shape_hdma_init_work(h, 1, 1, 1) == 16, "mesence INIT: terminated indirect counter always one read (counter + 1 byte), later channel or not");
  CHECK(dma_shape_hdma_init_work(h, 1, 0, 1) == 8 + 16 && dma_shape_hdma_init_work(h, 0, 0, 0) == 8, "mesence INIT: a live indirect counter loads 16 clocks of address, a direct one nothing");
  CHECK(h->init_terminated_reads_later == 1 && hb->init_terminated_reads_later == 2 && h->terminated_reads_later == 2, "init_terminated_reads_later: mesence 1, bsnes 2 (explicit); the line value stays 2");
  CHECK(dma_shape_hdma_init_work(hb, 1, 1, 1) == 8 + 8 * 2 && dma_shape_hdma_init_work(hb, 1, 1, 0) == 8 + 8, "bsnes INIT: two reads with a later channel, one alone");
  { unsigned nf; const DmaShape *fp = scpu_dma_shapes(SHAPE_REF_FPGA, &nf); const DmaShape *fh = dma_shape_find(fp, nf, QM_UNIT_DMA_HDMA);
    CHECK(fh && fh->init_terminated_reads_later == 2 && dma_shape_hdma_init_work(fh, 1, 1, 1) == 8 + 16, "fpga INIT: two (explicit)"); }

  /* (B) landing ------------------------------------------------------------------------------------------------------------------------ */
  for (unsigned it = 0; it < 3000; it++) {
    Unit u; u.nch = 1 + rnd(3); for (unsigned c = 0; c < u.nch; c++) u.bytes[c] = 1 + rnd(5);
    u.align = 2 + 2 * rnd(4); const unsigned sp[3] = { 6, 8, 12 }; u.tail = sp[rnd(3)] - rnd(3) * 2 + 2;
    DmaLayout L; layout(g, &u, &L);
    uint64_t calls[96], se; unsigned nc; const uint64_t end = ends(&u, calls, &nc, &se);
    for (int64_t p = 0; p <= (int64_t)end; p++) {
      const uint64_t want = sim_hdma(&u, p), got = dma_shape_land(g, &L, p, QM_EVENT_HALT_HDMA);
      CHECK(want == got, "HDMA request at %lld (align %u nch %u bytes %u): sim %llu table %llu", (long long)p, u.align, u.nch, u.bytes[0], (unsigned long long)want, (unsigned long long)got);
      if (p % 2 == 0) { const uint64_t r = dma_shape_land(g, &L, p, QM_EVENT_HALT_REFRESH); CHECK(r == (uint64_t)p, "refresh at %lld lands at its own clock, got %llu", (long long)p, (unsigned long long)r); }
    }
    /* an HDMA unit: a refresh lands at its own clock too, an HDMA does not cut an HDMA */
    DmaLayout H2; dma_shape_layout_hdma(h, u.align, 8u * (1 + rnd(6)), 0, &H2);
    const int64_t q = 2 * (int64_t)rnd(20);
    CHECK(dma_shape_land(h, &H2, q, QM_EVENT_HALT_HDMA) == UINT64_MAX, "an HDMA does not cut an HDMA");
    uint64_t span = H2.align + H2.setup; for (unsigned i = 0; i < H2.nruns; i++) span += H2.run[i].clocks;
    CHECK(q > (int64_t)span || dma_shape_land(h, &H2, q, QM_EVENT_HALT_REFRESH) == (uint64_t)q, "refresh inside an HDMA at its clock");
  }
  CHECK(g->native.same_edge.defined && h->native.same_edge.defined, "same-edge rows");

  /* (B2) an HDMA with a pending general DMA (gap 5). MesenCE is NOT stand-alone there: the $420B write sets DmaActive when it executes (SnesDmaController.cpp:422-426), so an HDMA that runs after it has
   * needSync = !HasActiveDmaChannel() false (:258-263): no alignment, no tail (the nested charge). One delay flag (_dmaStartDelay) is armed by BOTH requests (BeginHdmaTransfer :364-371 and the write :430-433), a
   * call that finds it up only clears it, and each call serves ONE of them, the HDMA first (:380-417): the DMA follows the HDMA by a whole CPU cycle, and a request arriving while the delay is up costs
   * another cycle. The transcription below is the call loop alone (own flags, no table). */
  CHECK(g->native.same_edge.shared_delay == 1 && h->native.same_edge.shared_delay == 0, "shared start delay on the host");
  {
    const DmaShape *gb2 = dma_shape_find(scpu_dma_shapes_ruled(SHAPE_REF_BSNES, &(unsigned){0}), 2, QM_UNIT_DMA_GENERAL);
    CHECK(gb2 && !gb2->native.same_edge.shared_delay, "bsnes has no shared delay (HDMA first, then the DMA at the same edge)");
    unsigned both = 0, nested = 0, alone = 0;
    for (unsigned it = 0; it < 6000; it++) {
      uint64_t st[12]; const unsigned n = 8 + rnd(4); uint64_t t = 0; const unsigned lens[3] = { 6, 8, 12 };
      for (unsigned i = 0; i < n; i++) { st[i] = t; t += lens[rnd(3)]; }
      const unsigned w = 1 + rnd(4);                                    /* the $420B write's cycle */
      const int64_t dset = (int64_t)st[w + 1], fire = (int64_t)rnd((unsigned)st[n - 1]) ;
      /* the transcription */
      int hp = 0, dp = 0, delay = 0, hd = 0, dd = 0, act = 0; uint64_t hat = UINT64_MAX, dat = UINT64_MAX; int hn = 0;
      for (unsigned i = 0; i < n; i++) {
        if (!hd && !hp && fire <= (int64_t)st[i]) { hp = 1; delay = 1; }                 /* BeginHdmaTransfer */
        if (!dd && !dp && dset <= (int64_t)st[i]) { dp = 1; act = 1; delay = 1; }        /* Write($420B): DmaActive, _dmaPending, _dmaStartDelay */
        if (delay) { delay = 0; continue; }                                              /* ProcessPendingTransfers :386-389 */
        if (hp) { hp = 0; hd = 1; hat = st[i]; hn = act; continue; }                     /* :391-393 */
        if (dp) { dp = 0; dd = 1; dat = st[i]; }                                         /* :395 */
      }
      uint64_t ha, da; int tn;
      const int ok = dma_shape_shared_start(g, st, n, fire, dset, &ha, &da, &tn);
      CHECK(ok && ha == hat && da == dat && (ha == UINT64_MAX || tn == hn), "shared start: fire %lld write end %lld: sim hdma %llu dma %llu nested %d, table %llu %llu %d", (long long)fire, (long long)dset,
            (unsigned long long)hat, (unsigned long long)dat, hn, (unsigned long long)ha, (unsigned long long)da, tn);
      if (hat != UINT64_MAX && dat != UINT64_MAX) { both++; if (hn) nested++; else alone++; CHECK(hat != dat, "one request per call: never the same start"); }
      CHECK(!dma_shape_shared_start(gb2, st, n, fire, dset, &ha, &da, &tn), "bsnes: no shared delay");
    }
    CHECK(both > 100 && nested > 100 && alone > 100, "the cases are exercised: both %u nested %u stand-alone %u", both, nested, alone);
    /* a nested HDMA ahead of the DMA (the shared edge): its charge has no align step, and the DMA realigns from where the HDMA left the clock (SyncStartDma resets the counter) */
    for (unsigned it = 0; it < 2000; it++) {
      const uint64_t start = rnd(4096) * 2u, work = 8ull * (1 + rnd(12)), body = 8ull * (1 + rnd(30)); const unsigned sp = 8;
      const uint64_t t1 = 8 + work, d0 = start + t1, align = 8 - (d0 & 7), cnt = align + 8 + body, want = t1 + cnt + (sp - cnt % sp);
      CHECK(dma_shape_same_edge_halt(h, work, g, start, body, sp) == want, "shared edge total, nested HDMA then a realigned DMA");
    }
  }

  /* (C) fields -------------------------------------------------------------------------------------------------------------------------- */
  const HaltShape *r = H(HALT_ROLE_REFRESH), *in = H(HALT_ROLE_HDMA_INIT), *ln = H(HALT_ROLE_HDMA_LINE), *dm = H(HALT_ROLE_DMA_START);
  CHECK(r && in && ln && dm, "four halt rows");
  if (r && in && ln && dm) {
    CHECK(r->length_clocks == 40 && r->pos_base == 538 && r->pos_align_mask == 7 && r->pos_align_sign == -1, "refresh 40 clocks at 538 - (clock & 7) (SnesMemoryManager.cpp:233-253)");
    CHECK(in->pos_base == 12 && in->pos_align_mask == 7 && in->pos_align_sign == 1 && in->on_line_first == 0, "HDMA init at line 0, 12 + (clock & 7) (:252-256)");
    CHECK(ln->pos_base == 1104 && ln->every_line, "HDMA line at 276 * 4 (:236-242)");
    CHECK(r->native_seen_read_lead == 0 && in->native_seen_read_lead == 0 && ln->native_seen_read_lead == 0 && dm->native_seen_read_lead == 0, "requests are seen at cycle starts, no 4-clock lead");
    CHECK(r->native_publish_rule == HALT_PUBLISH_AT_POINT && ln->native_publish_rule == HALT_PUBLISH_CYCLE_END && in->native_publish_rule == HALT_PUBLISH_CYCLE_END, "refresh at its point, HDMA at a cycle end");
    CHECK(in->init_event_cycles == 2 && in->init_event_cycle_clocks == 6, "an init event delays a pending DMA start (BeginHdmaInit sets _dmaStartDelay)");
    CHECK(r->line_clocks == 1364 && r->short_line_clocks == 1360 && r->short_line_v == 240, "line 1364, 1360 on line 240 of the odd frame (SnesPpu.cpp:409)");
    CHECK(halt_shape_native_field_lines(r, 0, 0) == 262 && halt_shape_native_field_lines(r, 1, 0) == 262 && halt_shape_native_field_lines(r, 0, 1) == 263 && halt_shape_native_field_lines(r, 1, 1) == 262, "262 lines, 263 on the interlaced field 0 (SnesPpu.cpp:558-574)");
    CHECK(halt_shape_native_line_clocks(r, 240, 1, 0) == 1360 && halt_shape_native_line_clocks(r, 240, 0, 0) == 1364 && halt_shape_native_line_clocks(r, 240, 1, 1) == 1364 && halt_shape_native_line_clocks(r, 239, 1, 0) == 1364, "short line only on 240, odd frame, non-interlace");
    CHECK(halt_shape_vdisp(r, 0) == 225 && halt_shape_vdisp(r, 1) == 240 && !r->native.vdisp_live, "vdisp 225/240, latched (SnesPpu.cpp:412-421,587)");
    /* gap 8: which value of $2133.2 decides the first V-blank line. MesenCE: UpdateNmiScanline runs when line 0 ends (SnesPpu.cpp:412-421, 587): _vblankStartScanline = OverscanMode then, for the whole
     * field; a write later in the field changes nothing until the next line 0. bsnes: the register as last written (live). */
    { unsigned nb; const HaltShape *bs = halt_shape_find(scpu_halt_shapes(SHAPE_REF_BSNES, &nb), nb, HALT_ROLE_REFRESH);
      for (unsigned it = 0; it < 4000; it++) {
        const int at_line0_end = (int)rnd(2), at_vdisp_start = (int)rnd(2), live = (int)rnd(2);
        const uint32_t sim = at_line0_end ? 240 : 225;                                             /* the transcription: the latch at the end of line 0 */
        CHECK(halt_shape_vdisp_for(r, live, at_line0_end, at_vdisp_start) == sim, "mesence vdisp: line-0 latch %d live %d start %d", at_line0_end, live, at_vdisp_start);
        CHECK(halt_shape_vdisp_for(bs, live, at_line0_end, at_vdisp_start) == (live ? 240u : 225u), "bsnes vdisp follows the register as written");
      }
      CHECK(r->native.vdisp_latch_line0 == 1 && bs->native.vdisp_latch_line0 == 0, "vdisp_latch_line0: mesence 1, bsnes 0"); }
    CHECK(halt_shape_hdma_line_on(ln, 224, 0, 1) && !halt_shape_hdma_line_on(ln, 225, 0, 1) && !halt_shape_hdma_line_on(ln, 100, 0, 0), "HDMA line: before vblank and only with an active channel (:235-242, SnesDmaController.cpp:364-371)");
    CHECK(halt_shape_hdma_init_on(in, 0, 1) && !halt_shape_hdma_init_on(in, 0, 0) && !halt_shape_hdma_init_on(in, 1, 1), "HDMA init: line 0 with a channel enabled");
  }

  /* the registry: the S-CPU's mesence set carries the DMA and halt tables, marked experimental */
  device_shape_registry_clear();
  CHECK(scpu_dma_shapes_register() == 0 && scpu_halt_shapes_register() == 0, "registration");
  CHECK(device_shape_find("scpu", M, QM_SHAPE_DMA) && device_shape_find("scpu", M, QM_SHAPE_HALT) && device_shape_experimental("scpu", M) && !device_shape_experimental("scpu", SHAPE_REF_BSNES), "mesence set registered and marked experimental");

  /* (D) pins and the bsnes census: the halt/DMA native columns that differ from bsnes, each TIMING (no access-sequence differences in DMA) */
  const uint64_t hd = scpu_dma_shapes_hash(M), hh = scpu_halt_shapes_hash(M);
  printf("mesence S-CPU DMA hash %016llx halt hash %016llx\n", (unsigned long long)hd, (unsigned long long)hh);
  CHECK(hd == MESENCE_DMA_HASH && hh == MESENCE_HALT_HASH, "pinned dma %016llx halt %016llx", (unsigned long long)MESENCE_DMA_HASH, (unsigned long long)MESENCE_HALT_HASH);
  CHECK(hd != scpu_dma_shapes_hash(SHAPE_REF_BSNES) && hh != scpu_halt_shapes_hash(SHAPE_REF_BSNES), "mesence tables differ from bsnes");
  if (fails) return 1;
  puts("mesence_dma_test: PASS");
  return 0;
}
