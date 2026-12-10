/* The mesence S-CPU event and unit rows against transcriptions of MesenCE's InternalRegisters::ProcessIrqCounters / UpdateIrqLevel (InternalRegisters.h:89-170, SnesMemoryManager.cpp:215-221), the $4212 read
 * (InternalRegisters.cpp:263), AluMulDiv::Run/Write (AluMulDiv.cpp) and the auto-joypad step table (InternalRegisters.cpp:53-150). Behavior only; the transcription is minimal and independent of the tables.
 * Also (gaps 7, 8): HTIME 0, V = 0, HTIME 337-339 (the short line, the last line) and the $4210/$4211 read exceptions against a whole-field simulation of the same counters. Pin: the hash of the mesence event and unit tables. */
#include "snes/shapes/scpu_timing.h"
#include "snes/shapes/device_shapes.h"
#include "snes/shape_model.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef MESENCE_EV_HASH
#define MESENCE_EV_HASH 0xc472ed400e92c940ull   /* + SCPU_E_LINE_RENDER (bus-wrapper ruling 1); + SCPU_E_AUTOJOY_SAMPLE */
#define MESENCE_UN_HASH 0xd04eb55da2cfa559ull
#endif
static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 40) { fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); } } } while (0)
#define M SHAPE_REF_MESENCE

/* ---- ProcessIrqCounters at hClock = 2 mod 4 (Exec: (hClock & 3) == 0 runs the PPU, else if (hClock & 2) the IRQ counters). One line, H and V IRQ enable per case. */
typedef struct { int enH, enV; unsigned hTimer, vTimer, hCounter, vCounter; int level, needIrq, irqFlag, cpuSrc, nmiFlag; } Irq;
static void update_level(Irq *s, unsigned hClock) {
  const int lvl = (!s->enH || s->hTimer == s->hCounter) && (!s->enV || s->vTimer == s->vCounter);
  if (!s->level && lvl) s->needIrq = (s->enH && hClock == 6) ? 3 : 2;
  s->level = lvl;
}
static void process_irq(Irq *s, unsigned hClock, int scanline, int nmiScanline) {
  if (s->needIrq > 0) {
    s->needIrq--;
    if (s->needIrq == 1) s->irqFlag = 1;
    else if (s->needIrq == 0) s->cpuSrc = s->irqFlag;
  }
  if (hClock > 10) s->hCounter++;
  else if (hClock == 10) s->hCounter = 0;
  else if (hClock == 6) { s->hCounter = 0; if (scanline > 0) s->vCounter++; }
  else if (hClock == 2) { s->hCounter++; if (scanline == nmiScanline) s->nmiFlag = 1; else if (scanline == 0) { s->nmiFlag = 0; s->vCounter = 0; } }
  update_level(s, hClock);
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_COST_MODEL"); unsetenv("SNESRECOMP_EXEC_MODEL");
  const DevTable *ev = scpu_event_table_model(M), *un = scpu_unit_table_model(M), *evb = scpu_event_table_model(SHAPE_REF_BSNES);
  const DevEntry *tgt = dev_entry(ev, SCPU_E_IRQ_TARGET_H), *vo = dev_entry(ev, SCPU_E_IRQ_TARGET_VONLY), *ln = dev_entry(ev, SCPU_E_IRQ_LINE), *sn = dev_entry(ev, SCPU_E_IRQ_SEEN);

  /* IRQ: H match for every HTIME 1..338, then V-only for several lines */
  for (unsigned H = 1; H <= 336; H++) {   /* 337 and 338: the flag and the CPU line fall in the next line (time is linear across the wrap; not simulated) */
    Irq s; memset(&s, 0, sizeof s); s.enH = 1; s.hTimer = H; s.hCounter = 339; s.vCounter = 99;
    int match = -1, flag = -1, src = -1;
    for (unsigned h = 2; h < 1364; h += 4 /* only the 2 mod 4 calls */) {
      const int lvl0 = s.level; process_irq(&s, h, 100, 225);
      if (!lvl0 && s.level && match < 0) match = (int)h;
      if (s.irqFlag && flag < 0) flag = (int)h;
      if (s.cpuSrc && src < 0) src = (int)h;
      if (h % 4 == 2 && h + 4 > 1363) break;
    }
    CHECK(match == (int)(tgt->due + H * tgt->period), "H %u: match %d table %u", H, match, tgt->due + H * tgt->period);
    CHECK(flag - match == ln->due && src - match == sn->due, "H %u: flag +%d (table %d), cpu +%d (table %d)", H, flag - match, ln->due, src - match, sn->due);
  }
  for (unsigned V = 1; V < 262; V += 7) {
    Irq s; memset(&s, 0, sizeof s); s.enV = 1; s.vTimer = V; s.hCounter = 339; s.vCounter = V - 1;
    int match = -1, flag = -1, src = -1;
    for (unsigned h = 2; h < 1364; h += 4) {
      const int lvl0 = s.level; process_irq(&s, h, (int)V, 225);
      if (!lvl0 && s.level && match < 0) match = (int)h;
      if (s.irqFlag && flag < 0) flag = (int)h;
      if (s.cpuSrc && src < 0) src = (int)h;
    }
    CHECK(match == vo->due && flag - match == ln->due && src - match == sn->due, "V %u: match %d flag +%d cpu +%d (table %d, %d, %d)", V, match, flag - match, src - match, vo->due, ln->due, sn->due);
  }
  /* the NMI flag: set at hClock 2 of the NMI line, cleared at 2 of line 0 */
  { Irq s; memset(&s, 0, sizeof s); int set = -1; for (unsigned h = 2; h < 1364 && set < 0; h += 4) { process_irq(&s, h, 225, 225); if (s.nmiFlag) set = (int)h; }
    CHECK(set == dev_entry(ev, SCPU_E_RDNMI_SET)->due && set == dev_entry(ev, SCPU_E_NMI_LINE)->due - 4 && dev_entry(ev, SCPU_E_RDNMI_CLEAR_FIELD)->due == 2, "NMI flag at clock %d", set); }
  CHECK(dev_entry(ev, SCPU_E_NMI_LINE)->due == 6 && dev_entry(ev, SCPU_E_NMI_SEEN)->due == 6, "SetNmiFlag(1) at 6 (InternalRegisters.h:147-149)");

  /* $4212 bit 6: set when hClock < 4 or hClock > 1096 (even clocks) */
  for (unsigned h = 0; h < 1364; h += 2) {
    const int want = !(h >= 4 && h <= 274 * 4);
    const int got = (int)h >= dev_entry(ev, SCPU_E_HBLANK_ON)->due || (int)h < dev_entry(ev, SCPU_E_HBLANK_OFF)->due;
    CHECK(want == got, "hblank at %u", h);
  }
  /* auto-joypad: busy from step 1 to step 34 = 33 x 128 from the first multiple of 256 at or after vblank + 130 */
  for (uint64_t vbl = 100000; vbl < 100000 + 512; vbl += 2) {
    const uint64_t rangeStart = vbl + 130, start = rangeStart + ((rangeStart & 0xFF) ? (256 - (rangeStart & 0xFF)) : 0) - 128;
    const uint64_t busy0 = start + 128, busy1 = start + 34 * 128;
    const DevEntry *e = dev_entry(ev, SCPU_E_AUTOJOY_BUSY);
    const uint64_t from = vbl + (uint64_t)e->due, t = from + (e->phase + e->period - from % e->period) % e->period;
    CHECK(t == busy0 && t + e->length == busy1, "auto-joypad at vbl %llu: sim %llu..%llu table %llu+%u", (unsigned long long)vbl, (unsigned long long)busy0, (unsigned long long)busy1, (unsigned long long)t, e->length);
  }
  { const DevEntry *u = dev_entry(un, SCPU_U_AUTOJOY_READ); CHECK(u->length == 4224 && u->count == 17 && u->edges[0].offset == 0 && u->edges[1].offset == 384 && u->edges[16].offset == 4224, "joy edges");
    for (unsigned i = 1; i < 17; i++) CHECK(u->edges[i].offset == 128u * (3u + 2u * (i - 1u)), "joy shift %u at %u", i, u->edges[i].offset); }

  /* ALU: AluMulDiv::Run / Write transcribed (counters only); a write at CPU cycle w, a read at cycle w + k */
  for (int divide = 0; divide < 2; divide++) {
    const DevEntry *u = dev_entry(un, divide ? SCPU_U_DIV : SCPU_U_MUL);
    for (unsigned k = 1; k <= 20; k++) {
      uint64_t prev = 1000, counter = 0; const uint64_t w = 1000;
      /* Write($4203/$4206): Run(true) at w - 1, blockWrite = counter > 0, Run(false) at w, then start (AluMulDiv.cpp:76-107) */
      prev = w - 1; prev = w; counter = divide ? 16 : 8;
      /* Read: Run(true): cycles to run = (w + k - 1) - prev */
      uint64_t torun = (w + k - 1) - prev, c = counter; while (torun-- && c) c--;
      const unsigned steps = (unsigned)((divide ? 16 : 8) - c);
      const int due = u->due, cnt = (int)u->count, kk = (int)k;
      const int want = kk + 1 > due ? (kk + 1 - due > cnt ? cnt : kk + 1 - due) : 0;
      CHECK((int)steps == want, "%s read at +%u: sim %u steps table %d", divide ? "div" : "mul", k, steps, want);
    }
    CHECK(u->length == u->count + 1 && u->edges[0].offset == 6u * (unsigned)u->due, "%s unit length/edges", divide ? "div" : "mul");
  }
  CHECK(dev_entry(un, SCPU_U_MATH_REFRESH_CREDIT)->count == 0, "a refresh adds no ALU steps (counted in CPU cycles)");
  CHECK(dev_entry(ev, SCPU_E_LINE_CLOCKS)->length == 1364 && dev_entry(ev, SCPU_E_LINE_CLOCKS_SHORT)->length == 1360 && dev_entry(ev, SCPU_E_LINE_CLOCKS_SHORT)->count == 240, "line lengths 1364 / 1360 (SnesPpu.cpp:409)");

  /* ---- gap 7: the H/V timer rows over two whole fields (lines of 1364, line 240 of 1360 when `short240`), every HTIME 0..339 edge and V = 0, 1, middle, 239..241, last ------------------------- */
  {
    const DevEntry *T = dev_entry(ev, SCPU_E_IRQ_TARGET_H), *VO = dev_entry(ev, SCPU_E_IRQ_TARGET_VONLY), *LN = dev_entry(ev, SCPU_E_IRQ_LINE), *SN = dev_entry(ev, SCPU_E_IRQ_SEEN);
    const DevEntry *H0 = dev_entry(ev, SCPU_E_M_IRQ_TARGET_H0), *H0L = dev_entry(ev, SCPU_E_M_IRQ_LINE_H0), *H0S = dev_entry(ev, SCPU_E_M_IRQ_SEEN_H0);
    const DevEntry *V0 = dev_entry(ev, SCPU_E_M_IRQ_TARGET_V0), *X339 = dev_entry(ev, SCPU_E_M_IRQ_V0_H339), *BL = dev_entry(ev, SCPU_E_IRQ_BLOCK_LAST_DOT), *SE = dev_entry(ev, SCPU_E_IRQ_SHORT_END);
    CHECK(H0 && H0L && H0S && V0 && X339 && BL && SE, "mesence has the gap-7 rows");
    const unsigned Hs[] = { 0, 1, 2, 100, 335, 336, 337, 338, 339 }, Vs[] = { 0, 1, 100, 224, 225, 239, 240, 241, 260, 261 };
    unsigned checked = 0;
    if (H0 && H0L && H0S && V0 && X339 && BL && SE)
    for (unsigned mode = 0; mode < 3; mode++) for (unsigned short240 = 0; short240 < 2; short240++)
    for (unsigned hi = 0; hi < sizeof Hs / sizeof *Hs; hi++) for (unsigned vi = 0; vi < sizeof Vs / sizeof *Vs; vi++) {
      const unsigned H = Hs[hi], V = Vs[vi]; const int enH = mode != 1, enV = mode != 0;   /* mode 0: H only, 1: V only, 2: H and V */
      if ((mode == 0 && vi) || (mode == 1 && hi)) continue;
      uint64_t ls[3][262]; uint64_t t = 0; unsigned len[262];
      for (unsigned f = 0; f < 3; f++) for (unsigned l = 0; l < 262; l++) { ls[f][l] = t; len[l] = (short240 && l == 240) ? 1360 : 1364; t += len[l]; }
      const uint64_t b0 = ls[1][0], c0 = ls[2][0];
      /* the simulation: ProcessIrqCounters at hClock = 2 mod 4 below the line's length; the CPU line is read when needIrq reaches 0 */
      Irq s; memset(&s, 0, sizeof s); s.enH = enH; s.enV = enV; s.hTimer = H; s.vTimer = V; s.hCounter = 339; s.vCounter = 261;
      uint64_t sm[600], sf[600], sc[600]; unsigned ns = 0; int cur = -1;
      for (unsigned f = 0; f < 3; f++) for (unsigned l = 0; l < 262; l++) for (unsigned h = 2; h < len[l]; h += 4) {
        const int lvl0 = s.level, n0 = s.needIrq, fl0 = s.irqFlag; const uint64_t at = ls[f][l] + h;
        process_irq(&s, h, (int)l, 225);
        if (!lvl0 && s.level) { if (ns < 600) { sm[ns] = at; sf[ns] = sc[ns] = 0; cur = (int)ns++; } }
        if (s.needIrq == 1 && n0 > 1 && cur >= 0) sf[cur] = at;
        if (s.needIrq == 0 && n0 == 1 && cur >= 0) { sc[cur] = at; s.irqFlag = 0; }
        (void)fl0;
      }
      /* the table's prediction: the matches whose time falls in [b0, c0) */
      uint64_t pm[600], pf[600], pc[600]; unsigned np = 0;
      for (unsigned f = 0; f < 3; f++) for (unsigned l = 0; l < 262; l++) {
        int want = 0; int64_t off = 0, loff = LN->due, soff = SN->due;
        if (enH && !enV) { want = 1; }
        else if (!enH && enV) { want = l == V; }
        else { want = l == V; }
        if (!want) continue;
        if (enH) { off = H == 0 ? H0->due : T->due + (int64_t)H * T->period; if (H == 0) { loff = H0L->due; soff = H0S->due; } }
        else off = V == 0 ? V0->due : VO->due;
        if (enH && H == 339) {                                       /* the match falls in the next line: absent on the short line, and with V blocked on the field's last line */
          if (enV && l == (unsigned)BL->count) continue;
          if (len[l] == 1360 && SE->due < 0) continue;
        }
        const uint64_t m = ls[f][l] + (uint64_t)off;
        if (m >= b0 && m < c0 && np < 600) { pm[np] = m; pf[np] = m + (uint64_t)loff; pc[np] = m + (uint64_t)soff; np++; }
      }
      if (enH && enV && H == 339 && V == 0 && np < 600) { const uint64_t m = b0 + (uint64_t)X339->due; pm[np] = m; pf[np] = m + (uint64_t)LN->due; pc[np] = m + (uint64_t)SN->due; np++; }
      /* sort both by time (the extra row comes last) and compare, ignoring simulated events outside [b0, c0) */
      for (unsigned i = 1; i < np; i++) for (unsigned j = i; j > 0 && pm[j] < pm[j - 1]; j--) { uint64_t x = pm[j]; pm[j] = pm[j - 1]; pm[j - 1] = x; x = pf[j]; pf[j] = pf[j - 1]; pf[j - 1] = x; x = pc[j]; pc[j] = pc[j - 1]; pc[j - 1] = x; }
      uint64_t qm[600], qf[600], qc[600]; unsigned nq = 0;
      for (unsigned i = 0; i < ns; i++) if (sm[i] >= b0 && sm[i] < c0) { qm[nq] = sm[i]; qf[nq] = sf[i]; qc[nq] = sc[i]; nq++; }
      int ok = np == nq; for (unsigned i = 0; ok && i < np; i++) ok = pm[i] == qm[i] && pf[i] == qf[i] && pc[i] == qc[i];
      CHECK(ok, "IRQ mode %u short %u H %u V %u: sim %u matches (first %llu flag %llu cpu %llu) table %u (first %llu flag %llu cpu %llu)", mode, short240, H, V, nq, (unsigned long long)(nq ? qm[0] : 0), (unsigned long long)(nq ? qf[0] : 0),
            (unsigned long long)(nq ? qc[0] : 0), np, (unsigned long long)(np ? pm[0] : 0), (unsigned long long)(np ? pf[0] : 0), (unsigned long long)(np ? pc[0] : 0));
      checked++;
    }
    CHECK(checked > 200, "gap 7 cases %u", checked);
  }
  /* ---- gap 8: the $4210/$4211 read exceptions (InternalRegisters.cpp:231-260). A $4210 read clears the flag unless it is the NMI line before clock 6; a $4211 read clears it unless _needIrq != 0
   * (the flag was set by the call that left needIrq at 1: the window is the 4 clocks until the CPU line comes up). */
  {
    const DevEntry *K = dev_entry(ev, SCPU_E_M_RDNMI_KEEP), *TK = dev_entry(ev, SCPU_E_M_TIMEUP_KEEP), *LN = dev_entry(ev, SCPU_E_IRQ_LINE), *L0 = dev_entry(ev, SCPU_E_M_IRQ_LINE_H0), *S = dev_entry(ev, SCPU_E_IRQ_SEEN), *S0 = dev_entry(ev, SCPU_E_M_IRQ_SEEN_H0);
    CHECK(K && TK && L0 && S0, "mesence has the read-exception rows");
    if (K && TK && L0 && S0) {
      const DevEntry *set = dev_entry(ev, SCPU_E_RDNMI_SET);
      for (unsigned r = 0; r < 20; r += 2) {                            /* a read at hClock r of the NMI line, the flag set at clock 2 */
        const int flag = r >= (unsigned)set->due, clears = flag && r >= 6;   /* Read(): `_nmiFlag && (hClock >= 6 || scanline != nmiScanline)` */
        const int table = flag && !((int)r >= K->due && (int)r < K->due + (int)K->length);
        CHECK(clears == table, "$4210 read at %u on the NMI line: sim clears %d table %d", r, clears, table);
      }
      for (int h0 = 0; h0 < 2; h0++) {                                  /* a read at +r after the match: the flag set at the flag clock, needIrq reaches 0 at the CPU clock */
        const int fl = h0 ? L0->due : LN->due, se = h0 ? S0->due : S->due;
        for (int r = 0; r < 20; r += 2) {
          const int flag = r >= fl, need = r < se, clears = flag && !need;   /* `_irqFlag && !_needIrq` */
          const int table = flag && !(r >= fl && r < fl + (int)TK->length);
          CHECK(clears == table, "$4211 read at match + %d (%s): sim clears %d table %d", r, h0 ? "HTIME 0" : "plain", clears, table);
        }
        CHECK(se - fl == (int)TK->length, "the keep window is the time between the flag and the CPU line (%s)", h0 ? "HTIME 0" : "plain");
      }
      CHECK(TK->due == LN->due && K->due == set->due, "keep windows start at the flag clocks");
    }
  }

  /* ---- the counter-latch, WRAM-port and line-length rows, re-derived from MesenCE (each cites file:line; the values are checked against a transcription of GetCycle, SnesPpu.cpp:93-104) */
  {
    const DevEntry *L1 = dev_entry(ev, SCPU_E_LATCH_DOT_LONG1), *L2 = dev_entry(ev, SCPU_E_LATCH_DOT_LONG2);
    for (unsigned h = 0; h < 1364; h++) {
      const unsigned want = h <= 1292 ? h >> 2 : h <= 1310 ? (h - 2) >> 2 : (h - 4) >> 2;          /* SnesPpu::GetCycle */
      const unsigned got = h <= (unsigned)L1->due ? h >> 2 : h <= (unsigned)L2->due ? (h - L1->count) >> 2 : (h - L2->count) >> 2;
      CHECK(want == got, "latch dot at %u: sim %u rows %u", h, want, got);
    }
    static const int rows[] = { SCPU_E_ACCESS_SAMPLE, SCPU_E_SLHV_LATCH, SCPU_E_LATCH_DOT_LONG1, SCPU_E_LATCH_DOT_LONG2, SCPU_E_LATCH_FLIP_RESET, SCPU_E_WRAM_PORT, SCPU_E_LINE_CLOCKS, SCPU_E_LINE_CLOCKS_SHORT,
                                SCPU_E_IRQ_BLOCK_LAST_DOT, SCPU_E_IRQ_SHORT_END, SCPU_E_RDNMI_CLEAR_READ, SCPU_E_TIMEUP_CLEAR_READ };
    for (unsigned i = 0; i < sizeof rows / sizeof *rows; i++) {
      const char *src = dev_entry(ev, (uint32_t)rows[i])->source;
      CHECK(!strstr(src, "NOT re-derived") && strstr(src, "MesenCE") && (strstr(src, ".cpp:") || strstr(src, ".h:")), "row %s cites MesenCE file:line, got: %.60s", dev_entry(ev, (uint32_t)rows[i])->name, src);
    }
    CHECK(dev_entry(ev, SCPU_E_ACCESS_SAMPLE)->due == 2 && dev_entry(ev, SCPU_E_WRAM_PORT)->due == 0, "a 6-clock register read samples at speed - 4 = 2 (SnesMemoryManager.cpp:267-288); the WRAM port has no timing of its own");
  }
  /* the bsnes rows are untouched */
  CHECK(dev_entry(evb, SCPU_E_IRQ_LINE)->due == 10 && dev_entry(evb, SCPU_E_HBLANK_ON)->due == 1096, "bsnes rows unchanged");
  /* registration */
  device_shape_registry_clear();
  CHECK(scpu_timing_register() == 0 && device_shape_find("scpu", M, QM_SHAPE_EVENT) && device_shape_find("scpu", M, QM_SHAPE_UNIT), "registered");

  printf("mesence S-CPU events hash %016llx, units %016llx\n", (unsigned long long)ev->hash, (unsigned long long)un->hash);
  CHECK(ev->hash == MESENCE_EV_HASH && un->hash == MESENCE_UN_HASH, "pinned ev %016llx un %016llx", (unsigned long long)MESENCE_EV_HASH, (unsigned long long)MESENCE_UN_HASH);
  if (fails) return 1;
  puts("mesence_events_test: PASS");
  return 0;
}
