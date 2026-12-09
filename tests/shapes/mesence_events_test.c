/* The mesence S-CPU event and unit rows against transcriptions of MesenCE's InternalRegisters::ProcessIrqCounters / UpdateIrqLevel (InternalRegisters.h:89-170, SnesMemoryManager.cpp:215-221), the $4212 read
 * (InternalRegisters.cpp:263), AluMulDiv::Run/Write (AluMulDiv.cpp) and the auto-joypad step table (InternalRegisters.cpp:53-150). Behavior only; the transcription is minimal and independent of the tables.
 * Not covered (GAP, labeled in the rows): HTIME 0, V = 0, the last-dot edge cases, the $4210/$4211 read exceptions, the counter-latch rows. Pin: the hash of the mesence event and unit tables. */
#include "snes/shapes/scpu_timing.h"
#include "snes/shapes/device_shapes.h"
#include "snes/shape_model.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef MESENCE_EV_HASH
#define MESENCE_EV_HASH 0xc76536f972397339ull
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
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_TIMING"); unsetenv("SNESRECOMP_BEHAVIOR");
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
