
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <assert.h>
#include <time.h>
#include "snes.h"
#include "ram_probe.h"
#include "../ram_code_track.h"
#include "cpu_log.h"
#include "cpu.h"
#include "apu.h"
#include "dma.h"
#include "ppu.h"
#include "cart.h"
#include "sa1.h"
#include "joypad.h"
#include "sdd1.h"
#include "variables.h"
#include "../common_rtl.h"
#include "../debug_server.h"
#include "../audio_trace.h"
#include "../cpu_trace.h"
#include "sdd1.h"
#include "../ppu_dma_trace.h"

/* Master clocks charged for general DMA since power-on (snes.h). */
uint64_t g_snes_dma_charged;

int snes_frame_counter;
static const double apuCyclesPerMaster = (32040 * 32) / (1364 * 262 * 60.0);

/* The short scanline (SNESRECOMP_SHORT_LINE; default: on with the master-
 * clock APU timeline, RtlApuUseMasterClock). On NTSC without interlace, line
 * 240 of every other field lasts 1360 master clocks, not 1364, and has no
 * long dots (fullsnes; MesenCE SnesPpu), so fields alternate 357,368 and
 * 357,364 clocks. The first field after reset has the long line: on MesenCE
 * from power-on the Nth V=225 starts at 225 x 1364 + N x 357,366, plus 2
 * when N is odd. */
static bool snes_short_line_rule(void) {
  static int env = -2;
  if (env == -2) { const char *e = getenv("SNESRECOMP_SHORT_LINE"); env = e ? e[0] != '0' : -1; }
  extern bool rtl_apu_master_clock(void);
  return env >= 0 ? env : rtl_apu_master_clock();
}

/* Master clocks line v lasts in a field of the given parity (snes.h). */
uint32_t snes_line_clocks(const Snes *snes, uint32_t v, bool parity) {
  return v == 240u && parity && snes_short_line_rule() &&
         !(snes->ppu && PPU_interlace(snes->ppu)) ? 1360u : 1364u;
}

/* Master clocks from the beam to the start of the line `lines` lines ahead
 * (0: back to the start of its own line, as a negative modulo 2^64). */
static uint64_t snes_clocks_to_line_ahead(const Snes *snes, uint32_t lines) {
  uint64_t d = (uint64_t)lines * 1364u - snes->hPos;
  bool parity = snes->fieldParity != (snes->vPos > 240u);
  for (uint32_t a = (240u + 262u - snes->vPos) % 262u; a < lines; a += 262u, parity = !parity)
    d -= 1364u - snes_line_clocks(snes, 240u, parity);
  return d;
}

/* DRAM refresh points (SNESRECOMP_REFRESH_AT_BEAM; default: on with the
 * master-clock APU timeline). The CPU and DMA stall 40 master clocks at a
 * fixed place on every line: H = 538 - (the line's start clock & 7), 538 or
 * 534 as lines alternate (MesenCE memoryManager.dramRefreshPosition). */
bool snes_refresh_at_beam(void) {
  static int env = -2;
  if (env == -2) { const char *e = getenv("SNESRECOMP_REFRESH_AT_BEAM"); env = e ? e[0] != '0' : -1; }
  extern bool rtl_apu_master_clock(void);
  return env >= 0 ? env : rtl_apu_master_clock();
}

static void snes_beam_at_clock(const Snes *snes, uint64_t at, int64_t *h_out, int *v_out,
                               bool *short_out);

static uint64_t s_walk_edge_master;
static bool s_walk_edge_on;
static void snes_beam_pos(const Snes *snes, uint64_t at, int64_t *h_out, int *v_out, bool *parity_out);

/* The first refresh point after master clock `after` (snes.h).
 * Queries come in runs close together (a loop's laps, a few lines): the line the last answer was found in is kept with the beam
 * state it was derived from, and a query a few lines on steps from it instead of locating the beam again. The key is every input of
 * snes_beam_pos (the sync point, the walk edge, the beam, the interlace and short-line rules), so the answer is a function of the
 * same state as before. */
static struct { const Snes *snes; uint64_t last, edge_master, start; uint32_t h_pos; uint16_t v_pos, v; bool edge_on, parity, interlace, rule, par, valid; } s_rf;

uint64_t snes_next_refresh(const Snes *snes, uint64_t after) {
  const uint64_t at = after + 1u;
  const bool interlace = snes->ppu && PPU_interlace(snes->ppu);
  const bool rule = snes_short_line_rule();
  uint64_t line;
  bool short_line;
  if (s_rf.valid && s_rf.snes == snes && s_rf.last == snes->beamMasterLast && s_rf.h_pos == snes->hPos && s_rf.v_pos == snes->vPos &&
      s_rf.parity == snes->fieldParity && s_rf.edge_on == s_walk_edge_on && (!s_walk_edge_on || s_rf.edge_master == s_walk_edge_master) &&
      s_rf.interlace == interlace && s_rf.rule == rule && at >= 8192u) {   /* (far from clock 0: the lines stepped back do not wrap) */
    /* snes_line_clocks with its two rules already read: only line 240 of a field with the parity set can be short */
    const bool shortable = rule && !interlace;
    uint64_t start = s_rf.start; uint32_t v = s_rf.v; bool par = s_rf.par; uint32_t len = (v == 240u && par && shortable) ? 1360u : 1364u;
    for (int n = 0; n < 4 && at >= start + len; n++) {
      start += len;
      if (++v >= 262u) { v = 0; par = !par; }
      len = (v == 240u && par && shortable) ? 1360u : 1364u;
    }
    for (int n = 0; n < 4 && at < start; n++) {
      if (v) v--; else { v = 261u; par = !par; }
      len = (v == 240u && par && shortable) ? 1360u : 1364u;
      start -= len;
    }
    if (at >= start && at < start + len) {
      s_rf.start = start; s_rf.v = v; s_rf.par = par;
      line = start; short_line = len != 1364u;
      goto have;
    }
  }
  {
    int64_t h; int v; bool par;
    snes_beam_pos(snes, at, &h, &v, &par);
    short_line = snes_line_clocks(snes, (uint32_t)v, par) != 1364u;
    line = at - (uint64_t)h;
    s_rf.snes = snes; s_rf.last = snes->beamMasterLast; s_rf.h_pos = snes->hPos; s_rf.v_pos = snes->vPos; s_rf.parity = snes->fieldParity;
    s_rf.edge_on = s_walk_edge_on; s_rf.edge_master = s_walk_edge_master; s_rf.interlace = interlace; s_rf.rule = rule;
    s_rf.start = line; s_rf.v = (uint32_t)v; s_rf.par = par; s_rf.valid = true;
  }
have:;
  uint64_t point = line + 538u - (line & 7u);
  if (point > after) return point;
  line += short_line ? 1360u : 1364u;
  return line + 538u - (line & 7u);
}

uint64_t snes_refresh_point_of_cycle_end(const Snes *snes, uint64_t end) {
  return snes_next_refresh(snes, end - DESYNC_LONGEST_CYCLE - 1u);
}

/* Master clocks a DRAM refresh stall adds to an access made `lead` clocks
 * after the instruction that started at `start`: the stall of a refresh point
 * from the start up to the access is not yet in the clock (it is charged when
 * the instruction ends), but the access comes after it. */
uint32_t snes_refresh_stall(const Snes *snes, uint64_t start, uint32_t lead) {
  if (!snes_refresh_at_beam()) return 0;
  return snes_next_refresh(snes, start - 1u) <= start + lead ? 40u : 0u;
}

/* The beam (H in master clocks, V, whether its line is the short one) at
 * master clock `at`, either side of its last sync. */
/* While the walk (snes_advance_beam) stops at an HDMA edge, hPos is the edge's and beamMasterLast is still where the walk started: the
 * request an edge's halt places (bridge_hdma_place's refresh point) must read the beam from the edge's clock, not the start's. */
static uint64_t s_walk_edge_master;
static bool s_walk_edge_on;
/* The beam at `at` with the parity of its field. */
static int s_beam_walk_slow;   /* tests: walk line by line, to compare with the jumps */
void snes_beam_pos_set_walk(int on) { s_beam_walk_slow = on; s_rf.valid = false; }
static void snes_beam_pos_walk(const Snes *snes, int64_t h, int v, bool parity, int64_t *h_out, int *v_out, bool *parity_out) {
  for (int64_t len; h >= (len = snes_line_clocks(snes, (uint32_t)v, parity));) {
    h -= len;
    if (++v >= 262) { v = 0; parity = !parity; }
  }
  while (h < 0) {
    if (v) v--; else { v = 261; parity = !parity; }
    h += snes_line_clocks(snes, (uint32_t)v, parity);
  }
  *h_out = h;
  *v_out = v;
  *parity_out = parity;
}

/* The same position without walking line by line from the last sync: whole fields (two of them make a fixed length) and runs of
 * ordinary lines are jumped by division; only the short line (240) and the last few lines are walked. A position is unique, so the
 * jumps land where the walk lands (tests/snes/beam_pos_test.c compares them). */
static void snes_beam_pos_fast(const Snes *snes, int64_t h, int v, bool parity, int64_t *h_out, int *v_out, bool *parity_out) {
  const int64_t cut0 = 1364 - (int64_t)snes_line_clocks(snes, 240u, false), cut1 = 1364 - (int64_t)snes_line_clocks(snes, 240u, true);
  const int64_t field[2] = { 262 * 1364 - cut0, 262 * 1364 - cut1 };
  if (h < 0) {
    /* back to the start of the field, then whole fields back, so that h >= 0 at line 0 of some field */
    const int64_t cut = parity ? cut1 : cut0;
    h += (int64_t)v * 1364 - (v > 240 ? cut : 0);
    v = 0;
    if (h < 0) {
      const int64_t pair = field[0] + field[1];
      const int64_t k = (-h + pair - 1) / pair;
      h += k * pair;
      while (h < 0) { parity = !parity; h += field[parity]; }
    }
  }
  if (h >= 1364 * 4) {
    int64_t cut = parity ? cut1 : cut0;
    const int64_t rest = (int64_t)(262 - v) * 1364 - (v <= 240 ? cut : 0);   /* from the start of line v to the field's end */
    if (h >= rest) {
      h -= rest; v = 0; parity = !parity;
      const int64_t pair = field[0] + field[1];
      h %= pair;
      while (h >= field[parity]) { h -= field[parity]; parity = !parity; }
    }
    cut = parity ? cut1 : cut0;
    int64_t n = h / 1364;
    if (v <= 240 && v + n > 240) n = 240 - v;   /* stop at the short line, the walk below goes through it */
    if (n > 0) { v += (int)n; h -= n * 1364; }
  }
  snes_beam_pos_walk(snes, h, v, parity, h_out, v_out, parity_out);
}

static void snes_beam_pos(const Snes *snes, uint64_t at, int64_t *h_out, int *v_out, bool *parity_out) {
  const int64_t h = (int64_t)snes->hPos + (int64_t)(at - (s_walk_edge_on ? s_walk_edge_master : snes->beamMasterLast));
  if (s_beam_walk_slow) snes_beam_pos_walk(snes, h, snes->vPos, snes->fieldParity, h_out, v_out, parity_out);
  else snes_beam_pos_fast(snes, h, snes->vPos, snes->fieldParity, h_out, v_out, parity_out);
}

/* The beam position at `at` (tests: compare the jumps with the line walk, snes_beam_pos_set_walk). */
void snes_beam_pos_probe(const Snes *snes, uint64_t at, int64_t *h_out, int *v_out, bool *parity_out) {
  snes_beam_pos(snes, at, h_out, v_out, parity_out);
}

static void snes_beam_at_clock(const Snes *snes, uint64_t at, int64_t *h_out, int *v_out,
                               bool *short_out) {
  bool parity;
  snes_beam_pos(snes, at, h_out, v_out, &parity);
  if (short_out) *short_out = snes_line_clocks(snes, (uint32_t)*v_out, parity) != 1364u;
}

/* bsnes irqPoll also requires that the counters 6 clocks behind the beam are not
 * both zero ("IRQs cannot trigger on the last dot of fields"). The comparator
 * reads the position 10 clocks behind, so a match 4 clocks before the end of
 * the field's last line is dropped: that line's H match at its last dot. One
 * rule for the beam walk, snes_next_irq_master and the write re-evaluation. */
static bool snes_irq_match_blocked(uint32_t v, uint32_t h_match, uint32_t line_len) {
  return v == 261u && h_match + 4u == line_len;
}

/* The H match of the short line (1360 clocks, no long dots) at HTIME 339: (339 + 1) * 4 is the line's length, so
 * the match is the clock the next line starts at (the MiSTer core's H counter compares dots, and dot 339 is the
 * last one; bsnes reaches it through its wrapped counter), with the V comparator still on the short line. Line
 * 241, H=0, is that clock. A normal line has no such match: its last dot ends at 1364, past HTIME 339's 1360. */
static bool snes_irq_short_end_match(const Snes *snes, uint32_t v, bool parity) {
  return v == 241u && snes->hIrqEnabled && SNES_IRQ_TARGET_H(snes) == 1360u &&
         (!snes->vIrqEnabled || snes->vTimer == 240u) && snes_line_clocks(snes, 240u, parity) == 1360u;
}

bool snes_irq_line_up(const Snes *snes, uint64_t now) {
  if (!snes->inIrq) return false;
  return !snes->irqMatchMaster || now >= snes->irqMatchMaster + SNES_IRQ_LINE_DELAY;
}

bool snes_next_irq_master(const Snes *snes, uint64_t now, uint64_t *out) {
  if (!snes || !out) return false;
  if (!snes->hIrqEnabled && !snes->vIrqEnabled) return false;
  /* Mirrors the match test in snes_advance_beam(): the comparator fires when
   * the beam crosses target_h on a line the V comparator accepts. */
  const uint32_t target_h = SNES_IRQ_TARGET_H(snes);
  if (target_h >= 1364u) return false;

  uint32_t h = snes->hPos;
  uint32_t v = snes->vPos;
  bool parity = snes->fieldParity;
  uint64_t delta = 0;
  for (uint32_t scanned = 0; scanned <= 262u; scanned++) {
    const uint32_t len = snes_line_clocks(snes, v, parity);
    const bool line_matches = !snes->vIrqEnabled || v == snes->vTimer;
    if (h == 0u && snes_irq_short_end_match(snes, v, parity)) {
      *out = now + delta;
      return true;
    }
    if (line_matches && target_h >= h && target_h < len &&
        !snes_irq_match_blocked(v, target_h, len)) {
      *out = now + delta + (uint64_t)(target_h - h);
      return true;
    }
    delta += len - h;
    h = 0;
    v = (v + 1u) % 262u;
    if (v == 0u) parity = !parity;
  }
  return false;
}

uint8_t snes_readReg(Snes* snes, uint16_t adr);
void snes_writeReg(Snes* snes, uint16_t adr, uint8_t val);

bool (*g_snes_dma_edge_hook)(uint16_t adr, SnesDmaEdge *edge);
bool (*g_snes_hdma_edge_hook)(uint64_t trigger, uint64_t *start, uint32_t *preempted);

/* A general DMA on the CPU's bus (bsnes CPU::dmaEdge, read for behavior):
 * from the end of the cycle after the $420B write it waits for the next
 * 8-clock boundary of the master clock (1-8 clocks: a boundary already
 * reached still costs 8), spends 8 clocks of set-up and the channels' body,
 * then waits until a whole number of preempted-speed cycles has passed since
 * it started (1 to `preempted` clocks), so the preempted cycle begins on its
 * own grid again. DRAM refresh inside the transfer (40 clocks, a multiple of
 * 8) does not count towards that tail; HDMA inside it would. */
uint64_t snes_dma_halt_clocks(uint64_t start, uint64_t body, uint32_t preempted,
                              uint64_t *startup_out, uint64_t *tail_out) {
  const uint64_t align = 8u - (start & 7u);
  const uint64_t startup = align + 8u;
  const uint64_t t = startup + body;
  const uint64_t tail = preempted ? preempted - t % preempted : 0u;
  if (startup_out) *startup_out = startup;
  if (tail_out) *tail_out = tail;
  return t + tail;
}

#if SNESRECOMP_TRACE
static void snes_trace_direct_wram_write(uint32_t off, uint8_t old, uint8_t val) {
  extern CpuState g_cpu;
  uint8_t bank = (off >= 0x10000u) ? 0x7f : 0x7e;
  uint16_t addr = (uint16_t)(off & 0xffffu);
  cpu_trace_wram_write_check(&g_cpu, bank, addr, (int32_t)off,
                             (uint16_t)old, (uint16_t)val, 1);
}
#endif

/* SLHV ($2137 read, or WRIO bit 7 falling): the beam at the access's own
 * clock (2 clocks into its bus cycle, MesenCE's sample point), as a dot
 * count with the two long dots (MesenCE's SnesPpu::GetCycle). */
extern void (*g_ppu_latch_position_hook)(uint16_t *h_dot, uint16_t *v);
static Snes *s_latch_snes;  /* the console snes_reset installed the hooks for */
extern bool (*g_ppu_beam_hook)(uint16_t adr, uint16_t *h_clock, uint16_t *v);
/* The beam at `lead` master clocks after the current instruction's start. */
static void snes_beam_at(uint32_t lead, int64_t *h_out, int *v_out) {
  const Snes *snes = s_latch_snes;
  extern uint64_t rtl_cpu_master_now(void);
  const uint64_t start = rtl_cpu_master_now();
  const uint64_t at = start + lead + snes_refresh_stall(snes, start, lead);
  snes_beam_at_clock(snes, at, h_out, v_out, NULL);
}

/* The beam as a PPU register access reaches it (g_ppu_beam_hook). Only with
 * the master-clock APU timeline (RtlApuUseMasterClock), whose access clocks
 * are exact: elsewhere the PPU keeps answering with the CPU's addresses. */
static bool snes_ppu_beam(uint16_t adr, uint16_t *h_clock, uint16_t *v_out) {
  extern uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback);
  extern bool rtl_apu_master_clock(void);
  if (!rtl_apu_master_clock()) return false;
  int64_t h;
  int v;
  snes_beam_at(interp_bridge_access_lead(adr, 0), &h, &v);
  *h_clock = (uint16_t)h;
  *v_out = (uint16_t)v;
  return true;
}

static void snes_latch_position(uint16_t *h_dot, uint16_t *v_out) {
  extern uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback);
  uint32_t lead = interp_bridge_access_lead(0x2137, 0xffffffffu);
  if (lead == 0xffffffffu) lead = interp_bridge_access_lead(0x4201, 0);
  extern uint64_t rtl_cpu_master_now(void);
  const uint64_t start = rtl_cpu_master_now();
  const uint64_t at = start + lead + snes_refresh_stall(s_latch_snes, start, lead);
  int64_t h;
  int v;
  bool short_line;
  snes_beam_at_clock(s_latch_snes, at, &h, &v, &short_line);
  *h_dot = (uint16_t)(short_line || h <= 1292 ? h >> 2 : h <= 1310 ? (h - 2) >> 2 : (h - 4) >> 2);
  *v_out = (uint16_t)v;
  static int hv_log = -1;
  if (hv_log < 0) hv_log = getenv("SNESRECOMP_HV_LOG") != NULL;
  if (hv_log) fprintf(stderr, "[hv] h=%lld v=%d dot=%u at=%llu\n", (long long)h, v, *h_dot, (unsigned long long)at);
}

/* The beam at the current instruction's start (V line, H in master clocks), for the beam trace
 * (SNESRECOMP_BEAM_TRACE in headless_tas.c). */
/* The beam at master clock `at` (V line, H in master clocks), for the beam trace. */
void snes_beam_at_master(uint64_t at, int *v_out, int *h_out) {
  int64_t h = 0;
  int v = 0;
  if (s_latch_snes) snes_beam_at_clock(s_latch_snes, at, &h, &v, NULL);
  *v_out = v;
  *h_out = (int)h;
}

void snes_beam_now(int *v_out, int *h_out) {
  extern uint64_t rtl_cpu_master_now(void);
  int64_t h = 0;
  int v = 0;
  if (s_latch_snes) snes_beam_at_clock(s_latch_snes, rtl_cpu_master_now(), &h, &v, NULL);
  *v_out = v;
  *h_out = (int)h;
}

void snes_set_hdma_beam_enabled(Snes *snes, bool enabled) {
  snes->hdmaBeamOff = !enabled;
}

void snes_set_ppu_beam_enabled(Snes *snes, bool enabled) {
  snes->ppuBeamState = enabled;
}

static bool s_raster_irq_beam_off;
static bool s_rdnmi_beam_off;
void snes_set_rdnmi_beam_enabled(bool enabled) {
  s_rdnmi_beam_off = !enabled;
}
void snes_set_raster_irq_beam_enabled(bool enabled) {
  s_raster_irq_beam_off = !enabled;
}

static SnesMasterClockChargeHook s_master_clock_charge_hook;
static SnesWramWriteLogHook s_wram_write_log_hook;

void snes_set_master_clock_charge_hook(SnesMasterClockChargeHook hook) {
  s_master_clock_charge_hook = hook;
}

void snes_set_wram_write_log_hook(SnesWramWriteLogHook hook) {
  s_wram_write_log_hook = hook;
}

static void snes_note_direct_wram_write(uint32_t ram_off, uint8_t value,
                                        const char *via) {
  if (g_rp_on) rp_write(RP_WRAM, ram_off, value, RK_DMA);
  if (s_wram_write_log_hook)
    s_wram_write_log_hook(ram_off, value, via);
}

Snes* snes_init(uint8_t *ram) {
  Snes* snes = calloc(1, sizeof(Snes));  /* zero padding: saveload/co-sim hash determinism */
    snes->ram = ram;

  snes->cpu = cpu_init();
  snes->apu = apu_init();
  snes->dma = dma_init(snes);
  snes->ppu = ppu_init();
  snes->cart = cart_init(snes);
  snes->input1_currentState = 0;
  snes->input2_currentState = 0;
  return snes;
}

void snes_free(Snes* snes) {
  cpu_free(snes->cpu);
  apu_free(snes->apu);
  dma_free(snes->dma);
  ppu_free(snes->ppu);
  cart_free(snes->cart);
  free(snes);
}

/* RTLS v5 and earlier serialized beamMasterLast between vPos and
 * apuCatchupCycles (+8 bytes). v6+ keeps it host-only (before hPos). */
static uint32_t s_saveload_version = 15;

void snes_saveload_set_version(uint32_t version) {
  s_saveload_version = version ? version : 15;
}

uint32_t snes_saveload_get_version(void) { return s_saveload_version; }

void snes_saveload(Snes *snes, SaveLoadInfo *sli) {
  cpu_saveload(snes->cpu, sli);
  apu_saveload(snes->apu, sli);
  /* Early RTLS v6/v7 used a 216-byte DMA range and a 40-byte SNES tail.
   * The later transient HDMA field changed struct alignment even though it
   * was inserted before the saved range. Recognize the following PPU header
   * rather than guessing from the RTLS version shared by both layouts. */
  uint32_t ppu_header[2];
  bool legacy_layout = s_saveload_version <= 7 && sli->peek &&
      sli->peek(sli, 216, ppu_header, sizeof(ppu_header)) &&
      ppu_header[0] == 0x30555050u &&
      ppu_header[1] == PPU_SAVESTATE_REGS_SIZE + PPU_SAVESTATE_MEM_SIZE;
  if (legacy_layout) {
    /* A validation stream counts bytes without filling destinations. */
    uint8_t saved[216] = {0};
    sli->func(sli, saved, sizeof(saved));
    _Static_assert(sizeof(snes->dma->channel) == 208, "legacy DMA channel layout");
    memcpy(snes->dma->channel, saved, 208);
    memcpy(&snes->dma->dmaTimer, saved + 208, 4);
    snes->dma->dmaBusy = saved[212] != 0;
    snes->dma->hdmaPendingInit = 0;
  } else {
    dma_saveload(snes->dma, sli);
  }
  ppu_saveload(snes->ppu, sli);
  cart_saveload(snes->cart, sli);

  if (s_saveload_version <= 5) {
    /* Format 4/5 can no longer be mapped onto this struct, so refuse it
     * rather than mis-load it.
     *
     * The old layout was [hPos..vPos][pad][beamMasterLast][apuCatchup..
     * divideResult], and the code here copied that trailing region as one
     * 32-byte block on the assumption that it was still contiguous and still
     * 32 bytes. Both stopped being true: the dbgIrq / dbgNmi counters were
     * later inserted between the interrupt fields and inVblank, so
     * the region now measures 88 bytes AND has different contents in the
     * middle. The copy therefore overran a 48-byte stack buffer by 56 bytes
     * (caught by -Wfortify-source), and had it been merely clamped it would
     * have loaded the wrong bytes into hTimer/vTimer and the IRQ flags --
     * a silent corruption, which is worse than a refusal.
     *
     * Reconstructing a correct v4/v5 mapping is possible but untestable here
     * with no such file to verify against, so this states the limit instead
     * of guessing at it. RTL_SAV_VERSION_MIN is raised to 6 to match, which
     * means this branch is unreachable through RtlLoadSnapshot; it stays as
     * the explanation for anyone who tries to lower that bound again. */
    assert(!"savestate format 4/5 is no longer supported");
  } else if (legacy_layout) {
    uint8_t saved[40] = {0};
    sli->func(sli, saved, sizeof(saved));
    memset(&snes->hPos, 0, sizeof(*snes) - offsetof(Snes, hPos));
    memcpy(&snes->hPos, saved, 26); /* hPos through inIrq */
    snes->inVblank = saved[26] != 0;
    snes->autoJoyRead = saved[27] != 0;
    memcpy(&snes->autoJoyTimer, saved + 28, 2);
    memcpy(&snes->multiplyResult, saved + 32, 4);
    memcpy(&snes->divideResult, saved + 36, 4);
  } else {
    /* The savestate format IS this byte range. Adding or reordering any field
     * after hPos silently changes it and quietly invalidates every existing
     * save, so pin the size: if this fires, bump RTL_SAV_VERSION rather than
     * deleting the assertion. (The blob is raw struct memory, so it was never
     * portable across differing layouts; pinning it here at least makes a
     * change visible at compile time.) */
    _Static_assert(sizeof(Snes) - offsetof(Snes, hPos) == 96,
                   "Snes savestate tail changed size -- bump RTL_SAV_VERSION");
    sli->func(sli, &snes->hPos, sizeof(*snes) - offsetof(Snes, hPos));
  }
  sli->func(sli, snes->ram, 0x20000);
  /* A load rewrote WRAM, I-RAM and BW-RAM wholesale (cart_saveload ran above): every tracked region re-verifies. */
  if (sli->loading) rct_bump_all();
  sli->func(sli, &snes->ramAdr, 4);
  if (s_saveload_version >= 7) {
    sli->func(sli, &snes->joypadStrobe, sizeof(snes->joypadStrobe));
    sli->func(sli, &snes->joypad1Index, sizeof(snes->joypad1Index));
    sli->func(sli, &snes->joypad2Index, sizeof(snes->joypad2Index));
    sli->func(sli, &snes->joypad1Latched, sizeof(snes->joypad1Latched));
    sli->func(sli, &snes->joypad2Latched, sizeof(snes->joypad2Latched));
  } else {
    snes->joypadStrobe = false;
    snes->joypad1Index = snes->joypad2Index = 0;
    snes->joypad1Latched = snes->joypad2Latched = 0;
  }
  /* v8: multitap seats, IOBit lines, per-bank shift counters and the latched
   * automatic-read words. A state saved between the two halves of a
   * five-player read has to resume in the same bank at the same bit, so this
   * is guest-visible state, not host configuration. Older states simply
   * leave the two-pad defaults in place. */
  if (s_saveload_version >= 8)
    joypad_saveload(sli);

  if (s_saveload_version >= 10)
    sli->func(sli, &snes->rdnmiPending, sizeof(snes->rdnmiPending));
  else
    snes->rdnmiPending = false; // old states had only the inNmi host flag
  if (s_saveload_version >= 12)
    sli->func(sli, &snes->fieldParity, sizeof(snes->fieldParity));
  else
    snes->fieldParity = false;
  /* v14: the multiply/divide in flight. The epoch is an S-CPU cycle number (the interpreter's running count):
   * meaningful where the clock is restored with the state; otherwise it is
   * stale or ahead of the current clock, and the first access settles the
   * operation. Written through locals, so a save leaves the fields as they
   * are. */
  if (s_saveload_version >= 14) {
    uint8_t kind = snes->aluKind, ctr = snes->aluCtr;
    uint32_t shift = snes->aluShift;
    /* With no operation in flight the epoch is the number of the last one's cycle in whichever tier ran it: not
     * machine state, and not saved (a state is then the same bytes whichever tier ran the frames before it). */
    uint64_t epoch = snes->aluKind ? snes->aluEpoch : 0;
    sli->func(sli, &kind, sizeof(kind));
    sli->func(sli, &ctr, sizeof(ctr));
    sli->func(sli, &shift, sizeof(shift));
    sli->func(sli, &epoch, sizeof(epoch));
    snes->aluKind = kind <= 2 ? kind : 0;
    snes->aluCtr = snes->aluKind ? (ctr <= 16 ? ctr : 16) : 0;
    snes->aluShift = shift;
    snes->aluEpoch = epoch;
  } else {
    snes->aluKind = snes->aluCtr = 0;
  }

  snes->cpu->e = 0;
}

void snes_reset(Snes* snes, bool hard) {
  cart_reset(snes->cart); // reset cart first, because resetting cpu will read from it (reset vector)
  cpu_reset(snes->cpu);
  apu_reset(snes->apu);
  dma_reset(snes->dma);
  ppu_reset(snes->ppu);
  ppu_rasterReset();   /* the previous machine's fields are not this one's */
  if (hard) {
    memset(snes->ram, 0, 0x20000);
    rct_bump_all();
  }
  snes->ramAdr = 0;
  snes->hPos = 0;
  snes->vPos = 0;
  snes->apuCatchupCycles = 0.0;
  snes->hIrqEnabled = false;
  snes->vIrqEnabled = false;
  snes->nmiEnabled = false;
  snes->hTimer = 0x1ff;
  snes->vTimer = 0x1ff;
  snes->inNmi = false;
  snes->rdnmiPending = false;
  snes->fieldParity = false;
  snes->cpuReadClocked = false;
  snes->inIrq = false;
  snes->inVblank = false;
  snes->autoJoyRead = false;
  snes->autoJoyTimer = 0;
  snes->joypadStrobe = false;
  snes->joypad1Index = snes->joypad2Index = 0;
  snes->joypad1Latched = snes->joypad2Latched = 0;
  joypad_reset_state();
  snes->ppuLatch = true;  /* WRIO reads $FF after power-on and reset */
  s_latch_snes = snes;
  g_ppu_latch_position_hook = snes_latch_position;
  g_ppu_beam_hook = snes_ppu_beam;
  snes->aluKind = snes->aluCtr = 0;
  snes->multiplyA = 0xff;
  snes->multiplyResult = 0xfe01;
  snes->divideA = 0xffff;
  snes->divideResult = 0x101;
}

static uint64_t s_catchup_calls = 0;
static uint64_t s_catchup_cycles_total = 0;
uint64_t g_apu_timer0_total_ticks = 0;
#ifdef SNESRECOMP_INTERP_PROFILE
uint64_t apucyc_prof_calls = 0;
double apucyc_prof_ms = 0.0;
#endif

void snes_catchupApu(Snes* snes) {
  { extern bool rtl_apu_master_clock(void);
    /* The master-clock timeline runs the SPC only at CPU port accesses and
     * frame ends, to exact clocks; relative catch-up would run it ahead. */
    if (rtl_apu_master_clock()) { snes->apuCatchupCycles = 0; return; } }
  /* Upper cap is a guard against accumulator runaway after a long
   * stall; SPC runs at ~1 MHz so 10000 cycles is about 10 ms of real
   * SPC time per catchup, plenty to absorb any spike. */
  if (snes->apuCatchupCycles > 10000)
    snes->apuCatchupCycles = 10000;

  /* No artificial minimum. Earlier code floored to 1024 SPC cycles
   * per call, which was needed to brute-force progress while the
   * g_apu_autoack stub short-circuited polls. With autoack ripped,
   * the real SPC IPL handshake must run at hardware-realistic
   * timing: ~3.5 SNES-CPU cycles per SPC cycle, which works out to
   * ~73 SPC cycles per HW-reg touch (cpu_pace_cycles bumps 256 main
   * cycles per touch -> 256 * 2/7 is about 73). Flooring to 1024 made each
   * SMW upload byte take ~3000 SPC cycles instead of ~219, blowing
   * past the 5-second per-frame watchdog before the ~10 KB SPC
   * engine could finish uploading. The audio thread separately
   * cycles the SPC in bulk via RtlRenderAudio (534 samples is about 17 k
   * cycles per audio callback), so the SPC always gets enough
   * time even when the CPU is busy elsewhere. */
  int catchupCycles = (int) snes->apuCatchupCycles;
  if (catchupCycles < 0) catchupCycles = 0;

  audio_trace_set_producer(AUDIO_TRACE_PRODUCER_CPU);
#ifdef SNESRECOMP_INTERP_PROFILE
  apucyc_prof_calls++;
  clock_t _t1 = clock();
#endif
  apu_runCycles(snes->apu, (uint32_t)catchupCycles);
#ifdef SNESRECOMP_INTERP_PROFILE
  apucyc_prof_ms += 1000.0 * ((double)(clock() - _t1)) / CLOCKS_PER_SEC;
#endif
  audio_trace_set_producer(AUDIO_TRACE_PRODUCER_UNKNOWN);
  snes->apuCatchupCycles -= (double) catchupCycles;
  if (snes->apuCatchupCycles < 0.0) snes->apuCatchupCycles = 0.0;
  s_catchup_calls++;
  s_catchup_cycles_total += (uint64_t)catchupCycles;
}

void snes_catchup_stats(uint64_t *calls, uint64_t *cycles) {
  if (calls) *calls = s_catchup_calls;
  if (cycles) *cycles = s_catchup_cycles_total;
}

uint8_t snes_readBBus(Snes* snes, uint8_t adr) {
  if(adr < 0x40) {
    extern uint8_t rtl_cpu_open_bus(void);
    const uint8_t v = ppu_read(g_ppu, adr);
    return ppu_reg_drives_bus(adr) ? v : rtl_cpu_open_bus();
  }
  if(adr < 0x80) {
    // APU port read ($2140-$217F). Synchronize the SPC to this exact guest
    // timestamp before observing its output-port state.
    RtlApuLock();
    { void rtl_sync_apu_for_access_locked(uint16_t a); rtl_sync_apu_for_access_locked((uint16_t)(0x2100 + adr)); }
    uint8_t v = snes->apu->outPorts[adr & 0x3];
    v = rtl_apu_port_observers_read(0x2100 + adr, v);
    { void rtl_port_log_cpu(uint16_t adr, char rw, uint8_t v);
      rtl_port_log_cpu(0x2100 + adr, 'R', v); }
    audio_trace_on_cpu_port_read((uint8_t)(adr & 0x3), v);
    RtlApuUnlock();
    return v;
  }
  if(adr == 0x80) {
    uint8_t ret = snes->ram[snes->ramAdr++];
    snes->ramAdr &= 0x1ffff;
    return ret;
  }

  /* Out-of-range B-bus read. v2 boot path occasionally fires DMA
   * with a misconfigured channel (consequence of an upstream bad
   * ROM read returning garbage that configures the DMA setup). On
   * release builds we silently return 0 instead of crashing so the
   * boot path can keep progressing — the upstream issue is what
   * actually needs fixing. */
  return 0;
}

void snes_writeBBus(Snes* snes, uint8_t adr, uint8_t val) {
  if(adr < 0x40) {
    ppu_write(g_ppu, adr, val);
    return;
  }
  if(adr < 0x80) {
    RtlApuWrite(0x2100 + adr, val);
    return;
  }
  switch(adr) {
    case 0x80: {
      uint32_t wa = snes->ramAdr & 0x1ffffu;
      uint8_t old = snes->ram[wa];
      rct_write(RCT_WRAM, snes->ram, wa, 1, val, RCT_P_DMA);
      snes->ram[wa] = val;
      snes_note_direct_wram_write(wa, val, "wmdata");
#if SNESRECOMP_TRACE
      snes_trace_direct_wram_write(wa, old, val);
#endif
#if SNESRECOMP_REVERSE_DEBUG
      { extern void debug_on_wram_write_byte(uint32_t, uint8_t, uint8_t);
        debug_on_wram_write_byte(wa, old, val); }
#endif
      snes->ramAdr = (wa + 1u) & 0x1ffffu;
      break;
    }
    case 0x81: {
      snes->ramAdr = (snes->ramAdr & 0x1ff00) | val;
      break;
    }
    case 0x82: {
      snes->ramAdr = (snes->ramAdr & 0x100ff) | (val << 8);
      break;
    }
    case 0x83: {
      snes->ramAdr = (snes->ramAdr & 0x0ffff) | ((val & 1) << 16);
      break;
    }
  }
}

uint16_t SwapInputBits(uint16_t x) {
  return joypad_auto_read_word(x);
}

/* Returns the master clocks actually consumed. Normally == clocks; less when
 * the walk LATCHES an IRQ, where it stops one clock past the comparator match
 * and leaves the remainder pending. An IRQ pre-empts: beam time between the
 * latch and the handler belongs to code the real CPU would only execute after
 * the handler returned, so walking it before the handler runs makes any split
 * the handler schedules close ahead land in the past (Gundam Wing schedules
 * VTIME=+2 lines from its line-21 handler; that split was lost ~85% of frames
 * and the gameplay demo rendered black at brightness 0). Once an IRQ is
 * already pending the beam must still progress: the CPU may have interrupts
 * masked while polling a later beam position. Hosts which need to hold the
 * beam during an interrupt handler use snes_beam_hold explicitly. */
/* The first line of vertical blank: 225, or 240 when SETINI bit 2 (overscan)
 * was set as line 225 began (ppu_checkOverscan latches it there; the value
 * holds for the rest of the field). Lines 0..224 are visible either way. */
uint32_t snes_vblank_line(const Snes *snes) {
  return snes->ppu && snes->ppu->frameOverscan ? 240u : 225u;
}

/* Line `v` is before the field's vertical blank. Both vblank lines (225, 240) are past every line before 225, so
 * the common case does not look at the PPU. */
static inline bool snes_before_vblank(const Snes *snes, uint32_t v) {
  return v < 225u || v < snes_vblank_line(snes);
}

/* The same for the line a read at beam line `v` sees: before the beam has
 * latched this field's overscan (it is still short of line 225), the live
 * SETINI bit is what the latch will take. */
static uint32_t snes_vblank_line_for_read(const Snes *snes) {
  if (!snes->ppu) return 225u;
  if (snes->vPos >= 225u) return snes->ppu->frameOverscan ? 240u : 225u;
  return PPU_overscan(snes->ppu) ? 240u : 225u;
}

/* Beam events at the start of line `v`. The picture's field boundary (the
 * raster journal, which draws lines 1..224) is always at 225; vertical blank
 * proper (RDNMI, the OAM address reload, interlace latch) is at the vblank
 * line. */
/* Event timeline (event_timeline.h), recorded where the events below are decided. */
extern void snes_event_log(uint64_t master, int kind, uint64_t a, uint64_t b) __attribute__((weak));
extern int snes_event_timeline_on(void) __attribute__((weak));
#define SNES_EVLOG(m, k, a, b) do { if (snes_event_log && snes_event_timeline_on()) snes_event_log((m), (k), (a), (b)); } while (0)
enum { EVK_AUTOJOY_START = 9, EVK_HDMA_SETUP = 7, EVK_HDMA_LINE = 8 }; /* = SnesEventKind in event_timeline.h */

void (*g_snes_nmi_enable_hook)(void);

static void snes_line_start_events(Snes *snes, uint32_t v) {
  if (v == 225u && snes->ppu) ppu_checkOverscan(snes->ppu);
  if (v == snes_vblank_line(snes)) {
    if (!s_rdnmi_beam_off) snes->rdnmiPending = true;
    if (snes->ppuBeamState && snes->ppu) ppu_handleVblank(snes->ppu);
  }
  if (v == 225u) ppu_rasterFieldBoundary();
}

/* The field's HDMA set-up where the host places the CPU's bus cycles
 * (g_snes_hdma_edge_hook): its tables load at the start of line 0, as before,
 * but the CPU takes the request at H = 12 + (the line's start clock & 7)
 * (bsnes CPU::scanline, hdmaSetupPosition), so its halt is charged there. The
 * channels' clocks waiting for that point, and the point; not saved: a state
 * saved in those few clocks loses the halt. */
static uint32_t s_hdma_setup_work, s_hdma_setup_h;

/* Clocks from the CPU clock to the master clock while a general DMA's slots are charged:
 * the slots go onto the clock of the instruction that started it, which the host advances
 * by the instruction's own cycles only after it. The cartridge's log of the DMA's slots is on that time, so is an HDMA
 * request that comes inside it (snes_hdma_halt). */
static uint64_t s_dma_note_lead;
static uint64_t s_dma_rf_left = UINT64_MAX, s_dma_rf_point;   /* the DMA's next refresh point and the slot clocks to it (below) */
static uint32_t s_dma_rf_logged;   /* clocks of the instruction's own refresh stall in the lead (below) */

static void snes_note_hdma_cycles(const Snes *snes, uint64_t halt_start, uint64_t base, uint32_t work, uint64_t halt_end);
static void snes_note_halt(const Snes *snes, uint64_t start, uint64_t length);

/* The CPU halt for HDMA work requested at `trigger`: placed by the host, or a
 * fixed 18 clocks of synchronization where it cannot place it. */
/* Where a halt that the beam walk notes late goes in the cartridge's log. The walk can be behind the CPU clock (a general DMA
 * charged whole, an instruction whose cycles are published before its sync), so the halt's own time can lie in cycles the log
 * already has; nothing published is moved (start order), the halt takes the bus where the log ends, all of it together (its
 * entries keep their places to each other). The clock is charged the halt at its own time all the same. */
static uint64_t snes_halt_log_start(const Snes *snes, uint64_t start) {
  const Cart *const c = snes->cart;
  return c && c->noteCpuCycle && c->logCount && start < c->logLastStart ? c->logEnd : start;
}

static void snes_dma_slot_cut(const Snes *snes, uint64_t at);
static void snes_dma_slot_resume(uint64_t halt_end);
static uint32_t snes_hdma_halt(const Snes *snes, uint64_t trigger, uint32_t work) {
  uint64_t start, startup;
  uint32_t preempted;
  if (work && g_snes_hdma_edge_hook && !snes->dma->dmaBusy &&
      g_snes_hdma_edge_hook(trigger, &start, &preempted)) {
    const uint32_t halt = (uint32_t)snes_dma_halt_clocks(start, work, preempted, &startup, NULL);
    const uint64_t at = snes_halt_log_start(snes, start);
    desync_halt_place(HALT_HDMA_EDGE, cpu_log_board_class(snes->cart), start, at);
    snes_note_halt(snes, at, halt);
    snes_note_hdma_cycles(snes, at, at + startup, work, at + halt);
    extern void interp_bridge_halt_done(uint64_t length) __attribute__((weak));
    if (interp_bridge_halt_done) interp_bridge_halt_done(halt);   /* what the halt cut off the instruction follows its entries */
    return halt;
  }
  if (work) {
    /* A request raised before the instruction being walked (inside an interrupt entry, say) takes the bus where that
     * instruction begins: the log is appended in start order, what lies before it is published. */
    extern uint64_t interp_bridge_halt_floor(void) __attribute__((weak));
    const uint64_t floor = interp_bridge_halt_floor ? interp_bridge_halt_floor() : 0u;
    /* inside a general DMA the request comes at the beam's clock; the DMA's slots lie in the log later by the lead of the
     * instruction that started it (with the CPU clock's charge); the refreshes the slots crossed are in that lead already (they are
     * charged at their own point, snes_dma_refresh_halt), so the audit's refresh shift is 0 */
    const uint64_t requested = desync_request_log_time(trigger, snes->dma->dmaBusy, s_master_clock_charge_hook ? s_dma_note_lead : 0u, 0u);
    if (snes->dma->dmaBusy) {
      trigger = requested;   /* the audit counts the floor and the log's end as moves, not the DMA's own lead */
      if (s_dma_rf_left != UINT64_MAX) s_dma_rf_left = s_dma_rf_left > work + 18u ? s_dma_rf_left - (work + 18u) : 0u;   /* the halt brings the refresh point nearer */
    }
    if (floor > trigger) trigger = floor;
    if (snes->dma->dmaBusy) snes_dma_slot_cut(snes, trigger);   /* the part of the slot in flight that lies before the halt comes first */
    const uint64_t at = snes_halt_log_start(snes, trigger);
    desync_halt_place(HALT_HDMA_REQ, cpu_log_board_class(snes->cart), requested, at);
    snes_note_halt(snes, at, work + 18u);
    snes_note_hdma_cycles(snes, at, at + 18u, work, at + work + 18u);
    if (snes->dma->dmaBusy) snes_dma_slot_resume(at + work + 18u);
  }
  return work ? work + 18u : 0u;
}

static uint32_t snes_advance_beam(Snes *snes, uint32_t clocks, bool check_irq,
                                uint64_t *hdma_clocks) {
  /* One NTSC scanline is 1364 clocks (alternate field line 240: 1360). Keep

   * the live beam counters moving while LLE code executes so SLHV/OPHCT/OPVCT
   * polling observes hardware time rather than a frame-frozen PPU.
   *
   * The CPU IRQ comparators run for the entire scanline/frame, including
   * vblank.  Keeping this here (instead of in the visible-line renderer) is
   * important for games such as Star Fox, which deliberately schedules an
   * H+V IRQ on scanline 228 and blocks until that IRQ completes an NMI task. */
  uint32_t h = snes->hPos;
  uint32_t v = snes->vPos;
  bool parity = snes->fieldParity;
  uint32_t len = snes_line_clocks(snes, v, parity);
  uint32_t consumed = 0;
  /* The field's vblank line. frameOverscan changes only where line 225 begins (snes_line_start_events), the one
   * place this is refreshed, so the loop does not read the PPU for it. */
  uint32_t vbl = v < 225u ? 225u : snes_vblank_line(snes);  /* before line 225 only "not yet" matters */
  while (clocks) {
    /* The short line's end-of-line match: the clock this line starts at. The walk stops one clock past it, as
     * for any match. */
    if (check_irq && !s_raster_irq_beam_off && h == 0u && snes_irq_short_end_match(snes, v, parity)) {
      snes->irqMatchMaster = snes->beamMasterLast + consumed;
      snes->inIrq = true;
      snes->dbgIrqLatches++;
      snes->dbgLatchedThisField = 1;
      h = 1u;
      consumed += 1u;
      snes->hPos = (uint16_t)h;
      snes->vPos = (uint16_t)v;
      snes->fieldParity = parity;
      snes->inVblank = v >= vbl;
      if (snes->dma && snes->dma->dmaBusy) {
        clocks -= 1u;
        continue;
      }
      return consumed;
    }
    uint32_t span = len - h;
    if (span > clocks) span = clocks;
    /* Only beam-owned HDMA needs an HBlank boundary. Frame-model hosts walk
     * those tables themselves, so their beam can cross HBlank in one span.
     * Keep the original split with an active automatic-read timer: an IRQ
     * below can consume only part of a span after that timer was charged. */
    if (check_irq && v < vbl && h < 1024u && span > 1024u - h &&
        snes->autoJoyTimer)
      span = 1024u - h;
    /* The DMA request is at master H=1104, independently of the legacy
     * HVBJOY compatibility boundary. See ares/sfc/cpu/timing.cpp::scanline. */
    if (check_irq && !snes->hdmaBeamOff && v < vbl &&
        h < 1104u && span > 1104u - h)
      span = 1104u - h;
    if (check_irq && s_hdma_setup_work && v == 0u && h < s_hdma_setup_h &&
        span > s_hdma_setup_h - h)
      span = s_hdma_setup_h - h;

    /* Automatic joypad polling begins at vblank and keeps HVBJOY.0 asserted
     * for roughly 4224 master clocks.  The input registers are already backed
     * by the current controller snapshot; this timer supplies the missing
     * architectural start/busy/complete handshake. */
    if (snes->autoJoyRead && v == vbl && h == 0u) {
      SNES_EVLOG(snes->beamMasterLast + consumed, EVK_AUTOJOY_START, v, 0);
      snes->autoJoyTimer = 4224;
      /* The automatic read latches the pads and clocks them 16 times. With a
       * multitap that is load-bearing: it leaves the selected bank's shift
       * counter on the 17th (connection) bit, which is where the documented
       * five-player sequence reads it from. */
      joypad_auto_read(snes);
    }
    uint16_t joy_timer_before = snes->autoJoyTimer;
    if (snes->autoJoyTimer)
      snes->autoJoyTimer = span >= snes->autoJoyTimer
          ? 0 : (uint16_t)(snes->autoJoyTimer - span);
    if (check_irq && !s_raster_irq_beam_off &&
        (snes->hIrqEnabled || snes->vIrqEnabled)) {
      bool line_matches = !snes->vIrqEnabled || v == snes->vTimer;
      uint32_t target = SNES_IRQ_TARGET_H(snes);
      /* Overshoot detection, exact. We are ON the target line but the beam is
       * already PAST the target column, so the window test below cannot fire
       * and the walk will leave this line without an interrupt. That is a lost
       * match, and it is invisible to any external probe: the comparator stays
       * armed and the beam keeps moving, which looks identical to a scene that
       * simply has no split there.
       *
       * Deduplicated per (field, target): the span loop can visit one line in
       * several iterations, and a repeat is the same miss, not a new one. */
      if (line_matches && target < len && target < h &&
          !snes->dbgLatchedThisField &&
          snes->dbgMissDedupe != (uint32_t)((v << 16) | target)) {
        snes->dbgMissDedupe = (uint32_t)((v << 16) | target);
        snes->dbgIrqOvershot++;
        snes->dbgLastOvershotLine = (uint16_t)v;
        snes->dbgLastOvershotBy = (uint16_t)(h - target);
      }
      if (line_matches && target < len && target >= h && target < h + span &&
          !snes_irq_match_blocked(v, target, len)) {
        uint32_t upto = target - h + 1u;   /* stop one clock past the match */
        snes->irqMatchMaster = snes->beamMasterLast + consumed + (target - h);
        snes->inIrq = true;
        snes->dbgIrqLatches++;
        snes->dbgLatchedThisField = 1;
        h += upto;
        consumed += upto;
        if (h >= len) {
          h = 0; v++; if (v >= 262u) { v = 0; parity = !parity; }
          len = snes_line_clocks(snes, v, parity);
          snes_line_start_events(snes, v);
          vbl = snes_vblank_line(snes);
          if (v == 0u) snes->rdnmiPending = false;
        }
        snes->hPos = (uint16_t)h;
        snes->vPos = (uint16_t)v;
        snes->fieldParity = parity;
        snes->inVblank = v >= vbl;
        /* General DMA halts the CPU. Latch the IRQ, but finish the physical
         * transfer before the CPU can dispatch its handler. Outside DMA the
         * existing instruction preemption/debt contract is unchanged. */
        if (snes->dma && snes->dma->dmaBusy) {
          /* This walk continues immediately; charge just the consumed part,
           * rather than charging the rest of this span again on continuation.
           * Non-DMA hosts retain their existing partial-span timer policy. */
          snes->autoJoyTimer = upto >= joy_timer_before
              ? 0 : (uint16_t)(joy_timer_before - upto);
          clocks -= upto;
          continue;
        }
        return consumed;
      }
    }

    h += span;
    clocks -= span;
    consumed += span;
    /* Beam-timeline HDMA (upstream #16), gated: a frame-model host whose
     * render loop walks the real HDMA tables per line clears
     * hdmaBeamEnabled, or every table is consumed twice per frame.
     *
     * The gate landed beside the ungated call it was meant to replace
     * (2026-08-28), so it gated nothing: with the beam owning HDMA every
     * table was consumed TWICE per HBlank, and a host that walks the tables
     * itself got the beam's pass on top of its own. Measured in Super
     * Metroid's Ceres shaft, that second pass re-ran channel 3's BG-mode
     * split from the frame's first entry while the host's raster loop had
     * already advanced to the second: about one frame in eighty rendered the
     * mode-7 shaft in mode 1, a full screen of garbage under an intact HUD.
     * It fired from inside guest register writes, because those sync the
     * master clock and the beam advance runs HDMA. One call, gated. */
    if (check_irq && !snes->hdmaBeamOff && v < vbl && h == 1104u) {
      /* Transfers observe this edge, not the previous sync's beam position.
       * Their PPU journal entries and port observers need the actual line. */
      snes->hPos = (uint16_t)h;
      snes->vPos = (uint16_t)v;
      /* The CPU's synchronization around the transfer, as for a general DMA
       * (snes_dma_halt_clocks), where the host knows the CPU's bus cycles. */
      s_walk_edge_master = snes->beamMasterLast + consumed;
      s_walk_edge_on = true;
      const uint32_t work = snes_hdma_halt(snes, snes->beamMasterLast + consumed,
                                           dma_doHdmaWork(snes->dma));
      s_walk_edge_on = false;
      SNES_EVLOG(snes->beamMasterLast + consumed, EVK_HDMA_LINE, v, work);
      if (hdma_clocks) *hdma_clocks += work;
    }
    if (check_irq && s_hdma_setup_work && v == 0u && h == s_hdma_setup_h) {
      s_walk_edge_master = snes->beamMasterLast + consumed;
      s_walk_edge_on = true;
      const uint32_t work = snes_hdma_halt(snes, snes->beamMasterLast + consumed, s_hdma_setup_work);
      s_walk_edge_on = false;
      SNES_EVLOG(snes->beamMasterLast + consumed, EVK_HDMA_SETUP, work, 0);
      s_hdma_setup_work = 0;
      if (hdma_clocks) *hdma_clocks += work;
    }
    if (h >= len) {

      h = 0;
      v++;
      snes_line_start_events(snes, v);
      vbl = snes_vblank_line(snes);
      if (v >= 262u) {
        v = 0;
        parity = !parity;
        snes->rdnmiPending = false;
        if (check_irq && !snes->hdmaBeamOff) {
          snes->hPos = (uint16_t)h;
          snes->vPos = (uint16_t)v;
          if (g_snes_hdma_edge_hook) {
            const uint64_t line0 = snes->beamMasterLast + consumed;
            s_hdma_setup_work = dma_initHdmaWork(snes->dma);
            s_hdma_setup_h = 12u + (uint32_t)(line0 & 7u);
          } else {
            uint32_t work = dma_initHdmaWithClocks(snes->dma);
            if (hdma_clocks) *hdma_clocks += work;
          }
        }
        /* End of field. Armed the whole way round and nothing latched means
         * the beam swept past the target without firing — a LOST interrupt,
         * not a pending one. */
        if (check_irq && (snes->hIrqEnabled || snes->vIrqEnabled) &&
            !snes->dbgLatchedThisField) {
          snes->dbgIrqMissed++;
          snes->dbgLastMissedLine = snes->vTimer;
        }
        snes->dbgLatchedThisField = 0;
      }
      if (check_irq && snes->ppuBeamState && snes->ppu && v < 225u) {
        snes->hPos = (uint16_t)h;
        snes->vPos = (uint16_t)v;
        ppu_runLineState(snes->ppu, (int)v);
      }
      len = snes_line_clocks(snes, v, parity);
      if (v) s_hdma_setup_work = 0;  /* a set-up the walk could not stop at */

    }
  }
  snes->hPos = (uint16_t)h;
  snes->vPos = (uint16_t)v;
  snes->fieldParity = parity;
  snes->inVblank = v >= vbl;
  return consumed;
}

void snes_advance_master_cycles(Snes *snes, uint32_t clocks) {
  bool syncing = snes->cpuClockSyncing;
  snes->cpuClockSyncing = true;
  uint32_t consumed = snes_advance_beam(snes, clocks, true, NULL);
  snes->beamMasterLast += consumed;
  snes->cpuClockSyncing = syncing;
}

/* Master clocks from the beam's current position to the start of scanline
 * `line` in the CURRENT or next field. Zero when already exactly there.
 *
 * A frame-model host needs this to put its frame boundary on the PPU's field
 * boundary. Without it the host's "one frame" is a fixed 357368-clock budget
 * measured from wherever the previous frame happened to stop, so the phase
 * between the host frame and the PPU field is arbitrary and drifts. NMI then
 * arrives at a random scanline instead of at vblank, and any split the NMI
 * schedules for an early line can already be behind the beam — which is a
 * silently lost interrupt, because the comparator is a window test. Measured
 * on Gundam Wing: NMI arrived at line 18 on the first attract loop and lines
 * 30/34 on later ones, and from the moment it passed line 21 the raster chain
 * lost its first link on every single frame. */
uint32_t snes_master_clocks_until_line(const Snes *snes, uint32_t line) {
  uint32_t h, v, lines;
  if (!snes || line >= 262u) return 0;
  h = snes->hPos;
  v = snes->vPos;
  if (v == line && h == 0u) return 0;
  lines = (line > v) ? (line - v) : (262u - v + line);
  return (uint32_t)snes_clocks_to_line_ahead(snes, lines);
}

uint32_t snes_master_clocks_until_irq(const Snes *snes) {
  if (!snes) return 0;
  if (snes->inIrq) return 0;                       /* already pending */
  if (!snes->hIrqEnabled && !snes->vIrqEnabled) return 0;

  uint32_t h = snes->hPos;
  uint32_t v = snes->vPos;
  uint32_t target_h = SNES_IRQ_TARGET_H(snes);
  if (target_h >= 1364u) return 0;                 /* unreachable H target */

  if (!snes->vIrqEnabled) {
    /* H-only: fires every line — later this line, or on the next. The match at the last dot of the field's
     * last line is dropped (snes_irq_match_blocked): the one after it. */
    if (target_h > h && !snes_irq_match_blocked(v, target_h, snes_line_clocks(snes, v, snes->fieldParity)))
      return target_h - h;
    uint64_t d = snes_clocks_to_line_ahead(snes, 1) + target_h;
    if (snes_irq_match_blocked((v + 1u) % 262u, target_h, 1364u)) d += 1364u;
    return (uint32_t)d;
  }

  {
    /* V (with or without H): one match per field, at (vTimer, target_h). */
    uint32_t target_v = snes->vTimer;
    uint32_t lines;
    uint64_t d;
    if (target_v >= 262u) return 0;
    if (snes_irq_match_blocked(target_v, target_h, 1364u)) return 0;   /* dropped every field */
    if (target_v > v)      lines = target_v - v;
    else if (target_v < v) lines = 262u - v + target_v;
    else                   lines = (target_h > h) ? 0u : 262u;
    /* lines==0 implies target_h>h, so this stays positive; every other branch
       adds at least a whole line, so the subtraction cannot underflow. */
    d = snes_clocks_to_line_ahead(snes, lines) + (uint64_t)target_h;
    return d > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)d;
  }
}

/* The H/V comparator matches at the beam's own position: the walk has not
 * latched it yet (it latches on its next clock), and
 * snes_master_clocks_until_irq reports the match after it instead. */
bool snes_irq_match_at_beam(const Snes *snes) {
  if (!snes || snes->inIrq || (!snes->hIrqEnabled && !snes->vIrqEnabled)) return false;
  if (snes->hPos == 0u && snes_irq_short_end_match(snes, snes->vPos, snes->fieldParity)) return true;
  const uint32_t target_h = SNES_IRQ_TARGET_H(snes);
  if (snes->hPos != target_h) return false;
  if (snes->vIrqEnabled && snes->vPos != snes->vTimer) return false;
  return !snes_irq_match_blocked(snes->vPos, target_h,
                                 snes_line_clocks(snes, snes->vPos, snes->fieldParity));
}

/* ── beam hold ─────────────────────────────────────────────────────────────
 * While set, snes_sync_master_clock is a no-op: the beam stays where it is and
 * the CPU-time delta simply accumulates, to be walked on the first sync after
 * release.
 *
 * Why this exists: a raster-IRQ handler on silicon runs within ~tens of master
 * clocks of the latch — the beam barely moves before the handler's register
 * writes land. This runtime cannot pre-empt AOT-compiled code mid-function, so
 * by the time a handler is dispatched, master_cycles already carries scanlines
 * of mainline execution the real CPU would have performed AFTER the handler.
 * Letting the beam walk through that inflated delta DURING the handler makes
 * the handler appear scanlines long, and any split it schedules close ahead
 * (Gundam Wing: VTIME=+2 lines from the line-21 handler) lands in the past and
 * never fires. Holding the beam for the handler's duration models the truth —
 * handlers are short — rather than the artefact.
 *
 * While held, beam-position reads ($2137/$4212) return the latch-point line;
 * that is exactly what a real handler racing its own splits would observe. */
static int s_beam_hold;

void snes_beam_hold(int hold) { s_beam_hold = hold; }

static void snes_sync_clock(Snes *snes, uint64_t master_clock, bool executing,
                            bool follow_stalls) {
  if (s_beam_hold || snes->cpuClockSyncing) return;
  if (master_clock < snes->beamMasterLast) {
    snes->beamMasterLast = master_clock;
    return;
  }
  uint64_t delta=master_clock-snes->beamMasterLast;
  snes->cpuClockSyncing = true;
  while(delta) {
    uint32_t chunk=delta>UINT32_MAX?UINT32_MAX:(uint32_t)delta;
    uint64_t before=snes->beamMasterLast;
    uint64_t work = 0;
    uint32_t consumed = snes_advance_beam(snes, chunk, true, &work);
    snes->beamMasterLast += consumed;
    if (executing && work) {
      /* Charge actual live events once, through the same host CPU owner as
       * general DMA. Its eager sync is suppressed by cpuClockSyncing; the
       * outer walk owns the new elapsed time and any IRQ preemption/debt. */
      if (s_master_clock_charge_hook) s_master_clock_charge_hook(snes, work);
      if (follow_stalls) master_clock += work;
    }
    /* A short walk means an IRQ latched (or is still pending): the beam
     * pre-empts there. The remaining delta stays owed and is walked on the
     * first sync after the handler has been taken. */
    if (snes->beamMasterLast - before < chunk)
      break;
    delta=master_clock-snes->beamMasterLast;
  }
  snes->cpuClockSyncing = false;
}

/* The clock where the field's HDMA set-up halts the CPU, while that halt is
 * still to come: the beam is on line 0 before the point (H = 12 + the line's
 * start clock & 7) and the walk has loaded the channels but not yet charged the
 * request. 0 when none is pending. */
static uint64_t snes_hdma_setup_point(const Snes *snes) {
  if (!s_hdma_setup_work || snes->vPos != 0u || snes->hPos > s_hdma_setup_h) return 0;
  return snes->beamMasterLast + (s_hdma_setup_h - snes->hPos);
}

/* The next point where the beam walk can run HDMA at all: this line's H=1104
 * point on a visible line, else the next line start. Never later than
 * snes_next_beam_stall and O(1) without looking at the channels, for a caller
 * that checks every instruction and can afford a walk that charges nothing. */
uint64_t snes_next_beam_point(const Snes *snes) {
  if (snes->hdmaBeamOff) return UINT64_MAX;
  const uint32_t h = snes->hPos;
  const uint64_t setup = snes_hdma_setup_point(snes);
  if (setup) return setup;
  if (snes_before_vblank(snes, snes->vPos) && h < 1104u) return snes->beamMasterLast + (1104u - h);
  const uint32_t len = snes_line_clocks(snes, snes->vPos, snes->fieldParity);
  return snes->beamMasterLast + (h < len ? len - h : 0u);
}

/* The beam walk stalls the CPU only where snes_advance_beam runs HDMA work
 * that costs clocks: the H=1104 point of a visible line when a channel will
 * transfer or load there (enabled, and pending its first load or not
 * terminated), and the start of line 0 when a channel is enabled (the field's
 * set-up; where the host places the CPU's bus cycles, the set-up's halt comes
 * at H = 12 + the line's start clock & 7 and, once the walk is on line 0, is
 * the stall ahead until it is charged). Channel state changes between those points only through register
 * writes, which sync the beam themselves, so the answer holds until the next
 * walk or write. */
uint64_t snes_next_beam_stall(const Snes *snes) {
  const Dma *dma = snes->dma;
  if (snes->hdmaBeamOff || !dma) return UINT64_MAX;
  bool enabled = false, live = false;
  for (int i = 0; i < 8; i++) {
    const DmaChannel *ch = &dma->channel[i];
    if (!ch->hdmaActive) continue;
    enabled = true;
    if (!ch->terminated || (dma->hdmaPendingInit & (1u << i))) { live = true; break; }
  }
  if (!enabled) return UINT64_MAX;
  const uint64_t setup = snes_hdma_setup_point(snes);
  if (setup) return setup;
  const uint32_t v = snes->vPos, h = snes->hPos;
  if (live && snes_before_vblank(snes, v) && h < 1104u) return snes->beamMasterLast + (1104u - h);
  if (live && snes_before_vblank(snes, v + 1u))
    return snes->beamMasterLast + snes_clocks_to_line_ahead(snes, 1) + 1104u;
  return snes->beamMasterLast + snes_clocks_to_line_ahead(snes, 262u - v);
}

void snes_sync_master_clock(Snes *snes, uint64_t master_clock) {
  snes_sync_clock(snes, master_clock, true, true);
}

void snes_sync_master_clock_parked(Snes *snes, uint64_t master_clock) {
  snes_sync_clock(snes, master_clock, false, false);
}

void snes_sync_master_clock_boundary(Snes *snes, uint64_t master_clock) {
  snes_sync_clock(snes, master_clock, true, false);
}

/* Clocks from the CPU clock to the master clock while a general DMA's slots are charged:
 * the slots go onto the clock of the instruction that started it, which the host advances
 * by the instruction's own cycles only after it. */


/* The S-CPU halts for `length` clocks from `start` (the cycles it had logged after that move later). */
static void snes_note_halt(const Snes *snes, uint64_t start, uint64_t length) {
  extern void interp_bridge_note_halt(uint64_t start, uint64_t length) __attribute__((weak));
  if (interp_bridge_note_halt) interp_bridge_note_halt(start, length);
  if (!snes->cart || !snes->cart->noteCpuCycle) return;
  cpu_log_append(snes->cart, start, length > 0xffffffffu ? 0xffffffffu : (uint32_t)length, 0,
                           SA1_CPU_CYCLE_HALT);
}

/* The bus is held by DMA/HDMA from `from` to `to` with nothing on a shared memory: the sync and alignment clocks before the
 * transfer, a channel's set-up, the tail that brings the CPU's next cycle back onto its grid. Logged as a DMA stretch on an
 * address no cart memory answers to, so the SA-1's view of the S-CPU's bus has no hole there (the ownership timeline,
 * designs/bus-ownership.md). */
#define SNES_DMA_HOLD_ADDRESS 0x002100u
static void snes_note_dma_hold(const Snes *snes, uint64_t from, uint64_t to) {
  if (!snes->cart || !snes->cart->noteCpuCycle || to <= from) return;
  cpu_log_append(snes->cart, from, to - from > 0xffffffffu ? 0xffffffffu : (uint32_t)(to - from),
                           SNES_DMA_HOLD_ADDRESS, SA1_CPU_CYCLE_DMA);
}
/* The bus slots of the HDMA work just done, starting at `base`, for the SA-1. The slots are the work's
 * bus cycles and end with it: a descriptor read that is two bytes long reaches 8 clocks past the work
 * where the table ends, but the CPU's next cycle begins right after the work (and the tail), so a slot
 * is cut at `work` clocks. */
static void snes_note_hdma_cycles(const Snes *snes, uint64_t halt_start, uint64_t base, uint32_t work, uint64_t halt_end) {
  if (!snes->cart || !snes->cart->noteCpuCycle) return;
  const DmaBusSlot *slots;
  const unsigned n = dma_hdma_bus_slots(&slots);
  uint64_t cursor = halt_start;   /* what the halt's logged stretches have reached */
  for (unsigned i = 0; i < n; i++) {
    if (slots[i].offset >= work) continue;
    const uint32_t length = slots[i].offset + slots[i].length > work ? work - slots[i].offset : slots[i].length;
    snes_note_dma_hold(snes, cursor, base + slots[i].offset);
    cpu_log_append(snes->cart, base + slots[i].offset, length, slots[i].address,
                             SA1_CPU_CYCLE_DMA);
    if (base + slots[i].offset + length > cursor) cursor = base + slots[i].offset + length;
  }
  snes_note_dma_hold(snes, cursor, halt_end);
}

static void snes_charge_dma_slot(Snes *snes, uint32_t clocks) {
  if (!clocks) return;
  g_snes_dma_charged += clocks;
  if (s_master_clock_charge_hook) s_master_clock_charge_hook(snes, clocks);
  else snes_sync_master_clock(snes, snes->beamMasterLast + clocks);
}

/* DRAM refresh inside a general DMA: a halt like the HDMA's. A refresh point that a slot reaches cuts that slot: the part of it before
 * the point, the refresh (40 clocks, published at the point and charged to the clock there), the rest of the slot. The clock stays
 * in hardware time during the DMA (the beam walk finds an HDMA point at its own byte), and the refresh watermark is moved past
 * the point, so the clock owes nothing for it afterwards (snes_refresh_charge).
 * s_dma_rf_left: clocks of slots until the next refresh point (in the log's time, hardware's), UINT64_MAX where the model has none;
 * a slot that does not reach it only counts down, so the check is one comparison per slot. An HDMA halt inside the DMA brings the point
 * nearer by its length (snes_hdma_halt). s_dma_rf_logged: the refresh stall the interpreted instruction that started the DMA has
 * published itself, as long as it published it (interp_bridge_sa1_log_shift): in the log's time already (the lead holds it), so it is
 * not published again, and the lead gives it up when the DMA charges it to the clock. */
enum { SNES_DRAM_REFRESH_CLOCKS = 40 };
extern uint64_t g_refresh_charged_upto __attribute__((weak));
static bool s_dma_watch;   /* this DMA runs on a board that keeps the log's order: an HDMA halt inside a slot cuts it */

static inline uint64_t snes_dma_clock(const Snes *snes) {
  extern uint64_t rtl_cpu_master_now(void);
  return s_master_clock_charge_hook ? rtl_cpu_master_now() + s_dma_note_lead : snes->beamMasterLast;   /* the log's time */
}

static void snes_dma_refresh_begin(const Snes *snes) {
  s_dma_rf_left = UINT64_MAX;
  s_dma_rf_logged = 0;
  if (!s_master_clock_charge_hook || !snes_refresh_at_beam()) return;
  extern uint64_t rtl_cpu_master_now(void);
  extern uint32_t interp_bridge_sa1_log_shift(void) __attribute__((weak));
  const uint64_t now = rtl_cpu_master_now(), at = now + s_dma_note_lead;
  uint64_t after = now - 1u;   /* the points the clock has not been charged for yet: after its watermark */
  if (&g_refresh_charged_upto && g_refresh_charged_upto && g_refresh_charged_upto <= now && now - g_refresh_charged_upto <= 4096u * 1364u)
    after = g_refresh_charged_upto;
  s_dma_rf_point = snes_next_refresh(snes, after);
  s_dma_rf_logged = interp_bridge_sa1_log_shift ? interp_bridge_sa1_log_shift() : 0u;
  s_dma_rf_left = s_dma_rf_point > at ? s_dma_rf_point - at : 0u;
}

/* The general DMA slot being charged (snes_dma_note_slot), for an HDMA request that comes during it (snes_hdma_halt). The slot's
 * stretch is logged after its charge, so an HDMA halt inside it would be logged before the part of the slot that lies before it.
 * The halt is a first-class entry at its cycle and cuts the slot: the part before it is logged first (snes_dma_slot_cut), the rest
 * after the halt's entries (snes_dma_slot_resume). */
static struct { bool on, cut; uint64_t cursor; uint32_t left, address; } s_dma_slot;

/* An HDMA halt at `at` (the log's time) inside the slot being charged: log the part of the slot before it.
 * The slot's charge has advanced the clock by its clocks (and the HDMA's own halt is charged after this walk), so where the slot
 * began is `clocks` back from the clock now, found here, not before every slot. */
static void snes_dma_slot_cut(const Snes *snes, uint64_t at) {
  if (!s_dma_slot.on) return;
  if (!s_dma_slot.cut) {
    s_dma_slot.cursor = snes_dma_clock(snes) - s_dma_slot.left;
    s_dma_slot.cut = true;
  }
  if (at > s_dma_slot.cursor && s_dma_slot.left) {
    uint64_t part = at - s_dma_slot.cursor;
    if (part > s_dma_slot.left) part = s_dma_slot.left;
    cpu_log_append(snes->cart, s_dma_slot.cursor, (uint32_t)part, s_dma_slot.address, SA1_CPU_CYCLE_DMA);
    s_dma_slot.left -= (uint32_t)part;
  }
}
/* The halt's entries are logged and end at `halt_end`: the rest of the slot follows them. */
static void snes_dma_slot_resume(uint64_t halt_end) {
  if (!s_dma_slot.on) return;
  s_dma_slot.cursor = halt_end;
}

/* A general DMA byte slot (or part of one): charged, and noted at the A-bus address it uses. */
static void snes_dma_piece(Snes *snes, uint32_t clocks, uint32_t address) {
  snes_charge_dma_slot(snes, clocks);
  if (!snes->cart || !snes->cart->noteCpuCycle) return;
  cpu_log_append(snes->cart, snes_dma_clock(snes) - clocks, clocks, address, SA1_CPU_CYCLE_DMA);
}
/* The same on a board that keeps the log's order: an HDMA halt inside the slot cuts it (snes_dma_slot_cut). A DMA on such a board
 * takes this one (s_dma_watch, chosen once per DMA), so the other boards' slots carry no check. */
static void snes_dma_piece_watched(Snes *snes, uint32_t clocks, uint32_t address) {
  s_dma_slot.on = true; s_dma_slot.cut = false; s_dma_slot.left = clocks; s_dma_slot.address = address;
  snes_charge_dma_slot(snes, clocks);
  s_dma_slot.on = false;
  if (s_dma_slot.cut) {   /* the rest of the slot follows the halt */
    if (s_dma_slot.left && snes->cart && snes->cart->noteCpuCycle) cpu_log_append(snes->cart, s_dma_slot.cursor, s_dma_slot.left, address, SA1_CPU_CYCLE_DMA);
    return;
  }
  if (!snes->cart || !snes->cart->noteCpuCycle) return;
  cpu_log_append(snes->cart, snes_dma_clock(snes) - clocks, clocks, address, SA1_CPU_CYCLE_DMA);
}
/* The refresh at its point: published (unless the instruction that started the DMA published it), charged, and the watermark moved
 * past it. Outside the slot's cut window, so an HDMA request that lands in it waits for its end (the log's end). */
static void snes_dma_refresh_halt(Snes *snes, uint32_t address, bool pre) {
  if (snes->cart && snes->cart->noteCpuCycle) {
    if (pre && s_dma_rf_logged) { s_dma_note_lead -= s_dma_rf_logged; s_dma_rf_logged = 0; }   /* in the log's time already; the clock now has it too */
    else cpu_log_append(snes->cart, snes_dma_clock(snes), SNES_DRAM_REFRESH_CLOCKS, address, SA1_CPU_CYCLE_REFRESH);
  }
  s_master_clock_charge_hook(snes, SNES_DRAM_REFRESH_CLOCKS);
  if (&g_refresh_charged_upto) {
    extern uint64_t rtl_cpu_master_now(void);
    const uint64_t c = rtl_cpu_master_now();
    g_refresh_charged_upto = c > s_dma_rf_point ? c : s_dma_rf_point;
  }
}
/* A slot that reaches the refresh point (or one already due): in parts around the refreshes it crosses. */
static void snes_dma_slot_split(Snes *snes, uint32_t clocks, uint32_t address) {
  while (clocks && clocks >= s_dma_rf_left) {
    const uint32_t part = (uint32_t)s_dma_rf_left;
    if (part) {
      if (s_dma_watch) snes_dma_piece_watched(snes, part, address); else snes_dma_piece(snes, part, address);
      clocks -= part;
    }
    snes_dma_refresh_halt(snes, address, part == 0);
    s_dma_rf_point = snes_next_refresh(snes, s_dma_rf_point);
    const uint64_t at = snes_dma_clock(snes);
    s_dma_rf_left = s_dma_rf_point > at ? s_dma_rf_point - at : 0u;
  }
  if (clocks) {
    s_dma_rf_left -= clocks;
    if (s_dma_watch) snes_dma_piece_watched(snes, clocks, address); else snes_dma_piece(snes, clocks, address);
  }
}
static void snes_dma_note_slot(Snes *snes, uint32_t clocks, uint32_t address) {
  if (__builtin_expect(clocks >= s_dma_rf_left, 0)) { snes_dma_slot_split(snes, clocks, address); return; }
  s_dma_rf_left -= clocks;
  snes_dma_piece(snes, clocks, address);
}
static void snes_dma_note_slot_watched(Snes *snes, uint32_t clocks, uint32_t address) {
  if (!clocks) return;
  if (__builtin_expect(clocks >= s_dma_rf_left, 0)) { snes_dma_slot_split(snes, clocks, address); return; }
  s_dma_rf_left -= clocks;
  snes_dma_piece_watched(snes, clocks, address);
}
static void snes_dma_byte_slot(Snes *snes, uint32_t clocks) { snes_dma_note_slot(snes, clocks, dma_slot_address(snes->dma)); }
static void snes_dma_byte_slot_watched(Snes *snes, uint32_t clocks) { snes_dma_note_slot_watched(snes, clocks, dma_slot_address(snes->dma)); }
/* The set-up and tail of a general DMA: the bus is held, nothing on a shared memory (snes_note_dma_hold). */
static void snes_dma_hold_slot(Snes *snes, uint32_t clocks) {
  if (s_dma_watch) snes_dma_note_slot_watched(snes, clocks, SNES_DMA_HOLD_ADDRESS);
  else snes_dma_note_slot(snes, clocks, SNES_DMA_HOLD_ADDRESS);
}

/* The bits a CPU read of an internal register drives. The others are not
 * connected and read as the CPU's data bus (open bus): $4200-$420F are
 * write-only, $4016 drives the two data lines of port 1, $4017 those of port
 * 2 and its tied-high bits 2-4, $4210 the NMI flag and CPU version, $4211 the
 * IRQ flag, $4212 the VBlank, HBlank and auto-joypad bits. */
uint8_t snes_reg_driven_bits(uint16_t adr) {
  switch(adr) {
    case 0x4016: return 0x03;
    case 0x4017: return 0x1f;
    case 0x4210: return 0x8f;
    case 0x4211: return 0x80;
    case 0x4212: return 0xc1;
    default: return adr >= 0x4213 && adr < 0x4220 ? 0xff : 0x00;
  }
}

/* A CPU read of $4016/$4017 or $4200-$421F: the register's driven bits, the
 * data bus in the rest. */
uint8_t snes_readRegOpenBus(Snes* snes, uint16_t adr, uint8_t open_bus) {
  const uint8_t driven = snes_reg_driven_bits(adr);
  return (uint8_t)((snes_readReg(snes, adr) & driven) | (open_bus & ~driven));
}

/* Hardware multiply/divide ($4202-$4206, results $4214-$4217). One step runs
 * per S-CPU cycle (bus or internal), eight for a multiply and sixteen for a
 * divide (bsnes cpu-io.cpp:163-192 starts them, timing.cpp:143-168 steps them).
 * The live RDMPY/RDDIV are multiplyResult/divideResult. A read sees the steps
 * of the cycles before its own, a write those plus its own cycle's (the step
 * comes before a write and after a read); the operation starts in the write
 * cycle after its step, so the first step is the next cycle's.
 *
 * The steps are counted in S-CPU cycles, as the interpreter runs them
 * (interp_bridge_access_cycle), so slow and I/O cycles, DMA and HDMA halts
 * (no cycle runs) and DRAM refresh (not counted: bsnes steps five more times
 * there each line) come out as on the CPU. Compiled code does not number its
 * cycles: an operation it starts, or any access it makes, settles the
 * operation. */
#define SNES_ALU_NO_CYCLE UINT64_MAX

static void snes_alu_step(Snes *snes) {
  snes->aluCtr--;
  if (snes->aluKind == 1) {
    if (snes->divideResult & 1) snes->multiplyResult = (uint16_t)(snes->multiplyResult + snes->aluShift);
    snes->divideResult >>= 1;
    snes->aluShift <<= 1;
  } else {
    snes->divideResult = (uint16_t)(snes->divideResult << 1);
    snes->aluShift >>= 1;
    if (snes->multiplyResult >= snes->aluShift) {
      snes->multiplyResult = (uint16_t)(snes->multiplyResult - snes->aluShift);
      snes->divideResult |= 1;
    }
  }
  if (!snes->aluCtr) snes->aluKind = 0;
}

static void snes_alu_settle(Snes *snes) {
  while (snes->aluCtr) snes_alu_step(snes);
}

/* The S-CPU cycle number of the register access at `adr`, or false if unknown. */
static bool snes_alu_access_cycle(uint16_t adr, uint64_t *at) {
  extern uint64_t interp_bridge_access_cycle(uint16_t adr, uint64_t fallback);
  const uint64_t cycle = interp_bridge_access_cycle(adr, SNES_ALU_NO_CYCLE);
  if (cycle == SNES_ALU_NO_CYCLE) return false;
  *at = cycle;
  return true;
}

/* The master clock of the access at `adr` (the stall of a DRAM refresh point reached before it included), the clock
 * its instruction began at and how far into the instruction it is; false if unknown. */
static bool snes_alu_access_clock(Snes *snes, uint16_t adr, uint64_t *at, uint64_t *insn, uint32_t *lead) {
  extern uint64_t rtl_cpu_master_now(void);
  extern uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback);
  *lead = interp_bridge_access_lead(adr, 0xffffffffu);
  if (*lead == 0xffffffffu) return false;
  *insn = rtl_cpu_master_now();
  *at = *insn + *lead + snes_refresh_stall(snes, *insn, *lead);
  return true;
}

/* DRAM refresh points reached after clock `from` and before the access (bsnes steps the unit five more times in
 * each): those before the access's instruction began (their stalls are in the clock already) and the one inside it. */
static uint32_t snes_alu_refreshes_before(Snes *snes, uint64_t from, uint64_t insn, uint32_t lead) {
  if (!snes_refresh_at_beam()) return 0;
  uint32_t n = 0;
  uint64_t p = snes_next_refresh(snes, from);
  while (p < insn && n < 4u) { n++; p = snes_next_refresh(snes, p); }
  if (p >= insn && p <= insn + lead) n++;
  return n < 4u ? n : 4u;
}

/* Run the steps that have happened before this access. aluEpoch is the cycle
 * whose step ran last (the starting write's, which runs none). */
static void snes_alu_sync(Snes *snes, uint16_t adr, bool is_write) {
  if (!snes->aluCtr) return;
  uint64_t at, clk, insn;
  uint32_t lead;
  if (!snes_alu_access_cycle(adr, &at) || at < snes->aluEpoch || !snes_alu_access_clock(snes, adr, &clk, &insn, &lead)) {
    snes_alu_settle(snes);
    return;
  }
  uint64_t last = is_write ? at : at - 1;
  uint64_t n = last > snes->aluEpoch ? last - snes->aluEpoch : 0;
  snes->aluEpoch += n;
  const uint32_t refreshes = snes_alu_refreshes_before(snes, snes->aluStartClock, insn, lead);
  if (refreshes > snes->aluRefreshes) { n += 5u * (refreshes - snes->aluRefreshes); snes->aluRefreshes = (uint8_t)refreshes; }
  if (n > snes->aluCtr) n = snes->aluCtr;
  while (n--) snes_alu_step(snes);
}

static void snes_alu_start(Snes *snes, uint16_t adr, uint8_t kind, uint8_t steps) {
  uint64_t clk, insn;
  uint32_t lead;
  snes->aluKind = kind;
  snes->aluCtr = steps;
  snes->aluRefreshes = 0;
  if (!snes_alu_access_cycle(adr, &snes->aluEpoch) || !snes_alu_access_clock(snes, adr, &clk, &insn, &lead)) {
    snes_alu_settle(snes);
    return;
  }
  snes->aluStartClock = clk;
}

/* Result reads of the multiply/divide unit and how many came before it finished (a partial result), with the PC of the first few. */
static uint64_t s_alu_reads, s_alu_early[3];   /* [1] multiply, [2] divide */
static uint32_t s_alu_early_pc[4];
static void snes_alu_note_read(Snes *snes) {
  extern uint32_t interp_bridge_current_pc24(void) __attribute__((weak));
  s_alu_reads++;
  if (!snes->aluCtr) return;
  const unsigned k = snes->aluKind == 2 ? 2u : 1u;
  if ((s_alu_early[1] + s_alu_early[2]) < 4u) s_alu_early_pc[s_alu_early[1] + s_alu_early[2]] = interp_bridge_current_pc24 ? interp_bridge_current_pc24() : 0u;
  s_alu_early[k]++;
}
void snes_alu_report(FILE *out) {
  fprintf(out, "{\"snesrecomp_alu\":{\"result_reads\":%llu,\"early_multiply\":%llu,\"early_divide\":%llu,\"first_early_pcs\":[",
          (unsigned long long)s_alu_reads, (unsigned long long)s_alu_early[1], (unsigned long long)s_alu_early[2]);
  const unsigned n = (unsigned)((s_alu_early[1] + s_alu_early[2]) < 4u ? (s_alu_early[1] + s_alu_early[2]) : 4u);
  for (unsigned i = 0; i < n; i++) fprintf(out, "%s\"%06X\"", i ? "," : "", (unsigned)s_alu_early_pc[i]);
  fprintf(out, "]}}\n");
}

/* $4212 bit 6 (H-blank) and bit 0 (the automatic joypad read) at the sample clock `at`, where the beam is (h, v): the one definition
 * the register read and snes_beam_status_next_change share. H-blank is H >= 1096 (dot 274, where bsnes sets the flag) or H < 4.
 * The automatic read runs from the first clock that is 128 past a multiple of 256 and at least 3 after the vblank line began, for
 * 4352 clocks (17 x 256; MesenCE InternalRegisters::autoReadClockStart), on the vblank line and the five after it. */
static bool snes_hblank_at(int64_t h) { return h >= 1096 || h < 4; }
static uint64_t snes_autojoy_start(const Snes *snes, uint64_t at, int64_t h, int v, int vbl) {
  (void)snes;
  const uint64_t from = at - (uint64_t)h - (uint64_t)(v - vbl) * 1364u + 3u;
  return from + (128u - from % 256u + 256u) % 256u;
}
static bool snes_autojoy_busy_at(const Snes *snes, uint64_t at, int64_t h, int v, int vbl) {
  if (!snes->autoJoyRead || v < vbl || v > vbl + 5) return false;
  const uint64_t start = snes_autojoy_start(snes, at, h, v, vbl);
  return at >= start && at < start + 4352u;
}

uint8_t snes_readReg(Snes* snes, uint16_t adr) {
  switch(adr) {
    case 0x4210: {
      uint8_t val = 0x2; // CPU version (4 bit)
      // Beam-driven hosts latch independently of NMITIMEN. Keep accepting
      // inNmi for existing frame hosts which explicitly deliver each NMI.
      val |= ((!s_rdnmi_beam_off && snes->rdnmiPending) || snes->inNmi) << 7;
      // Real hardware clears the NMI-pending latch on read. Without this
      // a stale `inNmi=true` would persist across NMI handler exit and
      // produce a spurious second-read=true if anything re-reads $4210
      // before the next NMI fires. (SMW happens to discard the loaded
      // value, but a hardware-correct read-clear costs one store and
      // is the right contract for game #2.)
      snes->inNmi = false;
      snes->rdnmiPending = false;
      return val;
    }
    case 0x4211: {
      /* TIMEUP is the IRQ line: up SNES_IRQ_LINE_DELAY clocks after the match. */
      extern uint64_t rtl_cpu_master_now(void);
      if (!snes_irq_line_up(snes, rtl_cpu_master_now())) return 0;
      uint8_t val = snes->inIrq << 7;
      snes->inIrq = false;
      return val;
    }
    case 0x4212: {
      // Static-recomp h/v-counter model: real hardware updates hPos every
      // dot-clock; recomp has no dot-clock, so each $4212 read advances
      // hPos by a fixed step. Calibrated so a typical busy-wait crosses
      // both edges in ~10-20 reads. Bit 6 = hblank (dots ~1024..1364 of
      // a 1364-dot scanline). See docs/VIRTUAL_HW_CONTRACT.md.
      /* Whole-program interpreter runs already advance the beam from every
       * opcode's measured master clocks. Applying the legacy static-recomp
       * polling tick as well doubles time in $4212 wait loops (SMRPG's boot
       * fades completed in half the reference frame count). Independently
       * clocked native reads have the same contract, without changing APU
       * ownership through g_interp_apu_driving. */
      extern int g_interp_apu_driving;
      if (!g_interp_apu_driving && !snes->cpuReadClocked)
        snes_advance_beam(snes, 64, false, NULL);
      // Bit 7 = vblank. The real frame loop drives vblank via inNmi, not
      // inVblank (inVblank is never set true), so on the static-recomp
      // path bit 7 must be SYNTHESIZED the same way bit 6 is — otherwise a
      // boot vblank-wait loop that polls $4212 bit 7 BEFORE the first NMI
      // (while the single host fiber is blocked in SwitchToFiber and real
      // frame timing is frozen) never sees the edge and spins forever
      // (Super Metroid I_RESET $00:843C: `LDA $4212 / BPL` x4 settle).
      // The synthetic advance shares the live beam helper, so IRQ and
      // auto-joypad edges remain coherent with the reported counters.
      uint8_t val = (snes->autoJoyTimer > 0);
      /* SNESRECOMP_HBLANK_EXACT (default: on with the master-clock APU
       * timeline, RtlApuUseMasterClock): bit 6 is H-blank at the read's
       * own clock (2 clocks into its bus cycle), H >= 1096 or H < 4. 1096 is
       * dot 274, where bsnes sets the flag; MesenCE's 1097 made a wait loop
       * polling $4212 exit one iteration late against bsnes-recorded movies.
       * 0: hPos >= 1024 at the beam's last sync. */
      static int hb_env = -2;
      if (hb_env == -2) { const char *e = getenv("SNESRECOMP_HBLANK_EXACT"); hb_env = e ? e[0] != '0' : -1; }
      extern bool rtl_apu_master_clock(void);
      const bool hb_exact = hb_env >= 0 ? hb_env : rtl_apu_master_clock();
      /* SNESRECOMP_HVBJOY_EXACT (default: on with the master-clock APU
       * timeline): bits 7 and 0 at the read's own clock as well, so no host
       * has to walk the beam ahead of the CPU to show an edge early. Bit 7:
       * the beam is on lines 225-261. Bit 0: the automatic joypad read runs
       * from the first master clock that is 128 past a multiple of 256 and
       * at least 3 after line 225 began, for 4352 clocks (17 x 256; MesenCE
       * InternalRegisters::autoReadClockStart). */
      static int vj_env = -2;
      if (vj_env == -2) { const char *e = getenv("SNESRECOMP_HVBJOY_EXACT"); vj_env = e ? e[0] != '0' : -1; }
      const bool vj_exact = vj_env >= 0 ? vj_env : rtl_apu_master_clock();
      if (hb_exact || vj_exact) {
        extern uint64_t rtl_cpu_master_now(void);
        extern uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback);
        const uint64_t start = rtl_cpu_master_now();
        const uint32_t lead = interp_bridge_access_lead(0x4212, 20);
        const uint64_t at = start + lead + snes_refresh_stall(snes, start, lead);
        int64_t h;
        int v;
        snes_beam_at_clock(snes, at, &h, &v, NULL);
        if (hb_exact) val |= snes_hblank_at(h) << 6;
        else val |= (snes->hPos >= 1024) << 6;
        if (vj_exact) {
          const int vbl = (int)snes_vblank_line_for_read(snes);
          const bool busy = snes_autojoy_busy_at(snes, at, h, v, vbl);
          val = (uint8_t)((val & ~1u) | busy | (v >= vbl) << 7);
          return val;
        }
      } else {
        val |= (snes->hPos >= 1024) << 6;
      }
      /* Before line 225 neither vblank line (225, 240) is reached: skip the PPU lookup. */
      val |= (snes->inVblank || (snes->vPos >= 225u && snes->vPos >= snes_vblank_line_for_read(snes))) << 7;
      return val;
    }
    case 0x4213:
      /* RDIO: readback of the $4201 output latch. Bit 6 is port 1's IOBit
       * and bit 7 is port 2's (which doubles as the PPU counter latch). */
      return joypad_read_iobit();
    case 0x4214:
      snes_alu_sync(snes, adr, false);
      snes_alu_note_read(snes);
      return snes->divideResult & 0xff;
    case 0x4215:
      snes_alu_sync(snes, adr, false);
      snes_alu_note_read(snes);
      return snes->divideResult >> 8;
    case 0x4216:
      snes_alu_sync(snes, adr, false);
      snes_alu_note_read(snes);
      return snes->multiplyResult & 0xff;
    case 0x4217:
      snes_alu_sync(snes, adr, false);
      snes_alu_note_read(snes);
      return snes->multiplyResult >> 8;
    case 0x4016:  /* JOYSER0 — manual joypad read, port 1. */
    case 0x4017:  /* JOYSER1 — manual joypad read, port 2. */
      /* $4016 bit 0 latches both ports; reads shift B through R, then 1s.
       * Bit 0 is Data1 and bit 1 is Data2 — a standard controller drives
       * Data1 only, a multitap drives both. */
      /* $4017 bits 2-4 are tied high. */
      return (uint8_t)(joypad_read_port(snes, adr - 0x4016) | (adr == 0x4017 ? 0x1c : 0));
    /* $4218/9 = port1 Data1, $421A/B = port2 Data1,
     * $421C/D = port1 Data2, $421E/F = port2 Data2. The Data2 pair is only
     * ever driven by a multitap; with none present they read 0 as before. */
    case 0x4218:
    case 0x4219:
    case 0x421a:
    case 0x421b:
    case 0x421c:
    case 0x421d:
    case 0x421e:
    case 0x421f:
      return joypad_auto_read_reg_addr(snes, adr);

    default: {
      return 0;
    }
  }
}

/* SNESRECOMP_REG_TRACE=1 turns on the ad-hoc register breadcrumbs below.
 * They are capped per run, so they are a boot-time aid, not a ring -- read
 * them as "the first N", never as "all of them". */
static int snes_reg_trace_enabled(void) {
  static int v = -1;
  if (v < 0) {
    const char *e = getenv("SNESRECOMP_REG_TRACE");
    v = (e && e[0] && e[0] != '0') ? 1 : 0;
  }
  return v;
}

/* The H/V IRQ condition (bsnes CPU::irqPoll's `irqValid`) for the given
 * settings, as bsnes evaluates it at master clock `at`: either enable bit set,
 * V (if enabled) equal to VTIME and H (if enabled) equal to the H match point,
 * both counters read SNES_IRQ_LINE_DELAY clocks behind `at`. With H disabled the
 * condition holds for the whole of line VTIME. */
static bool snes_irq_condition(const Snes *snes, bool h_en, bool v_en, uint16_t h_timer,
                               uint16_t v_timer, uint64_t at) {
  if (!h_en && !v_en) return false;
  int64_t h;
  int v;
  snes_beam_at_clock(snes, at - SNES_IRQ_LINE_DELAY, &h, &v, NULL);
  if (h == 0 && h_en && v == 241 && h_timer == 339u && (!v_en || v_timer == 240u) &&
      snes_line_clocks(snes, 240u, snes->fieldParity) == 1360u)
    return true;   /* the short line's end-of-line match (snes_irq_short_end_match) */
  if (v_en && v != (int)v_timer) return false;
  if (h_en && h != ((int64_t)h_timer + 1) * 4) return false;
  if (snes_irq_match_blocked((uint32_t)v, (uint32_t)h,
                            snes_line_clocks(snes, (uint32_t)v, snes->fieldParity)))
    return false;
  return true;
}

/* A write that changes the H/V IRQ settings ($4200, $4207-$420A) re-evaluates
 * the condition, and raises the IRQ when it has just become true (a rising edge
 * of the condition, as bsnes' `irqValid.raise`; a condition that was already
 * true and stays true raises nothing). The beam walk only matches a comparator
 * the beam has yet to cross, so this covers what it cannot: V-only enabled, or
 * VTIME moved, while the beam already is on the matching line.
 *
 * bsnes polls directly from the HTIME/VTIME writes, so the evaluation is at the
 * write's own clock; a $4200 write is only seen by the next regular poll
 * (H = 2 mod 4, at most 4 clocks later). The line then rises at that evaluation,
 * which is SNES_IRQ_LINE_DELAY clocks after the match the walk would have set.
 * The write has synced the beam, so beamMasterLast is the write's clock. */
static void snes_irq_reevaluate(Snes *snes, bool old_h_en, bool old_v_en, uint16_t old_h_timer,
                                uint16_t old_v_timer, bool wait_for_poll) {
  if (snes->inIrq || s_raster_irq_beam_off) return;
  uint64_t at = snes->beamMasterLast;
  if (wait_for_poll) {
    int64_t h;
    int v;
    snes_beam_at_clock(snes, at, &h, &v, NULL);
    at += (uint64_t)(((2 - (h & 3)) & 3) ? ((2 - (h & 3)) & 3) : 4);
  }
  if (snes_irq_condition(snes, old_h_en, old_v_en, old_h_timer, old_v_timer, at) ||
      !snes_irq_condition(snes, snes->hIrqEnabled, snes->vIrqEnabled, snes->hTimer,
                          snes->vTimer, at))
    return;
  snes->irqMatchMaster = at - SNES_IRQ_LINE_DELAY;
  snes->inIrq = true;
  snes->dbgIrqLatches++;
  snes->dbgLatchedThisField = 1;
}

static void snes_write_reg_apply(Snes *snes, uint16_t adr, uint8_t val);

void snes_writeReg(Snes* snes, uint16_t adr, uint8_t val) {
  const bool irq_reg = adr == 0x4200 || (adr >= 0x4207 && adr <= 0x420a);
  const bool old_h_en = snes->hIrqEnabled, old_v_en = snes->vIrqEnabled;
  const uint16_t old_h_timer = snes->hTimer, old_v_timer = snes->vTimer;
  snes_write_reg_apply(snes, adr, val);
  if (irq_reg)
    snes_irq_reevaluate(snes, old_h_en, old_v_en, old_h_timer, old_v_timer, adr == 0x4200);
}

static void snes_write_reg_apply(Snes *snes, uint16_t adr, uint8_t val) {
  switch(adr) {
    case 0x4016:
      joypad_write_strobe(snes, val);
      break;
    case 0x4200: {
      snes->autoJoyRead = val & 0x1;
      if(!snes->autoJoyRead) snes->autoJoyTimer = 0;
      snes->hIrqEnabled = val & 0x10;
      snes->vIrqEnabled = val & 0x20;
      /* Env-gated (SNESRECOMP_REG_TRACE). This printed unconditionally for
       * the first 20 writes of every run, in every build, which is both the
       * fprintf(stderr) the project's own rules forbid outright and an
       * actively misleading instrument: the counter runs out mid-session and
       * the line simply STOPS, which reads exactly like the guest having
       * stopped writing the register. It cost a real debugging session. */
      if (snes_reg_trace_enabled()) {
        static int nmi_log = 0;
        if (nmi_log < 20) {
          fprintf(stderr, "[CPU_W] $4200=$%02X (NMI=%d IRQ_h=%d IRQ_v=%d AJR=%d)\n",
                  val, (val >> 7) & 1, (val >> 4) & 1, (val >> 5) & 1, val & 1);
          nmi_log++;
        }
      }
      snes->nmiEnabled = val & 0x80;
      /* NMI enabled while RDNMI is set: the host's one event for a late NMI (rule 6: the change pulls the next stop to
       * now; nothing is tested per instruction). */
      if ((val & 0x80) && snes->rdnmiPending && g_snes_nmi_enable_hook) g_snes_nmi_enable_hook();
      if(!snes->hIrqEnabled && !snes->vIrqEnabled) {
        snes->inIrq = false;
      }
      /* A rising NMITIMEN.7 while RDNMI is still set (vblank, $4210 unread)
       * raises the NMI (bsnes nmitimenUpdate): hosts take it from
       * nmiEnabled && rdnmiPending, so nothing is latched here. A V-IRQ
       * enabled on its line is re-evaluated by snes_writeReg. */
      break;
    }
    case 0x4201: {
      if(!(val & 0x80) && snes->ppuLatch) {
        // latch the ppu
        ppu_read(g_ppu, 0x37);
      }
      snes->ppuLatch = val & 0x80;
      /* Bit 6 -> port 1 IOBit, bit 7 -> port 2 IOBit. A multitap uses its
       * port's line to select which pad pair it reports. */
      joypad_write_iobit(snes, val);
      break;
    }
    case 0x4202: {
      snes->multiplyA = val;
      break;  
    }
    case 0x4203: {
      /* A write while an operation runs only clears RDMPY; it does not
       * restart (bsnes cpu-io.cpp:163-164). Otherwise B:A is loaded into
       * RDDIV and shifted out, leaving B there once the steps are done. */
      snes_alu_sync(snes, adr, true);
      snes->multiplyResult = 0;
      if (snes->aluCtr) break;
      snes->divideResult = (uint16_t)(val << 8 | snes->multiplyA);
      snes->aluShift = val;
      snes_alu_start(snes, adr, 1, 8);
      break;
    }
    case 0x4204: {
      snes->divideA = (snes->divideA & 0xff00) | val;
      break;
    }
    case 0x4205: {
      snes->divideA = (snes->divideA & 0x00ff) | (val << 8);
      break;
    }
    case 0x4206: {
      /* RDMPY takes the dividend at once; the quotient is built a bit per
       * step in RDDIV, shifting out its old contents (bsnes
       * cpu-io.cpp:184-192). Ignored for starting while an operation runs. */
      snes_alu_sync(snes, adr, true);
      snes->multiplyResult = snes->divideA;
      if (snes->aluCtr) break;
      snes->aluShift = (uint32_t)val << 16;
      snes_alu_start(snes, adr, 2, 16);
      break;
    }
    case 0x4207: {
      snes->hTimer = (snes->hTimer & 0x100) | val;
      break;
    }
    case 0x4208: {
      snes->hTimer = (snes->hTimer & 0x0ff) | ((val & 1) << 8);
      break;
    }
    case 0x4209: {
      snes->vTimer = (snes->vTimer & 0x100) | val;
      /* Was this target programmed into the PAST? A raster chain schedules its
       * next split from inside the current one, so the new target is normally
       * a few lines ahead of the beam. If it is already behind, the comparator
       * cannot match until the counter wraps — and by then the NMI has reset
       * the chain, so the split is lost for good.
       *
       * This is the one failure an external probe cannot see: the comparator
       * stays armed, the beam keeps sweeping, nothing is "missed" on the target
       * line because the beam is never on it. It looks exactly like a scene
       * that simply has no split there. */
      /* Only while the beam is in the VISIBLE field. A target programmed
       * during vblank is for the next field and is legitimately "behind" the
       * current beam position — counting it would flag correct scheduling as a
       * fault, which is how an instrument invents a regression. */
      if (snes->vIrqEnabled && snes_before_vblank(snes, snes->vPos) &&
          snes->vTimer < snes->vPos) {
        snes->dbgTargetInPast++;
        snes->dbgLastPastTarget = snes->vTimer;
        snes->dbgLastPastBeam = snes->vPos;
      }
      break;
    }
    case 0x420a: {
      snes->vTimer = (snes->vTimer & 0x0ff) | ((val & 1) << 8);
      break;
    }
    case 0x420b: {
      /* Log DMA triggers */
      { static int dma420b_log = 0;
        if (snes_reg_trace_enabled() && val != 0 && dma420b_log < 30) {
          for (int ch = 0; ch < 8; ch++) {
            if (val & (1 << ch)) {
              DmaChannel *c = &snes->dma->channel[ch];
              fprintf(stderr, "[DMA_TRIG] ch%d bAdr=$%02X src=%02X:%04X size=$%04X\n",
                      ch, c->bAdr, c->aBank, c->aAdr, c->size);
            }
          }
          dma420b_log++;
        }
      }
      for (int ch = 0; ch < 8; ch++) {
        if (val & (1 << ch)) {
          DmaChannel *c = &snes->dma->channel[ch];
          ppudma_record_dma(ch, c->fromB, c->aBank, c->aAdr, c->bAdr, c->size);
        }
      }
      /* Account for the transfer's guest time. On hardware a
       * general-purpose DMA halts the CPU for ~8 master clocks per byte plus
       * small per-channel setup; this loop used to complete the whole
       * transfer in ZERO guest time. That is not a rounding error: a scene
       * load moves enough data that the free time let the loader finish its
       * lag blocks measurably earlier than hardware (33/46/32 frames vs
       * Mesen's 36/47/35 for the identical flow), which shifted the parity
       * of the pass that spawns the mechs — and the sprite hover (gated on
       * the pass counter) then paired with the wrong animation phase,
       * publishing Y±1 sprite tables hardware never shows. See
       * gundamwing-parity-root-cause. Legacy render-owned hosts retain that
       * bulk charge; beam-owned hosts advance the same real unit's slots so
       * concurrent HDMA and field cuts observe the payload in bus order. */
      {
        /* SNESRECOMP_DMA_ALIGN (default 1): hardware alignment
         * (snes_dma_halt_clocks), placed by where the write falls in the
         * CPU's bus cycles (g_snes_dma_edge_hook). 0 keeps the old flat
         * 12 + sum(8 + 8 n). SNESRECOMP_DMA_LEAD (master clocks from the
         * instruction's start to the end of the bus cycle after the write)
         * and SNESRECOMP_DMA_END_SPEED (the preempted cycle's speed) override
         * the derived values, for experiments. */
        static int dma_align = -1, dma_lead_env = -1, dma_end_speed_env = -1;
        if (dma_align < 0) {
          const char *e = getenv("SNESRECOMP_DMA_ALIGN");
          dma_align = !(e && e[0] == '0');
          if ((e = getenv("SNESRECOMP_DMA_LEAD"))) dma_lead_env = atoi(e);
          if ((e = getenv("SNESRECOMP_DMA_END_SPEED"))) dma_end_speed_env = atoi(e);
        }
        uint64_t body = 0;
        for (int ch = 0; ch < 8; ch++) {
          if (val & (1 << ch)) {
            uint32_t n = snes->dma->channel[ch].size;
            if (n == 0) n = 0x10000;
            body += 8 + (uint64_t)n * 8;
          }
        }
        uint64_t dma_startup = 12, dma_tail = 0;
        uint64_t dma_master = dma_startup + body;
        if (dma_align && !val) {
          dma_master = 0;  /* no channel: no transfer, no time */
        } else if (dma_align) {
          extern uint64_t rtl_cpu_master_now(void);
          const uint64_t now = rtl_cpu_master_now();
          /* Unknown placement: a FastROM STA abs followed by a FastROM
           * instruction with an operand (measured on MesenCE). */
          SnesDmaEdge edge = {24u, 6u, 6u};
          if (g_snes_dma_edge_hook && !g_snes_dma_edge_hook(0x420b, &edge))
            edge = (SnesDmaEdge){24u, 6u, 6u};
          uint64_t lead = (uint64_t)edge.write_end + edge.next;
          uint32_t preempted = edge.preempted;
          if (dma_lead_env >= 0) lead = (uint64_t)dma_lead_env;
          if (dma_end_speed_env > 0) preempted = (uint32_t)dma_end_speed_env;
          uint64_t start = now + lead;
          s_dma_note_lead = 0;
          /* MesenCE's HDMA init event (line 0, H = 12 + (line start & 7))
           * takes a CPU cycle start of its own, then another for the HDMA
           * init itself, even with no HDMA channel on; a pending DMA waits
           * for both. Measured with the write's cycle and the next one 6
           * clocks each (the next an opcode fetch). */
          {
            const uint64_t line = snes->beamMasterLast - snes->hPos;
            const uint64_t line0 = snes->vPos == 0 ? line : snes->vPos == 261 ? line + 1364u : 0;
            if (line0) {
              const uint64_t ev = line0 + 12u + (line0 & 7u);
              const uint64_t next_fetch = start - edge.next, write_cycle = next_fetch - 6u;
              if (ev > write_cycle - 6u && ev <= next_fetch) start += 6u;
              else if (ev > next_fetch && ev <= start) start += 12u;
            }
          }
          /* The cycles up to `start` are the instruction's and the next
           * cycle's own, charged as they run; only the halt is charged here. */
          dma_master = snes_dma_halt_clocks(start, body, preempted, &dma_startup, &dma_tail);
          /* In the SA-1's log (time as the interpreter's cycles lay it out): later by a refresh stall the
           * instruction has logged, and the halt comes after the opcode fetch that follows the write,
           * which the CPU clock charges after it. */
          extern uint32_t interp_bridge_sa1_log_shift(void) __attribute__((weak));
          const uint32_t shift = interp_bridge_sa1_log_shift ? interp_bridge_sa1_log_shift() : 0u;
          s_dma_note_lead = start - now + shift;
          desync_halt_place(HALT_DMA, cpu_log_board_class(snes->cart), start, start + shift);
          snes_note_halt(snes, start + shift, dma_master);
        }
        { static int dma_log = -1;
          if (dma_log < 0) dma_log = getenv("SNESRECOMP_DMA_LOG") != NULL;
          extern uint64_t rtl_cpu_master_now(void);
          if (dma_log) fprintf(stderr, "[dma] now=%llu ch=%02X body=%llu charge=%llu\n",
                               (unsigned long long)rtl_cpu_master_now(), val,
                               (unsigned long long)body, (unsigned long long)dma_master); }
        /* SnesInit installs the CpuState-clock charge; a host that drives
         * the beam itself installs its own (see snes.h). With no hook the
         * device layer advances its own beam, so snes.c needs no CpuState. */
        if (!snes->hdmaBeamOff && val) {
          /* Beam-owned HDMA can observe this upload while the CPU is halted.
           * Start once, then charge the actual unit's slots in payload order;
           * a bulk precharge puts every byte after all intervening HDMA/field
           * edges. Retain the established startup/alignment/tail convention. */
          dma_startDma(snes->dma, val, false);
          snes_dma_refresh_begin(snes);
          s_dma_watch = snes->cart && snes->cart->logPublishes;
          snes_dma_hold_slot(snes, (uint32_t)dma_startup);
          dma_runDmaTimed(snes->dma, s_dma_watch ? snes_dma_byte_slot_watched : snes_dma_byte_slot);
          snes_dma_hold_slot(snes, (uint32_t)dma_tail);
          break;
        }
        g_snes_dma_charged += dma_master;
        if (s_master_clock_charge_hook) {
          s_master_clock_charge_hook(snes, dma_master);
        } else {
          while (dma_master) {
            uint32_t chunk = dma_master > 0xffffffffull
                ? 0xffffffffu : (uint32_t)dma_master;
            snes_advance_master_cycles(snes, chunk);
            dma_master -= chunk;
          }
        }
      }
      dma_startDma(snes->dma, val, false);
      while (dma_cycle(snes->dma)) {}
      break;
    }
    case 0x420c: {
      /* LLE (and AOT via recomp_write_internal_reg) both land here. Presentation
       * draws (SimpleHdma) re-arm from this latch — without it, LLE games keep
       * last_hdmaen at 0 and wipe channel hdmaActive before every present. */
      g_snesrecomp_last_hdmaen = val;
      ppu_wlog_note_reg(0x420C, val);
      /* A per-line fact as much as any PPU register: a raster handler can
       * switch channels on mid-field, and a frame-model host that samples the
       * mask once at render time never sees them. */
      ppu_rasterRecord(0x420C, snes->vPos, val);
      dma_startDma(snes->dma, val, true);
      break;
    }
    default: {
      break;
    }
  }
}

uint8_t snes_read(Snes* snes, uint32_t adr) {
  uint8_t bank = adr >> 16;
  adr &= 0xffff;
  if(bank == 0x7e || bank == 0x7f) {
    return snes->ram[((bank & 1) << 16) | adr]; // ram
  }
  if(bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) {
    if(adr < 0x2000) {
      return snes->ram[adr]; // ram mirror
    }
    if(adr >= 0x2100 && adr < 0x2200) {
      return snes_readBBus(snes, adr & 0xff); // B-bus
    }
    if (adr == 0x4016 || adr == 0x4017)
      return snes_readReg(snes, adr);
    if(adr >= 0x4200 && adr < 0x4220 || adr >= 0x4218 && adr < 0x4220) {
      return snes_readReg(snes, adr); // internal registers
    }
    if(adr >= 0x4300 && adr < 0x4380) {
      return dma_read(snes->dma, adr); // dma registers
    }
  }
  // read from cart
  return cart_read(snes->cart, bank, adr);
}

void snes_write(Snes* snes, uint32_t adr, uint8_t val) {
  uint8_t bank = adr >> 16;
  adr &= 0xffff;
  if(bank == 0x7e || bank == 0x7f) {
    uint32_t addr = ((bank & 1) << 16) | adr;
    uint8_t old = snes->ram[addr];
    rct_write(RCT_WRAM, snes->ram, addr, 1, val, RCT_P_DMA);
    snes->ram[addr] = val; // ram
    snes_note_direct_wram_write(addr, val, "snes_write");
#if SNESRECOMP_TRACE
    snes_trace_direct_wram_write(addr, old, val);
#endif
#if SNESRECOMP_REVERSE_DEBUG
    { extern void debug_on_wram_write_byte(uint32_t, uint8_t, uint8_t);
      debug_on_wram_write_byte(addr, old, val); }
#endif
  }
  if(bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) {
    if(adr < 0x2000) {
      uint8_t old = snes->ram[adr];
      rct_write(RCT_WRAM, snes->ram, adr, 1, val, RCT_P_DMA);
      snes->ram[adr] = val; // ram mirror
      snes_note_direct_wram_write((uint32_t)adr, val, "snes_write_mirror");
#if SNESRECOMP_TRACE
      snes_trace_direct_wram_write((uint32_t)adr, old, val);
#endif
#if SNESRECOMP_REVERSE_DEBUG
      { extern void debug_on_wram_write_byte(uint32_t, uint8_t, uint8_t);
        debug_on_wram_write_byte((uint32_t)adr, old, val); }
#endif
    }
    if(adr >= 0x2100 && adr < 0x2200) {
      snes_writeBBus(snes, adr & 0xff, val); // B-bus
    }
    if(adr >= 0x4200 && adr < 0x4220) {
      snes_writeReg(snes, adr, val); // internal registers
    }
    if(adr == 0x4016) {
      snes_writeReg(snes, adr, val); // manual joypad strobe
    }
    if(adr >= 0x4300 && adr < 0x4380) {
      dma_write(snes->dma, adr, val); // dma registers
      /* S-DD1 spies on DMA channel register writes */
      if (snes->cart && snes->cart->type == CART_SDD1 && snes->cart->sdd1)
        sdd1_dma_channel_write(snes->cart->sdd1, adr, val);
      if (cart_has_sdd1(snes->cart))
        sdd1_dma_channel_write(snes->cart->sdd1, adr, val);
    }
    if(adr >= 0x2100 && adr < 0x4400) {
      debug_server_on_reg_write(adr, val);
    }
  }
  // write to cart
  cart_write(snes->cart, bank, adr, val);
}


/* Beam-status registers: the first master clock after `t` ($4210, $4211: after the beam's last sync, the state they are read from) at which (the register's value & mask) can differ from its value at `t`
 * (snes.h). Built on the definitions the register read uses (snes_readReg above): the value at a sample clock is a pure function
 * of the clock and of state that only an event changes (the $4200 enables, $2133, the H/V IRQ latch, a read of $4210/$4211), so
 * the answer is the next edge of a tested bit on the lines ahead. Never later than the read model's own change; may be earlier. */
static bool snes_exact_status_model(void) {
  extern bool rtl_apu_master_clock(void);
  static int hb = -2, vj = -2;
  if (hb == -2) { const char *e = getenv("SNESRECOMP_HBLANK_EXACT"); hb = e ? e[0] != '0' : -1; }
  if (vj == -2) { const char *e = getenv("SNESRECOMP_HVBJOY_EXACT"); vj = e ? e[0] != '0' : -1; }
  return (hb >= 0 ? hb : rtl_apu_master_clock()) && (vj >= 0 ? vj : rtl_apu_master_clock());
}

static uint8_t snes_hvbjoy_exact_bits(const Snes *snes, uint64_t at, int64_t h, int v, int vbl) {
  return (uint8_t)(snes_hblank_at(h) << 6 | snes_autojoy_busy_at(snes, at, h, v, vbl) | (v >= vbl) << 7);
}
static uint8_t snes_hvbjoy_exact_at(const Snes *snes, uint64_t at, int vbl) {
  int64_t h;
  int v;
  snes_beam_at_clock(snes, at, &h, &v, NULL);
  return snes_hvbjoy_exact_bits(snes, at, h, v, vbl);
}

#define SNES_STATUS_LINES 530   /* lines searched: two fields */

uint64_t snes_beam_status_next_change(const Snes *snes, uint64_t t, uint16_t reg, uint8_t mask) {
  if (!snes) return t + 1u;
  switch (reg) {
    case 0x4212: {
      mask &= 0xc1u;                            /* the other bits are the bus's: the same in every lap of one instruction sequence */
      if (!mask) return UINT64_MAX;
      if (!snes_exact_status_model()) return t + 1u;
      const int vbl = (int)snes_vblank_line_for_read(snes);
      const uint8_t now = (uint8_t)(snes_hvbjoy_exact_at(snes, t, vbl) & mask);
      int64_t h;
      int v;
      bool parity;
      snes_beam_pos(snes, t, &h, &v, &parity);
      uint64_t best = UINT64_MAX, line = t - (uint64_t)h;   /* the start of the line of t */
      for (int k = 0; k < SNES_STATUS_LINES && line < best; k++) {
        const uint32_t len = snes_line_clocks(snes, (uint32_t)v, parity);
        /* The clocks inside this line at which a tested bit can change: the vblank line and line 0 begin (bit 7), the H-blank ends and
         * begins (bit 6), the auto-read window's line, start and end (bit 0). A candidate past this line is placed by the walk. */
        uint64_t cand[8]; int n = 0;
        if ((mask & 0x80u) && (v == vbl || v == 0)) cand[n++] = line;
        if (mask & 0x40u) { cand[n++] = line + 4u; cand[n++] = line + 1096u; }
        if ((mask & 0x01u) && snes->autoJoyRead && v >= vbl - 1 && v <= vbl + 6) {
          cand[n++] = line;
          const uint64_t st = snes_autojoy_start(snes, line, 0, v, vbl);
          cand[n++] = st; cand[n++] = st + 4352u;
        }
        for (int c = 0; c < n; c++) {
          if (cand[c] <= t || cand[c] >= best) continue;
          uint8_t val;
          if (cand[c] >= line && cand[c] < line + len) val = snes_hvbjoy_exact_bits(snes, cand[c], (int64_t)(cand[c] - line), v, vbl);
          else val = snes_hvbjoy_exact_at(snes, cand[c], vbl);
          if ((val & mask) != now) best = cand[c];
        }
        line += len;
        if (++v >= 262) { v = 0; parity = !parity; }
      }
      return best;
    }
    case 0x4210: {
      (void)t;
      if (!(mask & 0x80u)) return UINT64_MAX;
      /* Bit 7: set when the beam walk reaches the vblank line, cleared when it wraps to line 0; read from the state at the beam's last
       * sync (the flag a $4210 read clears is not modeled: a skipped lap does not read it set). */
      if (s_rdnmi_beam_off) return UINT64_MAX;
      const uint64_t sync = snes->beamMasterLast;
      bool pending = snes->rdnmiPending || snes->inNmi;
      const bool host = snes->inNmi;
      const int vbl = (int)snes_vblank_line_for_read(snes);
      int v = snes->vPos;
      bool parity = snes->fieldParity;
      uint64_t line = sync - snes->hPos;
      const bool at_t = pending;                /* the flag as the state shows it: a read at t sees it unless an event comes first */
      uint64_t best = UINT64_MAX;
      for (int k = 0; k < SNES_STATUS_LINES; k++) {
        line += snes_line_clocks(snes, (uint32_t)v, parity);
        if (++v >= 262) { v = 0; parity = !parity; }
        /* the line `v` begins at `line` */
        if (v == vbl) pending = true;
        else if (v == 0) pending = host ? pending : false;
        else continue;
        if (pending != at_t) { best = line; break; }
      }
      return best;
    }
    case 0x4211: {
      if (!(mask & 0x80u)) return UINT64_MAX;
      /* The line is up SNES_IRQ_LINE_DELAY clocks after the match the walk latched. A latched flag stays up until a read clears it,
       * but the next match re-latches it and drops the line for those clocks: that is the change a flag that is up can see. */
      const uint64_t sync = snes->beamMasterLast;
      const bool latched = snes->inIrq;
      const uint64_t up_at = latched ? (snes->irqMatchMaster ? snes->irqMatchMaster + SNES_IRQ_LINE_DELAY : 0u) : 0u;
      if (latched && up_at > sync) return up_at;     /* latched, rising */
      uint64_t m;
      if (!snes_next_irq_master(snes, sync, &m)) return UINT64_MAX;
      return latched ? m + 1u : m + SNES_IRQ_LINE_DELAY;   /* a latched flag that is up drops when the walk re-latches (one clock past the match) */
    }
    default:
      return t + 1u;
  }
}
