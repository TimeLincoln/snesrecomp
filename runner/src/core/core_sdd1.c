/* core_sdd1.c: the S-DD1 wrapper (core_sdd1.h). The device-CPU pattern of core_dsp1.c with operations for units: the leaf names the steps, the wrapper looks the length up in the engine's table. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_sdd1.h"
#include "core_log.h"
#include "snes/em_model.h"
#include "snes/em_engines.h"

/* ---- the operation's steps, checked against the prediction; the length is the cost table's ---- */
static void pred_fail(CoreSdd1 *w, const char *what, unsigned kind, unsigned clocks) {
  char m[200];
  const unsigned pk = w->seen < w->npred ? w->pred[w->seen].kind : 0u, pc = w->seen < w->npred ? w->pred[w->seen].clocks : 0u;
  snprintf(m, sizeof m, "S-DD1: the step of the operation differs from its prediction (%s; recorded %u/%u, predicted %u/%u)", what, kind, clocks, pk, pc);
  core_fail(m);
  w->npred = -1;
}
static void t_step(void *ctx, unsigned kind, unsigned clocks) {
  CoreSdd1 *w = ctx;
  if (w->npred >= 0) {
    if (w->seen >= w->npred) pred_fail(w, "more steps than predicted", kind, clocks);
    else if (w->pred[w->seen].kind != kind || w->pred[w->seen].clocks != clocks) pred_fail(w, "a different step", kind, clocks);
    else w->seen++;
  }
  if (clocks) core_fail("S-DD1: a step with a length (the wrapper has no wait to charge it to)");
  w->steps++; w->kind_steps[kind < SDD1_K_COUNT ? kind : 0]++;
}
/* ---- the decode-ahead: the operation's step list, named before it runs; the recorded steps are checked against it ---- */
static void t_decode(void *ctx, const Sdd1StepPred *steps, int n) {
  CoreSdd1 *w = ctx;
  w->decoded++;
  w->seen = 0;
  if (n < 0 || n > SDD1_PRED_MAX) { w->npred = -1; return; }
  for (int i = 0; i < n; i++) w->pred[i] = steps[i];
  w->npred = n;
}
static void t_insn(void *ctx, int phase) {
  CoreSdd1 *w = ctx;
  if (phase == 0) { w->inop = 1; return; }
  w->operations++;
  if (w->npred >= 0 && w->seen != w->npred) pred_fail(w, "fewer steps than predicted", 0, 0);
  w->inop = 0;
  w->npred = -1;
}

/* ---- the S-CPU's side (the board's map, sfc/cartridge/load.cpp loadSDD1: the register window 00-3f,80-bf:4800-480f, the DMA registers 00-3f,80-bf:4300-437f, the ROM through the mcu) ---- */
int core_sdd1_space(uint32_t a24) {
  const uint8_t bank = (uint8_t)(a24 >> 16); const uint16_t adr = (uint16_t)a24;
  return (bank & 0x7f) < 0x40 && (adr & 0xfff0u) == 0x4800u;
}
int core_sdd1_cpu_peek(CoreSdd1 *w, uint32_t a24, uint8_t *out) {
  if (core_sdd1_space(a24)) { *out = sdd1_nc_io_peek(w->d, (uint16_t)a24); return 1; }
  if ((uint8_t)(a24 >> 16) >= 0xc0 && sdd1_nc_armed(w->d)) return sdd1_nc_mcu_peek(w->d, a24 & 0xffffffu, out);
  return 0;
}
int core_sdd1_cpu_read(CoreSdd1 *w, uint32_t a24, uint8_t *out) {
  if (core_sdd1_space(a24)) { w->io_reads++; *out = sdd1_nc_io_read(w->d, (uint16_t)a24); return 1; }
  if ((uint8_t)(a24 >> 16) >= 0xc0 && sdd1_nc_armed(w->d)) {
    const int started = w->kind_steps[SDD1_K_INIT];
    if (!sdd1_nc_mcu_read(w->d, a24 & 0xffffffu, out)) return 0;
    w->stream_reads++; w->stream_starts += (uint64_t)(w->kind_steps[SDD1_K_INIT] - (uint64_t)started);
    return 1;
  }
  return 0;
}
void core_sdd1_cpu_write(CoreSdd1 *w, uint32_t a24, uint8_t v) {
  w->io_writes++; 
  sdd1_nc_io_write(w->d, (uint16_t)a24, v);
}
void core_sdd1_dma_write(CoreSdd1 *w, uint16_t adr, uint8_t v) {
  w->snoops++;
  sdd1_nc_dma_write(w->d, adr, v);
}

/* the engine's value of a header row (device work is bsnes-only for now: the borrowing engines hold the bsnes rows) */
static int row_value(unsigned id, int64_t *out) {
  const DevExecUnit *u = em_dev_unit_for(EM_DEV_SDD1, "bsnes");
  for (unsigned i = 0; u && i < u->nrules; i++) if (u->rules[i].id == id && u->rules[i].kind == EM_RK_VALUE) { *out = u->rules[i].value; return 1; }
  return 0;
}
int core_sdd1_init(CoreSdd1 *w, Sdd1 *d, Cart *cart, DevRef cost, DevRef exec) {
  memset(w, 0, sizeof *w);
  w->d = d; w->cost = cost; w->exec = exec;
  w->rows = sdd1_cost_rows(shape_ref_name((ShapeRef)cost));
  if (!w->rows) { core_fail("S-DD1: no cost table for the engine"); return 0; }
  static const struct { unsigned id; int64_t want; const char *name; } k_rows[] = {
    { SDD1_R_DECODE_AT, SDD1_DECODE_IN_READ, "sdd1_decode_at" }, { SDD1_R_MATCH, SDD1_MATCH_SNOOP, "sdd1_match" },
    { SDD1_R_MAP, SDD1_MAP_PAGES, "sdd1_map" }, { SDD1_R_IO_WINDOW, SDD1_IO_ROM_BEHIND, "sdd1_io_window" } };
  for (unsigned i = 0; i < sizeof k_rows / sizeof k_rows[0]; i++) {
    int64_t v;
    if (!row_value(k_rows[i].id, &v) || v != k_rows[i].want) { char m[160]; snprintf(m, sizeof m, "S-DD1: the engine's %s is not the value this wrapper implements", k_rows[i].name); core_fail(m); return 0; }
  }
  for (unsigned k = 0; k < SDD1_K_COUNT; k++) {
    w->len[k] = w->rows[k].len;
    if (w->len[k]) { core_fail("S-DD1: the engine's cost table gives an operation a length (the wrapper has no wait to charge it to)"); return 0; }
  }
  if (cart && cart->ramSize) { core_fail("S-DD1: a board with cartridge RAM (the SDD1-RAM map) is not implemented"); return 0; }
  w->npred = -1;
  w->time = (Sdd1Time){ w->len, w, t_step, t_insn, t_decode };
  sdd1_reset(d);   /* power(): the registers and the snooped channels at their power-on contents (sdd1.cpp:19-30), the ROM pages follow the bank registers */
  cart_sdd1_banks_written(cart);
  sdd1_set_time(d, &w->time);
  return 1;
}
void core_sdd1_free(CoreSdd1 *w) {
  if (!w->d) return;
  sdd1_set_time(w->d, NULL);
  w->d = NULL;
}
#else
typedef int core_sdd1_disabled;
#endif
