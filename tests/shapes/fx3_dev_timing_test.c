/*
 * fx3_dev_timing: the FX3 device event rows (start latency, STOP completion, MERGE firmware commands, ROM/RAM access rules, VCR) under the
 * uniform DevEntry format, per MesenCE (one source for both references).
 *
 * Checked: the pinned rows and hash; the values the instruction table (fx3_shapes) charges equal the rows that own them (the device table owns the
 * parameters); the rows that differ from the Super FX table (the parent) are exactly the pinned list per reference, and every FX3-only row carries
 * a tag naming an entry of the override list; every row cites MesenCE or the spec; the unit is the exact 1/4 master clock; both references and the
 * registry; the experimental flag.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/fx3_shapes.h"
#include "snes/shapes/fx3_dev_timing.h"
#include "snes/shapes/superfx_dev_timing.h"

#define GOLDEN_HASH 0x2ff49cf1d112b30ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static int64_t L(DevRef r, unsigned id) { return (int64_t)dev_entry(fx3_event_table(r), id)->length; }

int main(void) {
  const DevTable *b = fx3_event_table(DEV_REF_BSNES), *f = fx3_event_table(DEV_REF_FPGA);
  CHECK(b->count == FX3_E_COUNT && f->count == FX3_E_COUNT, "row count %u", b->count);
  CHECK(b->hash == f->hash && b->hash == GOLDEN_HASH, "hash %#llx / %#llx (single source for both references)", (unsigned long long)b->hash, (unsigned long long)f->hash);
  CHECK(b->cls == QM_SHAPE_EVENT && !strncmp(b->name, "fx3-device", 10), "class and name");

  for (unsigned id = 0; id < b->count; id++) {
    const DevEntry *e = dev_entry(b, id);
    CHECK(e->id == id && e->name && *e->name, "row %u id/name", id);
    CHECK(e->source && (strstr(e->source, "MesenCE") || strstr(e->source, "FX3.pdf")), "row %s cites MesenCE or the spec", e->name);
    for (unsigned j = 0; j < id; j++) CHECK(strcmp(dev_entry(b, j)->name, e->name), "duplicate row name %s", e->name);
    CHECK(!memcmp(e, dev_entry(f, id), sizeof(DevEntry)), "row %u is the same in both references", id);
    CHECK(e->unit != DEV_U_FX3_CLOCK || e->anchor != DEV_A_NONE, "row %s: a time has an anchor", e->name);
  }

  /* the values (units of 1/4 master clock where the row is a time) */
  for (unsigned c = 0; c < 2; c++) {
    CHECK(L(DEV_REF_BSNES, FX3_E_START_DELAY_C0 + c) == 0, "start: the FX runs from the master clock of the S-CPU's register write (SnesMemoryManager.cpp:347, Gsu.cpp:559-561)");
    CHECK(L(DEV_REF_BSNES, FX3_E_ACCESS_C0 + c) == (c ? 5 : 6), "access %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c) == (c ? 1 : 2), "hit %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_CACHE_FILL_C0 + c) == (c ? 80 : 96), "fill %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_CACHE_FILL_OVERHEAD_C0 + c) == 0, "no fill overhead %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_ROMBUF_LATENCY_C0 + c) == (c ? 5 : 6), "rom buffer latency %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_RAM_LOAD_WORD_C0 + c) == 0 && L(DEV_REF_BSNES, FX3_E_RAM_LOAD_BYTE_C0 + c) == 0 && L(DEV_REF_BSNES, FX3_E_RAM_STORE_STALL_C0 + c) == 0, "no RAM stalls %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_RAM_STORE_BUSY_C0 + c) == (c ? 5 : 6), "ram store busy %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_PLOT_PLANE_C0 + c) == (c ? 5 : 6), "plot plane %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_RPIX_EXTRA_C0 + c) == 0, "no rpix extra %u", c);
    CHECK(L(DEV_REF_BSNES, FX3_E_MULT_EXTRA_NHS) == 2 && L(DEV_REF_BSNES, FX3_E_MULT_EXTRA_HS) == 1, "mult extra");
    CHECK(L(DEV_REF_BSNES, FX3_E_LMULT_NHS) == 7 && L(DEV_REF_BSNES, FX3_E_LMULT_HS) == 3, "lmult base");
  }
  CHECK(L(DEV_REF_BSNES, FX3_E_ROMBUF_CPU_R14) == 1 && L(DEV_REF_BSNES, FX3_E_ROM_FETCH_OVERLAP) == 0 && L(DEV_REF_BSNES, FX3_E_PLOT_BACKGROUND) == 0 && L(DEV_REF_BSNES, FX3_E_STOP_IRQ) == 0, "inherited flags");
  CHECK(L(DEV_REF_BSNES, FX3_E_CLOCK_MULT) == 4, "clock multiplier 4");
  CHECK(L(DEV_REF_BSNES, FX3_E_FILL_HIT_AFTER) == 1 && L(DEV_REF_BSNES, FX3_E_FILL_WAITS_BUFFER) == 1 && L(DEV_REF_BSNES, FX3_E_R14_BUFFER_AT_WRITE) == 1, "fill and buffer rules");
  CHECK(L(DEV_REF_BSNES, FX3_E_MERGE_CMD_COST) == 0, "MERGE costs no clock beyond its fetch");
  CHECK(dev_entry(b, FX3_E_MERGE_C2P_NOP)->count == 3, "three no-op C2P commands");
  for (unsigned i = 0; i < 3; i++) {
    const DevEntry *e = dev_entry(b, FX3_E_MERGE_CLEAR_A + i);
    CHECK(e->count == 162 && e->period == 1280 && e->phase == 9 * i && e->length == 0, "clear %c: 162 characters, column stride 1280, first column %u", 'A' + i, 9 * i);
  }
  CHECK(L(DEV_REF_BSNES, FX3_E_STOP_R15_ZERO) == 1 && L(DEV_REF_BSNES, FX3_E_IRQ_AT_STOP) == 1 && L(DEV_REF_BSNES, FX3_E_R15_READ_RUNNING) == 1, "stop rows");
  CHECK(L(DEV_REF_BSNES, FX3_E_VCR) == 0x52, "VCR $52");
  CHECK(L(DEV_REF_BSNES, FX3_E_ROM_BANK_MAX) == 0x6F && L(DEV_REF_BSNES, FX3_E_CPU_ROM_CONFLICT) == 0 && L(DEV_REF_BSNES, FX3_E_CPU_RAM_CONFLICT) == 0, "access rules");
  CHECK(L(DEV_REF_BSNES, FX3_E_GSU_WAIT_RON) == 1 && L(DEV_REF_BSNES, FX3_E_GSU_WAIT_RAN) == 1, "the FX waits for RON/RAN");
  CHECK(L(DEV_REF_BSNES, FX3_E_REGS_BASE) == 0x7000 && L(DEV_REF_BSNES, FX3_E_CART_TYPE) == 0x17 && L(DEV_REF_BSNES, FX3_E_CART_TYPE_BATTERY) == 0x18, "registers and cart types");

  /* the unit: exact 1/4 master clock */
  CHECK(dev_entry(b, FX3_E_ACCESS_C0)->unit == DEV_U_FX3_CLOCK && dev_entry(b, FX3_E_ACCESS_C0)->anchor == DEV_A_GSU_CLOCK, "time rows are in FX3 units");
  { unsigned q; const uint64_t w = dev_fx3_units_to_master(98, &q); CHECK(w == 24 && q == 2, "98 units = 24 + 2/4 master clocks"); }
  CHECK(dev_unit_clocks(DEV_U_FX3_CLOCK, 96) == 24 && dev_unit_clocks(DEV_U_COUNT, 96) == 96 && dev_unit_clocks(DEV_U_MASTER, 96) == 96, "unit conversion (floor, as dev_unit_clocks documents; exact through dev_fx3_units_to_master)");

  /* the instruction table agrees with the rows that own the parameters */
  const Fx3ShapeTable *t = fx3_shape_table();
  for (unsigned c = 0; c < 2; c++) {
    SfxItem o[600]; unsigned tot, r, a;
#define RUN(op, alt, ms0, md, fetch, pix, d14, b2, rr, ar) fx3_shape_eval(t, fx3_shape_lookup(t, sfx_key(op, alt, c, ms0, md), fx3_extras(fetch, pix, d14, b2)), rr, ar, o, 600, &tot, &r, &a)
    RUN(0x01, 0, 0, 0, SFX_FETCH_ROM, 0, 0, 0, 0, 0);  CHECK(tot == L(DEV_REF_BSNES, FX3_E_ACCESS_C0 + c), "table: ROM fetch = access row");
    RUN(0x01, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c), "table: hit = hit row");
    RUN(0x01, 0, 0, 0, SFX_FETCH_FILL, 0, 0, 0, 0, 0); CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_FILL_C0 + c) + L(DEV_REF_BSNES, FX3_E_FILL_HIT_AFTER) * L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c), "table: fill = fill row + hit step");
    RUN(0xAE, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(r == L(DEV_REF_BSNES, FX3_E_ROMBUF_LATENCY_C0 + c), "table: R14 write -> ROM buffer latency row");
    RUN(0x31, 1, 0, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(a == L(DEV_REF_BSNES, FX3_E_RAM_STORE_BUSY_C0 + c), "table: store -> RAM busy row");
    RUN(0x4C, 0, 0, 3, SFX_FETCH_HIT, SFX_PIX_FLUSH_FULL, 0, 0, 0, 0); CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c) + 8 * L(DEV_REF_BSNES, FX3_E_PLOT_PLANE_C0 + c), "table: PLOT full flush = planes * plane row");
    RUN(0x85, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c) + L(DEV_REF_BSNES, FX3_E_MULT_EXTRA_NHS), "table: MULT extra row");
    RUN(0x85, 0, 1, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c) + L(DEV_REF_BSNES, FX3_E_MULT_EXTRA_HS), "table: MULT extra (MS0) row");
    RUN(0x9F, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c) + L(DEV_REF_BSNES, FX3_E_LMULT_NHS) * (c ? 1 : 2), "table: FMULT row");
    RUN(0x70, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0, 0, 0);  CHECK(tot == L(DEV_REF_BSNES, FX3_E_CACHE_HIT_C0 + c) + L(DEV_REF_BSNES, FX3_E_MERGE_CMD_COST), "table: MERGE = fetch + cost row");
  }

  /* against the parent: the rows whose value differs from the Super FX's, per reference */
  for (int r = 0; r < 2; r++) {
    const DevTable *p = sfx_event_table((DevRef)r);
    char diff[512] = "";
    for (unsigned id = 0; id < SFX_E_COUNT; id++) {
      CHECK(!strcmp(dev_entry(p, id)->name, dev_entry(b, id)->name), "FX3 row %u keeps the Super FX id and name", id);
      if (dev_entry(p, id)->length != dev_entry(b, id)->length) { strcat(diff, dev_entry(b, id)->name); strcat(diff, " "); }
    }
    static const char *const want[2] = {
      "",
      "start_delay_c0 start_delay_c1 cache_fill_c0 cache_fill_c1 cache_fill_overhead_c0 cache_fill_overhead_c1 rombuf_latency_c0 rombuf_latency_c1 rombuf_cpu_r14 rom_fetch_overlap "
      "ram_load_word_c0 ram_load_word_c1 ram_load_byte_c0 ram_load_byte_c1 ram_store_stall_c0 ram_store_stall_c1 ram_store_busy_c0 ram_store_busy_c1 plot_background rpix_extra_c0 rpix_extra_c1 " };
    CHECK(!strcmp(diff, want[r]), "rows differing from the %s Super FX table: '%s'", r ? "fpga" : "bsnes", diff);
  }

  /* FX3-only rows name the override they belong to */
  unsigned no; const Fx3Override *ov = fx3_overrides(&no);
  for (unsigned id = SFX_E_COUNT; id < FX3_E_COUNT; id++) {
    const DevEntry *e = dev_entry(b, id);
    const char *lb = strchr(e->source, '['), *rb = lb ? strchr(lb, ']') : NULL;
    int found = 0;
    if (lb && rb) for (unsigned i = 0; i < no; i++) found |= strlen(ov[i].name) == (size_t)(rb - lb - 1) && !strncmp(ov[i].name, lb + 1, rb - lb - 1);
    CHECK(found, "row %s names an override of the list in its source", e->name);
  }

  /* registry: the event table joins the fx3 set in both references */
  device_shape_registry_clear();
  CHECK(fx3_shapes_register() == 0, "register");
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    const DeviceShapeSet *s = device_shape_set("fx3", (ShapeRef)r);
    CHECK(s->tables[QM_SHAPE_INSN] && s->tables[QM_SHAPE_EVENT] == fx3_event_shapes((DevRef)r), "ref %d: insn and event tables registered", r);
    CHECK(device_shape_experimental("fx3", (ShapeRef)r), "ref %d: experimental", r);
    char buf[256]; device_shape_describe(s, buf, sizeof buf);
    CHECK(strstr(buf, "tables=insn,event") && strstr(buf, "experimental"), "ref %d: describe '%s'", r, buf);
  }
  CHECK(!device_shape_find("gsu", SHAPE_REF_BSNES, QM_SHAPE_EVENT), "registering FX3 does not touch the Super FX set");

  printf("fx3 device timing: %u checks, %u failures, hash %#llx, %u rows\n", g_checks, g_fail, (unsigned long long)b->hash, b->count);
  return g_fail != 0;
}
