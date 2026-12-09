/* The S-CPU event-table evaluators (scpu_timing.h: scpu_irq_match_clock, scpu_irq_line_clock, scpu_irq_seen_clock, scpu_irq_poll_wait,
 * scpu_autojoy_start/end, scpu_hblank, scpu_latch_dot, scpu_math_steps, scpu_math_first_step_cycle, scpu_event_table, scpu_unit_table)
 * called with EVERY registered reference (DevRef: bsnes, fpga, mesence) and with an unregistered value: each resolves to the model's own
 * table (scpu_event_table_model / scpu_unit_table_model, the registry's view) and its value is the formula over that table's rows; an
 * unregistered value falls back to the default model, bsnes (spec 6.1: unknown value -> bsnes). */
#include <stdio.h>
#include "shapes/scpu_timing.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void check_ref(DevRef r, ShapeRef model) {
  const DevTable *ev = scpu_event_table_model(model), *un = scpu_unit_table_model(model);
  CHECK(scpu_event_table(r) == ev);
  CHECK(scpu_unit_table(r) == un);
  const DevEntry *th = dev_entry(ev, SCPU_E_IRQ_TARGET_H), *tv = dev_entry(ev, SCPU_E_IRQ_TARGET_VONLY);
  for (unsigned htime = 0; htime < 340; htime += 37) {
    CHECK(scpu_irq_match_clock(r, 100000, 1, htime) == 100000u + (uint64_t)th->due + (uint64_t)htime * th->period);
    CHECK(scpu_irq_match_clock(r, 100000, 0, htime) == 100000u + (uint64_t)tv->due);
  }
  CHECK(scpu_irq_line_clock(r, 5000) == 5000u + (uint64_t)dev_entry(ev, SCPU_E_IRQ_LINE)->due);
  CHECK(scpu_irq_seen_clock(r, 5000) == 5000u + (uint64_t)dev_entry(ev, SCPU_E_IRQ_SEEN)->due);
  const DevEntry *pw = dev_entry(ev, SCPU_E_IRQ_WRITE_POLL);
  for (unsigned h = 0; h < 16; h++) {
    const unsigned w = (pw->phase + pw->period - h % pw->period) % pw->period;
    CHECK(scpu_irq_poll_wait(r, h) == (w ? w : pw->period));
  }
  const DevEntry *aj = dev_entry(ev, SCPU_E_AUTOJOY_BUSY);
  for (uint64_t vbl = 300000; vbl < 300000 + 600; vbl += 2) {
    const uint64_t from = vbl + (uint64_t)aj->due, st = from + (aj->phase + aj->period - from % aj->period) % aj->period;
    CHECK(scpu_autojoy_start(r, vbl) == st);
    CHECK(scpu_autojoy_end(r, vbl) == st + aj->length);
  }
  const DevEntry *hon = dev_entry(ev, SCPU_E_HBLANK_ON), *hoff = dev_entry(ev, SCPU_E_HBLANK_OFF);
  const DevEntry *l1 = dev_entry(ev, SCPU_E_LATCH_DOT_LONG1), *l2 = dev_entry(ev, SCPU_E_LATCH_DOT_LONG2);
  for (unsigned h = 0; h < 1364; h++) {
    CHECK(scpu_hblank(r, h) == (h >= (unsigned)hon->due || h < (unsigned)hoff->due));
    const unsigned dot = h <= (unsigned)l1->due ? h >> 2 : h <= (unsigned)l2->due ? (h - l1->count) >> 2 : (h - l2->count) >> 2;
    CHECK(scpu_latch_dot(r, h, 0) == dot);
    CHECK(scpu_latch_dot(r, h, 1) == h >> 2);
  }
  for (int d = 0; d < 2; d++) {
    const DevEntry *u = dev_entry(un, d ? SCPU_U_DIV : SCPU_U_MUL);
    CHECK(scpu_math_steps(r, d) == u->count);
    CHECK(scpu_math_first_step_cycle(r, d) == (unsigned)u->due);
  }
}

int main(void) {
  check_ref(DEV_REF_BSNES, SHAPE_REF_BSNES);
  check_ref(DEV_REF_FPGA, SHAPE_REF_FPGA);
  check_ref(DEV_REF_MESENCE, SHAPE_REF_MESENCE);
  check_ref(DEV_REFS, SHAPE_REF_BSNES);          /* not registered: the default model */
  check_ref((DevRef)0x7f, SHAPE_REF_BSNES);
  /* the mesence rows are its own (a value that differs from bsnes reaches the evaluator) */
  CHECK(scpu_hblank(DEV_REF_MESENCE, 1097) == 0 && scpu_hblank(DEV_REF_BSNES, 1097) == 1);
  if (g_fail) { fprintf(stderr, "core scpu eval: %d failures\n", g_fail); return 1; }
  printf("core scpu eval: ok\n"); return 0;
}
