/* source_summary.h: the one-line run-log summary of source attribution (spec 6.2h). */
#ifndef SNES_SHAPES_SOURCE_SUMMARY_H
#define SNES_SHAPES_SOURCE_SUMMARY_H
#include <stddef.h>
#include "../shape_model.h"
/* "sources: behavior=mesence timing=fpga; borrowed: scpu.insn cycle-borrowed(mesence)=12, fx3 device-borrowed(mesence)=3" or "...; borrowed: none". Counts: 65816 entries with a borrowed
 * cycle (dense keys), and for each registered device in use (native, or opt-in with its switch on) whose set under the timing model is built from another model, its class tables.
 * Returns the length written. */
int shape_source_summary(const ShapeModel *behavior, const ShapeModel *timing, char *buf, size_t n);
#endif
