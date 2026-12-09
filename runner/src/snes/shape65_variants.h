/* shape65_variants: the 65816 keys that need a compiled code variant per behavior model (spec 6.2g).
 *
 * A pure function over shape tables: given one 65816 table per behavior model (shape65_for or shape65_for_pair: any timing model; the timing
 * axis is ignored), it returns every dense entry whose ACCESS SEQUENCE differs between the models: the bus cycles in order, each one's kind
 * (opcode fetch, operand fetch, data read/write, stack pull/push, internal), its ordinal, its word half, and the byte counts. Cycle lengths,
 * edges, hashes and borrowed-timing marks (spec 6.2f) are never compared, so a difference in timing alone is never a variant (spec 6.2g:
 * "timing never produces variants").
 *
 * Entries walked: every instruction key (256 opcodes x 5 modes x 8 extras), the idleIRQ variant entry (key with S65_X_IRQ) of every
 * opcode and mode where at least one model has one (shape65_irq_idle_reads_pc; elsewhere the entry is an alias of the plain key), and the
 * interrupt-entry and WAI/STP idle entries (S65_CLS_IRQ .. S65_CLS_STP_IDLE, per mode). Output in that order, opcode-major. */
#ifndef SNES_SHAPE65_VARIANTS_H
#define SNES_SHAPE65_VARIANTS_H
#include <stddef.h>
#include <stdint.h>
#include "shape65.h"

#define S65V_MAX_MODELS 8
typedef struct S65VariantKey {
  uint32_t key;                       /* S65_KEY(op, mode, class, static extras); an idleIRQ variant entry carries S65_X_IRQ in the static extras */
  uint8_t extras;                     /* the entry's lookup extras (S65_X_DL | S65_X_CROSS | S65_X_TAKEN) */
  uint8_t ngroups;                    /* distinct access sequences among the models (>= 2) */
  uint8_t group[S65V_MAX_MODELS];     /* per model: its sequence group, numbered in order of first appearance (model 0 is group 0) */
} S65VariantKey;

/* Equal access sequences (kinds, ordinals, word halves, counts, the interpreter's cycle count); timing fields are not looked at. */
int shape65_same_access(const S65Shape *a, const S65Shape *b);
/* The sequence as letters: F opcode fetch, O operand fetch, R data read, W data write, w dummy write (S65_DUMMY_IDX), s pull, p push,
 * I internal. "-" for NULL. Returns the length written. */
int shape65_access_string(const S65Shape *s, char *buf, size_t n);
/* The keys whose access sequence differs among the `n` tables (n <= S65V_MAX_MODELS). Writes up to `cap` and returns the total count. */
unsigned shape65_variant_keys(const Shape65Table *const *t, unsigned n, S65VariantKey *out, unsigned cap);
#endif
