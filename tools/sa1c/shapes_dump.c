/*
 * Dumps the SA-1 cycle shapes the generator needs (recompiler/v2/sa1_shapes.py reads them): for every opcode and native
 * M/X mode, every combination of the extras that matter, the instruction's bus cycles in the order interp816 performs them.
 * The table comes from aot_cycle_shapes (built by probing interp816), so the generated inline timing cannot drift from the
 * interpreter. Built on demand by tools/sa1c_generate.py:
 *   cc -O1 -I runner/src/snes tools/sa1c/shapes_dump.c runner/src/snes/aot_cycle_shapes.c runner/src/snes/interp816.c -o shapes_dump
 *
 * Line: `OP MODE MASK EXTRAS : tokens`, OP hex, MODE 1..4 (1 = M1X1, 2 = M1X0, 3 = M0X1, 4 = M0X0), MASK/EXTRAS the
 * AOT_X_* bits. Tokens: F opcode fetch, A<i> operand byte i, Dr/Dw/Sr/Sw<i> data/stack read/write access i (suffix l/h:
 * low or high byte of a word access), I internal cycle.
 */
#include <stdio.h>
#include "aot_cycle_shapes.h"

int main(void) {
  aot_cycle_shapes_init();
  for (unsigned op = 0; op < 256; op++) {
    for (unsigned mode = 1; mode <= 4; mode++) {
      const bool m = mode == 1 || mode == 2, x = mode == 1 || mode == 3;
      const unsigned mask = aot_cycle_shape_extras_mask((uint8_t)op, false, m, x);
      for (unsigned ex = 0; ex < AOT_X_COUNT; ex++) {
        if (ex & ~mask) continue;
        const AotShape *s = aot_cycle_shape((uint8_t)op, false, m, x, ex);
        if (!s) continue;
        printf("%02X %u %u %u :", op, mode, mask, ex);
        for (unsigned i = 0; i < s->n; i++) {
          const AotCycle *c = &s->c[i];
          const char *w = !c->word ? "" : c->hi ? "h" : "l";
          switch (c->kind) {
          case AOT_CY_FETCH_OP: printf(" F"); break;
          case AOT_CY_FETCH_OPERAND: printf(" A%u", c->idx); break;
          case AOT_CY_DATA_READ: printf(" Dr%u%s", c->idx, w); break;
          case AOT_CY_DATA_WRITE: printf(" Dw%u%s", c->idx, w); break;
          case AOT_CY_STACK_READ: printf(" Sr%u%s", c->idx, w); break;
          case AOT_CY_STACK_WRITE: printf(" Sw%u%s", c->idx, w); break;
          default: printf(" I"); break;
          }
        }
        printf("\n");
      }
    }
  }
  return 0;
}
