/* Dump the 65816 shape table's cycle counts as text, for tests that compare other models against it (tests/v2/test_shape65_models.py).
 * Lines: "H <model> <hash>" per registered model; "S <op> <mode> <extras> <n>" per instruction key (extras that matter to the opcode only);
 * "I <class> <mode> <n> <used>" per special entry. Build: cc -I runner/src/snes -I runner/src/snes/queue ... */
#include <stdio.h>
#include "shape65.h"
int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
int main(void) {
    for (unsigned i = 0; i < shape_model_count(); i++) { const ShapeModel *m = shape_model_at(i); printf("H %s %016llx\n", m->name, (unsigned long long)shape65_hash(shape65_for(m))); }
    const Shape65Table *t = shape65_for(shape_model_find("bsnes"));
    for (unsigned op = 0; op < 256; op++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        const unsigned mask = shape65_extras_mask(t, (uint8_t)op, mode);
        for (unsigned x = 0; x < S65_X_COUNT; x++) if (!(x & ~mask)) printf("S %u %u %u %u\n", op, mode, x, shape65_lookup(t, S65_KEY(op, mode, S65_CLS_INSN, 0), x)->sh.n);
    }
    for (unsigned c = S65_CLS_IRQ; c < S65_CLS_COUNT; c++) for (unsigned mode = 0; mode < AOT_MODES; mode++) {
        const S65Shape *s = shape65_lookup(t, S65_KEY(0, mode, c, 0), 0); printf("I %u %u %u %u\n", c, mode, s->sh.n, s->used);
    }
    return 0;
}
