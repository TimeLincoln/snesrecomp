/*
 * dsp1_mesence: the DSP-1 (uPD77C25) instruction table of the mesence model, by rule from MesenCE's NecDsp (Core/SNES/Coprocessors/DSP/NecDsp.cpp).
 *
 * Rules: NecDsp::Run executes whole instructions while CycleCount < target and adds exactly 1 to CycleCount per instruction (NecDsp.cpp:161-179), whichever of the four classes
 * (opcode & 0xC00000: operation, operation+return, jump, load; 166-171) it is: one cycle per class. The clock is 7,600,000 Hz (42) against the 21,477,270 Hz master clock
 * (SnesConsole.cpp:214). Same Dsp1ShapeTable format (which = mesence), same descriptor shape (key = 24-bit word).
 *
 * Step edges (spec 5.3): an instruction is one step and Run() tests the target between steps, so the one boundary row is the instruction start, cuttable by every event kind.
 *
 * Not a table row: a jump to itself on an RQM wait (JNRQM/JRQM, NecDsp.cpp:519-524) sets _inRqmLoop and Run() then credits the whole span without executing
 * (154-159) until the S-CPU touches the chip. Every skipped iteration would have cost the same 1-cycle jump, so the timing is identical to running the loop: this is the
 * central queue's existing repeat (QM_EVENT_WAIT) entry, not a shape.
 */
#ifndef SNES_SHAPES_DSP1_MESENCE_H
#define SNES_SHAPES_DSP1_MESENCE_H
#include "dsp1_shapes.h"

extern const ChipClockRatio dsp1_mesence_ratio;
const Dsp1ShapeTable *dsp1_mesence_table(void);
const QmShapeTable *dsp1_mesence_descriptor(void);
int dsp1_mesence_register(void);   /* ("dsp1", SHAPE_REF_MESENCE), experimental; 0 on success */
#endif
