/* apu_timing.h: the APU's device-side timing (not SPC700 instructions): the SPC700 timer dividers and their power-on phase, the
 * S-DSP sample clock, the wait-state costs of the TEST register, and the visibility of the S-CPU <-> SPC700 ports ($2140-$2143 /
 * $F4-$F7) on the master-clock timeline. bsnes and fpga differ in one entry (the timer prescaler phase, apu.c:194); the fpga
 * table is its own storage, the rest equal. The SNESRECOMP_APU_REFERENCE=mesen variant (port edges, first-opcode cycle) is a
 * separate old-core switch, not a timing reference: listed in the report, not in the tables. */
#ifndef SNES_SHAPES_APU_TIMING_H
#define SNES_SHAPES_APU_TIMING_H
#include "dev_shape.h"

enum ApuEvent {
  APU_E_SMP_RATIO = 0,          /* master clocks per second (length) and SMP half-cycles per second (period): the old core's integers */
  APU_E_TIMER01_PERIOD,         /* stage-1 period of timers 0 and 1 in SPC cycles (8 kHz) */
  APU_E_TIMER2_PERIOD,          /* timer 2 (64 kHz) */
  APU_E_TIMER01_FIRST_TICK,     /* SPC steps from reset to the first prescaler pulse (power-on phase): differs per reference */
  APU_E_TIMER2_FIRST_TICK,
  APU_E_TIMER_TARGET_ZERO,      /* a target of 0 counts 256 pulses; the 4-bit counter wraps after 15 */
  APU_E_TIMER_READ_CLEAR,       /* a $FD-$FF read returns the counter and clears it, the timers having run through the access's cycle */
  APU_E_WAIT_COST_0, APU_E_WAIT_COST_1, APU_E_WAIT_COST_2, APU_E_WAIT_COST_3,   /* TEST wait state w: cycle costs `length` SPC cycles, `count` timer ticks */
  APU_E_DSP_SAMPLE,             /* one S-DSP output sample every 32 SPC cycles (32 kHz) */
  APU_E_DSP_KON_DELAY,          /* key-on: 5 silent samples before the voice sounds (hardware; dsp.h) */
  APU_E_PORT_CPU_WRITE_END,     /* a CPU port write lands this many master clocks after its access's sample point (the end of the bus cycle) */
  APU_E_PORT_SPC_READ_SAMPLE,   /* an SPC port read samples at this half-cycle of its cycle (1 = half a cycle in) */
  APU_E_PORT_SPC_WRITE_LANDS,   /* an SPC port write lands at this half-cycle (2 = the end of its cycle) */
  APU_E_PORT_CPU_READ_STRICT,   /* a CPU read sees an SPC write only if its landing half-cycle is strictly before the read's sample point (count 1) */
  APU_E_PORT_PACE_LEGACY,       /* frame-model host: 256 SPC cycles credited per port touch (not the master-clock timeline) */
  APU_E_COUNT
};
/* Rows of the mesence table only (ids after APU_E_COUNT; the bsnes and fpga tables stop at APU_E_COUNT, so their hashes do not change). */
enum ApuMesenceEvent {
  APU_ME_DSP_PER_ACCESS = APU_E_COUNT,   /* the S-DSP is stepped once per SPC bus access whatever the wait state (Spc.cpp:174): `count` steps per access; a sample takes `period` accesses */
  APU_ME_RESET_CYCLES,                   /* the reset reads the vector with two bus cycles that count (Spc.cpp:42, 88 via ReadWord): `count` SPC cycles pass before the first opcode */
  APU_ME_COUNT
};

const DevTable *apu_event_table(DevRef ref);
const QmShapeTable *apu_event_shapes(DevRef ref);

/* Evaluators from the table (the tests compare them with the old core). */
uint64_t apu_port_write_target(DevRef ref, uint64_t write_sample_master);   /* first SPC cycle whose port read sees a CPU write whose access samples at this clock */
uint64_t apu_port_write_seen(DevRef ref, uint64_t spc_cycle);   /* first CPU read sample that sees the SPC port write made at this SPC cycle (strictly after its cycle's end) */
uint64_t apu_port_read_last(DevRef ref, uint64_t read_sample_master);       /* last SPC cycle whose port write a CPU read sampling at this clock sees; 0 before any */
uint64_t apu_spc_cycle_master(DevRef ref, uint64_t spc_cycle);              /* the master clock SPC cycle c starts at */
int apu_timing_register(void);   /* registers into the device's DeviceShapeSet: 0, or -1 when a class slot is taken by another table */
#endif
