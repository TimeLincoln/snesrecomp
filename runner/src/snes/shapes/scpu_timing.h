/* scpu_timing.h: shape tables for the S-CPU's own timed devices (not instructions, DMA or refresh): the multiply/divide unit,
 * the H/V timer IRQ, NMI, the beam-status flags of $4210-$4212, the auto-joypad read, the counter latch, the WRAM port.
 * See dev_shape.h for the table model and the sources. Per timing reference one event table (QM_SHAPE_HALT class) and one
 * unit table (QM_SHAPE_INSN class); the old core has no S-CPU-side difference between bsnes and fpga, so both references share
 * the entry storage (same hash) behind separate descriptors. */
#ifndef SNES_SHAPES_SCPU_TIMING_H
#define SNES_SHAPES_SCPU_TIMING_H
#include "dev_shape.h"

enum ScpuEvent {
  SCPU_E_RDNMI_SET = 0,         /* $4210.7 rises: the V-blank line starts */
  SCPU_E_RDNMI_CLEAR_FIELD,     /* and falls when the beam wraps to line 0 */
  SCPU_E_RDNMI_CLEAR_READ,      /* a $4210 read returns the flag and clears it */
  SCPU_E_NMI_LINE,              /* the NMI line rises (beam frame driver) */
  SCPU_E_NMI_SEEN,              /* the CPU's interrupt logic sees it */
  SCPU_E_IRQ_TARGET_H,          /* comparator match: line start + due + HTIME * period (H enabled) */
  SCPU_E_IRQ_TARGET_VONLY,      /* V only: the line's start */
  SCPU_E_IRQ_LINE,              /* $4211 line up, after the match */
  SCPU_E_IRQ_SEEN,              /* the CPU's interrupt logic sees it, after the match */
  SCPU_E_IRQ_WRITE_POLL,        /* a $4200 write is seen by the next poll: period 4, phase 2, 1..4 clocks later */
  SCPU_E_IRQ_WRITE_EVAL,        /* a $4207-$420A write re-evaluates at the write's own clock */
  SCPU_E_TIMEUP_CLEAR_READ,     /* a $4211 read once the line is up returns bit 7 and clears it; before, 0 and no clear */
  SCPU_E_IRQ_BLOCK_LAST_DOT,    /* no match at the last dot of the field's last line */
  SCPU_E_IRQ_SHORT_END,         /* the short line's end-of-line match (HTIME 339) */
  SCPU_E_HBLANK_ON,             /* $4212.6 */
  SCPU_E_HBLANK_OFF,
  SCPU_E_VBLANK_ON,             /* $4212.7 */
  SCPU_E_VBLANK_OFF,
  SCPU_E_AUTOJOY_BUSY,          /* $4212.0: first clock >= vblank line start + due with clock % period == phase; lasts length */
  SCPU_E_AUTOJOY_BUSY_LEGACY,   /* non-exact status model: a 4224-clock timer from the vblank line start */
  SCPU_E_AUTOJOY_DATA,          /* $4218-$421F loaded (the old core does it at the line start, not at the end of the read) */
  SCPU_E_ACCESS_SAMPLE,         /* a register read samples this many clocks into its bus cycle */
  SCPU_E_SLHV_LATCH,            /* $2137: the beam at the access's own sample clock; $213C/$213D read it back at once */
  SCPU_E_LATCH_DOT_LONG1,       /* the counter latch's dot count: above this H (long dots) it is (h - 2) >> 2 */
  SCPU_E_LATCH_DOT_LONG2,       /* above this H it is (h - 4) >> 2 */
  SCPU_E_LATCH_FLIP_RESET,      /* $213F read resets the $213C/$213D flip-flops and the latched flag */
  SCPU_E_WRAM_PORT,             /* $2180-$2183: no timing of its own in the old core */
  SCPU_E_LINE_CLOCKS,           /* a line lasts 1364 clocks */
  SCPU_E_LINE_CLOCKS_SHORT,     /* line 240 of every other field (non-interlace): 1360 */
  SCPU_E_LINE_RENDER,           /* the PPU takes a displayed line's state here: a register write at a clock <= the line's start + due reaches that line, later ones the next */
  SCPU_E_AUTOJOY_SAMPLE,        /* the auto read takes the controllers' buttons (its strobe falls) at the read's start + due: a pad change before it is read, a later one is not */
  SCPU_E_COUNT,
  /* rows only the mesence table has (its count is SCPU_E_M_COUNT; the bsnes and fpga tables stop at SCPU_E_COUNT, so their hash is unchanged): MesenCE's edge cases */
  SCPU_E_M_IRQ_TARGET_H0 = SCPU_E_COUNT, /* HTIME 0: the comparator matches at clock 6 of the line (the H counter resets there), three ticks before the flag */
  SCPU_E_M_IRQ_LINE_H0,                  /* ... $4211 line up 8 clocks after that match */
  SCPU_E_M_IRQ_SEEN_H0,                  /* ... the CPU's interrupt logic sees it 12 clocks after */
  SCPU_E_M_IRQ_TARGET_V0,                /* V only with VTIME 0: the V counter is reset at clock 2 of line 0 */
  SCPU_E_M_IRQ_V0_H339,                  /* H and V with HTIME 339, VTIME 0: also matches at clock 2 of line 0 (the H counter 339 meets the reset V counter), besides the line-1 clock 2 of the linear formula */
  SCPU_E_M_RDNMI_KEEP,                   /* a $4210 read inside [due, due + length) of the NMI line returns the flag and does NOT clear it */
  SCPU_E_M_TIMEUP_KEEP,                  /* a $4211 read inside [due, due + length) after the match returns the flag and does NOT clear it (the flag is up, the CPU line is not yet) */
  SCPU_E_M_COUNT
};

enum ScpuUnit {
  SCPU_U_MUL = 0,               /* $4202/$4203 -> $4216/$4217 (and $4214/$4215 as the shifting operand) */
  SCPU_U_DIV,                   /* $4204-$4206 -> $4214-$4217 */
  SCPU_U_MATH_REFRESH_CREDIT,   /* a DRAM refresh point inside the operation adds `count` steps (bsnes) */
  SCPU_U_AUTOJOY_READ,          /* the 17 x 256-clock read: edges per bit */
  SCPU_U_COUNT
};

const DevTable *scpu_event_table(DevRef ref);
const DevTable *scpu_event_table_model(ShapeRef m);   /* by model: reaches the mesence rows too */
const DevTable *scpu_unit_table_model(ShapeRef m);
const DevTable *scpu_unit_table(DevRef ref);
const QmShapeTable *scpu_event_shapes(DevRef ref);   /* the descriptors (QM_SHAPE_HALT, QM_SHAPE_INSN) */
const QmShapeTable *scpu_unit_shapes(DevRef ref);

/* Evaluators: every number comes from the table (the tests compare them with the old core). */
uint64_t scpu_irq_match_clock(DevRef ref, uint64_t line_start, int h_enabled, unsigned htime);   /* the comparator's match clock */
uint64_t scpu_irq_line_clock(DevRef ref, uint64_t match);          /* when $4211 shows it */
uint64_t scpu_irq_seen_clock(DevRef ref, uint64_t match);          /* when the CPU's logic sees it */
unsigned scpu_irq_poll_wait(DevRef ref, unsigned h);               /* clocks from a $4200 write at beam H to the poll that sees it */
uint64_t scpu_autojoy_start(DevRef ref, uint64_t vblank_line_start);
uint64_t scpu_autojoy_end(DevRef ref, uint64_t vblank_line_start);
uint64_t scpu_autojoy_sample(DevRef ref, uint64_t vblank_line_start);   /* the clock the read takes the pads at (SCPU_E_AUTOJOY_SAMPLE) */
int scpu_hblank(DevRef ref, unsigned h);
unsigned scpu_latch_dot(DevRef ref, unsigned h, int short_line);
unsigned scpu_math_steps(DevRef ref, int divide);                  /* steps (one per S-CPU cycle) */
unsigned scpu_math_first_step_cycle(DevRef ref, int divide);       /* cycles after the starting write's before the first step */
int scpu_timing_register(void);   /* registers into the device's DeviceShapeSet: 0, or -1 when a class slot is taken by another table */
#endif
