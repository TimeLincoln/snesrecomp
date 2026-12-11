/* halt_shapes.h: the S-CPU's halt shapes (device "scpu"): DRAM refresh, HDMA init, HDMA line, and the general DMA seen as a halt.
 * Per halt: its length (a number, or a formula that names the DMA unit shape it takes the work from), its position rule within the
 * line, and its edge rule relative to the access in flight (where it may be seen and where it is published). Numbers are data; the
 * placement walk (place, insert, resume) is the new core's override of the halt event class.
 *
 * Two kinds of columns, kept apart so the table can be compared with the old core and with the references:
 *   old-core columns: what snes.c / interp_bridge.c do today (the same for both timing references: they never read snes_timing_ref()).
 *   native columns:   what the reference itself does (native_seen_read_lead, native_publish_rule, HaltNative); a native value that differs
 *                     from the old-core column is a difference the old core does not model (reported, not fixed). They are the execution
 *                     model's rows (dma.halt_triggers per halt role, ppu_counter: dev_dma.h, dev_ppu.h; values in the engine headers); the
 *                     table holds them as a VIEW filled from those rows when a set is first asked for, and its hash does not cover them. */
#ifndef SNES_SHAPES_HALT_SHAPES_H
#define SNES_SHAPES_HALT_SHAPES_H
#include <stdint.h>
#include "shape_ref.h"
#include "dma_shape.h"

typedef enum HaltRole { HALT_ROLE_REFRESH = 0, HALT_ROLE_HDMA_INIT, HALT_ROLE_HDMA_LINE, HALT_ROLE_DMA_START, HALT_ROLE_COUNT } HaltRole;
enum { HALT_PUBLISH_CYCLE_END = 0, HALT_PUBLISH_MID_READ = 1, HALT_PUBLISH_AT_POINT = 2 };   /* where a halt's stall starts relative to the bus cycle holding its point */
enum { HALT_LEN_FIXED = 0, HALT_LEN_FROM_DMA_UNIT = 1 };

/* Native columns of the PPU counter and the HDMA triggers (spec 1.3a): what the timing model's source does; all zero = none. */
typedef struct HaltNative {
  uint16_t vdisp_normal, vdisp_overscan;   /* first V-blank line: 225, 240 with overscan (SETINI bit 2) */
  uint8_t vdisp_live;                      /* 1: vdisp follows the register as last written (bsnes ppu/io.cpp:654); 0: latched when line 225 starts (the old core) */
  uint16_t field_lines;                    /* lines in a field: 262 */
  uint8_t interlace_extra_line;            /* lines added to the field whose field flag is 0 in interlace (bsnes counter-inline.hpp: 263 lines) */
  uint8_t short_line_field;                /* the field flag value whose line short_line_v is short (1), non-interlace only */
  uint8_t hdma_below_vdisp;                /* the HDMA line request exists only on lines < vdisp (cpu/timing.cpp:116-119) */
  uint8_t needs_active;                    /* HDMA line: raised only when a channel is enabled and not completed at the trigger (timing.cpp:72-75) */
  uint8_t needs_enabled;                   /* HDMA init: raised only when a channel is enabled at the trigger (timing.cpp:64-69) */
  uint8_t vdisp_latch_line0;               /* 1: vdisp is the register as it is when line 0 ENDS, for the whole field (MesenCE SnesPpu.cpp:412-421, 587); 0: live or latched at the V-blank line (vdisp_live). Hashed only when set */
} HaltNative;

typedef struct HaltShape {
  const char *name;
  uint8_t role;                 /* HaltRole */
  uint8_t kind;                 /* QmKind of the halt event (QM_EVENT_HALT_*) */
  uint8_t length_rule;          /* HALT_LEN_* */
  uint8_t length_unit_kind;     /* with FROM_DMA_UNIT: the QM_UNIT_DMA_* shape giving align + set-up + work + tail (placed) or work + overhead (unplaced) */
  uint32_t length_clocks;       /* FIXED: master clocks (refresh 40) */
  /* position within the line (master clocks from the line's start; the line's own start clock enters through align_mask) */
  uint32_t pos_base;            /* refresh 538; HDMA init 12; HDMA line 1104 */
  uint32_t pos_align_mask;      /* point = line_start + pos_base - (line_start & mask) for refresh (mask 7); + (line_start & mask) for HDMA init (mask 7); 0: none */
  int32_t  pos_align_sign;      /* -1 refresh, +1 HDMA init, 0 none */
  uint32_t on_line_first;       /* first line (V) it occurs on; init: line 0 */
  uint32_t line_clocks, short_line_clocks, short_line_v;   /* 1364; 1360 on V=240 of the short field (snes.c snes_line_clocks) */
  uint32_t every_line;          /* 1: once on every line (refresh, HDMA line while a channel is live); 0: once per field (HDMA init) */
  /* edge rule vs the access in flight (old core) */
  uint32_t seen_check_read_lead;   /* clocks before a read's end at which it is also seen (4: bridge_hdma_place); 0 = only at cycle ends */
  uint32_t publish_rule;           /* HALT_PUBLISH_* of the old core's published entry (bridge_sa1_publish_cycle: cycle end) */
  uint32_t publish_lookback;       /* DESYNC_LONGEST_CYCLE: snes_refresh_point_of_cycle_end looks back this far (12) */
  uint32_t takes_bus_after_seen;   /* HDMA: it takes the bus at the end of the cycle AFTER the one that saw it (1); refresh: 0 (at the check) */
  uint32_t waits_for_refresh;      /* an HDMA found at the refresh point waits for the refresh's end (1) */
  /* HDMA init event: it takes CPU cycles of its own; a general DMA start waits for them (snes.c $420B handler) */
  uint32_t init_event_cycles;      /* 2: one for the event, one for the init */
  uint32_t init_event_cycle_clocks;/* 6 */
  /* native columns (the reference's own behavior; not in the old core where it differs) */
  uint32_t native_seen_read_lead;  /* bsnes: step<speed-4> then step<4>: seen 4 before a read's end; fpga: at the cycle boundary */
  uint32_t native_publish_rule;    /* HALT_PUBLISH_*: bsnes MID_READ, fpga CYCLE_END */
  HaltNative native;
} HaltShape;
/* The native PPU counter and trigger rules (bsnes counter-inline.hpp tickScanline, cpu/timing.cpp:63-78,100-130). `field` is the field flag, `interlace` the frame's interlace bit. */
uint32_t halt_shape_native_line_clocks(const HaltShape *s, uint32_t v, int field, int interlace);
uint32_t halt_shape_native_field_lines(const HaltShape *s, int field, int interlace);
uint32_t halt_shape_vdisp(const HaltShape *s, int overscan);
/* The first V-blank line the model uses, from the overscan bit as of three moments: now (the last write), the end of line 0, the start of the V-blank line: latch_line0 takes the second, vdisp_live the first, else the third. */
uint32_t halt_shape_vdisp_for(const HaltShape *s, int overscan_live, int overscan_at_line0_end, int overscan_at_vdisp_start);
int halt_shape_hdma_line_on(const HaltShape *s, uint32_t v, int overscan, int active);   /* is an HDMA line request raised on line v with `active` channels at the trigger */
int halt_shape_hdma_init_on(const HaltShape *s, uint32_t v, int enabled);                /* is the HDMA init request raised on line v with `enabled` channels at the trigger */

/* 1 when the old core's seen/publish columns equal the reference's native ones for this halt; 0: a difference the old core does not model. */
static inline int halt_shape_native_modeled(const HaltShape *s) { return s->native_seen_read_lead == s->seen_check_read_lead && s->native_publish_rule == s->publish_rule; }
uint64_t halt_shape_hash(uint64_t h, const HaltShape *s);
uint64_t halt_shape_set_hash(const HaltShape *s, unsigned n);
const HaltShape *halt_shape_find(const HaltShape *s, unsigned n, HaltRole role);

/* The set of one reference (device "scpu"). */
const HaltShape *scpu_halt_shapes(ShapeRef ref, unsigned *n);
uint64_t scpu_halt_shapes_hash(ShapeRef ref);
int scpu_halt_shapes_register(void);

/* Position: the first halt point strictly after `after` on the line starting at `line_start` (length line_len), or on the next line. For the
 * refresh: line + 538 - (line & 7). Returns UINT64_MAX for roles that are not per line. */
uint64_t halt_shape_point_on_line(const HaltShape *s, uint64_t line_start);
uint64_t halt_shape_next_point(const HaltShape *s, uint64_t line_start, uint32_t line_len, uint64_t after);
uint32_t halt_shape_line_clocks(const HaltShape *s, uint32_t v, int short_parity, int interlace, int short_rule);
/* A general DMA start delayed by the HDMA init event: the event at `ev` against the write cycle, the next fetch and the start (all master clocks):
 * +cycle_clocks when it falls in the write cycle's last... see snes.c; returns the delay in master clocks. */
uint32_t halt_shape_dma_start_delay(const HaltShape *init, uint64_t ev, uint64_t write_cycle, uint64_t next_fetch, uint64_t start);
/* Where a refresh stall of the old core's placement walk starts inside a bus cycle ending at `end` (length `len`, read or not) for a point `p` in the
 * cycle: the check time that sees it (end - seen_check_read_lead for reads when p lies before it, else end). */
uint64_t halt_shape_seen_check(const HaltShape *s, uint64_t cycle_end, unsigned cycle_len, int is_read, uint64_t point);
/* Where the old core's published entry starts: the end of the cycle whose span holds the point (publish_rule CYCLE_END), or 4 before it (MID_READ, reads). */
uint64_t halt_shape_publish_at(const HaltShape *s, uint64_t cycle_end, unsigned cycle_len, int is_read, uint64_t point);
#endif
