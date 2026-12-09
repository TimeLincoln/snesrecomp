/* dev_shape.h: shape tables for the timed behavior of the devices that is neither an instruction, a DMA nor a halt of the bus
 * (designs/architecture.md, Rule 11 "Shapes", "Single source of timing"): the math unit, the H/V IRQ, NMI, auto-joypad read, the
 * counter latch, the SA-1 timers and arithmetic, the S-DD1 rate, the SPC700 timers and APU port visibility, the Super FX device
 * side, the MSU-1. One table per device and timing reference (bsnes, fpga); identical content shares storage.
 *
 * Every entry is an event shape (when it is due relative to its trigger, its length, the point its effect becomes visible) or, where
 * it spans time and can be cut (the math unit, the auto-joypad read), a unit shape with edges. Values are measured from the old
 * core at each reference (the test harness is the probe) or are constants with a citation (`source`). The tables are consumed through
 * the device's QmShapeTable descriptor (qm_base.h), never by a device test in shared code.
 *
 * Classes (qm_base.h, the one list): event tables use QM_SHAPE_EVENT, timed-unit tables (the math unit, the auto-joypad read) QM_SHAPE_UNIT,
 * and the S-DD1 rate table QM_SHAPE_EVENT too (the S-DD1's QM_SHAPE_DMA slot holds its DMA entry). Each device's tables are registered in
 * its DeviceShapeSet (device_shapes.h). */
#ifndef SNES_SHAPES_DEV_SHAPE_H
#define SNES_SHAPES_DEV_SHAPE_H
#include <stddef.h>
#include <stdint.h>
#include "../queue/qm_base.h"
#include "shape_ref.h"

/* = ShapeRef / SnesTimingRef (timing_ref.h): one reference enum for every table */
typedef enum DevRef { DEV_REF_BSNES = 0, DEV_REF_FPGA = 1, DEV_REF_MESENCE = 2, DEV_REFS } DevRef;   /* mesence: tables built from MesenCE source (shape_ref.h SHAPE_REF_MESENCE) */

/* What an entry's `due` counts from. */
typedef enum DevAnchor {
  DEV_A_NONE = 0,        /* absolute / not a time (a constant or a count) */
  DEV_A_LINE_START,      /* the master clock a scanline starts at */
  DEV_A_VBLANK_LINE,     /* the start of the field's V-blank line (225, or 240 with overscan) */
  DEV_A_IRQ_MATCH,       /* the H/V comparator's match clock */
  DEV_A_WRITE,           /* the master clock of the register write that starts it */
  DEV_A_ACCESS,          /* the sample clock of a register read (instruction start + the access lead) */
  DEV_A_START_CYCLE,     /* the S-CPU cycle of the starting write */
  DEV_A_SA1_CLOCK,       /* the SA-1's own clock */
  DEV_A_SPC_CYCLE,       /* an SPC700 cycle */
  DEV_A_GSU_CLOCK,       /* the Super FX clock */
  DEV_A_FIELD_START,     /* the field's line 0 start */
  DEV_A_AUTOJOY_START    /* the auto-joypad read's start (scpu_autojoy_start: $4212 bit 0 rises) */
} DevAnchor;

/* The unit of `due`, `length`, `visible`, `period` and `phase`. */
typedef enum DevUnit {
  DEV_U_MASTER = 0,      /* master clocks (21,477,272 Hz in the old core's integer ratio) */
  DEV_U_SCPU_CYCLE,      /* S-CPU cycles: 6, 8 or 12 master clocks each, per access; nominal 6 (fast) */
  DEV_U_SA1_CYCLE,       /* SA-1 cycles: 2 master clocks (sa1.c SA1_MASTER_CLOCKS_PER_CPU_CYCLE) */
  DEV_U_SPC_CYCLE,       /* SPC700 cycles: 21,477,272 / 1,025,280 master clocks (common_rtl.c RTL_*) */
  DEV_U_GSU_CLOCK,       /* Super FX clocks (21.477 MHz master / 1, the core's own divider) */
  DEV_U_DOT,             /* PPU dots: 4 master clocks (the two long dots excepted) */
  DEV_U_BYTE,            /* output/input bytes */
  DEV_U_COUNT,           /* a plain count (steps, bits, none of the above) */
  DEV_U_FX3_CLOCK,       /* FX3 clock units: 1/4 master clock exactly (MesenCE's x4 multiplier; the set's ratio is 1/4). Appended after DEV_U_COUNT so the
                          * values of the existing units, and the pinned hashes of the existing tables, do not change. */
  DEV_U_SPC_CYCLE_MESEN  /* SPC700 cycles of the mesence model: 21,477,270 / 1,024,000 master clocks (Spc.cpp:126, SnesConsole.cpp:214); appended for the same reason */
} DevUnit;

#define DEV_F_VARIABLE   0x01u   /* the unit's master-clock length varies per access (S-CPU cycles): `length` clocks are nominal */
#define DEV_F_NOT_MODELED 0x02u  /* the old core has no such timing: the entry records the value the old core uses (usually 0 or "instant") */
#define DEV_F_EXACT_ONLY  0x04u  /* only in the old core's exact mode (master-clock APU timeline default; see source) */
#define DEV_F_PER_REF     0x08u  /* the fpga table differs from bsnes in this entry (set in the fpga copy only) */
#define DEV_F_APPROX      0x10u  /* the model has no single such point (it works per dot); the row is the model's nearest whole-unit point, named in `source` */

typedef struct DevEntry {
  uint16_t id;           /* index in its table (the lookup key) */
  uint8_t anchor;        /* DevAnchor */
  uint8_t unit;          /* DevUnit */
  uint8_t qm_kind;       /* QmKind of the event it becomes (QM_EVENT_*), 0 for a unit shape or a pure constant */
  uint8_t flags;         /* DEV_F_* */
  uint16_t reserved;
  int32_t due;           /* from the anchor to the point the entry happens */
  uint32_t length;       /* how long it lasts (0: instantaneous) */
  int32_t visible;       /* from `due` to where its effect first shows to a read (0: at once) */
  uint32_t period;       /* repeat period / alignment modulus (0: none) */
  uint32_t phase;        /* the position inside `period` it is aligned to */
  uint32_t count;        /* occurrences / steps / bytes (0: n/a) */
  const QmEdge *edges;   /* edges inside its body (NULL: none), in `unit` converted to master clocks as the table says */
  uint32_t nedges;
  const char *name;
  const char *source;    /* "measured: <probe>" or "constant: file:function:line, evidence" (not hashed) */
} DevEntry;

typedef struct DevTable {
  const char *name;      /* "scpu-events/bsnes" ... */
  DevRef ref;
  QmShapeClass cls;
  uint32_t count;
  uint64_t hash;         /* over every field but the name of the table and `source` */
  const DevEntry *e;
  QmShapeTable qm;       /* the descriptor the device hands out */
} DevTable;

/* Fills `t` (and its descriptor) from entries e[0..n): ids are checked to equal the index; computes the hash. */
void dev_table_init(DevTable *t, const char *name, DevRef ref, QmShapeClass cls, const DevEntry *e, uint32_t n);
uint64_t dev_table_hash(const DevEntry *e, uint32_t n);
static inline const DevEntry *dev_entry(const DevTable *t, uint32_t id) { return id < t->count ? &t->e[id] : (const DevEntry *)0; }
/* Master clocks for `n` units of `u` (S-CPU cycles at the nominal 6, SPC cycles rounded down, FX3 units floored: use dev_fx3_units_to_master for the exact value); the exact SPC conversion is
 * dev_spc_to_master. */
uint64_t dev_unit_clocks(DevUnit u, uint64_t n);
uint64_t dev_fx3_units_to_master(uint64_t units, unsigned *quarters);   /* whole master clocks and the quarters left: units = 4 * whole + quarters, exact */
uint64_t dev_spc_to_master(uint64_t spc_cycles);   /* ceil(c * 21477272 / 1025280), the old core's rtl_apu_master_of_spc_cycle */
uint64_t dev_spc_mesen_to_master(uint64_t spc_cycles);   /* ceil(c * 21477270 / 1024000): the mesence SPC clock */
uint64_t dev_master_to_spc_half(uint64_t master);  /* floor(m * 2050560 / 21477272): half-cycles, the old core's rtl_apu_half_ticks_at */
/* Standard table walk (printing for the first-difference tooling and the report): "id name anchor+due len vis" per entry. */
int dev_table_describe(const DevTable *t, char *buf, size_t n);
#endif
