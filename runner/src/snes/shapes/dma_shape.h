/* dma_shape.h: the ONE uniform DMA shape format (architecture.md, "DMA ownership": one header and shape format for every DMA;
 * each device's DMA behavior lives in that device's own table set, there is no central table of chip DMA variants).
 *
 * A DmaShape is data: the costs of a DMA unit's parts (set-up, per-channel, per-slot, end), the edges where events may cut it
 * (granularity + a cut mask per part, bit QM_EVENT_BIT(kind)), and which named override ops the variant needs where a difference is
 * behavior and not numbers (DMA_OV_*). Shared code reads these fields and never tests the device. The unit classes of qm_unit.h
 * (QmDmaUnit and the variants) point at a DmaShape through their device's table set.
 *
 * Units: costs are in DEVICE clocks; clock_num/clock_den convert to master clocks (S-CPU 1/1, SA-1 2/1, Cx4 21477272/20000000 as
 * the old core runs it). Master-clock helpers below take that into account only where the old core does (Cx4's own clock). */
#ifndef SNES_SHAPES_DMA_SHAPE_H
#define SNES_SHAPES_DMA_SHAPE_H
#include <stdint.h>
#include "shape_ref.h"
#include "../queue/qm_base.h"

enum { DMA_EDGE_NONE = 0, DMA_EDGE_SLOT = 1, DMA_EDGE_ANY_CLOCK = 2 };   /* where events may split the unit: nowhere, at slot boundaries, at any clock */

/* flags */
enum {
  DMA_F_HALTS_CPU = 1u << 0,          /* the S-CPU is halted for the whole stretch (general DMA, HDMA, S-DD1); else contention only */
  DMA_F_OWN_CLOCK = 1u << 1,          /* runs on the device's own clock (SA-1, Cx4), not in the S-CPU's log */
  DMA_F_START_NEEDS_EDGE = 1u << 2,   /* its start is placed by the bridge's edge hook (write cycle + next fetch); else it starts at the write */
  DMA_F_CUT_NEEDS_LOG_BOARD = 1u << 3,/* an HDMA halt inside a slot cuts it only on a board that keeps the log's order (cart->logPublishes) */
  DMA_F_PER_LINE = 1u << 4,           /* HDMA: one unit per scanline per active channel (work from the channel state) */
  DMA_F_NO_BUS_CLOCKS = 1u << 5       /* charges no clocks of its own (SA-1 character conversion) */
};

/* Named override ops: a difference in behavior that numbers cannot express. The new core implements each as one op of the unit
 * class; the table only says which the variant overrides. */
enum {
  DMA_OV_SLOT_LENGTH = 1u << 0,       /* the slot's length comes from arbitration / region waits, not slot_clocks alone (SA-1, Cx4) */
  DMA_OV_BYTE_SOURCE = 1u << 1,       /* bytes come from a decompressor (S-DD1) */
  DMA_OV_ARM = 1u << 2,               /* arming per channel from the device's own enable bits and source window (S-DD1 $4800/$4801, C0-FF) */
  DMA_OV_BUS_LOCK = 1u << 3,          /* a same-space transfer wedges the bus (Cx4 cx4_lock) */
  DMA_OV_CONVERT = 1u << 4,           /* the transfer is a conversion (SA-1 character conversion type 1: on S-CPU reads; type 2: per line) */
  DMA_OV_TRANSFER_BYTE = 1u << 5,     /* the per-unit transfer function (A/B bus, pointer step) is device code */
  DMA_OV_START_PLACE = 1u << 6        /* the start edge is derived by the bridge (g_snes_dma_edge_hook) */
};

typedef struct DmaShape {
  const char *name;
  uint8_t unit_kind;                  /* QmKind (QM_UNIT_DMA_*) of the unit class this shape belongs to */
  uint8_t edge_granularity;           /* DMA_EDGE_* */
  uint16_t reserved;
  uint32_t flags;                     /* DMA_F_* */
  uint32_t overrides;                 /* DMA_OV_* */
  uint32_t clock_num, clock_den;      /* master clocks per device clock = num / den */
  /* set-up */
  uint32_t align_offset;              /* the grid is anchored at (start + align_offset): bsnes 0 (body at t = 0 mod grid), fpga 1 (first t = grid-1 strictly after the start) */
  uint32_t refresh_in_resume_rounding;/* 1: a refresh inside the stretch counts in the CPU resume-grid rounding of the halt (fpga), 0: it is excluded (bsnes) */
  uint32_t align_grid;                /* the start waits for the next multiple of this many master clocks: 1..grid (a boundary already reached costs the whole grid); 0 none */
  uint32_t setup_clocks;              /* after the alignment */
  uint32_t setup_unplaced;            /* total set-up when the start edge is unknown (alignment included) */
  uint32_t edge_write_end, edge_next, edge_preempted;   /* the start edge when the bridge cannot place the write: write cycle's end, next cycle, preempted cycle (master clocks) */
  /* per channel and per unit (slot) */
  uint32_t channel_clocks;            /* per channel (HDMA: the counter read of every live line) */
  uint32_t slot_clocks;               /* per transferred unit; 0 where DMA_OV_SLOT_LENGTH decides */
  uint32_t slot_by_kind[5];           /* SA-1: slot in device clocks per transfer kind (NONE, ROM->I-RAM, ROM->BW-RAM, I-RAM->BW-RAM, BW-RAM->I-RAM) */
  uint32_t lead_by_kind[5];           /* SA-1: device clocks before the first byte of a ROM-sourced transfer (the first word read) */
  uint32_t access_base;               /* Cx4: a bus access takes access_base + the region's wait register */
  int32_t  src_adjust_dst_ram;        /* Cx4: added to the source wait when the destination is the data RAM and the wait exceeds src_adjust_min_wait */
  uint32_t src_adjust_min_wait;
  /* HDMA */
  uint32_t reload_indirect_clocks;    /* an indirect channel's address read on a reload (two bytes) */
  uint32_t terminated_reads_alone;    /* an indirect channel's terminating counter: reads of 8 clocks when no later channel is live */
  uint32_t terminated_reads_later;    /*   ... and when one is */
  uint32_t halt_overhead_unplaced;    /* total halt = work + this when the host cannot place the halt (18) */
  uint8_t  unit_bytes[8];             /* bytes per unit by transfer mode */
  uint8_t  b_offset[8][4];            /* B-bus address offset of the n-th byte of a unit, by mode */
  /* end */
  uint32_t end_grid_preempted;        /* 1: the end waits for a whole number of preempted-cycle lengths since the start (1..preempted clocks) */
  uint32_t end_clocks;                /* fixed end cost otherwise */
  /* edges: which events cut which part (bit QM_EVENT_BIT(kind)); IRQ/NMI never (interrupts are taken at instruction ends) */
  uint64_t cut_setup, cut_slot, cut_end;
} DmaShape;

/* Behavior and timing are separate axes (spec 6.2a/6.2b). In a DmaShape the BEHAVIOR fields are `flags` and `overrides` (what accesses happen and
 * with what effects: named override ops); every other field is TIMING (lengths, landing, edge cuts). A preset is a pair {behavior ref, timing ref};
 * dma_shape_compose builds the shape of any pair from the two references' shapes, so a mixed preset is data (one more preset entry), not code. */
void dma_shape_compose(const DmaShape *behavior, const DmaShape *timing, DmaShape *out);

/* Every difference between the references, labeled by axis, with the evidence. One list per device file; the test checks that the list covers
 * exactly the fields in which the reference sets differ. */
typedef enum RefDiffAxis { REF_DIFF_TIMING = 0, REF_DIFF_BEHAVIOR = 1 } RefDiffAxis;
typedef struct RefDiff {
  const char *device, *table, *field;   /* e.g. "cx4", "cx4.dma", "src_adjust_dst_ram" */
  uint8_t axis;                         /* RefDiffAxis */
  uint8_t in_old_core;                  /* 1: the old core models it (the tables differ); 0: reported, the old core does not model it (tables equal) */
  const char *bsnes, *fpga, *evidence;
} RefDiff;
unsigned ref_diffs(const RefDiff **out);   /* every device's list, concatenated */

/* The hash of one shape and of a set (field by field, FNV-1a). */
uint64_t dma_shape_hash(uint64_t h, const DmaShape *s);
uint64_t dma_shape_set_hash(const DmaShape *s, unsigned n);

const DmaShape *dma_shape_find(const DmaShape *s, unsigned n, uint8_t unit_kind);

/* Numbers a unit takes from its shape. Channels: `bytes` per channel (0 = 65536). */
uint64_t dma_shape_body_clocks(const DmaShape *s, unsigned channels, const uint32_t *bytes);   /* sum(channel + bytes * slot) in device clocks */
/* The S-CPU halt of a placed start: align + setup + body + tail. *setup_out = align + setup, *tail_out = the tail. */
uint64_t dma_shape_halt_clocks(const DmaShape *s, uint64_t start, uint64_t body, uint32_t preempted, uint64_t *setup_out, uint64_t *tail_out);
uint64_t dma_shape_halt_unplaced(const DmaShape *s, uint64_t body);   /* set-up stand-in + body, no tail */
/* HDMA: clocks of the channel's bus work in one line: `transfer` the line sends data, `reload` it re-reads the counter, `terminated` the counter read was 0. */
uint32_t dma_shape_hdma_line_work(const DmaShape *s, unsigned mode, int indirect, int transfer, int reload, int terminated, int later_live);
uint32_t dma_shape_hdma_init_work(const DmaShape *s, int indirect, int terminated, int later_live);
uint32_t dma_shape_hdma_halt_unplaced(const DmaShape *s, uint32_t work);   /* 0 for no work, else work + overhead */
/* Edges: the first clock >= p (offset in the unit's body, master clocks) where `event_kind` may cut a unit of this shape, or UINT64_MAX when it
 * cannot at all before `body`. `setup_end`: end of the set-up part; `end_start`: where the end part begins. Part boundaries: [0,setup_end) set-up,
 * [setup_end,end_start) slots, [end_start, body) end. */
uint64_t dma_shape_find_edge(const DmaShape *s, uint64_t p, uint64_t setup_end, uint64_t end_start, uint64_t body, QmKind event_kind);
/* The slot-boundary edge list of a unit with `slots` slots of `slot` clocks after `setup_end` (DMA_EDGE_SLOT granularity; one edge per boundary,
 * cut_mask = the slot mask). Returns the count written (capped at cap). For ANY_CLOCK shapes the list is the slot boundaries too (the clock-exact
 * cut is dma_shape_find_edge). */
unsigned dma_shape_slot_edges(const DmaShape *s, uint64_t setup_end, unsigned slots, uint32_t slot, QmEdge *out, unsigned cap);

/* The registered table set of a device: QmShapeTable view (class QM_SHAPE_DMA); lookup key = unit_kind. Edges op unset (the edge function above). */
void dma_shape_table(QmShapeTable *out, const char *name, const DmaShape *s, unsigned n, uint64_t hash);

/* Per-device sets (each in shapes/<device>_dma_shapes.c): the table of one reference, and the descriptor registration of both. */
const DmaShape *scpu_dma_shapes(ShapeRef ref, unsigned *n);
const DmaShape *sa1_dma_shapes(ShapeRef ref, unsigned *n);
const DmaShape *sdd1_dma_shapes(ShapeRef ref, unsigned *n);
const DmaShape *cx4_dma_shapes(ShapeRef ref, unsigned *n);
int scpu_dma_shapes_register(void);
int sa1_dma_shapes_register(void);
int sdd1_dma_shapes_register(void);
int cx4_dma_shapes_register(void);
/* The pinned hashes (a changed table changes these; the owning test pins the same values). */
uint64_t scpu_dma_shapes_hash(ShapeRef ref);
uint64_t sa1_dma_shapes_hash(ShapeRef ref);
uint64_t sdd1_dma_shapes_hash(ShapeRef ref);
uint64_t cx4_dma_shapes_hash(ShapeRef ref);
#endif
