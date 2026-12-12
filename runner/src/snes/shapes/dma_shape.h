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

/* ---- Native columns (spec 1.3a): what the timing model's source does, beside the old core's columns above (edge_granularity, cut_*, halt_overhead_unplaced,
 * end_*). A shape with all native columns zero has none: the old columns decide (dma_shape_land falls back to them). The assembler and the segment driver read
 * these fields; no code anywhere tests which device or model it runs under (spec I1, I7). */
/* (1) landing granularity per event kind per DMA part: where, inside a part, an event may take effect. */
enum { DMA_LK_HDMA = 0, DMA_LK_REFRESH = 1, DMA_LK_COUNT };   /* event kinds that land inside a DMA: QM_EVENT_HALT_HDMA, QM_EVENT_HALT_REFRESH */
enum { DMA_PART_SETUP = 0, DMA_PART_SLOTS = 1, DMA_PART_END = 2, DMA_PARTS };   /* [0,setup_end) set-up, [setup_end,slots_end) channels and bytes, [slots_end,end) tail */
enum {
  DMA_LAND_DEFAULT = 0,   /* the old columns decide (edge_granularity, cut_* masks) */
  DMA_LAND_NONE,          /* never lands inside this part: it carries past the unit or waits for a later part */
  DMA_LAND_ANY,           /* at its own clock */
  DMA_LAND_SLOT,          /* the end of the next slot (a channel's overhead or a transferred unit); in the set-up part: its end */
  DMA_LAND_PART_END,      /* the end of the part only */
  DMA_LAND_STEP           /* the end of the next step: set-up = the align step and the set-up step, slots = steps of channel_step / slot_step clocks, tail = one step */
};
typedef struct DmaLanding {
  uint8_t land[DMA_LK_COUNT][DMA_PARTS];        /* DMA_LAND_* */
  uint16_t min_age[DMA_LK_COUNT][DMA_PARTS];    /* an event lands at an edge only when edge - due >= min_age clocks (bsnes hdmaRequested: 1 = not on the very clock, 16 inside the channel loop) */
  uint8_t slot_step, channel_step;              /* clocks of one step inside a slot / a channel's overhead, for DMA_LAND_STEP */
  uint8_t end_lands[DMA_LK_COUNT];              /* 1: an event of the kind whose point is reached by the end of the DMA's last step lands at the end of the unit (bsnes: the refresh the tail step's end reaches runs before the next cycle, cpu/timing.cpp:66-77) */
} DmaLanding;
/* (2) the charge of this unit when it runs NESTED inside another DMA's stretch (an HDMA served by the DMA's own edge). */
typedef struct DmaNested {
  uint8_t defined;          /* 1: this unit has a nested rule; 0: it is charged stand-alone (align + set-up + work + tail) */
  uint8_t align_grid;       /* alignment step before the unit (clocks to the next multiple, 1..grid); 0 none */
  uint8_t align_counts;     /* the alignment counts in the host's tail rounding */
  uint8_t setup_counts;     /* the set-up and the work count in the host's tail rounding */
  uint8_t tail;             /* 1: it has a tail to the preempted cycle's grid of its own; 0 none */
} DmaNested;
/* (3) two units pending at one edge: the lower rank runs first. A unit that runs first at a shared edge is charged by its nested rule and its clocks do not count in
 * the next unit's rounding; the unit after it realigns from the new position. */
typedef struct DmaSameEdge {
  uint8_t defined, rank, unaligned, realign;
  uint8_t shared_delay;     /* 1: the requests of both units arm ONE start delay (every arming costs a call that only clears it) and one request is served per call, the HDMA first
                             * (MesenCE ProcessPendingTransfers, SnesDmaController.cpp:380-417); 0: each lands at its own edge, both at one edge when they coincide (bsnes). Hashed only when set. */
} DmaSameEdge;
/* (4) device-specific timing data of a DMA that numbers per slot cannot hold. */
#define DMA_CT_ROM  (1u << 1)   /* memory classes of a conflict test: the BUS_MEM_* values of bus_timing.h as bits */
#define DMA_CT_BWRAM (1u << 2)
#define DMA_CT_IRAM (1u << 3)
typedef struct DmaDeviceNative {
  uint8_t conflict_tests[5][2];   /* SA-1: per transfer kind, the memory classes tested for an S-CPU conflict (DMA_CT_* masks), in order, after the slot's conflict-free steps; each test that finds a conflict adds conflict_step clocks. 0 = none */
  uint8_t conflict_step;          /* device clocks one conflicting test adds (SA-1: 1) */
  int8_t  access_other_adjust;    /* Cx4: added to access_base for an access that is neither cartridge ROM nor RAM (the data RAM, I/O): bsnes -1 (it costs 0), the old core and fpga 0 (it costs 1) */
} DmaDeviceNative;
/* (5) step rows inside a slot (spec 5.3 STEP EDGES): a slot that is several atomic model steps (MesenCE's Cx4 byte: a source Step and a destination Step) lists the boundary after step
 * `after_step` (1-based; the boundary after the last step is the slot boundary, cut_slot) with the events that may cut there; an empty mask is "explicitly not cuttable". Absent rows
 * (n = 0) say nothing about steps inside a slot (the old columns decide). */
#define DMA_STEP_ROWS 4
typedef struct DmaStepRow { uint8_t after_step; uint64_t cut_mask; } DmaStepRow;
typedef struct DmaSlotSteps { uint8_t n; DmaStepRow row[DMA_STEP_ROWS]; } DmaSlotSteps;
/* (6) the DMA family's rules between its requests (designs/dma-cut-merge.md): an HDMA cutting the general DMA (D12), the requests served at one edge forming
 * one halt (D14), a request withdrawn after its acceptance (D16). Read from the general DMA's row ([0]) of the execution model's DMA rule set. Hashed only when
 * defined. */
enum { DMA_JOIN_NONE = 0, DMA_JOIN_EDGE = 1 };
typedef struct DmaFamily {
  uint8_t defined;
  uint8_t cancel_init;      /* an HDMA init clears the general-DMA enable of its enabled channels */
  uint8_t cancel_line;      /* a line HDMA clears the general-DMA enable of its active channels */
  uint8_t keep_one_byte;    /* a cut at a channel's overhead edge (before its first byte) still moves one byte */
  uint8_t das_residue;      /* the byte before a cut does not count down its channel's DAS (the count is tested before it is decremented) */
  uint8_t cut_hdma_tail;    /* a nested HDMA whose cut leaves the host no channel takes a tail of its own, rounded over the host's counted clocks */
  uint8_t empty_halts;      /* a general DMA whose channels were all cut before it ran still halts (alignment, set-up, tail); 0: it is skipped (no halt) */
  uint8_t join;             /* DMA_JOIN_EDGE: a DMA-family halt applied at edge E takes the other requests due by E - join_lead into the same halt, in same_edge.rank order */
  uint8_t join_lead;        /* clocks the other request must precede the edge by to join */
  uint8_t carried_counter;  /* the DMA counter (counted clocks mod 24) carries over halts: an unaligned HDMA that leaves no channel enabled rounds its tail from it */
  uint8_t stale_accept;     /* a request withdrawn (or served with nothing to run) after its acceptance leaves the acceptance standing: the next request lands at
                             * the first edge at or after it is seen, with no acceptance cycle */
} DmaFamily;
typedef struct DmaNative {
  DmaLanding landing;
  DmaSlotSteps steps;
  DmaNested nested;
  DmaSameEdge same_edge;
  DmaDeviceNative device;
  DmaFamily family;
  const char *source;       /* citation and, per field, "measured" / "assumed" (not hashed) */
} DmaNative;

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
  uint32_t init_terminated_reads_later;  /* the same at HDMA INIT (a counter of $00 on an indirect channel): bsnes/fpga 2 (explicit, = terminated_reads_later); MesenCE 1 (InitHdmaChannels reads the counter and one byte). Hashed only when it differs from terminated_reads_later */
  uint32_t halt_overhead_unplaced;    /* total halt = work + this when the host cannot place the halt (18) */
  uint8_t  unit_bytes[8];             /* bytes per unit by transfer mode */
  uint8_t  b_offset[8][4];            /* B-bus address offset of the n-th byte of a unit, by mode */
  /* end */
  uint32_t end_grid_preempted;        /* 1: the end waits for a whole number of preempted-cycle lengths since the start (1..preempted clocks) */
  uint32_t end_clocks;                /* fixed end cost otherwise */
  /* edges: which events cut which part (bit QM_EVENT_BIT(kind)); IRQ/NMI never (interrupts are taken at instruction ends) */
  uint64_t cut_setup, cut_slot, cut_end;
  DmaNative native;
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
/* ---- The native landing and charging (used by the assembler and the segment driver) ---- */
/* A unit's layout, in master clocks from its start: the align step, the set-up step, runs of equal steps (a channel's overhead, a channel's bytes), the tail step. */
typedef struct DmaRun { uint32_t clocks, unit, step; } DmaRun;   /* `unit` = slot length (SLOT edges), `step` = step length (STEP edges); clocks is a multiple of both */
#define DMA_LAYOUT_RUNS 24
typedef struct DmaLayout {
  uint64_t align, setup;
  unsigned nruns; DmaRun run[DMA_LAYOUT_RUNS];
  uint64_t tail;
} DmaLayout;
/* General DMA of `nch` channels (<= 8) with `bytes` per channel (0 = 65536). */
void dma_shape_layout_general(const DmaShape *s, uint64_t align, unsigned nch, const uint32_t *bytes, uint64_t tail, DmaLayout *out);
/* HDMA with `work` clocks of bus work (counter reads and bytes: steps of channel_step). Nested: tail 0. */
void dma_shape_layout_hdma(const DmaShape *s, uint64_t align, uint64_t work, uint64_t tail, DmaLayout *out);
/* The offset (from the unit's start) of the first edge at which an event of `kind` due at offset `p` (may be negative: due before the unit) takes effect, or
 * UINT64_MAX when it does not inside the unit. Reads the native landing columns; DMA_LAND_DEFAULT parts use the old columns. */
uint64_t dma_shape_land(const DmaShape *s, const DmaLayout *lay, int64_t p, QmKind kind);
/* A unit nested in a host DMA's stretch, starting at absolute clock `at`: returns its total clocks (alignment + set-up + work + tail); *counted = the clocks that
 * count in the host's tail rounding. A unit without a nested rule is charged stand-alone (the host's rounding sees none of it). */
uint64_t dma_shape_nested_clocks(const DmaShape *nested, uint64_t at, uint64_t work, uint64_t *counted);
/* The host's total with nested units inside: align + set-up + body + nested_total, the tail rounding align + set-up + body + nested_counted. */
uint64_t dma_shape_halt_clocks_nested(const DmaShape *host, uint64_t start, uint64_t body, uint32_t preempted, uint64_t nested_total, uint64_t nested_counted, uint64_t *setup_out, uint64_t *tail_out);
/* `first` (lower same-edge rank) and `host` pending at the edge at absolute clock `start`: the first runs with its nested charge, the host then realigns from where the
 * first ended; returns the total stretch. */
/* The shared start delay (same_edge.shared_delay = 1) played over the cycle starts start[0..n-1] (ascending): the HDMA request fired at hdma_fire and the general DMA's flags set at dma_set (the end of
 * the $420B write's cycle) become pending at the first call at or after them; each arming sets the delay; a call clears the delay, or else serves the HDMA, or else the DMA. Returns the starts the HDMA
 * and the DMA are served at (UINT64_MAX: not within the list) and sets *hdma_nested to 1 when the DMA's channel flag is already set when the HDMA runs (the write has executed: HDMA charged by its
 * nested rule, no alignment and no tail, SnesDmaController.cpp:258-263 + :422-426) and 0 when it is not (stand-alone). Returns 0 when the shape has no shared delay. */
int dma_shape_shared_start(const DmaShape *host, const uint64_t *start, unsigned n, int64_t hdma_fire, int64_t dma_set, uint64_t *hdma_at, uint64_t *dma_at, int *hdma_nested);
uint64_t dma_shape_same_edge_halt(const DmaShape *first, uint64_t first_work, const DmaShape *host, uint64_t start, uint64_t body, uint32_t preempted);

/* SA-1 normal DMA: device clocks of one byte of transfer `kind` (1 ROM->I-RAM, 2 ROM->BW-RAM, 3 I-RAM->BW-RAM, 4 BW-RAM->I-RAM): slot_by_kind plus conflict_step for each of the
 * kind's tests for which conflict(ctx, clocks_so_far, class_mask) says some class in the mask conflicts. conflict NULL: none. */
typedef int (*DmaConflictFn)(void *ctx, unsigned clocks_so_far, unsigned class_mask);
unsigned dma_shape_sa1_slot_clocks(const DmaShape *s, unsigned kind, DmaConflictFn conflict, void *ctx);
/* Cx4 DMA: Cx4 clocks of one byte: an access takes access_base + the region's wait register (ROM, cartridge RAM) or access_base + access_other_adjust (anything else); fpga takes
 * src_adjust_dst_ram off a source wait above src_adjust_min_wait when the destination is not ROM/RAM data RAM (the data RAM is DMA_SPACE_OTHER here). */
enum { DMA_SPACE_OTHER = 0, DMA_SPACE_ROM = 1, DMA_SPACE_RAM = 2 };
unsigned dma_shape_cx4_byte_clocks(const DmaShape *s, unsigned src, unsigned dst, unsigned wait_rom, unsigned wait_ram);

/* The slot-boundary edge list of a unit with `slots` slots of `slot` clocks after `setup_end` (DMA_EDGE_SLOT granularity; one edge per boundary,
 * cut_mask = the slot mask). Returns the count written (capped at cap). For ANY_CLOCK shapes the list is the slot boundaries too (the clock-exact
 * cut is dma_shape_find_edge). */
unsigned dma_shape_slot_edges(const DmaShape *s, uint64_t setup_end, unsigned slots, uint32_t slot, QmEdge *out, unsigned cap);

/* The registered table set of a device: QmShapeTable view (class QM_SHAPE_DMA); lookup key = unit_kind. Edges op unset (the edge function above). */
void dma_shape_table(QmShapeTable *out, const char *name, const DmaShape *s, unsigned n, uint64_t hash);

/* Per-device sets (each in shapes/<device>_dma_shapes.c): the table of one reference, and the descriptor registration of both. */
const DmaShape *scpu_dma_shapes(ShapeRef ref, unsigned *n);
/* The same set with the placement rules (landing, nested, same_edge, family: DmaShape.native) of the execution model named like `ref` laid over it, read from that model's DMA rows
 * (dma.native_general, dma.native_hdma; em_bsnes.h, em_fpga.h, em_mesence.h). The table itself holds no placement rule; the board composes the same way from a pair. */
const DmaShape *scpu_dma_shapes_ruled(ShapeRef ref, unsigned *n);
const DmaShape *sa1_dma_shapes(ShapeRef ref, unsigned *n);
const DmaShape *sdd1_dma_shapes(ShapeRef ref, unsigned *n);
const DmaShape *cx4_dma_shapes(ShapeRef ref, unsigned *n);
int scpu_dma_shapes_register(void);
int sa1_dma_shapes_register(void);
int sdd1_dma_shapes_register(void);
int cx4_dma_shapes_register(void);
int sdd1_dma_shapes_register_mesence(void);   /* the mesence row under ("sdd1", SHAPE_REF_MESENCE, QM_SHAPE_DMA) */
int cx4_dma_shapes_register_mesence(void);   /* the mesence row under ("cx4", SHAPE_REF_MESENCE, QM_SHAPE_DMA); cx4_dma_shapes_register stays bsnes + fpga */
/* The pinned hashes (a changed table changes these; the owning test pins the same values). */
uint64_t scpu_dma_shapes_hash(ShapeRef ref);
uint64_t sa1_dma_shapes_hash(ShapeRef ref);
int sa1_dma_shapes_register_mesence(void);   /* ("sa1", mesence, QM_SHAPE_DMA) */
uint64_t sdd1_dma_shapes_hash(ShapeRef ref);
uint64_t cx4_dma_shapes_hash(ShapeRef ref);
#endif
