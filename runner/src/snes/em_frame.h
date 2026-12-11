/* em_frame: the frame of the execution-model / cost-model restructure (spec.md 6.1-6.8, restructure-plan.md step (b), branch refactor/em-frame).
 *
 * Two data types, one per device and per model:
 *   DevCostTable  the COST model of a device (spec 6.2): the lengths of indivisible segments (rows keyed by segment kind and a selector) and the
 *                 device's clock ratio. Data only: no order, no position, no selection.
 *   DevExecUnit   the EXECUTION-model unit of a device (spec 6.3): the rules for how the device's segments are chosen, assembled and ordered and
 *                 every point in time and latency (rules keyed by id: a scalar, or a table of fixed-size records).
 * The cost table has one BASE definition (the bsnes v115 behavior) and per-engine OVERRIDES (central-queue.md "Device pattern"). The execution-model unit of an engine is FULL
 * (refactor/em-neutral, em_model.h: the neutral header lists the rows, each engine's unit gives every one, `base` NULL: no engine inherits from another); the mechanism below
 * (base chain, tombstones) stays for the cost table and for units a test builds. A unit or table with `base` set
 * holds only the rows that differ from its base; resolving it applies the overrides over the base's rows (a row of the same key replaces, a new key
 * adds, a tombstone removes). bsnes has no base; mesence and fpga hold overrides only. The resolved view of a unit is what its hash covers (spec 6.8).
 *
 * refactor/em-scpu moved the S-CPU's data into them (em_bsnes.h, em_fpga.h, em_mesence.h: bus map, idle and stopped step as cost rows; cut rules, 65816 cycle-list overrides, dummy_write_starts,
 * stop_blocked as unit rules): the ShapeModel fields the generator and the per-cycle code read are their resolved view, filled at registration. The behavior rows of
 * the S-CPU (beam points, register rules, reset entry, halt kinds) and of the DMA, refresh, PPU, APU and SA-1 units (the engine headers; refactor/em-neutral2) are rows too: ShapeScpuPoints is
 * their resolved view. The other devices' cost tables carry no rows yet, nor do the other devices' units; their entries (DMA/halt/event views) are today's, reached through `legacy`, the model whose hand-written tables still hold the data
 * (for the S-CPU it is the descriptor whose fields are the resolved view). A device's branch (refactor/em-scpu-events, ...) moves its data into rows the same way. Nothing
 * here is on the per-step path: entries are built once per pair (EmCache) and read through the same pointers as before (spec 6.7).
 *
 * What the later branches need from the types (designed in, built nowhere yet):
 *   - row tables of any record size (insn-behavior.md R1 idle rows, R2 mode programs; shape65 sequences, extras, idleIRQ variants, dummy_write_starts,
 *     stop_blocked, cut rules): DevEmRule.rows/nrows/rowsize with a scalar `value` for the named, cited switches (FPGA_WAI_THREE_INTERNALS, ...);
 *   - the citation of every rule (name, cite) which is documentation and not hashed;
 *   - attribution (spec 6.10): em_unit_find reports which unit supplied a rule (the base or an override) so an entry can be marked native / overridden;
 *   - borrowing (spec 6.4/6.6): an EmPair names the model each device's unit and table came from, per device (today: both from the pair's two models). */
#ifndef SNES_EM_FRAME_H
#define SNES_EM_FRAME_H
#include <stddef.h>
#include <stdint.h>
#include "shape_model.h"
#include "shape65.h"

/* The device rule sets of spec 6.3 (port devices: central-queue.md, "port devices belong to each execution model"). */
typedef enum EmDevice {
  EM_DEV_SCPU = 0, EM_DEV_DMA, EM_DEV_REFRESH, EM_DEV_PPU, EM_DEV_APU, EM_DEV_SA1, EM_DEV_SFX, EM_DEV_CX4, EM_DEV_DSP1, EM_DEV_SDD1, EM_DEV_MSU1,
  EM_DEV_FX3, EM_DEV_PORT, EM_DEV_COUNT
} EmDevice;
const char *em_device_name(EmDevice d);

/* ---- the cost table ---- */
/* One indivisible segment: kind `seg` (device-specific ids, owned by the device's branch) selected by `sel` (a memory class, a speed, a channel; 0 when
 * the kind has one length), `clocks` master clocks. `source` cites the evidence. Rows of one table have distinct (seg, sel). */
typedef struct DevCostRow { uint32_t seg, sel, clocks; const char *source; } DevCostRow;
typedef struct DevCostTable {
  EmDevice dev;
  const char *model;                 /* the model this table belongs to ("bsnes", "fpga", "mesence") */
  const struct DevCostTable *base;   /* NULL: this table is the base (bsnes); else only the rows that differ from base's resolved rows */
  const DevCostRow *rows; unsigned nrows;
  uint32_t ratio_num, ratio_den;     /* the device's clock ratio against the master clock (0/0: none); data of the cost model (spec 6.2) */
  const struct ShapeModel *legacy;   /* the model whose hand-written tables hold this device's data until it moves (see above) */
} DevCostTable;

/* ---- the execution-model unit ---- */
enum { EM_RK_REMOVED = 0,   /* an override's tombstone: the base's rule of this id does not exist in this model */
       EM_RK_VALUE = 1,     /* a scalar: a named, cited switch or constant (value) */
       EM_RK_ROWS = 2 };    /* a table: nrows records of rowsize bytes at rows (records without padding bytes: they are hashed as bytes) */
typedef struct DevEmRule {
  uint32_t id;                       /* device-specific rule id (owned by the device's branch); distinct in one unit */
  uint8_t kind;                      /* EM_RK_* */
  int64_t value;
  const void *rows; uint32_t nrows, rowsize;
  const char *name, *cite;           /* what the rule is, the evidence (documentation: not hashed) */
  const char *note, *needs;          /* documentation, not hashed: what the base does instead; what an interpreter would need to change for the rule to be what runs (NULL: none) */
} DevEmRule;
typedef struct DevExecUnit {
  EmDevice dev;
  const char *model;
  const struct DevExecUnit *base;    /* NULL: the base (bsnes); else only the overrides of base's resolved rules */
  const DevEmRule *rules; unsigned nrules;
  const struct ShapeModel *legacy;
  uint8_t stub;                      /* EM_STUB_*: 0 for a unit with rows; else the engine declares the device unsupported, or borrowed from the engine named by stub_from (dev_spec.h) */
  const char *stub_from;
} DevExecUnit;

/* Resolution. find: the rule of `id` as the unit sees it (its own, else its base's, ...); *from (optional) is the unit that holds it; returns 0 when
 * there is none or the nearest holder is a tombstone. resolve: the visible rules sorted by id (no tombstones), up to cap pointers; returns the count, or
 * ~0u when cap is too small or the base chain is longer than EM_MAX_CHAIN (or cyclic). */
#define EM_MAX_CHAIN 8
int em_unit_find(const DevExecUnit *u, uint32_t id, const DevEmRule **rule, const DevExecUnit **from);
unsigned em_unit_resolve(const DevExecUnit *u, const DevEmRule **out, unsigned cap);
int em_cost_find(const DevCostTable *t, uint32_t seg, uint32_t sel, const DevCostRow **row, const DevCostTable **from);   /* the cost model has no tombstones: a row cannot be removed */
unsigned em_cost_resolve(const DevCostTable *t, const DevCostRow **out, unsigned cap);
/* The hashes (FNV-1a 64) of the resolved view: device, ratio (cost), and for each visible row in key order its key and its numbers or record bytes.
 * Names, citations, the model name and the base/override split are not hashed, so a model whose overrides equal another's rows hashes equal, and a
 * unit with no overrides hashes as its base. 0 on a malformed chain. */
uint64_t em_unit_hash(const DevExecUnit *u);
uint64_t em_cost_hash(const DevCostTable *t);

/* ---- the builder ---- */
/* A device's builder produces the entries (today's layouts: shape65 tables, DMA/halt/event views) from its unit and cost table. Registered per device;
 * the S-CPU's is built in (below). `eu` and `ct` may belong to different models (a mixed pair). Returns an opaque entry set owned by the builder (cached
 * forever, like shape65_for_pair's tables), NULL on failure. */
typedef const void *(*EmBuildFn)(const DevExecUnit *eu, const DevCostTable *ct);
int em_register_builder(EmDevice dev, EmBuildFn fn);   /* 0 when the device has one (the S-CPU's cannot be replaced) or dev is out of range */
EmBuildFn em_builder(EmDevice dev);
const void *em_build(EmDevice dev, const DevExecUnit *eu, const DevCostTable *ct);   /* NULL when the device has no builder */
/* The S-CPU's 65816 table of the pair (eu, ct): the execution model's sequences timed by the cost model, built from the descriptors whose S-CPU fields are the resolved
 * view of the unit and table (em_engines.h); NULL when the unit lacks the shared-sequence facts the builder checks. */
const Shape65Table *em_build_scpu(const DevExecUnit *eu, const DevCostTable *ct);

/* The unit and table of a registered model for a device (built on first use, stable pointers). The base is the bsnes model's; a model other than bsnes
 * holds no overrides yet. NULL when m is NULL or the device has none. */
const DevExecUnit *em_exec_unit(EmDevice dev, const ShapeModel *m);
const DevCostTable *em_cost_table(EmDevice dev, const ShapeModel *m);

/* ---- the per-pair cache (spec 6.7, 6.14) ---- */
/* The entries of one (execution model, cost model) pair, built once on first request for the pair and kept for the process (caches are kept per pair and
 * never flushed or rewritten, spec 6.14). The run selects its pair at start (spec 6.1b) and takes its entries from here; a lookup afterwards is the
 * pointer it already holds, so the run-time cost is what it was. */
typedef struct EmCache EmCache;
const EmCache *em_cache_for(const ShapeModel *exec, const ShapeModel *cost);
const ShapeModel *em_cache_exec_model(const EmCache *c);
const ShapeModel *em_cache_cost_model(const EmCache *c);
const DevExecUnit *em_cache_unit(const EmCache *c, EmDevice dev);   /* the pair's unit of the device (the execution model's) */
const DevCostTable *em_cache_cost(const EmCache *c, EmDevice dev);  /* the pair's table of the device (the cost model's) */
const void *em_cache_entries(const EmCache *c, EmDevice dev);      /* the device's built entries, or NULL (no builder) */
const Shape65Table *em_cache_scpu(const EmCache *c);
unsigned em_cache_builds(const EmCache *c);                          /* builder calls this cache has made (once per device with a builder, at creation) */
/* "execution model X, cost model Y" with the hashes of the S-CPU's unit and table: the run line's text (spec 6.10). */
int em_cache_describe(const EmCache *c, char *buf, size_t n);
#endif
