/* dev_spec: the common part of the device headers (dev_*.h): what a device header is made of. A device header is NEUTRAL: it says which behavior rows the device has
 * (id, name, kind, a generic description, the targeted case), which cost-table header it requires from every engine (cost_*.h), and for a device CPU the three sections it must
 * define so that the one cut logic can serve it (entry classes, edge rows, block data; designs/device-cpu-unify.md section 2 and 6). It holds no value, no engine name and no citation.
 * Every execution model (the engine headers, em_*.h) implements every device header: a value and a citation for each row, or a declared stub (EmStub below). */
#ifndef SNES_DEV_SPEC_H
#define SNES_DEV_SPEC_H
#include <stddef.h>
#include <stdint.h>
#include "em_frame.h"

typedef struct EmRowDef {
  uint32_t id;               /* device-specific rule id (the DevEmRule.id every engine's unit uses for this row) */
  uint8_t kind;              /* EM_RK_VALUE (a scalar) or EM_RK_ROWS (a table of fixed-size records) */
  const char *name;          /* neutral row name */
  const char *desc;          /* generic description: what the row decides (no value, no engine) */
  const char *case_probe;    /* the targeted case: probe ROM id ("" = none yet) */
  const char *case_trace;    /* the targeted case: golden trace path ("" = none yet) */
} EmRowDef;

/* The kinds of device. A device CPU (EM_DK_CPU) runs instructions on its own clock and is caught up to the S-CPU; the other kinds have no instruction stream. */
enum { EM_DK_CPU = 1, EM_DK_DMA = 2, EM_DK_EVENT = 3, EM_DK_PERIPHERAL = 4 };
/* A section of a device CPU's header: defined (where names the place its definition is read), pending (a later step of the device-CPU design, named), or not applicable. */
enum { EM_SEC_NONE = 0, EM_SEC_DEFINED = 1, EM_SEC_PENDING = 2, EM_SEC_NA = 3 };
typedef struct EmSection { uint8_t state; const char *where; } EmSection;
/* The cost-table header a device requires (cost_*.h): either segment rows (EmCostSegDef, keyed like DevCostRow) every engine's table must give, or the shape tables that carry the
 * step cost until it becomes rows (named), or none (the device has no step cost of its own). */
enum { EM_COST_SEGMENTS = 1, EM_COST_SHAPE_TABLES = 2, EM_COST_NONE = 3 };
typedef struct EmCostSegDef { uint32_t seg; const char *name; const char *desc; uint8_t required; } EmCostSegDef;
typedef struct EmCostSpec {
  EmDevice dev; uint8_t kind; const char *name;
  const EmCostSegDef *segs; unsigned nsegs;     /* EM_COST_SEGMENTS */
  const char *tables;                           /* EM_COST_SHAPE_TABLES: the carrying tables; EM_COST_NONE: why there is none */
} EmCostSpec;
typedef struct EmModelDev {
  EmDevice dev;
  const EmRowDef *rows;
  unsigned nrows;
  const char *id;                 /* short device id ("scpu") */
  uint8_t kind;                   /* EM_DK_* */
  const EmCostSpec *cost;         /* the cost-table header this device requires */
  EmSection entry_classes, edge_rows, block_data;   /* device CPUs: the three sections (designs/device-cpu-unify.md section 2, 6) */
} EmModelDev;

/* What an engine may declare instead of implementing a device header: `unsupported` (the engine does not have the device; a run that needs it is refused at open) or `borrowed`
 * from another engine (the engine runs the device with that engine's rows; marked and named in the run log). Stored in DevExecUnit.stub / .stub_from (em_frame.h). */
enum { EM_STUB_NONE = 0, EM_STUB_UNSUPPORTED = 1, EM_STUB_BORROWED = 2 };

/* the packing of the scalar rows that give several numbers (a row's value is one int64): two bytes, four bytes, the register power-on contents, the short-line H-IRQ rule */
#define EM_P2(a, b) ((int64_t)((uint64_t)(uint8_t)(a) | (uint64_t)(uint8_t)(b) << 8))
#define EM_P4(a, b, c, d) ((int64_t)((uint64_t)(uint8_t)(a) | (uint64_t)(uint8_t)(b) << 8 | (uint64_t)(uint8_t)(c) << 16 | (uint64_t)(uint8_t)(d) << 24))
#define EM_POWER_REGS(dma, wrmpya, wrdiva, rdio_wrio, dma_unused_open) ((int64_t)((uint64_t)(uint8_t)(dma) | (uint64_t)(uint8_t)(wrmpya) << 8 | (uint64_t)(uint16_t)(wrdiva) << 16 | \
                                                                                  (uint64_t)(uint8_t)(rdio_wrio) << 32 | (uint64_t)(uint8_t)(dma_unused_open) << 40))
#define EM_SHORT_END(due, line) ((int64_t)((uint64_t)(uint16_t)(int16_t)(due) | (uint64_t)(uint16_t)(line) << 16))
/* rule initializers shared by every device's units */
#define EM_RULE_VALUE(id, v, name, cite) { (id), EM_RK_VALUE, (v), NULL, 0, 0, name, cite, NULL, NULL }
#define EM_RULE_ROWS(id, rows_, n, size, name, cite) { (id), EM_RK_ROWS, 0, (rows_), (n), (size), name, cite, NULL, NULL }
#define EM_RULE_NONE(id, name, cite) { (id), EM_RK_REMOVED, 0, NULL, 0, 0, name, cite, NULL, NULL }
#define EM_ROW(id_, kind_, name_, desc_) { (id_), (kind_), (name_), (desc_), "", "" }
/* a stub: a unit that holds no rule (an engine without the device) */
#define EM_STUB_UNIT(dev_, model_, stub_, from_) { (dev_), (model_), NULL, NULL, 0, NULL, (stub_), (from_) }
#endif
