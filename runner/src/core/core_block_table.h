/* core_block_table.h: the per-game block table of the compiled tier (spec 5.4, 8.1, 8.3).
 *
 * The generator (recompiler/newcore/block_table.py) writes one table per game as C, compiled with the game's code. A block is a QmBlockDef: its
 * source (AOT ROM or RAM image), its entry validation, and its members {shape_id, pc, runtime-extras mask}. Nothing else: a block's cycle
 * offsets and edges are composed from the device's shape table at run time (qm_block_compose_edges) and never stored, so one table serves
 * every timing model and every behavior/timing pair (the shape ids are keys; the tables behind them are the model's). A RAM-image block
 * names its image, keyed by (space, base, FNV-1a 64 of the bytes) (spec 8.1); its validation is the image's write-tracking check (8.2).
 *
 * The loader/validator is a structural check made once at load time (cheap: see block_table_test's printed cost); the authoritative check
 * that a composed block is right is publication identity (a block published through the bridge equals its members published one by one,
 * tests/core/block_table_test.c (D)). It checks, per block:
 *   - the table's version, member ranges (inside the table's member array, count > 0), source vs image vs validation;
 *   - a RAM-image block's member pcs lie inside its image;
 *   - every member's shape id (with and without its runtime extras) exists in every given table (every registered model's 65816 table);
 *   - the composition: for a table WITHOUT a compose op, the composed edges equal the members' own edge lists concatenated (offsets shifted);
 *     for a table WITH one (65816: the cut rules applied over the whole cycle sequence, which narrows and adds rows across member boundaries:
 *     a lag row narrowed to the kinds the previous member's last cycle can raise, fpga start-relative rows resolved against the previous
 *     member, mesence interrupt windows reaching back over several members), the composed length equals the sum of the members' own composed
 *     lengths, exactly one member-end row lies at each member's end, and the rows are sorted inside [0, length]. */
#ifndef CORE_BLOCK_TABLE_H
#define CORE_BLOCK_TABLE_H
#include <stdint.h>
#include "qm_unit.h"

#define QM_BLOCK_TABLE_VERSION 1u
#define QM_BT_NO_IMAGE 0xffffffffu

/* The address space a RAM image lives in (spec 8.1: images are keyed by space, base and hash). */
typedef enum QmRamSpace { QM_RAM_SPACE_WRAM = 0, QM_RAM_SPACE_SA1_IRAM, QM_RAM_SPACE_SA1_BWRAM, QM_RAM_SPACE_CART_RAM, QM_RAM_SPACE_COUNT } QmRamSpace;
typedef struct QmRamImageKey { uint32_t space; uint32_t base; uint32_t length; uint64_t fnv1a64; } QmRamImageKey;

typedef struct QmBlockTable {
  uint32_t version;                    /* QM_BLOCK_TABLE_VERSION */
  const char *shape_table;             /* the device table the shape ids are keys of ("65816") */
  const QmBlockDef *block;             /* the blocks; each block's members are a run of `member` */
  const uint32_t *block_image;         /* per block: index into `image`, or QM_BT_NO_IMAGE (AOT ROM) */
  uint32_t block_count;
  const QmRamImageKey *image; uint32_t image_count;
  const QmBlockMember *member; uint32_t member_count;
} QmBlockTable;

enum {
  QM_BT_OK = 0,
  QM_BT_E_VERSION,       /* unknown table version */
  QM_BT_E_MEMBER_RANGE,  /* the block's members are not inside the table's member array */
  QM_BT_E_EMPTY,         /* a block with no member */
  QM_BT_E_SOURCE,        /* source / image / validation disagree (ROM block with an image, RAM-image block without one or with no entry check) */
  QM_BT_E_PC_IMAGE,      /* a RAM-image member's pc is outside its image */
  QM_BT_E_SHAPE,         /* a member's shape id (or with its runtime extras) is not in a model's table */
  QM_BT_E_COMPOSE,       /* the composition failed (too many cycles or rows) */
  QM_BT_E_CONCAT,        /* no compose op: the composed edges differ from the concatenation */
  QM_BT_E_LENGTH,        /* compose op: the composed length differs from the sum of the members' own */
  QM_BT_E_MEMBER_END,    /* compose op: not exactly one member-end row at each member end */
  QM_BT_E_ORDER          /* rows not sorted, or outside [0, length] */
};
const char *core_block_table_error(int code);

typedef struct QmBlockTableIssue { int code; uint32_t block, member; const char *model; } QmBlockTableIssue;
#define QM_BT_MAX_ISSUES 8
typedef struct QmBlockTableCheck {
  uint32_t blocks, members, models;    /* what was checked */
  uint32_t concat_checked;             /* block x table checks done by exact concatenation (tables without a compose op) */
  uint32_t refined_checked;            /* block x table checks done against a compose op */
  uint32_t issues;                     /* total; the first QM_BT_MAX_ISSUES are kept */
  QmBlockTableIssue first[QM_BT_MAX_ISSUES];
} QmBlockTableCheck;

/* Validate against the given tables (names: for the issues). Returns 1 when there is no issue. */
int core_block_table_validate(const QmBlockTable *bt, const QmShapeTable *const *tables, const char *const *names, unsigned ntables, QmBlockTableCheck *out);
/* The same against every registered model's 65816 table (shape_model_at, shape65_for). */
int core_block_table_validate_models(const QmBlockTable *bt, QmBlockTableCheck *out);
#endif
