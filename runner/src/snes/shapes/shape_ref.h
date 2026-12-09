/* shape_ref.h: timing references and the registry of per-device shape table sets (designs/architecture.md: "Timing models are
 * pluggable", "Shapes", "Single source of timing").
 *
 * One table set per (device, timing reference). Storage is shared where the reference makes no difference: two descriptors then
 * point at the same table and carry the same hash. Each descriptor has its own name and pinned hash; a table is built from the old
 * core's behavior (tests/shapes probe it) and the hash is checked by the owning test, so a stale table fails loudly.
 * A device's unit classes (insn, DMA, halt, bus timing) register under the device's name; the DMA shapes of a device are in that
 * device's own file (shapes/<device>_dma_shapes.c), never in a central variant table. */
#ifndef SNES_SHAPES_SHAPE_REF_H
#define SNES_SHAPES_SHAPE_REF_H
#include <stddef.h>
#include <stdint.h>
#include "../queue/qm_base.h"

typedef enum ShapeRef { SHAPE_REF_BSNES = 0, SHAPE_REF_FPGA = 1, SHAPE_REF_COUNT } ShapeRef;
static inline const char *shape_ref_name(ShapeRef r) { return r == SHAPE_REF_FPGA ? "fpga" : "bsnes"; }
/* The preset pair (spec 6.2b): SNESRECOMP_TIMING_REF is the combined switch; SNESRECOMP_BEHAVIOR and SNESRECOMP_TIMING override it per axis.
 * A value other than "fpga" (or none) is bsnes. The tables of a pair: behavior fields from `behavior`, the rest from `timing`. */
typedef struct ShapePreset { ShapeRef behavior, timing; } ShapePreset;
static inline ShapeRef shape_ref_parse(const char *v, ShapeRef dflt) { return !v || !*v ? dflt : (v[0] == 'f' && v[1] == 'p' && v[2] == 'g' && v[3] == 'a' && !v[4]) ? SHAPE_REF_FPGA : SHAPE_REF_BSNES; }
ShapePreset shape_preset_from_env(void);

/* Table kinds beyond QmShapeClass (insn, DMA, halt): bus timing is data the instruction shapes read through the device. */
typedef enum ShapeTableKind { SHAPE_TBL_DMA = 0, SHAPE_TBL_HALT, SHAPE_TBL_BUS, SHAPE_TBL_KINDS } ShapeTableKind;

typedef struct ShapeSetDesc {
  const char *device;       /* "scpu", "sa1", "sdd1", "cx4": the device descriptor name the set registers under */
  ShapeRef ref;
  ShapeTableKind kind;
  const char *name;         /* e.g. "scpu.dma.bsnes" */
  uint32_t count;           /* entries */
  uint64_t hash;            /* pinned (computed from the table, compared with the pin by the test and by shape_set_verify) */
  const void *table;        /* the entries (DmaShape[], HaltShape[], BusTiming*) */
} ShapeSetDesc;

/* FNV-1a, 64 bit, over the 8 little-endian bytes of v (the one hash of every table set; values are mixed field by field, never raw
 * struct bytes, so padding and layout do not enter). */
static inline uint64_t shape_hash_mix(uint64_t h, uint64_t v) {
  for (unsigned i = 0; i < 8; i++) { h ^= (v >> (8u * i)) & 0xffu; h *= 0x100000001b3ull; }
  return h;
}
#define SHAPE_HASH_INIT 0xcbf29ce484222325ull
static inline uint64_t shape_hash_str(uint64_t h, const char *s) { while (*s) h = shape_hash_mix(h, (uint8_t)*s++); return h; }

/* The registry: the device's table-set files add their descriptors; consumers (the new core's device classes) look them up by
 * (device, reference, kind). Not thread safe; filled once at startup. */
int shape_register(const ShapeSetDesc *d);                       /* 0 on success; -1 when full or a duplicate (device, ref, kind) */
const ShapeSetDesc *shape_find(const char *device, ShapeRef ref, ShapeTableKind kind);
unsigned shape_registered(void);
void shape_registry_clear(void);                                 /* tests */
#endif
