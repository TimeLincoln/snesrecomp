/* shape_ref.h: timing references and the hash helpers of the shape tables (the per-device table sets are in device_shapes.h) (designs/architecture.md: "Timing models are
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
#include "../timing_ref.h"

/* One reference enum for every table: the timing_ref.h one (bsnes = 0, fpga = 1). */
typedef SnesTimingRef ShapeRef;
#define SHAPE_REF_BSNES SNES_TIMING_REF_BSNES
#define SHAPE_REF_FPGA SNES_TIMING_REF_FPGA
#define SHAPE_REF_COUNT 2   /* the references the chip cores can be probed under (SNESRECOMP_TIMING_REF = bsnes|fpga): per-reference arrays and registration loops of the chip tables */
/* Third model (user, 2026-12-08): "mesence", a FULL model built from MesenCE's source, experimental. Its value is outside the old two-value timing_ref.h enum on purpose
 * (the old core never reads it); SHAPE_MODEL_COUNT counts every model of the registry (shape_model.h): arrays indexed by model use it. */
#define SHAPE_REF_MESENCE ((ShapeRef)2)
#define SHAPE_MODEL_COUNT 3
static inline const char *shape_ref_name(ShapeRef r) { return r == SHAPE_REF_FPGA ? "fpga" : r == SHAPE_REF_MESENCE ? "mesence" : "bsnes"; }
/* The preset pair (spec 6.2b): the three switches resolve in ONE place, shape_model.h (shape_preset_from_env, shape_model_current,
 * shape_behavior_current). The tables of a pair: behavior fields from `behavior`, the rest from `timing`. */
typedef struct ShapePreset { ShapeRef behavior, timing; } ShapePreset;
static inline ShapeRef shape_ref_parse(const char *v, ShapeRef dflt) {
  if (!v || !*v) return dflt;
  if (v[0] == 'f' && v[1] == 'p' && v[2] == 'g' && v[3] == 'a' && !v[4]) return SHAPE_REF_FPGA;
  if (v[0] == 'm' && v[1] == 'e' && v[2] == 's' && v[3] == 'e' && v[4] == 'n' && v[5] == 'c' && v[6] == 'e' && !v[7]) return SHAPE_REF_MESENCE;
  return SHAPE_REF_BSNES;   /* any other value */
}

/* Source attribution (spec 6.2h): the model each axis of a resolved entry actually came from. native: the requested models; cycle-borrowed (6.2f): the behavior model's access
 * sequence timed by the timing model, except a cycle only the behavior model has, which took the behavior model's timing; device-borrowed: the device's set is built from another
 * model (DeviceShapeSet.source), so both axes come from that model whatever was requested (FX3 under bsnes: mesence). */
typedef enum ShapeSrcKind { SHAPE_SRC_NATIVE = 0, SHAPE_SRC_CYCLE_BORROWED, SHAPE_SRC_DEVICE_BORROWED } ShapeSrcKind;
typedef struct ShapeSource { ShapeRef behavior, timing; uint8_t kind; } ShapeSource;
static inline const char *shape_src_kind_name(unsigned k) { return k == SHAPE_SRC_CYCLE_BORROWED ? "cycle-borrowed" : k == SHAPE_SRC_DEVICE_BORROWED ? "device-borrowed" : "native"; }

/* FNV-1a, 64 bit, over the 8 little-endian bytes of v (the one hash of every table set; values are mixed field by field, never raw
 * struct bytes, so padding and layout do not enter). */
static inline uint64_t shape_hash_mix(uint64_t h, uint64_t v) {
  for (unsigned i = 0; i < 8; i++) { h ^= (v >> (8u * i)) & 0xffu; h *= 0x100000001b3ull; }
  return h;
}
#define SHAPE_HASH_INIT 0xcbf29ce484222325ull
static inline uint64_t shape_hash_str(uint64_t h, const char *s) { while (*s) h = shape_hash_mix(h, (uint8_t)*s++); return h; }

#endif
