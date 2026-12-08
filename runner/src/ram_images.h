/* RAM images: the bytes the build knew at a RAM address, validated at entry with the generation counters of ram_code_track.h
 * (designs/ram-code-aot.md sections 4-6). An image is registered with its bytes (generated tables call ram_image_register at startup);
 * registering marks its bytes tracked. An image is VALID when the live bytes equal its bytes: one compare of the region generation
 * says nothing changed since the last verification; after a change the bytes are compared once (memcmp, no hashing) and the result
 * is remembered for that generation. Overlays (several images at one address) are told apart by their bytes.
 *
 * The wait-loop contract (named to the feat/gsu-irq-announce owner, design section 6):
 *     const RamImage *ram_image_at(int space, uint32_t addr);   valid, current image containing the address, or NULL
 *     uint32_t        ram_region_gen(const RamImage *image);    changes whenever a byte of the image could have changed
 * A proof keyed (image id, region gen) dies exactly when its bytes could change.
 * Addresses are normalized: RCT_WRAM flat g_ram offset (ram_image_at_pc24 folds a $00-$3F/$80-$BF:$0000-$1FFF mirror and $7E/$7F), RCT_IRAM 0-$7FF,
 * RCT_BWRAM the offset into BW-RAM. */
#ifndef RAM_IMAGES_H
#define RAM_IMAGES_H
#include <stdint.h>
#include "ram_code_track.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RamImage {
    uint8_t space;
    uint32_t off, len;          /* flat offset in the space */
    uint64_t hash;              /* FNV-1a 64 of the image bytes (identity across builds and captures) */
    const uint8_t *bytes;       /* the bytes the build knew (owned by the caller, e.g. a generated table) */
    int region;                 /* ram_code_track region: its generation moves when a byte may have changed */
    uint32_t gen_ok;            /* region generation at the last successful verification (valid while equal) */
    uint32_t gen_bad;           /* region generation at the last failed verification */
    uint8_t checked_bad;
    int id;
} RamImage;

#define RAM_IMAGE_MAX 1024

/* The live memory of a space, for the verification compare (WRAM: g_ram; I-RAM/BW-RAM: the SA-1's arrays). */
void ram_images_set_memory(int space, const uint8_t *mem, uint32_t size);
/* Register an image (marks its bytes tracked); returns it, or NULL when the table or the region table is full or the range is bad. */
const RamImage *ram_image_register(int space, uint32_t off, const uint8_t *bytes, uint32_t len, uint64_t hash);
void ram_images_reset(void);
int ram_image_count(void);
const RamImage *ram_image_get(int id);

/* Validity: one generation compare on the fast path. */
int ram_image_valid(const RamImage *image);
/* The contract. */
const RamImage *ram_image_at(int space, uint32_t addr);
uint32_t ram_region_gen(const RamImage *image);
/* The S-CPU form: a pc24 in $7E/$7F or in a $0000-$1FFF mirror. NULL for any other address. */
const RamImage *ram_image_at_pc24(uint32_t pc24);
/* Dispatch: the valid image whose base address is exactly (space, off) and bytes equal the live ones (overlay-aware), or NULL. */
const RamImage *ram_image_find_base(int space, uint32_t off);
uint64_t ram_image_fnv64(const uint8_t *bytes, uint32_t len);

/* The selected program's generated image table (RamImageDesc, cpu_state.h): replaces every registered image. Overlays that were
 * not compiled stay registered (tracked, verifiable) but own no pc. */
struct RamImageDesc;
void ram_images_use_program(const struct RamImageDesc *images, unsigned count);
/* 1: a compiled image covers this $7E/$7F pc (or its $0000-$1FFF mirror) and the live bytes equal it; 0: no valid compiled image;
 * -1: no program table is loaded (the caller keeps its own guard). One generation compare when the image was verified. */
int ram_image_pc_state(uint32_t pc24);

#ifdef __cplusplus
}
#endif
#endif
