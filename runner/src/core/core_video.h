/* core_video.h: host video for the new core (user-approved 2026-12-09; designs/host-video.md). Compiled only with SNESRECOMP_NEW_CORE.
 *
 * Capture: the PPU participant calls the sink (CorePpuVideoSink, core_ppu.h) at each displayed line's render point, after the leaf took the line's
 * state (ppu_runLineState). The line's capture is the old per-line record, SnesRasterImageLine (snes/raster_image.h): the 64-byte register record
 * and the CGRAM, OAM, high OAM and VRAM images, kept in SnesRasterSnapshotStore (raster_snapshot.h), which compares bytes and shares an image
 * between equal lines: a mid-field VRAM/CGRAM/OAM write starts a new image (an epoch) from the line it reaches. The field keeps the leaf's state
 * before its first line (the origin) as the old inspection capture does (raster_inspection.h).
 *
 * Draw: at the field's end (the beam enters the V-blank line: every displayed line is captured), the host draws the field with the old software drawer, SnesRasterImageMaterialize (each line
 * by ppu_drawInspectionLine on a private PPU copy), into a 256x224 0x00RRGGBB frame. Whole lines: bsnes's fast PPU draws a whole line at its
 * render point. Each line record carries a split list field for mid-line effects (INIDISP splits, designs/vulkan-ppu.md; per-dot splits for the
 * per-dot models later): reserved, always empty.
 *
 * Out for now: overscan lines 225-239 (lines 1..224 are drawn, as by the old runner's drawing loop), interlace (one field, no weave; OBJ interlace
 * takes the field's parity) and the hi-res surface (modes 5/6 and pseudo hi-res draw their main-screen column only). A field that uses any of
 * them is drawn and flagged (CoreVideoFrame.flags).
 *
 * Verify mode (tests; the per-line reference): at each line the whole live PPU is copied and the line drawn from the copy into a second frame;
 * the field's lines are compared with the drawn field.
 *
 * Drawer (optional, core_video_set_drawer): another drawer of whole fields, the GPU PPU (gpu/gpu_ppu.h, designs/vulkan-ppu.md). It gets the
 * software drawer's own input (the origin and the line records); with it the field is drawn by the drawer, and in its verify mode by both,
 * compared byte for byte (CoreVideoStats.drawer_*), and the software picture is the field's. Lines with splits are flagged for it.
 *
 * Host only: nothing here is emulation state, saved or hashed into the run's checksums; the emulation is the same with or without it. */
#ifndef CORE_VIDEO_H
#define CORE_VIDEO_H
#include <stddef.h>
#include <stdint.h>
#include "raster_snapshot.h"
#include "raster_image.h"
#include "core_ppu.h"

enum { CORE_VIDEO_WIDTH = 256, CORE_VIDEO_HEIGHT = 224 };
enum { CORE_VIDEO_OVERSCAN = 1, CORE_VIDEO_INTERLACE = 2, CORE_VIDEO_HIRES = 4, CORE_VIDEO_INCOMPLETE = 8 };

/* A mid-line change (reserved: nothing produces one yet) */
typedef struct CoreVideoSplit { uint16_t x; uint16_t reg; uint8_t val; } CoreVideoSplit;

typedef struct CoreVideoLine {
  SnesRasterImageLine image;     /* the old per-line record */
  uint16_t nsplit;               /* reserved: mid-line splits, in x order; always 0 */
  const CoreVideoSplit *splits;
} CoreVideoLine;

typedef struct CoreVideoField {
  uint8_t origin[offsetof(Ppu, cgram)];   /* the leaf before the first line (raster_inspection.h's origin), no output bound */
  SnesRasterSnapshotStore vram, palette, oam, high_oam;
  uint8_t registers[CORE_VIDEO_HEIGHT][PPU_SAVESTATE_REGS_SIZE];
  CoreVideoLine lines[CORE_VIDEO_HEIGHT];
  unsigned count;                /* lines recorded (1..count) */
  uint8_t flags;
} CoreVideoField;

typedef struct CoreVideoFrame {
  unsigned number;               /* fields completed, this one included (the first field is 1) */
  const uint32_t *pixels;        /* CORE_VIDEO_WIDTH x CORE_VIDEO_HEIGHT, 0x00RRGGBB */
  unsigned width, height;
  unsigned vram_images, cgram_images, oam_images;   /* distinct images in the field (1 = no mid-field change) */
  uint8_t flags;
} CoreVideoFrame;

typedef struct CoreVideo CoreVideo;
/* A field drawer (gpu_ppu_draw's form): lines 1..rows into out (256x224 0x00RRGGBB); force_sw[y]: line y+1 must be drawn by software.
 * Returns 1, or 0 when it could not draw (out all 0). */
typedef int CoreVideoDraw(void *ctx, const Ppu *origin, SnesRasterImageReadLine *read, const void *read_ctx, unsigned rows, const uint8_t *force_sw,
                          uint32_t *out);
typedef struct CoreVideoDrawer { CoreVideoDraw *draw; void *ctx; int verify; } CoreVideoDrawer;
typedef void CoreVideoOnField(void *ctx, const CoreVideoFrame *f);

/* Allocate; NULL when out of memory. `verify`: also draw the per-line reference and compare. */
CoreVideo *core_video_create(int verify);
void core_video_destroy(CoreVideo *v);
/* The sink to put in CorePpu.video. */
const CorePpuVideoSink *core_video_sink(CoreVideo *v);
/* Called with each drawn field. Fields are drawn only when something wants them: a callback, a dump at that field, or verify mode. */
void core_video_on_field(CoreVideo *v, CoreVideoOnField *fn, void *ctx);
/* Draw fields with `d` (NULL: the software drawer only). A drawer wants every field drawn. */
void core_video_set_drawer(CoreVideo *v, const CoreVideoDrawer *d);
/* Draw field `number` (when it completes) to a PNG at `path`. */
void core_video_dump_at(CoreVideo *v, unsigned number, const char *path);
typedef struct CoreVideoStats {
  unsigned fields, drawn;        /* fields completed, fields drawn */
  uint64_t picture_hash;         /* FNV-1a 64 over every drawn field's pixels, in order (0: none drawn) */
  uint64_t verify_lines, verify_mismatch_lines;
  unsigned verify_first_field, verify_first_line;   /* the first mismatch */
  int dumped;                    /* 1 written, -1 failed, 0 not reached */
  /* the drawer (zero without one) */
  unsigned drawer_fields, drawer_failed;   /* fields it drew; fields it could not draw (the software picture was used) */
  uint64_t drawer_verify_lines, drawer_mismatch_lines;   /* verify mode: lines compared with the software drawer's, lines that differ */
  unsigned drawer_first_field, drawer_first_line, drawer_first_x;   /* the first differing pixel */
  uint32_t drawer_first_software, drawer_first_drawer;
} CoreVideoStats;
void core_video_stats(const CoreVideo *v, CoreVideoStats *out);
/* An RGB PNG (stored deflate blocks) of 0x00RRGGBB pixels. Returns 1 on success. */
int core_video_write_png(const char *path, const uint32_t *pixels, unsigned width, unsigned height);
#endif
