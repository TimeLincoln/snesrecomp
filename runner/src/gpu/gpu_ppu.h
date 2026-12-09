/* gpu_ppu.h: the SNES picture drawn on the GPU with raw Vulkan (designs/vulkan-ppu.md, "2026-12-09: raw Vulkan on the new core's field
 * capture"). Host only: nothing here is emulation state; the picture is a pure function of the field capture.
 *
 * Input: one field as the software drawer takes it (snes/raster_image.h): the drawer's origin (the leaf before line 1, with the first
 * line's CGRAM/OAM/VRAM) and, per line 1..rows, the captured 64-byte register record and the CGRAM, OAM, high OAM and VRAM images. Equal
 * images are shared between lines (the snapshot store), so an image pointer that changes is a mid-field write: a new epoch.
 *
 * The CPU walk: the software drawer's own walk (ppu_drawInspectionLine on a private PPU copy, as SnesRasterImageMaterialize does). For a
 * line the GPU draws it runs with pixels=false, which does the drawer's state work and the sprite evaluation (ppu_evaluateSprites fills
 * the line's OBJ priority buffer, the 32/34 limits included); that OBJ line is uploaded. A line the GPU does not draw is drawn by the same
 * walk with pixels=true (the software line), and its reason is counted. So every field is complete and equal to the software drawer's.
 *
 * The GPU draws (pass A): BG modes 0 and 1 (2bpp/4bpp, 8x8 and 16x16 tiles), the OBJ line with its priorities, windows, the color window,
 * color math, brightness, and forced blank in any mode. Software lines: other modes, mosaic on a drawn layer, widescreen/host policies,
 * mid-line splits, VRAM epochs beyond the cap, brightness tables that are not the canonical ones, a build without the span renderer.
 *
 * Device: SNESRECOMP_GPU_DEVICE=auto|gpu|cpu|<index> overrides the caller's preference (auto: discrete > integrated > virtual > CPU;
 * cpu: lavapipe). Compiled only with SNESRECOMP_GPU_PPU (CMake option; needs the Vulkan loader/headers and glslc at build time). */
#ifndef GPU_PPU_H
#define GPU_PPU_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "raster_image.h"

enum { GPU_PPU_WIDTH = 256, GPU_PPU_HEIGHT = 224, GPU_PPU_VRAM_EPOCHS = 8 };
enum GpuPpuPrefer { GPU_PPU_PREFER_AUTO = 0, GPU_PPU_PREFER_GPU = 1, GPU_PPU_PREFER_CPU = 2 };

/* Why a line was drawn by the software walk (one reason per line: the first that applies, in this order) */
enum GpuPpuSoftware {
  GPU_PPU_SW_RENDERER,    /* the build has no span renderer (SNESRECOMP_PPU_SPAN_RENDERER=0): every line is the compatibility renderer's */
  GPU_PPU_SW_HOST,        /* widescreen margins/bands, overlays, extra objects, line enhancer, render VRAM, hi-res surface */
  GPU_PPU_SW_SPLIT,       /* the line has mid-line splits */
  GPU_PPU_SW_MODE,        /* BG mode other than 0/1 (per mode in GpuPpuStats.sw_mode) */
  GPU_PPU_SW_MOSAIC,      /* mosaic on a drawn layer */
  GPU_PPU_SW_EPOCHS,      /* more than GPU_PPU_VRAM_EPOCHS VRAM images in the field */
  GPU_PPU_SW_BRIGHTNESS,  /* the drawer's brightness tables are not ppu_brightness_level's */
  GPU_PPU_SW_COUNT
};

typedef struct GpuPpu GpuPpu;

typedef struct GpuPpuStats {
  uint64_t fields;               /* fields drawn */
  uint64_t dispatches;           /* fields with at least one GPU line */
  uint64_t lines_gpu;            /* lines drawn on the GPU (forced-blank lines included) */
  uint64_t lines_blank;          /* of them, forced blank */
  uint64_t lines_sw;             /* lines drawn by the software walk */
  uint64_t sw[GPU_PPU_SW_COUNT]; /* by reason */
  uint64_t sw_mode[8];           /* GPU_PPU_SW_MODE by BG mode */
  uint64_t upload_bytes;
  double gpu_ms, gpu_ms_max;     /* GPU time of the dispatches (timestamp queries; 0 when the queue has none) */
  double walk_ms, wait_ms;       /* CPU: the walk + staging; submit to fence */
} GpuPpuStats;

/* Open a device and build the pipeline. NULL with a reason in `why` when there is no usable Vulkan device. */
GpuPpu *gpu_ppu_create(int prefer, char *why, size_t why_len);
void gpu_ppu_destroy(GpuPpu *g);
const char *gpu_ppu_device_name(const GpuPpu *g);
/* Draw lines 1..rows of a field into `out` (GPU_PPU_WIDTH x GPU_PPU_HEIGHT, 0x00RRGGBB; rows past `rows` are 0). `origin`: the drawer's
 * origin (as SnesRasterImage.origin). `force_sw` (NULL: none): lines (index y = line - 1) the software walk must draw (mid-line splits).
 * Returns 1, or 0 when a line cannot be read or the GPU failed (out is then all 0, as SnesRasterImageMaterializePrefix leaves it). */
int gpu_ppu_draw(GpuPpu *g, const Ppu *origin, SnesRasterImageReadLine *read, const void *ctx, unsigned rows, const uint8_t *force_sw,
                 uint32_t *out);
void gpu_ppu_stats(const GpuPpu *g, GpuPpuStats *out);
const char *gpu_ppu_reason_name(int reason);
/* One line per item: the device, lines GPU/software, reasons, GPU and CPU time per field */
void gpu_ppu_print_stats(const GpuPpu *g, FILE *out);
#endif
