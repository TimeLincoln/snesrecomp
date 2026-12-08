#ifndef SNESRECOMP_HD_JOBS_INTERNAL_H
#define SNESRECOMP_HD_JOBS_INTERNAL_H
#include "hd_jobs.h"
struct SnesHdFrame {
  unsigned width, height, source_count, supersample;
  bool sealed, failed;
  SnesHdLine *lines;
  uint8_t *dirty; /* per line: 1 once any writer touched it; 0 means still calloc-zero */
  SnesHdPicture *sources[kSnesHdMaxHeight];
  unsigned tilemap_count;
  SnesHdTilemap *tilemaps[kSnesHdMaxTilemaps];
  const uint16_t *last_vram;
  uint32_t last_generation;
  unsigned last_source;
};
/* Capture-path helpers (hd_jobs.c). Bit-identical to SnesHdFrameSetLine with a
 * zeroed native job, without building the 15 KB job. */
bool SnesHdFrameSetNativeLine(SnesHdFrame *frame, unsigned y, const uint32_t *pixels);
/* Zero a line only if something already wrote it, then mark it written. */
SnesHdLine *SnesHdFrameFreshLine(SnesHdFrame *frame, unsigned y);
/* Opt-in identity hash of everything a consumer reads (SNESRECOMP_HD_FRAME_HASH). */
uint64_t SnesHdFrameContentHash(const SnesHdFrame *frame);
#endif
