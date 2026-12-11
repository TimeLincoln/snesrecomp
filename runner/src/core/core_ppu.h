/* core_ppu.h: the PPU as a participant of the new core (user 2026-12-09, spec 3.2): kind QM_PART_PPU, on the master timeline, no link.
 * It wraps the PPU leaf (ppu.h, unchanged) and owns the beam:
 *   - lines and fields from the timing model's halt table native rows (halt_shape_native_line_clocks / _field_lines: line length, the
 *     short line, the interlace extra line) and the first V-blank line (halt_shape_vdisp_for over the overscan bit as written live, as at
 *     the end of line 0, as at the start of the first possible V-blank line);
 *   - catch_up(T) takes each displayed line's state (ppu_runLineState) once T passes the model's line render point (SCPU_E_LINE_RENDER, user
 *     ruling 2026-12-09: bsnes at 512 clocks into the line; the per-dot models at their first pixel, flagged approximate), so a write at a
 *     clock <= the point reaches the line; it ends the lines that end at or before T and runs the leaf's line-start calls (ppu_checkOverscan
 *     at the first possible V-blank line, ppu_handleVblank at the V-blank line); each line is one log entry (the account: the frontier is
 *     the last line end);
 *   - register accesses go to the leaf at the access's clock after a catch-up to it; $2137 latches through the leaf's latch hook with
 *     the dot from the S-CPU event table's latch rows.
 * The leaf's context is a Snes struct used only as that (ppu pointer, ppuLatch, hPos/vPos set from the beam before each access).
 * No timing number lives here (spec I1). */
#ifndef CORE_PPU_H
#define CORE_PPU_H
#include "core_sched.h"
#include "qm_participant.h"
#include "../snes/shape_model.h"
#include "shapes/halt_shapes.h"
#include "shapes/scpu_timing.h"
#include "ppu.h"
#include "snes.h"

typedef struct CoreBeam { uint64_t line_start; uint32_t v, line_len; uint8_t field, interlace; } CoreBeam;

typedef struct CorePpu CorePpu;
/* Host video (core_video.h): told of each displayed line once its state is taken (after ppu_runLineState at the render point) and of each
 * field's end: when the frontier enters the field's V-blank line (the last displayed line has been captured), before the leaf's V-blank work.
 * The sink only reads the leaf; it is host state, never saved, and with or without it the emulation is the same. */
typedef struct CorePpuVideoSink {
  void (*line)(void *ctx, const Ppu *ppu, uint32_t v);
  void (*field_end)(void *ctx);
  void *ctx;
} CorePpuVideoSink;
struct CorePpu {
  QmParticipant part;
  CoreLog log;
  Ppu *ppu;
  Snes *ctx;                 /* the leaf's context only */
  const ShapeModel *model;
  ShapeRef ref;
  const HaltShape *lines;    /* the line/field rows (the refresh halt's row set: every halt row carries the same line columns) */
  const DevTable *ev;        /* the S-CPU event table of the model (beam flags, latch) */
  CoreBeam at;               /* the line the frontier is in */
  uint8_t ov_line0, ov_start, vdisp_known;   /* overscan at the end of line 0 / at the first possible V-blank line; the field's vdisp decided */
  uint32_t vdisp;            /* the field's first V-blank line, once decided */
  uint64_t vbl_start;        /* the clock the field's V-blank line started, UINT64_MAX before it */
  uint64_t prev_vbl_start, field_start;   /* the previous field's, and the clock the current field started */
  uint32_t render_point;     /* the model's line render point (SCPU_E_LINE_RENDER), clocks from the line start */
  uint8_t inidisp_oam_reset;   /* the execution model's ShapeScpuPoints.inidisp_oam_reset (set by the board; configuration, not state) */
  uint16_t interlace_line;     /* the execution model's ShapeScpuPoints.interlace_line (set by the board; configuration) */
  uint8_t access_rule;         /* the execution model's ShapeScpuPoints.ppu_access_rule (the leaf's g_ppu_access_rule at each access) */
  uint8_t hdma_vram_block;     /* the execution model's ShapeScpuPoints.ppu_hdma_vram_block (the leaf's g_ppu_hdma_vram_block at each access) */
  uint8_t keep_memories;       /* the execution model's ShapeScpuPoints.reset_keeps_memories: a reset keeps VRAM / CGRAM / OAM (bsnes ppu-fast/ppu.cpp:186-190) */
  uint8_t cgram_15bit;         /* ShapeScpuPoints.ppu_cgram_15bit */
  uint8_t field_at_sync;       /* the execution model's ppu_field_at_sync */
  uint8_t obj_over_layer;        /* the execution model's ppu_obj_over_layer */
  uint8_t obj_over_vblank;       /* the execution model's ppu_obj_over_vblank (0: the leaf's flags are readable as each line sets them) */
  uint8_t pend_range, pend_time;   /* with obj_over_vblank: the flags the field's lines have set, readable (the leaf's rangeOver / timeOver) from that line */
  uint8_t field_power;         /* the execution model's ShapeScpuPoints.ppu_field_power: the $213F field flag of the power-on frame (and after a reset) */
  uint8_t vram_read_gate;      /* the execution model's ShapeScpuPoints.ppu_vram_read_gate (the leaf's g_ppu_vram_read_gate at each access) */
  uint8_t power_inidisp;       /* the execution model's ShapeScpuPoints.ppu_power_inidisp (or'd into the leaf's INIDISP at power-on / reset) */
  uint8_t rendered;          /* the line `at` has had its state taken */
  void (*on_line)(void *ctx, CorePpu *p); void *on_line_ctx;   /* called when the frontier enters a line (p->at): the board plans the next line's events.
                                                                 * With it set, next_event is the next line start (the scheduler's compare brings the catch-up). */
  const CorePpuVideoSink *video;   /* host video, NULL: none */
};

int core_ppu_init(CorePpu *p, const ShapeModel *model);
void core_ppu_free(CorePpu *p);
/* The beam at clock t (t at or after the frontier's line start; earlier clocks are walked from clock 0). Pure. */
void core_ppu_beam_at(const CorePpu *p, uint64_t t, CoreBeam *out);
/* Render the lines ending at or before T; returns the frontier (never past T). */
uint64_t core_ppu_catch_up(CorePpu *p, uint64_t T);
/* The first V-blank line of the field the frontier is in (as decided, else from the overscan bit now). */
uint32_t core_ppu_vdisp(const CorePpu *p);
/* Register access at clock t (catches up first). */
uint8_t core_ppu_read(CorePpu *p, uint8_t adr, uint64_t t);
uint8_t core_ppu_peek(CorePpu *p, uint8_t adr, uint64_t t);   /* core_ppu_read's value without its side effects (no latch) */
void core_ppu_write(CorePpu *p, uint8_t adr, uint8_t v, uint64_t t);
void core_ppu_write_hdma(CorePpu *p, uint8_t adr, uint8_t v, uint64_t t);   /* the same, as an HDMA port write (the leaf's HDMA source tag) */
void core_ppu_latch(CorePpu *p, uint64_t t);   /* latch the counters at t (a $4201 bit 7 fall under the execution model's rule): the leaf's $2137 latch, the dot from the latch rows at t */
extern const QmParticipantOps core_ppu_ops;
#endif
