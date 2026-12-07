#include "beam_frame_driver.h"
#include "cpu_state.h"
#include "common_rtl.h"
#include "snes/saveload.h"
#include "snes/ppu.h"
#include <stdio.h>
#include <string.h>

typedef struct {
  uint32_t magic, size, resume_pc, wai_halted;
  /* What the WAI resume clock is computed from (beam_frame_driver.c): 0 unless
   * halted. */
  uint64_t wai_done, wai_rise;
} BeamFrameState;
#define BEAM_STATE_MAGIC 0x32534642u /* BFS2 */

static bool beam_state_valid(const BeamFrameState *s) {
  return s->magic == BEAM_STATE_MAGIC && s->size == sizeof(*s) &&
      s->wai_halted <= 1 && s->resume_pc <= 0xffffffu &&
      (s->wai_halted || (!s->wai_done && !s->wai_rise));
  /* resume_pc is an architectural address (rule 5): the interpreter starts there and hands off to compiled code
   * by itself, so a state is no longer refused for a PC this build has no code at. */
}

const char *snes_beam_frame_driver_state_identity(void) {
  return "beam-frame-state-v2";
}

static bool refuse(const char *why, uint32_t a, uint32_t b) {
  fprintf(stderr, "[state] refused: %s (%u, %u)\n", why, a, b);
  return false;
}

bool snes_beam_frame_driver_state_preflight(const void *data, size_t size) {
  if (!data || size < 8) return refuse("state too short", (uint32_t)size, 8);
  uint32_t expected_version, version;
  /* The version this build writes, and the one before it (the queue version dropped three fields: they are ignored on load). Within
   * a version nothing about the build that saved it may refuse the state: the size is fixed by the version and the layout. */
  (void)RtlSnapshotGuestSize(&expected_version);
  memcpy(&version, (const uint8_t *)data + 4, sizeof version);
  if (version != expected_version && version + 1 != expected_version)
    return refuse("state version differs from the ones this build reads (state, build)", version, expected_version);
  size_t guest = version == expected_version ? RtlSnapshotGuestSize(&expected_version) : RtlSnapshotGuestSizeFor(version);
  size_t execution = RtlExecutionStateSizeFor(version);
  size_t raster = ppu_rasterStateSize();
  size_t extra = sizeof(BeamFrameState) + execution + raster;
  if (!guest || guest > SIZE_MAX - extra) return refuse("no guest layout for this state version", version, 0);
  if (size != guest + extra) return refuse("state size differs from this build's layout for that version (size, expected)",
                                           (uint32_t)size, (uint32_t)(guest + extra));
  BeamFrameState state;
  const uint8_t *chunk = (const uint8_t *)data + guest;
  memcpy(&state, chunk, sizeof state);
  if (!beam_state_valid(&state)) return refuse("beam driver chunk invalid", state.magic, state.size);
  if (!RtlExecutionStateValidFor(chunk + sizeof state, execution, version)) return refuse("execution chunk invalid", 0, 0);
  if (!ppu_rasterStateValid(chunk + sizeof state + execution, raster)) return refuse("raster chunk invalid", 0, 0);
  return true;
}

void snes_beam_frame_driver_state_save(SaveLoadInfo *sli) {
  BeamFrameState state = {BEAM_STATE_MAGIC, sizeof state, 0, 0};
  bool wai;
  snes_beam_frame_driver_get_position(&state.resume_pc, &wai);
  state.wai_halted = wai;
  snes_beam_frame_driver_get_wai_clocks(&state.wai_done, &state.wai_rise);
  sli->func(sli, &state, sizeof state);
  RtlSaveExecutionState(sli);
  if (!ppu_rasterStateSave(sli)) RtlStateStreamFail(sli);
}

void snes_beam_frame_driver_state_load(SaveLoadInfo *sli, uint32_t version) {
  BeamFrameState state;
  sli->func(sli, &state, sizeof state);
  if (!beam_state_valid(&state) || !RtlLoadExecutionStateFor(sli, version) ||
      !ppu_rasterStateLoad(sli)) {
    RtlStateStreamFail(sli);
    return;
  }
  snes_beam_frame_driver_set_position(state.resume_pc, state.wai_halted != 0);
  snes_beam_frame_driver_set_wai_clocks(state.wai_done, state.wai_rise);
}

void snes_beam_frame_driver_state_loaded(uint32_t version) {
  (void)version;
  /* Restore the existing full CPU/bridge/APU/MMIO residue after the generic
   * loader's beam reconciliation. Do not maintain a partial second copy. */
  RtlApplyExecutionState();
}
