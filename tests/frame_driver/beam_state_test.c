#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../runner/src/beam_frame_driver_state.c"

static uint32_t resume;
static bool halted, staged, failed;
static uint64_t execution = 0x12345678, loaded;
static uint32_t raster=1234;
size_t ppu_rasterStateSize(void) {return sizeof raster;}
bool ppu_rasterStateValid(const void *in,size_t size) {
  uint32_t value; if(size!=sizeof value)return false;
  memcpy(&value,in,sizeof value);return value==1234;
}
bool ppu_rasterStateSave(SaveLoadInfo *s) {s->func(s,&raster,sizeof raster);return true;}
bool ppu_rasterStateLoad(SaveLoadInfo *s) {s->func(s,&raster,sizeof raster);return true;}
size_t RtlSnapshotGuestSize(uint32 *version) { *version = 10; return 8; }
/* The versions this build reads: [g_lo, g_hi]; an older version has a larger guest part (12 bytes) than the newest (8). */
static uint32 g_lo = 10, g_hi = 10;
size_t RtlSnapshotGuestSizeFor(uint32 version) { return version < g_lo || version > g_hi ? 0 : version == 10 ? 8 : 12; }
void RtlSnapshotVersionRange(uint32 *lo, uint32 *hi) { if (lo) *lo = g_lo; if (hi) *hi = g_hi; }
static uint64_t wai_done, wai_rise;
void snes_beam_frame_driver_get_position(uint32_t *pc, bool *wai) { *pc=resume; *wai=halted; }
void snes_beam_frame_driver_get_wai_clocks(uint64_t *d, uint64_t *r) { *d=wai_done; *r=wai_rise; }
void snes_beam_frame_driver_set_wai_clocks(uint64_t d, uint64_t r) { wai_done=d; wai_rise=r; }
void snes_beam_frame_driver_set_position(uint32_t pc, bool wai) { resume=pc; halted=wai; }
size_t RtlExecutionStateSize(void) { return sizeof execution; }
bool RtlExecutionStateValid(const void *in, size_t size) {
  uint64_t value; if (!in || size != sizeof value) return false;
  memcpy(&value,in,sizeof value);return value==0x12345678;
}
void RtlSaveExecutionState(SaveLoadInfo *s) { s->func(s,&execution,sizeof execution); }
bool RtlLoadExecutionState(SaveLoadInfo *s) {
  s->func(s,&loaded,sizeof loaded);return staged=true;
}
void RtlApplyExecutionState(void) { assert(staged);execution=loaded;staged=false; }
void RtlStateStreamFail(SaveLoadInfo *s) { (void)s;failed=true; }
typedef struct { SaveLoadInfo base; uint8_t bytes[8+sizeof(BeamFrameState)+sizeof execution+sizeof raster]; size_t position; bool save; } Stream;
static void transfer(SaveLoadInfo *base, void *data, size_t size) {
  Stream *s=(Stream *)base;assert(s->position+size<=sizeof s->bytes);
  if(s->save)memcpy(s->bytes+s->position,data,size);
  else memcpy(data,s->bytes+s->position,size);
  s->position+=size;
}
int main(void) {
  Stream stream={0};stream.base.func=transfer;stream.position=8;stream.save=true;
  uint32_t header[2]={0x534c5452,10};memcpy(stream.bytes,header,sizeof header);
  resume=0xc04e43;halted=true;wai_done=0x123456789ull;wai_rise=0x12345678Aull;
  snes_beam_frame_driver_state_save(&stream.base);
  assert(stream.position==sizeof stream.bytes);
  assert(snes_beam_frame_driver_state_preflight(stream.bytes,sizeof stream.bytes));
  for(size_t n=0;n<sizeof stream.bytes;++n)
    assert(!snes_beam_frame_driver_state_preflight(stream.bytes,n));
  execution=0;raster=0;resume=0x808000;halted=false;wai_done=wai_rise=0;
  stream.position=8;stream.save=false;
  snes_beam_frame_driver_state_load(&stream.base,10);
  assert(!failed && staged && execution==0 && resume==0xc04e43 && halted &&
         wai_done==0x123456789ull && wai_rise==0x12345678Aull);
  snes_beam_frame_driver_state_loaded(10);
  assert(!staged && execution==0x12345678 && raster==1234);
  for(unsigned fault=0;fault<7;++fault) {
    Stream bad=stream;BeamFrameState state;memcpy(&state,bad.bytes+8,sizeof state);
    switch(fault) {
      case 0:state.magic=0;break;
      case 1:state.size--;break;
      case 2:state.resume_pc=0x1000000;break; /* a PC with no code here is no longer a fault: the interpreter starts there */
      case 3:state.wai_halted=2;break;
      case 4:bad.bytes[8+sizeof state]=0;break;
      case 5:bad.bytes[8+sizeof state+sizeof execution]=0;break;
      case 6:state.wai_halted=0;break; /* clocks without a halt */
    }
    memcpy(bad.bytes+8,&state,sizeof state);
    assert(!snes_beam_frame_driver_state_preflight(bad.bytes,sizeof bad.bytes));
    assert(execution==0x12345678 && resume==0xc04e43 && halted);
  }
  /* The version window (rule 5: a state is architectural content, not tied to the build that wrote it): every version
   * the build reads is accepted at its own layout's size; outside the window, or at another version's size, refused. */
  {
    const size_t extra = sizeof stream.bytes - 8;     /* beam + execution + raster chunks */
    uint8_t old[12 + sizeof stream.bytes];
    memset(old, 0, sizeof old);
    memcpy(old + 12, stream.bytes + 8, extra);
    g_lo = 9; g_hi = 10;
    uint32_t v[2] = {0x534c5452, 9}; memcpy(old, v, sizeof v);
    assert(snes_beam_frame_driver_state_preflight(old, 12 + extra));          /* older version, its own size */
    assert(!snes_beam_frame_driver_state_preflight(old, 8 + extra));          /* older version at the newest layout's size */
    assert(snes_beam_frame_driver_state_preflight(stream.bytes, sizeof stream.bytes)); /* newest still accepted */
    v[1] = 8; memcpy(old, v, sizeof v);
    assert(!snes_beam_frame_driver_state_preflight(old, 12 + extra));         /* below the window */
    v[1] = 11; memcpy(old, v, sizeof v);
    assert(!snes_beam_frame_driver_state_preflight(old, 12 + extra));         /* above the window */
    g_lo = 10; g_hi = 10;
    v[1] = 9; memcpy(old, v, sizeof v);
    assert(!snes_beam_frame_driver_state_preflight(old, 12 + extra));         /* a build that reads only 10 refuses 9 */
  }
  puts("beam states: cursor and existing execution context restore; malformed chunks reject PASS");
  return 0;
}
