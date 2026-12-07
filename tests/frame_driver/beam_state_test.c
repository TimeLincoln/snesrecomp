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
size_t RtlSnapshotGuestSizeFor(uint32 version) { (void)version; return 8; }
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
/* the previous version's execution chunk holds one more 8-byte field, dropped by the current one and ignored on load */
size_t RtlExecutionStateSizeFor(uint32_t version) { return sizeof execution + (version < 10 ? 8 : 0); }
bool RtlExecutionStateValidFor(const void *in, size_t size, uint32_t version) {
  if (version >= 10) return RtlExecutionStateValid(in, size);
  return size == sizeof execution + 8 && RtlExecutionStateValid(in, sizeof execution);
}
bool RtlLoadExecutionStateFor(SaveLoadInfo *s, uint32_t version) {
  if (version >= 10) return RtlLoadExecutionState(s);
  uint64_t dropped;
  s->func(s,&loaded,sizeof loaded);s->func(s,&dropped,sizeof dropped);return staged=true;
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
static uint8_t *s_old_bytes;static size_t s_old_pos;
static void transfer_old(SaveLoadInfo *base, void *data, size_t size) {
  (void)base;memcpy(data,s_old_bytes+s_old_pos,size);s_old_pos+=size;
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
  /* Within the version nothing about the saving build refuses a state. The version before loads (its dropped field is ignored);
   * any other version, older or newer, is refused with a reason. */
  {
    uint8_t other[sizeof stream.bytes];
    memcpy(other, stream.bytes, sizeof other);
    for (uint32_t v = 8; v <= 12; ++v) {
      memcpy(other + 4, &v, sizeof v);
      if (v == 9) continue;   /* the previous version has its own size: below */
      assert(snes_beam_frame_driver_state_preflight(other, sizeof other) == (v == 10));
    }
  }
  /* a state of the previous version: its execution chunk is 8 bytes longer; it preflights, loads and applies, the extra field ignored */
  {
    uint8_t old[8+sizeof(BeamFrameState)+sizeof execution+8+sizeof raster];
    uint32_t header[2]={0x534c5452,9};memcpy(old,header,sizeof header);
    BeamFrameState state={BEAM_STATE_MAGIC,sizeof state,0xc04e43,1,0x123456789ull,0x12345678Aull};
    uint64_t dropped=0xdeadbeefull, value=0x12345678;
    memcpy(old+8,&state,sizeof state);
    memcpy(old+8+sizeof state,&value,sizeof value);
    memcpy(old+8+sizeof state+sizeof value,&dropped,sizeof dropped);
    memcpy(old+8+sizeof state+sizeof value+8,&raster,sizeof raster);
    assert(snes_beam_frame_driver_state_preflight(old,sizeof old));
    assert(!snes_beam_frame_driver_state_preflight(old,sizeof old-1));
    old[8+sizeof state]=0;   /* a damaged execution chunk is still refused */
    assert(!snes_beam_frame_driver_state_preflight(old,sizeof old));
    old[8+sizeof state]=(uint8_t)value;
    resume=0x808000;halted=false;execution=0;staged=false;
    static uint8_t big[sizeof old];memcpy(big,old,sizeof old);
    s_old_bytes=big;s_old_pos=8;
    SaveLoadInfo base={0};base.func=transfer_old;
    snes_beam_frame_driver_state_load(&base,9);
    assert(!failed && staged && execution==0 && resume==0xc04e43 && halted);
    snes_beam_frame_driver_state_loaded(9);
    assert(!staged && execution==0x12345678 && raster==1234);
  }
  puts("beam states: cursor and existing execution context restore; malformed chunks reject PASS");
  return 0;
}
