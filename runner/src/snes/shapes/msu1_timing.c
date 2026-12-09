#include "msu1_timing.h"
#include "device_shapes.h"

#define E(i, nm, un, fl, len_, src) [i] = { (i), DEV_A_WRITE, (un), 0, (fl), 0, 0, (len_), 0, 0, 0, 0, 0, 0, (nm), (src) }
#define NM DEV_F_NOT_MODELED
static const DevEntry s_entries[MSU1_E_COUNT] = {
  E(MSU1_E_DATA_SEEK_COMMIT, "data_seek_commit", DEV_U_MASTER, 0, 0, "measured: msu1_timing_test; msu1.c:msu1_write case 0x3:544 (fseek at the write)"),
  E(MSU1_E_DATA_READ, "data_read", DEV_U_MASTER, 0, 0, "measured: msu1_timing_test (successive $2001 reads return the file bytes, no busy); msu1.c:msu1_read case 0x1:522"),
  E(MSU1_E_DATA_BUSY, "data_busy", DEV_U_MASTER, NM, 0, "measured: msu1_timing_test (bit 7 clear throughout); msu1.c:83 data_busy never set"),
  E(MSU1_E_AUDIO_BUSY, "audio_busy", DEV_U_MASTER, NM, 0, "measured: msu1_timing_test (bit 6 clear throughout); msu1.c:80 audio_busy never set"),
  E(MSU1_E_TRACK_LOAD, "track_load", DEV_U_MASTER, 0, 0, "measured: msu1_timing_test (track open or error bit set by the write); msu1.c:msu_load_track:299"),
  E(MSU1_E_PLAY, "play", DEV_U_MASTER, 0, 0, "measured: msu1_timing_test (play bit set at the write); msu1.c:msu1_write case 0x7"),
  E(MSU1_E_AUDIO_RATE, "audio_rate", DEV_U_COUNT, NM, 44100, "constant: msu1.c:MSU1_RATE:44; consumed at the host callback pace, resampled (msu1.c:631), not master-clock paced"),
};
static DevTable s_t[DEV_REFS];
static int s_ready;
static void init(void) {
  if (s_ready) return;
  dev_table_init(&s_t[DEV_REF_BSNES], "msu1/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_entries, MSU1_E_COUNT);
  dev_table_init(&s_t[DEV_REF_FPGA], "msu1/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_entries, MSU1_E_COUNT);
  s_ready = 1;
}
const DevTable *msu1_event_table(DevRef r) { init(); return &s_t[r]; }
const QmShapeTable *msu1_event_shapes(DevRef r) { return &msu1_event_table(r)->qm; }

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class. */
int msu1_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("msu1", (ShapeRef)r, msu1_event_shapes((DevRef)r));
  }
  return bad;
}
