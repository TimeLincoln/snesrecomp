/* msu1_timing.h: the MSU-1's timing. Hardware: the data port has a busy bit (status bit 7) while a seek or read is outstanding,
 * the audio a busy bit (bit 6) while a track loads, and audio streams at 44,100 frames/s. The old core models none of the busy
 * bits (loads are synchronous; msu1.c:80,83 "never set today") and consumes audio at the host's callback pace, resampled from
 * 44.1 kHz (msu1_mix), not on the master clock. Both timing references are identical (msu1.c has no reference branch). */
#ifndef SNES_SHAPES_MSU1_TIMING_H
#define SNES_SHAPES_MSU1_TIMING_H
#include "dev_shape.h"

enum Msu1Entry {
  MSU1_E_DATA_SEEK_COMMIT = 0,   /* $2003 write: the seek is done at the write */
  MSU1_E_DATA_READ,              /* $2001 read: the byte is there at once, the position advances */
  MSU1_E_DATA_BUSY,              /* status bit 7: never set */
  MSU1_E_AUDIO_BUSY,             /* status bit 6: never set */
  MSU1_E_TRACK_LOAD,             /* $2005 write: the track is opened (or the error bit set) at the write */
  MSU1_E_PLAY,                   /* $2007 write: playing from the write; samples come out at the host's mix calls */
  MSU1_E_AUDIO_RATE,             /* source frames per second (length); not tied to the master clock */
  MSU1_E_COUNT
};
const DevTable *msu1_event_table(DevRef ref);
const QmShapeTable *msu1_event_shapes(DevRef ref);
int msu1_timing_register(void);   /* registers into the device's DeviceShapeSet: 0, or -1 when a class slot is taken by another table */
#endif
