/* msu1_chip.h: the MSU-1 as the new core's leaf (the bsnes v115 chip, sfc/coprocessor/msu1/): registers $2000-$2007, a data file read stream, an audio track stream.
 *
 * The leaf keeps the chip's registers, the two files and the stream's behavior; the wrapper (core/core_msu1.c) owns what it costs, as the DSP-1's. The leaf charges no time: at each tick of the
 * stream it names the KIND of step (shapes/msu1_cost.h MSU1_K_*) and the wrapper takes the length from the engine's cost table (Msu1Time.len), checking the recorded step against the one the
 * leaf predicted before the tick (the decode-ahead). The old core's chip (msu1.c: one host-paced singleton, the host's mix calls consume the track) is separate and unchanged.
 *
 * Files: the data stream is "<base>.msu" (bsnes: msu1/data.rom, target-libretro program.cpp:352), a track is "<base>-<N>.pcm" (msu1/track-N.pcm, :356-360). The chip exists when the data file does
 * (sfc/cartridge/load.cpp:72). No audio file or data file content is held by the repo: a test writes its own. */
#ifndef SNES_MSU1_CHIP_H
#define SNES_MSU1_CHIP_H
#include <stdint.h>
#include <stdio.h>
#include "shapes/msu1_cost.h"

typedef struct Msu1StepPred { uint8_t kind; uint32_t clocks; } Msu1StepPred;   /* `clocks`: the step's length in the chip's clocks (a run of idle ticks is one step) */
typedef struct Msu1Time {
  const uint8_t *len;                                           /* the engine's cost table: len[kind] */
  void *ctx;
  void (*step)(void *ctx, unsigned kind, unsigned clocks);      /* a step of the chip (time passing, or a register access with no length); the owner charges it */
  void (*insn)(void *ctx, int phase);                           /* 0: a unit starts (one tick, or a run of idle ones), 1: it ends */
  void (*decode)(void *ctx, const Msu1StepPred *step, int n);   /* before a tick runs: its step, predicted from the state */
  void (*frame)(void *ctx, float left, float right);            /* a stream frame the tick read (the pair before the S-DSP's mute, which the consumer of the stream applies) */
} Msu1Time;

typedef struct Msu1File { FILE *f; uint64_t size, off; } Msu1File;   /* a file as bsnes' vfs::file reads it: reads past the end give 0, a seek past the end stops at the end */
typedef struct Msu1Chip {
  char base[1024];            /* "<rom path without its extension>" */
  Msu1File data, audio;
  uint32_t data_seek, data_read, play_off, loop_off, resume_track, resume_off;   /* the registers: the state bsnes serializes (msu1.hpp io; serialization.cpp:57-73), stored by the owner */
  uint16_t track;
  uint8_t volume, err, play, repeat, audio_busy, data_busy;
  int64_t budget;             /* the chip's clocks until the S-CPU's time (ceil), set by the owner before msu1_nc_sync */
  const Msu1Time *time;
  /* statistics (not state) */
  uint64_t ticks, frames, reads, writes, idle_runs;
} Msu1Chip;

/* Opens the chip on `base`: 0 when "<base>.msu" does not exist (no chip on the cartridge). Runs power(). */
int msu1_chip_open(Msu1Chip *c, const char *base);
void msu1_chip_close(Msu1Chip *c);
void msu1_chip_reload(Msu1Chip *c);         /* after the owner loaded the registers: dataOpen() and audioOpen() as msu1.cpp:75-76 serialize() */
void msu1_chip_power(Msu1Chip *c);          /* sfc/coprocessor/msu1/msu1.cpp:59-83 (system.cpp:205 on every power and reset) */
void msu1_chip_set_time(Msu1Chip *c, const Msu1Time *t);
uint8_t msu1_chip_read(Msu1Chip *c, unsigned reg);               /* $2000-$2007 (reg & 7) */
void msu1_chip_write(Msu1Chip *c, unsigned reg, uint8_t v);
void msu1_chip_set_credit(Msu1Chip *c, int64_t clocks);
int64_t msu1_chip_credit(const Msu1Chip *c);
void msu1_chip_sync(Msu1Chip *c);           /* run ticks while the credit lasts (the last may overdraw it), idle runs as one step */
#endif
