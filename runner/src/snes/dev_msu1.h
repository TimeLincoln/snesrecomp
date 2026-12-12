/* dev_msu1.h: the MSU-1 (a data stream and an audio stream behind the registers $2000-$2007, on a clock of its own: the audio thread of 44,100 Hz; no line to the S-CPU): behavior rows, cost-table header,
 * device-CPU sections (neutral). The device has no instruction stream: its unit is a TICK of the audio clock (one stream sample), with the cost-table header's kinds (msu1_cost.h); the register
 * accesses are made inside the S-CPU's access. */
#ifndef SNES_DEV_MSU1_H
#define SNES_DEV_MSU1_H
#include "dev_spec.h"
#include "cost_devices.h"

enum { MSU1_R_ID_STATUS = 1, MSU1_R_BUSY = 2, MSU1_R_DATA_PORT = 3, MSU1_R_TRACK_OPEN = 4, MSU1_R_SELECT = 5, MSU1_R_CONTROL = 6, MSU1_R_RESUME = 7, MSU1_R_SAMPLE_CLOCK = 8, MSU1_R_END = 9,
       MSU1_R_VOLUME = 10 };
/* values of MSU1_R_ID_STATUS: what $2000-$2007 read (and where the window is) */
enum { MSU1_ID_REV2 = 0,        /* $2000: revision 2 in bits 0-2, error bit 3, playing bit 4, repeating bit 5, audio busy bit 6, data busy bit 7; $2002-$2007: 'S', '-', 'M', 'S', 'U', '1'; the window is 00-3f,80-bf:2000-2007 */
       MSU1_ID_REV1 = 1 };      /* revision 1 (the specification's first revision; no engine here holds it) */
/* values of MSU1_R_BUSY: how long the data and audio busy flags are set */
enum { MSU1_BUSY_NEVER = 0,     /* never: a data seek or read and a track load are complete in the access that makes them (the flags exist and read 0); the cost table's register length is 0 */
       MSU1_BUSY_TIMED = 1 };   /* for a time after a seek / read / track load (no engine here holds it) */
/* values of MSU1_R_DATA_PORT: the data file's read stream */
enum { MSU1_DATA_CLAMP = 0,     /* $2000-$2002 latch the seek address's bytes in place, $2003 commits it (the read position = the address, the file seeks there, a seek past the end stops at the end); $2001 returns the file's byte at the
                                 * position and advances it, and at the end of the file (or without a file, or while busy) returns 0 without advancing */
       MSU1_DATA_WRAP = 1 };    /* (no engine here holds it) */
/* values of MSU1_R_TRACK_OPEN: how a track file is accepted, and the power-on track */
enum { MSU1_TRACK_STRICT = 0,   /* a file of at least 8 bytes whose first 4 bytes read big-endian are "MSU1" (0x4d535531) is the track (its loop offset 8 + 4 * the next 4 bytes read little-endian, 8 when it lies past the end of the file) and clears the
                                 * error flag; any other file, a short one, or none sets the error flag; at power-on track 0 is opened (the error flag is set when it is not a track), the play offset 0 */
       MSU1_TRACK_RAW = 1 };    /* a file without the header plays as raw PCM from its start (no engine here holds it) */
/* values of MSU1_R_SELECT: what committing a track number ($2005) does besides opening the file */
enum { MSU1_SELECT_STOPS = 0,   /* playing and repeating are cleared, the play offset becomes 8 (the first frame), then the file is opened */
       MSU1_SELECT_KEEPS = 1 }; /* repeat is kept (no engine here holds it) */
/* values of MSU1_R_CONTROL: the control register $2007 */
enum { MSU1_CONTROL_NOT_ON_ERROR = 0,   /* a write is ignored while the audio busy or the error flag is set; else bit 0 = playing, bit 1 = repeating (both stored whether or not the track plays), bit 2 with bit 0 clear saves the resume point */
       MSU1_CONTROL_ALWAYS = 1 };       /* (no engine here holds it) */
/* values of MSU1_R_RESUME: the resume point */
enum { MSU1_RESUME_AT_SELECT = 0,       /* $2007 with bit 0 clear and bit 2 set saves (track, play offset); committing the same track number later starts at the saved offset and erases the point; any other commit leaves the point */
       MSU1_RESUME_NONE = 1 };          /* (no engine here holds it) */
/* values of MSU1_R_SAMPLE_CLOCK: what paces the stream */
enum { MSU1_CLOCK_THREAD = 0,   /* a thread of 44,100 Hz against the S-CPU's clock, from power-on (the first tick at the first S-CPU step), one stream sample per tick, brought up to the S-CPU at every access of a register */
       MSU1_CLOCK_HOST = 1 };   /* the host's mix calls consume the track (the old core's chip: no engine of the new core holds it) */
/* values of MSU1_R_END: when the end of the track's data is acted on */
enum { MSU1_END_NEXT_TICK = 0,  /* the tick after the last frame was read finds the end of the file: it stops playing (offset back to 8) or seeks to the loop offset; the playing flag clears at that tick, no frame is read in it */
       MSU1_END_WITH_LAST = 1 };/* in the tick that reads the last frame (no engine here holds it) */
/* values of MSU1_R_VOLUME: the stream's level */
enum { MSU1_VOLUME_ZERO_AT_POWER = 0,   /* a frame's samples are the file's signed 16 bits / 32768 * volume / 255 (double arithmetic, passed on as floats); the volume register is 0 at power-on and $2006 sets it */
       MSU1_VOLUME_FULL_AT_POWER = 1 }; /* (the old core's chip starts at 255: no engine of the new core holds it) */

static const EmRowDef dev_msu1_rows[] = {
  { MSU1_R_ID_STATUS, EM_RK_VALUE, "msu1_id_status", "what $2000-$2007 read: the status byte's fields and revision, the identification string, and where the register window is mapped",
    "msu1_regs", "tests/core/em_cases/msu1_regs/golden.dig" },
  { MSU1_R_BUSY, EM_RK_VALUE, "msu1_busy", "how long the data busy and audio busy flags are set after a seek, a read or a track load: a time, or never (the operation is complete in the access)",
    "msu1_regs", "tests/core/em_cases/msu1_regs/golden.dig" },
  { MSU1_R_DATA_PORT, EM_RK_VALUE, "msu1_data_port", "the data read stream: how the seek address is latched and committed, what a read returns and whether it advances at and past the end of the file",
    "msu1_data", "tests/core/em_cases/msu1_data/golden.dig" },
  { MSU1_R_TRACK_OPEN, EM_RK_VALUE, "msu1_track_open", "how a track file is accepted (header, size, loop offset), when the error flag is set and cleared, and the track opened at power-on",
    "msu1_track", "tests/core/em_cases/msu1_track/golden.dig" },
  { MSU1_R_SELECT, EM_RK_VALUE, "msu1_select", "what committing a track number does besides opening the file: stops playing, clears repeat, restarts at the first frame",
    "msu1_track", "tests/core/em_cases/msu1_track/golden.dig" },
  { MSU1_R_CONTROL, EM_RK_VALUE, "msu1_control", "the control register: whether a write is ignored with the error flag set, what bits 0 and 1 store, and what bit 2 saves",
    "msu1_track", "tests/core/em_cases/msu1_track/golden.dig" },
  { MSU1_R_RESUME, EM_RK_VALUE, "msu1_resume", "the resume point: saved by a control write with bit 2, used and erased by committing the same track, and the effect on the time the track plays",
    "msu1_resume", "tests/core/em_cases/msu1_resume/golden.dig" },
  { MSU1_R_SAMPLE_CLOCK, EM_RK_VALUE, "msu1_sample_clock", "what paces the audio stream: a thread of 44,100 Hz on the S-CPU's clock (one stream sample per tick, the playing flag as it stands at an access), or the host's mixing",
    "msu1_play", "tests/core/em_cases/msu1_play/golden.dig" },
  { MSU1_R_END, EM_RK_VALUE, "msu1_end", "when the end of the track's data is acted on (the tick after the last frame or the tick that reads it), and what it does: stop and rewind to the first frame, or seek to the loop offset and go on",
    "msu1_play", "tests/core/em_cases/msu1_play/golden.dig" },
  { MSU1_R_VOLUME, EM_RK_VALUE, "msu1_volume", "the level of a stream frame: the file's signed 16 bits scaled by the volume register (its power-on value and the scale), as the pair the stream's consumer gets before the S-DSP's mute",
    "msu1_volume", "tests/core/em_cases/msu1_volume/golden.dig" },
};
static const EmModelDev dev_msu1_spec = { EM_DEV_MSU1, dev_msu1_rows, sizeof dev_msu1_rows / sizeof dev_msu1_rows[0], "msu1", EM_DK_CPU, &cost_msu1_spec,
  { EM_SEC_DEFINED, "none: the chip has no interrupt line to the S-CPU (the board wires none), so it takes no part in the S-CPU poll and announces no entry (core_msu1.c: an unlinked member of the scheduler, op_next_event never)" },
  { EM_SEC_DEFINED, "one edge row per tick (and per run of idle ticks): every event kind at its start, no catch-up announcement inside it (a catch-up brings the chip to a time at a whole tick, as the reference runs a tick whole while its clock is below the S-CPU's: core_msu1.c publish_unit); the leaf has no instruction in flight to resume" },
  { EM_SEC_DEFINED, "the step of the next unit, named before it runs (the decode-ahead: msu1_chip.c msu1_chip_sync, core_msu1.c t_decode): one tick's step (msu1_cost.h MSU1_K_STREAM when a frame is read, MSU1_K_END at the end of the data or a missing file) or, with no track playing, one idle step of as many ticks as the catch-up covers (MSU1_K_IDLE: nothing changes). The unit (core_dev_cpu.h CoreDevUnit: one cycle, its length in the log's clocks) is built from the recorded step (core_msu1.c publish_unit); the recorded step is checked against the predicted one as it is charged (core_msu1.c t_step, t_insn: core_fail on a different, extra or missing step) and published with its edges through core_publish_unit from the wrapper's own scheduler (the chip its only member: a publishing context, no timeline of its own; the S-CPU's accesses drive it) by the shared publisher core_dev_publish_front. A register access has the step MSU1_K_REG, length 0: it publishes no unit" } };
#endif
