/* announce.h: the one two-way-queue mechanism for devices that other agents on the bus wait on.
 *
 * A device (the SA-1's S-CPU IRQ line, the APU ports, a status register) publishes each observable change as an entry
 * (what, value, time at its own frontier) and a quiet horizon ("nothing observable changes before T"). A consumer (an
 * S-CPU block head, a compiled poll loop, the SA-1 loop engine) waits on entries and the horizon instead of polling the
 * device each boundary:
 *
 *   - announce_quiet_until(ch, what)  : no change of `what` before this time (UINT64_MAX: not before the consumer's own
 *                                       next write to what the publisher watches);
 *   - announce_next(ch, what, from)   : the first entry of `what` at or after `from`, or none;
 *   - announce_run_to(ch, limit)      : run the publisher forward to min(limit, its next change); the change, if any, is
 *                                       published as an entry before this returns. A catch-up never runs past an event.
 *                                       With the ring full it does not run (returns the frontier): the consumer trims first.
 *                                       An entry is never dropped: announce_publish on a full ring aborts.
 *
 * Time is in the consumer's master-clock units; the publisher converts. Entries are kept in a small ring; a consumer
 * that has read past an entry may drop it with announce_trim. The channel owns no device state: the publisher supplies
 * run (advance to limit or the next change, publishing at most one entry per call) and horizon (exact quiet time, may be 0 = unknown) callbacks. */
#ifndef SNES_ANNOUNCE_H
#define SNES_ANNOUNCE_H
#include <stdbool.h>
#include <stdint.h>

#define ANNOUNCE_RING 64u
#define ANNOUNCE_NEVER UINT64_MAX

typedef struct AnnounceEntry {
  uint64_t time;     /* when the change takes effect, at the publisher's frontier */
  uint32_t value;    /* the new value (wire level, port byte, status bits) */
  uint16_t what;     /* which observable of the device (device-defined id) */
  uint8_t  device;   /* device-defined id */
  uint8_t  valid;
} AnnounceEntry;

typedef struct AnnounceChannel {
  void *dev;
  /* Advance the device to min(limit, its next observable change); return the time reached. A change is published with
   * announce_publish before returning. */
  uint64_t (*run)(void *dev, uint64_t limit);
  /* Exact time before which `what` cannot change without a consumer write (ANNOUNCE_NEVER if none), or 0 when unknown
   * (the device is running and cannot say). */
  uint64_t (*horizon)(void *dev, uint16_t what, uint64_t now);
  uint64_t frontier;                 /* the publisher has run up to here: entries before it are complete */
  uint32_t head, count;              /* ring of entries, oldest first */
  AnnounceEntry e[ANNOUNCE_RING];
} AnnounceChannel;

void announce_init(AnnounceChannel *ch, void *dev,
                   uint64_t (*run)(void *, uint64_t), uint64_t (*horizon)(void *, uint16_t, uint64_t));
/* Publisher side: the device changed `what` to `value` at `time` (non-decreasing). Raises the frontier to `time`. */
void announce_publish(AnnounceChannel *ch, uint8_t device, uint16_t what, uint32_t value, uint64_t time);
/* Publisher side: the device has run to `time` with no further change before it. */
void announce_advance(AnnounceChannel *ch, uint64_t time);
/* Consumer side. */
uint64_t announce_quiet_until(AnnounceChannel *ch, uint16_t what, uint64_t now);
bool announce_next(const AnnounceChannel *ch, uint16_t what, uint64_t from, AnnounceEntry *out);
uint32_t announce_space(const AnnounceChannel *ch);          /* free ring slots; run callbacks publish at most one entry per call */
uint64_t announce_run_to(AnnounceChannel *ch, uint64_t limit);
void announce_trim(AnnounceChannel *ch, uint64_t before);   /* drop entries older than `before` */
#endif
