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

/* Addressees of a coprocessor link's chip->S-CPU queue (designs/architecture.md, the two-way queue): `what` names what an entry acts
 * on. 0..3 are the APU ports (port_wait_core.h). ANN_IRQ is the S-CPU's IRQ line of this chip: `value` is the line's level after the
 * change (a mask: bit 0 the chip's main flag, bit 1 a second source such as the SA-1's character-conversion DMA), `time` the chip's own
 * clock where it changed. ANN_ACK ends a catch-up call: `time` is where the chip got to (its frontier), `value` bit 0 set when the call
 * was diverted (did not reach its target), `aux` the new quiet horizon. */
#define ANN_IRQ 0x100u
#define ANN_ACK 0x101u
/* ANN_SA1W: the SA-1 wrote a byte the consumer watches (sa1_watch_set, SA1_UNTIL_WRITE): `value` the byte, `aux` the space (bits 24+) and offset, `time` the SA-1's clock at the write. */
#define ANN_SA1W 0x102u
/* device ids of AnnounceEntry.device (the APU keeps its own, port_wait_core.h) */
enum { ANN_DEV_SA1 = 0x10, ANN_DEV_SFX, ANN_DEV_CX4, ANN_DEV_DSP1, ANN_DEV_SDD1 };

typedef struct AnnounceEntry {
  uint64_t time;     /* when the change takes effect, at the publisher's frontier */
  uint64_t aux;      /* ANN_ACK: the publisher's new quiet horizon (0 unknown, ANNOUNCE_NEVER none); otherwise 0 */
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
  uint32_t wire;                     /* the consumer's view of the ANN_IRQ line: the value of the last entry it consumed (announce_consume_level) */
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

/* Chip->S-CPU link, addressed entries (consumption model). The producer only appends; every effect is the consumer's, when its clock
 * reaches the entry (consumption time). An unconsumed entry may be cut (a pop).
 *  - announce_publish_level: the line changed to `value` at `time`. A repeat of the latest unconsumed level is not appended; a change
 *    that returns the line to the consumer's own level cancels the unconsumed pulse (nothing could have observed it), so the line
 *    never holds more than one unconsumed entry. `time` is raised to the ring's latest entry's time (entries are in start order).
 *  - announce_publish_ack: ack of a catch-up call; a previous unconsumed ack is superseded (cut), so at most one is held.
 *  - announce_consume_level: the consumer takes every ANN_IRQ entry due at `now` (time <= now), in order; the last one's value is the
 *    new ch->wire. Returns the wire.
 *  - announce_take_ack: the caller takes the ack of its call (false if the callee published none).
 *  - announce_irq_due: the time of the first unconsumed ANN_IRQ entry (ANNOUNCE_NEVER if none): the S-CPU's next due time for the
 *    line, one compare, no polling.
 *  - announce_restart: forget everything (a state load or reset starts a new timeline); the wire is `level`, as of `clock`. */
#include <stdio.h>
#include <stdlib.h>

/* The ring append (announce_publish is this). Header-only, with the link functions below, so a chip or a cartridge needs no link
 * dependency on announce.c. */
static inline void ann_push(AnnounceChannel *ch, uint8_t device, uint16_t what, uint32_t value, uint64_t time) {
  if (ch->count == ANNOUNCE_RING) {   /* a lost entry is a silent timing error: run_to never lets this happen, a direct publisher must check announce_space */
    fprintf(stderr, "[announce] ring overflow: %u entries unconsumed (device %u what %u time %llu)\n", ANNOUNCE_RING, device, what, (unsigned long long)time);
    abort();
  }
  AnnounceEntry *e = &ch->e[(ch->head + ch->count++) % ANNOUNCE_RING];
  e->time = time; e->aux = 0; e->value = value; e->what = what; e->device = device; e->valid = 1;
  if (time > ch->frontier) ch->frontier = time;
}
static inline AnnounceEntry *ann_at(AnnounceChannel *ch, uint32_t i) { return &ch->e[(ch->head + i) % ANNOUNCE_RING]; }
static inline void ann_remove(AnnounceChannel *ch, uint32_t i) {
  for (; i + 1 < ch->count; i++) *ann_at(ch, i) = *ann_at(ch, i + 1);
  ch->count--;
}
static inline int ann_last(AnnounceChannel *ch, uint16_t what) {
  for (int i = (int)ch->count - 1; i >= 0; i--) if (ann_at(ch, (uint32_t)i)->what == what) return i;
  return -1;
}

static inline void announce_publish_level(AnnounceChannel *ch, uint8_t device, uint16_t what, uint32_t value, uint64_t time) {
  const int last = ann_last(ch, what);
  const uint32_t before = last >= 0 ? ann_at(ch, (uint32_t)last)->value : ch->wire;   /* the level the new change departs from */
  if (value == before) return;                                                       /* no change of level: nothing to say */
  if (last >= 0) {
    /* the change returns the line to the level before the latest unconsumed entry: that pulse was never consumed, so it is cut */
    int before_last = -1;
    for (int i = last - 1; i >= 0; i--) if (ann_at(ch, (uint32_t)i)->what == what) { before_last = i; break; }
    const uint32_t level_before_last = before_last >= 0 ? ann_at(ch, (uint32_t)before_last)->value : ch->wire;
    if (value == level_before_last) { ann_remove(ch, (uint32_t)last); return; }
  }
  if (time < ch->frontier) time = ch->frontier;   /* start order: the chip's frontier only moves forward */
  ann_push(ch, device, what, value, time);
}

static inline void announce_publish_ack(AnnounceChannel *ch, uint8_t device, uint64_t frontier, bool diverted, uint64_t horizon) {
  const int old = ann_last(ch, ANN_ACK);
  if (old >= 0) ann_remove(ch, (uint32_t)old);        /* the caller did not take it: the new one supersedes it (a cut of an unconsumed entry) */
  if (ch->count == ANNOUNCE_RING) return;             /* never happens with one ack and one line entry held; the ack is advisory */
  if (frontier < ch->frontier) frontier = ch->frontier;
  ann_push(ch, device, ANN_ACK, diverted ? 1u : 0u, frontier);
  ann_at(ch, ch->count - 1)->aux = horizon;
}

static inline uint32_t announce_consume_level(AnnounceChannel *ch, uint64_t now) {
  for (uint32_t i = 0; i < ch->count;) {
    AnnounceEntry *e = ann_at(ch, i);
    if (e->what == ANN_IRQ && e->time <= now) { ch->wire = e->value; ann_remove(ch, i); } else i++;
  }
  return ch->wire;
}

static inline bool announce_take_ack(AnnounceChannel *ch, AnnounceEntry *out) {
  const int i = ann_last(ch, ANN_ACK);
  if (i < 0) return false;
  if (out) *out = *ann_at(ch, (uint32_t)i);
  ann_remove(ch, (uint32_t)i);
  return true;
}

static inline uint64_t announce_irq_due(const AnnounceChannel *ch) {
  for (uint32_t i = 0; i < ch->count; i++) { const AnnounceEntry *e = &ch->e[(ch->head + i) % ANNOUNCE_RING]; if (e->what == ANN_IRQ) return e->time; }
  return ANNOUNCE_NEVER;
}

static inline void announce_restart(AnnounceChannel *ch, uint32_t level, uint64_t clock) {
  ch->head = ch->count = 0;
  ch->wire = level;
  ch->frontier = clock;
}
#endif
