#include "announce.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void announce_init(AnnounceChannel *ch, void *dev,
                   uint64_t (*run)(void *, uint64_t), uint64_t (*horizon)(void *, uint16_t, uint64_t)) {
  memset(ch, 0, sizeof *ch);
  ch->dev = dev; ch->run = run; ch->horizon = horizon;
}

void announce_publish(AnnounceChannel *ch, uint8_t device, uint16_t what, uint32_t value, uint64_t time) {
  if (ch->count == ANNOUNCE_RING) {   /* a lost entry is a silent timing error: run_to never lets this happen, a direct publisher must check announce_space */
    fprintf(stderr, "[announce] ring overflow: %u entries unconsumed (device %u what %u time %llu)\n", ANNOUNCE_RING, device, what, (unsigned long long)time);
    abort();
  }
  AnnounceEntry *e = &ch->e[(ch->head + ch->count++) % ANNOUNCE_RING];
  e->time = time; e->value = value; e->what = what; e->device = device; e->valid = 1;
  if (time > ch->frontier) ch->frontier = time;
}

void announce_advance(AnnounceChannel *ch, uint64_t time) { if (time > ch->frontier) ch->frontier = time; }

bool announce_next(const AnnounceChannel *ch, uint16_t what, uint64_t from, AnnounceEntry *out) {
  for (uint32_t i = 0; i < ch->count; i++) {
    const AnnounceEntry *e = &ch->e[(ch->head + i) % ANNOUNCE_RING];
    if (e->what == what && e->time >= from) { if (out) *out = *e; return true; }
  }
  return false;
}

uint64_t announce_quiet_until(AnnounceChannel *ch, uint16_t what, uint64_t now) {
  AnnounceEntry e;
  if (announce_next(ch, what, now, &e)) return e.time;          /* a change is already announced */
  uint64_t h = ch->horizon ? ch->horizon(ch->dev, what, now) : 0;
  return h > ch->frontier ? h : ch->frontier;                   /* complete up to the frontier, plus the exact horizon */
}

uint32_t announce_space(const AnnounceChannel *ch) { return ANNOUNCE_RING - ch->count; }

uint64_t announce_run_to(AnnounceChannel *ch, uint64_t limit) {
  if (limit <= ch->frontier || !ch->run) return ch->frontier;
  if (!announce_space(ch)) return ch->frontier;   /* no room for the next change: the publisher does not run; the consumer must trim first */
  uint64_t t = ch->run(ch->dev, limit);
  announce_advance(ch, t);
  return t;
}

void announce_trim(AnnounceChannel *ch, uint64_t before) {
  while (ch->count && ch->e[ch->head].time < before) { ch->head = (ch->head + 1) % ANNOUNCE_RING; ch->count--; }
}
