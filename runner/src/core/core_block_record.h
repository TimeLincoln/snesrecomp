/* core_block_record.h: a device's current-block record (spec.md 6.15, user 2026-12-09).
 *
 * Each device that runs blocks owns one record of its in-flight block (today: the S-CPU's merged blocks, CeCtx.brec): per cycle the run data
 * {address, access kind R/W/I, speed} and the cycle's length (from the cost model: the same rule the device's per-instruction unit uses), the member
 * boundaries, the edge map of the block as published (the members' shapes in sequence), and the cut and resume positions of the last cut. No
 * timing number is stored apart from what the shapes give.
 *
 * Other devices read a record only through their interaction rules: the owner publishes the block with core_block_record_piece as its unit's
 * piece, which writes one log entry per cycle (or per side of a cycle an event cuts) carrying the address and access kind, the same entries an
 * instruction unit writes (core_log.h convention). A consumer (the SA-1's contention rule) reads them from the owner's log like any instruction's
 * cycles. Lifetime: the published part is copied into the log at publication, so every consumer has what it reads before the owner records its
 * next block; the record itself is never shared. Only boards with a device whose rules read another device's cycles keep one. */
#ifndef CORE_BLOCK_RECORD_H
#define CORE_BLOCK_RECORD_H
#include <stdint.h>
#include "qm_base.h"
#include "qm_unit.h"

typedef struct CoreBlockCycle { uint32_t addr; uint8_t type, fast, len; } CoreBlockCycle;   /* type: CORE_ACC_*; len: clocks */

typedef struct CoreBlockRecord {
  CoreBlockCycle *cyc; unsigned ncyc, cyc_cap;        /* the recorded members' cycles, in order */
  uint32_t *member_first; uint64_t *member_off;       /* member i: its first cycle and clock offset; [nmember]: the end */
  unsigned nmember, member_cap;
  const QmEdge *edge; unsigned nedge;                 /* the edge map the block was published with (its unit's composition) */
  /* the last cut: the block's member (from the block's head) and the cycle of the access that cut it, and the member the block resumes in (the cut
   * one, from the edge published to: the members before it are published as a block, the cut member as its own unit up to its last edge at or
   * before the access's point, spec 4.2; merged mode resumes at the next member) */
  unsigned cut_member, cut_cycle, resume_member;
  uint64_t cut_member_start, cut_published;          /* offsets from the block's head: the cut member's start, the edge published to */
  uint64_t cuts, resumes, cuts_inside;                /* counts; cuts_inside: published to an edge inside the cut member */
} CoreBlockRecord;

int core_block_record_init(CoreBlockRecord *r, unsigned max_members, unsigned max_cycles);
void core_block_record_free(CoreBlockRecord *r);
void core_block_record_reset(CoreBlockRecord *r);
/* Append a member: its cycles' access kinds, addresses, speeds and lengths. 0 when the record is full. */
int core_block_record_add(CoreBlockRecord *r, const uint8_t *type, const uint32_t *addr, const uint8_t *fast, const uint8_t *len, unsigned n);
static inline uint64_t core_block_record_length(const CoreBlockRecord *r) { return r->member_off[r->nmember]; }
/* The unit's piece [from, to) at `at` (a QmUnitOps.piece body): one entry per recorded cycle overlapping it, as an instruction unit's piece. */
void core_block_record_piece(const CoreBlockRecord *r, QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at);
#endif
