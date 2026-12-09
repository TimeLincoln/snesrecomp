/* core_block_record.c: see core_block_record.h. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include <string.h>
#include "core_block_record.h"

int core_block_record_init(CoreBlockRecord *r, unsigned max_members, unsigned max_cycles) {
  memset(r, 0, sizeof *r);
  r->cyc = calloc(max_cycles, sizeof *r->cyc);
  r->member_first = calloc(max_members + 1, sizeof *r->member_first);
  r->member_off = calloc(max_members + 1, sizeof *r->member_off);
  if (!r->cyc || !r->member_first || !r->member_off) { core_block_record_free(r); return 0; }
  r->cyc_cap = max_cycles; r->member_cap = max_members;
  return 1;
}
void core_block_record_free(CoreBlockRecord *r) { free(r->cyc); free(r->member_first); free(r->member_off); memset(r, 0, sizeof *r); }
void core_block_record_reset(CoreBlockRecord *r) { r->ncyc = 0; r->nmember = 0; r->member_first[0] = 0; r->member_off[0] = 0; r->edge = NULL; r->nedge = 0; }

int core_block_record_add(CoreBlockRecord *r, const uint8_t *type, const uint32_t *addr, const uint8_t *fast, const uint8_t *len, unsigned n) {
  if (r->nmember >= r->member_cap || r->ncyc + n > r->cyc_cap) return 0;
  uint64_t off = r->member_off[r->nmember];
  for (unsigned i = 0; i < n; i++) { r->cyc[r->ncyc + i] = (CoreBlockCycle){ addr[i], type[i], fast[i], len[i] }; off += len[i]; }
  r->ncyc += n; r->nmember++;
  r->member_first[r->nmember] = r->ncyc; r->member_off[r->nmember] = off;
  return 1;
}

void core_block_record_piece(const CoreBlockRecord *r, QmUnit *u, QmSink *sink, uint64_t from, uint64_t to, uint64_t at) {
  uint64_t b = 0;
  for (unsigned k = 0; k < r->ncyc && b < to; k++) {
    const uint64_t e = b + r->cyc[k].len, lo = from > b ? from : b, hi = to < e ? to : e;
    if (lo < hi) {   /* a cycle cut by an event appears as two entries, one per side */
      QmEntry en = { at + (lo - from), hi - lo, lo, k, r->cyc[k].addr, u->base.kind, u->base.producer, r->cyc[k].type };
      qm_sink_append(sink, &en);
    }
    b = e;
  }
  u->resume_pos = (uint32_t)to;
}

#else
typedef int core_block_record_disabled;
#endif
