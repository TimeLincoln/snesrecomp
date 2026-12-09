/* core_save.h: the save-state framework (spec I10; central-queue.md inventory concept 7). The core walks the scheduler's members
 * generically: per member a kind tag and its one time account (the log end; the clock is derived), then the member's own
 * saveload op. Nothing here names a chip. State is architectural only: no log entries (a load restarts every log at the saved end),
 * no pending events (their owners re-derive and reschedule them after a load), no compiled-code state. A save is made at an
 * instruction edge: no unit may be in flight. The same function loads (sli->loading). Returns 0 on a mismatch (the fail handler is
 * called): member count, kind, or a unit in flight. */
#ifndef CORE_SAVE_H
#define CORE_SAVE_H
#include "core_sched.h"
#include "saveload.h"

int core_sched_saveload(CoreSched *s, SaveLoadInfo *sli);

/* The pair a state was saved under (spec I10, 6.14; DECIDED (user, 2026-12-09) §13 Q2): written before the scheduler's walk. The names of the run's
 * behavior (execution) and timing (cost) models, the SA-1's behavior model when the board has one, the hash of the S-CPU's 65816 table for the pair
 * (the compiled module's key) and the hash over every member's shape tables (core_sched_tables_hash). A load under another pair is not an error: the
 * runner switches the run to the state's pair (core_run_load_state). */
#define CORE_STATE_MAGIC 0x31505343u   /* "CSP1" */
typedef struct CoreStatePair {
  char behavior[24], timing[24], sa1_behavior[24];   /* sa1_behavior "": no SA-1 */
  uint64_t insn_hash, tables_hash;
} CoreStatePair;
/* Saves or loads the pair block; 0 on a load that is not a state with a pair (the fail handler is called). */
int core_state_pair_saveload(CoreStatePair *p, SaveLoadInfo *sli);
/* FNV-1a over every member's kind and its shape tables' names and hashes (QmParticipant.shapes): the tables the run's pair built. */
uint64_t core_sched_tables_hash(const CoreSched *s);
/* One line per member (qm_describe plus the member's own describe), for traces and audits; returns the characters written. */
int core_sched_describe(const CoreSched *s, char *buf, size_t n);
#endif
