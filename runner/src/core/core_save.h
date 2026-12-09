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
/* One line per member (qm_describe plus the member's own describe), for traces and audits; returns the characters written. */
int core_sched_describe(const CoreSched *s, char *buf, size_t n);
/* Restart a log at `end`: no entries, no unit in flight, cursors positioned at the (empty) log. */
void core_log_restart(CoreLog *l, uint64_t end);
#endif
