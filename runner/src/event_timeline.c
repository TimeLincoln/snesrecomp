#include "event_timeline.h"
#include <stdio.h>
#include <stdlib.h>

static FILE *s_file;
static int s_init;

int snes_event_timeline_on(void) {
  if (!s_init) {
    const char *p = getenv("SNESRECOMP_EVENT_TIMELINE");
    s_init = 1;
    if (p && p[0]) s_file = fopen(p, "w");
  }
  return s_file != NULL;
}

static const char *const kNames[] = {
  "?", "field_start", "slice", "slice_end", "nmi_entry", "irq_entry", "irq_latch", "hdma_setup", "hdma_line",
  "autojoy_start", "refresh_stop", "wai_halt", "wai_wake", "field_end"
};

void snes_event_log(uint64_t master, SnesEventKind kind, uint64_t a, uint64_t b) {
  if (!snes_event_timeline_on()) return;
  fprintf(s_file, "%llu %s %llu %llu\n", (unsigned long long)master,
          kind >= 1 && (unsigned)kind < sizeof kNames / sizeof *kNames ? kNames[kind] : "?",
          (unsigned long long)a, (unsigned long long)b);
  fflush(s_file);
}
