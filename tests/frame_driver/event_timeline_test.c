#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../../runner/src/event_timeline.h"

/* SNESRECOMP_EVENT_TIMELINE=FILE: one line per event "<master> <kind> <a> <b>"; off (no file) when unset. */
int main(void) {
  char path[] = "/tmp/event_timeline_test_XXXXXX";
  int fd = mkstemp(path);
  assert(fd >= 0);
  close(fd);
  setenv("SNESRECOMP_EVENT_TIMELINE", path, 1);
  assert(snes_event_timeline_on());
  snes_event_log(1000, SNES_EV_FIELD_START, 1000, 358000);
  snes_event_log(1020, SNES_EV_SLICE, 5000, 0);
  snes_event_log(5001, SNES_EV_NMI_ENTRY, 0x8123, 0x8000);
  snes_event_log(358000, SNES_EV_FIELD_END, 358010, 0);
  FILE *f = fopen(path, "r");
  assert(f);
  char line[128];
  const char *want[] = {"1000 field_start 1000 358000", "1020 slice 5000 0", "5001 nmi_entry 33059 32768",
                        "358000 field_end 358010 0"};
  for (unsigned i = 0; i < 4; i++) {
    assert(fgets(line, sizeof line, f));
    line[strcspn(line, "\n")] = 0;
    assert(!strcmp(line, want[i]));
  }
  assert(!fgets(line, sizeof line, f));
  fclose(f);
  remove(path);
  puts("event_timeline_test: PASS");
  return 0;
}
