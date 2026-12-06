#ifndef EVENT_TIMELINE_H
#define EVENT_TIMELINE_H
#include <stdint.h>
/* The beam-driven events of a field on one list, in the master clocks at which the machine takes them.
 * Each event has one definition in the code that decides it (beam_frame_driver.c for slice stops and interrupt
 * entry, snes.c for the line events: HDMA, auto-joypad, DRAM refresh); both execution tiers run under those
 * decisions. This module only records them: SNESRECOMP_EVENT_TIMELINE=FILE writes one line per event,
 * "<master clock> <kind> <a> <b>", off by default (a callers' test is one weak-symbol check and a static flag).
 * Recording changes no machine state. */
typedef enum {
  SNES_EV_FIELD_START = 1,   /* a: first master clock of the field, b: its end */
  SNES_EV_SLICE,             /* master: slice start; a: soft deadline, b: hard deadline (0: none) */
  SNES_EV_SLICE_END,         /* master: where the CPU stopped; a: entry PC of the slice, b: 1 if the host took its time back */
  SNES_EV_NMI_ENTRY,         /* master: first handler clock; a: resume PC, b: handler vector */
  SNES_EV_IRQ_ENTRY,         /* same fields */
  SNES_EV_IRQ_LATCH,         /* master: the H/V match the beam walk latched; a: V, b: H */
  SNES_EV_HDMA_SETUP,        /* master: line 0 setup point; a: work clocks */
  SNES_EV_HDMA_LINE,         /* master: the line's HDMA point; a: V, b: work clocks */
  SNES_EV_AUTOJOY_START,     /* master: start of the automatic joypad read; a: V */
  SNES_EV_REFRESH_STOP,      /* master: the DRAM refresh point a slice stops at (the next refresh); a: 40 clocks stall */
  SNES_EV_WAI_HALT,          /* master: the CPU halted at WAI */
  SNES_EV_WAI_WAKE,          /* master: the CPU wakes; a: clock the wake was computed from */
  SNES_EV_FIELD_END          /* master: field end clock */
} SnesEventKind;
void snes_event_log(uint64_t master, SnesEventKind kind, uint64_t a, uint64_t b);
int snes_event_timeline_on(void);
#endif
