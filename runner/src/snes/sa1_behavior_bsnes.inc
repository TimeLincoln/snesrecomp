/* sa1_behavior_bsnes.inc: the SA-1's bsnes behavior for the new core's device interface (spec 6.2i; sa1_dev.h). The base variant: today's leaf
 * behavior, reached through the leaf's own functions unchanged. A function guarded by SA1_OVERRIDE_<name> is replaced by a variant that defines
 * the macro before including this file (sa1_behavior_mesence.inc does); every other function is inherited from here. SA1_V(name) names the
 * function for the variant being compiled. Compiled only with SNESRECOMP_NEW_CORE (inside sa1.c's device-interface block). */

#ifndef SA1_OVERRIDE_write
/* An SA-1-side write: the leaf's bus write (a $2254 write runs the arithmetic at once: no latency). */
static void SA1_V(write)(Sa1 *sa1, uint32_t a24, uint8_t v) { sa1->writes++; sa1_bus_write_raw(sa1, a24, v); }
#endif
#ifndef SA1_OVERRIDE_read
static uint8_t SA1_V(read)(Sa1 *sa1, uint32_t a24) { return sa1_bus_read_raw(sa1, a24); }
#endif
#ifndef SA1_OVERRIDE_timer_advance
/* The H/V timer ($2210-$2215) `clocks` master clocks on: the leaf's counters, the match sets the timer IRQ flag. */
static void SA1_V(timer_advance)(Sa1 *sa1, uint32_t clocks) { timer_advance(sa1, clocks); }
#endif
#ifndef SA1_OVERRIDE_timer_to_match
static uint64_t SA1_V(timer_to_match)(const Sa1 *sa1) { return timer_clocks_to_match(sa1); }
#endif
