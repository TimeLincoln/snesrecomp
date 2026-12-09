/* core_apu.h: the APU (SPC700 + S-DSP, the leaf apu.c) as a participant of the new core on its link (bus-wrapper.md step 6, spec 7.4a).
 *
 * The S-CPU's port writes ($2140-$2143, also by DMA) are TO_CHIP PORT entries at the access's sample clock; the APU consumes them in its
 * catch-up and queues each in the leaf at the first SPC cycle that sees it (apu_port_write_target). A port read calls the APU through the link
 * (core_link_catch_up) to the read's sample clock: it runs through the last SPC cycle whose port write that read sees (apu_port_read_last,
 * the leaf's access-exact run) and posts its ports' new values as TO_CPU PORT entries at the SPC write's master clock (the leaf's port
 * announcements; clamped into the call's window); the S-CPU takes the routes' values. Every number is the APU table's (apu_timing.h).
 * The APU never runs ahead of the S-CPU (a write it has not seen could change what it does): its quiet horizon is where it ended, and it bounds
 * only the APU's own catch-up. It takes no part in the S-CPU's next-event value (spec 3.2, main's ruling 2026-12-09: the S-CPU leads): the APU
 * reaches the S-CPU only through $2140-$2143, which the S-CPU sees only when it reads them, and that read calls it (bsnes sfc/cpu/io.cpp:5-6
 * readAPU and :105-106 writeAPU synchronize the SMP at the access). There is no APU-to-S-CPU event (no interrupt line): its declaration has
 * no RAISES row. */
#ifndef CORE_APU_H
#define CORE_APU_H
#include "core_link.h"
#include "core_log.h"
#include "snes/apu.h"
#include "shapes/dev_shape.h"

enum { CORE_APU_TO_CHIP_PORT = 0, CORE_APU_TO_CPU_PORT = 4 };   /* route ids: + port number */

typedef struct CoreApu {
  QmParticipant part;
  CoreLog log;
  CoreLink link;
  Apu *apu;
  DevRef ref;
  uint64_t posted;          /* the time of the last TO_CPU entry (entries go in start order) */
  uint8_t shown[4];         /* the value last posted per port */
  void (*host_lock)(int enter);   /* host audio: called with 1 before and 0 after each run of the leaf (its S-DSP output ring is the host's
                                   * producer side: RtlApuLock's contract, apu.h); NULL: none. Host state, not saved. */
} CoreApu;

int core_apu_init(CoreApu *a, DevRef ref);   /* 0 on failure; the APU reset, its clock 0 */
void core_apu_free(CoreApu *a);
/* the S-CPU's side: a port write sampled at `sample` (the access's sample point); a port read sampled at `sample` (the APU is called) */
void core_apu_write_port(CoreApu *a, unsigned port, uint8_t v, uint64_t sample);
uint8_t core_apu_read_port(CoreApu *a, unsigned port, uint64_t sample);
uint64_t core_apu_catch_up(CoreApu *a, uint64_t target);
extern const QmParticipantOps core_apu_ops;
#endif
