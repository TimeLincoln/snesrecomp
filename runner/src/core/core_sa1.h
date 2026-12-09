/* core_sa1.h: the SA-1 as a participant of the new core on its link (spec 3.2, 7.4a).
 *
 * The leaf (snes/sa1.c, reused unchanged) is the SA-1: its CPU (interp816), I-RAM, BW-RAM, registers, DMA and character conversion, the
 * arithmetic unit, the timers, and its own timing of every SA-1 access against the S-CPU's bus cycles. The cart leaf creates it (cart_load
 * CART_SA1); the wrapper borrows it. Stage 1 (no leaf change): the SA-1's access costs are the leaf's own (the hold-window model, which is
 * the fpga bus table's BUS_CONFLICT_WINDOWS and what the referee runs under both bsnes and fpga); the bsnes (CPU_ADDRESS) and mesence
 * (SAMPLED) conflict models need a cost hook in the leaf (pending the user's decision) and are reported as borrowed until then.
 *
 * What the wrapper carries:
 *   - the S-CPU's bus time: a cursor into the S-CPU's CoreLog; every published entry goes to the leaf (sa1_note_cpu_cycle) in start order:
 *     instruction cycles as BUS cycles (an internal cycle on the address of the access before it), refresh halts as REFRESH, DMA and HDMA
 *     unit pieces as DMA. At each instruction start the leaf is asked to be at that clock (sa1_sync_at: it defers while the log covers it,
 *     and runs before it would lose a cycle it still needs).
 *   - S-CPU accesses to the SA-1's space (registers $2200-$23FF, I-RAM, BW-RAM, ROM through the SA-1's MMC, the switched vectors): the log
 *     is fed, the leaf is brought to the access's clock (sa1_sync_at: exact, lazy where the leaf can prove it) and makes the access
 *     (sa1_cpu_read/write). Writes are applied by the leaf at their clock (its own value queue where it can defer them).
 *   - the SA-1's S-CPU IRQ line: the leaf announces each change at its own clock on an AnnounceChannel (sa1_set_link); the wrapper posts
 *     it as a TO_CPU LINE entry (LEVEL | RAISES) on the link. The S-CPU consumes it at its compare point (core_sched_service) and the board
 *     ORs it into the S-CPU's IRQ line.
 *   - catch_up(T): feed the log up to T, run the leaf to T (sa1_sync), post the line changes, ack with end = the leaf's frontier and
 *     horizon = the leaf's quiet horizon of the line (sa1_ack_horizon: 0 unknown, ANNOUNCE_NEVER when the line cannot rise).
 * Its own log: one entry per catch-up span (the time the SA-1 ran), kind QM_PART_SA1. */
#ifndef CORE_SA1_H
#define CORE_SA1_H
#include "core_link.h"
#include "core_log.h"
#include "snes/sa1.h"
#include "snes/announce.h"

struct CoreSched;
enum { CORE_SA1_TO_CPU_IRQ = 0 };   /* route id: the SA-1's S-CPU IRQ line */

typedef struct CoreSa1 {
  QmParticipant part;
  CoreLog log;
  CoreLink link;
  Sa1 *sa1;                   /* borrowed from the cart */
  AnnounceChannel ann;        /* the leaf's line announcements */
  CoreLog *cpu_log;           /* the S-CPU's log (the cursor reads it) */
  CoreCursor cpu;
  uint32_t last_addr;         /* the address of the S-CPU's last bus access fed (internal cycles, refresh and DMA keep it) */
  uint64_t posted;            /* the time of the last TO_CPU entry */
  uint64_t fed;               /* the end of the last entry fed */
  struct CoreSched *sched;    /* a posted line change pulls its next-event value */
  void (*on_irq)(void *ctx, int level); void *on_irq_ctx;   /* the board: the S-CPU's IRQ line from the SA-1 */
  uint64_t accesses, catch_ups;   /* statistics (not state) */
} CoreSa1;

/* `sa1`: the cart's SA-1 (Cart.sa1); `cpu_log`: the S-CPU's log. 0 on failure. */
int core_sa1_init(CoreSa1 *w, Sa1 *sa1, CoreLog *cpu_log);
void core_sa1_free(CoreSa1 *w);
void core_sa1_attach_sched(CoreSa1 *w, struct CoreSched *s);
/* the S-CPU's side: an access to the SA-1's space at clock t (the access's clock) */
uint8_t core_sa1_cpu_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus, uint64_t t);
void core_sa1_cpu_write(CoreSa1 *w, uint32_t a24, uint8_t v, uint64_t t);
int core_sa1_cpu_peek(CoreSa1 *w, uint32_t a24, uint8_t *out);   /* no side effects; 0 where nothing can be given (registers) */
/* is the address the SA-1's (the S-CPU's view; WRAM and the S-CPU's own I/O excluded) */
int core_sa1_space(uint32_t a24);
/* does an access need the SA-1 at its clock: registers, I-RAM, BW-RAM and the S-CPU's switched NMI/IRQ vectors. ROM elsewhere depends only on the
 * MMC registers, which the S-CPU's own writes set at once: read without a clock (core_sa1_rom_read). */
int core_sa1_timed(uint32_t a24);
uint8_t core_sa1_rom_read(CoreSa1 *w, uint32_t a24, uint8_t open_bus);
uint64_t core_sa1_catch_up(CoreSa1 *w, uint64_t target);
/* The owner's periodic call (a field end): the SA-1 run to `t` whatever its horizon (it bounds how far the S-CPU's log is held for it), its ack taken. */
void core_sa1_bring(CoreSa1 *w, uint64_t t);
extern const QmParticipantOps core_sa1_ops;
#endif
