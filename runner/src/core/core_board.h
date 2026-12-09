/* core_board.h: the plain-board bus of the new timing core (designs/bus-wrapper.md): what the S-CPU wrapper (core_scpu) reads and writes
 * through its CoreBus on a cartridge without a coprocessor.
 *
 *   WRAM (128 KiB): banks $7E-$7F, the $0000-$1FFF mirror of the system banks, and the $2180-$2183 port (17-bit address, +1 per access).
 *   Cartridge: the cart leaf (cart.h) in the plain maps (LoROM, HiROM, ExHiROM, ExLoROM): ROM and SRAM. Where the leaf maps nothing
 *   (no ROM byte and no SRAM window) the read is open bus, as the old CPU bus substitutes it before the leaf (cpu_state.c).
 *   I/O: $2100-$21FF (B bus), $4016/$4017, $4200-$43FF; the register devices are attached by later steps; until then such reads are open bus.
 *   Open bus: the MDR, the last value on the data bus (every read and write sets it).
 *   MEMSEL ($420D bit 0): written into the S-CPU wrapper (CoreScpu.fast).
 *   Refresh: one QM_EVENT_HALT_REFRESH per line at the refresh row's point (halt_shape_point_on_line), planned with the interrupts.
 *   Interrupts: NMI ($4200 bit 7) and the H/V IRQ ($4200 bits 4-5, HTIME, VTIME, $4211 TIMEUP) as interrupt events of the scheduler (core_board_attach_sched).
 *   PPU ($2100-$213F) through the PPU participant at the access's clock (core_scpu_access_clock: a read at its sample point from the event
 *   table, a write at its cycle's end); $4210 RDNMI and $4212 V-blank/H-blank from the event table's rows over the PPU's beam; $4201 WRIO
 *   drives the PPU's latch line.
 *
 * The board defines no timing (spec I1): every cycle's length is the timing model's bus row, charged by core_scpu (shape_bus_clocks). */
#ifndef CORE_BOARD_H
#define CORE_BOARD_H
#include <stdint.h>
#include "core_bus.h"
#include "core_scpu.h"
#include "core_ppu.h"
#include "core_events.h"
#include "cart.h"

typedef struct CoreBoard {
  uint8_t wram[0x20000];
  uint32_t wram_adr;        /* $2181-$2183: 17 bits */
  uint8_t mdr;              /* open bus */
  uint8_t memsel;           /* $420D bit 0 */
  Cart *cart;
  CoreScpu *scpu;           /* MEMSEL goes here (NULL: none attached yet) */
  CorePpu *ppu;             /* $2100-$213F and the beam flags (NULL: open bus) */
  const DevTable *ev;       /* the S-CPU event table of the S-CPU's model (sample point, beam flags) */
  uint8_t wrio;             /* $4201 */
  uint64_t rdnmi_cleared;   /* the clock of the last $4210 read that returned the flag (0 none) */
  /* interrupts (step 2b): NMITIMEN, HTIME/VTIME, and the events the board planned (a line ahead, from the PPU's line hook) */
  struct CoreSched *sched;
  uint8_t nmitimen;         /* $4200 */
  uint16_t htime, vtime;    /* $4207-$420A (9 bits) */
  struct { CoreInterruptEvent e; uint64_t rise; uint8_t busy; } nmi[2], irq[4];   /* pending events; irq rise = the $4211 flag's rise */
  CoreHaltEvent refresh[4];  /* DRAM refresh halts planned (step 3): one per line, at the refresh row's point */
  uint64_t rise[8]; unsigned nrise;   /* the flag rises planned (ring): TIMEUP at t = a rise in (timeup_cleared, t] */
  uint64_t timeup_cleared;  /* the clock the flag was last cleared ($4211 read, IRQ disabled) */
  uint64_t planned_next;    /* the start of the first line not planned yet */
  void (*tap)(void *ctx, QmKind kind, uint64_t due); void *tap_ctx;   /* optional: every interrupt event the board schedules (tests, traces); not state */
  CoreBus bus;              /* the bus the S-CPU wrapper is created on */
} CoreBoard;

/* A board with a plain cartridge of `cart_type` (CART_LOROM, CART_HIROM, CART_EXHIROM, CART_EXLOROM); the ROM bytes are copied. 0 on failure. */
int core_board_init(CoreBoard *b, int cart_type, const uint8_t *rom, uint32_t rom_size, uint32_t ram_size);
void core_board_attach_scpu(CoreBoard *b, CoreScpu *c);
void core_board_attach_ppu(CoreBoard *b, CorePpu *p);
/* The scheduler the board's events go to; plans the first two lines (needs the S-CPU and the PPU attached). NMI and the H/V IRQ are interrupt events
 * with due times from the event table (SCPU_E_NMI_SEEN; scpu_irq_seen_clock over scpu_irq_match_clock), planned a line ahead from the PPU's line hook
 * (the PPU's next_event is its next line start: the step's compare runs core_sched_service), re-planned by the writes that change them ($4200,
 * $4207-$420A, $2133). */
void core_board_attach_sched(CoreBoard *b, struct CoreSched *s);
void core_board_free(CoreBoard *b);
#endif
