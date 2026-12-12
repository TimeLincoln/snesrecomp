/* core_board.h: the plain-board bus of the new timing core (designs/bus-wrapper.md): what the S-CPU wrapper (core_scpu) reads and writes
 * through its CoreBus on a cartridge without a coprocessor.
 *
 *   WRAM (128 KiB): banks $7E-$7F, the $0000-$1FFF mirror of the system banks, and the $2180-$2183 port (17-bit address, +1 per access).
 *   Cartridge: the cart leaf (cart.h) in the plain maps (LoROM, HiROM, ExHiROM, ExLoROM): ROM and SRAM. Where the leaf maps nothing
 *   (no ROM byte and no SRAM window) the read is open bus, as the old CPU bus substitutes it before the leaf (cpu_state.c).
 *   I/O: $2100-$21FF (B bus), $4016/$4017, $4200-$43FF; the register devices are attached by later steps; until then such reads are open bus.
 *   Open bus: the MDR, the last value on the data bus (every read and write sets it).
 *   MEMSEL ($420D bit 0): written into the S-CPU wrapper (CoreScpu.fast).
 *   General DMA: a $420B write schedules a QM_EVENT_HALT_DMA at the write's clock (the cut rules land it); its apply runs the channels as a nested
 *   unit (layout, length and edges from the S-CPU's general DMA shape), each byte at its own clock: A-bus to/from WRAM and the cartridge, B-bus to the
 *   PPU at that clock and the WRAM port ($2140-$217F: the APU link, step 6).
 *   HDMA: the init halt at line 0 (when enabled at its point) and the line halt (when a channel is active at its point, lines below vdisp), points from
 *   the halt rows; a line halt schedules the next line's. Channel semantics as bsnes cpu/dma.cpp; work per channel from the HDMA shape's table.
 *   Refresh: one QM_EVENT_HALT_REFRESH per line at the refresh row's point (halt_shape_point_on_line), planned with the interrupts.
 *   Interrupts: NMI ($4200 bit 7) and the H/V IRQ ($4200 bits 4-5, HTIME, VTIME, $4211 TIMEUP) as interrupt events of the scheduler (core_board_attach_sched).
 *   Controllers: two standard pads (bsnes sfc/controller/gamepad) on $4016/$4017: a $4016 write drives the latch line (bit 0; the pads take the
 *   host's buttons when it falls), a read shifts the port's next bit into bit 0 (after 16 bits: 1; with the latch high: the B button now);
 *   $4016 keeps open bus in bits 2-7, $4017 in bits 5-7 with bits 2-4 set (bsnes cpu/io.cpp). The auto-joypad read (step 5) follows the run's execution
 *   model (ShapeModel.scpu->joy): serial (bsnes v115) it latches the pads at its first edge and shifts their bits in through the pads' serial
 *   counters, edge by edge; otherwise it takes the 16 bits at its sample point and leaves each pad's counter at 16; its effects apply at the first access at or after the point (a
 *   register read, a $4016/$4017 access, a $4200 write, the next frame's plan, or a host input change). The host's buttons: core_board_set_pads.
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
#include "snes/joypad.h"   /* PortSet */

struct CoreBoard;
/* WRAM write notification (designs/core-capture.md §3.3, G1): every path that writes a WRAM byte (a CPU store through the bus, a CPU write to
 * the $2180 port, general DMA A->B to $2180 and B->A into WRAM, HDMA both ways) tests the byte's bit in `bits` (one bit per WRAM byte) and
 * calls `fn` when it is set, after the byte is written; a state load calls it once with off = CORE_WRAM_ALL. kind: CORE_WK_*; src: the
 * A-bus address a DMA/HDMA byte came from (A->B), the B-bus register ($21xx) it was read from (B->A), 0 for the CPU (the writer is the
 * S-CPU's last_pc24). One load and one test per write when nothing is watched (the bitmap is all zero). */
enum { CORE_WK_NONE = 0, CORE_WK_CPU, CORE_WK_CPU_PORT, CORE_WK_DMA_PORT, CORE_WK_DMA_A, CORE_WK_HDMA_PORT, CORE_WK_HDMA_A, CORE_WK_LOAD, CORE_WK_COUNT };
#define CORE_WRAM_ALL 0xffffffffu
typedef void CoreWramNotify(void *ctx, uint32_t off, unsigned kind, uint32_t src);
/* A general DMA ($420B) as a halt of the S-CPU (spec 3.4, 4.7): its apply publishes the DMA as a nested unit through the segment driver, so a
 * refresh (or HDMA) due inside cuts it at the DMA shape's landing edges; its length is known after that (the stretch). */
typedef struct CoreDmaHalt { CoreHaltEvent h; struct CoreBoard *b; uint64_t len, inner; uint8_t channels, applied, cut; } CoreDmaHalt;   /* cut: an HDMA's, the general-DMA channels it cleared (D12) */   /* inner: the refreshes inside it */   /* HDMA: channels = 0 init, 1 line; before it is applied its length is predicted (the S-CPU's access clock asks it placed at its edge) */

struct CoreApu;
struct CoreSa1;
typedef struct CoreRefreshHalt { CoreHaltEvent h; struct CoreBoard *b; } CoreRefreshHalt;   /* the event first: a QmEvent * is one */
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
  uint8_t dma[8][16];        /* $4300-$437F: per channel DMAP, BBAD, A1T (3), DAS (2), A2A (2), NLTR, unused $xB-$xF (read back) */
  struct {                   /* the math unit (bsnes cpu/io.cpp $4202-$4206, timing.cpp aluEdge): run lazily up to the access that reads or writes it */
    uint8_t wrmpya, wrmpyb, wrdivb, op;   /* op: 0 none, 1 multiply, 2 divide */
    uint16_t wrdiva, rddiv, rdmpy;
    uint32_t shift;
    uint64_t start_cycle, start_clock; unsigned done;   /* the starting write's cycle and clock; steps applied */
  } alu;
  uint16_t joy_read[4];      /* what this frame's auto-joypad read shifts in: the devices' lines at its sample point (the execution model's ShapeModel.scpu->joy.sample) */
  uint16_t joy_reg[4];       /* $4218-$421F as of the last read's end (a serial read: as its edges so far left them) */
  uint64_t joy_start, joy_vbl;   /* this frame's auto-joypad read start (shape_autojoy_start of the execution model's ShapeModel.scpu->joy) and its V-blank line's start; 0 none planned */
  uint8_t joy_en;            /* 1: the read at joy_start runs ($4200 bit 0 as of joy_start), 2: not yet decided */
  uint8_t joy_taken;         /* the running read's progress: it has taken the pads (its sample point is past); a serial read (ShapeAutoJoy.serial): the edges run */
  PortSet ports;             /* the controller ports' devices (joypad.c, dev_port.h): the latch line, per port the shift counter and the buttons, the WRIO byte; the setup (device kinds) is the run's input (core_board_set_ports) */
  struct CoreApu *apu;       /* $2140-$217F: the APU's ports on its link (NULL: open bus) */
  struct CoreSa1 *sa1;       /* the SA-1 board (CART_SA1): its registers, I-RAM, BW-RAM and ROM through the SA-1 participant (NULL: a plain board) */
  struct CoreGsu *gsu;       /* the Super FX board (CART_SUPERFX): its registers, Game Pak RAM and ROM through the GSU participant (NULL: not that board) */
  struct CoreCx4 *cx4;       /* the Cx4 board (CART_CX4): its data RAM, IO and ROM through the Cx4 participant (NULL: not that board) */
  struct CoreDsp1 *dsp1;     /* the DSP-1 board (CART_DSP1, CART_DSP1_HIROM): its data and status register window through the DSP-1 participant (NULL: not that board) */
  struct CoreSdd1 *sdd1;     /* the S-DD1 board (CART_SDD1): its register window, the snoop of the DMA channel registers and the decompressed stream through the S-DD1 wrapper (NULL: not that board) */
  struct CoreMsu1 *msu1;     /* the MSU-1 (any board whose .msu data file exists): its registers $2000-$2007 through the MSU-1 participant (NULL: no chip) */
  uint64_t bus_at;           /* a DMA byte's A-bus clock while it is made (0: the S-CPU's access clock) */
  uint8_t chip_irq;          /* the SA-1's S-CPU IRQ line as the S-CPU last consumed it (ORed with the H/V IRQ) */
  uint8_t hdmaen;            /* $420C */
  uint8_t hdma_done, hdma_xfer;   /* per channel: bsnes hdmaCompleted, hdmaDoTransfer */
  uint64_t hdma_reset_at;    /* the line-0 init point of a frame with HDMA disabled there: its reset (bsnes hdmaReset) is applied when next consulted; 0 none */
  CoreDmaHalt dma_ev;        /* the general DMA pending or running */
  CoreDmaHalt hdma_init_ev, hdma_line_ev[2];   /* two line halts: a line halt plans the next one while it is being applied */
  struct BoardDmaUnit *dma_run;   /* the general DMA running (an HDMA inside it is charged by its nested rule) */
  /* the DMA family's rules between requests (DmaFamily of the execution model's DMA rule set; designs/dma-cut-merge.md) */
  uint8_t dma_counter;       /* the DMA counter's carried value (counted clocks of the last DMA-family halt, mod 24): bsnes counter.dma (carried_counter) */
  uint8_t dma_stale;         /* a DMA-family request was withdrawn after its acceptance (stale_accept): the next request lands with no acceptance cycle */
  uint8_t dma_held;          /* same_edge.shared_delay: the general DMA waits behind the pending HDMA request (one request per call); not in the scheduler */
  uint8_t dma_group;         /* a joined halt is running: the general DMA's channels (dma_ev) are enabled while its HDMA member runs */
  CoreRefreshHalt refresh[4];  /* DRAM refresh halts planned (step 3): one per line, at the refresh row's point; applying one plans the next line */
  uint64_t rise[8]; unsigned nrise;   /* the flag rises planned (ring): TIMEUP at t = a rise in (timeup_cleared, t] */
  uint64_t timeup_cleared;  /* the clock the flag was last cleared ($4211 read, IRQ disabled) */
  uint64_t planned_next;    /* the start of the first line not planned yet */
  void (*tap)(void *ctx, QmKind kind, uint64_t due); void *tap_ctx;   /* optional: every interrupt event the board schedules (tests, traces); not state */
  CoreBus bus;              /* the bus the S-CPU wrapper is created on */
  uint8_t dry;              /* a prediction is running (a halt's apply under a snapshot): no bus effects */
  const uint8_t *wbits;     /* WRAM bytes watched (0x20000 bits; never NULL: a zero bitmap when nothing is) */
  CoreWramNotify *wfn; void *wctx;
  struct CoreBoard *snap;   /* the snapshot buffer of predictions (allocated on first use) */
} CoreBoard;

/* A board with a cartridge of `cart_type`: a plain map (CART_LOROM, CART_HIROM, CART_EXHIROM, CART_EXLOROM) or the SA-1 (CART_SA1: the cart leaf
 * creates the SA-1; attach its participant with core_board_attach_sa1); the ROM bytes are copied. 0 on failure. */
int core_board_init(CoreBoard *b, int cart_type, const uint8_t *rom, uint32_t rom_size, uint32_t ram_size);
void core_board_attach_scpu(CoreBoard *b, CoreScpu *c);
void core_board_attach_ppu(CoreBoard *b, CorePpu *p);
/* The scheduler the board's events go to; plans the first two lines (needs the S-CPU and the PPU attached). NMI and the H/V IRQ are interrupt events
 * with due times from the event table (the NMI: the execution model's ShapeModel.scpu->nmi_seen; scpu_irq_seen_clock over scpu_irq_match_clock), planned a line ahead from the PPU's line hook
 * (the PPU's next_event is its next line start: the step's compare runs core_sched_service), re-planned by the writes that change them ($4200,
 * $4207-$420A, $2133). */
void core_board_attach_apu(CoreBoard *b, struct CoreApu *a);
void core_board_attach_sched(CoreBoard *b, struct CoreSched *s);
/* The host's controllers as of clock t (the S-CPU's clock now, between its steps): `word[p]` the buttons of the pad on port p+1 in the serial
 * order (bit 15 = B, Y, Select, Start, Up, Down, Left, Right, A, X, L, bit 4 = R). A read or latch already due by t takes the buttons as they
 * were; later ones take these. */
void core_board_set_pads(CoreBoard *b, const uint16_t word[2], uint64_t t);
/* The run's port setup (a run input, not guest state): none[p] != 0 leaves port p+1 with no device (the empty-port device: its data line reads 0). Default: a pad on both. */
void core_board_set_ports(CoreBoard *b, unsigned none1, unsigned none2);
/* The SA-1 participant (core_sa1.h) of a CART_SA1 board: the S-CPU's accesses to its space go to it at their clock; its IRQ line is ORed into
 * the S-CPU's. */
void core_board_attach_sa1(CoreBoard *b, struct CoreSa1 *w);
/* The GSU participant (core_gsu.h) of a CART_SUPERFX board: the same seam as the SA-1's. */
void core_board_attach_gsu(CoreBoard *b, struct CoreGsu *w);
/* The Cx4 participant (core_cx4.h) of a CART_CX4 board: the same seam. */
void core_board_attach_cx4(CoreBoard *b, struct CoreCx4 *w);
/* The DSP-1 participant (core_dsp1.h) of a CART_DSP1 board: its register window; no line to the S-CPU. */
void core_board_attach_dsp1(CoreBoard *b, struct CoreDsp1 *w);
/* The S-DD1 wrapper (core_sdd1.h) of a CART_SDD1 board: no line to the S-CPU, no timeline. */
void core_board_attach_sdd1(CoreBoard *b, struct CoreSdd1 *w);
/* The MSU-1 participant (core_msu1.h): its register window $2000-$2007 of banks $00-$3F / $80-$BF on any board; no line to the S-CPU. */
void core_board_attach_msu1(CoreBoard *b, struct CoreMsu1 *w);
void core_board_free(CoreBoard *b);
/* Watch WRAM writes (above): bits NULL = none. Not state (a load keeps it). */
void core_board_watch_wram(CoreBoard *b, const uint8_t *bits, CoreWramNotify *fn, void *ctx);
#endif
