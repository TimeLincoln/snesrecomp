/* core_board.h: the plain-board bus of the new timing core (designs/bus-wrapper.md): what the S-CPU wrapper (core_scpu) reads and writes
 * through its CoreBus on a cartridge without a coprocessor.
 *
 *   WRAM (128 KiB): banks $7E-$7F, the $0000-$1FFF mirror of the system banks, and the $2180-$2183 port (17-bit address, +1 per access).
 *   Cartridge: the cart leaf (cart.h) in the plain maps (LoROM, HiROM, ExHiROM, ExLoROM): ROM and SRAM. Where the leaf maps nothing
 *   (no ROM byte and no SRAM window) the read is open bus, as the old CPU bus substitutes it before the leaf (cpu_state.c).
 *   I/O: $2100-$21FF (B bus), $4016/$4017, $4200-$43FF; the register devices are attached by later steps; until then such reads are open bus.
 *   Open bus: the MDR, the last value on the data bus (every read and write sets it).
 *   MEMSEL ($420D bit 0): written into the S-CPU wrapper (CoreScpu.fast).
 *
 * The board defines no timing (spec I1): every cycle's length is the timing model's bus row, charged by core_scpu (shape_bus_clocks). */
#ifndef CORE_BOARD_H
#define CORE_BOARD_H
#include <stdint.h>
#include "core_bus.h"
#include "core_scpu.h"
#include "cart.h"

typedef struct CoreBoard {
  uint8_t wram[0x20000];
  uint32_t wram_adr;        /* $2181-$2183: 17 bits */
  uint8_t mdr;              /* open bus */
  uint8_t memsel;           /* $420D bit 0 */
  Cart *cart;
  CoreScpu *scpu;           /* MEMSEL goes here (NULL: none attached yet) */
  CoreBus bus;              /* the bus the S-CPU wrapper is created on */
} CoreBoard;

/* A board with a plain cartridge of `cart_type` (CART_LOROM, CART_HIROM, CART_EXHIROM, CART_EXLOROM); the ROM bytes are copied. 0 on failure. */
int core_board_init(CoreBoard *b, int cart_type, const uint8_t *rom, uint32_t rom_size, uint32_t ram_size);
void core_board_attach_scpu(CoreBoard *b, CoreScpu *c);
void core_board_free(CoreBoard *b);
#endif
