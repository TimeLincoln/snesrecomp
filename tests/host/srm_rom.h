/* srm_rom.h: a synthetic LoROM (assembled here, no game data) with 2 KiB of battery RAM, for the battery-file test of the new core's session
 * (tests/host/new_core_session_test.c). The writer ROM stores X ^ $A5 at $70:0000+X for X = 0..255, the reader ROM copies $70:0000+X to
 * $7E:0100+X (WRAM) for X = 0..255; both then loop. */
#ifndef SRM_ROM_H
#define SRM_ROM_H
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { SRM_ROM_SIZE = 0x10000, SRM_RAM_SIZE = 2048 };

static uint8_t *srm_rom_make(int reader) {
  uint8_t *rom = calloc(SRM_ROM_SIZE, 1);
  unsigned n = 0;
#define B(...) do { const uint8_t v_[] = { __VA_ARGS__ }; memcpy(rom + n, v_, sizeof v_); n += sizeof v_; } while (0)
  B(0x78, 0x18, 0xfb, 0xe2, 0x30, 0xa2, 0x00);                 /* SEI CLC XCE SEP #$30 LDX #0 */
  if (reader) B(0xbf, 0x00, 0x00, 0x70, 0x9f, 0x00, 0x01, 0x7e);   /* LDA $700000,X STA $7E0100,X */
  else B(0x8a, 0x49, 0xa5, 0x9f, 0x00, 0x00, 0x70);             /* TXA EOR #$A5 STA $700000,X */
  B(0xe8, 0xd0, reader ? 0xf5 : 0xf6, 0x80, 0xfe);              /* INX BNE loop; BRA here */
#undef B
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE SRM TEST        ", 21);
  h[0x15] = 0x20; h[0x16] = 0x02; h[0x17] = 0x06; h[0x18] = 0x01; h[0x19] = 1; h[0x1a] = 0; h[0x1b] = 0;   /* LoROM, battery, 64 KiB, 2 KiB RAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < SRM_ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}
#endif
