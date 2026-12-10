/* input_rom.h: a synthetic ROM (assembled here, no game data) that reads the controllers both ways every field, for the new core's input tests
 * (tests/core/input_test.c, tests/core/run_compiled_test.c, tests/host/new_core_session_test.c).
 *
 * Reset: native mode, $4200 = $81 (NMI and the auto-joypad read on), then a loop copying $4218/$4219 to $0E/$0F (the registers during the
 * display: they hold the last auto read's result, not the pad now). The NMI handler, field k (k = $10, from 0), record at $1000 + 16k:
 *   - +10/+11: $0E/$0F, what the loop last read (field k-1's read; 0 before the first);
 *   - waits for the auto-joypad read: $4212 bit 0 set, then clear;
 *   - +0..+3: $4218, $4219, $421A, $421B (pads 1 and 2 as the auto read left them); +12: $421C (port 1's second data line: 0 with a pad);
 *   - writes $4016 = 1 and reads $4016 (+13: the latch held high: the B button now), writes $4016 = 0;
 *   - +4/+5: 16 reads of $4016 shifted in (the first read ends up in bit 15: the serial order, = $4219:$4218); +6/+7: the same of $4017;
 *   - +8: a 17th $4016 read, +9: a 17th $4017 read (a pad returns 1 after its 16 buttons; open bus in the other bits: the operand's high byte $40,
 *     so $41 and $5D);
 *   - INC $10, RTI.
 * input_rom_expect checks field k's record against the runner's input words that field and the one before ran with. */
#ifndef INPUT_ROM_H
#define INPUT_ROM_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { INPUT_ROM_SIZE = 0x10000, INPUT_ROM_NMI = 0x9000, INPUT_ROM_REC = 0x1000, INPUT_ROM_STRIDE = 16, INPUT_ROM_FIELDS = 15 };

typedef struct InputAsm { uint8_t *b; unsigned n; } InputAsm;
static void ia1(InputAsm *a, uint8_t x) { a->b[a->n++] = x; }
static void ia2(InputAsm *a, uint8_t op, uint8_t x) { ia1(a, op); ia1(a, x); }
static void ia3(InputAsm *a, uint8_t op, uint16_t x) { ia1(a, op); ia1(a, (uint8_t)x); ia1(a, (uint8_t)(x >> 8)); }
static uint16_t ia_here(const InputAsm *a) { return (uint16_t)(0x8000 + a->n); }
static void ia_br(InputAsm *a, uint8_t op, uint16_t to) { ia2(a, op, (uint8_t)(to - (ia_here(a) + 2))); }
/* 16 reads of `port` shifted into $03:$02 (ROL: the first read ends in bit 15), stored at rec+lo, rec+lo+1 (,X) */
static void ia_serial(InputAsm *a, uint16_t port, uint8_t lo) {
  ia2(a, 0x64, 0x02); ia2(a, 0x64, 0x03); ia2(a, 0xa0, 16);                       /* STZ $02 STZ $03 LDY #16 */
  const uint16_t l = ia_here(a);
  ia3(a, 0xad, port); ia1(a, 0x4a); ia2(a, 0x26, 0x02); ia2(a, 0x26, 0x03);       /* LDA port LSR ROL $02 ROL $03 */
  ia1(a, 0x88); ia_br(a, 0xd0, l);                                                 /* DEY BNE */
  ia2(a, 0xa5, 0x02); ia3(a, 0x9d, (uint16_t)(INPUT_ROM_REC + lo)); ia2(a, 0xa5, 0x03); ia3(a, 0x9d, (uint16_t)(INPUT_ROM_REC + lo + 1));
}

static uint8_t *input_rom_make(void) {
  uint8_t *rom = calloc(INPUT_ROM_SIZE, 1);
  InputAsm a = { rom, 0 };
  ia1(&a, 0x78); ia1(&a, 0x18); ia1(&a, 0xfb);                                    /* SEI CLC XCE */
  ia2(&a, 0xc2, 0x30); ia3(&a, 0xa2, 0x1fff); ia1(&a, 0x9a); ia2(&a, 0xe2, 0x30);  /* REP #$30 LDX #$1FFF TXS SEP #$30 */
  ia2(&a, 0x64, 0x10);                                                             /* STZ $10 */
  ia2(&a, 0xa9, 0x81); ia3(&a, 0x8d, 0x4200);                                     /* NMI + auto-joypad */
  { const uint16_t l = ia_here(&a); ia3(&a, 0xad, 0x4218); ia2(&a, 0x85, 0x0e); ia3(&a, 0xad, 0x4219); ia2(&a, 0x85, 0x0f); ia_br(&a, 0x80, l); }
  a.n = INPUT_ROM_NMI - 0x8000;
  ia1(&a, 0x48); ia1(&a, 0xda); ia1(&a, 0x5a); ia3(&a, 0xad, 0x4210);             /* PHA PHX PHY LDA $4210 */
  ia2(&a, 0xa5, 0x10); ia1(&a, 0x0a); ia1(&a, 0x0a); ia1(&a, 0x0a); ia1(&a, 0x0a); ia1(&a, 0xaa);          /* X = 16 * $10 */
  ia2(&a, 0xa5, 0x0e); ia3(&a, 0x9d, INPUT_ROM_REC + 10); ia2(&a, 0xa5, 0x0f); ia3(&a, 0x9d, INPUT_ROM_REC + 11);
  { const uint16_t w1 = ia_here(&a); ia3(&a, 0xad, 0x4212); ia2(&a, 0x29, 0x01); ia_br(&a, 0xf0, w1); }   /* busy set */
  { const uint16_t w2 = ia_here(&a); ia3(&a, 0xad, 0x4212); ia2(&a, 0x29, 0x01); ia_br(&a, 0xd0, w2); }   /* busy clear */
  for (unsigned i = 0; i < 4; i++) { ia3(&a, 0xad, (uint16_t)(0x4218 + i)); ia3(&a, 0x9d, (uint16_t)(INPUT_ROM_REC + i)); }
  ia3(&a, 0xad, 0x421c); ia3(&a, 0x9d, INPUT_ROM_REC + 12);
  ia2(&a, 0xa9, 0x01); ia3(&a, 0x8d, 0x4016); ia3(&a, 0xad, 0x4016); ia3(&a, 0x9d, INPUT_ROM_REC + 13); ia3(&a, 0x9c, 0x4016);   /* latch, B now, STZ */
  ia_serial(&a, 0x4016, 4); ia_serial(&a, 0x4017, 6);
  ia3(&a, 0xad, 0x4016); ia3(&a, 0x9d, INPUT_ROM_REC + 8); ia3(&a, 0xad, 0x4017); ia3(&a, 0x9d, INPUT_ROM_REC + 9);
  ia2(&a, 0xe6, 0x10); ia1(&a, 0x7a); ia1(&a, 0xfa); ia1(&a, 0x68); ia1(&a, 0x40);                          /* INC $10 PLY PLX PLA RTI */
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE INPUT TEST      ", 21);
  h[0x15] = 0x20; h[0x16] = 0; h[0x17] = 0x06; h[0x18] = 0; h[0x19] = 1; h[0x1a] = 0; h[0x1b] = 0;          /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                                                                    /* reset $8000 */
  rom[0x7fea] = (uint8_t)INPUT_ROM_NMI; rom[0x7feb] = (uint8_t)(INPUT_ROM_NMI >> 8);                         /* native NMI */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < INPUT_ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

/* the runner's 12-bit pad word (B Y Select Start Up Down Left Right A X L R from bit 0) in the serial order (bit 15 = B): what the pad shifts out */
/* the model's row scpu.pad_dpad_exclusive (the test sets it from the model under test): a pad reads opposite D-pad directions pressed together as both released */
static int input_rom_dpad_exclusive;
static uint16_t input_rom_pad(uint16_t pad) {
  if (input_rom_dpad_exclusive) { if ((pad & 0x30) == 0x30) pad &= (uint16_t)~0x30; if ((pad & 0xc0) == 0xc0) pad &= (uint16_t)~0xc0; }   /* bits 4-5 Up Down, 6-7 Left Right */
  return pad;
}
static uint16_t input_rom_serial(uint16_t pad) { uint16_t w = 0; pad = input_rom_pad(pad); for (unsigned i = 0; i < 12; i++) if (pad >> i & 1) w |= (uint16_t)(0x8000u >> i); return w; }

/* Field k's record (k from 0) in `wram` against the runner's input word `inputs` it ran with (`prev`: field k-1's, 0 for the first). Returns the
 * number of mismatching bytes; `why` (when not NULL, 160 bytes) names the first. */
static unsigned input_rom_expect(const uint8_t *wram, unsigned k, uint32_t inputs, uint32_t prev, char *why) {
  const uint16_t w1 = input_rom_serial((uint16_t)(inputs & 0xfff)), w2 = input_rom_serial((uint16_t)(inputs >> 12 & 0xfff));
  const uint16_t p1 = k ? input_rom_serial((uint16_t)(prev & 0xfff)) : 0;
  const uint8_t want[14] = { (uint8_t)w1, (uint8_t)(w1 >> 8), (uint8_t)w2, (uint8_t)(w2 >> 8), (uint8_t)w1, (uint8_t)(w1 >> 8), (uint8_t)w2, (uint8_t)(w2 >> 8),
                             0x41, 0x5d, (uint8_t)p1, (uint8_t)(p1 >> 8), 0x00, (uint8_t)(0x40 | (w1 >> 15)) };
  static const char *const names[14] = { "$4218", "$4219", "$421A", "$421B", "$4016 x16 lo", "$4016 x16 hi", "$4017 x16 lo", "$4017 x16 hi",
                                         "$4016 17th", "$4017 17th", "$4218 in the display", "$4219 in the display", "$421C", "$4016 latched" };
  const uint8_t *r = wram + INPUT_ROM_REC + INPUT_ROM_STRIDE * k;
  unsigned bad = 0;
  for (unsigned i = 0; i < 14; i++) {
    if (r[i] == want[i]) continue;
    if (!bad && why) snprintf(why, 160, "field %u %s: %02x want %02x (input %06x)", k + 1, names[i], r[i], want[i], (unsigned)inputs);
    bad++;
  }
  return bad;
}
#endif
