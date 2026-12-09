/* tone_rom.h: a synthetic ROM (assembled here, no game data) that plays a known tone through the S-DSP, for the new core's sound tests
 * (tests/core/audio_test.c, tests/host/new_core_session_test.c).
 *
 * The S-CPU uploads an SPC700 program to $0200 through the IPL ROM's port protocol ($2140-$2143: wait for $AA/$BB, the $CC kick, one byte per
 * index, then the jump) and idles. The SPC700 program sets up the S-DSP and keys voice 0 on: sample directory at $0300, source 0 a BRR loop at
 * $0400 (one block of +7 nibbles, one of -8, range 8: a square wave of 32 samples), pitch $1000 (one source sample per output sample, so
 * 32040 / 32 = 1001.25 Hz), GAIN direct $7F (no envelope rate, so the output does not depend on the DSP's global counter), voice and main
 * volume $7F, echo off (FLG $20, EON 0, echo volume 0), then loops.
 *
 * tone_reference: the same SPC700 program uploaded the same way into a standalone APU leaf (apu.h: apu_init, apu_reset, apu_writePortNow,
 * apu_runCycles), its output samples collected: the leaf's own reference. */
#ifndef TONE_ROM_H
#define TONE_ROM_H
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "snes/apu.h"
#include "snes/dsp.h"

enum { TONE_ROM_SIZE = 0x10000, TONE_DATA = 0x9000, TONE_SPC_AT = 0x0200, TONE_PERIOD = 32 };

typedef struct ToneAsm { uint8_t *b; unsigned n; } ToneAsm;
static void ta1(ToneAsm *a, uint8_t x) { a->b[a->n++] = x; }
static void ta2(ToneAsm *a, uint8_t op, uint8_t x) { ta1(a, op); ta1(a, x); }
static void ta3(ToneAsm *a, uint8_t op, uint16_t x) { ta1(a, op); ta1(a, (uint8_t)x); ta1(a, (uint8_t)(x >> 8)); }
static uint16_t ta_here(const ToneAsm *a, uint16_t org) { return (uint16_t)(org + a->n); }
static void ta_br(ToneAsm *a, uint16_t org, uint8_t op, uint16_t to) { ta2(a, op, (uint8_t)(to - (ta_here(a, org) + 2))); }

/* the SPC700 program and its data, as uploaded to $0200; returns the length */
static unsigned tone_spc(uint8_t *out) {
  ToneAsm a = { out, 0 };
  static const uint8_t regs[][2] = {
    { 0x6c, 0x20 },   /* FLG: no reset, no mute, echo writes off */
    { 0x5d, 0x03 },   /* DIR: $0300 */
    { 0x00, 0x7f }, { 0x01, 0x7f },   /* V0VOL L/R */
    { 0x02, 0x00 }, { 0x03, 0x10 },   /* V0PITCH $1000 */
    { 0x04, 0x00 },   /* V0SRCN 0 */
    { 0x05, 0x00 }, { 0x07, 0x7f },   /* ADSR off, GAIN direct $7F */
    { 0x0c, 0x7f }, { 0x1c, 0x7f },   /* MVOL L/R */
    { 0x2c, 0x00 }, { 0x3c, 0x00 }, { 0x0d, 0x00 }, { 0x4d, 0x00 }, { 0x3d, 0x00 }, { 0x2d, 0x00 },   /* EVOL, EFB, EON, NON, PMON */
    { 0x5c, 0x00 },   /* KOF */
    { 0x4c, 0x01 },   /* KON voice 0 */
  };
  for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; i++) { ta1(&a, 0x8f); ta1(&a, regs[i][0]); ta1(&a, 0xf2); ta1(&a, 0x8f); ta1(&a, regs[i][1]); ta1(&a, 0xf3); }   /* MOV $F2,#r  MOV $F3,#v */
  { const uint16_t l = ta_here(&a, TONE_SPC_AT); ta_br(&a, TONE_SPC_AT, 0x2f, l); }   /* BRA * */
  /* the directory at $0300, the BRR at $0400 (zero-filled between) */
  a.n = 0x0300 - TONE_SPC_AT;
  ta1(&a, 0x00); ta1(&a, 0x04); ta1(&a, 0x00); ta1(&a, 0x04);
  a.n = 0x0400 - TONE_SPC_AT;
  ta1(&a, 0x80); for (unsigned i = 0; i < 8; i++) ta1(&a, 0x77);   /* range 8, filter 0: +7 << 8 >> 1 (no clipping at full volume) */
  ta1(&a, 0x83); for (unsigned i = 0; i < 8; i++) ta1(&a, 0x88);   /* -8, loop + end */
  return a.n;
}

static uint8_t *tone_rom_make(void) {
  uint8_t *rom = calloc(TONE_ROM_SIZE, 1);
  uint8_t spc[0x400]; const unsigned len = tone_spc(spc);
  memcpy(rom + (TONE_DATA - 0x8000), spc, len);
  ToneAsm a = { rom, 0 };
  const uint16_t org = 0x8000;
  ta1(&a, 0x78); ta1(&a, 0x18); ta1(&a, 0xfb);                              /* SEI CLC XCE */
  ta2(&a, 0xc2, 0x10); ta2(&a, 0xe2, 0x20);                                 /* REP #$10 (X 16-bit) SEP #$20 */
  { const uint16_t w = ta_here(&a, org); ta3(&a, 0xae, 0x2140); ta3(&a, 0xe0, 0xbbaa); ta_br(&a, org, 0xd0, w); }   /* LDX $2140 CPX #$BBAA BNE */
  ta3(&a, 0xa2, TONE_SPC_AT); ta3(&a, 0x8e, 0x2142);                         /* LDX #$0200 STX $2142 */
  ta2(&a, 0xa9, 0x01); ta3(&a, 0x8d, 0x2141); ta2(&a, 0xa9, 0xcc); ta3(&a, 0x8d, 0x2140);   /* $2141 = 1, $2140 = $CC */
  { const uint16_t w = ta_here(&a, org); ta3(&a, 0xcd, 0x2140); ta_br(&a, org, 0xd0, w); }  /* CMP $2140 BNE */
  ta3(&a, 0xa2, 0x0000);                                                    /* LDX #0 */
  const uint16_t loop = ta_here(&a, org);
  ta3(&a, 0xbd, TONE_DATA); ta3(&a, 0x8d, 0x2141); ta1(&a, 0x8a); ta3(&a, 0x8d, 0x2140);   /* LDA data,X STA $2141 TXA STA $2140 */
  { const uint16_t w = ta_here(&a, org); ta3(&a, 0xcd, 0x2140); ta_br(&a, org, 0xd0, w); }  /* CMP $2140 BNE */
  ta1(&a, 0xe8); ta3(&a, 0xe0, (uint16_t)len); ta_br(&a, org, 0xd0, loop);  /* INX CPX #len BNE loop */
  ta3(&a, 0xa2, TONE_SPC_AT); ta3(&a, 0x8e, 0x2142); ta3(&a, 0x9c, 0x2141); /* LDX #$0200 STX $2142 STZ $2141 */
  ta1(&a, 0x1a); ta1(&a, 0x1a); ta3(&a, 0x8d, 0x2140);                      /* INC INC STA $2140: the jump */
  { const uint16_t l = ta_here(&a, org); ta_br(&a, org, 0x80, l); }         /* BRA * */
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE TONE TEST       ", 21);
  h[0x15] = 0x20; h[0x16] = 0; h[0x17] = 0x06; h[0x18] = 0; h[0x19] = 1; h[0x1a] = 0; h[0x1b] = 0;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < TONE_ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

/* Move the samples queued in `d` to out (interleaved L R) from *n, at most cap pairs; returns the pairs taken. */
static unsigned tone_drain(Dsp *d, int16_t *out, unsigned *n, unsigned cap) {
  const uint32_t have = dsp_available(d);
  unsigned took = 0;
  for (; took < have && *n < cap; took++, (*n)++) dsp_peek(d, took, &out[2 * *n], &out[2 * *n + 1]);
  dsp_advance(d, have);
  return took;
}

/* the reference: the program uploaded into a standalone APU leaf through the IPL by direct port writes, run until `want` sample pairs (or
 * fewer, on a stall: the count is returned) */
static int tone_wait(Apu *a, unsigned port, uint8_t v) { for (unsigned i = 0; i < 200000; i++) { if (a->outPorts[port] == v) return 1; apu_runCycles(a, 16); } return 0; }
static unsigned tone_reference(int16_t *out, unsigned want) {
  uint8_t spc[0x400]; const unsigned len = tone_spc(spc);
  Apu *a = apu_init();
  unsigned n = 0;
  if (!a) return 0;
  apu_reset(a);
  int ok = tone_wait(a, 0, 0xaa) && tone_wait(a, 1, 0xbb);
  if (ok) { apu_writePortNow(a, 2, (uint8_t)TONE_SPC_AT); apu_writePortNow(a, 3, TONE_SPC_AT >> 8); apu_writePortNow(a, 1, 1); apu_writePortNow(a, 0, 0xcc); ok = tone_wait(a, 0, 0xcc); }
  for (unsigned i = 0; ok && i < len; i++) { apu_writePortNow(a, 1, spc[i]); apu_writePortNow(a, 0, (uint8_t)i); ok = tone_wait(a, 0, (uint8_t)i); }
  if (ok) {
    apu_writePortNow(a, 2, (uint8_t)TONE_SPC_AT); apu_writePortNow(a, 3, TONE_SPC_AT >> 8); apu_writePortNow(a, 1, 0); apu_writePortNow(a, 0, (uint8_t)(len + 1));
    dsp_advance(a->dsp, dsp_available(a->dsp));   /* the samples so far: silence before the program */
    for (unsigned k = 0; n < want && k < 100000; k++) { apu_runCycles(a, 1024); tone_drain(a->dsp, out, &n, want); }
  }
  apu_free(a);
  return n;
}
/* the first sample pair that is not silent, or `n` */
static unsigned tone_first_sound(const int16_t *s, unsigned n) { unsigned i = 0; while (i < n && !s[2 * i] && !s[2 * i + 1]) i++; return i; }
#endif
