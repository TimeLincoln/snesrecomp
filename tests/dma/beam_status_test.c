/* snes_beam_status_next_change against the register read model stepped clock by clock ($4210 RDNMI bit 7, $4211 TIMEUP bit 7,
 * $4212 HVBJOY bits 7, 6, 0). The model is snes_readReg on a beam synced to every clock of two fields in turn; the answer at a
 * clock must not be later than the first later clock at which the masked read differs, and for $4212 it must be that clock
 * (the other two are earlier by at most the access lead: their flags are read at the instruction's start). Normal, short
 * (1360-clock line 240), interlaced and overscan fields, the frame wrap, auto-joypad on and off, V and H/V IRQ.
 * argv[1]: the timing reference ("bsnes" or "fpga", SNESRECOMP_TIMING_REF); these bits do not depend on it, which running
 * under both shows. Real beam and register implementation; the peripheral stubs of the HDMA harness (access lead: 20 clocks). */
#define rtl_cpu_master_now harness_rtl_cpu_master_now
#define ppu_checkOverscan harness_ppu_checkOverscan
#define main hdma_harness_main
#include "hdma_timing_test.c"
#undef main
#undef ppu_checkOverscan
#undef rtl_cpu_master_now
#include <assert.h>
#include <stdlib.h>
#include <string.h>

static uint64_t s_now;
uint64_t rtl_cpu_master_now(void) { return s_now; }
/* The latch at line 225 (ppu.c): the field's overscan is SETINI's bit as the beam reaches the line. */
bool ppu_checkOverscan(Ppu *ppu) { ppu->frameOverscan = (ppu->setini & 4u) != 0; return ppu->frameOverscan; }

static Ppu s_ppu;
static Dma s_dma;
#define T0 1000u
#define SPAN (2u * 357368u + 4000u)     /* the clocks recorded */
#define QSPAN (SPAN - 9000u)            /* the clocks queried: a change is searched up to 9000 clocks past them */

static const struct { const char *name; bool interlace, overscan, joy, virq, hirq; uint16_t vt, ht; uint8_t parity; } k_cfg[] = {
  { "normal",     false, false, true,  false, false, 0,   0,   0 },
  { "short line", false, false, true,  false, false, 0,   0,   1 },
  { "interlace",  true,  false, true,  false, false, 0,   0,   1 },
  { "overscan",   false, true,  true,  false, false, 0,   0,   0 },
  { "no joypad",  false, false, false, false, false, 0,   0,   0 },
  { "v irq",      false, false, true,  true,  false, 100, 0,   0 },
  { "h+v irq",    false, false, true,  true,  true,  200, 150, 1 },
  { "v irq 240",  false, true,  true,  true,  false, 240, 0,   1 },
};

static void init(Snes *s, unsigned c) {
  memset(s, 0, sizeof *s);
  memset(&s_ppu, 0, sizeof s_ppu);
  memset(&s_dma, 0, sizeof s_dma);
  s->dma = &s_dma;
  s->ppu = &s_ppu;
  s->hdmaBeamOff = true;
  g_interp_apu_driving = 1;
  s_ppu.setini = (uint8_t)((k_cfg[c].interlace ? 1 : 0) | (k_cfg[c].overscan ? 4 : 0));
  s->autoJoyRead = k_cfg[c].joy;
  s->vIrqEnabled = k_cfg[c].virq; s->hIrqEnabled = k_cfg[c].hirq; s->vTimer = k_cfg[c].vt; s->hTimer = k_cfg[c].ht;
  s->fieldParity = k_cfg[c].parity;
  s->vPos = 3; s->hPos = 17; s->beamMasterLast = T0;
}

/* The register read 20 clocks after the instruction start `start`, without the read's side effect on the flags. */
static uint8_t model(Snes *s, uint16_t reg, uint64_t start) {
  const bool nmi = s->rdnmiPending, host = s->inNmi, irq = s->inIrq;
  s_now = start;
  const uint8_t v = snes_readReg(s, reg);
  s->rdnmiPending = nmi; s->inNmi = host; s->inIrq = irq;
  return v;
}

int main(int argc, char **argv) {
  const char *ref = argc > 1 ? argv[1] : "bsnes";
  setenv("SNESRECOMP_TIMING_REF", ref, 1);
  setenv("SNESRECOMP_HBLANK_EXACT", "1", 1);
  setenv("SNESRECOMP_HVBJOY_EXACT", "1", 1);
  setenv("SNESRECOMP_SHORT_LINE", "1", 1);
  setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
  static const uint16_t regs[3] = { 0x4210, 0x4211, 0x4212 };
  static const uint8_t masks[3][4] = { { 0x80 }, { 0x80 }, { 0x80, 0x40, 0x01, 0xc1 } };
  static const int nm[3] = { 1, 1, 4 };
  uint8_t *val[3];
  for (int r = 0; r < 3; r++) val[r] = malloc(SPAN);
  uint32_t *nxt = malloc(SPAN * sizeof *nxt);
  static Snes s;
  uint64_t checks = 0, exact = 0, early = 0, never = 0;
  for (unsigned c = 0; c < sizeof k_cfg / sizeof k_cfg[0]; c++) {
    init(&s, c);
    for (unsigned i = 0; i < SPAN; i++) {
      snes_sync_master_clock(&s, T0 + i);
      for (int r = 0; r < 3; r++) val[r][i] = model(&s, regs[r], T0 + i);
    }
    for (int r = 0; r < 3; r++) for (int m = 0; m < nm[r]; m++) {
      const uint8_t mask = masks[r][m];
      /* nxt[i]: the first j > i whose masked value differs from the one at i (SPAN: none in the record). */
      uint32_t run_end = SPAN;
      for (int64_t i = SPAN - 1; i >= 0; i--) {
        if (i < (int64_t)SPAN - 1 && (val[r][i] & mask) != (val[r][i + 1] & mask)) run_end = (uint32_t)i + 1u;
        nxt[i] = run_end;
      }
      init(&s, c);
      for (unsigned i = 0; i < QSPAN; i++) {
        const bool near = nxt[i] - i < 40u || (i && nxt[i - 1] != nxt[i]);
        if (!near && i % 61u) continue;
        snes_sync_master_clock(&s, T0 + i);
        const uint64_t t = T0 + i + 20u;       /* the read's sample clock */
        const uint64_t got = snes_beam_status_next_change(&s, t, regs[r], mask);
        checks++;
        if (nxt[i] == SPAN) {                  /* no change in the record: the answer is past it (or never) */
          if (got != UINT64_MAX && got < T0 + 20u + SPAN) {
            fprintf(stderr, "EARLY-NONE cfg=%s reg=%04x mask=%02x t=%llu got=%llu\n", k_cfg[c].name, regs[r], mask, (unsigned long long)t, (unsigned long long)got);
            return 1;
          }
          never++;
          continue;
        }
        const uint64_t want = T0 + 20u + nxt[i];
        if (got > want || got <= (regs[r] == 0x4212 ? t : T0 + i)) {
          fprintf(stderr, "BAD cfg=%s reg=%04x mask=%02x t=%llu got=%llu want=%llu (v=%d h=%d)\n", k_cfg[c].name, regs[r], mask,
                  (unsigned long long)t, (unsigned long long)got, (unsigned long long)want, s.vPos, s.hPos);
          return 1;
        }
        if (got == want) exact++;
        else {
          early++;
          if (regs[r] == 0x4212 || want - got > 41u) {
            fprintf(stderr, "EARLY cfg=%s reg=%04x mask=%02x t=%llu got=%llu want=%llu\n", k_cfg[c].name, regs[r], mask, (unsigned long long)t, (unsigned long long)got, (unsigned long long)want);
            return 1;
          }
        }
      }
    }
    printf("beam status [%s] %s: PASS\n", ref, k_cfg[c].name);
  }
  printf("beam status [%s]: %llu queries, %llu exact, %llu early by the access lead, %llu with no change in the record PASS\n", ref,
         (unsigned long long)checks, (unsigned long long)exact, (unsigned long long)early, (unsigned long long)never);
  return 0;
}
