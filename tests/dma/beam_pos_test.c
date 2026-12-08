/* The beam position at a master clock, far from the last sync: the jumps by whole fields and runs of lines must land exactly where
 * the line-by-line walk lands, for both parities, with and without the short line, interlaced or not, either side of the sync, and
 * every refresh point derived from it. argv[1]: "on" or "off" (the short line rule). */
#define main hdma_harness_main
#include "hdma_timing_test.c"
#undef main
#include <assert.h>

void snes_beam_pos_set_walk(int on);
void snes_beam_pos_probe(const Snes *snes, uint64_t at, int64_t *h_out, int *v_out, bool *parity_out);

static Ppu s_ppu;
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static uint64_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng; }

int main(int argc, char **argv) {
  const bool on = argc > 1 && strcmp(argv[1], "on") == 0;
  setenv("SNESRECOMP_SHORT_LINE", on ? "1" : "0", 1);
  Snes s = {0};
  Dma dma = {0};
  s.dma = &dma;
  s.ppu = &s_ppu;
  s.hdmaBeamOff = true;
  unsigned long checked = 0;
  for (int it = 0; it < 200000; it++) {
    s.vPos = (uint16_t)(rnd() % 262);
    s.fieldParity = rnd() & 1;
    s_ppu.setini = (rnd() % 4) == 0 ? 1 : 0;   /* interlaced: no short line */
    const uint32_t len = snes_line_clocks(&s, s.vPos, s.fieldParity);
    s.hPos = (uint16_t)(rnd() % len);
    s.beamMasterLast = 1000000u + rnd() % 5000000u;
    uint64_t span;
    switch (rnd() % 5) {
      case 0: span = rnd() % 3000; break;
      case 1: span = rnd() % 400000; break;
      case 2: span = rnd() % 5000000; break;
      case 3: span = 357000 + rnd() % 2000; break;          /* around a field */
      default: span = rnd() % 60000000; break;
    }
    const bool back = (rnd() & 3) == 0;
    uint64_t at = back ? s.beamMasterLast - (span % s.beamMasterLast) : s.beamMasterLast + span;
    if (rnd() & 1) at = s.beamMasterLast + (rnd() % 8) * 357368u + (rnd() % 16) - 8u;   /* near field boundaries */
    int64_t h0, h1; int v0, v1; bool p0, p1;
    snes_beam_pos_set_walk(1);
    snes_beam_pos_probe(&s, at, &h0, &v0, &p0);
    const uint64_t r0 = snes_next_refresh(&s, at);
    snes_beam_pos_set_walk(0);
    snes_beam_pos_probe(&s, at, &h1, &v1, &p1);
    const uint64_t r1 = snes_next_refresh(&s, at);
    if (h0 != h1 || v0 != v1 || p0 != p1 || r0 != r1) {
      fprintf(stderr, "FAIL v=%u h=%u par=%d last=%llu at=%llu: walk %lld,%d,%d fast %lld,%d,%d refresh %llu/%llu\n", s.vPos, s.hPos,
              s.fieldParity, (unsigned long long)s.beamMasterLast, (unsigned long long)at, (long long)h0, v0, p0, (long long)h1, v1, p1,
              (unsigned long long)r0, (unsigned long long)r1);
      return 1;
    }
    /* a run of nearby queries answered from the kept line, against a fresh answer for each */
    uint64_t q = at;
    for (int k = 0; k < 12; k++) {
      q += rnd() % (k & 1 ? 3000 : 90);
      snes_beam_pos_set_walk(0);
      (void)snes_next_refresh(&s, q - (rnd() % 3));   /* may seed the kept line */
      const uint64_t kept = snes_next_refresh(&s, q);
      snes_beam_pos_set_walk(1);
      const uint64_t fresh = snes_next_refresh(&s, q);
      if (kept != fresh) { fprintf(stderr, "FAIL kept line: q=%llu kept %llu fresh %llu\n", (unsigned long long)q, (unsigned long long)kept, (unsigned long long)fresh); return 1; }
    }
    checked++;
  }
  printf("beam_pos_test %s: ok (%lu positions)\n", on ? "short line" : "no short line", checked);
  return 0;
}
