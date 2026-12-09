/* MSU-1 shape table (runner/src/snes/shapes/msu1_timing.c) against msu1.c: with synthetic data and track files the busy bits stay
 * clear through seek, data read, track select and play; every write takes effect at once; the audio source rate is 44100. */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "snes/msu1.h"
#include "shapes/msu1_timing.h"

void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
double RtlAudioOutputRate(void) { return 48000.0; }
static int g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "bsnes";
  const DevRef ref = !strcmp(name, "fpga") ? DEV_REF_FPGA : DEV_REF_BSNES;
  setenv("SNESRECOMP_TIMING_REF", name, 1);
  char dir[256];
  snprintf(dir, sizeof dir, "%s/msu1shapeXXXXXX", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
  CHECK(mkdtemp(dir));
  char p[300];
  snprintf(p, sizeof p, "%s/synth.msu", dir);
  FILE *f = fopen(p, "wb"); CHECK(f);
  for (int i = 0; i < 64; i++) fputc(i ^ 0x5a, f);
  fclose(f);
  snprintf(p, sizeof p, "%s/synth-1.pcm", dir);
  f = fopen(p, "wb"); CHECK(f);
  fwrite("MSU1\0\0\0\0", 1, 8, f);
  for (int i = 0; i < 4096; i++) fputc((i * 7) & 0xff, f);
  fclose(f);
  snprintf(p, sizeof p, "%s/synth.sfc", dir);
  msu1_set_rom_path(p);
  CHECK(msu1_enabled());
  const DevTable *t = msu1_event_table(ref);
  msu1_write(0x2000, 8); msu1_write(0x2001, 0); msu1_write(0x2002, 0); msu1_write(0x2003, 0);   /* seek to 8 */
  CHECK(!(msu1_read(0x2000) & 0xc0));
  CHECK(msu1_read(0x2001) == (uint8_t)(8 ^ 0x5a) && msu1_read(0x2001) == (uint8_t)(9 ^ 0x5a));
  msu1_write(0x2004, 1); msu1_write(0x2005, 0);
  CHECK(!(msu1_read(0x2000) & 0xc8));          /* no busy, no error: the track is open at the write */
  msu1_write(0x2007, 1);
  CHECK((msu1_read(0x2000) & 0x10) && !(msu1_read(0x2000) & 0xc0));
  CHECK(dev_entry(t, MSU1_E_DATA_BUSY)->length == 0 && dev_entry(t, MSU1_E_AUDIO_BUSY)->length == 0);
  CHECK(dev_entry(t, MSU1_E_AUDIO_RATE)->length == 44100 && dev_entry(t, MSU1_E_PLAY)->due == 0);
  snprintf(p, sizeof p, "%s/synth.msu", dir); remove(p);
  snprintf(p, sizeof p, "%s/synth-1.pcm", dir); remove(p);
  rmdir(dir);
  const QmShapeTable *q = msu1_event_shapes(ref);
  CHECK(q->count == MSU1_E_COUNT && msu1_event_shapes(DEV_REF_BSNES)->hash == msu1_event_shapes(DEV_REF_FPGA)->hash);
  printf("msu1 hash %016llx\n", (unsigned long long)q->hash);
  CHECK(q->hash == 0xf9694c2f75cb90d3ull);   /* pinned */
  printf("msu1 timing [%s]: %d checks PASS\n", name, g_checks);
  return 0;
}
