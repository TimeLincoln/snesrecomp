/* The host's controllers on the new core (core_run_set_input -> core_board_set_pads): input_rom.h's synthetic ROM reads both pads every field by
 * the auto-joypad read ($4212 busy, $4218-$421C), by manual serial reads ($4016 latch, 16 reads of $4016 and $4017, a 17th, the latch held high)
 * and reads $4218/$4219 during the display. A session sets a different input word before each field. Checks, bsnes, fpga and mesence:
 *   1. every field's record equals what the word it ran with gives (the registers during the display: the previous field's read);
 *   2. a run without input reads 0 everywhere and its hashes equal a session that sets input 0 each field;
 *   3. the input changes the run: the WRAM hash differs from the run without input. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_run.h"
#include "input_rom.h"
#include "snes/shape_model.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { N = 12 };
/* the runner's words per field: pad 1 in bits 0-11, pad 2 in bits 12-23 (B Y Select Start Up Down Left Right A X L R) */
static const uint32_t k_inputs[N] = { 0x000000, 0x008008, 0x001180, 0x0c0c03, 0x000fff, 0xfff000, 0x000010, 0x020020,
                                      0x040040, 0x080080, 0x100100, 0x200200 };

static void run_session(const char *model, const uint8_t *rom, const uint32_t *inputs, CoreRunResult *r) {
  CoreRunOpts o = { .frames = N, .log_head = 4, .model = model };
  CoreRunSession *s = core_run_open(rom, INPUT_ROM_SIZE, &o, NULL, r);
  CHECK(s != NULL);
  if (!s) return;
  for (unsigned f = 0; f < N; f++) { core_run_set_input(s, inputs[f]); CHECK(core_run_field(s) == 1); }
  core_run_close(s);
}

static void test_model(const char *model, const uint8_t *rom) {
  input_rom_dpad_exclusive = shape_model_scpu(shape_model_find(model))->pad_dpad_exclusive;   /* the model's row */
  CoreRunResult *ri = calloc(1, sizeof *ri), *r0 = calloc(1, sizeof *r0), *rz = calloc(1, sizeof *rz);
  /* 1. the records */
  run_session(model, rom, k_inputs, ri);
  CHECK(ri->ok && ri->frames == N);
  CHECK(ri->wram[0x10] >= N - 1);
  unsigned bad = 0;
  for (unsigned k = 0; k + 1 < N; k++) {   /* the last field's NMI may not have finished its record */
    char why[160] = "";
    const unsigned b = input_rom_expect(ri->wram, k, k_inputs[k], k ? k_inputs[k - 1] : 0, why);
    if (b && !bad) fprintf(stderr, "  [%s] %s\n", model, why);
    bad += b;
  }
  CHECK(bad == 0);
  /* 2. no input: zeros, and the same run as input 0 set each field */
  CoreRunOpts o = { .frames = N, .log_head = 4, .model = model };
  CHECK(core_run_rom(rom, INPUT_ROM_SIZE, &o, r0) == 1 && r0->ok);
  static const uint32_t zeros[N];
  run_session(model, rom, zeros, rz);
  for (unsigned k = 0; k + 1 < N; k++) CHECK(input_rom_expect(r0->wram, k, 0, 0, NULL) == 0);
  CHECK(rz->frame_hash == r0->frame_hash && rz->log_hash == r0->log_hash && rz->clock == r0->clock && rz->steps == r0->steps);
  /* 3. the input reached the guest */
  CHECK(ri->wram_hash != r0->wram_hash);
  /* 4. a port set to none (CoreRunOpts.port; DEV-01): its registers and serial reads are 0 whatever the pad word, the pad on the other port is as in run 1 */
  {
    CoreRunOpts on = { .frames = N, .log_head = 4, .model = model, .port = { "pad", "none" } };
    CoreRunResult *rn = calloc(1, sizeof *rn);
    CoreRunSession *s = core_run_open(rom, INPUT_ROM_SIZE, &on, NULL, rn);
    CHECK(s != NULL);
    if (s) {
      for (unsigned f = 0; f < N; f++) { core_run_set_input(s, k_inputs[f]); CHECK(core_run_field(s) == 1); }
      core_run_close(s);
      unsigned nb = 0;
      for (unsigned k = 1; k + 1 < N; k++) {
        const uint8_t *a = rn->wram + INPUT_ROM_REC + INPUT_ROM_STRIDE * k, *c = ri->wram + INPUT_ROM_REC + INPUT_ROM_STRIDE * k;
        nb += a[2] != 0 || a[3] != 0 || a[6] != 0 || a[7] != 0 || (a[9] & 1) != 0;   /* $421A/B, $4017 x16, the 17th $4017 */
        nb += a[0] != c[0] || a[1] != c[1] || a[4] != c[4] || a[5] != c[5] || a[8] != c[8];   /* port 1 unchanged */
      }
      CHECK(nb == 0);
    }
    free(rn);
  }
  printf("  [%s] %u fields, %u records checked, frame %016llx log %016llx (no input: frame %016llx)\n", model, ri->frames, N - 1,
         (unsigned long long)ri->frame_hash, (unsigned long long)ri->log_hash, (unsigned long long)r0->frame_hash);
  free(ri); free(r0); free(rz);
}

int main(void) {
  uint8_t *rom = input_rom_make();
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned i = 0; i < 3; i++) test_model(models[i], rom);
  free(rom);
  if (g_fail) { fprintf(stderr, "core input: %d failures\n", g_fail); return 1; }
  printf("core input: ok\n");
  return 0;
}
