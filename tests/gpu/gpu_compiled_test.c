/* The GPU PPU with the compiled tier: the synthetic ROM of tests/core/run_compiled_test.c (display on, the NMI handler sets the backdrop from
 * the field count, DMA to CGRAM each frame) built into a module by tools/newcore_build.py, then run through core_run_rom_video with the GPU PPU
 * as the field drawer, three models. Checks, per model:
 *   1. the interpreted run with the software drawer (and the per-line reference, verify) gives the reference picture hash and end state;
 *   2. the module (per instruction and merged) with the GPU drawer in verify mode: every field drawn by both, 0 mismatching lines, no failed
 *      field, the picture hash and the emulation (frame checksum, clock, steps) equal the interpreted run's, and the run ran compiled;
 *   3. the CLI: core_run_main --module PATH --gpu-ppu verify exits 0, reports 0 mismatching lines and the interpreted run's frame checksum.
 * No Vulkan device at all: a SKIP line with the reason, exit 0. Built only with SNESRECOMP_GPU_PPU (tests/run_c_tests.sh, gpu ppu section). */
#define RUN_COMPILED_TEST_PARTS_ONLY
#include "../core/run_compiled_test.c"
#include "gpu_ppu.h"

static int gpu_draw(void *ctx, const Ppu *origin, SnesRasterImageReadLine *read, const void *rctx, unsigned rows, const uint8_t *force_sw, uint32_t *out) {
  return gpu_ppu_draw(ctx, origin, read, rctx, rows, force_sw, out);
}

static void gpu_compiled_model(GpuPpu *g, const char *model, const uint8_t *rom, const CeModule *mod, const char *rom_path) {
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  CoreRunOpts oi = { .frames = VN, .model = model };
  CoreRunOpts oc = { .frames = VN, .model = model, .module = mod, .merged = 0 };
  CoreRunOpts om = { .frames = VN, .model = model, .module = mod, .merged = 1 };
  CoreVideoDrawer dv = { gpu_draw, g, 1 };
  CoreRunVideo vi = { .verify = 1 }, vg = { .verify = 1, .drawer = &dv };
  /* 1. the reference: interpreted, software drawer */
  CHECK(core_run_rom_video(rom, ROM_SIZE, &oi, &vi, ri) == 1 && ri->ok && ri->compiled_steps == 0);
  CHECK(ri->fields_drawn >= VN - 1 && ri->picture_hash != 0 && ri->verify_mismatch_lines == 0);
  /* 2. compiled, GPU drawer, verify */
  const CoreRunResult *const rs[2] = { rc, rm };
  CHECK(core_run_rom_video(rom, ROM_SIZE, &oc, &vg, rc) == 1 && rc->ok);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &om, &vg, rm) == 1 && rm->ok);
  if (!rc->ok || !rm->ok) fprintf(stderr, "  [%s] compiled gpu run failed: %s / %s\n", model, rc->fail, rm->fail);
  CHECK(rc->compiled_steps * 10 > rc->steps * 9 && rm->blocks > 0);
  for (unsigned k = 0; k < 2; k++) {
    const CoreRunResult *r = rs[k];
    if (r->drawer_mismatch_lines)
      fprintf(stderr, "  [%s %s] gpu verify: %llu of %llu lines differ; first field %u line %u x %u software %06x gpu %06x\n", model, k ? "merged" : "per insn",
              (unsigned long long)r->drawer_mismatch_lines, (unsigned long long)r->drawer_verify_lines, r->drawer_first_field, r->drawer_first_line,
              r->drawer_first_x, (unsigned)r->drawer_first_software, (unsigned)r->drawer_first_drawer);
    CHECK(r->drawer_fields >= VN - 1 && r->drawer_failed == 0 && r->drawer_verify_lines >= (uint64_t)(VN - 1) * VH && r->drawer_mismatch_lines == 0);
    CHECK(r->verify_mismatch_lines == 0);
    CHECK(r->fields_drawn == ri->fields_drawn && r->picture_hash == ri->picture_hash);
    CHECK(r->frame_hash == ri->frame_hash && r->clock == ri->clock && r->steps == ri->steps);
  }
  /* 3. the CLI with --module and --gpu-ppu verify (it opens its own device) */
  char so[700]; snprintf(so, sizeof so, "%s/build/ce_module.so", RC_WORK);
  char fr[8]; snprintf(fr, sizeof fr, "%u", VN);
  char *argv[] = { "core_run", "--frames", fr, "--model", (char *)model, "--module", so, "--gpu-ppu", "verify", (char *)rom_path, NULL };
  FILE *out = tmpfile();
  CHECK(out && core_run_main(10, argv, out) == 0);
  char *o = out ? slurp(out) : NULL, want[64];
  snprintf(want, sizeof want, "frame %016llx", (unsigned long long)ri->frame_hash);
  const char *gv = o ? strstr(o, "gpu verify: on") : NULL;
  CHECK(o && strstr(o, want) && strstr(o, "compiled steps "));
  CHECK(gv && strstr(gv, "mismatching 0") && strstr(gv, "mismatching 0") < strchr(gv, '\n'));
  if (o && strstr(o, "gpu ppu: unavailable")) fprintf(stderr, "  [%s] cli: the GPU PPU was unavailable\n", model);
  printf("  [%s] gpu + compiled: %u fields verified, picture %016llx = interpreted (per insn and merged)\n", model, rc->drawer_fields,
         (unsigned long long)rc->picture_hash);
  free(o); if (out) fclose(out);
  free(ri); free(rc); free(rm);
}

int main(void) {
  char why[256] = "";
  GpuPpu *g = gpu_ppu_create(GPU_PPU_PREFER_CPU, why, sizeof why);
  if (!g) {
    printf("SKIP gpu compiled: no usable Vulkan device (%s). Nothing was compared.\n", why);
    return 0;
  }
  printf("gpu compiled: device %s\n", gpu_ppu_device_name(g));
  uint8_t *rom = make_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  if (mod) for (unsigned i = 0; i < 3; i++) gpu_compiled_model(g, models[i], rom, mod, rom_path);
  gpu_ppu_destroy(g);
  free(rom);
  if (g_fail) { fprintf(stderr, "gpu compiled: %d failures\n", g_fail); return 1; }
  printf("gpu compiled: ok\n");
  return 0;
}
