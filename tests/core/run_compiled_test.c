#define _POSIX_C_SOURCE 200809L
/* The runner entry with the compiled tier (core_run.h; spec I6, 7.5; designs/new-emitter.md): a synthetic ROM (assembled here, no game data) goes
 * through the new pipeline's build script (tools/newcore_build.py: analyzer --decode-graph, front end, emitter, gcc -shared), the module is loaded
 * (dlopen) and core_run_rom runs it bound to the plain board's S-CPU: compiled where the module has an entry, interpreted elsewhere (interrupt
 * entries, hand-backs). The program: native mode, NMI on, a JSR/RTS subroutine with 16-bit arithmetic and a loop, a JSL/RTL routine in bank $01 that
 * reads ROM data through DB, 4096 $4212 reads (each one's access clock predicts the halts before it: many between two interrupt entries), a wait on a WRAM counter
 * the NMI handler bumps (an interrupt taken while compiled code polls), a DMA to CGRAM and an
 * APU port write per frame. Checks, bsnes, fpga and mesence:
 *   - per-instruction publication: the frame checksum, the S-CPU log hash and head, the clock and the step count equal the interpreted run's;
 *   - most steps run compiled, and the interrupt entries are interpreted (exits "interrupt");
 *   - merged blocks: the frame checksum, clock and step count equal the interpreted run's;
 *   - per-field trace lines are identical between the tiers, and the dump of one field lists the steps with their tier;
 *   - the CLI (--module PATH) prints the interpreted run's frame checksum and the compiled share; without the GPU PPU (the default build) it refuses --gpu-ppu;
 *   - host video with the compiled tier (core_run_rom_video; core_video.h): the display is on and the NMI handler sets the backdrop from the field count, so every
 *     field's picture differs; with a module (per instruction and merged) the fields drawn, each field's pixels, the picture hash and the end state
 *     equal the interpreted run's with video on, the per-line reference agrees (verify), and the CLI with --module and --dump-frame writes the
 *     interpreted run's picture.
 * Input: input_rom.h's ROM (both pads read every field by the auto-joypad read and by manual $4016/$4017 reads) built into a module; a session that
 * sets a different input word before each field gives, compiled (per instruction and merged), the interpreted session's frame checksum, log
 * hash, clock and step count, and every field's record equals what its word gives.
 * A second module is built with a cfg that forces the reset and NMI entries interpreted (force_lle, as the old pipeline's cfgs do): the new
 * pipeline ignores force_lle on vector targets, so the same checks hold for it, and the NMI handler runs compiled.
 * IH_ROOT (the tree) and RC_WORK (a work directory) come from the build; the harness exports the glue (ce_*) the module resolves. */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "core_run.h"
#include "core_compiled.h"
#include "input_rom.h"
#include "snes/shape_model.h"

#ifndef IH_ROOT
#error "IH_ROOT (the source tree) must be defined"
#endif
#ifndef RC_WORK
#error "RC_WORK (a work directory) must be defined"
#endif

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Asm { uint8_t *b; uint16_t org; unsigned n; } Asm;
static uint16_t here(const Asm *a) { return (uint16_t)(a->org + a->n); }
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void e4(Asm *a, uint8_t op, uint32_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); e1(a, (uint8_t)(x >> 16)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }
static void br(Asm *a, uint8_t op, uint16_t to) { e2(a, op, (uint8_t)(to - (here(a) + 2))); }

enum { ROM_SIZE = 0x10000, SUB = 0xa000, NMI = 0xa100, FAR = 0x8000 /* bank $01 */ };   /* $9000: the DMA source */
static uint8_t *make_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);                            /* SEI CLC XCE */
  e2(&a, 0xc2, 0x30); e3(&a, 0xa2, 0x1fff); e1(&a, 0x9a); e2(&a, 0xe2, 0x30);   /* REP #$30 LDX #$1FFF TXS SEP #$30 */
  e2(&a, 0x64, 0x10); e2(&a, 0x64, 0x11); e2(&a, 0x64, 0x12); e2(&a, 0x64, 0x20); e2(&a, 0x64, 0x21);
  sta(&a, 0x02, 0x4300); sta(&a, 0x22, 0x4301); sta(&a, 0x00, 0x4304); /* DMA: ROM to $2122 (mode 2) */
  sta(&a, 0x0f, 0x2100);                                               /* display on, full brightness (the video test's pictures) */
  sta(&a, 0x80, 0x4200);                                               /* NMI on */
  const uint16_t loop = here(&a);
  e3(&a, 0x20, SUB);                                                   /* JSR sub */
  e4(&a, 0x22, 0x010000u | FAR);                                       /* JSL far */
  { const uint16_t o = here(&a); e2(&a, 0xa0, 0x10); const uint16_t l = here(&a); e2(&a, 0xa2, 0x00); const uint16_t i = here(&a);   /* LDY #$10 LDX #0 */
    e3(&a, 0xad, 0x4212); e1(&a, 0xca); br(&a, 0xd0, i); e1(&a, 0x88); br(&a, 0xd0, l); (void)o; }                   /* LDA $4212 DEX BNE, DEY BNE */
  const uint16_t wait = here(&a);
  e2(&a, 0xa5, 0x11); e2(&a, 0xc5, 0x12); br(&a, 0xf0, wait);          /* LDA $11 CMP $12 BEQ wait: the NMI handler bumps $11 */
  e2(&a, 0x85, 0x12); e2(&a, 0xe6, 0x10);                              /* STA $12 INC $10 */
  sta(&a, 0x10, 0x2121); sta(&a, 0x00, 0x4302); sta(&a, 0x90, 0x4303); sta(&a, 0x20, 0x4305); sta(&a, 0x00, 0x4306); sta(&a, 0x01, 0x420b);
  e2(&a, 0xa5, 0x10); e3(&a, 0x8d, 0x2140);                            /* LDA $10 STA $2140 */
  e3(&a, 0x4c, loop);
  a.n = SUB - 0x8000;                                                  /* sub: 16-bit add, a counted loop, RTS */
  e2(&a, 0xc2, 0x20); e2(&a, 0xa5, 0x20); e1(&a, 0x18); e3(&a, 0x69, 0x1234); e2(&a, 0x85, 0x20); e2(&a, 0xe2, 0x20);
  e2(&a, 0xa2, 0x08); { const uint16_t l = here(&a); e1(&a, 0xca); br(&a, 0xd0, l); }
  e1(&a, 0x60);
  a.n = NMI - 0x8000;                                                  /* NMI: PHA LDA $4210 INC $11, STZ $2121 LDA $11 STA $2122 STA $2122 (in vblank; the main loop DMAs to colors 16-31: */
  e1(&a, 0x48); e3(&a, 0xad, 0x4210); e2(&a, 0xe6, 0x11);              /* the backdrop follows the field count), PLA RTI */
  e3(&a, 0x9c, 0x2121); e2(&a, 0xa5, 0x11); e3(&a, 0x8d, 0x2122); e3(&a, 0x8d, 0x2122);
  e1(&a, 0x68); e1(&a, 0x40);
  Asm f = { rom + 0x8000, FAR, 0 };                                    /* bank $01: PHB PHK PLB LDA $8100 EOR $13 STA $7E0013 PLB RTL */
  e1(&f, 0x8b); e1(&f, 0x4b); e1(&f, 0xab); e3(&f, 0xad, 0x8100); e2(&f, 0x45, 0x13); e4(&f, 0x8f, 0x7e0013u); e1(&f, 0xab); e1(&f, 0x6b);
  for (unsigned i = 0; i < 32; i++) { rom[0x1000 + i] = (uint8_t)(i * 11 + 3); rom[0x8100 + i] = (uint8_t)(i * 7 + 1); }
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE RUN COMPILED    ", 21);
  h[0x15] = 0x20; h[0x16] = 0x00; h[0x17] = 0x06; h[0x18] = 0x00; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* LoROM, 64 KiB, no SRAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;                              /* reset $8000 */
  rom[0x7fea] = (uint8_t)NMI; rom[0x7feb] = (uint8_t)(NMI >> 8);       /* native NMI */
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

/* The module of `rom` built into RC_WORK/<sub>; `cfg` (NULL: none): the text of a bank00.cfg after its bank line. */
static const CeModule *build_module(const uint8_t *rom, char *rom_path, size_t cap, const char *sub, const char *cfg) {
  char out[600], cmd[4096], so[700], cfgdir[600], cfgarg[700] = "";
  mkdir(RC_WORK, 0755);
  snprintf(rom_path, cap, "%s/rom.sfc", RC_WORK);
  FILE *f = fopen(rom_path, "wb");
  if (!f || fwrite(rom, 1, ROM_SIZE, f) != ROM_SIZE) { if (f) fclose(f); fprintf(stderr, "cannot write %s\n", rom_path); return NULL; }
  fclose(f);
  if (cfg) {
    snprintf(cfgdir, sizeof cfgdir, "%s/%s-cfg", RC_WORK, sub);
    mkdir(cfgdir, 0755);
    char bank[700]; snprintf(bank, sizeof bank, "%s/bank00.cfg", cfgdir);
    FILE *c = fopen(bank, "w");
    if (!c) { fprintf(stderr, "cannot write %s\n", bank); return NULL; }
    fprintf(c, "bank = 00\n%s", cfg); fclose(c);
    snprintf(cfgarg, sizeof cfgarg, "--cfg-dir %s", cfgdir);
  }
  snprintf(out, sizeof out, "%s/%s", RC_WORK, sub);
  snprintf(cmd, sizeof cmd, "python3 -I %s/tools/newcore_build.py --rom %s --out-dir %s %s > %s/%s.log 2>&1", IH_ROOT, rom_path, out, cfgarg, RC_WORK, sub);
  if (system(cmd) != 0) { fprintf(stderr, "build failed: see %s/%s.log\n", RC_WORK, sub); return NULL; }
  snprintf(so, sizeof so, "%s/ce_module.so", out);
  void *dl = dlopen(so, RTLD_NOW | RTLD_LOCAL);
  if (!dl) { fprintf(stderr, "dlopen: %s\n", dlerror()); return NULL; }
  return dlsym(dl, "ce_module");
}

static char *slurp(FILE *f) {
  fflush(f); const long n = ftell(f); rewind(f);
  char *b = calloc((size_t)n + 1, 1);
  if (b && fread(b, 1, (size_t)n, f) != (size_t)n) b[0] = 0;
  return b;
}

static void test_model(const char *model, const uint8_t *rom, const CeModule *mod, const char *rom_path, const char *sub) {
  enum { N = 8 };
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  FILE *ti = tmpfile(), *tc = tmpfile(), *dump = tmpfile();
  CoreRunOpts oi = { .frames = N, .log_head = 32, .model = model }; oi.trace = ti;
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, ri) == 1 && ri->ok && ri->frames == N && ri->wram[0x10] >= N - 2);
  CHECK(ri->compiled_steps == 0 && ri->interp_steps == ri->steps);
  /* compiled, every member published as an instruction: the log entry by entry (its hash) and the end state equal the interpreted run's */
  CoreRunOpts oc = { .frames = N, .log_head = 32, .model = model }; oc.module = mod; oc.merged = 0; oc.trace = tc; oc.dump_field = 3; oc.dump = dump;
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1);
  if (!rc->ok) fprintf(stderr, "  [%s] compiled run failed: %s\n", model, rc->fail);
  CHECK(rc->ok && rc->frames == N);
  CHECK(rc->frame_hash == ri->frame_hash && rc->wram_hash == ri->wram_hash && rc->ppu_hash == ri->ppu_hash);
  CHECK(rc->log_hash == ri->log_hash && rc->log_entries == ri->log_entries && rc->clock == ri->clock && rc->steps == ri->steps);
  int head_eq = rc->nhead == ri->nhead;   /* field by field (the entries' padding is not part of them) */
  for (unsigned i = 0; head_eq && i < ri->nhead; i++) {
    const QmEntry *p = &ri->head[i], *q = &rc->head[i];
    head_eq = p->start == q->start && p->length == q->length && p->kind == q->kind && p->arg == q->arg && p->reserved == q->reserved;
  }
  CHECK(ri->nhead == 32 && head_eq);
  CHECK(rc->compiled_steps + rc->interp_steps == rc->steps && rc->compiled_steps * 10 > rc->steps * 9);   /* more than 90% compiled */
  CHECK(rc->exits[CE_EXIT_INTERRUPT] >= N - 2 && rc->exits[CE_EXIT_FAIL] == 0);
  char *a = slurp(ti), *b = slurp(tc), *d = slurp(dump);
  CHECK(a && b && a[0] && !strcmp(a, b));                               /* per-field lines: equal between the tiers */
  CHECK(d && strstr(d, "S c 00") && strstr(d, "S i 00") && strstr(d, "E "));   /* the dumped field: compiled and interpreted steps, entries */
  CHECK(d && strstr(d, "S c 00a101") && !strstr(d, "S i 00a101"));     /* the NMI handler runs compiled after its entry (PHA at $A100) */
  /* compiled, blocks merged where they can be: the end state, clock and steps equal */
  CoreRunOpts om = { .frames = N, .model = model }; om.module = mod; om.merged = 1;
  CHECK(core_run_rom(rom, ROM_SIZE, &om, rm) == 1 && rm->ok);
  CHECK(rm->frame_hash == ri->frame_hash && rm->clock == ri->clock && rm->steps == ri->steps && rm->blocks > 0);
  printf("  [%s %s] %u frames, %llu steps (%llu compiled), %llu exits to interrupts, merged: %llu blocks %llu members, frame %016llx log %016llx\n", sub, model,
         rc->frames, (unsigned long long)rc->steps, (unsigned long long)rc->compiled_steps, (unsigned long long)rc->exits[CE_EXIT_INTERRUPT],
         (unsigned long long)rm->blocks, (unsigned long long)rm->block_members, (unsigned long long)rc->frame_hash, (unsigned long long)rc->log_hash);
  /* the CLI loads the module itself */
  FILE *out = tmpfile();
  char fr[8]; snprintf(fr, sizeof fr, "%u", N);
  char so[700]; snprintf(so, sizeof so, "%s/%s/ce_module.so", RC_WORK, sub);
  char *argv[] = { "core_run", "--frames", fr, "--model", (char *)model, "--module", so, "--blocks", "0", (char *)rom_path, NULL };
  CHECK(core_run_main(10, argv, out) == 0);
  char *o = slurp(out), want[64];
  snprintf(want, sizeof want, "frame %016llx", (unsigned long long)ri->frame_hash);
  CHECK(o && strstr(o, want) && strstr(o, "compiled steps "));
  char *bad[] = { "core_run", "--module", "/nonexistent/module.so", (char *)rom_path, NULL };
  FILE *nul = fopen("/dev/null", "w"); CHECK(core_run_main(4, bad, nul) == 2); fclose(nul);
  free(a); free(b); free(d); free(o); fclose(ti); fclose(tc); fclose(dump); fclose(out);
  free(ri); free(rc); free(rm);
}

/* ---- host video with the compiled tier ---- */
enum { VN = 6, VW = 256, VH = 224 };
typedef struct Pics { uint64_t hash[VN + 1]; uint32_t corner[VN + 1]; unsigned got; } Pics;
static void on_pic(void *ctx, const CoreVideoFrame *f) {
  Pics *s = ctx;
  if (f->number > VN || f->width != VW || f->height != VH) return;
  uint64_t h = 0xcbf29ce484222325ull;
  const uint8_t *b = (const uint8_t *)f->pixels;
  for (size_t i = 0; i < (size_t)VW * VH * 4; i++) h = (h ^ b[i]) * 0x100000001b3ull;
  s->hash[f->number] = h; s->corner[f->number] = f->pixels[0]; s->got |= 1u << f->number;
}

static void test_video(const char *model, const uint8_t *rom, const CeModule *mod, const char *rom_path) {
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  Pics *pi = calloc(1, sizeof *pi), *pc = calloc(1, sizeof *pc), *pm = calloc(1, sizeof *pm);
  CoreRunOpts oi = { .frames = VN, .model = model };
  CoreRunOpts oc = { .frames = VN, .model = model }; oc.module = mod; oc.merged = 0;
  CoreRunOpts om = { .frames = VN, .model = model }; om.module = mod; om.merged = 1;
  CoreRunVideo vi = { .verify = 1, .on_field = on_pic, .on_field_ctx = pi }, vc = vi, vm = vi;
  vc.on_field_ctx = pc; vm.on_field_ctx = pm;
  CHECK(core_run_rom_video(rom, ROM_SIZE, &oi, &vi, ri) == 1 && ri->ok && ri->compiled_steps == 0);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &oc, &vc, rc) == 1 && rc->ok);
  CHECK(core_run_rom_video(rom, ROM_SIZE, &om, &vm, rm) == 1 && rm->ok);
  if (!rc->ok || !rm->ok) fprintf(stderr, "  [%s] compiled video run failed: %s / %s\n", model, rc->fail, rm->fail);
  /* the compiled runs ran compiled, and their emulation is the interpreted run's */
  CHECK(rc->compiled_steps * 10 > rc->steps * 9 && rm->blocks > 0);
  CHECK(rc->frame_hash == ri->frame_hash && rc->log_hash == ri->log_hash && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->clock == ri->clock && rm->steps == ri->steps);
  /* the pictures: drawn, not all alike (the backdrop follows the frame count), verified per line, equal field by field */
  CHECK(ri->fields_drawn >= VN - 1 && ri->picture_hash != 0 && ri->verify_lines >= (uint64_t)(VN - 1) * VH && ri->verify_mismatch_lines == 0);
  unsigned distinct = 0;
  for (unsigned f = 2; f <= VN; f++) distinct += (pi->got >> f & 1) && (pi->got >> (f - 1) & 1) && pi->hash[f] != pi->hash[f - 1] && pi->corner[f] != 0;
  if (distinct < VN - 2) fprintf(stderr, "  [%s] only %u fields differ from the one before\n", model, distinct);
  CHECK(distinct >= VN - 2);
  const CoreRunResult *const rs[2] = { rc, rm }; const Pics *const ps[2] = { pc, pm };
  for (unsigned k = 0; k < 2; k++) {
    CHECK(rs[k]->fields_drawn == ri->fields_drawn && rs[k]->picture_hash == ri->picture_hash);
    CHECK(rs[k]->verify_lines == ri->verify_lines && rs[k]->verify_mismatch_lines == 0);
    CHECK(ps[k]->got == pi->got);
    for (unsigned f = 1; f <= VN; f++) if (pi->got >> f & 1) CHECK(ps[k]->hash[f] == pi->hash[f]);
  }
  /* the CLI: --module with --dump-frame prints the interpreted run's picture hash and writes the PNG */
  char png[700]; snprintf(png, sizeof png, "%s/video_%s.png", RC_WORK, model);
  char so[700]; snprintf(so, sizeof so, "%s/build/ce_module.so", RC_WORK);
  char fr[8]; snprintf(fr, sizeof fr, "%u", VN);
  char *argv[] = { "core_run", "--frames", fr, "--model", (char *)model, "--module", so, "--dump-frame", "3", "--dump-out", png, (char *)rom_path, NULL };
  FILE *out = tmpfile();
  CHECK(core_run_main(12, argv, out) == 0);
  char *o = slurp(out), want[64];
  snprintf(want, sizeof want, "frame %016llx", (unsigned long long)ri->frame_hash);
  CHECK(o && strstr(o, want) && strstr(o, "compiled steps ") && strstr(o, ": written picture "));
  struct stat st; CHECK(stat(png, &st) == 0 && st.st_size > VW * VH * 3);
  char *argi[] = { "core_run", "--frames", fr, "--model", (char *)model, "--dump-frame", "3", "--dump-out", png, (char *)rom_path, NULL };   /* the same dump, interpreted */
  FILE *outi = tmpfile();
  CHECK(core_run_main(10, argi, outi) == 0);
  char *oi2 = slurp(outi);
  const char *dc = o ? strstr(o, "dump 3 ") : NULL, *di = oi2 ? strstr(oi2, "dump 3 ") : NULL;
  CHECK(dc && di && strcspn(dc, "\n") == strcspn(di, "\n") && !strncmp(dc, di, strcspn(dc, "\n")));   /* the dump line, its picture hash included */
  free(oi2); fclose(outi);
  printf("  [%s] video: %u fields drawn, picture %016llx, interpreted = compiled = merged\n", model, ri->fields_drawn, (unsigned long long)ri->picture_hash);
  free(o); fclose(out); unlink(png);
  free(ri); free(rc); free(rm); free(pi); free(pc); free(pm);
}

#ifndef RUN_COMPILED_TEST_PARTS_ONLY   /* tests/gpu/gpu_compiled_test.c includes the ROM, the module build and the helpers */
/* the input ROM's session: a different input word before each field */
enum { NI = 10 };
static const uint32_t k_inputs[NI] = { 0x000000, 0x008008, 0x001180, 0x0c0c03, 0x000fff, 0xfff000, 0x000010, 0x020020, 0x040040, 0x080080 };
static void input_session(const char *model, const uint8_t *rom, const CeModule *mod, int merged, CoreRunResult *r) {
  CoreRunOpts o = { .frames = NI, .log_head = 4, .model = model, .module = mod, .merged = merged };
  CoreRunSession *s = core_run_open(rom, INPUT_ROM_SIZE, &o, NULL, r);
  CHECK(s != NULL);
  if (!s) return;
  for (unsigned f = 0; f < NI; f++) { core_run_set_input(s, k_inputs[f]); CHECK(core_run_field(s) == 1); }
  core_run_close(s);
}
static void test_input(const char *model, const uint8_t *rom, const CeModule *mod) {
  input_rom_dpad_exclusive = shape_model_scpu(shape_model_find(model))->pad_dpad_exclusive;   /* the model's row */
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  input_session(model, rom, NULL, 0, ri);
  input_session(model, rom, mod, 0, rc);
  input_session(model, rom, mod, 1, rm);
  CHECK(ri->ok && rc->ok && rm->ok);
  CHECK(rc->frame_hash == ri->frame_hash && rc->log_hash == ri->log_hash && rc->log_entries == ri->log_entries && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->clock == ri->clock && rm->steps == ri->steps);
  CHECK(rc->compiled_steps > rc->steps / 2);
  unsigned bad = 0;
  for (unsigned k = 0; k + 1 < NI; k++) {
    char why[160] = "";
    const unsigned b = input_rom_expect(rc->wram, k, k_inputs[k], k ? k_inputs[k - 1] : 0, why) + input_rom_expect(rm->wram, k, k_inputs[k], k ? k_inputs[k - 1] : 0, NULL);
    if (b && !bad) fprintf(stderr, "  [input %s] compiled: %s\n", model, why);
    bad += b;
  }
  CHECK(bad == 0);
  printf("  [input %s] %u fields, %llu steps (%llu compiled), frame %016llx log %016llx: interpreted = compiled = merged\n", model, rc->frames,
         (unsigned long long)rc->steps, (unsigned long long)rc->compiled_steps, (unsigned long long)rc->frame_hash, (unsigned long long)rc->log_hash);
  free(ri); free(rc); free(rm);
}

int main(void) {
  uint8_t *rom = make_rom();
  char rom_path[600];
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  if (mod) {
    for (unsigned i = 0; i < 3; i++) test_model(models[i], rom, mod, rom_path, "build");
    for (unsigned i = 0; i < 3; i++) test_video(models[i], rom, mod, rom_path);
    /* a build without the GPU PPU (SNESRECOMP_GPU_PPU off, the default): --gpu-ppu with a module is refused, nothing runs (tests/gpu/gpu_compiled_test.c: with it) */
    char so[700]; snprintf(so, sizeof so, "%s/build/ce_module.so", RC_WORK);
    char *argg[] = { "core_run", "--frames", "2", "--module", so, "--gpu-ppu", "verify", rom_path, NULL };
    FILE *og = tmpfile();
    CHECK(og && core_run_main(8, argg, og) == 2);
    char *g = og ? slurp(og) : NULL;
    CHECK(g && strstr(g, "this build has no GPU PPU") && !strstr(g, "frames "));
    free(g); if (og) fclose(og);
  }
  /* the reset and NMI entries forced interpreted by the cfg (the NMI as its execution mirror): ignored, both compiled as roots */
  const CeModule *vec = build_module(rom, rom_path, sizeof rom_path, "build-vec", "force_lle 008000\nforce_lle 80a100\n");
  CHECK(vec != NULL);
  if (vec) for (unsigned i = 0; i < 3; i++) test_model(models[i], rom, vec, rom_path, "build-vec");
  /* input: the input ROM's module */
  uint8_t *irom = input_rom_make();
  const CeModule *imod = build_module(irom, rom_path, sizeof rom_path, "build-input", NULL);
  CHECK(imod != NULL);
  if (imod) for (unsigned i = 0; i < 3; i++) test_input(models[i], irom, imod);
  free(irom);
  free(rom);
  if (g_fail) { fprintf(stderr, "core run (compiled): %d failures\n", g_fail); return 1; }
  printf("core run (compiled): ok\n");
  return 0;
}
#endif
