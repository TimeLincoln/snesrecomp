#define _POSIX_C_SOURCE 200809L
/* Tracked code on the board, and the runtime capture (designs/core-capture.md): synthetic ROMs assembled here (no game data) go through the new
 * pipeline (tools/newcore_build.py: analyzer, front end, emitter, gcc -shared); core_run_rom runs them interpreted and compiled (every member
 * published as an instruction) under bsnes, fpga and mesence, and every compiled run must equal the interpreted one (frame checksum, S-CPU log
 * hash and entries, clock, steps, per-field trace).
 *
 * Tracking (§3.3, G1-G3): a RAM image (INC $30; RTL at $7E:2000, compiled) is overwritten (INC $32) by each WRAM write path: a CPU store, a CPU
 * write to the $2180 port, a general DMA A->B to $2180, a general DMA B->A into WRAM (from $2134), an HDMA A->B to $2180. After the write the image
 * must run interpreted (a stale compiled body would increment $30: the end state differs), and compiled again after the bytes are put back (the
 * dumped field holds "S i 7e2000" and "S c 7e2000"). A second image writes into the first while it runs: no exit (G2, exits "code write" = 0).
 * A state load notifies the board's watcher once with CORE_WRAM_ALL, and ce_wram_written(ALL) bumps every range.
 * Mirror-bank image (G4): a trampoline run at $00:0100 (exec=00) compiles there; rewritten through $7E:0101 it runs interpreted.
 * Re-entry (G7): an image that stores onto itself (the same value) exits "code write" at the next edge, where its entry is valid: that edge runs
 * compiled, not one interpreter step.
 * Capture (§1): with the capture on (CoreRunOpts.capture) every run is bit-identical to the same run with it off (frame checksum, log hash
 * and entries, clock, steps, per-field trace), interpreted and compiled, for every ROM here and tests/newcore/capture_roms.py's capture ROM
 * (copies by DMA, MVN and a store loop, generated and self-modifying code, dispatch the analysis cannot follow, entry misses), under the three
 * models; the file is written and its classes add up to the interpreted steps. Its contents and the capture-to-compile loop:
 * tests/newcore/test_newcore_capture.py.
 * IH_ROOT (the tree) and RC_WORK (a work directory) come from the build; the harness exports the glue (ce_*) the module resolves. */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "snes/insn_rules_data.h"
#include "core_run.h"
#include "core_compiled.h"
#include "core_board.h"
#include "core_save.h"
#ifndef CAPTURE_TEST_BEFORE
#include "core_capture.h"
#endif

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

enum { ROM_SIZE = 0x8000 };
typedef struct Asm { uint8_t *b; uint16_t org; unsigned n; } Asm;
static uint16_t here(const Asm *a) { return (uint16_t)(a->org + a->n); }
static void e1(Asm *a, uint8_t x) { a->b[a->n++] = x; }
static void e2(Asm *a, uint8_t op, uint8_t x) { e1(a, op); e1(a, x); }
static void e3(Asm *a, uint8_t op, uint16_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); }
static void e4(Asm *a, uint8_t op, uint32_t x) { e1(a, op); e1(a, (uint8_t)x); e1(a, (uint8_t)(x >> 8)); e1(a, (uint8_t)(x >> 16)); }
static void sta(Asm *a, uint8_t v, uint16_t reg) { e2(a, 0xa9, v); e3(a, 0x8d, reg); }
static void stal(Asm *a, uint8_t v, uint32_t at) { e2(a, 0xa9, v); e4(a, 0x8f, at); }
static void br(Asm *a, uint8_t op, uint16_t to) { e2(a, op, (uint8_t)(to - (here(a) + 2))); }
static uint64_t fnv64(const uint8_t *b, size_t n) { uint64_t h = 0xcbf29ce484222325ull; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

enum { NMI = 0xf000, DATA = 0xf100 };   /* NMI handler; data bytes ($F100: $32, $F101: HDMA table 01 32 00) */
/* native mode, 8-bit, DB = 0, stack at $1FFF; NMI on at the end */
static Asm prologue(uint8_t *rom) {
  Asm a = { rom, 0x8000, 0 };
  e1(&a, 0x78); e1(&a, 0x18); e1(&a, 0xfb);
  e2(&a, 0xc2, 0x30); e3(&a, 0xa2, 0x1fff); e1(&a, 0x9a); e2(&a, 0xe2, 0x30);
  e2(&a, 0x64, 0x11); e2(&a, 0x64, 0x12);
  return a;
}
/* wait for the NMI handler's count ($11) to move */
static void wait_nmi(Asm *a) { const uint16_t w = here(a); e2(a, 0xa5, 0x11); e2(a, 0xc5, 0x12); br(a, 0xf0, w); e2(a, 0x85, 0x12); }
static void finish(uint8_t *rom, const char *title) {
  Asm n = { rom + (NMI - 0x8000), NMI, 0 };
  e1(&n, 0x48); e3(&n, 0xad, 0x4210); e2(&n, 0xe6, 0x11); e1(&n, 0x68); e1(&n, 0x40);   /* PHA LDA $4210 INC $11 PLA RTI */
  rom[DATA - 0x8000] = 0x32; rom[DATA - 0x8000 + 1] = 0x01; rom[DATA - 0x8000 + 2] = 0x32; rom[DATA - 0x8000 + 3] = 0x00;
  uint8_t *h = rom + 0x7fc0;
  memset(h, ' ', 21); memcpy(h, title, strlen(title) < 21 ? strlen(title) : 21);
  h[0x15] = 0x20; h[0x17] = 0x05;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80; rom[0x7fea] = (uint8_t)NMI; rom[0x7feb] = (uint8_t)(NMI >> 8);
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
}

/* the module of `rom` built into RC_WORK/<sub> with a cfg dir holding `ram_images` (ram_images.cfg) */
static const char *s_build_args = "";   /* extra newcore_build options (the capture ROM: the gates' analyzer options) */
static const CeModule *build(const uint8_t *rom, const char *sub, const char *ram_images, char *rom_path, size_t cap) {
  char dir[600], path[700], cmd[3000];
  mkdir(RC_WORK, 0755);
  snprintf(dir, sizeof dir, "%s/%s", RC_WORK, sub); mkdir(dir, 0755);
  snprintf(rom_path, cap, "%s/rom.sfc", dir);
  FILE *f = fopen(rom_path, "wb");
  if (!f || fwrite(rom, 1, ROM_SIZE, f) != ROM_SIZE) { if (f) fclose(f); return NULL; }
  fclose(f);
  snprintf(path, sizeof path, "%s/cfg", dir); mkdir(path, 0755);
  snprintf(path, sizeof path, "%s/cfg/bank00.cfg", dir); f = fopen(path, "w"); if (!f) return NULL; fputs("bank = 00\n", f); fclose(f);
  snprintf(path, sizeof path, "%s/cfg/ram_images.cfg", dir); f = fopen(path, "w"); if (!f) return NULL; fputs(ram_images ? ram_images : "", f); fclose(f);
  snprintf(cmd, sizeof cmd, "python3 -I %s/tools/newcore_build.py --rom %s --out-dir %s/build --cfg-dir %s/cfg %s > %s/build.log 2>&1", IH_ROOT, rom_path, dir, dir, s_build_args, dir);
  if (system(cmd) != 0) { fprintf(stderr, "build failed: see %s/build.log\n", dir); return NULL; }
  snprintf(path, sizeof path, "%s/build/ce_module.so", dir);
  void *dl = dlopen(path, RTLD_NOW | RTLD_LOCAL);
  if (!dl) { fprintf(stderr, "dlopen: %s\n", dlerror()); return NULL; }
  return dlsym(dl, "ce_module");
}
/* a ram_routine v2 line (M1X1, one entry at its first byte) */
static void image_line(char *out, size_t cap, uint32_t base, const uint8_t *b, unsigned n, const char *exec) {
  int k = snprintf(out, cap, "ram_routine wram:%06X M1X1 %016llx ", (unsigned)base, (unsigned long long)fnv64(b, n));
  for (unsigned i = 0; i < n; i++) k += snprintf(out + k, cap - (size_t)k, "%02x", b[i]);
  const uint32_t at = exec ? ((uint32_t)strtoul(exec, NULL, 16) << 16) | (base & 0xffff) : base;
  snprintf(out + k, cap - (size_t)k, " entries=%06X:M1X1%s%s\n", (unsigned)at, exec ? " exec=" : "", exec ? exec : "");
}

static char *slurp(FILE *f) {
  fflush(f); const long n = ftell(f); rewind(f);
  char *b = calloc((size_t)n + 1, 1);
  if (b && fread(b, 1, (size_t)n, f) != (size_t)n) b[0] = 0;
  return b;
}

typedef struct Pair { CoreRunResult *ri, *rc; char *dump; int equal; } Pair;
/* interpreted vs compiled (members as instructions) for `frames` fields; the compiled run's field `field` is dumped */
static Pair run_pair(const uint8_t *rom, const CeModule *mod, const char *model, unsigned frames, unsigned field, const char *what) {
  Pair p = { calloc(1, sizeof *p.ri), calloc(1, sizeof *p.rc), NULL, 0 };
  FILE *ti = tmpfile(), *tc = tmpfile(), *dump = tmpfile();
  CoreRunOpts oi = { .frames = frames, .model = model }; oi.trace = ti;
  CoreRunOpts oc = { .frames = frames, .model = model }; oc.module = mod; oc.trace = tc; oc.dump_field = field; oc.dump = dump;
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, p.ri) == 1 && p.ri->ok);
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, p.rc) == 1);
  if (!p.rc->ok) fprintf(stderr, "  [%s %s] compiled run failed: %s\n", what, model, p.rc->fail);
  char *a = slurp(ti), *b = slurp(tc);
  p.equal = p.rc->ok && p.rc->frame_hash == p.ri->frame_hash && p.rc->log_hash == p.ri->log_hash && p.rc->log_entries == p.ri->log_entries &&
            p.rc->clock == p.ri->clock && p.rc->steps == p.ri->steps && a && b && !strcmp(a, b);
  if (!p.equal) fprintf(stderr, "  [%s %s] compiled != interpreted: frame %016llx/%016llx log %016llx/%016llx steps %llu/%llu wram[$30..$33] %02x %02x %02x %02x / %02x %02x %02x %02x\n",
                        what, model, (unsigned long long)p.rc->frame_hash, (unsigned long long)p.ri->frame_hash, (unsigned long long)p.rc->log_hash,
                        (unsigned long long)p.ri->log_hash, (unsigned long long)p.rc->steps, (unsigned long long)p.ri->steps,
                        p.rc->wram[0x30], p.rc->wram[0x31], p.rc->wram[0x32], p.rc->wram[0x33], p.ri->wram[0x30], p.ri->wram[0x31], p.ri->wram[0x32], p.ri->wram[0x33]);
  p.dump = slurp(dump);
  if (getenv("CAPTURE_TEST_DUMP")) { char fn[700]; snprintf(fn, sizeof fn, "%s/dump-%s-%s.txt", RC_WORK, what, model); FILE *df = fopen(fn, "w"); if (df) { fputs(p.dump ? p.dump : "", df); fclose(df); } }
  free(a); free(b); fclose(ti); fclose(tc); fclose(dump);
  return p;
}
static void pair_free(Pair *p) { free(p->ri); free(p->rc); free(p->dump); }

static const char *const k_models[] = { "bsnes", "fpga", "mesence" };

/* ---- tracking: one ROM per write path ---- */
enum { P_CPU, P_PORT, P_DMA_PORT, P_DMA_A, P_HDMA, P_N };
static const char *const k_path[P_N] = { "CPU store", "CPU $2180", "DMA A->B $2180", "DMA B->A", "HDMA A->B $2180" };
static const uint8_t k_img_i[] = { 0xe6, 0x30, 0x6b };                                               /* INC $30; RTL */
static const uint8_t k_img_j[] = { 0xa9, 0xe6, 0x8f, 0x00, 0x20, 0x7e, 0xe6, 0x31, 0x6b };           /* LDA #$E6; STA $7E2000; INC $31; RTL */
static void wmadd(Asm *a) { sta(a, 0x01, 0x2181); sta(a, 0x20, 0x2182); sta(a, 0x00, 0x2183); }     /* WRAM port address $7E:2001 */
static uint8_t *track_rom(int path) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = prologue(rom);
  for (unsigned i = 0; i < sizeof k_img_i; i++) stal(&a, k_img_i[i], 0x7e2000u + i);
  for (unsigned i = 0; i < sizeof k_img_j; i++) stal(&a, k_img_j[i], 0x7e3000u + i);
  if (path == P_HDMA) { sta(&a, 0x00, 0x4310); sta(&a, 0x80, 0x4311); sta(&a, (uint8_t)(DATA + 1), 0x4312); sta(&a, (uint8_t)((DATA + 1) >> 8), 0x4313); sta(&a, 0x00, 0x4314); }
  sta(&a, 0x80, 0x4200);
  const uint16_t loop = here(&a);
  wait_nmi(&a);
  e4(&a, 0x22, 0x7e2000);                                    /* after the previous frame's overwrite: interpreted, INC $32 */
  stal(&a, 0x30, 0x7e2001);                                  /* the bytes put back */
  e4(&a, 0x22, 0x7e2000);                                    /* compiled again */
  e4(&a, 0x22, 0x7e3000);                                    /* the other image writes into this one (G2) */
  e4(&a, 0x22, 0x7e2000);                                    /* compiled (verified after that write): no tracked write follows until the path's */
  switch (path) {
  case P_CPU: stal(&a, 0x32, 0x7e2001); break;
  case P_PORT: wmadd(&a); sta(&a, 0x32, 0x2180); break;
  case P_DMA_PORT: wmadd(&a); sta(&a, 0x00, 0x4300); sta(&a, 0x80, 0x4301); sta(&a, (uint8_t)DATA, 0x4302); sta(&a, (uint8_t)(DATA >> 8), 0x4303);
    sta(&a, 0x00, 0x4304); sta(&a, 0x01, 0x4305); sta(&a, 0x00, 0x4306); sta(&a, 0x01, 0x420b); break;
  case P_DMA_A: sta(&a, 0x32, 0x211b); sta(&a, 0x00, 0x211b); sta(&a, 0x01, 0x211c);       /* M7A x M7B = $32: $2134 reads $32 */
    sta(&a, 0x80, 0x4300); sta(&a, 0x34, 0x4301); sta(&a, 0x01, 0x4302); sta(&a, 0x20, 0x4303); sta(&a, 0x7e, 0x4304); sta(&a, 0x01, 0x4305); sta(&a, 0x00, 0x4306);
    sta(&a, 0x01, 0x420b); break;
  case P_HDMA: wmadd(&a); sta(&a, 0x02, 0x420c); break;     /* the next field's first HDMA line writes $32 to $7E:2001 */
  }
  e4(&a, 0x22, 0x7e2000);                                    /* right after the write (HDMA: not yet written) */
  e3(&a, 0x4c, loop);
  finish(rom, "CAPTURE TRACK");
  return rom;
}

static void test_tracking(void) {
  char lines[600], l2[400], rom_path[700];
  image_line(lines, sizeof lines, 0x7e2000, k_img_i, sizeof k_img_i, NULL);
  image_line(l2, sizeof l2, 0x7e3000, k_img_j, sizeof k_img_j, NULL);
  strncat(lines, l2, sizeof lines - strlen(lines) - 1);
  for (int path = 0; path < P_N; path++) {
    uint8_t *rom = track_rom(path);
    char sub[32]; snprintf(sub, sizeof sub, "track%d", path);
    const CeModule *mod = build(rom, sub, lines, rom_path, sizeof rom_path);
    CHECK(mod != NULL);
    for (unsigned m = 0; mod && m < 3; m++) {
      Pair p = run_pair(rom, mod, k_models[m], 8, 5, k_path[path]);
      CHECK(p.equal);
      CHECK(p.ri->wram[0x32] >= 4 && p.ri->wram[0x30] >= 4);   /* the program ran: overwritten and restored images both ran */
      CHECK(p.dump && strstr(p.dump, "S i 7e2000") && strstr(p.dump, "S c 7e2000"));   /* interpreted after the write, compiled after the restore */
      CHECK(p.dump && strstr(p.dump, "S c 7e3006"));                                      /* the writing image went on compiled */
      CHECK(p.rc->exits[CE_EXIT_CODE_WRITE] == 0);              /* G2: its write into the other image did not stop it */
      if (!m) printf("  [tracking %s] compiled %llu of %llu steps, exits: generation %llu, code write %llu\n", k_path[path], (unsigned long long)p.rc->compiled_steps,
                     (unsigned long long)p.rc->steps, (unsigned long long)p.rc->exits[CE_EXIT_GENERATION], (unsigned long long)p.rc->exits[CE_EXIT_CODE_WRITE]);
      pair_free(&p);
    }
    free(rom);
  }
}

/* ---- G4: an image run at the bank-$00 mirror; G7: an exit at an edge that has an entry ---- */
static const uint8_t k_tramp[] = { 0xe6, 0x33, 0x6b };                                             /* $00:0100: INC $33; RTL */
static const uint8_t k_self[] = { 0xa9, 0xa9, 0x8f, 0x00, 0x24, 0x7e, 0xe6, 0x34, 0x6b };          /* $7E:2400: LDA #$A9; STA $7E2400 (its own opcode, unchanged); INC $34; RTL */
static uint8_t *mirror_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm a = prologue(rom);
  for (unsigned i = 0; i < sizeof k_tramp; i++) stal(&a, k_tramp[i], 0x7e0100u + i);
  for (unsigned i = 0; i < sizeof k_self; i++) stal(&a, k_self[i], 0x7e2400u + i);
  sta(&a, 0x80, 0x4200);
  const uint16_t loop = here(&a);
  wait_nmi(&a);
  stal(&a, 0x33, 0x7e0101);                                  /* put back through bank $7E */
  e4(&a, 0x22, 0x000100);                                    /* compiled at $00:0100 */
  stal(&a, 0x35, 0x7e0101);                                  /* rewritten through bank $7E: INC $35 */
  e4(&a, 0x22, 0x000100);                                    /* interpreted */
  e4(&a, 0x22, 0x7e2400);                                    /* G7 */
  e3(&a, 0x4c, loop);
  finish(rom, "CAPTURE MIRROR");
  return rom;
}
static void test_mirror_and_reentry(void) {
  char lines[600], l2[300], rom_path[700];
  image_line(lines, sizeof lines, 0x7e0100, k_tramp, sizeof k_tramp, "00");
  image_line(l2, sizeof l2, 0x7e2400, k_self, sizeof k_self, NULL);
  strncat(lines, l2, sizeof lines - strlen(lines) - 1);
  uint8_t *rom = mirror_rom();
  const CeModule *mod = build(rom, "mirror", lines, rom_path, sizeof rom_path);
  CHECK(mod != NULL);
  for (unsigned m = 0; mod && m < 3; m++) {
    Pair p = run_pair(rom, mod, k_models[m], 8, 5, "mirror");
    CHECK(p.equal);
    CHECK(p.ri->wram[0x33] >= 4 && p.ri->wram[0x35] >= 4 && p.ri->wram[0x34] >= 4);
    CHECK(p.dump && strstr(p.dump, "S c 000100") && strstr(p.dump, "S i 000100"));   /* G4: compiled at the mirror; rewritten: interpreted */
    CHECK(p.dump && strstr(p.dump, "S c 7e2406") && !strstr(p.dump, "S i 7e2406"));  /* G7: the edge after the self-store runs compiled */
    CHECK(p.rc->exits[CE_EXIT_CODE_WRITE] > 0);
    pair_free(&p);
  }
  free(rom);
}

#ifndef CAPTURE_TEST_BEFORE   /* the failing-before builds (the core as it was) have none of the watch or capture API */
/* ---- capture on vs off ---- */
static int same_run(const CoreRunResult *a, const CoreRunResult *b) {
  return a->ok && b->ok && a->frame_hash == b->frame_hash && a->log_hash == b->log_hash && a->log_entries == b->log_entries && a->clock == b->clock &&
         a->steps == b->steps && a->compiled_steps == b->compiled_steps && a->interp_steps == b->interp_steps;
}
static void on_off(const uint8_t *rom, size_t len, const CeModule *mod, const char *what) {
  for (unsigned m = 0; m < 3; m++)
    for (int compiled = 0; compiled < 2; compiled++) {
      if (compiled && !mod) continue;
      CoreRunResult *off = calloc(1, sizeof *off), *on = calloc(1, sizeof *on);
      FILE *t0 = tmpfile(), *t1 = tmpfile();
      char path[700]; snprintf(path, sizeof path, "%s/cap-%s-%s-%d.json", RC_WORK, what, k_models[m], compiled);
      CoreRunOpts o0 = { .frames = 6, .model = k_models[m] }; o0.module = compiled ? mod : NULL; o0.trace = t0;
      CoreRunOpts o1 = o0; o1.trace = t1; o1.capture = path;
      CHECK(core_run_rom(rom, len, &o0, off) == 1 && core_run_rom(rom, len, &o1, on) == 1);
      char *a = slurp(t0), *b = slurp(t1);
      const int same = same_run(off, on) && a && b && a[0] && !strcmp(a, b);
      if (!same) fprintf(stderr, "  [capture on/off %s %s %s] differ: %s\n", what, k_models[m], compiled ? "compiled" : "interpreted", on->fail);
      CHECK(same);
      uint64_t sum = 0; for (unsigned i = 0; i < CAP_C_COUNT; i++) sum += on->capture_classes[i];
      CHECK(sum == on->interp_steps);
      struct stat st; CHECK(stat(path, &st) == 0 && st.st_size > 100);
      FILE *f = fopen(path, "r"); char head[64] = ""; if (f) { if (!fgets(head, sizeof head, f)) head[0] = 0; fclose(f); }
      CHECK(!strncmp(head, "{\"classes\": {", 13));
      free(a); free(b); fclose(t0); fclose(t1); free(off); free(on);
    }
}
static uint8_t *load(const char *path, size_t *len) {
  FILE *f = fopen(path, "rb"); if (!f) return NULL;
  fseek(f, 0, SEEK_END); const long n = ftell(f); fseek(f, 0, SEEK_SET);
  uint8_t *b = malloc((size_t)n);
  if (!b || fread(b, 1, (size_t)n, f) != (size_t)n) { free(b); b = NULL; }
  fclose(f); *len = (size_t)n;
  return b;
}
static void test_capture_on_off(void) {
  char rom_path[700], lines[600], l2[400], cmd[1400];
  image_line(lines, sizeof lines, 0x7e2000, k_img_i, sizeof k_img_i, NULL);
  image_line(l2, sizeof l2, 0x7e3000, k_img_j, sizeof k_img_j, NULL);
  strncat(lines, l2, sizeof lines - strlen(lines) - 1);
  for (int path = 0; path < P_N; path++) {
    uint8_t *rom = track_rom(path);
    char sub[32]; snprintf(sub, sizeof sub, "track%d", path);
    on_off(rom, ROM_SIZE, build(rom, sub, lines, rom_path, sizeof rom_path), sub);
    free(rom);
  }
  image_line(lines, sizeof lines, 0x7e0100, k_tramp, sizeof k_tramp, "00");
  image_line(l2, sizeof l2, 0x7e2400, k_self, sizeof k_self, NULL);
  strncat(lines, l2, sizeof lines - strlen(lines) - 1);
  uint8_t *rom = mirror_rom();
  on_off(rom, ROM_SIZE, build(rom, "mirror", lines, rom_path, sizeof rom_path), "mirror");
  free(rom);
  /* the capture ROM (Python-assembled), built without images: its RAM code is interpreted and captured */
  snprintf(cmd, sizeof cmd, "python3 -I %s/tests/newcore/capture_roms.py %s/caprom > %s/caprom.log 2>&1", IH_ROOT, RC_WORK, RC_WORK);
  mkdir(RC_WORK, 0755);
  CHECK(system(cmd) == 0);
  char p2[700]; snprintf(p2, sizeof p2, "%s/caprom/capture.sfc", RC_WORK);
  size_t n = 0; uint8_t *cr = load(p2, &n);
  CHECK(cr && n == ROM_SIZE);
  if (cr) {
    /* with the roots a capture finds for its entry misses (the E=1 one too, $C220 INC dp; RTS: a named model runs its own behavior) */
    char roots[700], args[1000]; snprintf(roots, sizeof roots, "%s/caprom-roots.txt", RC_WORK);
    FILE *rf = fopen(roots, "w"); CHECK(rf != NULL);
    if (rf) { fputs("80C210:1:1:0\n00C200:0:1:0\n00C220:1:1:1\n", rf); fclose(rf); }
    snprintf(args, sizeof args, "--analyzer-arg=--all-cfg-roots --analyzer-arg=--unproven-calls --roots %s", roots);
    s_build_args = args;
    const CeModule *mod = build(cr, "caprom-build", "", rom_path, sizeof rom_path);
    s_build_args = "";
    CHECK(mod != NULL);
    for (unsigned m = 0; m < 3 && mod; m++) {   /* compiled == interpreted */
      Pair p = run_pair(cr, mod, k_models[m], 8, 5, "caprom");
      if (!p.equal) fprintf(stderr, "  [caprom %s] compiled != interpreted: %s\n", k_models[m], p.rc->fail);
      CHECK(p.equal && p.rc->compiled_steps > 0);
      pair_free(&p);
    }
    on_off(cr, n, mod, "caprom");
    /* the program ran every part: its counters moved */
    CoreRunResult *ri = calloc(1, sizeof *ri);
    CoreRunOpts oi = { .frames = 8, .model = "bsnes" };
    CHECK(core_run_rom(cr, n, &oi, ri) == 1 && ri->ok);
    for (unsigned a = 0x40; a <= 0x4c; a++) if (a != 0x49) { if (ri->wram[a] < 3) fprintf(stderr, "  caprom: $%02x = %u\n", a, ri->wram[a]); CHECK(ri->wram[a] >= 3); }
    free(ri); free(cr);
  }
}

/* ---- a state load notifies the watcher; (the core as it was) has none of the watch API */
/* ---- a state load notifies the watcher; ce_wram_written(ALL) bumps every range ---- */
typedef struct Buf { SaveLoadInfo sli; uint8_t *p; size_t n, cap, pos; } Buf;
static void buf_func(SaveLoadInfo *s, void *d, size_t n) {
  Buf *b = (Buf *)s;
  if (s->loading) { if (b->pos + n <= b->n) memcpy(d, b->p + b->pos, n); else g_fail++; b->pos += n; return; }
  if (b->n + n > b->cap) { b->cap = (b->n + n) * 2; b->p = realloc(b->p, b->cap); }
  memcpy(b->p + b->n, d, n); b->n += n;
}
static unsigned g_loads, g_writes;
static void watch(void *ctx, uint32_t off, unsigned kind, uint32_t src) { (void)ctx; (void)src; if (off == CORE_WRAM_ALL && kind == CORE_WK_LOAD) g_loads++; else g_writes++; }
static int dummy_run(CeCtx *x, uint32_t label) { (void)x; (void)label; return CE_EXIT_NO_ENTRY; }
static void test_state_load(void) {
  uint8_t *rom = calloc(0x10000, 1);
  rom[0] = 0x80; rom[1] = 0xfe;                               /* BRA * */
  CoreBoard *b = calloc(1, sizeof *b); CoreScpu *c = calloc(1, sizeof *c); CorePpu *p = calloc(1, sizeof *p); CoreSched *s = calloc(1, sizeof *s);
  const ShapeModel *m = shape_model_find("bsnes");
  CHECK(core_board_init(b, CART_LOROM, rom, 0x10000, 0) && core_scpu_init(c, &b->bus, m) && core_ppu_init(p, m));
  core_sched_init(s); core_sched_add(s, &c->part, &c->log); core_sched_add(s, &p->part, &p->log);
  core_board_attach_scpu(b, c); core_board_attach_ppu(b, p); core_board_attach_sched(b, s);
  core_scpu_set_pc(c, 0x008000);
  static const uint8_t bytes[2] = { 0xea, 0x6b };
  static const CeRange rg[2] = { { 0x7e2000, 2, bytes, NULL }, { 0x000400, 2, bytes, NULL } };
  static const char *const models[1] = { "bsnes" };
  CePair pair = { "bsnes", "bsnes", shape65_hash(c->table) };   /* the module is bound only under a pair it lists, with this build's table hash */
  static uint64_t rules_hash[1];
  rules_hash[0] = ir_hash(&insn_rules_bsnes);
  const CeModule mod = { CE_ABI, "t", dummy_run, NULL, 0, NULL, 0, NULL, NULL, rg, 2, models, models, 1, -1, &pair, 1, rules_hash };
  CeCtx *x = calloc(1, sizeof *x);
  CHECK(ce_bind(x, &mod, s, &s->member[0], c));
  const uint8_t *bits = ce_wram_code_bits(x);
  CHECK(bits && (bits[0x2000 >> 3] & 1) && (bits[0x400 >> 3] & 1) && !(bits[0x2002 >> 3] & 4));
  core_board_watch_wram(b, bits, watch, NULL);
  b->bus.write(b, 0x7e2001, 0x00); b->bus.write(b, 0x7e2002, 0x00); b->bus.write(b, 0x000401, 0x00);   /* two watched bytes, one not */
  CHECK(g_writes == 2);
  Buf sv; memset(&sv, 0, sizeof sv); sv.sli.func = buf_func;
  for (int i = 0; i < 4; i++) core_scpu_step(s, &s->member[0], c);
  CHECK(core_sched_saveload(s, &sv.sli));
  CHECK(g_loads == 0);
  Buf ld = sv; ld.sli.loading = 1; ld.pos = 0;
  CHECK(core_sched_saveload(s, &ld.sli));
  CHECK(g_loads == 1);
  const uint32_t g0 = x->gen[0], g1 = x->gen[1];
  ce_wram_written(x, 0xffffffffu);
  CHECK(x->gen[0] == g0 + 1 && x->gen[1] == g1 + 1);
  ce_wram_written(x, 0x401);
  CHECK(x->gen[1] == g1 + 2 && x->gen[0] == g0 + 1);
  ce_unbind(x); free(x); free(sv.p);
  core_scpu_free(c); core_ppu_free(p); core_board_free(b); free(b); free(c); free(p); free(s); free(rom);
}

#endif

int main(void) {
#ifndef CAPTURE_TEST_BEFORE
  test_state_load();
#endif
  test_tracking();
  test_mirror_and_reentry();
#ifndef CAPTURE_TEST_BEFORE
  test_capture_on_off();
#endif
  if (g_fail) { fprintf(stderr, "core capture: %d failures\n", g_fail); return 1; }
  printf("core capture: ok\n");
  return 0;
}
