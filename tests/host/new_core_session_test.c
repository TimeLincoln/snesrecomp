/* The new core's session in the desktop host (designs/host-video.md step B): host_main.c's NewCoreSessionMain, as `--new-core-run ROM` runs
 * it, on SDL's offscreen video driver (no window on screen, no audio device). The ROM is video_test.c's synthetic one (no game data).
 *   1. a session of N host frames (--exit-at-frame N): N fields; g_my_pixels holds field N's picture, equal to core_run_rom_video's;
 *   2. rendering on vs off: the session's frame checksum, log hash, clock and steps equal a core_run_rom run of N fields without host video;
 *   3. headless capture (--capture-out, --capture-size 256x224) through the session: one PNG per host frame, each the presented picture,
 *      the same field's (a field's picture arrives inside the core_run_field that runs it), equal to core_run_rom_video's pictures;
 *   4. input: tests/core/input_rom.h's ROM (both pads read every field, by the auto-joypad read and by $4016/$4017) driven by --input-script
 *      (pads 1 and 2): every field's record equals what the script's word for that host frame gives; the keyboard's controller keys reach the
 *      guest's input word in the session (HandleCommand no longer drops them);
 *   5. sound: tests/core/tone_rom.h's ROM (a 1001.25 Hz square wave through the S-DSP) with --capture-wav: the WAV holds the capture's
 *      frames for N host frames (HeadlessCapture_AudioFramesFor), it is not silent, and its tone is the ROM's (sign changes per second);
 *      with the audio device on (SDL's dummy driver: nothing reaches the speakers), the device consumed the session's samples. */
#include "desktop/host_main.c"
#define CORE_VIDEO_TEST_SCENES_ONLY
#define CORE_VIDEO_TEST_NO_STUBS
#define g_fail g_test_fail   /* host_main.c has its own g_fail */
#include "../core/video_test.c"
#include "../core/input_rom.h"
#include "../core/tone_rom.h"

static const SnesDesktopHostGame kTestGame = { .display_name = "new core session test" };
static uint64_t pixels_hash(const void *p) { const uint8_t *b = p; uint64_t h = 0xcbf29ce484222325ull; for (size_t i = 0; i < (size_t)W * H * 4; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

static int run_session_full(const char *rom_path, unsigned frames, const char *capture_dir, const char *input_script, const char *wav) {
  static SnesrecompHostArgs args;
  memset(&args, 0, sizeof args);
  args.rom = rom_path; args.exit_at_frame = frames; args.capture_from = -1; args.capture_to = -1;
  args.capture_out = capture_dir; args.input_script = input_script; args.capture_wav = wav;
  if (capture_dir) { args.capture_width = W; args.capture_height = H; }
  const bool capture = HeadlessCapture_Configure(&args);
  g_new_core_session = true;
  memset(&g_new_core_args, 0, sizeof g_new_core_args);
  g_new_core_args.model = "bsnes";
  return NewCoreSessionMain(&args, capture, "new_core_session_test");
}
static int run_session_with(const char *rom_path, unsigned frames, const char *capture_dir, const char *input_script) {
  return run_session_full(rom_path, frames, capture_dir, input_script, NULL);
}
static int run_session(const char *rom_path, unsigned frames, const char *capture_dir) { return run_session_with(rom_path, frames, capture_dir, NULL); }

/* 5. sound */
enum { NSND = 40 };
static void test_sound(void) {
  char rpath[] = "/tmp/new_core_tone_rom_XXXXXX", wpath[] = "/tmp/new_core_tone_wav_XXXXXX";
  uint8_t *trom = tone_rom_make();
  int fd = mkstemp(rpath);
  CHECK(fd >= 0 && write(fd, trom, TONE_ROM_SIZE) == TONE_ROM_SIZE); close(fd);
  fd = mkstemp(wpath); close(fd);
  CHECK(run_session_full(rpath, NSND, NULL, NULL, wpath) == 0);
  CHECK(g_new_core_result.ok && g_new_core_result.frames == NSND);
  FILE *f = fopen(wpath, "rb");
  static int16_t pcm[NSND * 2000 * 2];
  uint8_t hdr[44] = { 0 };
  size_t got = 0;
  CHECK(f && fread(hdr, 1, 44, f) == 44);
  if (f) { got = fread(pcm, 4, NSND * 2000, f); fclose(f); }
  unsigned want = 0;
  for (unsigned fr = 1; fr <= NSND; fr++) want += (unsigned)HeadlessCapture_AudioFramesFor(fr);
  const uint32_t rate = (uint32_t)hdr[24] | (uint32_t)hdr[25] << 8 | (uint32_t)hdr[26] << 16 | (uint32_t)hdr[27] << 24;
  CHECK(!memcmp(hdr, "RIFF", 4) && got == want && rate == (uint32_t)HeadlessCapture_AudioRate());
  /* the tone over the last half (the consumer has primed and the servo settled): sign changes per second = 2 x 1001.25 */
  unsigned flips = 0, loud = 0;
  for (size_t i = got / 2; i + 1 < got; i++) { flips += (pcm[2 * i] >= 0) != (pcm[2 * (i + 1)] >= 0); loud += pcm[2 * i] > 500 || pcm[2 * i] < -500; }
  const double hz = got > 2 ? flips / 2.0 * rate / (double)(got - got / 2 - 1) : 0;
  printf("new core session: sound: %zu frames at %u Hz in the WAV, tone %.1f Hz, %u loud samples in the last half\n", got, rate, hz, loud);
  CHECK(loud > (got - got / 2) / 2);
  CHECK(hz > 1001.25 * 0.97 && hz < 1001.25 * 1.03);
  /* the device: SDL's dummy driver (silent) pulls the samples through FillAudioBuffer */
  g_config.enable_audio = 1; g_config.audio_freq = 48000; g_config.audio_samples = 512;
  CHECK(run_session_full(rpath, 30, NULL, NULL, NULL) == 0);
  g_config.enable_audio = 0;
  CHECK(g_new_core_result.ok && g_new_core_audio_consumed > 0);
  printf("new core session: sound: the device consumed %llu native samples in 30 fields\n", (unsigned long long)g_new_core_audio_consumed);
  unlink(rpath); unlink(wpath); free(trom);
}

/* 4. input through the session: the script's word per host frame (pads 1 and 2) */
enum { NIN = 8 };
static void test_input(void) {
  static const char *const script = "1 none\n2 START\n2 2:A\n3 RIGHT+A\n3 2:none\n4 B+Y+L+R\n4 2:SELECT+UP\n5 none\n6 LEFT+X\n6 2:DOWN+B\n7 UP\n8 none\n";
  char rpath[] = "/tmp/new_core_input_rom_XXXXXX", spath[] = "/tmp/new_core_input_script_XXXXXX";
  uint8_t *irom = input_rom_make();
  int fd = mkstemp(rpath);
  CHECK(fd >= 0 && write(fd, irom, INPUT_ROM_SIZE) == INPUT_ROM_SIZE); close(fd);
  fd = mkstemp(spath);
  CHECK(fd >= 0 && write(fd, script, strlen(script)) == (ssize_t)strlen(script)); close(fd);
  CHECK(run_session_with(rpath, NIN, NULL, spath) == 0);
  const CoreRunResult *r = &g_new_core_result;
  CHECK(r->ok && r->frames == NIN);
  /* the words the script gives per host frame (HeadlessCapture_InputWord's layout: pad 1 bits 0-11, pad 2 bits 12-23) */
  static const uint32_t want[NIN] = { 0, 0x008 | 0x100 << 12, 0x180, 0xc03 | 0x014 << 12, 0x014 << 12, 0x240 | 0x021 << 12, 0x010 | 0x021 << 12, 0x021 << 12 };
  unsigned bad = 0;
  for (unsigned k = 0; k + 1 < NIN; k++) {
    char why[160] = "";
    const unsigned b = input_rom_expect(r->wram, k, want[k], k ? want[k - 1] : 0, why);
    if (b && !bad) fprintf(stderr, "  session input: %s\n", why);
    bad += b;
  }
  CHECK(bad == 0);
  unlink(rpath); unlink(spath); free(irom);
  /* the controller keys in the session: HandleCommand passes them to the input word */
  g_new_core_session = true;
  g_input_state = 0;
  HandleCommand(kKeys_Controls + 0, true);
  CHECK(g_input_state == 0x10);   /* kKbdRemap: the first control is Up (bit 4) */
  HandleCommand(kKeys_Controls + 0, false);
  CHECK(g_input_state == 0);
  printf("new core session: input script, %u fields, %u records checked\n", r->frames, NIN - 1);
}

int main(void) {
  setenv("SDL_VIDEODRIVER", "offscreen", 1);
  setenv("SDL_AUDIODRIVER", "dummy", 1);
  g_game = &kTestGame;
  char cwd[] = "/tmp/new_core_session_cwd_XXXXXX";   /* the host writes keybinds.ini beside the program: a scratch directory */
  CHECK(mkdtemp(cwd) != NULL && chdir(cwd) == 0);
  uint8_t *rom = make_rom();
  char path[] = "/tmp/new_core_session_rom_XXXXXX";
  const int fd = mkstemp(path);
  CHECK(fd >= 0 && write(fd, rom, ROM_SIZE) == ROM_SIZE); close(fd);
  /* the reference: core_run_rom_video's pictures, and a run without host video */
  Seen *ref = calloc(1, sizeof *ref);
  CoreRunResult *rv = calloc(1, sizeof *rv), *roff = calloc(1, sizeof *roff);
  CoreRunOpts o = { .frames = NF, .log_head = 16, .model = "bsnes" };
  CoreRunVideo v = { 0, NULL, 0, on_field, ref, NULL };
  CHECK(core_run_rom_video(rom, ROM_SIZE, &o, &v, rv) == 1 && rv->ok);
  CHECK(core_run_rom(rom, ROM_SIZE, &o, roff) == 1 && roff->ok);
  /* 1. the windowed session (offscreen) */
  CHECK(run_session(path, NF, NULL) == 0);
  const CoreRunResult *r = &g_new_core_result;
  CHECK(r->ok && r->frames == NF && g_new_core_picture == NF);   /* field NF's picture, presented in host frame NF (not at close) */
  CHECK(ref->got[NF] && pixels_hash(g_my_pixels) == pixels_hash(ref->px[NF]));
  /* 2. rendering on vs off */
  CHECK(r->frame_hash == roff->frame_hash && r->log_hash == roff->log_hash && r->log_entries == roff->log_entries);
  CHECK(r->clock == roff->clock && r->steps == roff->steps && r->frame_hash == rv->frame_hash);
  /* 3. headless capture through the session */
  g_config.ignore_aspect_ratio = true;   /* a 1:1 present at 256x224, so the canvas holds the picture as drawn */
  g_config.linear_filtering = false;
  char dir[] = "/tmp/new_core_session_cap_XXXXXX";
  CHECK(mkdtemp(dir) != NULL);
  CHECK(run_session(path, NF, dir) == 0);
  CHECK(g_new_core_result.frame_hash == roff->frame_hash);
  unsigned matched = 0;
  for (unsigned f = 1; f <= NF; f++) {
    char png[128]; snprintf(png, sizeof png, "%s/frame_%06u.png", dir, f);
    static uint32_t px[W * H];
    const int got = read_png(png, px);
    CHECK(got);
    /* host frame f presents field f's picture (no field of latency) */
    if (got && f >= 2) { CHECK(!memcmp(px, ref->px[f], sizeof px)); matched++; }
    unlink(png);
  }
  rmdir(dir);
  test_input();
  test_sound();
  unlink(path);
  unlink("keybinds.ini");
  CHECK(chdir("/") == 0 && rmdir(cwd) == 0);
  printf("new core session: %u fields, picture %016llx, frame %016llx, %u captured frames equal\n", r->frames,
         (unsigned long long)pixels_hash(g_my_pixels), (unsigned long long)roff->frame_hash, matched);
  free(ref); free(rv); free(roff); free(rom);
  if (g_fail) { fprintf(stderr, "new core session: %d failures\n", g_fail); return 1; }
  printf("new core session: ok\n");
  return 0;
}
