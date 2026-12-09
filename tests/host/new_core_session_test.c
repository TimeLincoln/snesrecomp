/* The new core's session in the desktop host (designs/host-video.md step B): host_main.c's NewCoreSessionMain, as `--new-core-run ROM` runs
 * it, on SDL's offscreen video driver (no window on screen, no audio device). The ROM is video_test.c's synthetic one (no game data).
 *   1. a session of N host frames (--exit-at-frame N): N fields; g_my_pixels holds field N's picture, equal to core_run_rom_video's;
 *   2. rendering on vs off: the session's frame checksum, log hash, clock and steps equal a core_run_rom run of N fields without host video;
 *   3. headless capture (--capture-out, --capture-size 256x224) through the session: one PNG per host frame, each the presented picture,
 *      the same field's (a field's picture arrives inside the core_run_field that runs it), equal to core_run_rom_video's pictures. */
#include "desktop/host_main.c"
#define CORE_VIDEO_TEST_SCENES_ONLY
#define CORE_VIDEO_TEST_NO_STUBS
#define g_fail g_test_fail   /* host_main.c has its own g_fail */
#include "../core/video_test.c"

static const SnesDesktopHostGame kTestGame = { .display_name = "new core session test" };
static uint64_t pixels_hash(const void *p) { const uint8_t *b = p; uint64_t h = 0xcbf29ce484222325ull; for (size_t i = 0; i < (size_t)W * H * 4; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }

static int run_session(const char *rom_path, unsigned frames, const char *capture_dir) {
  static SnesrecompHostArgs args;
  memset(&args, 0, sizeof args);
  args.rom = rom_path; args.exit_at_frame = frames; args.capture_from = -1; args.capture_to = -1;
  args.capture_out = capture_dir;
  if (capture_dir) { args.capture_width = W; args.capture_height = H; }
  const bool capture = HeadlessCapture_Configure(&args);
  g_new_core_session = true;
  memset(&g_new_core_args, 0, sizeof g_new_core_args);
  g_new_core_args.model = "bsnes";
  return NewCoreSessionMain(&args, capture, "new_core_session_test");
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
