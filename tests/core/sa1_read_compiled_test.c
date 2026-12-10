#define _POSIX_C_SOURCE 200809L
/* The tiers on an SA-1 board, where the S-CPU reads what the SA-1 writes and the SA-1's contention reads the S-CPU's cycles: the compiled run
 * (every member an instruction) and the run with merged blocks equal the interpreted run. A merged block there keeps the S-CPU's current-block
 * record (spec 6.15, core_block_record.h): it is published with its recorded cycles, and an access of SA-1 space cuts it (the prefix up to the
 * last edge at or before the access, inside the member when that is where it falls, option A of spec 4.6; the block resumes from that edge). A
 * synthetic SA-1 ROM (assembled here, no game data) through tools/newcore_build.py, eight rounds: the S-CPU starts the SA-1 (I-RAM $3011) with a
 * delay n ($3010), the SA-1 waits n, writes a flag to I-RAM $3000, waits n again and writes one to BW-RAM $6000 (a read at the composition's
 * speed); the S-CPU polls each, storing the iteration that saw it in WRAM $20+i / $40+i. Checks per (behavior, timing) = (bsnes, bsnes), (fpga,
 * fpga), (mesence, mesence): every round ran (the rounds repeat for as long as it runs); the compiled run equals the interpreted run (WRAM, frame,
 * log hash, clock, steps); the merged run's frame, WRAM, clock and steps equal it (its log holds blocks); the merged run cuts and resumes, the
 * last cut at a poll's read, inside the LDA, resuming there. A state saved in a merged run under one pair and loaded into a run under another
 * continues as the run that stayed, cutting blocks again (state_pair.h: the record and CoreScpu.cycles_read survive the pair switch). */
#define RUN_COMPILED_TEST_PARTS_ONLY
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#include "run_compiled_test.c"
#pragma GCC diagnostic pop
#include "state_pair.h"

enum { SA1_ORG = 0x8800, TABLE = 0x8f00, ROUNDS = 8 };
static uint8_t *make_sa1_read_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  Asm s = { rom, 0x8000, 0 };
  sta(&s, (uint8_t)SA1_ORG, 0x2203); sta(&s, (uint8_t)(SA1_ORG >> 8), 0x2204);   /* CRV */
  sta(&s, 0x80, 0x2226); sta(&s, 0xff, 0x2229);                       /* the S-CPU's BW-RAM and I-RAM writes */
  e3(&s, 0x9c, 0x3011);                                               /* STZ $3011 */
  e3(&s, 0x9c, 0x2200);                                               /* STZ $2200: the SA-1 runs */
  e2(&s, 0xa0, 0x00);                                                 /* LDY #0 */
  const uint16_t outer = here(&s);
  e3(&s, 0x9c, 0x3000); e3(&s, 0x9c, 0x6000);                         /* STZ $3000; STZ $6000 */
  e3(&s, 0xb9, TABLE); e3(&s, 0x8d, 0x3010);                          /* LDA table,Y; STA $3010 */
  sta(&s, 0x01, 0x3011);                                              /* go */
  e2(&s, 0xa2, 0x00);
  const uint16_t p1 = here(&s);
  e1(&s, 0xe8); e3(&s, 0xad, 0x3000); br(&s, 0xf0, p1);              /* INX; LDA $3000; BEQ */
  e1(&s, 0x8a); e3(&s, 0x99, 0x0020);                                 /* TXA; STA $0020,Y */
  e2(&s, 0xa2, 0x00);
  const uint16_t p2 = here(&s);
  e1(&s, 0xe8); e3(&s, 0xad, 0x6000); br(&s, 0xf0, p2);              /* INX; LDA $6000; BEQ */
  e1(&s, 0x8a); e3(&s, 0x99, 0x0040);                                 /* TXA; STA $0040,Y */
  e1(&s, 0xc8); e2(&s, 0xc0, ROUNDS); br(&s, 0xd0, outer);            /* INY; CPY #8; BNE */
  e2(&s, 0xa0, 0x00); br(&s, 0x80, outer);                            /* LDY #0; BRA: the rounds again (the S-CPU keeps polling: the pair switch case) */
  Asm a = { rom + (SA1_ORG - 0x8000), SA1_ORG, 0 };
  sta(&a, 0xff, 0x222a); sta(&a, 0x80, 0x2227);                       /* the SA-1's I-RAM and BW-RAM writes */
  const uint16_t w = here(&a);
  e3(&a, 0xad, 0x3011); br(&a, 0xf0, w);                              /* wait for go */
  e3(&a, 0x9c, 0x3011);
  e3(&a, 0xac, 0x3010); const uint16_t d1 = here(&a); e1(&a, 0x88); br(&a, 0xd0, d1);   /* LDY $3010; DEY; BNE */
  e2(&a, 0xa9, 0x5a); e3(&a, 0x8d, 0x3000);
  e3(&a, 0xac, 0x3010); const uint16_t d2 = here(&a); e1(&a, 0x88); br(&a, 0xd0, d2);
  e3(&a, 0x8d, 0x6000);
  e3(&a, 0x4c, w);
  for (unsigned i = 0; i < ROUNDS; i++) rom[TABLE - 0x8000 + i] = (uint8_t)(200 + i);
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE SA1 READ CE     ", 21);
  h[0x15] = 0x23; h[0x16] = 0x35; h[0x17] = 0x06; h[0x18] = 0x03; h[0x19] = 0x01; h[0x1a] = 0x00; h[0x1b] = 0x00;   /* SA-1, 64 KiB, 8 KiB BW-RAM */
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;
  h[0x1c] = 0xff; h[0x1d] = 0xff; h[0x1e] = 0; h[0x1f] = 0;
  uint32_t sum = 0; for (unsigned i = 0; i < ROM_SIZE; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}

static void test_tiers(const char *model, const uint8_t *rom, const CeModule *mod) {
  enum { N = 2 };
  setenv("SNESRECOMP_EXEC_MODEL", model, 1);
  CoreRunResult *ri = calloc(1, sizeof *ri), *rc = calloc(1, sizeof *rc), *rm = calloc(1, sizeof *rm);
  CoreRunOpts oi = { .frames = N, .model = model };
  CoreRunOpts oc = { .frames = N, .model = model }; oc.module = mod; oc.merged = 0;
  CoreRunOpts om = { .frames = N, .model = model }; om.module = mod; om.merged = 1;
  CHECK(core_run_rom(rom, ROM_SIZE, &oi, ri) == 1 && ri->ok && ri->compiled_steps == 0);
  CHECK(core_run_rom(rom, ROM_SIZE, &oc, rc) == 1 && rc->ok);
  CHECK(core_run_rom(rom, ROM_SIZE, &om, rm) == 1 && rm->ok);
  if (!ri->ok || !rc->ok || !rm->ok) fprintf(stderr, "  [%s] a run failed: %s / %s / %s\n", model, ri->fail, rc->fail, rm->fail);
  const CoreRunResult *const rs[3] = { ri, rc, rm };
  static const char *const tier[3] = { "interpreted", "compiled", "merged" };
  for (unsigned k = 0; k < 3; k++) {
    const uint8_t *w = rs[k]->wram;
    printf("  [behavior %s, timing %s, %s] polls that saw the flag: I-RAM", model, model, tier[k]);
    for (unsigned i = 0; i < ROUNDS; i++) printf(" %u", w[0x20 + i]);
    printf(", BW-RAM");
    for (unsigned i = 0; i < ROUNDS; i++) printf(" %u", w[0x40 + i]);
    printf("\n");
    for (unsigned i = 0; i < ROUNDS; i++) CHECK(w[0x20 + i] > 10 && w[0x40 + i] > 10);
    CHECK(memcmp(w + 0x20, ri->wram + 0x20, ROUNDS) == 0 && memcmp(w + 0x40, ri->wram + 0x40, ROUNDS) == 0);
  }
  CHECK(rc->compiled_steps > 0 && rm->compiled_steps > 0 && rm->blocks > 0);
  CHECK(rc->frame_hash == ri->frame_hash && rc->wram_hash == ri->wram_hash && rc->log_hash == ri->log_hash && rc->clock == ri->clock && rc->steps == ri->steps);
  CHECK(rm->frame_hash == ri->frame_hash && rm->wram_hash == ri->wram_hash && rm->clock == ri->clock && rm->steps == ri->steps);
  printf("  [behavior %s, timing %s] compiled (%llu of %llu steps) == interpreted (log %016llx); merged: %llu blocks, frame, WRAM, clock and steps equal\n",
         model, model, (unsigned long long)rc->compiled_steps, (unsigned long long)rc->steps, (unsigned long long)ri->log_hash, (unsigned long long)rm->blocks);
  /* the record's cuts: every poll's read of SA-1 space cuts its block (INX; LDA abs; BEQ: the LDA, member 1, at its data read, cycle 3); the prefix
   * goes to the LDA's last edge at or before the read's point, inside it; the block resumes in the LDA from that edge, then merged at the BEQ */
  printf("  [behavior %s, timing %s] merged: %llu cuts (%llu inside the cut member), %llu resumes; last cut: member %u cycle %u, published to +%llu (member starts +%llu), resumes in member %u\n",
         model, model, (unsigned long long)rm->block_cuts, (unsigned long long)rm->cuts_inside, (unsigned long long)rm->block_resumes, rm->cut_member, rm->cut_cycle,
         (unsigned long long)rm->cut_published, (unsigned long long)rm->cut_member_start, rm->resume_member);
  CHECK(rm->block_cuts > 0 && rm->block_resumes > 0 && rm->cuts_inside > 0);
  CHECK(rm->cut_member == 1 && rm->cut_cycle == 3 && rm->resume_member == 1 && rm->cut_published > rm->cut_member_start && rm->cut_member_start > 0);
  free(ri); free(rc); free(rm);
}

int main(void) {
  uint8_t *rom = make_sa1_read_rom();
  char rom_path[600];
  const CeModule *mod = build_module(rom, rom_path, sizeof rom_path, "build", NULL);
  CHECK(mod != NULL);
  if (mod) {
    test_tiers("bsnes", rom, mod); test_tiers("fpga", rom, mod); test_tiers("mesence", rom, mod);
    /* a state saved merged under one pair, loaded into a run under another: the record and cycles_read come back with the rebuilt S-CPU */
    sp_merged = 1;
    unsetenv("SNESRECOMP_EXEC_MODEL");
    state_pair_switch("SA-1 merged (bsnes, bsnes) state", "bsnes", "bsnes", "bsnes", "fpga", mod, rom, ROM_SIZE, 2, 1, 2);
    state_pair_switch("SA-1 merged (mesence, mesence) state", "mesence", "mesence", "mesence", "bsnes", mod, rom, ROM_SIZE, 1, 2, 2);
  }
  free(rom);
  printf("core sa1 read compiled: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail != 0;
}
