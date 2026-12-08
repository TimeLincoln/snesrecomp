/* Part 2 of the S-CPU block merge on an SA-1 board (designs/central-queue.md, 2026-12-08): the SA-1 run mode "run until X" stops at the
 * instruction boundary at or after the S-CPU IRQ raise, and the copy of the S-CPU's log it keeps is cut back after a boundary of a
 * published block (a pop): the entries after the boundary go, the anticipated fetch there is the anticipated fetch again, and the
 * result equals a log into which the later instructions were never published. The core is included to compare the ring. */
#include "../../runner/src/snes/sa1.c"

uint32_t snes_saveload_get_version(void) { return 13; }
int g_tier2_capture_active;
void tier2_capture_cpu_instruction(uint8_t processor, uint32_t pc, uint8_t mx,
                                   uint8_t e, unsigned cycles) {
  (void)processor; (void)pc; (void)mx; (void)e; (void)cycles;
}

static int fails;
static void check(int ok, const char *what) {
  if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}
static uint32_t seed = 0x2545f491;
static uint32_t rng(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }

static int same_ring(const Sa1 *a, const Sa1 *b) {
  if (a->cpu_ring_count != b->cpu_ring_count || a->cpu_ring_first != b->cpu_ring_first || a->has_predicted != b->has_predicted ||
      a->cpu_ring_last_bus != b->cpu_ring_last_bus || memcmp(a->cpu_ring_on, b->cpu_ring_on, sizeof a->cpu_ring_on) != 0) return 0;
  for (uint32_t i = a->cpu_ring_first; i < a->cpu_ring_count; i++) {
    const Sa1CpuCycle *x = &a->cpu_ring[i % SA1_CPU_RING], *y = &b->cpu_ring[i % SA1_CPU_RING];
    if (x->start != y->start || x->end != y->end || x->kind != y->kind || x->address != y->address || x->predicted != y->predicted ||
        x->pk != y->pk || x->pn != y->pn || x->hole != y->hole || x->pmask != y->pmask || memcmp(x->before, y->before, sizeof x->before) != 0)
      return 0;
  }
  return 1;
}

/* one instruction as the per-instruction path publishes it: the anticipated fetch (its first cycle), then its pattern */
typedef struct { Sa1Pattern p; uint32_t addr[SA1_PATTERN_MAX]; } Insn;
static void make_insn(Insn *in) {
  memset(&in->p, 0, sizeof in->p);
  in->p.n = (uint8_t)(2 + rng() % 4);
  for (unsigned k = 0; k < in->p.n; k++) {
    in->p.len[k] = (uint8_t)(rng() % 2 ? 6 : 8); in->p.mem[k] = (uint8_t)(rng() % 3); in->p.own += in->p.len[k];
    in->addr[k] = 0x008000 + (rng() % 0x4000);
  }
  in->p.first_addr = in->addr[0]; in->p.last_addr = in->addr[in->p.n - 1]; in->p.addr = in->addr;
}
static void publish(Sa1 *s, uint64_t t, const Insn *in) {
  sa1_note_cpu_cycle(s, t, in->p.len[0], in->addr[0], SA1_CPU_CYCLE_NEXT);   /* what the previous instruction's end anticipated */
  sa1_note_cpu_pattern(s, t, &in->p);
}

int main(void) {
  static uint8_t rom[0x100000], bw[0x8000], rom2[0x100000], bw2[0x8000];
  memset(rom, 0xea, sizeof rom); memset(rom2, 0xea, sizeof rom2);

  /* the cut: a block of n instructions published whole, cut after instruction k; a log that only had 0..k published, with the
   * anticipated fetch of k+1 at the end, is the same log */
  for (unsigned round = 0; round < 200; round++) {
    Sa1 *full = sa1_create(rom, sizeof rom, bw, sizeof bw), *ref = sa1_create(rom2, sizeof rom2, bw2, sizeof bw2);
    full->io.sa1_reset = ref->io.sa1_reset = false;
    uint64_t t = 5000 + 8 * (rng() % 50);
    for (unsigned i = 0; i < 3; i++) {   /* some earlier history */
      Insn in; make_insn(&in);
      publish(full, t, &in); publish(ref, t, &in); t += in.p.own;
    }
    const unsigned n = 2 + rng() % 8, k = rng() % (n - 1);
    uint64_t starts[16];
    Insn ins[16];
    for (unsigned i = 0; i < n; i++) { make_insn(&ins[i]); starts[i] = t; publish(full, t, &ins[i]); if (i <= k) publish(ref, t, &ins[i]); t += ins[i].p.own; }
    sa1_note_cpu_cycle(full, t, 8, 0x008100, SA1_CPU_CYCLE_NEXT);   /* the block's own anticipated successor */
    const uint64_t cut = starts[k + 1];
    sa1_note_cpu_cycle(ref, cut, ins[k + 1].p.len[0], ins[k + 1].addr[0], SA1_CPU_CYCLE_NEXT);
    sa1_q_drain(full); sa1_q_drain(ref);
    check(!same_ring(full, ref), "the whole block differs from the cut one");
    check(sa1_log_cut_after(full, cut), "the cut finds the anticipated fetch's entry");
    check(same_ring(full, ref), "after the cut the ring is the one of a log that never had the later instructions");
    /* the log goes on from the cut as it would have: the entry the S-CPU appends there cuts the anticipated fetch in both */
    sa1_note_cpu_cycle(full, cut - 2, 6, 0x000100, SA1_CPU_CYCLE_BUS); sa1_note_cpu_cycle(ref, cut - 2, 6, 0x000100, SA1_CPU_CYCLE_BUS);
    sa1_q_drain(full); sa1_q_drain(ref);
    check(same_ring(full, ref), "and goes on equal");
    check(!sa1_log_cut_after(full, 1), "no entry starts there: nothing is cut");
    sa1_destroy(full); sa1_destroy(ref);
  }

  /* run until the raise: the run ends at the instruction boundary after the SA-1 raises its S-CPU IRQ flag, not at its target */
  {
    static AnnounceChannel link;
    static uint8_t rom3[0x100000], bw3[0x8000];
    memset(rom3, 0xea, sizeof rom3);
    const uint8_t code[] = {0xea, 0xea, 0xa9, 0x80, 0x8d, 0x09, 0x22, 0xea, 0xea, 0xea};   /* NOP NOP LDA #$80 STA $2209 NOP... */
    memcpy(rom3, code, sizeof code);
    Sa1 *s = sa1_create(rom3, sizeof rom3, bw3, sizeof bw3);
    memset(&link, 0, sizeof link);
    sa1_set_link(s, &link);
    s->io.sa1_reset = false;
    s->cpu->k = 0; s->cpu->pc = 0x8000; s->cpu->e = 0; s->cpu->mf = 1; s->cpu->xf = 1; s->cpu->i = 1;
    io_write_cpu(s, 0x2201, 0x80);   /* the S-CPU enables the line */
    const uint64_t target = 200000;
    const uint8_t r = sa1_run_until(s, target, SA1_UNTIL_RAISE);
    check(r == SA1_UNTIL_RAISE, "the run stopped at the raise");
    check(s->master_clock < target && s->cpu->pc == 0x8007, "the SA-1 stopped at the instruction boundary after the STA");
    check(link.count == 1 && link.e[link.head].value == 1 && link.e[link.head].time <= s->master_clock && link.e[link.head].time > 0, "the raise is announced at the SA-1's clock");
    const uint64_t at = s->master_clock;
    check(sa1_run_until(s, target, SA1_UNTIL_RAISE) == 0 && s->master_clock + 8 >= target, "the line is up already: the next run reaches its target");
    check(at < s->master_clock, "and goes on");
    sa1_destroy(s);
  }
  /* run until a watched write: the run ends at the instruction boundary after the first SA-1 write into a watched range, and announces it */
  {
    static AnnounceChannel link; static uint8_t rom5[0x100000], bw5[0x8000];
    memset(rom5, 0xea, sizeof rom5);
    /* NOP; LDA #$11; STA $3100 (outside); LDA #$5a; STA $3010 (watched); NOP; STA $6004 (after) */
    const uint8_t code[] = {0xea, 0xa9, 0x11, 0x8d, 0x00, 0x31, 0xa9, 0x5a, 0x8d, 0x10, 0x30, 0xea, 0x8d, 0x04, 0x60, 0xea};
    memcpy(rom5, code, sizeof code);
    Sa1 *s = sa1_create(rom5, sizeof rom5, bw5, sizeof bw5);
    memset(&link, 0, sizeof link);
    sa1_set_link(s, &link);
    s->io.sa1_reset = false;
    s->io.sa1_iram_write_mask = 0xff;
    s->cpu->k = 0; s->cpu->pc = 0x8000; s->cpu->e = 0; s->cpu->mf = 1; s->cpu->xf = 1; s->cpu->i = 1;
    const Sa1Watch w[2] = {{SA1_WATCH_IRAM, 0x10, 0x14}, {SA1_WATCH_BWRAM, 0x100, 0x110}};
    sa1_watch_set(s, w, 2);
    const uint64_t target = 200000;
    check(sa1_run_until(s, target, SA1_UNTIL_RAISE) == 0, "a watch without the write condition does not stop the run");
    check(link.count == 0, "and announces nothing");
    sa1_destroy(s);
    s = sa1_create(rom5, sizeof rom5, bw5, sizeof bw5);
    memset(&link, 0, sizeof link);
    sa1_set_link(s, &link);
    s->io.sa1_reset = false;
    s->io.sa1_iram_write_mask = 0xff;
    s->cpu->k = 0; s->cpu->pc = 0x8000; s->cpu->e = 0; s->cpu->mf = 1; s->cpu->xf = 1; s->cpu->i = 1;
    sa1_watch_set(s, w, 2);
    const uint8_t r = sa1_run_until(s, target, SA1_UNTIL_WRITE);
    check(r == SA1_UNTIL_WRITE, "the run stopped at the watched write");
    check(s->cpu->pc == 0x800b && s->master_clock < target, "at the instruction boundary after the STA, not at the target");
    check(link.count == 1 && link.e[link.head].what == ANN_SA1W && link.e[link.head].value == 0x5a &&
          link.e[link.head].aux == (((uint64_t)SA1_WATCH_IRAM << 24) | 0x10) && link.e[link.head].time > 0 && link.e[link.head].time <= s->master_clock,
          "announced: the byte, the space and offset, the SA-1's clock at the write");
    check(s->iram[0x100] == 0x11 && s->iram[0x10] == 0x5a, "the write itself was made");
    link.count = 0;
    check(sa1_run_until(s, target, SA1_UNTIL_WRITE) == 0 && link.count == 0, "the unwatched stores that follow do not stop it");
    sa1_destroy(s);
  }

  /* a raise before, inside and after a published block of instructions: the SA-1 runs to the block end stopping at its raise; the take edge is
   * the first instruction boundary at or after the raise (before the block: the line is up when it starts, no stop; after it: no stop); the
   * entries after the take edge are cut and the log equals one that never had them */
  for (unsigned where = 0; where < 3; where++) {
    static AnnounceChannel link; static uint8_t rom5[0x100000], bw5[0x8000], rom6[0x100000], bw6[0x8000];
    memset(rom5, 0xea, sizeof rom5); memset(rom6, 0xea, sizeof rom6);
    const uint8_t code[] = {0xa9, 0x80, 0x8d, 0x09, 0x22, 0xea, 0xea, 0xea};   /* LDA #$80, STA $2209 after 200 NOPs */
    memcpy(rom5 + 200, code, sizeof code);
    Sa1 *s = sa1_create(rom5, sizeof rom5, bw5, sizeof bw5), *full = sa1_create(rom5, sizeof rom5, bw5, sizeof bw5), *ref = sa1_create(rom6, sizeof rom6, bw6, sizeof bw6);
    memset(&link, 0, sizeof link);
    sa1_set_link(s, &link);
    s->io.sa1_reset = full->io.sa1_reset = ref->io.sa1_reset = false;
    s->cpu->k = 0; s->cpu->pc = 0x8000; s->cpu->e = 0; s->cpu->mf = 1; s->cpu->xf = 1; s->cpu->i = 1;
    io_write_cpu(s, 0x2201, 0x80);
    /* where the raise falls: measure it with a free run */
    const uint64_t raise_at = (sa1_run_until(s, 400000, SA1_UNTIL_RAISE), link.e[link.head].time);
    sa1_destroy(s);
    s = sa1_create(rom5, sizeof rom5, bw5, sizeof bw5);
    memset(&link, 0, sizeof link); sa1_set_link(s, &link); s->io.sa1_reset = false;
    s->cpu->k = 0; s->cpu->pc = 0x8000; s->cpu->e = 0; s->cpu->mf = 1; s->cpu->xf = 1; s->cpu->i = 1;
    io_write_cpu(s, 0x2201, 0x80);
    const unsigned n = 6;
    Insn ins[6];
    uint64_t starts[6], ends[6], t = where == 0 ? raise_at + 100 : where == 1 ? raise_at - 20 : raise_at - 600;
    const uint64_t i0 = t;
    for (unsigned i = 0; i < n; i++) { make_insn(&ins[i]); starts[i] = t; publish(full, t, &ins[i]); t += ins[i].p.own; ends[i] = t; }
    const uint64_t block_end = t;
    sa1_note_cpu_cycle(full, t, 8, 0x008100, SA1_CPU_CYCLE_NEXT);
    sa1_q_drain(full);
    if (where == 0) {   /* before the block: the SA-1 has raised by the block's start, the line is up and announced: the block is not probed */
      check(sa1_run_until(s, i0, SA1_UNTIL_RAISE) == SA1_UNTIL_RAISE && link.e[link.head].time <= i0, "raise before the block: seen by a run to the block's start");
      sa1_destroy(s); sa1_destroy(full); sa1_destroy(ref);
      continue;
    }
    const uint8_t r = sa1_run_until(s, block_end, SA1_UNTIL_RAISE);
    unsigned kk = n;
    if (r == SA1_UNTIL_RAISE) { kk = 0; while (kk < n && ends[kk] < link.e[link.head].time) kk++; }
    if (where == 2) check(r == 0 && link.count == 0 && s->master_clock + 8 >= block_end, "raise after the block: no stop inside it, the run reaches the block end");
    if (where == 1) {
      check(r == SA1_UNTIL_RAISE && link.e[link.head].time >= i0 && link.e[link.head].time <= block_end, "raise inside the block: the run stopped at it");
      check(kk < n && (kk == 0 || ends[kk - 1] < link.e[link.head].time) && ends[kk] >= link.e[link.head].time, "the take edge is the first boundary at or after the raise");
      if (kk + 1 < n) {
        for (unsigned i = 0; i <= kk; i++) publish(ref, starts[i], &ins[i]);
        sa1_note_cpu_cycle(ref, starts[kk + 1], ins[kk + 1].p.len[0], ins[kk + 1].addr[0], SA1_CPU_CYCLE_NEXT);
        sa1_q_drain(ref);
        check(sa1_log_cut_after(full, starts[kk + 1]), "the cut after the take edge finds its entry");
        check(same_ring(full, ref), "the instructions after the take edge are gone: the log is the one that never had them");
      }
    }
    sa1_destroy(s); sa1_destroy(full); sa1_destroy(ref);
  }
  /* no raise: a run to the target ends at the target, whatever the conditions */
  {
    static AnnounceChannel link; static uint8_t rom4[0x100000], bw4[0x8000];
    memset(rom4, 0xea, sizeof rom4);
    Sa1 *s = sa1_create(rom4, sizeof rom4, bw4, sizeof bw4);
    memset(&link, 0, sizeof link);
    sa1_set_link(s, &link);
    s->io.sa1_reset = false;
    s->cpu->k = 0; s->cpu->pc = 0x8000; s->cpu->e = 0; s->cpu->mf = 1; s->cpu->xf = 1;
    check(sa1_run_until(s, 5000, SA1_UNTIL_RAISE) == 0 && s->master_clock + 8 >= 5000 && link.count == 0, "no raise: the run reaches the target (an instruction in flight at it stays partial)");
    sa1_destroy(s);
  }
  if (!fails) puts("sa1_cut_test: ok");
  return fails ? 1 : 0;
}
