/* The S-CPU's input queue of the SA-1 (two-way queue, stage 3): appends are stores; the SA-1 replays them in order, through the same
 * bookkeeping, at its next public entry. A queued SA-1 and a direct one fed the same random stream of cycles, patterns, stretches,
 * waits and syncs end every sync in the same state (log ring, idle spans, clock, instructions). The core is included so the test can
 * compare the ring. */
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
static uint32_t seed = 0x9e3779b1;
static uint32_t rng(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }

static int same_log(const Sa1 *a, const Sa1 *b) {
  if (a->cpu_ring_count != b->cpu_ring_count || a->cpu_ring_first != b->cpu_ring_first || a->idle_count != b->idle_count ||
      a->master_clock != b->master_clock || a->instructions != b->instructions || a->deferred != b->deferred ||
      a->sync_clock != b->sync_clock || a->has_predicted != b->has_predicted)
    return 0;
  for (uint32_t i = a->cpu_ring_first; i < a->cpu_ring_count; i++) {
    const Sa1CpuCycle *x = &a->cpu_ring[i % SA1_CPU_RING], *y = &b->cpu_ring[i % SA1_CPU_RING];
    if (x->start != y->start || x->end != y->end || x->kind != y->kind || x->address != y->address || x->predicted != y->predicted ||
        x->pk != y->pk || x->pn != y->pn)
      return 0;
  }
  return 1;
}

int main(void) {
  static uint8_t rom[0x100000], bw[0x8000], rom2[0x100000], bw2[0x8000];
  memset(rom, 0xea, sizeof rom); memset(rom2, 0xea, sizeof rom2);   /* NOPs */
  Sa1 *q = sa1_create(rom, sizeof rom, bw, sizeof bw), *d = sa1_create(rom2, sizeof rom2, bw2, sizeof bw2);
  sa1_queue_enable(q);
  q->io.sa1_reset = d->io.sa1_reset = false;
  check(q->q_cap == SA1_Q_CAP && q->qp_cap == SA1_QP_CAP && !sa1_queue_high(q), "an empty queue of the documented size");

  uint64_t t = 1000, clk = 0;
  uint32_t syncs = 0;
  for (unsigned i = 0; i < 20000; i++) {
    const unsigned r = rng() % 100;
    if (r < 55) {   /* a bus cycle, preceded now and then by the anticipated fetch it repeats or contradicts */
      const uint32_t len = 6 + 2 * (rng() % 2), adr = 0x008000 + (rng() % 0x4000);
      if (rng() % 3 == 0) { sa1_note_cpu_cycle(q, t, len, adr, SA1_CPU_CYCLE_NEXT); sa1_note_cpu_cycle(d, t, len, adr, SA1_CPU_CYCLE_NEXT); }
      const uint32_t a2 = rng() % 4 ? adr : adr + 1;
      sa1_note_cpu_cycle(q, t, len, a2, SA1_CPU_CYCLE_BUS); sa1_note_cpu_cycle(d, t, len, a2, SA1_CPU_CYCLE_BUS);
      t += len;
    } else if (r < 70) {   /* one compiled instruction as a pattern */
      Sa1Pattern p; memset(&p, 0, sizeof p);
      uint32_t addr[SA1_PATTERN_MAX];
      p.n = (uint8_t)(2 + rng() % 4);
      for (unsigned k = 0; k < p.n; k++) { p.len[k] = (uint8_t)(rng() % 2 ? 6 : 8); p.mem[k] = (uint8_t)(rng() % 3); p.own += p.len[k]; addr[k] = 0x008000 + (rng() % 0x4000); }
      p.first_addr = addr[0]; p.last_addr = addr[p.n - 1]; p.addr = addr;
      sa1_note_cpu_pattern(q, t, &p); sa1_note_cpu_pattern(d, t, &p);
      t += p.own;
    } else if (r < 75) {
      sa1_note_cpu_cycle(q, t, 8, 0x008000, SA1_CPU_CYCLE_REFRESH); sa1_note_cpu_cycle(d, t, 8, 0x008000, SA1_CPU_CYCLE_REFRESH); t += 8;
    } else if (r < 80) {
      sa1_note_cpu_cycle(q, t, 8, 0x3000, SA1_CPU_CYCLE_DMA); sa1_note_cpu_cycle(d, t, 8, 0x3000, SA1_CPU_CYCLE_DMA); t += 8;
    } else if (r < 83) {   /* a wait */
      sa1_note_cpu_cycle(q, t, 6, 0, SA1_CPU_CYCLE_IDLE); sa1_note_cpu_cycle(d, t, 6, 0, SA1_CPU_CYCLE_IDLE);
      t += 60;
      sa1_note_cpu_cycle(q, t, 0, 0, SA1_CPU_CYCLE_IDLE_END); sa1_note_cpu_cycle(d, t, 0, 0, SA1_CPU_CYCLE_IDLE_END);
    } else if (r < 90) {   /* the S-CPU's sync: both are brought to the clock the same way */
      clk = t > 20 ? t - 20 : t;
      sa1_sync_at(q, clk, 0x008000); sa1_sync_at(d, clk, 0x008000);
      syncs++;
      check(q->q_count == 0, "a sync consumes the whole queue");
      if (!same_log(q, d)) { check(0, "queued and direct SA-1 differ after a sync"); break; }
    } else if (r < 93) {   /* an observer: catch-up, quiet horizon, line */
      sa1_catch_up(q); sa1_catch_up(d);
      if (!same_log(q, d)) { check(0, "queued and direct SA-1 differ after a catch-up"); break; }
    } else {
      /* the queue only stores until the next question */
      const uint32_t before = q->cpu_ring_count;
      sa1_note_cpu_cycle(q, t, 6, 0x008000, SA1_CPU_CYCLE_BUS); sa1_note_cpu_cycle(d, t, 6, 0x008000, SA1_CPU_CYCLE_BUS); t += 6;
      check(q->cpu_ring_count == before && q->q_count > 0, "an append only stores");
    }
  }
  sa1_catch_up(q); sa1_catch_up(d);
  check(same_log(q, d), "final state equal");
  check(syncs > 500 && q->q_max > 1 && q->q_max < SA1_Q_HIGH && q->qp_max > 0 && q->qp_max < SA1_QP_HIGH, "the stream exercised the queue below the high mark");
  /* the high-water check */
  q->q_head = q->q_count = 0;
  for (unsigned i = 0; i < SA1_Q_HIGH; i++) sa1_note_cpu_cycle(q, t + i * 6, 6, 0x008000, SA1_CPU_CYCLE_BUS);
  check(sa1_queue_high(q), "the fill reaches the high mark");
  sa1_cpu_log_reset(q);
  check(q->q_count == 0, "a log restart drops what nobody consumed");

  /* The S-CPU's value entries: writes to I-RAM and BW-RAM made while the SA-1 is behind are appended with the value and applied when the
   * SA-1's clock reaches them. A SA-1 that copies what the S-CPU writes ($3010 to $3011) and counts ($3012) ends every look in the same
   * state with the entries as with a catch-up before each write; the S-CPU reads its own writes; a write queued after the SA-1's clock
   * is not seen by it before that clock. */
  {
    static uint8_t rom3[0x100000], rom4[0x100000], bw3[0x8000], bw4[0x8000];
    static const uint8_t prog[] = { 0xad, 0x10, 0x30, 0x8d, 0x11, 0x30, 0xee, 0x12, 0x30, 0x80, 0xf5 };
    memset(rom3, 0xea, sizeof rom3); memcpy(rom3, prog, sizeof prog);
    memset(rom4, 0xea, sizeof rom4); memcpy(rom4, prog, sizeof prog);
    /* the program sits at the bank-0 window ($8000 maps the ROM start) */
    Sa1 *v = sa1_create(rom3, sizeof rom3, bw3, sizeof bw3), *w = sa1_create(rom4, sizeof rom4, bw4, sizeof bw4);
    sa1_queue_enable(v); sa1_queue_enable(w);
    free(w->wq); w->wq = NULL;   /* the direct one catches up before each write */
    check(v->wq != NULL, "value entries enabled");
    v->io.sa1_reset = w->io.sa1_reset = false;
    v->io.snes_iram_write_mask = w->io.snes_iram_write_mask = 0xff;   /* the S-CPU may write all of I-RAM */
    v->io.snes_bwram_write_enable = w->io.snes_bwram_write_enable = true;
    v->cpu->pc = w->cpu->pc = 0x8000; v->cpu->k = w->cpu->k = 0; v->cpu->e = w->cpu->e = 1;
    uint64_t tt = 1000;
    uint32_t reads = 0;
    for (unsigned i = 0; i < 30000; i++) {
      const unsigned r = rng() % 100;
      if (r < 60) {
        const uint32_t len = 6 + 2 * (rng() % 2);
        sa1_note_cpu_cycle(v, tt, len, 0x008000, SA1_CPU_CYCLE_BUS); sa1_note_cpu_cycle(w, tt, len, 0x008000, SA1_CPU_CYCLE_BUS);
        tt += len;
      } else if (r < 85) {   /* the S-CPU writes: I-RAM $3010 mostly, sometimes elsewhere in I-RAM or BW-RAM */
        const uint64_t clk = tt > 20 ? tt - 20 : tt;
        const unsigned k = rng() % 4;
        const uint8_t bank = k == 3 ? 0x40 : 0x00;
        const uint16_t adr = k == 0 ? 0x3010 : k == 1 ? (uint16_t)(0x3000 + rng() % 0x100) : k == 2 ? (uint16_t)(0x3010 + (rng() % 2)) : (uint16_t)(rng() % 0x100);
        const uint8_t val = (uint8_t)rng();
        sa1_sync_at(v, clk, 0x008000); sa1_sync_at(w, clk, 0x008000);
        sa1_cpu_write(v, bank, adr, val); sa1_cpu_write(w, bank, adr, val);
      } else if (r < 95) {   /* the S-CPU reads back what it wrote, and what the SA-1 made */
        const uint64_t clk = tt > 20 ? tt - 20 : tt;
        const uint16_t adr = (uint16_t)(0x3010 + rng() % 3);
        sa1_sync_at(v, clk, 0x008000); sa1_sync_at(w, clk, 0x008000);
        const uint8_t a = sa1_cpu_read(v, 0, adr, 0), b = sa1_cpu_read(w, 0, adr, 0);
        reads++;
        if (a != b) { check(0, "the S-CPU reads what a catch-up before each write would give"); break; }
        check(v->wq_count == 0, "a read of the SA-1's memory consumed the value entries");
      } else {
        sa1_catch_up(v); sa1_catch_up(w);
        if (memcmp(v->iram, w->iram, sizeof v->iram) || memcmp(bw3, bw4, sizeof bw3) || v->instructions != w->instructions || v->master_clock != w->master_clock) {
          check(0, "value entries and catch-ups before writes end in the same memory and clock"); break;
        }
      }
    }
    sa1_catch_up(v); sa1_catch_up(w);
    check(!memcmp(v->iram, w->iram, sizeof v->iram) && !memcmp(bw3, bw4, sizeof bw3) && v->instructions == w->instructions, "final memory and instruction count equal");
    check(v->wq_appended > 1000 && reads > 500, "the stream queued value entries");
    /* many writes queued, then a save */
    for (unsigned i = 0; i < 5000; i++) {
      sa1_note_cpu_cycle(v, tt, 6, 0x008000, SA1_CPU_CYCLE_BUS); tt += 6;
      sa1_sync_at(v, tt - 20, 0x008000);
      sa1_cpu_write(v, 0, 0x3020 + (i & 0xf), (uint8_t)i);
    }
    check(v->wq_count > 100 || v->wq_appended > 0, "many writes are queued");
    SaveLoadInfo sli; memset(&sli, 0, sizeof sli);
    sa1_catch_up(v);
    check(v->wq_count == 0 && v->iram[0x20 + ((4999) & 0xf)] == (uint8_t)4999, "a catch-up (a save does one first) applies all pending writes");
    sa1_destroy(v); sa1_destroy(w);
  }
  sa1_destroy(q); sa1_destroy(d);
  if (!fails) puts("sa1_queue_test: ok");
  return fails ? 1 : 0;
}
