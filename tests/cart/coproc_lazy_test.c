/* Lazy coprocessor synchronisation (cart.c), per chip: SuperFX, Cx4, DSP-1
 * (HLE and a synthetic LLE program) and S-DD1.
 *
 *  1. A long catch-up equals many short ones: the chip sync functions compose,
 *     so the state after sync(t1), sync(t2), ... is bit-identical to sync(tn).
 *  2. A twin of carts runs one random schedule of clock ticks, register reads
 *     and writes. The "eager" cart catches the chip up at every tick (what the
 *     per-instruction sync did); the "lazy" cart only records the clock and
 *     catches up through cart_read/cart_write/cart_coproc_irq_pending. Every
 *     value read, every IRQ line sample and the final chip + RAM state must be
 *     identical. Clocks that step backwards (the chips' reset path) are mixed
 *     in. No game data: the programs are synthetic. */
#include "../../runner/src/snes/superfx.c"
#define kSnesMasterHz kSnesMasterHz_cx4
#include "../../runner/src/snes/cx4.c"
#undef kSnesMasterHz
#include "../../runner/src/snes/dsp1.c"
#include "../../runner/src/snes/sdd1.c"
#include "../../runner/src/snes/cart.c"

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
static uint32_t rng(void) {
  seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
  return seed;
}

/* ── state comparison ───────────────────────────────────────────────────── */
static int same_superfx(const SuperFx *a, const SuperFx *b) {
  SuperFx copy = *b, mine = *a;
  copy.ram = a->ram;
  copy.link = a->link;   /* the cartridge's own queue: a pointer into each twin */
  /* The snapshot of an instruction in progress holds what that instruction needs to be run again from its start; the parts it has not used
   * (the cache copy before a cache write, log entries past the count, everything with no instruction in progress) are stale scratch
   * whose contents depend on the sync pattern, not state. */
  SuperFx *both[2] = { &mine, &copy };
  for (int i = 0; i < 2; i++) {
    SuperFxFlightState *st = &both[i]->flight.st;
    if (!st->active) { memset(st, 0, sizeof *st); continue; }
    if (!st->cache_saved) { memset(st->cache0, 0, sizeof st->cache0); memset(st->valid0, 0, sizeof st->valid0); }
    memset(&st->in[st->ninputs], 0, sizeof st->in - st->ninputs * sizeof st->in[0]);
    memset(&st->ramlog[st->nramlog], 0, sizeof st->ramlog - st->nramlog * sizeof st->ramlog[0]);
  }
  return !memcmp(&mine, &copy, sizeof(*a)) && !memcmp(a->ram, b->ram, a->ram_size);
}
static int same_cx4(const Cx4 *a, const Cx4 *b) {
  Cx4 ca = *a, copy = *b;
  copy.ram = a->ram;
  /* Fields that are not emulation state and legitimately differ between one
   * long sync and many short ones:
   *  - ev_*: bus-log anchors, i.e. where the CURRENT sync call began (last
   *    master clock, `consumed`, budget and remainder at entry). They only
   *    timestamp log lines and by construction describe the last call.
   * consumed and fill_end are compared: a halted chip skips the rest of a span
   * uncounted on every path. */
  copy.link = ca.link;
  ca.ev_prev = copy.ev_prev = 0;
  ca.ev_cons0 = copy.ev_cons0 = 0;
  ca.ev_budget_in = copy.ev_budget_in = 0;
  ca.ev_frac_in = copy.ev_frac_in = 0;
  return cx4_owns_bus(a) == cx4_owns_bus(b) && !memcmp(&ca, &copy, sizeof(ca)) &&
         (!a->ram || !memcmp(a->ram, b->ram, a->ram_size));
}
static int same_dsp1(const Dsp1 *a, const Dsp1 *b) { return !memcmp(a, b, sizeof(*a)); }

/* ── synthetic programs ─────────────────────────────────────────────────── */
static uint8_t gsu_rom[0x20000];
static void build_gsu_rom(void) {
  /* $8000: INC R1 x 150, STOP, NOP;  a loop and a RAM store follow at $8100. */
  unsigned n = 0;
  for (unsigned i = 0; i < 150; i++) gsu_rom[n++] = 0xd1;
  gsu_rom[n++] = 0x00; gsu_rom[n++] = 0x01;
  /* $8100: IBT R2,#7 ; INC R2 ; STW (R3)? -- keep it simple: INC R1 ; BRA -3 ; NOP (a spin) */
  n = 0x100;
  gsu_rom[n++] = 0xd1;          /* INC R1 */
  gsu_rom[n++] = 0xd2;          /* INC R2 */
  gsu_rom[n++] = 0x05;          /* BRA */
  gsu_rom[n++] = 0xfc;          /* -4 */
  gsu_rom[n++] = 0x01;          /* NOP (delay slot) */
  /* $8200: RAM, ROM-buffer and PLOT traffic in a loop (what the fpga timing mode adds costs to):
   * CACHE; IWT R1,#$100; IWT R14,#$8000; loop: INC R0; STW (R1); TO R3 LDW (R1); GETB; PLOT;
   * INC R2; RPIX; STB (R1); BRA loop; NOP */
  static const uint8_t mix[] = {0x02, 0xf1, 0x00, 0x01, 0xfe, 0x00, 0x80, 0xd0, 0x31, 0x13, 0x41, 0xef, 0x4c,
                                0xd2, 0x3d, 0x4c, 0x3d, 0x31, 0x05, 0xf3, 0x01};
  memcpy(&gsu_rom[0x200], mix, sizeof mix);
}

static uint8_t cx4_rom[0x8000];
static void build_cx4_rom(void) {
  /* LD A,3; SHL A,8; ST RAM,A; LD A,0; WRRAM byte0,A; HALT (the observer test's program) */
  const uint16_t prog[] = {0x6403, 0xdc08, 0xe00c, 0x6400, 0xe800, 0xfc00};
  for (unsigned i = 0; i < 6; i++) {
    cx4_rom[i * 2] = (uint8_t)prog[i];
    cx4_rom[i * 2 + 1] = (uint8_t)(prog[i] >> 8);
  }
}

typedef struct Twin {
  Cart cart;
  uint64_t clock;
  uint8_t ram[0x10000];
} Twin;

typedef enum { K_GSU, K_CX4, K_DSP_HLE, K_DSP_LLE, K_SDD1 } Kind;

static void twin_init(Twin *t, Kind k) {
  memset(t, 0, sizeof(*t));
  t->cart.rom = k == K_GSU ? gsu_rom : cx4_rom;
  t->cart.romSize = k == K_GSU ? sizeof gsu_rom : sizeof cx4_rom;
  t->cart.ram = t->ram;
  t->cart.ramSize = k == K_GSU ? sizeof t->ram : 0x2000;
  switch (k) {
    case K_GSU:
      t->cart.type = CART_SUPERFX;
      t->cart.superfx = superfx_create(gsu_rom, sizeof gsu_rom, t->ram, sizeof t->ram);
      superfx_cpu_write_io(t->cart.superfx, 0x303a, 0x18);   /* ROM and RAM granted: with SCMR clear the GSU waits (bsnes memory.cpp) */
      break;
    case K_CX4:
      t->cart.type = CART_CX4;
      t->cart.cx4 = cx4_create(cx4_rom, sizeof cx4_rom, t->ram, 0x2000);
      break;
    case K_DSP_HLE:
    case K_DSP_LLE:
      t->cart.type = CART_DSP1;
      t->cart.dsp1 = dsp1_create();
      t->cart.romSize = 0x100000;
      if (k == K_DSP_HLE) {
        t->cart.dsp1->hle_active = 1;
      } else {
        uint32_t s = 0x1234567u;
        t->cart.dsp1->hle_active = 0;
        t->cart.dsp1->firmware_ok = 1;
        for (unsigned i = 0; i < kProgramWords; i++) {
          s ^= s << 13; s ^= s >> 17; s ^= s << 5;
          t->cart.dsp1->programROM[i] = s & 0xffffffu;
        }
      }
      break;
    case K_SDD1:
      t->cart.type = CART_SDD1;
      t->cart.sdd1 = sdd1_create(cx4_rom, sizeof cx4_rom, NULL, 0);
      break;
  }
}

static void twin_irq_wire(Twin *t) {   /* what cart_load does */
  t->cart.coprocIrq = t->cart.superfx ? (const volatile uint8_t *)&t->cart.superfx->irq_pending
                    : t->cart.cx4 ? cx4_irq_line_ptr(t->cart.cx4) : NULL;
  t->cart.twoWay = 1;   /* the chip -> S-CPU link (cart_load wires it the same way) */
  superfx_set_link(t->cart.superfx, &t->cart.link);
  cx4_set_link(t->cart.cx4, &t->cart.link);
}

static void twin_free(Twin *t) {
  superfx_destroy(t->cart.superfx);
  cx4_destroy(t->cart.cx4);
  dsp1_destroy(t->cart.dsp1);
  sdd1_destroy(t->cart.sdd1);
}

/* The host-visible address of register `r` for each chip. */
static void chip_rw_target(Kind k, unsigned r, uint8_t *bank, uint16_t *adr) {
  switch (k) {
    case K_GSU:  *bank = 0; *adr = (uint16_t)(0x3000 + (r & 0x3f)); break;     /* regs, SFR ($3030/$3031) */
    case K_CX4:  *bank = 0; *adr = (uint16_t)(0x7f40 + (r & 0x1f)); break;
    case K_SDD1: *bank = 0; *adr = (uint16_t)(0x4800 + (r & 7)); break;
    default:     *bank = 0x20; *adr = (uint16_t)(0x8000 + ((r & 1) << 14)); break;  /* DR or SR */
  }
}

static void do_tick(Twin *t, uint64_t clk, int eager) {
  t->clock = clk;
  t->cart.logAccessStart = clk;   /* the access's entry in the queue */
  cart_sync_coprocessors(&t->cart, clk);
  if (eager) cart_catch_up_coprocessors(&t->cart);
}

static int chips_same(Kind k, const Twin *a, const Twin *b) {
  switch (k) {
    case K_GSU: return same_superfx(a->cart.superfx, b->cart.superfx);
    case K_CX4: return same_cx4(a->cart.cx4, b->cart.cx4);
    case K_DSP_HLE:
    case K_DSP_LLE: return same_dsp1(a->cart.dsp1, b->cart.dsp1);
    default: return 1;
  }
}

static uint64_t g_max_step;
static void run_twin(Kind k, const char *name, unsigned ticks, uint64_t max_step, int backwards) {
  static Twin e, l;
  twin_init(&e, k);
  twin_init(&l, k);
  twin_irq_wire(&e);
  twin_irq_wire(&l);
  char what[160];
  uint64_t clk = 1000;
  unsigned irq_e_first = 0, irq_l_first = 0, reads = 0, irq_samples = 0, lagged = 0;
  for (unsigned i = 1; i <= ticks; i++) {
    uint32_t r = rng();
    uint64_t step = 1 + (r % max_step);
    if (backwards && (r >> 28) == 3 && clk > 20000) clk -= (r >> 8) % 20000;
    else clk += step;
    do_tick(&e, clk, 1);
    do_tick(&l, clk, 0);
    if (cart_chip_clock(&l.cart) < clk) lagged++;   /* the lazy chip really lags */
    uint32_t op = rng();
    uint8_t bank; uint16_t adr;
    chip_rw_target(k, op >> 8, &bank, &adr);
    switch (op & 7) {
      case 0:   /* register read */
      {
        uint8_t ve = cart_read(&e.cart, bank, adr), vl = cart_read(&l.cart, bank, adr);
        reads++;
        snprintf(what, sizeof what, "%s: read %02x:%04x at tick %u equal (%02x vs %02x)", name, bank, adr, i, ve, vl);
        check(ve == vl, what);
        break;
      }
      case 1: case 2:   /* register write */
      {
        uint8_t v = (uint8_t)(op >> 16);
        if (k == K_DSP_HLE && (adr & 0x4000) == 0 && e.cart.dsp1->hle.phase == 0) v = 0;   /* a valid command */
        if (k == K_GSU && (adr & 0x3f) >= 0x30) v &= 0x7f;   /* keep CFGR/SCMR sane */
        cart_write(&e.cart, bank, adr, v);
        cart_write(&l.cart, bank, adr, v);
        break;
      }
      case 3:   /* start something */
      {
        if (k == K_GSU) {
          const uint8_t hi = (uint8_t)(0x80 + ((op >> 8) & 3));   /* $8000 STOP run, $8100 spin, $8200 RAM/PLOT mix, $8300 STOP */
          cart_write(&e.cart, 0, 0x3034, 0); cart_write(&l.cart, 0, 0x3034, 0);
          cart_write(&e.cart, 0, 0x301e, 0); cart_write(&l.cart, 0, 0x301e, 0);
          cart_write(&e.cart, 0, 0x301f, hi); cart_write(&l.cart, 0, 0x301f, hi);
        } else if (k == K_CX4) {
          /* $7F51 = 0 enables the IRQ; the fpga reference powers up inhibited. */
          const uint16_t regs[] = {0x7f49, 0x7f4a, 0x7f4b, 0x7f4f, 0x7f51};
          const uint8_t vals[] = {0, 0, 0, 0, 0};
          for (unsigned j = 0; j < 5; j++) {
            cart_write(&e.cart, 0, regs[j], vals[j]);
            cart_write(&l.cart, 0, regs[j], vals[j]);
          }
        }
        break;
      }
      case 4: case 5:   /* memory the GSU may own: ROM (G && RON), RAM (G, in-flight accesses) */
        if (k == K_GSU) {
          const uint8_t b = (op & 0x10) ? 0x70 : (op & 0x20) ? 0x00 : 0x40;
          const uint16_t a = (op & 0x10 || !(op & 0x20)) ? (uint16_t)(op >> 12) : (uint16_t)(0x8000 | (op >> 12 & 0x7fff));
          uint8_t ve = cart_read(&e.cart, b, a), vl = cart_read(&l.cart, b, a);
          snprintf(what, sizeof what, "%s: memory read %02x:%04x at tick %u equal (%02x vs %02x)", name, b, a, i, ve, vl);
          check(ve == vl, what);
          if ((op & 0x40) && b == 0x70) { cart_write(&e.cart, b, a, (uint8_t)(op >> 20)); cart_write(&l.cart, b, a, (uint8_t)(op >> 20)); }
        }
        break;
      default: break;
    }
    /* The IRQ line, sampled at a boundary as the bridge does. */
    if (k == K_GSU || k == K_CX4) {
      int ie = cart_coproc_irq_pending(&e.cart), il = cart_coproc_irq_pending(&l.cart);
      irq_samples++;
      if (ie && !irq_e_first) irq_e_first = i;
      if (il && !irq_l_first) irq_l_first = i;
      snprintf(what, sizeof what, "%s: IRQ line at tick %u equal (%d vs %d)", name, i, ie, il);
      check(ie == il, what);
      /* the S-CPU consumes the chip's announced line at the same boundary: what it sees is what polling saw */
      {
        uint64_t st0[4], st1[4];
        cart_link_stats(st0);
        check(cart_link_decide(&l.cart, l.clock, il) == il, "the polled line decides at twoWay 1");
        cart_link_stats(st1);
        snprintf(what, sizeof what, "%s: the consumed line equals the polled line at tick %u (clock %llu, wire %u, entries %u, due %llu)", name, i,
                 (unsigned long long)l.clock, l.cart.link.wire, l.cart.link.count, (unsigned long long)cart_link_irq_due(&l.cart));
        check(st1[2] == st0[2], what);
      }
      if (ie && (op & 0x10)) {   /* acknowledge, as the guest's handler does */
        if (k == K_GSU) {
          (void)cart_read(&e.cart, 0, 0x3031); (void)cart_read(&l.cart, 0, 0x3031);
        } else {
          cart_write(&e.cart, 0, 0x7f51, 0); cart_write(&l.cart, 0, 0x7f51, 0);
        }
      }
    }
    if (!(i & 63)) {   /* the lazy chip's state may lag: an observer catches it up */
      cart_catch_up_coprocessors(&l.cart);
      snprintf(what, sizeof what, "%s: state after tick %u equal", name, i);
      check(chips_same(k, &e, &l), what);
    }
  }
  cart_catch_up_coprocessors(&l.cart);
  snprintf(what, sizeof what, "%s: final state equal", name);
  check(chips_same(k, &e, &l), what);
  snprintf(what, sizeof what, "%s: first IRQ tick equal (%u vs %u)", name, irq_e_first, irq_l_first);
  check(irq_e_first == irq_l_first, what);
  if (k == K_GSU || k == K_CX4) {
    snprintf(what, sizeof what, "%s: the schedule raised an IRQ (%u samples)", name, irq_samples);
    check(irq_e_first != 0, what);
  }
  if (k != K_SDD1) {
    snprintf(what, sizeof what, "%s: the lazy chip lagged on %u of %u ticks", name, lagged, ticks);
    check(lagged > ticks / 4, what);
  }
  (void)reads; (void)g_max_step;
  twin_free(&e);
  twin_free(&l);
}

/* ── long catch-up == stepwise, at chip level ───────────────────────────── */
static void test_gsu_long(uint8_t hi, uint64_t end) {
  /* SuperFX: a spinning program, 40M clocks (well past the chip's own 2M-quanta guard
   * for one call), then a short run. */
  {
    static uint8_t ra[0x10000], rb[0x10000];
    memset(ra, 0, sizeof ra); memset(rb, 0, sizeof rb);
    SuperFx *a = superfx_create(gsu_rom, sizeof gsu_rom, ra, sizeof ra);
    SuperFx *b = superfx_create(gsu_rom, sizeof gsu_rom, rb, sizeof rb);
    SuperFx *fx[2] = {a, b};
    for (int i = 0; i < 2; i++) {
      superfx_cpu_write_io(fx[i], 0x303a, 0x18);
      superfx_cpu_write_io(fx[i], 0x3034, 0);
      superfx_cpu_write_io(fx[i], 0x301e, 0x00);
      superfx_cpu_write_io(fx[i], 0x301f, hi);
    }
    uint64_t t = 0;
    while (t < end) { t += 1 + rng() % 400; if (t > end) t = end; superfx_sync(a, t); }
    for (uint64_t u = 4000000; u < end; u += 4000000) superfx_sync(b, u);   /* a few long spans */
    superfx_sync(b, end);
    check(same_superfx(a, b), "superfx: long spans equal stepwise");
    /* the cart's chunked catch-up, one 40M-clock span */
    static Twin tw;
    twin_init(&tw, K_GSU);
    cart_write(&tw.cart, 0, 0x3034, 0); cart_write(&tw.cart, 0, 0x301e, 0); cart_write(&tw.cart, 0, 0x301f, hi);
    tw.clock = 0; tw.cart.logAccessStart = 0; cart_sync_coprocessors(&tw.cart, end);
    cart_catch_up_coprocessors(&tw.cart);
    check(tw.cart.superfx->master_clock == end, "superfx: chunked catch-up reaches the target");
    check(tw.cart.superfx->instruction_count == a->instruction_count,
          "superfx: chunked catch-up runs the same instructions as stepwise");
    check(same_superfx(a, tw.cart.superfx), "superfx: chunked catch-up equals stepwise");
    twin_free(&tw);
    for (int i = 0; i < 2; i++) superfx_destroy(fx[i]);
  }
}

static void test_long_equals_steps(void) {
  test_gsu_long(0x81, 40000000ull);
  test_gsu_long(0x82, 8000000ull);
  /* Cx4 and DSP-1: spans of up to millions of clocks. */
  for (int round = 0; round < 3; round++) {
    static Twin a, b;
    twin_init(&a, K_CX4); twin_init(&b, K_CX4);
    for (Twin *t = &a; t; t = t == &a ? &b : NULL) {
      cart_write(&t->cart, 0, 0x7f49, 0); cart_write(&t->cart, 0, 0x7f4a, 0);
      cart_write(&t->cart, 0, 0x7f4b, 0); cart_write(&t->cart, 0, 0x7f4f, 0);
      cart_write(&t->cart, 0, 0x7f51, 0);   /* IRQ enabled (fpga powers up inhibited) */
    }
    uint64_t t = 0, end = 3000000ull + 777ull * round;
    while (t < end) { t += 1 + rng() % 90; if (t > end) t = end; cx4_sync(a.cart.cx4, t); }
    cx4_sync(b.cart.cx4, end / 2);
    cx4_sync(b.cart.cx4, end);
    check(same_cx4(a.cart.cx4, b.cart.cx4), "cx4: long span equals stepwise");
    twin_free(&a); twin_free(&b);
  }
  for (int variant = 0; variant < 2; variant++) {
    static Twin a, b;
    twin_init(&a, variant ? K_DSP_LLE : K_DSP_HLE);
    twin_init(&b, variant ? K_DSP_LLE : K_DSP_HLE);
    if (!variant) { a.cart.dsp1->hle.delay_cycles = 90000; b.cart.dsp1->hle.delay_cycles = 90000; }
    uint64_t t = 0, end = 5000000ull;
    while (t < end) { t += 1 + rng() % 300; if (t > end) t = end; dsp1_sync(a.cart.dsp1, t); }
    dsp1_sync(b.cart.dsp1, 12345);
    dsp1_sync(b.cart.dsp1, end);
    check(same_dsp1(a.cart.dsp1, b.cart.dsp1), variant ? "dsp1 LLE: long span equals stepwise"
                                                       : "dsp1 HLE: long span equals stepwise");
    twin_free(&a); twin_free(&b);
  }
  /* S-DD1: its sync does nothing. */
  {
    static Twin a;
    twin_init(&a, K_SDD1);
    Sdd1 before = *a.cart.sdd1;
    sdd1_sync(a.cart.sdd1, 123456789);
    check(!memcmp(&before, a.cart.sdd1, sizeof before), "sdd1: sync changes nothing");
    twin_free(&a);
  }
}

/* The S-CPU's open-bus value reaches a Super FX RAM read while the GSU owns the RAM (both windows),
 * and the fpga timing reference drops an S-CPU RAM write then and takes the others. */
static uint8_t rd_ob(Cart *c, uint8_t bank, uint16_t adr, uint8_t latch) {
  static uint8_t bus;
  bus = latch; c->cpuOpenBus = &bus;
  return cart_read(c, bank, adr);
}
static void test_gsu_bus(void) {
  static Twin tw;
  twin_init(&tw, K_GSU);
  SuperFx *f = tw.cart.superfx;
  const int fpga = f->fpga;
  tw.ram[0x1234] = 0x5a; tw.ram[0x0034] = 0x6b;
  check(rd_ob(&tw.cart, 0x70, 0x1234, 0xa5) == 0x5a, "stopped: RAM window 70 reads RAM");
  check(rd_ob(&tw.cart, 0x00, 0x6034, 0xa5) == 0x6b, "stopped: $6000 mirror reads RAM");
  cart_write(&tw.cart, 0, 0x303a, 0x18 | 1);   /* RON, RAN */
  f->sfr |= SFR_G;                              /* the GSU runs and owns RAM */
  check(rd_ob(&tw.cart, 0x70, 0x1234, 0xa5) == 0xa5, "running: RAM window 70 returns the open bus");
  check(rd_ob(&tw.cart, 0xf1, 0x1234, 0x3c) == 0x3c, "running: RAM window f1 returns the open bus");
  check(rd_ob(&tw.cart, 0x00, 0x6034, 0xa5) == 0xa5, "running: $6000 mirror returns the open bus");
  check(rd_ob(&tw.cart, 0x80, 0x6034, 0x11) == 0x11, "running: $80 $6000 mirror returns the open bus");
  tw.cart.cpuOpenBus = NULL;
  check(cart_read(&tw.cart, 0x70, 0x1234) == 0, "no wired open-bus source reads 0");
  cart_write(&tw.cart, 0x70, 0x1234, 0x99);
  cart_write(&tw.cart, 0x00, 0x6034, 0x98);
  if (fpga) check(tw.ram[0x1234] == 0x5a && tw.ram[0x0034] == 0x6b, "fpga: S-CPU RAM writes while G && RAN are dropped");
  else check(tw.ram[0x1234] == 0x99 && tw.ram[0x0034] == 0x98, "bsnes: S-CPU RAM writes while G && RAN are applied");
  cart_write(&tw.cart, 0, 0x303a, 0x10 | 1);   /* RAN clear: the S-CPU owns RAM */
  cart_write(&tw.cart, 0x70, 0x1234, 0x77);
  check(tw.ram[0x1234] == 0x77, "RAN clear: S-CPU RAM write lands");
  /* register writes while running */
  f->r[3].data = 0x1111;
  cart_write(&tw.cart, 0, 0x3006, 0x22);
  check(fpga ? f->r[3].data == 0x1111 : (f->r[3].data & 0xff) == 0x22, fpga ? "fpga: R3 write while G is ignored" : "bsnes: R3 write while G lands");
  cart_write(&tw.cart, 0, 0x3038, 0x44);
  check(f->scbr == 0x44, "SCBR write while G lands");
  cart_write(&tw.cart, 0, 0x3034, 0x05);
  check(fpga ? f->pbr == 0 : f->pbr == 5, fpga ? "fpga: PBR write while G is ignored" : "bsnes: PBR write while G lands");
  twin_free(&tw);
}

/* The lazy decisions of the chips themselves. */
static void test_irq_possible(void) {
  static uint8_t ram[0x10000];
  SuperFx *f = superfx_create(gsu_rom, sizeof gsu_rom, ram, sizeof ram);
  check(!superfx_irq_possible(f), "gsu stopped cannot raise the line");
  f->sfr |= SFR_G;
  check(superfx_irq_possible(f), "gsu running can raise the line");
  f->cfgr = 0x80;
  check(!superfx_irq_possible(f), "gsu with CFGR.IRQ masked cannot raise the line");
  f->cfgr = 0; f->sfr &= (uint16_t)~SFR_G; f->romcl = 2;
  check(superfx_irq_possible(f), "gsu with an access in flight is not idle");
  check(superfx_lazy_ok(f), "gsu without hooks is lazy");
  f->pc_hook_count = 1;
  check(!superfx_lazy_ok(f), "gsu with a PC hook stays eager");
  superfx_destroy(f);
  Cx4 *c = cx4_create(cx4_rom, sizeof cx4_rom, NULL, 0);
  c->io.irq = 0;   /* IRQ enabled: the fpga reference powers up inhibited */
  check(!cx4_irq_possible(c), "cx4 halted cannot raise the line");
  c->io.halt = 0;
  check(cx4_irq_possible(c), "cx4 running can raise the line");
  c->io.irq = 1;
  check(!cx4_irq_possible(c), "cx4 with IRQs inhibited cannot raise the line");
  check(cx4_lazy_ok(c), "cx4 without an observer is lazy");
  cx4_set_ram_write_observer(c, (Cx4RamWriteObserver)0x1, NULL);
  check(!cx4_lazy_ok(c), "cx4 with a RAM observer stays eager");
  cx4_set_ram_write_observer(c, NULL, NULL);
  cx4_destroy(c);
}

/* Cx4 status ($7F5E, all bits) and bus ownership sampled at many clocks: a
 * chip caught up in long spans must show what one stepped in short spans does,
 * around page loads, DMA, forced refills and halts. In fpga mode the busy bit
 * depends on consumed/fill_end. Run under both SNESRECOMP_TIMING_REF modes. */
static void test_cx4_status_samples(void) {
  for (unsigned cfg = 0; cfg < 6; cfg++) {
    Cx4 *a = cx4_create(cx4_rom, sizeof cx4_rom, NULL, 0);
    Cx4 *b = cx4_create(cx4_rom, sizeof cx4_rom, NULL, 0);
    Cx4 *c[2] = {a, b};
    uint64_t t = 0;
    int bad = 0;
    for (int i = 0; i < 2; i++) cx4_write(c[i], 0x7f51, 0);
    for (unsigned step = 0; step < 1500 && !bad; step++) {
      const uint32_t r = rng();
      /* checkpoint spacing: mostly short, sometimes a long span */
      const uint64_t gap = (r & 7) == 0 ? 1 + rng() % 400000u
                         : (r & 7) < 3 ? 1 + rng() % 6000u : 1 + rng() % 120u;
      const uint64_t end = t + gap;
      while (t < end) { t += 1 + rng() % 90; if (t > end) t = end; cx4_sync(a, t); }
      cx4_sync(b, end);
      t = end;
      /* sample at the checkpoint, then again after the command */
      if (cx4_read(a, 0x7f5e) != cx4_read(b, 0x7f5e) ||
          cx4_owns_bus(a) != cx4_owns_bus(b)) { bad = 1; break; }
      const uint32_t cmd = rng() % 9;
      for (int i = 0; i < 2; i++) {
        Cx4 *x = c[i];
        if (cmd == 0 || cmd == 1) {          /* start a program at a random page */
          cx4_write(x, 0x7f50, (uint8_t)(((1 + cfg % 4) << 4) | (1 + (cfg + 1) % 4)));
          cx4_write(x, 0x7f4d, (uint8_t)(step % 3));
          cx4_write(x, 0x7f4f, 0);
        } else if (cmd == 2) {               /* forced page refill */
          cx4_write(x, 0x7f4d, (uint8_t)(cfg & 1));
          cx4_write(x, 0x7f48, (uint8_t)(step & 1));
        } else if (cmd == 3 || cmd == 4) {   /* DMA ROM -> data RAM */
          cx4_write(x, 0x7f40, 0); cx4_write(x, 0x7f41, 0x80); cx4_write(x, 0x7f42, 0);
          cx4_write(x, 0x7f43, (uint8_t)(1 + step % 200)); cx4_write(x, 0x7f44, 0);
          cx4_write(x, 0x7f45, 0); cx4_write(x, 0x7f46, 0x60);
          cx4_write(x, 0x7f47, 0);
        } else if (cmd == 5) {
          cx4_write(x, 0x7f53, 0);           /* halt */
        } else if (cmd == 6) {
          cx4_write(x, 0x7f56 + (step & 3), 0);   /* suspend */
        } else if (cmd == 7) {
          cx4_write(x, 0x7f5d, 0);           /* resume */
        }
      }
      if (cx4_read(a, 0x7f5e) != cx4_read(b, 0x7f5e) ||
          cx4_owns_bus(a) != cx4_owns_bus(b)) bad = 1;
    }
    check(!bad, "cx4: $7F5E status and bus ownership agree, long vs stepwise");
    check(same_cx4(a, b), "cx4: status-sample twins end in equal state");
    cx4_destroy(a); cx4_destroy(b);
  }
}

/* A chip is synced to its access's own time: the start of the bus cycle entry the producer published for the access (cpu_log.h,
 * cart_sync_access). The cart is given entries in start order through the append point; a register read after each entry leaves
 * the chip at that entry's start, whatever boundary syncs ran before (a boundary at the end of the instruction, ahead of the access,
 * leaves the chip where it is: never set back). */
static void test_access_time(Kind k, const char *name) {
  static Twin t;
  twin_init(&t, k);
  twin_irq_wire(&t);
  t.cart.noteCpuCycle = cart_note_cpu_cycle;
  t.cart.noteCpuPattern = cart_note_cpu_pattern;
  t.cart.logPublishes = 1;
  uint8_t bank; uint16_t adr;
  chip_rw_target(k, 1, &bank, &adr);
  char what[160];
  uint64_t at = 5000;
  cpu_log_restart(&t.cart, at);
  for (unsigned i = 0; i < 40; i++) {
    at += 8 + (rng() % 700);
    cpu_log_append(&t.cart, at, 8, 0x008000 + i, SA1_CPU_CYCLE_BUS);
    check(cpu_log_access_time(&t.cart) == at, "the access time is the bus entry's start");
    (void)cart_read(&t.cart, bank, adr);
    if (k != K_SDD1) {
      /* the chip is run to its access's time (it ends inside its own instruction past it: lazyClock is the target it was synced to) */
      snprintf(what, sizeof what, "%s: the chip is synced to its access's published time (%llu, target %llu)", name,
               (unsigned long long)at, (unsigned long long)t.cart.lazyClock);
      check(t.cart.lazyClock == at && cart_chip_clock(&t.cart) >= at, what);
    }
    /* a DMA stretch and a refresh between the accesses are not an access: the time stays the bus entry's */
    cpu_log_append(&t.cart, at + 8, 40, 0, SA1_CPU_CYCLE_REFRESH);
    cpu_log_append(&t.cart, at + 48, 16, 0x2100, SA1_CPU_CYCLE_DMA);
    check(cpu_log_access_time(&t.cart) == at, "a stretch is not an access");
    at += 64;
    /* the boundary sync at the end of the instruction runs ahead of the next access: an access before it does not set the chip back */
    cart_sync_coprocessors(&t.cart, (i & 1) ? at + 100 : at);
    if (k != K_SDD1 && (i & 1)) {
      cpu_log_append(&t.cart, at + 4, 8, 0x008000, SA1_CPU_CYCLE_BUS);
      (void)cart_read(&t.cart, bank, adr);
      check(t.cart.lazyClock == at + 100, "an access inside a span already synced never sets the chip back");
      at += 100;
    }
  }
  twin_free(&t);
}

int main(void) {
  build_gsu_rom();
  build_cx4_rom();
  test_access_time(K_GSU, "superfx");
  test_access_time(K_CX4, "cx4");
  test_access_time(K_DSP_HLE, "dsp1 hle");
  test_access_time(K_DSP_LLE, "dsp1 lle");
  test_access_time(K_SDD1, "sdd1");
  test_irq_possible();
  test_long_equals_steps();
  test_cx4_status_samples();
  test_gsu_bus();
  run_twin(K_GSU, "superfx", 4000, 40, 0);
  run_twin(K_GSU, "superfx (long ticks)", 600, 400000, 0);
  run_twin(K_GSU, "superfx (backwards clocks)", 3000, 60, 1);
  /* SNESRECOMP_TIMING_REF=fpga: closed-form costs, background RAM unit, start latency: long catch-up == stepwise */
  setenv("SNESRECOMP_TIMING_REF", "fpga", 1);
  check(snes_timing_ref() == SNES_TIMING_REF_FPGA, "fpga mode selected");
  test_gsu_long(0x81, 40000000ull);
  test_gsu_long(0x82, 8000000ull);
  test_gsu_bus();
  run_twin(K_GSU, "superfx fpga", 4000, 40, 0);
  run_twin(K_GSU, "superfx fpga (long ticks)", 600, 400000, 0);
  run_twin(K_GSU, "superfx fpga (backwards clocks)", 3000, 60, 1);
  unsetenv("SNESRECOMP_TIMING_REF");
  run_twin(K_CX4, "cx4", 4000, 60, 0);
  run_twin(K_CX4, "cx4 (long ticks)", 600, 100000, 0);
  run_twin(K_CX4, "cx4 (backwards clocks)", 3000, 60, 1);
  run_twin(K_DSP_HLE, "dsp1 hle", 6000, 400, 0);
  run_twin(K_DSP_HLE, "dsp1 hle (backwards clocks)", 3000, 400, 1);
  run_twin(K_DSP_LLE, "dsp1 lle", 6000, 400, 0);
  run_twin(K_DSP_LLE, "dsp1 lle (long ticks)", 600, 200000, 0);
  run_twin(K_DSP_LLE, "dsp1 lle (backwards clocks)", 3000, 400, 1);
  run_twin(K_SDD1, "sdd1", 2000, 400, 0);
  if (fails) { fprintf(stderr, "%d failure(s)\n", fails); return 1; }
  puts("coproc_lazy_test: PASS");
  return 0;
}
