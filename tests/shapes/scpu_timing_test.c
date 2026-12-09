/* The S-CPU device shape tables (runner/src/snes/shapes/scpu_timing.c) against the old core at one timing reference (argv[1]:
 * "bsnes" or "fpga"). The old core is the probe: each register read is sampled clock by clock (the beam_status_test method) and the
 * numbers it shows are compared with the tables' entries, consumed through their evaluators. Also: table hash pins, the descriptors,
 * the old core's literal copies (snes.h macros) against the tables, and bsnes == fpga on the S-CPU side. */
#define rtl_cpu_master_now harness_rtl_cpu_master_now
#define ppu_checkOverscan harness_ppu_checkOverscan
#define interp_bridge_access_lead harness_interp_bridge_access_lead
#define interp_bridge_access_cycle harness_interp_bridge_access_cycle
#define main hdma_harness_main
#include "hdma_timing_test.c"
#undef main
#undef ppu_checkOverscan
#undef rtl_cpu_master_now
#undef interp_bridge_access_lead
#undef interp_bridge_access_cycle
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include "shapes/scpu_timing.h"
#define PIN_SCPU_EV_BSNES 0x69dbc20845649dcfull   /* auto-joypad busy 4224; + SCPU_E_LINE_RENDER 512; + SCPU_E_AUTOJOY_SAMPLE 128 */
#define PIN_SCPU_UN_BSNES 0xbe9af192680d6362ull

static uint64_t s_now;
static int s_exact_cycles;
uint64_t rtl_cpu_master_now(void) { return s_now; }
bool ppu_checkOverscan(Ppu *ppu) { ppu->frameOverscan = (ppu->setini & 4u) != 0; return ppu->frameOverscan; }
uint32_t interp_bridge_access_lead(uint16_t adr, uint32_t fallback) { (void)adr; return s_exact_cycles ? 2u : fallback; }
uint64_t interp_bridge_access_cycle(uint16_t adr, uint64_t fallback) { (void)adr; return s_exact_cycles ? s_now / 6u : fallback; }

static Ppu s_ppu;
static Dma s_dma;
#define T0 1000u
#define LEAD 20u               /* the $4212 read's access lead in this harness (the fallback) */
#define SPAN (2u * 357368u + 4000u)

static int g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

static void init(Snes *s, bool hirq, bool virq, uint16_t ht, uint16_t vt, uint8_t parity) {
  memset(s, 0, sizeof *s);
  memset(&s_ppu, 0, sizeof s_ppu);
  memset(&s_dma, 0, sizeof s_dma);
  s->dma = &s_dma; s->ppu = &s_ppu; s->hdmaBeamOff = true;
  g_interp_apu_driving = 1;
  s->autoJoyRead = true; s->hIrqEnabled = hirq; s->vIrqEnabled = virq; s->hTimer = ht; s->vTimer = vt; s->fieldParity = parity;
  s->vPos = 3; s->hPos = 17; s->beamMasterLast = T0;
}
/* the start of line v (v >= 3, in the first field walked): T0 - 17 + (v - 3) * 1364, short line 240 of a parity field excepted */
static uint64_t line_start(unsigned v, bool parity) {
  uint64_t t = T0 - 17u + (uint64_t)(v - 3u) * 1364u;
  if (parity && v > 240u) t -= 4u;
  return t;
}
static uint8_t rd(Snes *s, uint16_t reg, uint64_t start) {   /* a read with its side effects undone */
  const bool nmi = s->rdnmiPending, host = s->inNmi, irq = s->inIrq;
  s_now = start;
  const uint8_t v = snes_readReg(s, reg);
  s->rdnmiPending = nmi; s->inNmi = host; s->inIrq = irq;
  return v;
}

/* $4211: a fresh comparator on line v: the walk latches the match at line start + (HTIME + 1) * 4, the line is up 10 clocks later,
 * a read then returns bit 7 and clears it; a read before returns 0 and leaves it. */
static void probe_irq_line(DevRef ref, unsigned v) {
  static Snes s;
  init(&s, true, false, 100, 0, 0);
  s.vPos = (uint16_t)v;                 /* line v starts at T0 - 17 */
  const uint64_t ls = T0 - 17u, m = scpu_irq_match_clock(ref, ls, 1, 100);
  unsigned first = 0, latched = 0;
  for (unsigned i = 0; i < 520; i++) {
    snes_sync_master_clock(&s, T0 + i);
    if (!latched && s.inIrq) { latched = i; CHECK(s.irqMatchMaster == m); }
    if (!first && rd(&s, 0x4211, T0 + i) & 0x80) first = i;
  }
  CHECK(latched && first && T0 + first == scpu_irq_line_clock(ref, m));
  /* the CPU's sight of the line: bsnes, the old core's literal; fpga, the flag's rise (facts/dma-fpga-sim.md "IRQ": flag at 4*(HTIME+1)+10 on lines >= 1, i.e.
   * the match + 10; "idleIRQ": the cut rule samples the flag's rise, taken when rise <= the last cycle's start + 4: the model's SHP_SAMPLE(4)) */
  CHECK(scpu_irq_seen_clock(ref, m) == m + (ref == DEV_REF_FPGA ? 10u : SNES_IRQ_SEEN_DELAY) && scpu_irq_line_clock(ref, m) == m + SNES_IRQ_LINE_DELAY);
  CHECK(m - ls == SNES_IRQ_TARGET_H(&s));
  s_now = T0 + first - 1u; CHECK(snes_readReg(&s, 0x4211) == 0 && s.inIrq);   /* before the line is up: 0, flag kept */
  s_now = T0 + first;      CHECK(snes_readReg(&s, 0x4211) == 0x80 && !s.inIrq);   /* up: returned and cleared */
  s_now = T0 + first;      CHECK(snes_readReg(&s, 0x4211) == 0);
}
static void probe_flags(DevRef ref, bool parity) {
  static Snes s;
  init(&s, true, false, 100, 0, parity);
  const unsigned span = 357368u + 5000u;
  static uint8_t v10[SPAN], v12[SPAN];
  for (unsigned i = 0; i < span; i++) {
    snes_sync_master_clock(&s, T0 + i);
    v10[i] = rd(&s, 0x4210, T0 + i); v12[i] = rd(&s, 0x4212, T0 + i);
  }
  /* $4210 bit 7: set from the vblank line's start, cleared at line 0 (pending flag state at the sync clock) */
  const uint64_t vbl = line_start(225u, parity);
  const DevTable *ev = scpu_event_table(ref);
  CHECK(!(v10[vbl - 1u - T0] & 0x80) && (v10[vbl - T0] & 0x80));
  CHECK(dev_entry(ev, SCPU_E_RDNMI_SET)->due == 0);
  /* NMI: fpga, the flag's rise 5 clocks after the V-blank line starts (facts/dma-fpga-sim.md "NMI / $4212 / joypad"; "idleIRQ": sampled at rise <= the last
   * cycle's start - 1, the model's SHP_SAMPLE(-1)); bsnes, the old core's literal (beam_frame_driver.c BFD_NMI_SEEN_CLOCKS) */
  CHECK(dev_entry(ev, SCPU_E_NMI_SEEN)->due == (ref == DEV_REF_FPGA ? 5 : 12));
  const uint64_t f0 = line_start(262u, parity);
  if (f0 - T0 < span) CHECK((v10[f0 - 1u - T0] & 0x80) && !(v10[f0 - T0] & 0x80) && dev_entry(ev, SCPU_E_RDNMI_CLEAR_FIELD)->due == 0);
  /* $4212: H-blank edges per line, V-blank, the auto-read window. The read samples LEAD clocks after `start`. */
  for (unsigned v = 4; v < 220; v += 37) {
    const uint64_t ls = line_start(v, parity);
    for (unsigned h = 0; h < 1364; h++) {
      const unsigned idx = (unsigned)(ls + h - LEAD - T0);
      CHECK(((v12[idx] >> 6) & 1u) == (unsigned)scpu_hblank(ref, h));
    }
  }
  for (unsigned i = 0; i < span; i++) {
    const uint64_t at = T0 + i + LEAD;
    if (at < vbl - 3000u) continue;
    const bool vb = at >= vbl && at < f0;
    if (at >= vbl && at < vbl + 8u * 1364u) CHECK((v12[i] >> 7) == (vb ? 1u : 0u));
  }
  /* the auto read: busy from the computed start for `length` clocks, on the vblank line and those after */
  {
    /* the old core is MesenCE's auto-read under both references; the fpga row holds those values, the bsnes row is bsnes's own (dma_bsnes_source_test) */
    const uint64_t st = scpu_autojoy_start(DEV_REF_FPGA, vbl), en = scpu_autojoy_end(DEV_REF_FPGA, vbl);
    uint64_t first = 0, last = 0;
    for (unsigned i = 0; i < span; i++) {
      const uint64_t at = T0 + i + LEAD;
      if (at < vbl - 100u || at > vbl + 6u * 1364u) continue;
      if (v12[i] & 1u) { if (!first) first = at; last = at; }
    }
    CHECK(first == st && last + 1u == en);
    CHECK(en - st == dev_entry(scpu_event_table(DEV_REF_FPGA), SCPU_E_AUTOJOY_BUSY)->length);
  }
  const DevEntry *sl = dev_entry(ev, SCPU_E_LINE_CLOCKS_SHORT);
  if (parity) {   /* line 241 starts 4 clocks early after the short line 240 */
    CHECK(line_start(241u, true) - line_start(240u, true) == sl->length);
  } else CHECK(line_start(241u, false) - line_start(240u, false) == dev_entry(ev, SCPU_E_LINE_CLOCKS)->length);
}

/* $4200 / $4207 write: the line rises at the next poll (H = 2 mod 4), or at the write's clock */
static void probe_irq_writes(DevRef ref) {
  static Snes s;
  for (unsigned i = 0; i < 16; i++) {
    init(&s, false, false, 0x1ff, 3, 0);
    snes_sync_master_clock(&s, T0 + i);
    const unsigned h = s.hPos;
    s_now = T0 + i;
    snes_writeReg(&s, 0x4200, 0x20);          /* V IRQ on, V = the current line */
    CHECK(s.inIrq);
    CHECK(s.irqMatchMaster + SNES_IRQ_LINE_DELAY == T0 + i + scpu_irq_poll_wait(ref, h));
  }
  for (unsigned i = 0; i < 16; i++) {
    init(&s, true, false, 0, 0, 0);
    snes_sync_master_clock(&s, T0 + i);
    const unsigned h = s.hPos;
    if ((h - SNES_IRQ_LINE_DELAY) % 4u) continue;
    s_now = T0 + i;
    snes_writeReg(&s, 0x4207, (uint8_t)((h - SNES_IRQ_LINE_DELAY) / 4u - 1u));   /* match at the position 10 clocks behind */
    CHECK(s.inIrq);
    CHECK(s.irqMatchMaster + scpu_irq_line_clock(ref, 0) == T0 + i + dev_entry(scpu_event_table(ref), SCPU_E_IRQ_WRITE_EVAL)->due);
  }
}

/* the math unit: a read k cycles after the starting write sees k steps; the result is final after `count` */
static uint16_t rdmpy(Snes *s, uint64_t at) { s_now = at; uint8_t lo = snes_readReg(s, 0x4216); return (uint16_t)(lo | snes_readReg(s, 0x4217) << 8); }
static uint16_t rddiv(Snes *s, uint64_t at) { s_now = at; uint8_t lo = snes_readReg(s, 0x4214); return (uint16_t)(lo | snes_readReg(s, 0x4215) << 8); }
static void wr(Snes *s, uint64_t at, uint16_t adr, uint8_t v) { s_now = at; snes_writeReg(s, adr, v); }
#define AT(k) (1000u + 6u * ((k) + 1u))
static void probe_math(DevRef ref) {
  static Snes s;
  s_exact_cycles = 1;
  init(&s, false, false, 0, 0, 0);
  wr(&s, 900, 0x4202, 0xff);
  wr(&s, 1000, 0x4203, 0xff);
  const Snes st = s;
  unsigned first = 99;
  for (unsigned k = 0; k <= 20; k++) { Snes t = st; if (rdmpy(&t, AT(k)) == 0xfe01) { first = k; break; } }
  CHECK(first == scpu_math_steps(ref, 0));
  { Snes t = st; CHECK(rdmpy(&t, 1006) == 0 && scpu_math_first_step_cycle(ref, 0) == 1); }   /* the cycle right after the write sees no step */
  init(&s, false, false, 0, 0, 0);
  wr(&s, 900, 0x4204, 0xff); wr(&s, 920, 0x4205, 0xff);
  wr(&s, 1000, 0x4206, 1);
  const Snes dv = s;
  first = 99;
  for (unsigned k = 0; k <= 30; k++) { Snes t = dv; if (rddiv(&t, AT(k)) == 0xffff) { first = k; break; } }
  CHECK(first == scpu_math_steps(ref, 1));
  { Snes t = dv; CHECK(rddiv(&t, 1006) != 0xffff && scpu_math_first_step_cycle(ref, 1) == 1); }
  s_exact_cycles = 0;
}

/* $2137: the dot the beam shows at the access clock, over a whole normal and a short line */
static void probe_latch(DevRef ref) {
  static Snes s;
  static uint8_t ram[0x20000];
  static Cart cart;
  init(&s, false, false, 0, 0, 0);
  s.ram = ram; s.cart = &cart;
  snes_reset(&s, false);                       /* installs the latch hook for this console */
  CHECK(g_ppu_latch_position_hook);
  for (unsigned par = 0; par < 2; par++) {
    for (unsigned h = 0; h < (par ? 1360u : 1364u); h += 1) {
      init(&s, false, false, 0, 0, (uint8_t)par);
      s.ram = ram; s.cart = &cart; s.ppuLatch = true;
      s.vPos = 240; s.hPos = 0; s.beamMasterLast = 100000;
      snes_sync_master_clock(&s, 100000u + h);
      s_now = 100000u + h;                     /* lead 0: interp_bridge_access_lead(0x2137) falls back to the 0x4201 lead = 0 */
      uint16_t dot = 0, line = 0;
      g_ppu_latch_position_hook(&dot, &line);
      CHECK(line == 240);
      CHECK(dot == scpu_latch_dot(ref, h, (int)par));
    }
  }
}

int main(int argc, char **argv) {
  const char *name = argc > 1 ? argv[1] : "bsnes";
  const DevRef ref = !strcmp(name, "fpga") ? DEV_REF_FPGA : DEV_REF_BSNES;
  setenv("SNESRECOMP_TIMING_REF", name, 1);
  setenv("SNESRECOMP_HBLANK_EXACT", "1", 1);
  setenv("SNESRECOMP_HVBJOY_EXACT", "1", 1);
  setenv("SNESRECOMP_SHORT_LINE", "1", 1);
  setenv("SNESRECOMP_REFRESH_AT_BEAM", "0", 1);
  probe_irq_line(ref, 4); probe_irq_line(ref, 100); probe_irq_line(ref, 230);
  probe_flags(ref, false);
  probe_flags(ref, true);
  probe_irq_writes(ref);
  probe_math(ref);
  probe_latch(ref);
  /* descriptors */
  const QmShapeTable *e = scpu_event_shapes(ref), *u = scpu_unit_shapes(ref);
  CHECK(e->cls == QM_SHAPE_EVENT && u->cls == QM_SHAPE_UNIT && e->count == SCPU_E_COUNT && u->count == SCPU_U_COUNT);
  CHECK(qm_shape_lookup(e, SCPU_E_IRQ_LINE, 0) == dev_entry(scpu_event_table(ref), SCPU_E_IRQ_LINE));
  CHECK(qm_shape_lookup(e, SCPU_E_COUNT, 0) == NULL);
  unsigned n = 0;
  CHECK(u->edges(u->table, SCPU_U_MUL, 0, &n) && n == 8 && u->length(u->table, SCPU_U_MUL, 0) == 48);
  CHECK(u->edges(u->table, SCPU_U_DIV, 0, &n) && n == 16 && u->length(u->table, SCPU_U_DIV, 0) == 96);
  { const QmShapeTable *fu = scpu_unit_shapes(DEV_REF_FPGA);   /* the old core's read (17 x 256) lives in the fpga row */
    CHECK(fu->length(fu->table, SCPU_U_AUTOJOY_READ, 0) == 4352 && fu->edges(fu->table, SCPU_U_AUTOJOY_READ, 0, &n)[16].offset == 4352); }
  /* the two references differ only in the auto-joypad entries (bsnes 4224, from its source) */
  CHECK(scpu_event_shapes(DEV_REF_BSNES)->hash != scpu_event_shapes(DEV_REF_FPGA)->hash);
  CHECK(scpu_unit_shapes(DEV_REF_BSNES)->hash != scpu_unit_shapes(DEV_REF_FPGA)->hash);
  CHECK(strcmp(scpu_event_shapes(DEV_REF_BSNES)->name, scpu_event_shapes(DEV_REF_FPGA)->name) != 0);
  printf("scpu events hash %016llx units hash %016llx\n", (unsigned long long)e->hash, (unsigned long long)u->hash);
  CHECK(scpu_event_shapes(DEV_REF_FPGA)->hash == 0xd6211c1e47dc9550ull && scpu_unit_shapes(DEV_REF_FPGA)->hash == 0xa182b70dca1c66d2ull);   /* the pinned content hashes (the old core's values; + SCPU_E_LINE_RENDER from the MiSTer RTL; IRQ_SEEN 10, NMI_SEEN 5 from the fpga sim facts; + SCPU_E_AUTOJOY_SAMPLE 128 from the MiSTer RTL) */
  CHECK(scpu_event_shapes(DEV_REF_BSNES)->hash == PIN_SCPU_EV_BSNES && scpu_unit_shapes(DEV_REF_BSNES)->hash == PIN_SCPU_UN_BSNES);
  printf("scpu timing [%s]: %d checks PASS\n", name, g_checks);
  return 0;
}
