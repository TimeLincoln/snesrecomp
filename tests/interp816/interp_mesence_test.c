/*
 * interp816 behavior variants (spec 6.2g, 6.2i): the bsnes base and the mesence include.
 *
 * Each check below compares interp816's bus sequence (reads, writes with the byte, internal cycles) and registers against an independent transcription of
 * the cited MesenCE logic (MesenCE 7756516, Core/SNES, read for behavior only; nothing copied):
 *  1. E-mode 8-bit read-modify-write: the internal cycle writes the OLD value back (SnesCpu.cpp:98-111 IdleOrDummyWrite; SnesCpu.Instructions.h:356,657,679,701,
 *     723,1037,1058), 28 opcodes; native mode (m = 1) and bsnes keep the internal cycle;
 *  2. E-mode IRQ/NMI entry pushes P with bit 4 set (SnesCpu.Instructions.h:523-539, PushByte(PS | 0x20), the emulation flags force X); bsnes clears it;
 *  3. E-mode (dp,X) with D.l != 0: the pointer's two bytes are read at the 16-bit sums D+off and D+off+1 (no bank-1 carry), and when the second address has a
 *     zero low byte its MSB comes from the previous page (SnesCpu.Shared.h:508-533 GetDirectAddress, GetDirectAddressIndirectWordWithPageWrap; Instructions.h:1306-1311);
 *  4. selection: SNESRECOMP_EXEC_MODEL / SNESRECOMP_TIMING_REF choose the ops table at interp816_init (bsnes default, fpga uses the bsnes variant, unknown is bsnes);
 *     every variant leaves the cycle count and, but for these three effects, the registers alone.
 * The test includes interp816.c so both variants are reachable in one process.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../runner/src/snes/interp816.c"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static int fails, checks;
#define EXPECT(c, what) do { checks++; if (!(c)) { if (fails < 30) fprintf(stderr, "FAIL: %s (line %d)\n", what, __LINE__); fails++; } } while (0)

static uint64_t rng_s = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 16); }

enum { EV_R, EV_W, EV_I };
typedef struct { uint8_t t, v; uint32_t adr; } Ev;
#define MAXEV 40
typedef struct { Ev ev[MAXEV]; unsigned n; uint32_t seed; uint32_t oadr[8]; uint8_t oval[8]; unsigned no; } Bus;

static uint8_t mem_at(const Bus *b, uint32_t adr) {
  for (unsigned i = 0; i < b->no; i++) if (b->oadr[i] == adr) return b->oval[i];
  uint32_t h = (adr ^ b->seed) * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
  return (uint8_t)h;
}
static void put(Bus *b, uint32_t adr, uint8_t v) { for (unsigned i = 0; i < b->no; i++) if (b->oadr[i] == adr) { b->oval[i] = v; return; } b->oadr[b->no] = adr; b->oval[b->no++] = v; }
static void push_ev(Bus *b, int t, uint32_t adr, uint8_t v) { if (b->n < MAXEV) { b->ev[b->n].t = (uint8_t)t; b->ev[b->n].adr = adr; b->ev[b->n].v = v; b->n++; } }
static uint8_t rd(void *m, uint32_t adr) { Bus *b = m; uint8_t v = mem_at(b, adr); push_ev(b, EV_R, adr, v); return v; }
static void wr(void *m, uint32_t adr, uint8_t v) { Bus *b = m; push_ev(b, EV_W, adr, v); }
static void idle(void *m) { push_ev(m, EV_I, 0, 0); }

static Interp816 *make(Bus *b, const char *behavior) {
  if (behavior) setenv("SNESRECOMP_EXEC_MODEL", behavior, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
  unsetenv("SNESRECOMP_TIMING_REF");
  Interp816 *c = interp816_init(b, rd, wr);
  c->idle = idle; c->brkHookEnabled = false;
  return c;
}

/* the expected sequence */
typedef struct { Ev ev[MAXEV]; unsigned n; } Seq;
static void x(Seq *s, int t, uint32_t adr, uint8_t v) { s->ev[s->n].t = (uint8_t)t; s->ev[s->n].adr = adr; s->ev[s->n].v = v; s->n++; }
static bool same(const Bus *b, const Seq *s) {
  if (b->n != s->n) return false;
  for (unsigned i = 0; i < s->n; i++) {
    if (b->ev[i].t != s->ev[i].t) return false;
    if (s->ev[i].t != EV_I && b->ev[i].adr != s->ev[i].adr) return false;
    if (s->ev[i].t == EV_W && b->ev[i].v != s->ev[i].v) return false;
  }
  return true;
}
static void show(const char *what, const Bus *b, const Seq *s) {
  if (fails >= 30) return;
  fprintf(stderr, "  %s\n   got:", what);
  for (unsigned i = 0; i < b->n; i++) fprintf(stderr, " %c%06X", "RWI"[b->ev[i].t], b->ev[i].t == EV_I ? 0 : b->ev[i].adr);
  fprintf(stderr, "\n   want:");
  for (unsigned i = 0; i < s->n; i++) fprintf(stderr, " %c%06X", "RWI"[s->ev[i].t], s->ev[i].t == EV_I ? 0 : s->ev[i].adr);
  fprintf(stderr, "\n");
}

static void setup(Interp816 *c, Bus *b, bool e, unsigned dp, unsigned x_, unsigned pc) {
  memset(b->ev, 0, sizeof b->ev); b->n = 0;
  c->e = e;
  c->k = 0x80; c->pc = (uint16_t)pc; c->db = (uint8_t)(rnd() & 0x7f);
  c->dp = (uint16_t)dp; c->x = (uint16_t)(x_ & 0xff); c->y = (uint16_t)(rnd() & 0xff);
  c->a = (uint16_t)rnd(); c->sp = (uint16_t)(0x100 | (rnd() & 0xff));
  interp816_setFlags(c, (uint8_t)((rnd() & 0xcf) | 0x30));   /* m, x set (also forced by e) so every instruction is the 8-bit form */
  c->i = false;                                              /* the interrupt checks need I clear */
  c->irqWanted = c->nmiWanted = c->waiting = c->stopped = false; c->irqSample = 0;
}

/* ---- 1. RMW: operation, addressing; the transcription of the opcode's old->new value and its MesenCE bus order ---- */
typedef enum { M_DP, M_DPX, M_ABS, M_ABX } Mode;
typedef enum { O_ASL, O_ROL, O_LSR, O_ROR, O_INC, O_DEC, O_TSB, O_TRB } Op;
typedef struct { uint8_t opc; Op op; Mode m; } Rmw;
static const Rmw k_rmw[] = {
  {0x04,O_TSB,M_DP},{0x06,O_ASL,M_DP},{0x0c,O_TSB,M_ABS},{0x0e,O_ASL,M_ABS},{0x14,O_TRB,M_DP},{0x16,O_ASL,M_DPX},{0x1c,O_TRB,M_ABS},{0x1e,O_ASL,M_ABX},
  {0x26,O_ROL,M_DP},{0x2e,O_ROL,M_ABS},{0x36,O_ROL,M_DPX},{0x3e,O_ROL,M_ABX},{0x46,O_LSR,M_DP},{0x4e,O_LSR,M_ABS},{0x56,O_LSR,M_DPX},{0x5e,O_LSR,M_ABX},
  {0x66,O_ROR,M_DP},{0x6e,O_ROR,M_ABS},{0x76,O_ROR,M_DPX},{0x7e,O_ROR,M_ABX},{0xc6,O_DEC,M_DP},{0xce,O_DEC,M_ABS},{0xd6,O_DEC,M_DPX},{0xde,O_DEC,M_ABX},
  {0xe6,O_INC,M_DP},{0xee,O_INC,M_ABS},{0xf6,O_INC,M_DPX},{0xfe,O_INC,M_ABX},
};
#define N_RMW (sizeof k_rmw / sizeof k_rmw[0])

/* MesenCE GetDirectAddress (SnesCpu.Shared.h:508-515) */
static uint16_t mc_dir(bool e, uint16_t d, uint16_t off) { return (e && (d & 0xff) == 0) ? (uint16_t)((d & 0xff00) | (off & 0xff)) : (uint16_t)(d + off); }

/* the expected bus sequence of one RMW instruction; mesence: the internal cycle is a write of the old value (when e), bsnes: an internal cycle */
static void rmw_expect(Seq *s, const Rmw *r, bool e, bool dummy, const Interp816 *c, const Bus *b, uint8_t *new_out, bool *carry_out, bool *z_out) {
  s->n = 0;
  const uint32_t pc = ((uint32_t)c->k << 16) | c->pc;
  uint32_t addr;
  x(s, EV_R, pc, 0);
  const uint8_t o1 = mem_at(b, pc + 1);
  if (r->m == M_DP || r->m == M_DPX) {
    x(s, EV_R, pc + 1, 0);
    if (c->dp & 0xff) x(s, EV_I, 0, 0);
    if (r->m == M_DPX) { addr = mc_dir(e, c->dp, (uint16_t)(o1 + c->x)); x(s, EV_I, 0, 0); }
    else addr = mc_dir(e, c->dp, o1);
  } else {
    x(s, EV_R, pc + 1, 0); x(s, EV_R, pc + 2, 0);
    const uint32_t base = ((uint32_t)c->db << 16) | (uint32_t)(o1 | (mem_at(b, pc + 2) << 8));
    addr = r->m == M_ABX ? (base + c->x) & 0xffffffu : base;
    if (r->m == M_ABX) x(s, EV_I, 0, 0);
  }
  const uint8_t old = mem_at(b, addr);
  uint8_t nv = old; bool carry = c->c, z = c->z;
  switch (r->op) {
    case O_ASL: carry = old & 0x80; nv = (uint8_t)(old << 1); break;
    case O_ROL: carry = old & 0x80; nv = (uint8_t)((old << 1) | c->c); break;
    case O_LSR: carry = old & 1; nv = old >> 1; break;
    case O_ROR: carry = old & 1; nv = (uint8_t)((old >> 1) | (c->c << 7)); break;
    case O_INC: nv = old + 1; break;
    case O_DEC: nv = old - 1; break;
    case O_TSB: z = ((c->a & 0xff) & old) == 0; nv = old | (c->a & 0xff); break;
    case O_TRB: z = ((c->a & 0xff) & old) == 0; nv = old & ~(c->a & 0xff); break;
  }
  x(s, EV_R, addr, 0);
  if (dummy) x(s, EV_W, addr, old); else x(s, EV_I, 0, 0);
  x(s, EV_W, addr, nv);
  *new_out = nv; *carry_out = carry; *z_out = z;
}

static void test_rmw(void) {
  for (int variant = 0; variant < 2; variant++) {
    const char *name = variant ? "mesence" : "bsnes";
    for (int it = 0; it < 400; it++) for (unsigned i = 0; i < N_RMW; i++) {
      Bus b; memset(&b, 0, sizeof b); b.seed = rnd();
      Interp816 *c = make(&b, name);
      const unsigned pc = 0xc000 + (rnd() % 0xe0);
      const unsigned dp = (it & 1) ? (rnd() & 0xff00) : (rnd() & 0xffff);
      setup(c, &b, true, dp, rnd(), pc);
      const Rmw *r = &k_rmw[i];
      put(&b, 0x800000u | pc, r->opc);
      Seq s; uint8_t nv; bool carry, z;
      const uint16_t a0 = c->a, x0 = c->x, y0 = c->y; const uint16_t dp0 = c->dp;
      rmw_expect(&s, r, true, variant == 1, c, &b, &nv, &carry, &z);
      const int cyc = interp816_runOpcode(c);
      if (!same(&b, &s)) { EXPECT(0, "E-mode RMW bus sequence"); show(name, &b, &s); }
      EXPECT(c->c == carry, "RMW carry");
      if (r->op == O_TSB || r->op == O_TRB) { EXPECT(c->z == z, "TSB/TRB zero from A & old"); }
      else { EXPECT(c->z == (nv == 0) && c->n == (nv >> 7), "RMW Z/N from the new value"); }
      /* the dummy write replaces the internal cycle: the count is the table's, plus the DL cycle of the direct-page forms */
      const int want = cyclesPerOpcode[r->opc] + ((r->m == M_DP || r->m == M_DPX) && (dp0 & 0xff) ? 1 : 0);
      EXPECT(cyc == want, "RMW cycle count unchanged");
      EXPECT(c->a == a0 && c->x == x0 && c->y == y0, "RMW leaves A, X, Y");
      interp816_free(c);

      /* native mode with m = 1: the internal cycle stays in both variants */
      Bus b2; memset(&b2, 0, sizeof b2); b2.seed = rnd();
      c = make(&b2, name);
      setup(c, &b2, false, dp, rnd(), pc);
      c->x = (uint16_t)(rnd() & 0xff);
      put(&b2, 0x800000u | pc, r->opc);
      rmw_expect(&s, r, false, false, c, &b2, &nv, &carry, &z);
      (void)interp816_runOpcode(c);
      if (!same(&b2, &s)) { EXPECT(0, "native m=1 RMW bus sequence"); show(name, &b2, &s); }
      interp816_free(c);
    }
  }
}

/* ---- 2. IRQ / NMI entry: P pushed with bit 4 set in E mode (mesence) ---- */
static void test_interrupt_p(void) {
  for (int variant = 0; variant < 2; variant++) {
    const char *name = variant ? "mesence" : "bsnes";
    for (int it = 0; it < 600; it++) for (int e = 0; e < 2; e++) for (int nmi = 0; nmi < 2; nmi++) {
      Bus b; memset(&b, 0, sizeof b); b.seed = rnd();
      Interp816 *c = make(&b, name);
      setup(c, &b, e, rnd() & 0xffff, rnd(), 0xc000 + (rnd() % 0xe0));
      if (nmi) c->nmiWanted = true; else c->irqWanted = true;
      const uint8_t ps = interp816_getFlags(c);   /* e forces bits 5 and 4 */
      const uint16_t pc = c->pc; uint16_t p = c->sp; const uint8_t kb = c->k;
      const uint32_t vec = e ? (nmi ? 0xfffau : 0xfffeu) : (nmi ? 0xffeau : 0xffeeu);
      /* MesenCE ProcessInterrupt (Instructions.h:523-550): ReadCode, Idle, [PushByte K native], PushWord PC, PushByte(E ? PS|0x20 : PS), vector.
       * bsnes (wdc65816 irq entry): the same with the B bit cleared when e. */
      Seq s; s.n = 0;
#define PUSH(v) do { x(&s, EV_W, p, (uint8_t)(v)); p--; if (e) p = (uint16_t)(0x100 | (p & 0xff)); } while (0)
      x(&s, EV_R, ((uint32_t)kb << 16) | pc, 0); x(&s, EV_I, 0, 0);
      if (!e) PUSH(kb);
      PUSH(pc >> 8); PUSH(pc);
      PUSH((e && !variant) ? (ps & ~0x10) : e ? (ps | 0x30) : ps);
#undef PUSH
      x(&s, EV_R, vec, 0); x(&s, EV_R, vec + 1, 0);
      const int cyc = interp816_runOpcode(c);
      if (!same(&b, &s)) { EXPECT(0, "interrupt entry sequence"); show(name, &b, &s); }
      EXPECT(cyc == (e ? 7 : 8), "interrupt entry cycles");
      EXPECT(c->i && !c->d && c->k == 0, "interrupt entry flags");
      interp816_free(c);
    }
  }
}

/* ---- 3. E-mode (dp,X) with D.l != 0 ---- */
static void test_idx(void) {
  for (int variant = 0; variant < 2; variant++) {
    const char *name = variant ? "mesence" : "bsnes";
    for (int it = 0; it < 4000; it++) for (int e = 0; e < 2; e++) {
      Bus b; memset(&b, 0, sizeof b); b.seed = rnd();
      Interp816 *c = make(&b, name);
      const unsigned pc = 0xc000 + (rnd() % 0xe0);
      /* D.l non-zero mostly; bias toward sums that cross a page and the 16-bit boundary */
      unsigned dp = (rnd() & 0xffff);
      if (it % 3 == 0) dp = 0xff00 | (rnd() & 0xff); else if (it % 3 == 1) dp = (rnd() & 0xff00) | 0xff;
      if (it % 7 == 0) dp &= 0xff00;
      setup(c, &b, e, dp, rnd(), pc);
      const unsigned adr = (it % 5 == 0) ? 0xff - (rnd() % 3) : (rnd() & 0xff);
      put(&b, 0x800000u | pc, 0xa1); put(&b, 0x800000u | (pc + 1), (uint8_t)adr);
      Seq s; s.n = 0;
      x(&s, EV_R, 0x800000u | pc, 0); x(&s, EV_R, 0x800000u | (pc + 1), 0);
      if (c->dp & 0xff) x(&s, EV_I, 0, 0);
      x(&s, EV_I, 0, 0);
      const uint32_t off = (adr + c->x) & 0xffffu;   /* operandByte + X as the 16-bit offset */
      uint32_t lo, hi;
      if (!e) { lo = (c->dp + off) & 0xffff; hi = (c->dp + off + 1) & 0xffff; }
      else if (variant) {
        /* MesenCE GetDirectAddressIndirectWordWithPageWrap */
        lo = mc_dir(true, c->dp, (uint16_t)off);
        hi = mc_dir(true, c->dp, (uint16_t)(off + 1));
        if ((c->dp & 0xff) != 0 && (hi & 0xff) == 0) hi = (uint16_t)(hi - 0x100);
      } else {
        /* bsnes v115 wdc65816/memory.cpp:52-55 readDirect (called as readDirect(U.l + X.w + 0 / + 1), instructions-read.cpp:68-69): with D.l != 0 each byte is at the
         * 16-bit sum D + operand + X (+1): no page wrap of the high byte, no bank-1 carry */
        if (c->dp & 0xff) { const uint32_t sum = (uint32_t)c->dp + adr + c->x; lo = sum & 0xffffu; hi = (sum + 1) & 0xffffu; }
        else { lo = (c->dp & 0xff00) | (off & 0xff); hi = (c->dp & 0xff00) | ((off + 1) & 0xff); }
      }
      x(&s, EV_R, lo, 0); x(&s, EV_R, hi, 0);
      const uint32_t ptr = mem_at(&b, lo) | ((uint32_t)mem_at(&b, hi) << 8);
      const uint32_t data = (((uint32_t)c->db << 16) + ptr) & 0xffffffu;
      x(&s, EV_R, data, 0);
      interp816_runOpcode(c);
      if (!same(&b, &s)) { EXPECT(0, "(dp,X) pointer addresses"); show(name, &b, &s); }
      interp816_free(c);
    }
  }
}

/* ---- 4. selection ---- */
static void test_selection(void) {
  Bus b; memset(&b, 0, sizeof b);
  struct { const char *beh, *ref; const char *want; } t[] = {
    { NULL, NULL, "bsnes" }, { "bsnes", NULL, "bsnes" }, { "mesence", NULL, "mesence" }, { "fpga", NULL, "bsnes" }, { "nonsense", NULL, "bsnes" },
    { NULL, "mesence", "mesence" }, { NULL, "fpga", "bsnes" }, { "bsnes", "mesence", "bsnes" }, { "mesence", "fpga", "mesence" },
  };
  for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
    if (t[i].beh) setenv("SNESRECOMP_EXEC_MODEL", t[i].beh, 1); else unsetenv("SNESRECOMP_EXEC_MODEL");
    if (t[i].ref) setenv("SNESRECOMP_TIMING_REF", t[i].ref, 1); else unsetenv("SNESRECOMP_TIMING_REF");
    Interp816 *c = interp816_init(&b, rd, wr);
    EXPECT(c->ops && !strcmp(c->ops->name, t[i].want), "interp816_init selects the ops table from the behavior axis");
    interp816_free(c);
  }
  unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_TIMING_REF");
}

/* an Interp816 made without interp816_init (zeroed struct) runs, and takes the variant of the behavior axis on first use */
static void test_zeroed(void) {
  const char *beh[2] = { "bsnes", "mesence" };
  for (int v = 0; v < 2; v++) {
    setenv("SNESRECOMP_EXEC_MODEL", beh[v], 1);
    Bus b; memset(&b, 0, sizeof b); b.seed = 5;
    put(&b, 0x800000u, 0xea);
    Interp816 c; memset(&c, 0, sizeof c);
    c.mem = &b; c.read = rd; c.write = wr; c.k = 0x80; c.pc = 0; c.e = true; c.mf = c.xf = true;
    EXPECT(interp816_runOpcode(&c) == 2 && c.pc == 1, "zeroed Interp816: runOpcode");
    EXPECT(c.ops && !strcmp(c.ops->name, beh[v]), "zeroed Interp816: variant from the behavior axis");
    Interp816 d; memset(&d, 0, sizeof d);
    d.mem = &b; d.read = rd; d.write = wr; d.k = 0x80; d.pc = 0; d.e = true; d.mf = d.xf = true;
    EXPECT(interp816_replayOpcode(&d) == 2, "zeroed Interp816: replayOpcode");
  }
  unsetenv("SNESRECOMP_EXEC_MODEL");
}

int main(void) {
  test_zeroed();
  test_selection();
  test_rmw();
  test_interrupt_p();
  test_idx();
  if (fails) { fprintf(stderr, "interp_mesence_test: %d of %d checks FAILED\n", fails, checks); return 1; }
  printf("interp_mesence_test: %d checks pass\n", checks);
  return 0;
}
