/* Compiled SA-1 code against the interpreter (designs/sa1-compile.md, "Tests"). Built against sa1.c itself (it #includes it, as
 * sa1_loop_sleep_test.c does) with -DSA1C_EDGE_HOOK, and with hand-written functions that are what the generator emits for these
 * instructions (same macros, same cycle order, same stop protocol); the inline timing, the slow paths, the run loop, entry/leave
 * and the resume table are the real ones.
 *
 *  0. the cycle sequences written below are the interpreter's own shapes (aot_cycle_shape), token by token;
 *  1. per-instruction clocks, registers, memory and ROM-controller state of a compiled routine equal the interpreter's at EVERY
 *     instruction edge, against scripted S-CPU lock logs (plain cycles on every memory, refresh, DMA stretches, patterns);
 *  2. due-time exactness: a catch-up target at every clock of a window (so it falls inside every instruction): compiled + interpreter
 *     equal the interpreter alone; resume at an arbitrary edge in both directions (N interpreted, M compiled, N interpreted ...);
 *  3. in-place IRQ and NMI: the entry is the interpreter's, the handler is compiled, its RTI is checked against the entry (normal
 *     return), and a handler that rewrites its return address (a non-normal return) continues where it went, equal to the twin;
 *  4. a register read with effects ($2302) is done by the compiled code in order, equal to the interpreter;
 *  6. wait loops (designs/sa1-compile.md section 7): a read-only loop is handed to the loop engine at its backward flow; compiled ==
 *     interpreter (both skip) through the loop, its exit by a scripted S-CPU write, an IRQ and a timer match, and across the lock
 *     boundaries of logs with refresh, DMA and patterns;
 *  5. the switch off reproduces the interpreter and makes nothing; an SA-1 DMA, emulation mode and another Super MMC mapping make
 *     the run stop or leave the entry unused. */
#define _POSIX_C_SOURCE 200112L
#include "../../runner/src/snes/sa1.c"

#include <stdio.h>

#include "../../runner/src/snes/aot_cycle_shapes.h"
#include "../../runner/src/snes/sa1c_target.h"

uint32_t snes_saveload_get_version(void) { return 15; }

static int fails;
static void check(int ok, const char *what) {
  if (!ok) { fprintf(stderr, "FAIL: %s\n", what); fails++; }
}

enum { ROM_SIZE = 0x200000, BWRAM_SIZE = 0x2000 };
static uint8_t rom[ROM_SIZE];

#define note(...) sa1_note_cpu_cycle(__VA_ARGS__)
static uint32_t s_rand = 1;
static uint32_t rnd(uint32_t n) {
  s_rand = s_rand * 1664525u + 1013904223u;
  return (s_rand >> 8) % n;
}

/* ---- generated-style functions (m=1, x=0) ------------------------------------------------------------------------------------ */
#undef SA1C_AB
#define SA1C_AB ab
#define INS(pc, head) L_##pc: if (head) SA1C_HEAD(0x00##pc##u); { __label__ ab; S->t0 = S->clk;
#define END(pc) ab: sa1c_undo(S); return 0x00##pc##u | SA1C_STOP; }
#define KEY(pc, m, x) case SA1C_KEY(0x00##pc##u, m, x): goto L_##pc

static void nz8(CpuState *cpu, uint8_t v) { cpu->_flag_Z = v == 0; cpu->_flag_N = (v >> 7) & 1; }
static void nz16(CpuState *cpu, uint16_t v) { cpu->_flag_Z = v == 0; cpu->_flag_N = (v >> 15) & 1; }

/* 8200 LDX #0 ; 8203 LDA $3000,X ; 8206 STA $3100,X ; 8209 INX ; 820A CPX #8 ; 820D BNE $8203 ; 820F BRA $820F */
static uint32_t f_prog(Sa1C *S, uint32_t key) {
  CpuState *cpu = &S->w;
  switch (key) { KEY(8200, 1, 0); KEY(8203, 1, 0); KEY(8206, 1, 0); KEY(8209, 1, 0); KEY(820A, 1, 0); KEY(820D, 1, 0); KEY(820F, 1, 0);
  default: return (key & 0xffffffu) | SA1C_STOP; }
  INS(8200, 1)
    SA1C_F(0x008200u, 0xA2); SA1C_F(0x008201u, 0x00); SA1C_F(0x008202u, 0x00);
    cpu->X = 0; nz16(cpu, cpu->X);
    S->nins++; SA1C_EDGE(0x008200u); goto L_8203;
  END(8200)
  INS(8203, 1)
    SA1C_F(0x008203u, 0xBD); SA1C_F(0x008204u, 0x00); SA1C_F(0x008205u, 0x30); SA1C_I();
    { const uint8_t v = SA1C_RD8(cpu->DB, (uint16_t)(0x3000u + cpu->X)); cpu->A = (uint16_t)((cpu->A & 0xFF00u) | v); nz8(cpu, v); }
    S->nins++; SA1C_EDGE(0x008203u); goto L_8206;
  END(8203)
  INS(8206, 0)
    SA1C_F(0x008206u, 0x9D); SA1C_F(0x008207u, 0x00); SA1C_F(0x008208u, 0x31); SA1C_I();
    SA1C_WR8(cpu->DB, (uint16_t)(0x3100u + cpu->X), (uint8_t)cpu->A);
    S->nins++; SA1C_EDGE(0x008206u); goto L_8209;
  END(8206)
  INS(8209, 0)
    SA1C_F(0x008209u, 0xE8); SA1C_I();
    cpu->X = (uint16_t)(cpu->X + 1); nz16(cpu, cpu->X);
    S->nins++; SA1C_EDGE(0x008209u); goto L_820A;
  END(8209)
  INS(820A, 0)
    SA1C_F(0x00820Au, 0xE0); SA1C_F(0x00820Bu, 0x08); SA1C_F(0x00820Cu, 0x00);
    { const uint32_t t = (uint32_t)cpu->X - 8u; cpu->_flag_C = cpu->X >= 8; nz16(cpu, (uint16_t)t); }
    S->nins++; SA1C_EDGE(0x00820Au); goto L_820D;
  END(820A)
  INS(820D, 0)
    SA1C_F(0x00820Du, 0xD0); SA1C_F(0x00820Eu, 0xF4);
    if (cpu->_flag_Z == 0) { sa1c_taken(S, S->clk); SA1C_I(); S->nins++; SA1C_EDGE(0x00820Du); goto L_8203; }
    S->nins++; SA1C_EDGE(0x00820Du); goto L_820F;
  END(820D)
  INS(820F, 1)
    SA1C_F(0x00820Fu, 0x80); SA1C_F(0x008210u, 0xFE); sa1c_taken(S, S->clk); SA1C_I();
    S->nins++; SA1C_EDGE(0x00820Fu); goto L_820F;
  END(820F)
}

/* A handler: LDA #imm ; [STA $01FD] ; LDA #ack ; STA $220B ; RTI. The three handlers differ in the immediates. */
static uint32_t handler(Sa1C *S, uint32_t key, uint8_t pc_low_patch, bool patch, uint8_t ack, uint16_t base) {
  CpuState *cpu = &S->w;
  (void)key;
  uint32_t pc = base;
  #define HF(n, b) do { if (!sa1c_fetch(S, 0x008000u + pc + (n), (b))) goto stop; } while (0)
  S->t0 = S->clk;
  if (patch) {
    HF(0, 0xA9); HF(1, pc_low_patch); cpu->A = (uint16_t)((cpu->A & 0xFF00u) | pc_low_patch); nz8(cpu, pc_low_patch);
    S->nins++; S->t0 = S->clk; pc += 2;
    HF(0, 0x8D); HF(1, 0xFD); HF(2, 0x01);
    if (!sa1c_time_acc(S, 0x0001FDu)) goto stop;
    sa1c_wr(S, 0x0001FDu, (uint8_t)cpu->A);
    S->nins++; S->t0 = S->clk; pc += 3;
  }
  HF(0, 0xA9); HF(1, ack); cpu->A = (uint16_t)((cpu->A & 0xFF00u) | ack); nz8(cpu, ack);
  S->nins++; S->t0 = S->clk; pc += 2;
  HF(0, 0x8D); HF(1, 0x0B); HF(2, 0x22);
  if (!sa1c_time_acc(S, 0x00220Bu)) goto stop;
  sa1c_wr(S, 0x00220Bu, (uint8_t)cpu->A);
  S->nins++; S->t0 = S->clk; pc += 3;
  {   /* RTI: all its cycles first, then the effects */
    const uint16_t s = cpu->S;
    HF(0, 0x40); SA1C_I(); SA1C_I();
    if (!sa1c_time_acc(S, (uint32_t)(uint16_t)(s + 1u)) || !sa1c_time_acc(S, (uint32_t)(uint16_t)(s + 2u)) ||
        !sa1c_time_acc(S, (uint32_t)(uint16_t)(s + 3u)) || !sa1c_time_acc(S, (uint32_t)(uint16_t)(s + 4u))) goto stop;
    const uint8_t p = sa1c_rd(S, (uint16_t)(s + 1u));
    const uint16_t w = (uint16_t)(sa1c_rd(S, (uint16_t)(s + 2u)) | ((uint16_t)sa1c_rd(S, (uint16_t)(s + 3u)) << 8));
    const uint8_t b = sa1c_rd(S, (uint16_t)(s + 4u));
    cpu->P = p; cpu_p_to_mirrors(cpu); cpu->S = (uint16_t)(s + 4u); cpu->PB = b;
    S->rti_seen = 1; sa1c_flow(S);
    S->nins++; SA1C_EDGE(0x008000u + pc);
    return ((uint32_t)b << 16) | w;
  }
stop:
  sa1c_undo(S);
  return (0x008000u + pc) | SA1C_STOP;
  #undef HF
}
static uint32_t f_irq(Sa1C *S, uint32_t key) { return handler(S, key, 0, false, 0x80, 0x100); }                 /* $8100 */
static uint32_t f_nmi(Sa1C *S, uint32_t key) { return handler(S, key, 0, false, 0x10, 0x110); }                 /* $8110 */
static uint32_t f_div(Sa1C *S, uint32_t key) { return handler(S, key, 0x0F, true, 0x80, 0x120); }              /* $8120: return to $820F */

/* 8300 LDA $2302 ; 8303 STA $3200 ; 8306 BRA $8306 */
static uint32_t f_latch(Sa1C *S, uint32_t key) {
  CpuState *cpu = &S->w;
  switch (key) { KEY(8300, 1, 0); KEY(8303, 1, 0); KEY(8306, 1, 0); default: return (key & 0xffffffu) | SA1C_STOP; }
  INS(8300, 1)
    SA1C_F(0x008300u, 0xAD); SA1C_F(0x008301u, 0x02); SA1C_F(0x008302u, 0x23);
    { const uint8_t v = SA1C_RD8(0x00, 0x2302u); cpu->A = (uint16_t)((cpu->A & 0xFF00u) | v); nz8(cpu, v); }
    S->nins++; SA1C_EDGE(0x008300u); goto L_8303;
  END(8300)
  INS(8303, 0)
    SA1C_F(0x008303u, 0x8D); SA1C_F(0x008304u, 0x00); SA1C_F(0x008305u, 0x32);
    SA1C_WR8(0x00, 0x3200u, (uint8_t)cpu->A);
    S->nins++; SA1C_EDGE(0x008303u); goto L_8306;
  END(8303)
  INS(8306, 1)
    SA1C_F(0x008306u, 0x80); SA1C_F(0x008307u, 0xFE); sa1c_taken(S, S->clk); SA1C_I();
    S->nins++; SA1C_EDGE(0x008306u); goto L_8306;
  END(8306)
}

/* 8400 LDX #0 ; 8403 LDA $3010 ; 8406 BEQ $8403 ; 8408 STA $3011 ; 840B BRA $840B.  A wait loop (it only reads): the backward flow of
 * the BEQ is a SA1C_LOOPBACK, as the generator marks it. */
static uint32_t f_wait(Sa1C *S, uint32_t key) {
  CpuState *cpu = &S->w;
  switch (key) { KEY(8400, 1, 0); KEY(8403, 1, 0); KEY(8406, 1, 0); KEY(8408, 1, 0); KEY(840B, 1, 0); default: return (key & 0xffffffu) | SA1C_STOP; }
  INS(8400, 1)
    SA1C_F(0x008400u, 0xA2); SA1C_F(0x008401u, 0x00); SA1C_F(0x008402u, 0x00);
    cpu->X = 0; nz16(cpu, cpu->X);
    S->nins++; SA1C_EDGE(0x008400u); goto L_8403;
  END(8400)
  INS(8403, 1)
    SA1C_F(0x008403u, 0xAD); SA1C_F(0x008404u, 0x10); SA1C_F(0x008405u, 0x30);
    { const uint8_t v = SA1C_RD8(cpu->DB, 0x3010u); cpu->A = (uint16_t)((cpu->A & 0xFF00u) | v); nz8(cpu, v); }
    S->nins++; SA1C_EDGE(0x008403u); goto L_8406;
  END(8403)
  INS(8406, 0)
    SA1C_F(0x008406u, 0xF0); SA1C_F(0x008407u, 0xFB);
    if (cpu->_flag_Z == 1) { sa1c_taken(S, S->clk); SA1C_I(); S->nins++; SA1C_EDGE(0x008406u); SA1C_LOOPBACK(0x008406u, 0x008403u); goto L_8403; }
    S->nins++; SA1C_EDGE(0x008406u); goto L_8408;
  END(8406)
  INS(8408, 0)
    SA1C_F(0x008408u, 0x8D); SA1C_F(0x008409u, 0x11); SA1C_F(0x00840Au, 0x30);
    SA1C_WR8(cpu->DB, 0x3011u, (uint8_t)cpu->A);
    S->nins++; SA1C_EDGE(0x008408u); goto L_840B;
  END(8408)
  INS(840B, 1)
    SA1C_F(0x00840Bu, 0x80); SA1C_F(0x00840Cu, 0xFE); sa1c_taken(S, S->clk); SA1C_I();
    S->nins++; SA1C_EDGE(0x00840Bu); SA1C_LOOPBACK(0x00840Bu, 0x00840Bu); goto L_840B;
  END(840B)
}


#define OFF(pc) ((pc) - 0x8000u)
#define E(pc, op, len, fn) {0x00##pc##u, OFF(0x##pc##u), 1, 0, op, len, fn}
static const Sa1cEntry s_entries[] = {
  E(8100, 0xA9, 2, f_irq), E(8110, 0xA9, 2, f_nmi), E(8120, 0xA9, 2, f_div),
  E(8200, 0xA2, 3, f_prog), E(8203, 0xBD, 3, f_prog), E(8206, 0x9D, 3, f_prog), E(8209, 0xE8, 1, f_prog), E(820A, 0xE0, 3, f_prog),
  E(820D, 0xD0, 2, f_prog), E(820F, 0x80, 2, f_prog),
  E(8300, 0xAD, 3, f_latch), E(8303, 0x8D, 3, f_latch), E(8306, 0x80, 2, f_latch),
  E(8400, 0xA2, 3, f_wait), E(8403, 0xAD, 3, f_wait), E(8406, 0xF0, 2, f_wait), E(8408, 0x8D, 3, f_wait), E(840B, 0x80, 2, f_wait),
};
static const Sa1cTable s_table = {SA1C_ABI, (uint32_t)(sizeof s_entries / sizeof s_entries[0]), s_entries};

/* ---- comparison -------------------------------------------------------------------------------------------------------------- */
static bool fetch_eq(const Sa1RomPrefetch *a, const Sa1RomPrefetch *b) {
  return a->current.valid == b->current.valid && (!a->current.valid || (a->current.word == b->current.word && a->current.start == b->current.start && a->current.ready == b->current.ready)) &&
         a->next.valid == b->next.valid && (!a->next.valid || (a->next.word == b->next.word && a->next.start == b->next.start)) &&
         a->branch == b->branch && (!a->branch || a->branch_read == b->branch_read);
}
static bool same(const Sa1 *a, const Sa1 *b) {
  const size_t regs = offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a);
  return a->master_clock == b->master_clock && a->instructions == b->instructions && a->step.partial == b->step.partial &&
         !memcmp(&a->cpu->a, &b->cpu->a, regs) && !memcmp(a->iram, b->iram, sizeof(a->iram)) && !memcmp(a->bwram, b->bwram, BWRAM_SIZE) &&
         a->h_counter == b->h_counter && a->v_counter == b->v_counter;
}
static bool same_deep(const Sa1 *a, const Sa1 *b) {
  return same(a, b) && !memcmp(&a->io, &b->io, sizeof a->io) && fetch_eq(&a->fetch, &b->fetch) && a->open_bus == b->open_bus &&
         poll_interrupt(a, a->cpu->i) == poll_interrupt(b, b->cpu->i);
}

static Sa1 *boot(uint8_t *bwram, uint16_t vector, bool compiled) {
  memset(bwram, 0, BWRAM_SIZE);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, (uint8_t)vector);
  sa1_cpu_write(chip, 0, 0x2204, (uint8_t)(vector >> 8));
  sa1_cpu_write(chip, 0, 0x2205, 0x10);   /* NMI vector $8110 */
  sa1_cpu_write(chip, 0, 0x2206, 0x81);
  sa1_cpu_write(chip, 0, 0x2207, 0x00);   /* IRQ vector $8100 */
  sa1_cpu_write(chip, 0, 0x2208, 0x81);
  sa1_cpu_write(chip, 0, 0x2200, 0);
  sa1_cpu_write(chip, 0, 0x2229, 0xff);
  io_write_sa1(chip, 0x222a, 0xff);
  io_write_sa1(chip, 0x2227, 0x80);
  sa1_set_cpu_bus_address(chip, 0x7e0000);
  chip->eager = true;
  chip->cpu->e = false; chip->cpu->mf = true; chip->cpu->xf = false;
  chip->cpu->sp = 0x01ff;
  for (unsigned i = 0; i < 8; i++) chip->iram[i] = (uint8_t)(0x11 * (i + 1));
  sa1c_set_table(chip, &s_table);
  sa1c_set_enabled(chip, compiled);
  return chip;
}

static void build_log(Sa1 *chip, uint32_t seed, uint64_t end, int mix) {
  s_rand = seed * 7919u + 13u;
  uint64_t at = 0;
  while (at < end) {
    if (mix == 0 || rnd(100) < 60) { note(chip, at, 6, 0x7e0000, SA1_CPU_CYCLE_BUS); at += 6; continue; }
    const unsigned what = rnd(mix == 1 ? 3 : 7);
    switch (what) {
    case 0: note(chip, at, 6, 0x003000, SA1_CPU_CYCLE_BUS); at += 6; break;
    case 1: note(chip, at, 6, 0x400000, SA1_CPU_CYCLE_BUS); at += 6; break;
    case 2: { const uint32_t len = rnd(2) ? 6u : 8u; note(chip, at, len, 0x008000, SA1_CPU_CYCLE_BUS); at += len; break; }
    case 3: note(chip, at, 40, 0x008000, SA1_CPU_CYCLE_REFRESH); at += 40; break;
    case 4: note(chip, at, 16, 0x006000, SA1_CPU_CYCLE_DMA); at += 16; break;
    default: {
      Sa1Pattern p;
      memset(&p, 0, sizeof p);
      p.n = (uint8_t)(1 + rnd(4));
      for (unsigned i = 0; i < p.n; i++) { p.len[i] = rnd(2) ? 6 : 8; p.mem[i] = (uint8_t)rnd(4); p.own = (uint16_t)(p.own + p.len[i]); }
      p.first_addr = pat_canon_address(p.mem[0]);
      p.last_addr = pat_canon_address(p.mem[p.n - 1]);
      for (unsigned r = 0, reps = 1 + rnd(4); r < reps; r++) { sa1_note_cpu_pattern(chip, at, &p); at += p.own; }
      break;
    }
    }
  }
  sa1_note_cpu_frontier(chip, end);
}

/* ---- 0: the cycle sequences above are the interpreter's shapes ---------------------------------------------------------------- */
static void shape_string(char *out, size_t n, uint8_t op, bool m, bool x, unsigned extras) {
  const AotShape *s = aot_cycle_shape(op, false, m, x, extras);
  out[0] = 0;
  for (unsigned i = 0; s && i < s->n; i++) {
    const AotCycle *c = &s->c[i];
    char t[16];
    switch (c->kind) {
    case AOT_CY_FETCH_OP: case AOT_CY_FETCH_OPERAND: snprintf(t, sizeof t, "F"); break;
    case AOT_CY_DATA_READ: case AOT_CY_DATA_WRITE: snprintf(t, sizeof t, "D"); break;
    case AOT_CY_STACK_READ: case AOT_CY_STACK_WRITE: snprintf(t, sizeof t, "S"); break;
    default: snprintf(t, sizeof t, "I"); break;
    }
    strncat(out, t, n - strlen(out) - 1);
  }
}
static void shapes_match(void) {
  static const struct { uint8_t op; unsigned ex; const char *want; } t[] = {
    {0xA2, 0, "FFF"}, {0xBD, 0, "FFFID"}, {0x9D, 0, "FFFID"}, {0xE8, 0, "FI"}, {0xE0, 0, "FFF"}, {0xD0, 0, "FF"}, {0xD0, 4, "FFI"},
    {0x80, 0, "FFI"}, {0xAD, 0, "FFFD"}, {0x8D, 0, "FFFD"},
  };
  char got[64], what[96];
  for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
    shape_string(got, sizeof got, t[i].op, true, false, t[i].ex);
    /* a word access counts two cycles in the string: collapse the doubled D of 16-bit accesses is not needed here (all 8-bit) */
    snprintf(what, sizeof what, "shape of %02X extras %u is %s (got %s)", t[i].op, t[i].ex, t[i].want, got);
    check(!strcmp(got, t[i].want), what);
  }
  /* RTI (native): fetch, 2 internal, P, PC (2 cycles), PB */
  shape_string(got, sizeof got, 0x40, true, false, 0);
  check(!strcmp(got, "FIISSSS"), "RTI shape: F I I S S S S");
}

/* ---- 1: every instruction edge ------------------------------------------------------------------------------------------------ */
typedef struct { uint32_t pc; uint64_t clk; uint16_t a, x, y, sp; uint8_t p; } Edge;
static Edge s_edges[1024];
static unsigned s_n_edges;
static void edge_hook(void *ctx, uint32_t pc24, uint64_t clk) {
  Sa1 *sa1 = (Sa1 *)ctx;
  const Interp816 *c = sa1->cpu;
  if (s_n_edges < 1024)
    s_edges[s_n_edges++] = (Edge){pc24, clk, c->a, c->x, c->y, c->sp, (uint8_t)(c->c | c->z << 1 | c->i << 2 | c->d << 3 | c->xf << 4 | c->mf << 5 | c->v << 6 | c->n << 7)};
}

static void every_edge(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  static Edge ref[1024];
  for (int mix = 0; mix <= 2; mix++)
    for (uint32_t seed = 1; seed <= 8; seed++) {
      Sa1 *a = boot(bw_a, 0x8200, true), *b = boot(bw_b, 0x8200, false);
      build_log(a, seed, 60000, mix);
      build_log(b, seed, 60000, mix);
      /* the interpreter, one instruction at a time (no target in the way) */
      unsigned n = 0;
      while (n < 400 && b->master_clock < 20000) {
        const uint32_t pc = ((uint32_t)b->cpu->k << 16) | b->cpu->pc;
        if (sa1_step(b, UINT64_MAX / 4)) break;
        const Interp816 *c = b->cpu;
        ref[n++] = (Edge){pc, b->master_clock, c->a, c->x, c->y, c->sp, (uint8_t)(c->c | c->z << 1 | c->i << 2 | c->d << 3 | c->xf << 4 | c->mf << 5 | c->v << 6 | c->n << 7)};
      }
      s_n_edges = 0;
      a->comp->edge_hook = edge_hook;
      a->comp->edge_ctx = a;
      sa1c_run_to(a, ref[n - 1].clk + 1);
      char what[160];
      snprintf(what, sizeof what, "mix %d seed %u: compiled made the interpreter's %u instructions (made %u)", mix, seed, n, s_n_edges);
      check(s_n_edges >= n, what);
      for (unsigned i = 0; i < n && i < s_n_edges; i++) {
        if (ref[i].pc != s_edges[i].pc || ref[i].clk != s_edges[i].clk || ref[i].a != s_edges[i].a || ref[i].x != s_edges[i].x ||
            ref[i].y != s_edges[i].y || ref[i].sp != s_edges[i].sp || ref[i].p != s_edges[i].p) {
          snprintf(what, sizeof what, "mix %d seed %u: edge %u pc %06X vs %06X clock %llu vs %llu", mix, seed, i, ref[i].pc, s_edges[i].pc,
                   (unsigned long long)ref[i].clk, (unsigned long long)s_edges[i].clk);
          check(0, what);
          break;
        }
      }
      sa1_destroy(a);
      sa1_destroy(b);
    }
}

/* ---- 2: due-time exactness and resume at any edge ------------------------------------------------------------------------------ */
static void due_and_resume(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  uint64_t made = 0, stops = 0;
  for (int mix = 0; mix <= 2; mix++)
    for (uint32_t seed = 1; seed <= 12; seed++) {
      Sa1 *a = boot(bw_a, 0x8200, true), *b = boot(bw_b, 0x8200, false);
      build_log(a, seed, 40000, mix);
      build_log(b, seed, 40000, mix);
      uint64_t t = 0;
      s_rand = seed * 31u + 5u;
      for (int step = 0; step < 900 && t < 20000; step++) {
        t += 1 + rnd(mix == 2 ? 13 : 37);
        sa1_sync_now(a, t);
        sa1_sync_now(b, t);
        char what[160];
        if (!same_deep(a, b)) {
          snprintf(what, sizeof what, "mix %d seed %u: compiled == interpreter at clock %llu (instr %llu vs %llu, clock %llu vs %llu)", mix, seed,
                   (unsigned long long)t, (unsigned long long)a->instructions, (unsigned long long)b->instructions,
                   (unsigned long long)a->master_clock, (unsigned long long)b->master_clock);
          check(0, what);
          break;
        }
        if (seed % 3 == 0 && step == 300) sa1c_set_enabled(a, false);   /* a switch in the middle, both ways */
        if (seed % 3 == 0 && step == 500) sa1c_set_enabled(a, true);
        if (seed % 4 == 0 && step % 50 == 25) { sa1_step(a, UINT64_MAX / 4); sa1_step(b, UINT64_MAX / 4); }   /* N interpreted at an arbitrary edge */
      }
      made += a->comp->insns;
      stops += a->comp->stops;
      check(b->comp->insns == 0, "the interpreted twin made no compiled instruction");
      sa1_destroy(a);
      sa1_destroy(b);
    }
  char what[160];
  snprintf(what, sizeof what, "compiled instructions were made (%llu) and some were stopped by the target (%llu)", (unsigned long long)made, (unsigned long long)stops);
  check(made > 2000 && stops > 20, what);
  /* a target at EVERY clock of a window */
  for (uint64_t t0 = 300; t0 < 420; t0++) {
    Sa1 *a = boot(bw_a, 0x8200, true), *b = boot(bw_b, 0x8200, false);
    build_log(a, 5, 20000, 1);
    build_log(b, 5, 20000, 1);
    sa1_sync_now(a, t0);
    sa1_sync_now(b, t0);
    sa1_sync_now(a, t0 + 200);
    sa1_sync_now(b, t0 + 200);
    if (!same_deep(a, b)) { snprintf(what, sizeof what, "target at every clock: %llu", (unsigned long long)t0); check(0, what); }
    sa1_destroy(a);
    sa1_destroy(b);
  }
}

/* ---- 3: IRQ and NMI in place, normal and diverted RTI -------------------------------------------------------------------------- */
static void interrupts(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  uint64_t normal[3] = {0, 0, 0}, diverted[3] = {0, 0, 0};
  for (int kind = 0; kind < 3; kind++)   /* 0 IRQ, 1 NMI, 2 IRQ whose handler rewrites its return address */
    for (uint32_t seed = 1; seed <= 6; seed++) {
      Sa1 *a = boot(bw_a, 0x8200, true), *b = boot(bw_b, 0x8200, false);
      for (int k = 0; k < 2; k++) {
        Sa1 *c = k ? b : a;
        c->cpu->i = false;
        c->io.sa1_irq_enable = true;
        c->io.sa1_nmi_enable = true;
        build_log(c, seed, 40000, 1);
      }
      if (kind == 2) {   /* IRQ vector -> the diverting handler */
        io_write_cpu(a, 0x2207, 0x20); io_write_cpu(b, 0x2207, 0x20);
      }
      uint64_t t = 0;
      s_rand = seed * 17u + 3u;
      for (int step = 0; step < 400 && t < 15000; step++) {
        t += 5 + rnd(40);
        sa1_sync_now(a, t);
        sa1_sync_now(b, t);
        if (step % 37 == 20) {   /* the S-CPU raises the SA-1's IRQ / NMI at this clock */
          io_write_cpu(a, 0x2200, kind == 1 ? 0x90 : 0x80);
          io_write_cpu(b, 0x2200, kind == 1 ? 0x90 : 0x80);
        }
        if (!same_deep(a, b)) { check(0, kind == 0 ? "IRQ handler compiled == interpreter" : kind == 1 ? "NMI handler compiled == interpreter" : "diverted RTI compiled == interpreter"); break; }
      }
      check(a->comp->irq_entries > 0, "the interrupt entry was made (by the interpreter) and the handler entered compiled");
      normal[kind] += a->comp->rti_normal;
      diverted[kind] += a->comp->rti_diverted;
      sa1_destroy(a);
      sa1_destroy(b);
    }
  check(normal[0] > 0 && diverted[0] == 0, "IRQ: RTI returned to where the interrupt was taken");
  check(normal[1] > 0 && diverted[1] == 0, "NMI: RTI returned to where the interrupt was taken");
  check(diverted[2] > 0, "a rewritten return address was seen at RTI (a non-normal return)");
}


/* ---- 6: wait loops handed to the loop engine ------------------------------------------------------------------------------------ */
static void arm_irq(Sa1 *c) { c->cpu->i = false; c->io.sa1_irq_enable = true; c->io.sa1_nmi_enable = true; }
static void act_on(Sa1 *c, int act, uint64_t when) {
  if (act == 1) sa1_cpu_write(c, 0, 0x3010, 1);          /* the polled byte */
  if (act == 2) sa1_cpu_write(c, 0, 0x2200, 0x80);       /* an IRQ request */
  if (act == 3) {                                         /* the timer: a match at clock `when` + 800 */
    io_write_sa1(c, 0x220a, 0x40);
    io_write_sa1(c, 0x2212, (uint8_t)((when + 800) / 4 % 256));
    io_write_sa1(c, 0x2213, 0);
    io_write_sa1(c, 0x2214, 1);
    io_write_sa1(c, 0x2215, 0);
    io_write_sa1(c, 0x2210, 3);
  }
}
static void wait_loops(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  unsigned scenes = 0, handed = 0, skipped_a = 0, skipped_b = 0, left = 0;
  const uint64_t sleeps0 = s_ls_sleeps;
  char what[200];
  for (int mix = 0; mix <= 2; mix++)
    for (uint32_t seed = 1; seed <= 8; seed++)
      for (int act = 0; act <= 3; act++) {
        const uint64_t when = 2400 + (uint64_t)seed * 173 + (uint64_t)act * 31, end = 7000;
        Sa1 *a = boot(bw_a, 0x8400, true), *b = boot(bw_b, 0x8400, false);
        build_log(a, seed, end + 800, mix);
        build_log(b, seed, end + 800, mix);
        if (act == 2) { arm_irq(a); arm_irq(b); }
        bool done = !act || act == 3;
        if (act == 3) { act_on(a, 3, 0); act_on(b, 3, 0); }
        uint64_t t = 0;
        bool same_all = true;
        while (t < end && same_all) {
          t += 97 + (t % 7) * 61;   /* catch-up targets all over the iterations */
          if (!done && t >= when) {
            sa1_sync_now(a, when); sa1_sync_now(b, when);
            act_on(a, act, when); act_on(b, act, when);
            done = true;
            t = when;
          }
          const uint64_t tt = t < end ? t : end;
          sa1_sync_now(a, tt); sa1_sync_now(b, tt);
          same_all = same_deep(a, b);
        }
        snprintf(what, sizeof what, "wait loop mix %d seed %u act %d at %llu: compiled == interpreter (clock %llu/%llu, %llu/%llu instructions, skips %llu/%llu)",
                 mix, seed, act, (unsigned long long)when, (unsigned long long)a->master_clock, (unsigned long long)b->master_clock,
                 (unsigned long long)a->instructions, (unsigned long long)b->instructions, (unsigned long long)a->loop_skips, (unsigned long long)b->loop_skips);
        check(same_all, what);
        scenes++;
        handed += a->comp->loop_handoffs > 0;
        skipped_a += a->loop_skips > 0;
        skipped_b += b->loop_skips > 0;
        left += act == 1 && a->cpu->pc >= 0x8408;
        check(b->comp->loop_handoffs == 0, "the interpreted twin handed nothing over");
        sa1_destroy(a);
        sa1_destroy(b);
      }
  snprintf(what, sizeof what, "wait loops: %u scenes, %u handed to the engine, skips in %u compiled / %u interpreted scenes, %u exits, %llu sleeps",
           scenes, handed, skipped_a, skipped_b, left, (unsigned long long)(s_ls_sleeps - sleeps0));
  check(handed > scenes / 2 && skipped_a > 0 && skipped_a + scenes / 8 >= skipped_b && left > 0, what);
  /* a loop that never repeats (a counter, not a wait) is given up after a while and the compiled tier goes on */
}

/* ---- 4: a register read with effects, done inline in order ---------------------------------------------------------------------- */
static void register_effects(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  Sa1 *a = boot(bw_a, 0x8300, true), *b = boot(bw_b, 0x8300, false);
  build_log(a, 3, 20000, 1);
  build_log(b, 3, 20000, 1);
  for (uint64_t t = 7; t < 3000; t += 11) {
    sa1_sync_now(a, t);
    sa1_sync_now(b, t);
    if (!same_deep(a, b)) { check(0, "LDA $2302 made by compiled code: equal"); break; }
  }
  check(a->comp->insns > 0, "the compiled routine with register accesses ran");
  sa1_destroy(a);
  sa1_destroy(b);
}

/* ---- 5: switch, mapping, held states ------------------------------------------------------------------------------------------- */
static void switch_mapping_holds(void) {
  static uint8_t bw[BWRAM_SIZE];
  Sa1 *a = boot(bw, 0x8200, false);
  build_log(a, 2, 20000, 1);
  sa1_sync_now(a, 3000);
  check(a->comp->insns == 0, "the switch off makes nothing");
  sa1_destroy(a);
  a = boot(bw, 0x8200, true);
  sa1c_map_refresh(a, a->comp);
  check(sa1c_lookup(a->comp, 0x008200u, 1, 0) != NULL, "entry found under the reset mapping");
  check(sa1c_lookup(a->comp, 0x008200u, 0, 0) == NULL, "no entry for another (m,x)");
  a->io.bank_select[0] = 1;
  a->io.bank_mode[0] = true;   /* the window below $40 now follows CXB: $00:8200 reads 1 MiB further on */
  sa1c_map_refresh(a, a->comp);
  check(sa1c_lookup(a->comp, 0x008200u, 1, 0) == NULL, "the entry is not run under another Super MMC mapping");
  a->io.bank_select[0] = 0;
  a->io.bank_mode[0] = false;
  sa1c_map_refresh(a, a->comp);
  check(sa1c_lookup(a->comp, 0x008200u, 1, 0) != NULL, "and again under the mapping it was compiled for");
  a->dma.kind = SA1_DMA_IRAM_BWRAM;
  check(sa1c_run_to(a, 100000) == 0, "a run beside an SA-1 DMA makes nothing");
  a->dma.kind = 0;
  a->cpu->e = true;
  check(sa1c_run_to(a, 100000) == 0, "emulation mode is the interpreter's");
  check(sa1c_generated_table() == NULL, "no generated table is linked into the test");
  sa1_destroy(a);
}

int main(void) {
  memset(rom + 0x100, 0xea, 0x100);
  static const uint8_t irq_h[] = {0xa9, 0x80, 0x8d, 0x0b, 0x22, 0x40};                              /* 8100 LDA #$80 ; STA $220B ; RTI */
  static const uint8_t nmi_h[] = {0xa9, 0x10, 0x8d, 0x0b, 0x22, 0x40};                              /* 8110 LDA #$10 ; STA $220B ; RTI */
  static const uint8_t div_h[] = {0xa9, 0x0f, 0x8d, 0xfd, 0x01, 0xa9, 0x80, 0x8d, 0x0b, 0x22, 0x40};   /* 8120 return to $820F */
  static const uint8_t prog[] = {0xa2, 0x00, 0x00, 0xbd, 0x00, 0x30, 0x9d, 0x00, 0x31, 0xe8,        /* 8200 LDX #0 ; LDA $3000,X ; STA $3100,X ; INX */
                                 0xe0, 0x08, 0x00, 0xd0, 0xf4, 0x80, 0xfe};                          /* CPX #8 ; BNE $8203 ; BRA $820F */
  static const uint8_t latch[] = {0xad, 0x02, 0x23, 0x8d, 0x00, 0x32, 0x80, 0xfe};                  /* 8300 LDA $2302 ; STA $3200 ; BRA $8306 */
  static const uint8_t wait[] = {0xa2, 0x00, 0x00, 0xad, 0x10, 0x30, 0xf0, 0xfb, 0x8d, 0x11, 0x30, 0x80, 0xfe};   /* 8400 LDX #0 ; LDA $3010 ; BEQ $8403 ; STA $3011 ; BRA */
  memcpy(rom + 0x400, wait, sizeof wait);
  memcpy(rom + 0x100, irq_h, sizeof irq_h);
  memcpy(rom + 0x110, nmi_h, sizeof nmi_h);
  memcpy(rom + 0x120, div_h, sizeof div_h);
  memcpy(rom + 0x200, prog, sizeof prog);
  memcpy(rom + 0x300, latch, sizeof latch);
  if (!sa1_timing_is_accurate()) {
    puts("sa1_compiled_test: SKIP (accurate model only)");
    return 0;
  }
  aot_cycle_shapes_init();
  shapes_match();
  every_edge();
  due_and_resume();
  interrupts();
  wait_loops();
  register_effects();
  switch_mapping_holds();
  if (fails) return 1;
  puts("sa1_compiled_test: PASS");
  return 0;
}
