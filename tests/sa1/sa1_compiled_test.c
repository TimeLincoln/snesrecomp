/* Compiled SA-1 code against the interpreter (designs/sa1-compile.md, section 9). Built against sa1.c itself (it #includes it, as
 * sa1_loop_sleep_test.c does) with hand-written instruction bodies that follow the contract the generator's output follows
 * (S->w registers, cpu_read8/cpu_write8 through sa1c_target.h, extras, next pc24); the accessors, shape-driven timing walk, commit,
 * dispatch and the shared step end are the real ones.
 *
 *  1. per-instruction clocks, waits and state of a compiled routine equal the interpreter's against scripted S-CPU lock logs (plain
 *     cycles on every memory, refresh, DMA stretches, patterns), with catch-up targets at every few clocks (so the target falls
 *     inside every instruction: deadline exactness, resume at arbitrary edges in both directions);
 *  2. the switch off (sa1c_set_enabled false) reproduces the interpreter and makes nothing; a switch in the middle of a run
 *     (compiled, interpreted, compiled) equals the interpreter;
 *  3. an IRQ in place: the entry is the interpreter's, the handler is compiled (LDA #imm, STA $220B, RTI), the RTI returns to
 *     compiled code, state equal to the twin at every sync;
 *  4. an instruction the compiled tier must not make (a read of $2302, which latches counters) is left to the interpreter, equal;
 *  5. the dispatch table is valid only under the Super MMC state it was compiled for; a held SA-1 DMA makes the run stop. */
#define _POSIX_C_SOURCE 200112L
#include "../../runner/src/snes/sa1.c"

#include <stdio.h>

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

/* ---- bodies: what the generator emits for these instructions (m=1, x=0) ---- */
static void nz8(CpuState *cpu, uint8_t v) { cpu->_flag_Z = v == 0; cpu->_flag_N = (v >> 7) & 1; }
static void nz16(CpuState *cpu, uint16_t v) { cpu->_flag_Z = v == 0; cpu->_flag_N = (v >> 15) & 1; }

static uint32_t b_ldx_imm0(Sa1C *S) { CpuState *cpu = &S->w; cpu->X = 0; nz16(cpu, cpu->X); return 0x008203u; }
static uint32_t b_lda_absx(Sa1C *S) {
  CpuState *cpu = &S->w;
  { uint16 _b = 0x3000u; if ((uint16)((uint16)(_b + cpu->X) ^ _b) & 0xFF00u) S->extras |= SA1C_X_CROSS; }
  uint8 v = cpu_read8(cpu, cpu->DB, (uint16)(0x3000u + cpu->X));
  cpu->A = (uint16)((cpu->A & 0xFF00u) | v);
  nz8(cpu, v);
  return 0x008206u;
}
static uint32_t b_sta_absx(Sa1C *S) {
  CpuState *cpu = &S->w;
  cpu_write8(cpu, cpu->DB, (uint16)(0x3100u + cpu->X), (uint8)cpu->A);
  return 0x008209u;
}
static uint32_t b_inx(Sa1C *S) { CpuState *cpu = &S->w; cpu->X = (uint16)(cpu->X + 1); nz16(cpu, cpu->X); return 0x00820Au; }
static uint32_t b_cpx8(Sa1C *S) {
  CpuState *cpu = &S->w;
  const uint32_t t = (uint32_t)cpu->X - 8u;
  cpu->_flag_C = cpu->X >= 8; nz16(cpu, (uint16)t);
  return 0x00820Du;
}
static uint32_t b_bne(Sa1C *S) {
  CpuState *cpu = &S->w;
  if (cpu->_flag_Z == 0) { S->extras |= SA1C_X_TAKEN; return 0x008203u; }
  return 0x00820Fu;
}
static uint32_t b_bra_self(Sa1C *S) { S->extras |= SA1C_X_TAKEN; return 0x00820Fu; }

/* handler at $8100: LDA #$80 ; STA $220B ; RTI */
static uint32_t b_lda_imm80(Sa1C *S) { CpuState *cpu = &S->w; cpu->A = (uint16)((cpu->A & 0xFF00u) | 0x80u); nz8(cpu, 0x80); return 0x008102u; }
static uint32_t b_sta_220b(Sa1C *S) { CpuState *cpu = &S->w; cpu_write8(cpu, 0x00, 0x220Bu, (uint8)cpu->A); return 0x008105u; }
static uint32_t b_rti(Sa1C *S) {
  CpuState *cpu = &S->w;
  cpu->S = (uint16)(cpu->S + 1);
  cpu->P = cpu_read8(cpu, 0x00, cpu->S);
  cpu_p_to_mirrors(cpu);
  cpu->S = (uint16)(cpu->S + 1);
  const uint16 w = cpu_read16(cpu, 0x00, cpu->S);
  cpu->S = (uint16)(cpu->S + 1);
  cpu->S = (uint16)(cpu->S + 1);
  const uint8 b = cpu_read8(cpu, 0x00, cpu->S);
  return ((uint32_t)b << 16) | w;
}

/* $8300: LDA $2302 (a latch: effects) ; STA $3200 ; BRA self */
static uint32_t b_lda_2302(Sa1C *S) { CpuState *cpu = &S->w; uint8 v = cpu_read8(cpu, 0x00, 0x2302u); cpu->A = (uint16)((cpu->A & 0xFF00u) | v); nz8(cpu, v); return 0x008303u; }
static uint32_t b_sta_3200(Sa1C *S) { CpuState *cpu = &S->w; cpu_write8(cpu, 0x00, 0x3200u, (uint8)cpu->A); return 0x008306u; }
static uint32_t b_bra_8306(Sa1C *S) { S->extras |= SA1C_X_TAKEN; return 0x008306u; }

#define OFF(pc) ((pc) - 0x8000u)
static const Sa1cEntry s_entries[] = {
  {0x008100u, OFF(0x8100u), 1, 0, 0xA9, 2, b_lda_imm80},
  {0x008102u, OFF(0x8102u), 1, 0, 0x8D, 3, b_sta_220b},
  {0x008105u, OFF(0x8105u), 1, 0, 0x40, 1, b_rti},
  {0x008200u, OFF(0x8200u), 1, 0, 0xA2, 3, b_ldx_imm0},
  {0x008203u, OFF(0x8203u), 1, 0, 0xBD, 3, b_lda_absx},
  {0x008206u, OFF(0x8206u), 1, 0, 0x9D, 3, b_sta_absx},
  {0x008209u, OFF(0x8209u), 1, 0, 0xE8, 1, b_inx},
  {0x00820Au, OFF(0x820Au), 1, 0, 0xE0, 3, b_cpx8},
  {0x00820Du, OFF(0x820Du), 1, 0, 0xD0, 2, b_bne},
  {0x00820Fu, OFF(0x820Fu), 1, 0, 0x80, 2, b_bra_self},
  {0x008300u, OFF(0x8300u), 1, 0, 0xAD, 3, b_lda_2302},
  {0x008303u, OFF(0x8303u), 1, 0, 0x8D, 3, b_sta_3200},
  {0x008306u, OFF(0x8306u), 1, 0, 0x80, 2, b_bra_8306},
};
static const Sa1cTable s_table = {SA1C_ABI, (uint32_t)(sizeof s_entries / sizeof s_entries[0]), s_entries};

static bool same(const Sa1 *a, const Sa1 *b) {
  const size_t regs = offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a);
  return a->master_clock == b->master_clock && a->instructions == b->instructions && a->step.partial == b->step.partial &&
         !memcmp(&a->cpu->a, &b->cpu->a, regs) && !memcmp(a->iram, b->iram, sizeof(a->iram)) && !memcmp(a->bwram, b->bwram, BWRAM_SIZE) &&
         a->h_counter == b->h_counter;
}
static bool same_deep(const Sa1 *a, const Sa1 *b) {
  return same(a, b) && a->v_counter == b->v_counter && !memcmp(&a->io, &b->io, sizeof a->io) && !memcmp(&a->fetch, &b->fetch, sizeof a->fetch) &&
         a->step.pending == b->step.pending && a->step.pending_polled == b->step.pending_polled && a->open_bus == b->open_bus &&
         a->interrupt_vector_kind == b->interrupt_vector_kind && a->step.count == b->step.count &&
         !memcmp(a->step.value, b->step.value, sizeof a->step.value) && a->writes == b->writes;
}

static Sa1 *boot(uint8_t *bwram, uint16_t vector, bool compiled) {
  memset(bwram, 0, BWRAM_SIZE);
  Sa1 *chip = sa1_create(rom, ROM_SIZE, bwram, BWRAM_SIZE);
  if (!chip) exit(91);
  sa1_cpu_write(chip, 0, 0x2203, (uint8_t)vector);
  sa1_cpu_write(chip, 0, 0x2204, (uint8_t)(vector >> 8));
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

/* 1 and 2 */
static void routine_vs_interpreter(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  uint64_t made_total = 0, aborted_total = 0;
  for (int mix = 0; mix <= 2; mix++)
    for (uint32_t seed = 1; seed <= 12; seed++) {
      Sa1 *a = boot(bw_a, 0x8200, true), *b = boot(bw_b, 0x8200, false);
      build_log(a, seed, 40000, mix);
      build_log(b, seed, 40000, mix);
      uint64_t t = 0;
      s_rand = seed * 31u + 5u;
      bool switched_off = false;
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
        if (seed % 3 == 0 && step == 300) { sa1c_set_enabled(a, false); switched_off = true; }   /* a switch in the middle */
        if (seed % 3 == 0 && step == 500) { sa1c_set_enabled(a, true); switched_off = false; }
        (void)switched_off;
      }
      made_total += a->comp->made;
      aborted_total += a->comp->not_made_target;
      check(b->comp->made == 0, "the interpreted twin made no compiled instruction");
      sa1_destroy(a);
      sa1_destroy(b);
    }
  char what[160];
  snprintf(what, sizeof what, "compiled instructions were made (%llu) and some reached the target (%llu)", (unsigned long long)made_total,
           (unsigned long long)aborted_total);
  check(made_total > 2000 && aborted_total > 20, what);
}

/* 3: IRQ in place */
static void irq_in_place(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  for (uint32_t seed = 1; seed <= 6; seed++) {
    Sa1 *a = boot(bw_a, 0x8200, true), *b = boot(bw_b, 0x8200, false);
    for (int k = 0; k < 2; k++) {
      Sa1 *c = k ? b : a;
      c->cpu->i = false;
      c->io.sa1_irq_enable = true;
      build_log(c, seed, 40000, 1);
    }
    uint64_t t = 0;
    s_rand = seed * 17u + 3u;
    for (int step = 0; step < 400 && t < 15000; step++) {
      t += 5 + rnd(40);
      sa1_sync_now(a, t);
      sa1_sync_now(b, t);
      if (step % 37 == 20) {   /* the S-CPU raises the SA-1's IRQ at this clock */
        io_write_cpu(a, 0x2200, 0x80);
        io_write_cpu(b, 0x2200, 0x80);
      }
      if (!same_deep(a, b)) { check(0, "IRQ handler compiled == interpreter"); break; }
    }
    check(a->comp->irq > 0, "the interrupt entry was left to the interpreter");
    check(a->comp->made > 0, "compiled instructions ran (handler included)");
    sa1_destroy(a);
    sa1_destroy(b);
  }
}

/* 4: an instruction with effects */
static void effects_left_to_interpreter(void) {
  static uint8_t bw_a[BWRAM_SIZE], bw_b[BWRAM_SIZE];
  Sa1 *a = boot(bw_a, 0x8300, true), *b = boot(bw_b, 0x8300, false);
  build_log(a, 3, 20000, 1);
  build_log(b, 3, 20000, 1);
  for (uint64_t t = 7; t < 3000; t += 11) {
    sa1_sync_now(a, t);
    sa1_sync_now(b, t);
    if (!same_deep(a, b)) { check(0, "LDA $2302 left to the interpreter: equal"); break; }
  }
  check(a->comp->not_made_bad > 0, "the read with effects was counted as not made (bad)");
  sa1_destroy(a);
  sa1_destroy(b);
}

/* 5: mapping and held states */
static void mapping_and_holds(void) {
  static uint8_t bw[BWRAM_SIZE];
  Sa1 *a = boot(bw, 0x8200, true);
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
  const uint64_t before = a->comp->dma;
  check(sa1c_run_to(a, 100000) == 0 && a->comp->dma == before + 1, "a run beside an SA-1 DMA makes nothing");
  a->dma.kind = 0;
  a->cpu->e = true;
  check(sa1c_run_to(a, 100000) == 0 && a->comp->emu == 1, "emulation mode is the interpreter's");
  check(sa1c_generated_table() == NULL, "no generated table is linked into the test");
  sa1_destroy(a);
}

int main(void) {
  memset(rom + 0x100, 0xea, 0x10);
  static const uint8_t handler[] = {0xa9, 0x80, 0x8d, 0x0b, 0x22, 0x40};                            /* 8100 LDA #$80 ; STA $220B ; RTI */
  static const uint8_t prog[] = {0xa2, 0x00, 0x00, 0xbd, 0x00, 0x30, 0x9d, 0x00, 0x31, 0xe8,       /* 8200 LDX #0 ; LDA $3000,X ; STA $3100,X ; INX */
                                 0xe0, 0x08, 0x00, 0xd0, 0xf4, 0x80, 0xfe};                         /* CPX #8 ; BNE $8203 ; BRA $820F */
  static const uint8_t latch[] = {0xad, 0x02, 0x23, 0x8d, 0x00, 0x32, 0x80, 0xfe};                 /* 8300 LDA $2302 ; STA $3200 ; BRA $8306 */
  memcpy(rom + 0x100, handler, sizeof handler);
  memcpy(rom + 0x200, prog, sizeof prog);
  memcpy(rom + 0x300, latch, sizeof latch);
  if (!sa1_timing_is_accurate()) {
    puts("sa1_compiled_test: SKIP (accurate model only)");
    return 0;
  }
  if (!aot_cycle_shape || !aot_shape_expand) { puts("sa1_compiled_test: SKIP (no shape table linked)"); return 0; }
  routine_vs_interpreter();
  irq_in_place();
  effects_left_to_interpreter();
  mapping_and_holds();
  if (fails) return 1;
  puts("sa1_compiled_test: PASS");
  return 0;
}
