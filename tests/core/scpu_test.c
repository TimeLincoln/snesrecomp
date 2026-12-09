#define _POSIX_C_SOURCE 200809L
/* The S-CPU wrapper on the new core: a small synthetic program (hand-assembled bytes, no game code) gives the same cycle log as
 * interp816 run directly, under both timing models; halts shift the rest by their table length; an IRQ is taken only at the shape's
 * end row. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_scpu.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }

static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static const uint8_t k_prog[] = {
  /* 8000 */ 0x18, 0xfb, 0x58,                   /* CLC XCE CLI */
  /* 8003 */ 0xc2, 0x30,                         /* REP #$30 */
  /* 8005 */ 0xa9, 0x34, 0x12,                   /* LDA #$1234 */
  /* 8008 */ 0x8f, 0x00, 0x01, 0x7e,             /* STA $7E0100 */
  /* 800C */ 0xa2, 0x05, 0x00,                   /* LDX #5 */
  /* 800F */ 0x9f, 0x00, 0x02, 0x7e,             /* loop: STA $7E0200,X */
  /* 8013 */ 0x1a, 0xca,                         /* INC A, DEX */
  /* 8015 */ 0xd0, 0xf8,                         /* BNE loop */
  /* 8017 */ 0xa0, 0xf0, 0x01,                   /* LDY #$01F0 */
  /* 801A */ 0xb9, 0x20, 0x00,                   /* LDA $0020,Y (page cross) */
  /* 801D */ 0x48, 0x68, 0xeb,                   /* PHA PLA XBA */
  /* 8020 */ 0x20, 0x00, 0x81,                   /* JSR $8100 */
  /* 8023 */ 0xe2, 0x20,                         /* SEP #$20 */
  /* 8025 */ 0xa9, 0x7f, 0x69, 0x01,             /* LDA #$7F ADC #1 */
  /* 8029 */ 0xc2, 0x30,                         /* REP #$30 */
  /* 802B */ 0xa9, 0x03, 0x00,                   /* LDA #3 */
  /* 802E */ 0xa2, 0x00, 0x03, 0xa0, 0x00, 0x04, /* LDX #$0300 LDY #$0400 */
  /* 8034 */ 0x54, 0x7e, 0x7e,                   /* MVN 7E,7E */
  /* 8037 */ 0x4c, 0x37, 0x80                    /* JMP $8037 */
};
static const uint8_t k_sub[] = { 0x5b, 0xa5, 0x10, 0x3a, 0x60 };   /* TCD LDA $10 DEC A RTS */
static const uint8_t k_irq[] = { 0x40 };                            /* RTI */

static void load_prog(CorePlainBus *b) {
  memcpy(b->mem + 0x8000, k_prog, sizeof k_prog); memcpy(b->mem + 0x8100, k_sub, sizeof k_sub); memcpy(b->mem + 0x9000, k_irq, sizeof k_irq);
  b->mem[0xffee] = 0x00; b->mem[0xffef] = 0x90;          /* native IRQ vector */
  b->mem[0xfffc] = 0x00; b->mem[0xfffd] = 0x80;          /* reset vector */
  for (unsigned i = 0; i < 0x40; i++) b->mem[0x10 + i] = (uint8_t)(0x11 * i + 3);
}

/* ---- the reference: interp816 run directly, one entry per bus cycle, clocks from the model's bus rows ---- */
typedef struct RefEnt { uint64_t start, len; uint32_t addr; uint8_t type; } RefEnt;
typedef struct Ref { CorePlainBus pb; const ShapeModel *m; uint64_t t; RefEnt *e; unsigned n, cap; Interp816 *cpu; unsigned arm_n; } Ref;   /* arm_n: raise the IRQ in the interpreter once n cycles are logged (the idleIRQ opcodes: pending from their last cycle) */
static void ref_add(Ref *r, uint8_t type, uint32_t addr, unsigned len) {
  if (r->n == r->cap) { r->cap = r->cap ? r->cap * 2 : 1024; r->e = realloc(r->e, r->cap * sizeof *r->e); }
  r->e[r->n++] = (RefEnt){ r->t, len, addr, type }; r->t += len;
  if (r->arm_n && r->n == r->arm_n) { r->cpu->irqWanted = true; r->arm_n = 0; }
}
static uint8_t ref_read(void *c, uint32_t a) { Ref *r = c; ref_add(r, CORE_ACC_READ, a, shape_bus_clocks(r->m, a, 0)); return r->pb.mem[a & 0xffffff]; }
static void ref_write(void *c, uint32_t a, uint8_t v) { Ref *r = c; ref_add(r, CORE_ACC_WRITE, a, shape_bus_clocks(r->m, a, 0)); r->pb.mem[a & 0xffffff] = v; }
static void ref_idle(void *c) { Ref *r = c; ref_add(r, CORE_ACC_IDLE, 0, r->m->internal_clocks); }

static void ref_run_init(Ref *r, Interp816 **cpu, const ShapeModel *m) {
  memset(r, 0, sizeof *r); CoreBus unused; core_plain_bus_init(&r->pb, &unused); load_prog(&r->pb); r->m = m;
  *cpu = interp816_init(r, ref_read, ref_write); interp816_set_idle_handler(*cpu, ref_idle);
  r->cpu = *cpu;
  interp816_reset(*cpu); r->n = 0; r->t = 0;   /* the reset reads its vector: not part of the log */
  (*cpu)->pc = 0x8000; (*cpu)->k = 0; (*cpu)->sp = 0x1ff; (*cpu)->brkHookEnabled = false;
}

typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; } Rig;
static int rig_init(Rig *r, const ShapeModel *m) {
  memset(r, 0, sizeof *r);
  if (!core_plain_bus_init(&r->pb, &r->bus)) return 0;
  load_prog(&r->pb);
  if (!core_scpu_init(&r->c, &r->bus, m)) return 0;
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, 0x008000); r->c.cpu->sp = 0x1ff;
  return 1;
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

/* The new core's log without events == the reference, entry by entry (start, length, address, access type). */
static void test_equals_interp(const char *model, unsigned nsteps) {
  const ShapeModel *m = shape_model_find(model);
  CHECK(m != NULL); if (!m) return;
  Ref ref; Interp816 *rc; ref_run_init(&ref, &rc, m);
  for (unsigned i = 0; i < nsteps; i++) interp816_runOpcode(rc);
  Rig r; CHECK(rig_init(&r, m));
  for (unsigned i = 0; i < nsteps; i++) core_scpu_step(&r.s, &r.s.member[0], &r.c);
  CHECK(r.c.log.count == ref.n);
  unsigned bad = 0;
  for (unsigned i = 0; i < ref.n && i < r.c.log.count; i++) {
    const QmEntry *e = &r.c.log.e[i];
    if (e->start != ref.e[i].start || e->length != ref.e[i].len || e->arg != ref.e[i].addr || e->reserved != ref.e[i].type) {
      if (bad++ < 3) fprintf(stderr, "  [%s] entry %u: core start=%llu len=%llu adr=%06x type=%u; ref start=%llu len=%llu adr=%06x type=%u\n", model, i,
          (unsigned long long)e->start, (unsigned long long)e->length, e->arg, e->reserved,
          (unsigned long long)ref.e[i].start, (unsigned long long)ref.e[i].len, ref.e[i].addr, ref.e[i].type);
    }
  }
  CHECK(bad == 0);
  CHECK(core_log_clock(&r.c.log) == ref.t && r.c.part.clock == ref.t);
  CHECK(r.c.cpu->pc == rc->pc && r.c.cpu->a == rc->a && r.c.cpu->x == rc->x && r.c.cpu->y == rc->y && r.c.cpu->sp == rc->sp && r.c.cpu->dp == rc->dp);   /* same machine state */
  CHECK(memcmp(r.pb.mem + 0x7e0000, ref.pb.mem + 0x7e0000, 0x400) == 0);   /* the same stores landed */
  rig_free(&r); interp816_free(rc); core_plain_bus_free(&ref.pb); free(ref.e);
}

/* Halts (an HDMA-like and a refresh-like) cut instructions at their shape edges: take the halt entries out and every other entry is the
 * reference's, shifted by the halts' lengths before it; the halts' lengths are the device's own halt table (refresh 40; an HDMA line with 8 clocks of work: 8 + 18 under bsnes, 8 + 19 under fpga: the fpga fixed part is 9). */

static void test_halts(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  Ref ref; Interp816 *rc; ref_run_init(&ref, &rc, m);
  const unsigned nsteps = 60;
  for (unsigned i = 0; i < nsteps; i++) interp816_runOpcode(rc);
  Rig r; CHECK(rig_init(&r, m)); 
  CoreHaltEvent h[6]; unsigned nh = 0;
  static const uint64_t due[6] = { 37, 61, 300, 301, 512, 700 };
  for (unsigned i = 0; i < 6; i++) { core_halt_init(&h[nh], i & 1 ? QM_EVENT_HALT_REFRESH : QM_EVENT_HALT_HDMA, &r.c.part, due[i], 0, i & 1 ? HALT_ROLE_REFRESH : HALT_ROLE_HDMA_LINE, i & 1 ? 0 : 8); core_sched_schedule(&r.s, &h[nh].h.ev); nh++; }
  for (unsigned i = 0; i < nsteps; i++) core_scpu_step(&r.s, &r.s.member[0], &r.c);
  uint64_t shift = 0, covered = 0; unsigned bi = 0, taken = 0, bad = 0;
  for (unsigned i = 0; i < r.c.log.count; i++) {
    const QmEntry *e = &r.c.log.e[i];
    if (e->kind >= QM_EVENT_FIRST) { shift += e->length; taken++; continue; }
    if (bi >= ref.n) { bad++; break; }
    /* a piece of reference cycle bi: it starts where the cycle (plus what was already published of it) would, shifted by the halts so far */
    if (e->start != ref.e[bi].start + covered + shift || e->arg != ref.e[bi].addr || e->reserved != ref.e[bi].type) {
      if (bad++ < 3) fprintf(stderr, "  halts[%s] entry %u start %llu want %llu\n", model, i, (unsigned long long)e->start, (unsigned long long)(ref.e[bi].start + covered + shift));
    }
    covered += e->length;
    if (covered == ref.e[bi].len) { bi++; covered = 0; } else if (covered > ref.e[bi].len) bad++;
  }
  CHECK(taken == 6 && bad == 0 && bi == ref.n && covered == 0);
  CHECK(core_log_clock(&r.c.log) == ref.t + shift && shift == (strcmp(model, "fpga") ? 26u : 27u) * 3 + 40 * 3);
  rig_free(&r); interp816_free(rc); core_plain_bus_free(&ref.pb); free(ref.e);
}

static void test_irq_row(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  for (uint64_t due = 0; due < 460; due++) {   /* every due time across the first instructions: each boundary is crossed on both sides */
    /* reference: raise the IRQ at the first instruction end whose last cycle starts at or after the due time */
    Ref ref; Interp816 *rc; ref_run_init(&ref, &rc, m);
    const unsigned nsteps = 40; uint64_t want_entry_start = 0; int raised = 0; unsigned raised_at_n = 0;
    /* the sample point of the last cycle (cut-rule data, written out here independently): bsnes at its start; fpga 4 clocks after (measured, facts/dma-fpga-sim.md) */
    const int sample = strcmp(model, "fpga") ? 0 : 4;
    /* bsnes idleIRQ opcodes (instructions-other/-modify.cpp: L idleIRQ()) */
    static const uint8_t idle_ops[] = { 0x18, 0x38, 0x58, 0x78, 0xb8, 0xd8, 0xf8, 0xaa, 0xa8, 0x8a, 0x9b, 0x98, 0xbb, 0x5b, 0x1b, 0x7b, 0x3b, 0xba, 0x9a, 0x1a, 0x3a, 0xe8, 0xc8, 0xca, 0x88, 0x0a, 0x4a, 0x2a, 0x6a, 0xea, 0xfb };
    for (unsigned i = 0; i < nsteps; i++) {
      const unsigned n0 = ref.n;
      const uint32_t pc24 = ((uint32_t)rc->k << 16) | rc->pc;
      int idle_op = 0; for (unsigned q = 0; q < sizeof idle_ops; q++) if (ref.pb.mem[pc24] == idle_ops[q]) idle_op = 1;
      int armed = 0;
      /* a 2-cycle implied opcode with the interrupt pending at its last cycle: interp816 sees it from the last cycle (it reads PC there) */
      if (!raised && !rc->irqWanted && idle_op && !rc->i && (int64_t)(ref.t + shape_bus_clocks(m, pc24, 0)) + sample >= (int64_t)due) { ref.arm_n = n0 + 1; armed = 1; }
      const int start_i = rc->i; const uint8_t op = ref.pb.mem[pc24];
      interp816_runOpcode(rc);
      ref.arm_n = 0;
      if (armed) { raised = 1; want_entry_start = ref.t; raised_at_n = ref.n; }
      else if (!raised && !rc->irqWanted) {
        if ((int64_t)ref.e[ref.n - 1].start + sample >= (int64_t)due && ref.n > n0) {
          rc->irqWanted = true; raised = 1; want_entry_start = ref.t; raised_at_n = ref.n;
          /* SEI CLI PLP REP SEP: bsnes decides by the I flag from before (interp816 records it when the line is up as the opcode runs: the same record) */
          if (op == 0x78 || op == 0x58 || op == 0x28 || op == 0xc2 || op == 0xe2) rc->irqSample = ((uint32_t)(start_i ? 2 : 1) << 24) | ((uint32_t)rc->k << 16) | rc->pc;
        }
      }
    }
    Rig r; CHECK(rig_init(&r, m));
    CoreInterruptEvent irq; core_scpu_irq_init(&irq, &r.c, QM_EVENT_IRQ, due, 1); core_sched_schedule(&r.s, &irq.irq.ev);
    for (unsigned i = 0; i < nsteps; i++) core_scpu_step(&r.s, &r.s.member[0], &r.c);
    CHECK(raised);
    /* the entry unit starts exactly where the reference's interrupt entry starts, and the logs are identical (no halt is involved) */
    CHECK(r.c.log.count == ref.n);
    unsigned bad = 0, first = 0; for (unsigned i = 0; i < ref.n && i < r.c.log.count; i++) if (r.c.log.e[i].start != ref.e[i].start || r.c.log.e[i].arg != ref.e[i].addr) { if (!bad++) first = i; }
    if (bad) fprintf(stderr, "  irq due=%llu %s first bad entry %u (raised at %u): core start %llu adr %06x, ref start %llu adr %06x\n", (unsigned long long)due, model, first, raised_at_n, (unsigned long long)r.c.log.e[first].start, r.c.log.e[first].arg, (unsigned long long)ref.e[first].start, ref.e[first].addr);
    CHECK(bad == 0);
    CHECK(raised_at_n < ref.n && r.c.log.e[raised_at_n].start == want_entry_start);   /* first cycle after the instruction that saw it: never inside one */
    /* the entry is interp816's through its shape (no entry model of the core's own): native mode (the program ran CLC XCE), 8 cycles:
     * read(PC), internal, PB, PCh, PCl, P pushed, vector lo, vector hi */
    {   /* the vector low read ends the entry's 8 cycles: 6 before it, one after, then the handler (the request may wait for CLI: find it) */
      unsigned v = raised_at_n; while (v < r.c.log.count && r.c.log.e[v].arg != 0xffee) v++;
      CHECK(v >= 6 && v + 2 < r.c.log.count);
      if (v >= 6 && v + 2 < r.c.log.count) {
        const QmEntry *en = &r.c.log.e[v - 6];
        CHECK(en[1].length == m->internal_clocks && en[1].arg == 0);   /* the internal cycle after read(PC) */
        CHECK(en[0].arg == ref.e[v - 6].addr && en[7].arg == 0xffef && en[8].arg == 0x9000);
        CHECK(en[2].arg == en[3].arg + 1 && en[3].arg == en[4].arg + 1 && en[4].arg == en[5].arg + 1);   /* PB PCh PCl P pushed downward */
      }
    }
    rig_free(&r); interp816_free(rc); core_plain_bus_free(&ref.pb); free(ref.e);
  }
}

int main(void) {
  shape_models_register_builtins();
  test_equals_interp("bsnes", 150); test_equals_interp("fpga", 150);
  test_halts("bsnes"); test_halts("fpga");
  test_irq_row("bsnes"); test_irq_row("fpga");
  CHECK(core_events_unshaped() == 0);   /* every halt length came from the real halt table */
  if (g_fail) { fprintf(stderr, "core scpu: %d failures\n", g_fail); return 1; }
  printf("core scpu: ok\n"); return 0;
}
