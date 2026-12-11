#define _POSIX_C_SOURCE 200809L
/* The tier bridge: a compiled instruction published by shape id equals the interpreter's publication of the same instruction
 * (with and without events inside); a merged block equals its members published one by one; the next-event value is the one
 * compare; handback carries machine state to the interpreter at an edge and back. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static const uint8_t k_prog[] = {
  0x18, 0xfb, 0xc2, 0x30,                       /* CLC XCE REP #$30 */
  0xa9, 0x34, 0x12, 0x8f, 0x00, 0x01, 0x7e,     /* LDA #$1234; STA $7E0100 */
  0xa2, 0x03, 0x00,                             /* LDX #3 */
  0x9f, 0x00, 0x02, 0x7e, 0xca, 0xd0, 0xf9,     /* loop: STA $7E0200,X; DEX; BNE loop */
  0x48, 0x68, 0xeb, 0xea, 0xea, 0xea,           /* PHA PLA XBA NOP NOP NOP */
  0x4c, 0x1b, 0x80                              /* JMP self */
};
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; } Rig;
static void rig_init(Rig *r, const ShapeModel *m) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus); memcpy(r->pb.mem + 0x8000, k_prog, sizeof k_prog);
  core_scpu_init(&r->c, &r->bus, m); core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, 0x8000); r->c.cpu->sp = 0x1ff;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }


static int same_entry(const QmEntry *x, const QmEntry *y) {   /* field by field: the struct has trailing padding */
  return x->start == y->start && x->length == y->length && x->unit_offset == y->unit_offset && x->pos == y->pos && x->arg == y->arg &&
         x->kind == y->kind && x->producer == y->producer && x->reserved == y->reserved;
}

/* The interpreter publishes N instructions; the compiled tier publishes the same instructions by (key, extras, addresses) the interpreter
 * recorded. Same events scheduled in both. The logs must be identical. */
static void test_insn_equals_interp(const char *model, int with_events) {
  const ShapeModel *m = shape_model_find(model);
  Rig a, b; rig_init(&a, m); rig_init(&b, m);
  CoreHaltEvent ha[4], hb[4]; static const uint64_t due[4] = { 25, 90, 91, 260 };
  if (with_events) for (unsigned i = 0; i < 4; i++) {
    core_halt_init(&ha[i], i & 1 ? QM_EVENT_HALT_REFRESH : QM_EVENT_HALT_HDMA, &a.c.part, due[i], 0, i & 1 ? HALT_ROLE_REFRESH : HALT_ROLE_HDMA_LINE, i & 1 ? 0 : 8); core_sched_schedule(&a.s, &ha[i].h.ev);
    core_halt_init(&hb[i], i & 1 ? QM_EVENT_HALT_REFRESH : QM_EVENT_HALT_HDMA, &b.c.part, due[i], 0, i & 1 ? HALT_ROLE_REFRESH : HALT_ROLE_HDMA_LINE, i & 1 ? 0 : 8); core_sched_schedule(&b.s, &hb[i].h.ev);
  }
  for (unsigned i = 0; i < 40; i++) {
    core_scpu_step(&a.s, &a.s.member[0], &a.c);                       /* interpreter tier */
    uint32_t addr[CORE_SCPU_MAX_CYCLES];
    for (uint32_t k = 0; k < a.c.unit.ncyc; k++) addr[k] = a.c.unit.cyc[k].addr;
    /* the compiled tier executes the same instruction (here: the interpreter on b's state, results discarded by comparing state below) */
    const uint32_t key = a.c.last_key; const unsigned extras = a.c.last_extras; const unsigned n = a.c.unit.ncyc;
    interp816_runOpcode(b.c.cpu);                                      /* b's machine state follows a's (the compiled code's own effect) */
    const uint64_t end = core_bridge_publish_insn(&b.br, key, extras, addr, n);
    CHECK(end == core_log_clock(&a.c.log));
  }
  CHECK(a.c.log.count == b.c.log.count);
  unsigned bad = 0;
  for (unsigned i = 0; i < a.c.log.count && i < b.c.log.count; i++)
    if (!same_entry(&a.c.log.e[i], &b.c.log.e[i])) bad++;
  CHECK(bad == 0);
  CHECK(core_log_clock(&a.c.log) == core_log_clock(&b.c.log) && a.c.cpu->pc == b.c.cpu->pc);
  rig_free(&a); rig_free(&b);
}

/* A merged block of five members == the same members published one by one (same extents, same landing of the halts). */
static void test_block_equals_members(const char *model) {
  const ShapeModel *m = shape_model_find(model);
  const unsigned mode = 4;   /* native, M16 X16 (aot_shape_mode) */
  /* LDA #imm16 (A9), STA long (8F), LDX #imm16 (A2), NOP (EA), INX (E8) at pcs inside bank 0 ROM; STA long writes WRAM */
  const struct { uint8_t op; uint32_t pc; unsigned ncyc; uint32_t addr[8]; } mem[5] = {
    { 0xa9, 0x8000, 3, { 0x008000, 0x008001, 0x008002 } },
    { 0x8f, 0x8003, 6, { 0x008003, 0x008004, 0x008005, 0x008006, 0x7e0100, 0x7e0101 } },
    { 0xa2, 0x8007, 3, { 0x008007, 0x008008, 0x008009 } },
    { 0xea, 0x800a, 2, { 0x00800a, 0x00800a } },
    { 0xe8, 0x800b, 2, { 0x00800b, 0x00800b } },
  };
  QmBlockMember bm[5];
  for (unsigned i = 0; i < 5; i++) bm[i] = (QmBlockMember){ S65_KEY(mem[i].op, mode, S65_CLS_INSN, 0), mem[i].pc, 0 };
  QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm, 5 };
  static const uint64_t dues[] = { 1000, 0, 5, 8, 20, 27, 40, 47, 48, 55, 63, 90 };
  for (unsigned k = 0; k < sizeof dues / sizeof *dues; k++) {
    Rig a, b; rig_init(&a, m); rig_init(&b, m);
      CoreHaltEvent ea, eb; core_halt_init(&ea, QM_EVENT_HALT_HDMA, &a.c.part, dues[k], 0, HALT_ROLE_HDMA_LINE, 8); core_halt_init(&eb, QM_EVENT_HALT_HDMA, &b.c.part, dues[k], 0, HALT_ROLE_HDMA_LINE, 8);
    core_sched_schedule(&a.s, &ea.h.ev); core_sched_schedule(&b.s, &eb.h.ev);
    for (unsigned i = 0; i < 5; i++) CHECK(core_bridge_publish_insn(&a.br, bm[i].shape_id, 0, mem[i].addr, mem[i].ncyc) != 0);
    QmBlockUnit blk; QmEdge edges[128];
    const uint64_t endb = core_bridge_publish_block(&b.br, &blk, &def, edges, 128);
    CHECK(endb == core_log_clock(&a.c.log));                          /* same total extent, shifted by the same halt */
    /* A halt seen in a member's last cycle lands one cycle into the next member, whether the members are published one by one or composed in a
     * block: every unit's edge list has a row serving events seen before its first cycle (shape_policy_edges). Identical for every due time. */
    CHECK(ea.h.ev.base.start == eb.h.ev.base.start);
    rig_free(&a); rig_free(&b);
  }
  Rig z; rig_init(&z, m); QmBlockDef bad = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm, 5 }; QmBlockMember badm[1] = { { 0xffffffffu, 0, 0 } }; bad.member = badm; bad.member_count = 1;
  QmBlockUnit blk; QmEdge edges[8]; CHECK(core_bridge_publish_block(&z.br, &blk, &bad, edges, 8) == 0);   /* unknown shape id: refused, nothing published */
  CHECK(z.c.log.count == 0);
  rig_free(&z);
}

/* core_bridge_publish_insn_cycles: a compiled instruction that writes $420D (MEMSEL) publishes each cycle at the MEMSEL its access started with, as the
 * interpreter records it (core_scpu_make_unit_speeds), so the log equals the interpreter's. Code in bank $80 (its fetch speed follows MEMSEL). */
typedef struct MsRig { Rig r; CoreBus inner; } MsRig;
static void ms_write(void *ctx, uint32_t a, uint8_t v) { MsRig *m = ctx; if ((a & 0xffffffu) == 0x00420du || (a & 0xffffffu) == 0x80420du) m->r.c.fast = v & 1; m->inner.write(m->inner.ctx, a, v); }
static uint8_t ms_read(void *ctx, uint32_t a) { MsRig *m = ctx; return m->inner.read(m->inner.ctx, a); }
static bool ms_peek(void *ctx, uint32_t a, uint8_t *o) { MsRig *m = ctx; return m->inner.peek(m->inner.ctx, a, o); }
static void ms_init(MsRig *m, const ShapeModel *model, const uint8_t *prog, unsigned n) {
  memset(m, 0, sizeof *m);
  core_plain_bus_init(&m->r.pb, &m->inner); memcpy(m->r.pb.mem + 0x808000, prog, n);
  m->r.bus = (CoreBus){ m, ms_read, ms_write, ms_peek };
  core_scpu_init(&m->r.c, &m->r.bus, model); core_sched_init(&m->r.s); core_sched_add(&m->r.s, &m->r.c.part, &m->r.c.log);
  core_scpu_set_pc(&m->r.c, 0x808000); m->r.c.cpu->sp = 0x1ff;
  core_bridge_init(&m->r.br, &m->r.s, &m->r.s.member[0], &m->r.c);
}
static void test_insn_cycles(const char *model) {
  static const uint8_t prog[] = { 0xa9, 0x01, 0x8d, 0x0d, 0x42, 0xa9, 0x00, 0x8f, 0x0d, 0x42, 0x00, 0xea, 0xea };   /* LDA #1; STA $420D; LDA #0; STA $00420D; NOP NOP */
  const ShapeModel *m = shape_model_find(model);
  MsRig *a = calloc(1, sizeof *a), *b = calloc(1, sizeof *b), *c = calloc(1, sizeof *c);
  ms_init(a, m, prog, sizeof prog); ms_init(b, m, prog, sizeof prog); ms_init(c, m, prog, sizeof prog);
  for (unsigned i = 0; i < 6; i++) {
    core_scpu_step(&a->r.s, &a->r.s.member[0], &a->r.c);
    uint32_t addr[CORE_SCPU_MAX_CYCLES]; uint8_t fast[CORE_SCPU_MAX_CYCLES], type[CORE_SCPU_MAX_CYCLES];
    for (uint32_t k = 0; k < a->r.c.rec.n; k++) { addr[k] = a->r.c.rec.cyc[k].addr; fast[k] = a->r.c.rec.cyc[k].fast; type[k] = a->r.c.rec.cyc[k].type; }
    const uint32_t key = a->r.c.last_key; const unsigned extras = a->r.c.last_extras, n = a->r.c.rec.n;
    interp816_runOpcode(b->r.c.cpu); interp816_runOpcode(c->r.c.cpu);
    CHECK(core_bridge_publish_insn_cycles(&b->r.br, key, extras, type, addr, fast, n) == core_log_clock(&a->r.c.log));
    core_bridge_publish_insn(&c->r.br, key, extras, addr, n);   /* today's publish_insn: types from the shape, MEMSEL at publication */
  }
  unsigned bad = 0, bad_null = 0;
  CHECK(a->r.c.log.count == b->r.c.log.count);
  for (unsigned i = 0; i < a->r.c.log.count && i < b->r.c.log.count; i++) bad += !same_entry(&a->r.c.log.e[i], &b->r.c.log.e[i]);
  for (unsigned i = 0; i < a->r.c.log.count && i < c->r.c.log.count; i++) bad_null += !same_entry(&a->r.c.log.e[i], &c->r.c.log.e[i]);
  CHECK(bad == 0);
  CHECK(bad_null != 0);   /* the control: without the recorded MEMSEL the cycles before a $420D write are charged at the new speed */
  rig_free(&a->r); rig_free(&b->r); rig_free(&c->r); free(a); free(b); free(c);
}

/* The table stays the authority: recorded cycles that do not match the shape entry (count, or an access type the entry does not have) are refused
 * loudly and nothing is published; the idleIRQ read of PC is accepted only at the entry's idleIRQ cycle. */
static int g_fails_seen; static void count_fail(const char *m) { (void)m; g_fails_seen++; }
static void test_cycles_validated(void) {
  Rig r; rig_init(&r, shape_model_find("bsnes"));
  core_set_fail_handler(count_fail);
  const uint32_t nop = S65_KEY(0xea, 0, S65_CLS_INSN, 0), lda = S65_KEY(0xa9, 0, S65_CLS_INSN, 0);
  const uint32_t a2[2] = { 0x008000, 0x008001 };
  uint8_t t_ok[2] = { CORE_ACC_READ, CORE_ACC_IDLE }, t_irq[2] = { CORE_ACC_READ, CORE_ACC_READ }, t_bad[2] = { CORE_ACC_READ, CORE_ACC_WRITE };
  g_fails_seen = 0;
  CHECK(core_bridge_publish_insn_cycles(&r.br, nop, 0, t_bad, a2, NULL, 2) == 0 && g_fails_seen == 1 && r.c.log.count == 0);   /* a write where the entry idles */
  CHECK(core_bridge_publish_insn_cycles(&r.br, nop, 0, t_ok, a2, NULL, 3) == 0 && g_fails_seen == 2 && r.c.log.count == 0);    /* count differs */
  CHECK(core_bridge_publish_insn_cycles(&r.br, lda, 0, t_ok, a2, NULL, 2) == 0 && g_fails_seen == 3 && r.c.log.count == 0);   /* LDA #: its 2nd cycle is a fetch, not idle */
  CHECK(core_bridge_publish_insn_cycles(&r.br, nop, 0, t_irq, a2, NULL, 2) != 0 && g_fails_seen == 3);                         /* NOP's idleIRQ cycle read as PC */
  CHECK(core_bridge_publish_insn_cycles(&r.br, nop, 0, t_ok, a2, NULL, 2) != 0 && g_fails_seen == 3);
  core_set_fail_handler(NULL);
  rig_free(&r);
}

static void test_next_compare(void) {
  Rig r; rig_init(&r, shape_model_find("bsnes"));
  CHECK(*core_bridge_next(&r.br) == ANNOUNCE_NEVER && !core_bridge_due(&r.br, 1000000));
  QmEvent e; qm_event_init(&e, &qm_event_default_ops, QM_EVENT_HALT_REFRESH, QM_PART_SCPU, 500, 40); core_sched_schedule(&r.s, &e);
  /* due at 500: a 499-clock unit ends before it; a 500-clock unit's end row serves it (a refresh due exactly at an instruction end lands there) */
  CHECK(*core_bridge_next(&r.br) == 500 && !core_bridge_due(&r.br, 499) && core_bridge_due(&r.br, 500));
  rig_free(&r);
}

static void test_handback(void) {
  Rig r; rig_init(&r, shape_model_find("bsnes"));
  CoreMachineState st; memset(&st, 0, sizeof st);
  st.pc24 = 0x008004; st.a = 0xbeef; st.x = 0x0012; st.y = 0x0034; st.sp = 0x01f0; st.dp = 0x0100; st.db = 0x7e; st.flags = 0x00; st.e = 0;
  core_bridge_handback(&r.br, &st);
  CoreMachineState back; core_bridge_take_state(&r.br, &back);
  CHECK(back.pc24 == st.pc24 && back.a == st.a && back.x == st.x && back.y == st.y && back.sp == st.sp && back.dp == st.dp && back.db == st.db && back.e == st.e && back.flags == st.flags);
  core_scpu_step(&r.s, &r.s.member[0], &r.c);                         /* the interpreter continues at the handed pc: LDA #$1234 (M16: flags 0) */
  core_bridge_take_state(&r.br, &back);
  CHECK(back.pc24 == 0x008007 && back.a == 0x1234);
  CHECK(r.c.log.e[0].arg == 0x008004);                                 /* its first cycle fetched the handed pc */
  rig_free(&r);
}

int main(void) {
  shape_models_register_builtins();
  test_insn_equals_interp("bsnes", 0); test_insn_equals_interp("bsnes", 1); test_insn_equals_interp("fpga", 1);
  test_block_equals_members("bsnes"); test_block_equals_members("fpga");
  test_insn_cycles("bsnes"); test_insn_cycles("fpga"); test_cycles_validated();
  test_next_compare(); test_handback();
  CHECK(core_events_unshaped() == 0);
  if (g_fail) { fprintf(stderr, "core bridge: %d failures\n", g_fail); return 1; }
  printf("core bridge: ok\n"); return 0;
}
