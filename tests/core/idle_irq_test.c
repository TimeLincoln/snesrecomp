#define _POSIX_C_SOURCE 200809L
/* bsnes's idleIRQ on the new core. The 31 two-cycle implied opcodes end with an internal cycle that is a read of PC (PC not moved, at the
 * bus speed of PC's region) when an interrupt is pending at the start of that last cycle. The pending interrupt is an event; the unit's
 * interrupt end row (due <= start of the last cycle) selects the variant shape (S65_X_IRQ) as the unit is published; per-model data
 * (SHP_IDLE_READS_PC in the interrupt cut rules) says whether the model does it.
 *   - sweep: the due time of an IRQ and of an NMI over every cycle of the opcode, against an independent rule written here;
 *   - composed block == the same members published one by one (the member that takes the interrupt gets the variant);
 *   - the slow-ROM length change (16 clocks instead of 14);
 *   - a refresh lands at the variant read's end - 4 (a read point, an internal cycle has none);
 *   - the variant is chosen after the halts are placed: a halt that moves the last cycle's start across the sample point (bsnes, fpga, mesence), a locking
 *     halt at that start (mesence IrqLock), the same in a composed block. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; } Rig;
static int rig_init(Rig *r, const ShapeModel *m, uint32_t pc24, const uint8_t *code, unsigned n, int fast, int imask) {
  memset(r, 0, sizeof *r);
  if (!core_plain_bus_init(&r->pb, &r->bus)) return 0;
  memcpy(r->pb.mem + pc24, code, n);
  r->pb.mem[0xffee] = 0x00; r->pb.mem[0xffef] = 0x90; r->pb.mem[0xffea] = 0x00; r->pb.mem[0xffeb] = 0x90; r->pb.mem[0x9000] = 0x40;   /* both vectors: RTI */
  if (!core_scpu_init(&r->c, &r->bus, m)) return 0;
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, pc24); r->c.cpu->sp = 0x1ff; r->c.cpu->e = false; r->c.cpu->mf = true; r->c.cpu->xf = true; r->c.cpu->i = imask != 0;
  r->c.fast = fast;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
  return 1;
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

/* The 31 opcodes of bsnes idleIRQ (instructions-other/-modify.cpp: L idleIRQ()). */
static const uint8_t k_ops[] = { 0x18, 0x38, 0x58, 0x78, 0xb8, 0xd8, 0xf8, 0xaa, 0xa8, 0x8a, 0x9b, 0x98, 0xbb, 0x5b, 0x1b, 0x7b, 0x3b, 0xba, 0x9a,
                                 0x1a, 0x3a, 0xe8, 0xc8, 0xca, 0x88, 0x0a, 0x4a, 0x2a, 0x6a, 0xea, 0xfb };

/* The independent rule. bsnes: pending when the interrupt is due at or before the START of the last cycle (cpu/irq.cpp lastCycle(), called by
 * the L macro before idleIRQ). fpga: from the GHDL measurement (facts/dma-fpga-sim.md "idleIRQ"). */
static int rule_variant(const char *model, long due, long s, long l0, int is_nmi, int imask) {
  if (!is_nmi && imask) return 0;
  if (!strcmp(model, "bsnes")) return due <= s + l0;
  return due <= s + l0 + (is_nmi ? -1 : 4);   /* measured: flag rise <= last cycle start + 4 (IRQ), <= start - 1 (NMI) */
}

static void sweep(const char *model, uint32_t pc24, int fast, unsigned l0, int is_nmi, int imask) {
  const ShapeModel *m = shape_model_find(model);
  for (unsigned oi = 0; oi < sizeof k_ops; oi++) {
    /* SEI and CLI change the mask the entry is decided by right after the sample: bsnes decides at the sample, interp816 at the next instruction (reported, not tested here) */
    if (k_ops[oi] == 0x78 || k_ops[oi] == 0x58) continue;
    const uint8_t code[] = { k_ops[oi], k_ops[oi], 0xea, 0xea, 0xea, 0xea };
    for (long due = 0; due < 2 * ((long)l0 + 6) + (long)l0 + 4; due++) {
      Rig r; CHECK(rig_init(&r, m, pc24, code, sizeof code, fast, imask));
      CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, is_nmi ? QM_EVENT_NMI : QM_EVENT_IRQ, (uint64_t)due, 1);
      core_sched_schedule(&r.s, &ev.irq.ev);
      for (unsigned i = 0; i < 6; i++) core_scpu_step(&r.s, &r.s.member[0], &r.c);
      const QmEntry *e = r.c.log.e;
      const int v1 = rule_variant(model, due, 0, l0, is_nmi, imask);
      /* instruction 1: fetch, then the last cycle */
      CHECK(e[0].start == 0 && e[0].length == l0 && e[0].reserved == CORE_ACC_READ && e[0].arg == pc24);
      CHECK(e[1].start == l0);
      if (v1) CHECK(e[1].reserved == CORE_ACC_READ && e[1].arg == pc24 + 1 && e[1].length == l0);
      else CHECK(e[1].reserved == CORE_ACC_IDLE && e[1].length == m->internal_clocks);
      /* where the interrupt is taken: the first instruction whose last cycle starts at or after the sample point; the entry's vector low read is its 7th cycle */
      unsigned want = 0; long st = 0;
      for (;;) { const int v = rule_variant(model, due, st, l0, is_nmi, imask); want += 2; st += l0 + (v ? (long)l0 : (long)m->internal_clocks); if (v || (imask && !is_nmi && want > 8)) break; }
      want += 6;
      const uint32_t vec = is_nmi ? 0xffea : 0xffee;
      unsigned got = ~0u; for (unsigned i = 0; i < r.c.log.count; i++) if (e[i].arg == vec) { got = i; break; }
      if (imask && !is_nmi) CHECK(got == ~0u);
      else { if (got != want) fprintf(stderr, "  %s op %02x due %ld pc %06x: vector read at entry %u, want %u\n", model, k_ops[oi], due, pc24, got, want); CHECK(got == want); }
      rig_free(&r);
    }
  }
}

/* A composed block == the same members published one by one, for a sweep of the due time of an IRQ. */
static void block_vs_insn(const char *model, QmKind kind, long hdue) {   /* hdue >= 0: a refresh halt due then, in both runs */
  const ShapeModel *m = shape_model_find(model);
  const uint8_t code[] = { 0xea, 0xe8, 0x18, 0xaa, 0xea, 0xea, 0xea, 0xea };
  const unsigned mode = 1;   /* native M8 X8 */
  unsigned refused = 0;
  for (long due = 0; due < 90; due++) {
    Rig a, b; CHECK(rig_init(&a, m, 0x8000, code, sizeof code, 0, 0)); CHECK(rig_init(&b, m, 0x8000, code, sizeof code, 0, 0));
    CoreInterruptEvent ea, eb;
    core_scpu_irq_init(&ea, &a.c, kind, (uint64_t)due, 1); core_sched_schedule(&a.s, &ea.irq.ev);
    core_scpu_irq_init(&eb, &b.c, kind, (uint64_t)due, 1); core_sched_schedule(&b.s, &eb.irq.ev);
    CoreHaltEvent ha, hb;
    if (hdue >= 0) {
      core_halt_init(&ha, QM_EVENT_HALT_REFRESH, &a.c.part, (uint64_t)hdue, 0, HALT_ROLE_REFRESH, 0); core_halt_lock_from_model(&ha, m); core_sched_schedule(&a.s, &ha.h.ev);
      core_halt_init(&hb, QM_EVENT_HALT_REFRESH, &b.c.part, (uint64_t)hdue, 0, HALT_ROLE_REFRESH, 0); core_halt_lock_from_model(&hb, m); core_sched_schedule(&b.s, &hb.h.ev);
    }
    QmBlockMember bm[5]; for (unsigned i = 0; i < 5; i++) bm[i] = (QmBlockMember){ S65_KEY(code[i], mode, S65_CLS_INSN, 0), 0x8000u + i, 0 };
    QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm, 5 };
    QmBlockUnit blk; QmEdge edges[128];
    unsigned halts_in = 0; if (hdue >= 0) halts_in = 1;
    const uint64_t before = core_log_clock(&b.c.log);
    if (!core_bridge_publish_block(&b.br, &blk, &def, edges, 128)) {   /* refused: a halt due inside the block and an interrupt pending; nothing published, the members go one by one (below) */
      CHECK(halts_in && core_log_clock(&b.c.log) == before && b.c.log.count == 0);
      refused++; rig_free(&a); rig_free(&b); continue;
    }
    const unsigned done = blk.def->member_count;   /* members the block published: it ends at the member that takes the interrupt */
    CHECK(done >= 1 && done <= 5);
    {   /* the compiled code's own effect (it ran before the publication: the line the event raised at the end is not seen by it) */
      const bool qi = b.c.cpu->irqWanted, qn = b.c.cpu->nmiWanted; b.c.cpu->irqWanted = b.c.cpu->nmiWanted = false;
      for (unsigned i = 0; i < done; i++) interp816_runOpcode(b.c.cpu);
      b.c.cpu->irqWanted = qi; b.c.cpu->nmiWanted = qn;
    }
    for (unsigned i = 0; i < done; i++) core_scpu_step(&a.s, &a.s.member[0], &a.c);
    /* the block's log has one entry per piece, the instructions' one per cycle: the same time extent */
    CHECK(core_log_clock(&a.c.log) == core_log_clock(&b.c.log) && a.c.part.clock == b.c.part.clock);
    const unsigned ca = a.c.log.count, cb = b.c.log.count;
    /* and the next step (the interrupt entry, or the next instruction) is the same, cycle by cycle */
    core_scpu_step(&a.s, &a.s.member[0], &a.c); core_scpu_step(&b.s, &b.s.member[0], &b.c);
    CHECK(a.c.log.count - ca == b.c.log.count - cb);
    unsigned bad = 0;
    for (unsigned i = 0; ca + i < a.c.log.count && cb + i < b.c.log.count; i++) {
      const QmEntry *x = &a.c.log.e[ca + i], *y = &b.c.log.e[cb + i];
      if (x->start != y->start || x->length != y->length || x->arg != y->arg || x->reserved != y->reserved || x->kind != y->kind) bad++;
    }
    if (bad) fprintf(stderr, "  %s %s block vs insn due %ld halt %ld: %u entries differ (%u members)\n", model, qm_kind_name(kind), due, hdue, bad, done);
    CHECK(bad == 0);
    CHECK(core_log_clock(&a.c.log) == core_log_clock(&b.c.log));
    /* the taking member is the one whose last cycle starts at or after the sample point; the variant read is in the block's extent: 16 clocks, not 14, for it */
    rig_free(&a); rig_free(&b);
  }
  CHECK(hdue >= 0 || refused == 0);   /* no halt: never refused */
}

static void slow_rom_length(void) {
  const ShapeModel *m = shape_model_find("bsnes");
  const uint8_t code[] = { 0xea, 0xea };
  Rig q, p; CHECK(rig_init(&q, m, 0x8000, code, 2, 0, 0)); CHECK(rig_init(&p, m, 0x8000, code, 2, 0, 0));
  CoreInterruptEvent ev; core_scpu_irq_init(&ev, &p.c, QM_EVENT_IRQ, 0, 1); core_sched_schedule(&p.s, &ev.irq.ev);
  core_scpu_step(&q.s, &q.s.member[0], &q.c); core_scpu_step(&p.s, &p.s.member[0], &p.c);
  CHECK(core_log_clock(&q.c.log) == 14);   /* no interrupt: fetch 8 + internal 6 */
  CHECK(core_log_clock(&p.c.log) == 16);   /* pending: fetch 8 + read of PC at slow ROM speed 8 */
  rig_free(&q); rig_free(&p);
}

/* bsnes: a refresh is seen 4 clocks before the end of a read: with the variant it lands at (end of the unit) - 4; an internal cycle has no such point. */
static void refresh_at_read_end(void) {
  const ShapeModel *m = shape_model_find("bsnes");
  const uint8_t code[] = { 0xea, 0xea };
  for (int pending = 0; pending < 2; pending++) {
    Rig r; CHECK(rig_init(&r, m, 0x8000, code, 2, 0, 0));
    if (pending) { static CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, QM_EVENT_IRQ, 0, 1); core_sched_schedule(&r.s, &ev.irq.ev); }
    const uint64_t end = pending ? 16 : 14;
    CoreHaltEvent h; core_halt_init(&h, QM_EVENT_HALT_REFRESH, &r.c.part, end - 4, 0, HALT_ROLE_REFRESH, 0); core_sched_schedule(&r.s, &h.h.ev);
    core_scpu_step(&r.s, &r.s.member[0], &r.c);
    uint64_t at = ~0ull; for (unsigned i = 0; i < r.c.log.count; i++) if (r.c.log.e[i].kind == QM_EVENT_HALT_REFRESH) at = r.c.log.e[i].start;
    if (pending) CHECK(at == end - 4);   /* inside the read: the unit is cut there */
    else CHECK(at != end - 4);           /* an internal cycle: no point 4 before its end */
    rig_free(&r);
  }
}

/* The members published one by one through the bridge (what a refused block does) == the interpreter's steps, with halts before and inside them: the same
 * variants at the same times, until the interrupt is taken. */
static unsigned pending_irqs(const CoreSched *s) { unsigned n = 0; for (unsigned i = 0; i < s->npend; i++) n += qm_is_interrupt_kind(qm_kind(&s->pend[i]->base)); return n; }
static void bridge_vs_step(const char *model, QmKind kind, long hdue) {
  const ShapeModel *m = shape_model_find(model);
  const uint8_t code[] = { 0xea, 0xe8, 0x18, 0xaa, 0xea, 0xea, 0xea, 0xea };
  for (long due = 0; due < 90; due++) {
    Rig a, b; CHECK(rig_init(&a, m, 0x8000, code, sizeof code, 0, 0)); CHECK(rig_init(&b, m, 0x8000, code, sizeof code, 0, 0));
    CoreInterruptEvent ea, eb; CoreHaltEvent ha, hb;
    core_scpu_irq_init(&ea, &a.c, kind, (uint64_t)due, 1); core_sched_schedule(&a.s, &ea.irq.ev);
    core_scpu_irq_init(&eb, &b.c, kind, (uint64_t)due, 1); core_sched_schedule(&b.s, &eb.irq.ev);
    core_halt_init(&ha, QM_EVENT_HALT_REFRESH, &a.c.part, (uint64_t)hdue, 0, HALT_ROLE_REFRESH, 0); core_halt_lock_from_model(&ha, m); core_sched_schedule(&a.s, &ha.h.ev);
    core_halt_init(&hb, QM_EVENT_HALT_REFRESH, &b.c.part, (uint64_t)hdue, 0, HALT_ROLE_REFRESH, 0); core_halt_lock_from_model(&hb, m); core_sched_schedule(&b.s, &hb.h.ev);
    for (unsigned i = 0; i < 6; i++) {
      core_scpu_step(&a.s, &a.s.member[0], &a.c);
      const bool qi = b.c.cpu->irqWanted, qn = b.c.cpu->nmiWanted;   /* the compiled code's effect first, then the publication */
      if (i < 5 && !b.c.cpu->irqWanted && !b.c.cpu->nmiWanted) {
        interp816_runOpcode(b.c.cpu); b.c.cpu->irqWanted = qi; b.c.cpu->nmiWanted = qn;
        const uint32_t pc = 0x8000u + i, addr[2] = { pc, 0 };
        CHECK(core_bridge_publish_insn(&b.br, S65_KEY(code[i], 1, S65_CLS_INSN, 0), 0, addr, 2) != 0);
      } else core_scpu_step(&b.s, &b.s.member[0], &b.c);
      if (pending_irqs(&a.s) == 0 && pending_irqs(&b.s) == 0) break;
    }
    CHECK(core_log_clock(&a.c.log) == core_log_clock(&b.c.log) && a.c.log.count == b.c.log.count);
    unsigned bad = 0;
    for (unsigned i = 0; i < a.c.log.count && i < b.c.log.count; i++) {
      const QmEntry *x = &a.c.log.e[i], *y = &b.c.log.e[i];
      if (x->start != y->start || x->length != y->length || x->arg != y->arg || x->reserved != y->reserved || x->kind != y->kind) bad++;
    }
    if (bad) fprintf(stderr, "  %s %s bridge vs step due %ld halt %ld: %u entries differ\n", model, qm_kind_name(kind), due, hdue, bad);
    CHECK(bad == 0);
    rig_free(&a); rig_free(&b);
  }
}

/* ---- halts and locks that move the last cycle: the variant is chosen after every halt is placed ----
 * The last cycle's start is where it ends up (halts landing before it shift it), the interrupt is sampled there (the model's sample offset) and a locking
 * halt that landed at that start cancels an IRQ's sample (MesenCE IrqLock). Written from the rules, not from the table. */
typedef struct LastCyc { uint64_t start; uint32_t length; uint8_t type; } LastCyc;
static LastCyc last_cycle(const Rig *r) {   /* the last cycle of the instruction (a cycle cut by a halt is several entries: its start is the first) */
  LastCyc l = { 0, 0, 0 }; int have = 0; uint32_t k = 0;
  for (unsigned i = 0; i < r->c.log.count; i++) {
    const QmEntry *e = &r->c.log.e[i];
    if (e->kind != QM_UNIT_INSN) continue;
    if (!have || e->pos > k) { have = 1; k = e->pos; l.start = e->start; l.length = 0; l.type = (uint8_t)e->reserved; }
    if (e->pos == k) l.length += (uint32_t)e->length;
  }
  return l;
}
/* One NOP at 0x8000 (slow ROM: fetch 8, internal 6) with an IRQ/NMI due at `due` and a halt of `hk` due at `hdue` (< 0: none). */
static LastCyc one_nop(const char *model, QmKind ik, long due, QmKind hk, long hdue, uint8_t role, unsigned extra) {
  const ShapeModel *m = shape_model_find(model);
  const uint8_t code[] = { 0xea, 0xea };
  Rig r; CHECK(rig_init(&r, m, 0x8000, code, 2, 0, 0));
  CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, ik, (uint64_t)due, 1); core_sched_schedule(&r.s, &ev.irq.ev);
  CoreHaltEvent h;
  if (hdue >= 0) { core_halt_init(&h, hk, &r.c.part, (uint64_t)hdue, 0, role, extra); core_halt_lock_from_model(&h, m); core_sched_schedule(&r.s, &h.h.ev); }
  core_scpu_step(&r.s, &r.s.member[0], &r.c);
  const LastCyc l = last_cycle(&r);
  rig_free(&r);
  return l;
}
/* A refresh before and inside the last cycle: the variant is decided by the last cycle's start where it landed. `sample`: the model's offset (IRQ). */
static void halt_shift(const char *model, QmKind ik, long sample) {
  unsigned crossed = 0, variants = 0;
  for (long hdue = 4; hdue <= 10; hdue += 6)   /* 4: inside the fetch (the last start moves); 10: inside the last cycle (it does not) */
    for (long due = 0; due < 90; due++) {
      const LastCyc l = one_nop(model, ik, due, QM_EVENT_HALT_REFRESH, hdue, HALT_ROLE_REFRESH, 0);
      const int want = due <= (long)l.start + sample;
      const int got = l.type == CORE_ACC_READ;
      if (got != want) fprintf(stderr, "  %s %s halt %ld due %ld: last cycle at %llu is %s, want %s\n", model, qm_kind_name(ik), hdue, due, (unsigned long long)l.start, got ? "a read" : "idle", want ? "a read" : "idle");
      CHECK(got == want);
      variants += want;
      if (want && due > 8 + sample) crossed++;   /* pending only because the halt moved the last cycle's start past it */
    }
  CHECK(variants > 0);
  CHECK(crossed > 0);
}
/* mesence: a locking halt (HDMA) landing at the start of the last cycle cancels an IRQ's sample there: no variant for any due time; without the halt the
 * variant is the sample rule's, and a halt of a non-locking kind (refresh) at the same place does not cancel it. */
static void mesence_lock(void) {
  unsigned locked_would_be = 0;
  for (long due = 0; due < 60; due++) {
    const LastCyc k = one_nop("mesence", QM_EVENT_IRQ, due, QM_EVENT_HALT_HDMA, 0, HALT_ROLE_HDMA_LINE, 8);
    CHECK(k.start > 8);   /* it landed at the start of the last cycle (offset 8) and pushed it */
    if (k.type == CORE_ACC_READ) fprintf(stderr, "  mesence lock: due %ld is a variant at the locked start %llu\n", due, (unsigned long long)k.start);
    CHECK(k.type != CORE_ACC_READ);
    locked_would_be += due <= 8;   /* the nominal rule would have made these variants */
    const LastCyc f = one_nop("mesence", QM_EVENT_IRQ, due, QM_EVENT_HALT_REFRESH, 4, HALT_ROLE_REFRESH, 0);   /* not locking */
    CHECK((f.type == CORE_ACC_READ) == (due <= (long)f.start));
  }
  CHECK(locked_would_be > 0);
}

int main(void) {
  shape_models_register_builtins();
  for (unsigned mi = 0; mi < 2; mi++) {
    const char *model = mi ? "fpga" : "bsnes";
    sweep(model, 0x008000, 0, 8, 0, 0); sweep(model, 0x808000, 1, 6, 0, 0); sweep(model, 0x7e0200, 0, 8, 0, 0);
    sweep(model, 0x008000, 0, 8, 1, 0); sweep(model, 0x808000, 1, 6, 1, 0); sweep(model, 0x008000, 0, 8, 0, 1);
    block_vs_insn(model, QM_EVENT_IRQ, -1);
    halt_shift(model, QM_EVENT_IRQ, mi ? 4 : 0); halt_shift(model, QM_EVENT_NMI, mi ? -1 : 0);
    for (long hd = 4; hd <= 30; hd += 13) { block_vs_insn(model, QM_EVENT_IRQ, hd); bridge_vs_step(model, QM_EVENT_IRQ, hd); }   /* halts before and inside the members: the same variant and the same cut */
  }
  /* mesence: IRQ, NMI and the NMI raised by enabling it (SetNmiFlag(2): its own kind) cut a composed block at the same member as the instructions published one by one */
  block_vs_insn("mesence", QM_EVENT_IRQ, -1); block_vs_insn("mesence", QM_EVENT_NMI, -1); block_vs_insn("mesence", QM_EVENT_NMI_ENABLE, -1);
  halt_shift("mesence", QM_EVENT_IRQ, 0); mesence_lock();
  for (long hd = 4; hd <= 30; hd += 13) { block_vs_insn("mesence", QM_EVENT_IRQ, hd); bridge_vs_step("mesence", QM_EVENT_IRQ, hd); }
  slow_rom_length(); refresh_at_read_end();
  CHECK(core_events_unshaped() == 0);
  if (g_fail) { fprintf(stderr, "idle irq: %d failures\n", g_fail); return 1; }
  printf("idle irq: ok\n"); return 0;
}
