#define _POSIX_C_SOURCE 200809L
/* Spec 4 I6: the compiled tier's publication equals the interpreter tier's, for the bsnes old-I-flag rule. An IRQ pending in the last cycle of SEI, CLI, PLP,
 * REP and SEP is decided by the I flag from BEFORE the instruction (core_scpu_step: the flag it starts with; interp816_irqOpen for the entry). The compiled tier
 * has already run the instruction when the bridge publishes it, so the bridge may read only a flag the compiled code handed it, never the interpreter state's
 * (the new flag).
 * For every shape-key mode (emulation, native M8X8 / M8X16 / M16X8 / M16X16), under bsnes, fpga and mesence, the due time of the IRQ swept from one cycle before the last
 * cycle's start (the control) to past the instruction's end:
 *   - per instruction: core_scpu_step against the compiled effect (interp816_runOpcode, the IRQ line not yet seen) + core_bridge_publish_insn;
 *   - inside a composed block: the members stepped one by one against the whole block run, then core_bridge_publish_block.
 * Compared: the published units (the extent and every cycle of the log, so the idleIRQ variant), and the decision of the following steps (taken or held: the
 * vector read and the clocks of eight more steps). Both ways of giving the bridge the flag: the compiled code hands the I flag it started with (core_bridge_set_irq_mask), and the fallback (nothing handed:
 * a loud refusal per instruction, as an IRQ is scheduled in every case; a refused block). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
static int g_fail, g_unit_diff, g_decide_diff, g_refused, g_loud;
static int g_handler;
static void count_fail(const char *msg) { (void)msg; g_handler++; }
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; } Rig;
static const uint32_t PC24 = 0x8000;
typedef struct Case { const char *name; uint8_t code[3]; unsigned len; int start_i; int pull_i; } Case;
static const Case k_cases[] = {
  { "SEI (I clear -> set)", { 0x78 }, 1, 0, 0 }, { "SEI (I set, control)", { 0x78 }, 1, 1, 0 },
  { "CLI (I set -> clear)", { 0x58 }, 1, 1, 0 }, { "CLI (I clear, control)", { 0x58 }, 1, 0, 0 },
  { "PLP (I clear -> set)", { 0x28 }, 1, 0, 1 }, { "PLP (I set -> clear)", { 0x28 }, 1, 1, 0 },
  { "REP #$04 (I set -> clear)", { 0xc2, 0x04 }, 2, 1, 0 }, { "SEP #$04 (I clear -> set)", { 0xe2, 0x04 }, 2, 0, 0 },
};
static void mode_flags(unsigned mode, int *e, int *mf, int *xf) { *e = mode == 0; *mf = mode <= 2; *xf = mode == 0 || mode == 1 || mode == 3; }

static int rig_init(Rig *r, const ShapeModel *m, unsigned mode, const Case *cs) {
  memset(r, 0, sizeof *r);
  if (!core_plain_bus_init(&r->pb, &r->bus)) return 0;
  memcpy(r->pb.mem + PC24, cs->code, cs->len);
  memset(r->pb.mem + PC24 + cs->len, 0xea, 12);   /* NOPs after it */
  r->pb.mem[0xffee] = 0x00; r->pb.mem[0xffef] = 0x90; r->pb.mem[0xffea] = 0x00; r->pb.mem[0xffeb] = 0x90;   /* native vectors and emulation IRQ/NMI vectors: RTI */
  r->pb.mem[0xfffe] = 0x00; r->pb.mem[0xffff] = 0x90; r->pb.mem[0xfffa] = 0x00; r->pb.mem[0xfffb] = 0x90; r->pb.mem[0x9000] = 0x40;
  int e, mf, xf; mode_flags(mode, &e, &mf, &xf);
  const uint8_t p = (uint8_t)((mf ? 0x20 : 0) | (xf ? 0x10 : 0) | (cs->pull_i ? 4 : 0));
  r->pb.mem[0x200] = p; r->pb.mem[0x100] = p;   /* what PLP pulls (the stack page wraps in emulation mode) */
  if (!core_scpu_init(&r->c, &r->bus, m)) return 0;
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, PC24); r->c.cpu->sp = 0x1ff; r->c.cpu->e = e; r->c.cpu->mf = mf; r->c.cpu->xf = xf; r->c.cpu->i = cs->start_i != 0;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
  return 1;
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }

static int same_entry(const QmEntry *x, const QmEntry *y) {
  return x->start == y->start && x->length == y->length && x->arg == y->arg && x->reserved == y->reserved && x->kind == y->kind;
}
/* eight more steps on each: the taken/held decision (the vector read, the clocks) */
static unsigned follow(Rig *a, Rig *b) {
  unsigned bad = 0;
  for (unsigned i = 0; i < 8; i++) {
    const unsigned ca = a->c.log.count, cb = b->c.log.count;
    core_scpu_step(&a->s, &a->s.member[0], &a->c); core_scpu_step(&b->s, &b->s.member[0], &b->c);
    if (a->c.log.count - ca != b->c.log.count - cb || core_log_clock(&a->c.log) != core_log_clock(&b->c.log) || a->c.cpu->pc != b->c.cpu->pc || a->c.cpu->i != b->c.cpu->i) { bad++; break; }
    for (unsigned k = 0; ca + k < a->c.log.count && cb + k < b->c.log.count; k++) if (!same_entry(&a->c.log.e[ca + k], &b->c.log.e[cb + k])) { bad++; break; }
  }
  return bad;
}
static unsigned logs_differ(const Rig *a, const Rig *b) {
  unsigned bad = a->c.log.count != b->c.log.count || core_log_clock(&a->c.log) != core_log_clock(&b->c.log);
  for (unsigned i = 0; !bad && i < a->c.log.count; i++) if (!same_entry(&a->c.log.e[i], &b->c.log.e[i])) bad++;
  return bad;
}

/* a dry run without events: the nominal key, extras, addresses, and the last cycle's start */
typedef struct Nominal { uint32_t key; unsigned extras, n; uint32_t addr[CORE_SCPU_MAX_CYCLES]; long last_start, l0; } Nominal;
static int nominal(const ShapeModel *m, unsigned mode, const Case *cs, Nominal *nm) {
  Rig z; if (!rig_init(&z, m, mode, cs)) return 0;
  core_scpu_step(&z.s, &z.s.member[0], &z.c);
  nm->key = z.c.last_key; nm->extras = z.c.last_extras; nm->n = z.c.unit.ncyc; nm->last_start = 0; nm->l0 = z.c.unit.cyc[0].len;
  for (unsigned k = 0; k < nm->n; k++) { nm->addr[k] = z.c.unit.cyc[k].addr; if (k + 1 < nm->n) nm->last_start += z.c.unit.cyc[k].len; }
  rig_free(&z); return 1;
}

static void per_insn(const char *model, unsigned mode, const Case *cs, int hand_mask, long due, const Nominal *nm) {
  const ShapeModel *m = shape_model_find(model);
  Rig a, b; CHECK(rig_init(&a, m, mode, cs)); CHECK(rig_init(&b, m, mode, cs));
  CoreInterruptEvent ea, eb;
  core_scpu_irq_init(&ea, &a.c, QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&a.s, &ea.irq.ev);
  core_scpu_irq_init(&eb, &b.c, QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&b.s, &eb.irq.ev);
  core_scpu_step(&a.s, &a.s.member[0], &a.c);                    /* interpreter tier */
  interp816_runOpcode(b.c.cpu);                                  /* the compiled code's effect: the flag is already the new one */
  if (hand_mask) core_bridge_set_irq_mask(&b.br, cs->start_i != 0);   /* ... and it hands over the one it started with */
  if (!hand_mask) {
    /* SEI and CLI choose the idleIRQ variant by the flag they started with, and all five the entry after them (an IRQ is scheduled in every case here); the
     * interpreter state's flag is the new one, so without the handed flag the bridge refuses loudly */
    const int before = g_handler;
    CHECK(core_bridge_publish_insn(&b.br, nm->key, nm->extras, nm->addr, nm->n) == 0 && g_handler == before + 1 && b.c.log.count == 0);
    g_loud++; rig_free(&a); rig_free(&b); return;
  }
  CHECK(core_bridge_publish_insn(&b.br, nm->key, nm->extras, nm->addr, nm->n) == core_log_clock(&a.c.log) || logs_differ(&a, &b));
  const unsigned ud = logs_differ(&a, &b);
  const unsigned dd = ud ? 0 : follow(&a, &b);
  if (ud || dd) fprintf(stderr, "  %s mode %u %s due %ld (last cycle starts %ld), flag %s: units %s, decision %s\n", model, mode, cs->name, due, nm->last_start, hand_mask ? "handed" : "fallback", ud ? "DIFFER" : "same", dd ? "DIFFER" : "same");
  g_unit_diff += ud != 0; g_decide_diff += dd != 0;
  CHECK(!ud && !dd);
  rig_free(&a); rig_free(&b);
}

static void in_block(const char *model, unsigned mode, const Case *cs, int hand_mask, long due, const Nominal *nm) {
  enum { NM = 5 };
  const ShapeModel *m = shape_model_find(model);
  Rig a, b; CHECK(rig_init(&a, m, mode, cs)); CHECK(rig_init(&b, m, mode, cs));
  CoreInterruptEvent ea, eb;
  core_scpu_irq_init(&ea, &a.c, QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&a.s, &ea.irq.ev);
  core_scpu_irq_init(&eb, &b.c, QM_EVENT_IRQ, (uint64_t)due, 1); core_sched_schedule(&b.s, &eb.irq.ev);
  QmBlockMember bm[NM]; bm[0] = (QmBlockMember){ nm->key, PC24, 0 };
  for (unsigned i = 1; i < NM; i++) bm[i] = (QmBlockMember){ S65_KEY(0xea, mode, S65_CLS_INSN, 0), PC24 + cs->len + i - 1, 0 };
  QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm, NM };
  Interp816 snap[NM + 1];
  snap[0] = *b.c.cpu;
  for (unsigned i = 0; i < NM; i++) { interp816_runOpcode(b.c.cpu); snap[i + 1] = *b.c.cpu; }   /* the compiled block ran whole before the publication */
  if (hand_mask) core_bridge_set_irq_mask(&b.br, cs->start_i != 0);
  QmBlockUnit blk; QmEdge edges[256];
  if (!core_bridge_publish_block(&b.br, &blk, &def, edges, 256)) {   /* refused: nothing published; the caller publishes the members one by one (per_insn) */
    CHECK(b.c.log.count == 0); g_refused++; rig_free(&a); rig_free(&b); return;
  }
  const unsigned done = blk.def->member_count;
  CHECK(done >= 1 && done <= NM);
  const bool qi = b.c.cpu->irqWanted, qn = b.c.cpu->nmiWanted; const uint32_t qs = b.c.cpu->irqSample;
  *b.c.cpu = snap[done]; b.c.cpu->irqWanted = qi; b.c.cpu->nmiWanted = qn;   /* the members that were never published did not run */
  if (qs && (qs & 0xffffffu) == (((uint32_t)b.c.cpu->k << 16) | b.c.cpu->pc)) b.c.cpu->irqSample = qs;   /* what the publication recorded for the next slot (the taking member's start flag) */
  for (unsigned i = 0; i < done; i++) core_scpu_step(&a.s, &a.s.member[0], &a.c);
  const unsigned ud = core_log_clock(&a.c.log) != core_log_clock(&b.c.log) || a.c.cpu->pc != b.c.cpu->pc || a.c.cpu->i != b.c.cpu->i;
  const unsigned dd = ud ? 0 : follow(&a, &b);
  if (ud || dd) fprintf(stderr, "  %s mode %u %s block due %ld (last cycle starts %ld), flag %s: units %s, decision %s\n", model, mode, cs->name, due, nm->last_start, hand_mask ? "handed" : "fallback", ud ? "DIFFER" : "same", dd ? "DIFFER" : "same");
  g_unit_diff += ud != 0; g_decide_diff += dd != 0;
  CHECK(!ud && !dd);
  rig_free(&a); rig_free(&b);
}

int main(void) {
  shape_models_register_builtins();
  core_set_fail_handler(count_fail);
  static const char *const models[] = { "bsnes", "fpga", "mesence" };
  for (unsigned mi = 0; mi < 3; mi++)
    for (unsigned mode = 0; mode < 5; mode++)
      for (unsigned ci = 0; ci < sizeof k_cases / sizeof *k_cases; ci++) {
        Nominal nm; CHECK(nominal(shape_model_find(models[mi]), mode, &k_cases[ci], &nm));
        /* from one cycle before the last cycle's start (the control) through the last cycle to past the instruction's end */
        for (long due = nm.last_start - nm.l0; due <= nm.last_start + 2 * nm.l0 + 4; due++) {
          if (due < 0) continue;
          for (int hand = 0; hand < 2; hand++) { per_insn(models[mi], mode, &k_cases[ci], hand, due, &nm); in_block(models[mi], mode, &k_cases[ci], hand, due, &nm); }
        }
      }
  if (getenv("BRIDGE_IRQ_REPORT")) fprintf(stderr, "%d unit differences, %d decision differences; blocks refused: %d, loud refusals: %d\n", g_unit_diff, g_decide_diff, g_refused, g_loud);
  CHECK(core_events_unshaped() == 0);
  core_set_fail_handler(NULL);
  if (g_fail) { fprintf(stderr, "core bridge irq: %d failures\n", g_fail); return 1; }
  printf("core bridge irq: ok\n"); return 0;
}
