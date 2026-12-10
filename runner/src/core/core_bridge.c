/* core_bridge.c: see core_bridge.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <string.h>
#include "core_bridge.h"

void core_bridge_init(CoreBridge *b, CoreSched *s, CoreMember *m, CoreScpu *c) { b->s = s; b->m = m; b->c = c; b->irq_masked = -1; b->memsel_start = -1; }
void core_bridge_set_memsel(CoreBridge *b, int memsel) { b->memsel_start = memsel != 0; }
void core_bridge_set_irq_mask(CoreBridge *b, int masked) { b->irq_masked = masked; }
/* Opcodes that change the I flag (SEI CLI PLP RTI REP SEP BRK COP) */
static int changes_i(unsigned op) { return op == 0x78 || op == 0x58 || op == 0x28 || op == 0x40 || op == 0xc2 || op == 0xe2 || op == 0x00 || op == 0x02; }

/* Whether a pending IRQ counts at the end of an instruction: the I flag the instruction STARTS with decides (bsnes samples it before SEI, CLI, PLP, REP and SEP change
 * it; the same rule as core_scpu_step). The compiled code has already run the instruction when it is published, so the interpreter state's flag is the new one: it is
 * the starting flag only when the instruction changes nothing. Otherwise the compiled code must have handed over the flag it started with (core_bridge_set_irq_mask).
 * -1: not known. */
static int bridge_irq_open(const CoreBridge *b, int may_change_i) {
  if (b->irq_masked >= 0) return !b->irq_masked;
  return may_change_i ? -1 : !b->c->cpu->i;
}

static uint64_t publish_made(CoreBridge *b, uint32_t key, unsigned extras);
static int irq_pending(const CoreBridge *b) {   /* an IRQ event with the line up is scheduled */
  for (unsigned i = 0; i < b->s->npend; i++)
    if (qm_kind(&b->s->pend[i]->base) == QM_EVENT_IRQ && ((const QmInterruptEvent *)b->s->pend[i])->level) return 1;
  return 0;
}
uint64_t core_bridge_publish_insn(CoreBridge *b, uint32_t key, unsigned extras, const uint32_t *addr, unsigned n) {
  const S65Shape *sh = shape65_lookup(b->c->table, key, extras);
  if (!sh || sh->sh.n != n) return 0;
  uint8_t type[CORE_SCPU_MAX_CYCLES];
  if (n > CORE_SCPU_MAX_CYCLES) return 0;
  for (unsigned i = 0; i < n; i++) type[i] = core_scpu_kind_type(sh->sh.c[i].kind);
  if (!core_scpu_make_unit(b->c, key, extras, type, addr, n)) return 0;
  return publish_made(b, key, extras);
}
uint64_t core_bridge_publish_insn_cycles(CoreBridge *b, uint32_t key, unsigned extras, const uint8_t *type, const uint32_t *addr, const uint8_t *fast, unsigned n) {
  if (!core_scpu_cycles_valid(b->c, key, extras, type, n)) {   /* the recorded accesses are the entry's, or its idleIRQ variant's (core_scpu_step checks the same in check builds) */
    core_fail("bridge: the recorded cycles do not match the shape table entry");
    return 0;
  }
  if (!core_scpu_make_unit_speeds(b->c, key, extras, type, addr, fast, n)) return 0;   /* each access at the MEMSEL it ran under, as the interpreted step */
  return publish_made(b, key, extras);
}
static uint64_t publish_made(CoreBridge *b, uint32_t key, unsigned extras) {
  /* idleIRQ: the nominal entry, the variant decided at publication after the halts are placed (the same as the interpreter's step: core_scpu_idle_arm) */
  const int irq_open = bridge_irq_open(b, ((key >> 11) & 7) == S65_CLS_INSN && changes_i(key & 0xff));
  /* SEI and CLI need the flag for the idleIRQ variant; all five (SEI CLI PLP REP SEP) for the entry decision when an IRQ is up or pending */
  if (irq_open < 0 && ((key >> 11) & 7) == S65_CLS_INSN && core_scpu_samples_i_before(key & 0xff) &&
      (shape65_irq_idle_reads_pc(b->c->table, (uint8_t)(key & 0xff), (key >> 8) & 7) || b->c->cpu->irqWanted || irq_pending(b))) {
    core_fail("bridge: a compiled instruction that changes the I flag was published without the flag it started with (core_bridge_set_irq_mask)");
    return 0;
  }
  core_scpu_idle_arm(b->c, key, extras, irq_open != 0);
  const uint64_t end = core_scpu_publish(b->s, b->m, b->c);
  /* the access clocks' halt predictions are per instruction, as in core_scpu_step: each placed by this publication (check builds), then cleared */
  if (CORE_CHECK) for (unsigned i = 0; i < b->c->npred; i++) if (!b->c->pred[i].placed && b->c->pred[i].edge != qm_unit_end(&b->c->unit.insn.unit)) core_fail("bridge: a halt predicted for an access is not placed in its unit");   /* one at the unit's end (before the last write's access) is placed by the scheduler after it, as in core_scpu_step */
  b->c->npred = 0;
  if (end) core_scpu_irq_sample_start(b->c, key, irq_open, ((uint32_t)b->c->cpu->k << 16) | b->c->cpu->pc);   /* an IRQ raised at its end is decided by the I flag it started with, as in core_scpu_step */
  if (end) b->irq_masked = -1;   /* the handed flag was for this publication */
  return end;
}

uint64_t core_bridge_publish_block(CoreBridge *b, QmBlockUnit *blk, const QmBlockDef *def, QmEdge *edge_buf, unsigned edge_cap) {
  return core_bridge_publish_block_ops(b, blk, &qm_block_default_ops, def, edge_buf, edge_cap);
}
uint64_t core_bridge_publish_block_ops(CoreBridge *b, QmBlockUnit *blk, const QmUnitOps *ops, const QmBlockDef *def, QmEdge *edge_buf, unsigned edge_cap) {
  const uint64_t start = core_log_clock(&b->c->log);
  /* MEMSEL is run-time state: the block is composed at the S-CPU's (c->fast), as a member published one by one is charged at it. It cannot change inside a block
   * (a $420D write ends the block, or is guarded); the bridge cannot see a member's data address, so the compiled code hands the MEMSEL it started the block with and a
   * block whose MEMSEL changed since is refused (0, nothing published): the members are published one by one, each at the MEMSEL it ran under. */
  const int memsel = b->c->fast != 0, started = b->memsel_start;
  b->memsel_start = -1;   /* the handed value is for this publication */
  if (started >= 0 && started != memsel) return 0;
  if (!qm_block_init(blk, ops, &b->c->part, start, def, memsel, edge_buf, edge_cap)) return 0;
  /* Halts due inside the block move its members' ends and its last cycles' starts, and an interrupt is taken at the first member end that serves it, as the idleIRQ
   * variant is chosen from the last cycle's start as the halts left it. Those are decided where the halts are placed, one instruction at a time (core_scpu_publish:
   * the halts first, then the choice); a block that pending halts and a pending interrupt could both cut is refused, and the caller publishes its members one by one. */
  {
    int irq = 0, halt = 0;
    for (unsigned i = 0; i < b->s->npend; i++) {
      const QmEvent *ev = b->s->pend[i];
      if (qm_is_interrupt_kind(qm_kind(&ev->base))) irq |= ((const QmInterruptEvent *)ev)->level != 0;
      else halt |= ev->due < start + blk->unit.base.length;
    }
    if (irq && halt) return 0;
  }
  /* An interrupt event due inside the block: the first member end whose interrupt row serves it (the unit's own find_edge, the members' rows composed from
   * the table). The block is cut there and that member is the variant when it has one. */
  uint32_t taking_key = 0, taking_next = 0; int taking_open = -1;   /* the member an IRQ is taken after, and the I flag it started with */
  for (unsigned i = 0; i < b->s->npend; i++) {
    const QmEvent *ev = b->s->pend[i];
    const QmKind k = qm_kind(&ev->base);
    if (!qm_is_interrupt_kind(k) || !((const QmInterruptEvent *)ev)->level) continue;   /* IRQ, NMI, and the NMI raised by enabling it */
    const uint64_t edge = qm_unit_find_edge(&blk->unit, ev->due, k);
    unsigned mk = ~0u, seen = 0;        /* the member that takes the interrupt at its end */
    if (edge == QM_NO_EDGE) {           /* not before the block's end: served by the end row (the last member), or not at all (carried to the next unit) */
      uint32_t back;
      if (!core_unit_end_row(&blk->unit, k, &back) || !core_event_served_at_end(ev, back, start + blk->unit.base.length)) continue;
      mk = def->member_count - 1;
    } else {
      for (unsigned j = 0; j < blk->edge_count; j++)
        if ((blk->edge[j].flags & QM_EDGE_MEMBER_END)) { if (start + blk->edge[j].offset == edge) { mk = seen; break; } seen++; }
      if (mk == ~0u) return 0;
    }
    if (mk + 1 > CORE_BRIDGE_MAX_MEMBERS) return 0;
    if (k == QM_EVENT_IRQ) {   /* an IRQ counts only unmasked, and the I flag is known only if no member before the taking one changes it */
      int may_change = 0;   /* the interpreter state's flag is the one after the whole block */
      for (unsigned j = 0; j < def->member_count; j++) may_change |= changes_i(def->member[j].shape_id & 0xff);
      if (bridge_irq_open(b, may_change) <= 0) return 0;   /* masked at the block start, or not known: the caller publishes the members one by one */
      for (unsigned j = 0; j < mk; j++) if (changes_i(def->member[j].shape_id & 0xff)) return 0;
      taking_key = def->member[mk].shape_id; taking_open = 1;
      taking_next = mk + 1 < def->member_count ? def->member[mk + 1].pc : ((uint32_t)b->c->cpu->k << 16) | b->c->cpu->pc;   /* the taking member starts with the block's (open) I flag */
    }
    memcpy(b->cut_member, def->member, (mk + 1) * sizeof def->member[0]);
    const uint32_t id = b->cut_member[mk].shape_id, op = id & 0xff, mode = (id >> 8) & 7;
    if (shape65_irq_idle_reads_pc(b->c->table, (uint8_t)op, mode) && shape_model_idle_reads_pc(b->c->model, k)) {
      if (ops != &qm_block_default_ops) return 0;
      b->cut_member[mk].shape_id |= (uint32_t)S65_X_IRQ << 16;
    }
    b->cut = *def; b->cut.member = b->cut_member; b->cut.member_count = mk + 1;
    if (!qm_block_init(blk, ops, &b->c->part, start, &b->cut, memsel, edge_buf, edge_cap)) return 0;
    break;
  }
  blk->unit.prev_cycle_len = b->c->prev_cycle_len;
  b->c->prev_cycle_len = 0;   /* the block's last cycle length comes from its composed list's marker row (models with start-relative checks) */
  for (unsigned i = 0; i < blk->edge_count; i++) if (blk->edge[i].flags & QM_EDGE_LAST_CYCLE) b->c->prev_cycle_len = blk->edge[i].back;
  const uint64_t end = core_publish_unit(b->s, b->m, &blk->unit);
  if (end) core_scpu_irq_sample_start(b->c, taking_key, taking_open, taking_next);   /* tagged with the slot after the taking member: the caller resumes there */
  if (end) b->irq_masked = -1;
  return end;
}

void core_bridge_handback(CoreBridge *b, const CoreMachineState *st) {
  Interp816 *cpu = b->c->cpu;
  cpu->k = (uint8_t)(st->pc24 >> 16); cpu->pc = (uint16_t)st->pc24;
  cpu->a = st->a; cpu->x = st->x; cpu->y = st->y; cpu->sp = st->sp; cpu->dp = st->dp; cpu->db = st->db;
  cpu->e = st->e != 0;
  interp816_setFlags(cpu, st->flags);
}

void core_bridge_take_state(const CoreBridge *b, CoreMachineState *st) {
  Interp816 *cpu = b->c->cpu;
  st->pc24 = ((uint32_t)cpu->k << 16) | cpu->pc;
  st->a = cpu->a; st->x = cpu->x; st->y = cpu->y; st->sp = cpu->sp; st->dp = cpu->dp; st->db = cpu->db;
  st->e = cpu->e; st->flags = interp816_getFlags(cpu);
}
#else
typedef int core_bridge_disabled;
#endif
