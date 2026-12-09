/* core_bridge.c: see core_bridge.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include "core_bridge.h"

void core_bridge_init(CoreBridge *b, CoreSched *s, CoreMember *m, CoreScpu *c) { b->s = s; b->m = m; b->c = c; }

uint64_t core_bridge_publish_insn(CoreBridge *b, uint32_t key, unsigned extras, const uint32_t *addr, unsigned n) {
  const S65Shape *sh = shape65_lookup(b->c->table, key, extras);
  if (!sh || sh->sh.n != n) return 0;
  uint8_t type[CORE_SCPU_MAX_CYCLES];
  if (n > CORE_SCPU_MAX_CYCLES) return 0;
  for (unsigned i = 0; i < n; i++) {
    const unsigned k = sh->sh.c[i].kind;
    type[i] = k == AOT_CY_INTERNAL ? CORE_ACC_IDLE : (k == AOT_CY_DATA_WRITE || k == AOT_CY_STACK_WRITE) ? CORE_ACC_WRITE : CORE_ACC_READ;
  }
  if (!core_scpu_make_unit(b->c, key, extras, type, addr, n)) return 0;
  return core_scpu_publish(b->s, b->m, b->c);
}

uint64_t core_bridge_publish_block(CoreBridge *b, QmBlockUnit *blk, const QmBlockDef *def, QmEdge *edge_buf, unsigned edge_cap) {
  if (!qm_block_init(blk, &qm_block_default_ops, &b->c->part, core_log_clock(&b->c->log), def, edge_buf, edge_cap)) return 0;
  blk->unit.prev_cycle_len = b->c->prev_cycle_len;
  b->c->prev_cycle_len = 0;   /* the block's last cycle length comes from its composed list's marker row (models with start-relative checks) */
  for (unsigned i = 0; i < blk->edge_count; i++) if (blk->edge[i].flags & QM_EDGE_LAST_CYCLE) b->c->prev_cycle_len = blk->edge[i].back;
  return core_publish_unit(b->s, b->m, &blk->unit);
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
