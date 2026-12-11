/* core_apu.c: the APU participant on its link (core_apu.h). */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <string.h>
#include "core_apu.h"
#include "core_sched.h"
#include "core_segment.h"
#include "shapes/apu_timing.h"
#include "shapes/spc_shapes.h"
#include "shapes/spc_cost.h"
#include "shape_model.h"

/* TO_CHIP: the leaf queues the write at the first SPC cycle that sees it */
static void apply_port_write(void *ctx, const CoreLinkEntry *e) {
  CoreApu *a = ctx;
  const uint64_t target = apu_port_write_target(a->ref, e->time);
  if (!apu_enqueuePortWriteAt(a->apu, (uint8_t)(e->id - CORE_APU_TO_CHIP_PORT), (uint8_t)e->value, target)) core_fail("APU: the port queue is full");
}
static const CoreLinkDecl k_decl[] = {
  { CORE_LINK_TO_CHIP, CORE_LINK_PORT, CORE_APU_TO_CHIP_PORT + 0, CORE_LINK_WAKES, "cpu_port0", apply_port_write },
  { CORE_LINK_TO_CHIP, CORE_LINK_PORT, CORE_APU_TO_CHIP_PORT + 1, CORE_LINK_WAKES, "cpu_port1", apply_port_write },
  { CORE_LINK_TO_CHIP, CORE_LINK_PORT, CORE_APU_TO_CHIP_PORT + 2, CORE_LINK_WAKES, "cpu_port2", apply_port_write },
  { CORE_LINK_TO_CHIP, CORE_LINK_PORT, CORE_APU_TO_CHIP_PORT + 3, CORE_LINK_WAKES, "cpu_port3", apply_port_write },
  { CORE_LINK_TO_CPU, CORE_LINK_PORT, CORE_APU_TO_CPU_PORT + 0, CORE_LINK_LEVEL, "spc_port0", NULL },
  { CORE_LINK_TO_CPU, CORE_LINK_PORT, CORE_APU_TO_CPU_PORT + 1, CORE_LINK_LEVEL, "spc_port1", NULL },
  { CORE_LINK_TO_CPU, CORE_LINK_PORT, CORE_APU_TO_CPU_PORT + 2, CORE_LINK_LEVEL, "spc_port2", NULL },
  { CORE_LINK_TO_CPU, CORE_LINK_PORT, CORE_APU_TO_CPU_PORT + 3, CORE_LINK_LEVEL, "spc_port3", NULL },
};

/* ---- the SPC700's time in the new core: the leaf (apu.c, spc.c, spc_core.inc) makes the accesses and keeps its own timing path for the old core; here the access placement, the wait-state
 * accounting (costAcc / tickAcc), the opcode's time and the timer ticks per step. The values are the cost tables': an opcode's steps and a stopped core's step (shapes/spc_cost.h), the
 * step each access lands on, the wait states' cycle lengths and timer ticks by TEST wait state (the engine's apu.events rows, Apu.waitLen / waitTicks). The behavior rows apu_wait_scaled
 * / apu_port_write_ahead / apu_dsp_ram_sync are the leaf's (ApuExecModel); the wait-scaled one is read here where it concerns time. ---- */
/* The access of the running opcode on a wait state: where it lands and what it costs (execution-model row apu_wait_scaled; bsnes smp/memory.cpp:11-35, wait(address) before the access):
 * the cycles before it are the accesses so far at their costs and the idle cycles before its hardware cycle (cycle - its ordinal) at the internal wait state; a write ends its own wait
 * (its last cycle), a $F4-$F7 read samples at the middle of it (wait(address, 1) on both sides). Out of line and by value: taking the address of spc_read's argument there would cost every
 * access a stack slot. */
__attribute__((noinline, cold)) static void time_account(Spc *spc, uint16_t adr, uint8_t cycle) {
  uint8_t cost, ticks, idle, idleTicks;
  apu_cycleCost(spc->apu, &adr, &cost, &ticks);
  apu_cycleCost(spc->apu, NULL, &idle, &idleTicks);
  const unsigned start = spc->costAcc + (unsigned)(cycle - (spc->busIdx - 1)) * idle;
  spc->writeOff = (uint16_t)(start + cost - 1);
  spc->readOff = (uint16_t)(start + (cost - 1) / 2);
  spc->costAcc += cost;
  spc->tickAcc += ticks;
  if (cycle < sizeof spc->cycTick) spc->cycTick[cycle] = ticks;
}
/* The step an access of the running opcode lands on: the cost table's (an access beyond the table on its own ordinal), and with wait states selected its accounting (a dry probe run
 * only with the scaled rule). */
static uint8_t time_access(Spc *spc, uint8_t idx, uint16_t adr) {
  const uint8_t cycle = idx < sizeof(spc_cost_access_step[0]) ? spc_cost_access_step[spc->op][idx] : idx;
  const Apu *apu = spc->apu;
  if (idx == 0) spc->costAcc = spc->tickAcc = 0;   /* the accounting starts with the opcode's first access */
  if (spc->dry) { if (apu->waitScaled && apu_waitStates(apu)) time_account(spc, adr, cycle); }
  else if (__builtin_expect(apu_waitStates(apu), 0)) time_account(spc, adr, cycle);
  return cycle;
}
/* The opcode that just ran, with a wait state selected (or one it ended): its cost in SPC cycles and its timer ticks for the APU; the cycles the core does not make as bus accesses
 * (internal operation, taken-branch cycles) are idle cycles at the internal wait state. */
__attribute__((noinline, cold)) static unsigned time_wait_cost(Spc *spc) {
  uint8_t cost, ticks;
  apu_cycleCost(spc->apu, NULL, &cost, &ticks);
  const int idle = spc->cyclesUsed > spc->busIdx ? spc->cyclesUsed - spc->busIdx : 0;
  const unsigned c = spc->costAcc + idle * cost, t = spc->tickAcc + idle * ticks;
  apu_setOpCost(spc->apu, c, t);
  return c > 255 ? 255 : c;
}
/* The cycles the opcode that just ran takes: the cost table's steps for the opcode and its branch outcome, a stopped core's step, or under wait states the cost of its accesses. */
static unsigned time_charge(Apu *apu) {
  Spc *spc = apu->spc;
  if (spc->skipped) { spc->cyclesUsed = 0; apu_setOpCost(apu, 0, 0); return SPC_COST_STOPPED; }
  spc->cyclesUsed = (uint8_t)spc_cost_opcode_steps(spc->op, spc->taken);
  if (__builtin_expect(apu_waitStates(apu) || (spc->costAcc && apu->waitScaled), 0)) return time_wait_cost(spc);
  return spc->cyclesUsed;
}
/* The timer ticks of the opcode's cycles 0..k under wait states, and of the next `span` cycles of its run (spread over the opcode's cost) */
static uint32_t time_ticks_to(const Apu *apu, uint8_t k) {
  uint32_t until = 0;
  for (unsigned c = 0; c <= k && c < sizeof apu->spc->cycTick; c++) until += apu->spc->cycTick[c];
  if (until && apu->waitScaled) until--;   /* the timers' phase is calibrated as `k` ticks before cycle k (a one-tick cycle); a longer cycle's own ticks beyond that one come before its access too */
  return until;
}
static uint32_t time_op_ticks(Apu *apu, uint32_t span) {
  if (!apu->pad[1]) return span;
  const uint32_t cost = apu->pad[1], total = apu->pad[2], idx = apu->pad[3];
  const uint32_t end = idx + span > cost ? cost : idx + span;
  apu->pad[3] = (uint8_t)end;
  return end * total / cost - idx * total / cost;
}
/* A TEST write inside the running opcode: an opcode that selects wait states in the middle of its run took its bus cycles so far, this write's own included, at the old state (one SPC
 * cycle and one timer tick each: bsnes smp/memory.cpp:30-35 wait(address) precedes the access) and they were not accounted; the 1:1 default clears the opcode's cost fields. */
static void time_test_written(Apu *apu, bool waited) {
  Spc *spc = apu->spc;
  if (apu->waitScaled && !waited && apu_waitStates(apu)) {
    uint8_t cost, ticks;
    apu_cycleCost(apu, NULL, &cost, &ticks);
    memset(spc->cycTick, ticks, sizeof spc->cycTick);
    for (unsigned c = 0; c < spc->busIdx && c < sizeof spc->cycTick; c++) spc->cycTick[c] = 1;
    spc->costAcc = spc->tickAcc = spc->busIdx;
  }
  if (!apu_waitStates(apu)) apu_setOpCost(apu, 0, 0);
}
/* The opcode boundary: the cost fields of an opcode that ended the wait states end with it */
static void time_begin_opcode(Apu *apu) {
  if (__builtin_expect(apu->pad[1], 0) && apu->waitScaled && !apu_waitStates(apu)) apu_setOpCost(apu, 0, 0);
}
static const ApuTimeOps k_time_ops = { time_ticks_to, time_op_ticks, time_test_written, time_begin_opcode };
/* One opcode's behavior in the variant the caller chose, its idle cycles' timer ticks set first under wait states (cycles that make no access are idle cycles at the internal wait state) */
static void time_run_leaf(Apu *apu, bool general) {
  if (apu_waitStates(apu)) {
    uint8_t cost, ticks;
    apu_cycleCost(apu, NULL, &cost, &ticks);
    memset(apu->spc->cycTick, ticks, sizeof apu->spc->cycTick);
  }
  if (general) spc_runOpcodeGeneral(apu->spc); else spc_runOpcodeFast(apu->spc);
}

/* ---- the instruction: the leaf's behavior on the recording seam, charged from the cost table, a unit ---- */
static QmUnitOps s_unit_ops;

/* The leaf's bus seam: the step the cost table gives the access (the bus owner's own, apu.c), and the access recorded for the step's check and unit */
static uint8_t wrap_access(Spc *spc, uint8_t idx, uint16_t adr, int write) {
  const uint8_t step = time_access(spc, idx, adr);
  CoreApu *a = spc->apu->startCtx;
  if (__builtin_expect(a->recording && !spc->dry, 0)) {
    if (a->rec.n < CORE_DEV_REC_MAX) a->rec_step[a->rec.n] = step;
    core_dev_rec_add(&a->rec, write ? CORE_ACC_WRITE : CORE_ACC_READ, adr);
  }
  return step;
}
/* The units not yet fully in the log, oldest first (a.unit[(head+i) % CORE_APU_UNITS], i < nunit): the SPC's clock leads the log inside an opcode (bsnes granularity: the opcode
 * runs whole at its first clock and the catch-up that reaches its cycles publishes them), so the part of an instruction past the catch-up target waits as the unit's unpublished
 * rest, as the SA-1's unit does; the log ends exactly at the target. Each is published through the shared segment driver (core_publish_unit) on the local scheduler. */
static void unit_cut_edge(CoreDevUnit *u, uint64_t off) {   /* the catch-up target as an edge of the unit (the announcement row): a prefix may end there */
  for (unsigned i = 0; i < u->nedge; i++) if (u->edge[i].offset == off) return;
  if (u->nedge >= CORE_DEV_MAX_EDGES) core_fail("APU: the unit has no room for a cut edge");
  unsigned i = u->nedge++;
  while (i && u->edge[i - 1].offset > off) { u->edge[i] = u->edge[i - 1]; i--; }
  u->edge[i] = (QmEdge){ (uint32_t)off, QM_EVENT_BIT(QM_EVENT_ANNOUNCE), 0u, 0u };
}
/* The oldest unit up to `upto` (a master clock); 1 when it is fully in the log. The log's clock may lead the unit (the SPC's clock was behind: a hold, a reset, a load): the part
 * of the unit before it is skipped (the unit's cursor moves there), and where the SPC's clock is ahead of the log the time between is the span's (a gap entry). */
static int publish_front(CoreApu *a, uint64_t upto) {
  CoreDevUnit *u = &a->unit[a->head];
  QmUnit *q = &u->insn.unit;
  const uint64_t start = q->base.start, end = start + q->base.length;
  const uint64_t lc = core_log_clock(&a->log);
  if (end <= lc) return 1;
  if (lc >= upto) return 0;
  if (start < lc) q->published = (uint32_t)(lc - start);
  if (start > lc) {
    const uint64_t to = start < upto ? start : upto;
    const QmEntry g = { lc, to - lc, 0, 0, 0, QM_PART_APU, QM_PART_APU, 0 };
    core_log_append(&a->log, &g);
    if (to < start) return 0;
  }
  if (end > upto) {   /* cut at the target: the rest waits for the next catch-up */
    QmSink sink = core_log_sink(&a->log);
    unit_cut_edge(u, upto - start);
    qm_unit_publish_upto(q, &sink, upto);
    return 0;
  }
  core_publish_unit(&a->sched, &a->sched.member[0], q);
  return 1;
}
static void publish_pending(CoreApu *a, uint64_t upto) {
  while (a->nunit && publish_front(a, upto)) { a->head = (a->head + 1) % CORE_APU_UNITS; a->nunit--; }
}

/* One instruction at an opcode boundary: the opcode decoded ahead, the leaf run on the recording seam, the accesses checked against the shape of the engine's step table,
 * each step charged its length from the cost table, the unit published. Returns the cycles the opcode takes (the leaf's cycles-left). */
static unsigned wrap_start(void *ctx, bool general) {
  CoreApu *a = ctx;
  Apu *apu = a->apu; Spc *spc = apu->spc;
  const uint64_t c0 = apu->portClock;
  const uint16_t pc = spc->pc;
  const int pre = spc->stopped ? -1 : apu_peek(apu, pc);   /* decode ahead: the opcode the core will fetch (-1: a register answers, or the core is stopped) */
  a->rec.n = 0; a->recording = 1;
  time_run_leaf(apu, general);
  a->recording = 0;
  const uint8_t op = spc->op;
  const int skipped = spc->skipped; const bool taken = spc->taken;
  if (pre >= 0 && !skipped && pre != op) { a->mismatches++; core_fail("APU: the opcode decoded ahead differs from the one the core fetched"); }
  const unsigned total = time_charge(apu);   /* the opcode's cycles: its steps from the cost table, the wait states' (apu_cycleCost) */
  /* the step list of the instruction: the shape's accesses on their steps (the engine's view), the other steps internal */
  const SpcShapeTable *tab = spc_shape_table();
  const SpcShape *sh = tab ? spc_shape_lookup_ref(tab, a->shape_ref, op, taken ? SPC_X_TAKEN : 0u) : NULL;
  unsigned n = skipped ? 1u : spc_cost_opcode_steps(op, taken);
  if (!sh || n > CORE_DEV_MAX_CYCLES) { core_fail("APU: no shape for the opcode"); return total; }
  CoreDevPred pred[CORE_DEV_MAX_CYCLES]; uint32_t slen[CORE_DEV_MAX_CYCLES];
  memset(pred, 0, sizeof pred);
  for (unsigned i = 0; i < n; i++) pred[i].type = CORE_ACC_IDLE;
  if (!skipped) {
    unsigned bad = a->rec.n != sh->n_acc || sh->cycles != n;
    unsigned used = 0;
    for (unsigned i = 0; i < a->rec.n && i < sh->n_acc && !bad; i++) {
      const uint8_t write = a->rec.cyc[i].type == CORE_ACC_WRITE;
      unsigned c = sh->acc[i].cycle;
      if (write != sh->acc[i].write || a->rec_step[i] != (i < 6u ? spc_cost_access_step[op][i] : (uint8_t)i)) { bad = 1; break; }   /* the step the cost table gave the access */
      if (sh->acc[i].cls == SPC_ACC_FETCH) { if ((uint16_t)(a->rec.cyc[i].addr - pc) >= sh->len) bad = 1; }
      while (c < n && (used >> c & 1u)) c++;   /* two accesses on one step (a view the table does not separate): the next free step */
      if (c >= n) { bad = 1; break; }
      used |= 1u << c;
      pred[c].type = write ? CORE_ACC_WRITE : CORE_ACC_READ; pred[c].addr = a->rec.cyc[i].addr; pred[c].fetch = sh->acc[i].cls == SPC_ACC_FETCH;
    }
    if (bad) {
      a->mismatches++;
      char m[160];
      snprintf(m, sizeof m, "APU: the accesses of the opcode %02x at %04x differ from its shape (%u recorded, %u in the shape, %u steps)", op, pc, a->rec.n, sh->n_acc, n);
      core_fail(m);
    }
  }
  /* each step's length: the cost table's (a step at its wait state), the total the leaf is given; the log's lengths follow the SPC clock's map to the master clock */
  unsigned sum = 0;
  for (unsigned i = 0; i < n; i++) {
    uint8_t cost, ticks; const uint16_t adr = (uint16_t)pred[i].addr;
    apu_cycleCost(apu, pred[i].type == CORE_ACC_IDLE ? NULL : &adr, &cost, &ticks);
    slen[i] = skipped ? SPC_COST_STOPPED : cost;
    sum += slen[i];
  }
  if (sum != total) {   /* an opcode that changed the wait states inside itself, or the saturated cost: the last step takes the difference (the length list is the log's; the total is the leaf's) */
    const unsigned head = sum - slen[n - 1];
    slen[n - 1] = total > head ? total - head : 1u;
  }
  uint32_t plen[CORE_DEV_MAX_CYCLES];
  uint64_t at = c0;
  for (unsigned i = 0; i < n; i++) { const uint64_t m0 = apu_spc_cycle_master(a->ref, at), m1 = apu_spc_cycle_master(a->ref, at + slen[i]); plen[i] = (uint32_t)(m1 - m0); at += slen[i]; }
  const uint64_t ustart = apu_spc_cycle_master(a->ref, c0);
  const uint64_t ann = QM_EVENT_BIT(QM_EVENT_ANNOUNCE);
  const CoreDevStepRows rows = { QM_ANY_EVENT, ann, QM_EDGE_MEMBER_END, 0u };
  if (a->nunit == CORE_APU_UNITS) publish_pending(a, UINT64_MAX);   /* the leaf was run on its own (apu_runCycles outside a catch-up): the units go into the log whole, the log past the last target */
  CoreDevUnit *su = &a->unit[(a->head + a->nunit) % CORE_APU_UNITS];
  core_dev_unit_build_steps(su, &s_unit_ops, QM_UNIT_INSN, QM_PART_APU, ustart, &a->part, QM_SHAPE_INSN, op, taken ? SPC_X_TAKEN : 0u, pred, plen, n, &rows);
  su->owner = a;
  a->nunit++;
  a->instructions++;
  return total;
}

/* ---- the shared catch-up loop over this device's step (core_dev_cpu_run_to): the clock is the SPC's own (cycles), the limit the cycle after the last one the S-CPU's access sees ---- */
static int dop_feed(void *d, uint64_t target) { (void)d; (void)target; return 0; }
static uint64_t dop_frontier(void *d) { (void)d; return UINT64_MAX; }
static uint64_t dop_clock(void *d) { return ((CoreApu *)d)->apu->portClock; }
static int dop_step(void *d, uint64_t limit) {
  CoreApu *a = d; Apu *apu = a->apu;
  apu_drainPortQueue(apu);   /* the CPU writes due by this cycle land before the opcode starts */
  if (apu->cpuCyclesLeft == 0) {
    if (apu_holdOpcode(apu)) return 0;   /* a port access past the target: the opcode waits for the S-CPU */
    apu_beginOpcode(apu);
    apu->cpuCyclesLeft = (uint8_t)apu->startHook(apu->startCtx, !!(apu->pad[0] != 0));
    publish_pending(a, a->limit);
  }
  uint64_t span = limit - apu->portClock;
  if (span > apu->cpuCyclesLeft) span = apu->cpuCyclesLeft;
  apu_runCycles(apu, (uint32_t)span);   /* the opcode's cycles: the timers, the S-DSP, the CPU's port writes */
  return 1;
}
static int dop_last_start(void *d, uint64_t *s) { (void)d; (void)s; return 0; }
static unsigned dop_held(void *d) { (void)d; return 0; }
static void dop_trim(void *d) { (void)d; }
static const CoreDevCpuOps k_dev_ops = { "APU", dop_feed, dop_frontier, dop_clock, dop_step, dop_last_start, dop_held, dop_trim };

uint64_t core_apu_catch_up(CoreApu *a, uint64_t target) {
  const uint64_t from = core_log_clock(&a->log);
  if (target < from) target = from;
  core_link_consume(&a->link, CORE_LINK_TO_CHIP, target);
  const uint64_t last = apu_port_read_last(a->ref, target);
  if (a->host_lock) a->host_lock(1);
  /* the shared loop: opcodes start while the SPC's clock is at or before the last cycle the S-CPU's access sees; one whose port access falls later is held */
  apu_access_cycles_on();
  a->apu->held = false; a->apu->holdActive = true; a->apu->holdTarget = last;
  a->limit = target;
  core_dev_cpu_run_to(a, &k_dev_ops, last + 1u);
  a->apu->holdActive = false; a->apu->held = false;
  if (a->host_lock) a->host_lock(0);
  /* the ports' new values, at the SPC write's master clock (the latest announced write), in the window of this call */
  if (a->apu->portWriteAhead) {
    /* apu_port_write_ahead: the opcode that ran past the target made its writes with it; every announced write is posted, each at the first sample that sees it (a write past the
     * target is seen only from then; two writes of one port in a call are two entries), in clock order */
    typedef struct { uint64_t t; unsigned p; uint8_t v; } PortEv;
    PortEv ev[4 * APU_PUB_DEPTH]; unsigned n = 0;
    const ApuPortPub *pub = &a->apu->pub;
    for (unsigned p = 0; p < 4; p++) {
      if (!apu_pub_valid(a->apu, p)) {   /* no announcement describes the port (a load, a reset): its value as of the target */
        if (a->apu->outPorts[p] != a->shown[p]) { ev[n].t = target; ev[n].p = p; ev[n].v = a->apu->outPorts[p]; n++; }
        a->pubn[p] = pub->count[p];
        continue;
      }
      uint32_t i = a->pubn[p] > pub->count[p] ? 0 : a->pubn[p];
      if (pub->count[p] - i > APU_PUB_DEPTH) i = pub->count[p] - APU_PUB_DEPTH;
      for (; i < pub->count[p]; i++) { ev[n].t = apu_port_write_seen(a->ref, pub->cycle[p][i % APU_PUB_DEPTH]); ev[n].p = p; ev[n].v = pub->value[p][i % APU_PUB_DEPTH]; n++; }
      a->pubn[p] = pub->count[p];
    }
    for (unsigned i = 1; i < n; i++) { const PortEv o = ev[i]; unsigned j = i; for (; j > 0 && ev[j - 1].t > o.t; j--) ev[j] = ev[j - 1]; ev[j] = o; }
    for (unsigned i = 0; i < n; i++) {
      uint64_t t = ev[i].t;
      if (t < from) t = from;
      if (t < a->posted) t = a->posted;
      core_link_post(&a->link, CORE_LINK_PORT, (uint16_t)(CORE_APU_TO_CPU_PORT + ev[i].p), ev[i].v, 0, t);
      a->posted = t; a->shown[ev[i].p] = ev[i].v;
    }
  } else {
    for (unsigned p = 0; p < 4; p++) {
      const uint8_t v = a->apu->outPorts[p];
      if (v == a->shown[p]) continue;
      uint64_t t = target;
      const ApuPortPub *pub = &a->apu->pub;
      if (apu_pub_valid(a->apu, p) && pub->count[p]) t = apu_spc_cycle_master(a->ref, pub->cycle[p][(pub->count[p] - 1) % APU_PUB_DEPTH]);
      if (t < from) t = from;
      if (t > target) t = target;
      if (t < a->posted) t = a->posted;
      core_link_post(&a->link, CORE_LINK_PORT, (uint16_t)(CORE_APU_TO_CPU_PORT + p), v, 0, t);
      a->posted = t; a->shown[p] = v;
    }
  }
  publish_pending(a, target);   /* the instructions' entries to the target, the span a gap where the SPC's clock is behind it */
  if (core_log_clock(&a->log) < target) {
    const QmEntry e = { core_log_clock(&a->log), target - core_log_clock(&a->log), 0, (uint32_t)last, 0, QM_PART_APU, QM_PART_APU, 0 };
    core_log_append(&a->log, &e);
  }
  core_part_sync(&a->part, &a->log);
  core_link_ack(&a->link, target, 0, 0, target);
  return target;
}
void core_apu_write_port(CoreApu *a, unsigned port, uint8_t v, uint64_t sample) {
  core_link_post(&a->link, CORE_LINK_PORT, (uint16_t)(CORE_APU_TO_CHIP_PORT + (port & 3)), v, 0, sample);
}
uint8_t core_apu_read_port(CoreApu *a, unsigned port, uint64_t sample) {
  CoreLinkAck ack;
  core_link_catch_up(&a->link, &a->part, sample, &ack);
  core_link_take_ack(&a->link, &ack);
  core_link_consume(&a->link, CORE_LINK_TO_CPU, sample);
  return (uint8_t)core_link_value(&a->link, CORE_LINK_PORT, (uint16_t)(CORE_APU_TO_CPU_PORT + (port & 3)));
}

static void op_reset(QmParticipant *p) { CoreApu *a = (CoreApu *)p; apu_reset_model(a->apu, &a->model); a->nunit = 0; a->recording = 0; }
/* the leaf's block (RAM, ports, timers, S-DSP, SPC700), its SPC-cycle clock and the CPU writes it has queued (apu_port_sched_save), the ports shown */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreApu *a = (CoreApu *)p;
  apu_saveload(a->apu, sli);
  static ApuPortSched q;   /* large: not on the stack */
  memset(&q, 0, sizeof q);
  if (!sli->loading) apu_port_sched_save(a->apu, &q);
  sli->func(sli, &q, sizeof q);
  if (sli->loading) { apu_port_sched_restore(a->apu, &q); memset(&a->apu->pub, 0, sizeof a->apu->pub); a->nunit = 0; a->recording = 0; }   /* the unpublished units are the log's, restarted by a load */
  sli->func(sli, &a->posted, sizeof a->posted); sli->func(sli, a->shown, sizeof a->shown);
}
static uint64_t op_catch_up(QmParticipant *p, uint64_t target) { return core_apu_catch_up((CoreApu *)p, target); }
static uint8_t op_read(QmParticipant *p, uint32_t adr, uint64_t at) { return core_apu_read_port((CoreApu *)p, adr & 3, at); }
static void op_write(QmParticipant *p, uint32_t adr, uint8_t v, uint64_t at) { core_apu_write_port((CoreApu *)p, adr & 3, v, at); }
static uint64_t op_next_event(const QmParticipant *p, uint16_t what, uint64_t now) { (void)p; (void)what; (void)now; return ANNOUNCE_NEVER; }   /* the link answers */
const QmParticipantOps core_apu_ops = { { qm_default_when, qm_default_end, qm_default_place, NULL }, op_reset, op_saveload, op_catch_up, op_read, op_write, op_next_event, NULL };

int core_apu_exec_model(DevRef exec, ApuExecModel *out) {
  const DevTable *t = apu_event_table(exec);
  const int32_t t01 = dev_entry(t, APU_E_TIMER01_FIRST_TICK)->due, t2 = dev_entry(t, APU_E_TIMER2_FIRST_TICK)->due;
  const uint32_t rc = t->count > APU_ME_RESET_CYCLES ? dev_entry(t, APU_ME_RESET_CYCLES)->count : 0u;
  if (t01 < 1 || t01 > 256 || t2 < 1 || t2 > 256 || rc > 255) return 0;
  out->timer01_first = (uint16_t)t01; out->timer2_first = (uint16_t)t2; out->reset_cycles = (uint8_t)rc;
  const ShapeModel *m = shape_model_find(shape_ref_name((ShapeRef)exec));   /* the execution model's device rules */
  out->f1_drain = m ? shape_model_scpu(m)->apu_f1_drain : 0;
  out->power_sp = m ? shape_model_scpu(m)->apu_power_sp : 0; out->power_psw = m ? shape_model_scpu(m)->apu_power_psw : 0;
  out->power_flg = m ? shape_model_scpu(m)->apu_power_flg : 0; out->keep_memories = m ? shape_model_scpu(m)->reset_keeps_memories : 0;
  out->timer2_quirk = m ? shape_model_scpu(m)->apu_timer2_quirk : 0;
  out->dsp_lead = m ? shape_model_scpu(m)->apu_dsp_lead : 0;
  out->dsp_ram_sync = m ? shape_model_scpu(m)->apu_dsp_ram_sync : 0;
  out->port_write_ahead = m ? shape_model_scpu(m)->apu_port_write_ahead : 0;
  out->echo_int16 = m ? shape_model_scpu(m)->apu_echo_int16 : 0;
  out->wait_scaled = m ? shape_model_scpu(m)->apu_wait_scaled : 0;
  return 1;
}

int core_apu_init(CoreApu *a, DevRef ref) { return core_apu_init_pair(a, ref, ref); }
int core_apu_init_pair(CoreApu *a, DevRef cost, DevRef exec) {
  memset(a, 0, sizeof *a);
  a->ref = cost; a->exec = exec;
  if (!core_apu_exec_model(exec, &a->model)) { core_fail("APU: the execution model's power-on rows are out of range"); return 0; }
  a->apu = apu_init();
  if (!a->apu) return 0;
  if (!s_unit_ops.piece) core_dev_unit_ops_init(&s_unit_ops);
  a->shape_ref = cost == DEV_REF_BSNES ? SNES_TIMING_REF_BSNES : SNES_TIMING_REF_FPGA;   /* the step table's view of the engine (mesence: the hardware numbering) */
  { const DevTable *t = apu_event_table(cost);   /* the cost table's wait-state steps (the TEST register) */
    for (unsigned w = 0; w < 4; w++) { a->apu->waitLen[w] = (uint8_t)dev_entry(t, APU_E_WAIT_COST_0 + w)->length; a->apu->waitTicks[w] = (uint8_t)dev_entry(t, APU_E_WAIT_COST_0 + w)->count; } }
  a->apu->time = &k_time_ops; a->apu->startHook = wrap_start; a->apu->startCtx = a; a->apu->spc->access = wrap_access;
  apu_reset_model(a->apu, &a->model);
  qm_part_init(&a->part, &core_apu_ops, QM_PART_APU);
  core_log_init(&a->log, 0);
  core_sched_init(&a->sched);   /* the publishing context of core_publish_unit: no events of its own (the APU is caught up by the S-CPU) */
  if (!core_sched_add(&a->sched, &a->part, &a->log)) { core_apu_free(a); return 0; }
  if (!core_link_init(&a->link, QM_PART_APU, k_decl, sizeof k_decl / sizeof k_decl[0], a, NULL)) { core_apu_free(a); return 0; }
  return 1;
}
void core_apu_free(CoreApu *a) {
  if (a->apu) { core_link_free(&a->link); core_log_free(&a->log); apu_free(a->apu); }
  a->apu = NULL;
}
#else
typedef int core_apu_disabled;
#endif
