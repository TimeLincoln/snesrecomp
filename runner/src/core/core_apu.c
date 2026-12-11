/* core_apu.c: the APU participant on its link (core_apu.h). */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdio.h>
#include <string.h>
#include "core_apu.h"
#include "core_sched.h"
#include "shapes/apu_timing.h"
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

uint64_t core_apu_catch_up(CoreApu *a, uint64_t target) {
  const uint64_t from = core_log_clock(&a->log);
  if (target < from) target = from;
  core_link_consume(&a->link, CORE_LINK_TO_CHIP, target);
  const uint64_t last = apu_port_read_last(a->ref, target);
  if (a->host_lock) a->host_lock(1);
  const bool ran = apu_runThroughCycle(a->apu, last, UINT32_MAX);
  if (a->host_lock) a->host_lock(0);
  if (!ran) core_fail("APU: the run did not reach its cycle");
  /* the ports' new values, at the SPC write's master clock (the latest announced write), in the window of this call */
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
  if (target > from) {
    const QmEntry e = { from, target - from, 0, (uint32_t)last, 0, QM_PART_APU, QM_PART_APU, 0 };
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

static void op_reset(QmParticipant *p) { CoreApu *a = (CoreApu *)p; apu_reset_model(a->apu, &a->model); }
/* the leaf's block (RAM, ports, timers, S-DSP, SPC700), its SPC-cycle clock and the CPU writes it has queued (apu_port_sched_save), the ports shown */
static void op_saveload(QmParticipant *p, struct SaveLoadInfo *sli) {
  CoreApu *a = (CoreApu *)p;
  apu_saveload(a->apu, sli);
  static ApuPortSched q;   /* large: not on the stack */
  memset(&q, 0, sizeof q);
  if (!sli->loading) apu_port_sched_save(a->apu, &q);
  sli->func(sli, &q, sizeof q);
  if (sli->loading) { apu_port_sched_restore(a->apu, &q); memset(&a->apu->pub, 0, sizeof a->apu->pub); }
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
  apu_reset_model(a->apu, &a->model);
  qm_part_init(&a->part, &core_apu_ops, QM_PART_APU);
  core_log_init(&a->log, 0);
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
