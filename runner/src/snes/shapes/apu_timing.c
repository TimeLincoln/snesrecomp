#include "apu_timing.h"
#include "device_shapes.h"

#define E(i, nm, anc, un, fl, due_, len_, vis_, per_, ph_, cnt_, src) \
  [i] = { (i), (anc), (un), 0, (fl), 0, (due_), (len_), (vis_), (per_), (ph_), (cnt_), 0, 0, (nm), (src) }
#define TIMER_ENTRIES(FIRST01, FIRST2, FLAGS, SRCTAG) \
  E(APU_E_SMP_RATIO, "smp_ratio", DEV_A_NONE, DEV_U_MASTER, 0, 0, 21477272u, 0, 2050560u, 0, 0, \
    "constant: common_rtl.c:RTL_MASTER_PER_SEC/RTL_SMP_HALF_PER_SEC:321 (bsnes integer frequencies; MesenCE's 21,477,270 drifts)"), \
  E(APU_E_TIMER01_PERIOD, "timer01_period", DEV_A_SPC_CYCLE, DEV_U_SPC_CYCLE, 0, 0, 128, 0, 128, 0, 0, \
    "measured: apu_timing_test; apu.c:apu_timerStep:74"), \
  E(APU_E_TIMER2_PERIOD, "timer2_period", DEV_A_SPC_CYCLE, DEV_U_SPC_CYCLE, 0, 0, 16, 0, 16, 0, 0, \
    "measured: apu_timing_test; apu.c:apu_timerStep:74"), \
  E(APU_E_TIMER01_FIRST_TICK, "timer01_first_tick", DEV_A_SPC_CYCLE, DEV_U_SPC_CYCLE, FLAGS, FIRST01, 0, 0, 128, 0, 0, SRCTAG), \
  E(APU_E_TIMER2_FIRST_TICK, "timer2_first_tick", DEV_A_SPC_CYCLE, DEV_U_SPC_CYCLE, FLAGS, FIRST2, 0, 0, 16, 0, 0, SRCTAG), \
  E(APU_E_TIMER_TARGET_ZERO, "timer_target_zero", DEV_A_NONE, DEV_U_COUNT, 0, 0, 0, 0, 16, 0, 256, \
    "measured: apu_timing_test (target 0 = 256 pulses, counter & 0xf); apu.c:apu_timerPulse:57"), \
  E(APU_E_TIMER_READ_CLEAR, "timer_read_clear", DEV_A_ACCESS, DEV_U_SPC_CYCLE, 0, 0, 0, 0, 0, 0, 0, \
    "constant: apu.c:apu_cpuRead... spc read case $FD-$FF:710 (apu_timersTo(accessCycle), then clear); docs/TIMING_REFERENCE.md S-SMP rows"), \
  E(APU_E_WAIT_COST_0, "wait_cost_0", DEV_A_NONE, DEV_U_SPC_CYCLE, 0, 0, 1, 0, 0, 0, 1, \
    "measured: apu_timing_test (apu_cycleCost); apu.c:apu_cycleCost:730 costs {1,2,5,10}, ticks {1,2,4,8}"), \
  E(APU_E_WAIT_COST_1, "wait_cost_1", DEV_A_NONE, DEV_U_SPC_CYCLE, 0, 0, 2, 0, 0, 0, 2, "measured: apu_timing_test; apu.c:apu_cycleCost:730"), \
  E(APU_E_WAIT_COST_2, "wait_cost_2", DEV_A_NONE, DEV_U_SPC_CYCLE, 0, 0, 5, 0, 0, 0, 4, "measured: apu_timing_test; apu.c:apu_cycleCost:730"), \
  E(APU_E_WAIT_COST_3, "wait_cost_3", DEV_A_NONE, DEV_U_SPC_CYCLE, 0, 0, 10, 0, 0, 0, 8, "measured: apu_timing_test; apu.c:apu_cycleCost:730"), \
  E(APU_E_DSP_SAMPLE, "dsp_sample", DEV_A_SPC_CYCLE, DEV_U_SPC_CYCLE, 0, 0, 32, 0, 32, 0, 0, \
    "measured: apu_timing_test (dsp->sampleWrite advances every 32 SPC cycles); apu.c:apu_cycle_impl:609, dsp_clock.c (32-clock sample schedule)"), \
  E(APU_E_DSP_KON_DELAY, "dsp_kon_delay", DEV_A_NONE, DEV_U_COUNT, 0, 0, 0, 0, 0, 0, 5, \
    "constant: dsp.h:106 (hardware: 5 silent samples after key-on); dsp.c/dsp_clock.c keyOnDelay"), \
  E(APU_E_PORT_CPU_WRITE_END, "port_cpu_write_end", DEV_A_ACCESS, DEV_U_MASTER, 0, 4, 0, 0, 0, 0, 0, \
    "measured: apu_timing_test (write target vs apu_port_write_target); common_rtl.c:rtl_apu_access_master:365 (a write lands at the end of its 6-clock bus cycle, 4 after the sample point)"), \
  E(APU_E_PORT_SPC_READ_SAMPLE, "port_spc_read_sample", DEV_A_SPC_CYCLE, DEV_U_COUNT, 0, 1, 0, 0, 2, 0, 0, \
    "measured: apu_timing_test; common_rtl.c:rtl_apu_write_target:407 (half-cycle 2c+1; bsnes smp/io.cpp)"), \
  E(APU_E_PORT_SPC_WRITE_LANDS, "port_spc_write_lands", DEV_A_SPC_CYCLE, DEV_U_COUNT, 0, 2, 0, 0, 2, 0, 0, \
    "measured: apu_timing_test; common_rtl.c:rtl_apu_read_last_m:424 (half-cycle 2c+2, the end of its cycle)"), \
  E(APU_E_PORT_CPU_READ_STRICT, "port_cpu_read_strict", DEV_A_ACCESS, DEV_U_COUNT, 0, 0, 0, 0, 0, 0, 1, \
    "measured: apu_timing_test (a landing exactly at the sample point is not seen); common_rtl.c:rtl_apu_read_last_m:424"), \
  E(APU_E_PORT_PACE_LEGACY, "port_pace_legacy", DEV_A_ACCESS, DEV_U_SPC_CYCLE, 0, 0, 256, 0, 0, 0, 0, \
    "constant: common_rtl.c:g_apu_pace_cycles_estimate:2474 (frame-model host path, not the master-clock timeline)")

static const DevEntry s_bsnes[APU_E_COUNT] = {
  TIMER_ENTRIES(130, 18, 0, "measured: apu_timing_test (steps from apu_reset to the first counter pulse; phase -1); apu.c:apu_reset:194 (bsnes timeline: prescaler 2 cycles past the period boundary)")
};
static const DevEntry s_fpga[APU_E_COUNT] = {
  TIMER_ENTRIES(128, 16, DEV_F_PER_REF, "measured: apu_timing_test (phase 1); apu.c:apu_reset:194 (MiSTer SMP simulated in GHDL: TM01_CNT ticks at >= 384, TM2 every 16; docs/TIMING_REFERENCE.md)")
};

static DevTable s_t[DEV_REFS];
static int s_ready;
static void init(void) {
  if (s_ready) return;
  dev_table_init(&s_t[DEV_REF_BSNES], "apu-events/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_bsnes, APU_E_COUNT);
  dev_table_init(&s_t[DEV_REF_FPGA], "apu-events/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_fpga, APU_E_COUNT);
  s_ready = 1;
}
const DevTable *apu_event_table(DevRef r) { init(); return &s_t[r]; }
const QmShapeTable *apu_event_shapes(DevRef r) { return &apu_event_table(r)->qm; }

uint64_t apu_port_write_target(DevRef r, uint64_t sample) {
  const DevTable *t = apu_event_table(r);
  const int64_t M = (int64_t)dev_entry(t, APU_E_SMP_RATIO)->length, H = (int64_t)dev_entry(t, APU_E_SMP_RATIO)->period;
  const int64_t m = (int64_t)(sample + dev_entry(t, APU_E_PORT_CPU_WRITE_END)->due);
  const int64_t num = m * H - M;   /* first c with half-cycle 2c + read_sample >= the write's end: c >= (m * H - M) / (2M) */
  return num <= 0 ? 0u : (uint64_t)((num + 2 * M - 1) / (2 * M));
}
uint64_t apu_port_read_last(DevRef r, uint64_t sample) {
  const DevTable *t = apu_event_table(r);
  const int64_t M = (int64_t)dev_entry(t, APU_E_SMP_RATIO)->length, H = (int64_t)dev_entry(t, APU_E_SMP_RATIO)->period;
  const int64_t num = (int64_t)sample * H - 2 * M;   /* last c with (2c + 2) half-cycles strictly before the sample point */
  return num <= 0 ? 0u : (uint64_t)((num - 1) / (2 * M));
}
uint64_t apu_spc_cycle_master(DevRef r, uint64_t c) {
  (void)r;
  return dev_spc_to_master(c);
}

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class. */
int apu_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("apu", (ShapeRef)r, apu_event_shapes((DevRef)r));
  }
  return bad;
}
