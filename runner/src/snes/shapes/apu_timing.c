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
  TIMER_ENTRIES(127, 15, 0, "bsnes v115 smp/timing.cpp:48-78 (Timer<128>/<16> step: the first stage-1 1->0 edge ends SPC cycle index 127 / 15), smp/smp.cpp:40-51 (power: timers zeroed, no startup cycles); probe: SMP $FD/$FF read log, visible-from phase 127 mod 128 / 15 mod 16 (pass 4, inventory APU-03)")
};
static const DevEntry s_fpga[APU_E_COUNT] = {
  TIMER_ENTRIES(128, 16, DEV_F_PER_REF, "measured: apu_timing_test (phase 1); apu.c:apu_reset:194 (MiSTer SMP simulated in GHDL: TM01_CNT ticks at >= 384, TM2 every 16; docs/TIMING_REFERENCE.md)")
};


/* The mesence rows (MesenCE, Core/SNES). Same ids as the other tables, then the two mesence-only rows. Unit SPC cycle = DEV_U_SPC_CYCLE_MESEN. */
#define MS DEV_U_SPC_CYCLE_MESEN
static const DevEntry s_mesence[APU_ME_COUNT] = {
  E(APU_E_SMP_RATIO, "smp_ratio", DEV_A_NONE, DEV_U_MASTER, DEV_F_PER_REF, 0, 21477270u, 0, 2048000u, 0, 0,
    "constant: SnesConsole.cpp:214 (master clock 21,477,270 Hz), Spc.cpp:126 (_clockRatio = 32000 * 64 / master: 2 half-cycles per SPC cycle, 2,048,000 per second); timing"),
  E(APU_E_TIMER01_PERIOD, "timer01_period", DEV_A_SPC_CYCLE, MS, 0, 0, 128, 0, 128, 0, 0,
    "constant: SpcTypes.h:31-32 SpcTimer<128>, SpcTimer.h:60-69 (stage 1 toggles every 128 half-cycles = 64 cycles; the tick is its 1->0 edge, SpcTimer.h:30-31): 128 cycles"),
  E(APU_E_TIMER2_PERIOD, "timer2_period", DEV_A_SPC_CYCLE, MS, 0, 0, 16, 0, 16, 0, 0, "constant: SpcTypes.h:33 SpcTimer<16>, SpcTimer.h:60-69: 16 cycles"),
  E(APU_E_TIMER01_FIRST_TICK, "timer01_first_tick", DEV_A_SPC_CYCLE, MS, DEV_F_PER_REF, 128, 0, 0, 128, 0, 0,
    "constant: SpcTimer.h:60-69 from stage0 = 0 at reset (Spc.cpp:36-48 zeroes the state; Reset() leaves the prescaler alone), the 2 vector-read cycles of Spc.cpp:42 counted: 128 cycles from power-on; equals the fpga value (bsnes 130); timing"),
  E(APU_E_TIMER2_FIRST_TICK, "timer2_first_tick", DEV_A_SPC_CYCLE, MS, DEV_F_PER_REF, 16, 0, 0, 16, 0, 0, "constant: as timer01, SpcTimer<16>: 16 cycles (fpga 16, bsnes 18); timing"),
  E(APU_E_TIMER_TARGET_ZERO, "timer_target_zero", DEV_A_NONE, DEV_U_COUNT, 0, 0, 0, 0, 16, 0, 256,
    "constant: SpcTimer.h:33 (++_stage2 == _target with a uint8 target: 0 wraps after 256 pulses); the output counter is 4 bits on read"),
  E(APU_E_TIMER_READ_CLEAR, "timer_read_clear", DEV_A_ACCESS, MS, 0, 0, 0, 0, 0, 0, 0,
    "constant: Spc.cpp:159-181 IncCycleCount runs the timers before the access's own read, so a $FD-$FF read sees the timers through its cycle; the read clears the output"),
  E(APU_E_WAIT_COST_0, "wait_cost_0", DEV_A_NONE, MS, 0, 0, 1, 0, 0, 0, 1, "constant: Spc.cpp:161-162 cpuWait {2,4,10,20} half-cycles = {1,2,5,10} cycles, timerMultiplier {2,4,8,16} half = {1,2,4,8} ticks"),
  E(APU_E_WAIT_COST_1, "wait_cost_1", DEV_A_NONE, MS, 0, 0, 2, 0, 0, 0, 2, "constant: Spc.cpp:161-162"),
  E(APU_E_WAIT_COST_2, "wait_cost_2", DEV_A_NONE, MS, 0, 0, 5, 0, 0, 0, 4, "constant: Spc.cpp:161-162"),
  E(APU_E_WAIT_COST_3, "wait_cost_3", DEV_A_NONE, MS, 0, 0, 10, 0, 0, 0, 8, "constant: Spc.cpp:161-162"),
  E(APU_E_DSP_SAMPLE, "dsp_sample", DEV_A_SPC_CYCLE, MS, 0, 0, 32, 0, 32, 0, 0, "constant: Dsp.cpp:268 (32 steps per sample), one step per access (Spc.cpp:174); 32 SPC cycles at the default speed"),
  E(APU_E_DSP_KON_DELAY, "dsp_kon_delay", DEV_A_NONE, DEV_U_COUNT, 0, 0, 0, 0, 0, 0, 5, "constant: DspVoice.cpp:297 (key-on delay 5 samples), equal to bsnes"),
  E(APU_E_PORT_CPU_WRITE_END, "port_cpu_write_end", DEV_A_ACCESS, DEV_U_MASTER, 0, 4, 0, 0, 0, 0, 0,
    "constant: SnesMemoryManager.cpp:340-350 (the S-CPU write handler runs after the bus cycle's clocks); S-CPU leg: same value as the bsnes row, owned by the S-CPU table"),
  E(APU_E_PORT_SPC_READ_SAMPLE, "port_spc_read_sample", DEV_A_SPC_CYCLE, DEV_U_COUNT, 0, 1, 0, 0, 2, 0, 0,
    "constant: Spc.cpp:359-373 (a CPU write after Run() is seen by the next SPC cycle iff master*ratio - Cycle <= 1 half-cycle, else one cycle later: the same as sampling at half-cycle 2c+1); Spc.Instructions.cpp:34-43 applies the delayed update after the next cycle"),
  E(APU_E_PORT_SPC_WRITE_LANDS, "port_spc_write_lands", DEV_A_SPC_CYCLE, DEV_U_COUNT, 0, 2, 0, 0, 2, 0, 0,
    "constant: Spc.cpp:331-334 (OutputReg written inside the cycle whose Cycle was advanced by IncCycleCount: lands at the end of its cycle, half-cycle 2c+2)"),
  E(APU_E_PORT_CPU_READ_STRICT, "port_cpu_read_strict", DEV_A_ACCESS, DEV_U_COUNT, DEV_F_PER_REF, 0, 0, 0, 0, 0, 0,
    "constant: Spc.cpp:349-353 + Spc.Instructions.cpp:11-18: Run() processes every cycle whose end is <= the read's clock, so a write landing exactly at the sample point IS seen (non-strict; bsnes strict); timing"),
  E(APU_E_PORT_PACE_LEGACY, "port_pace_legacy", DEV_A_ACCESS, MS, 0, 0, 256, 0, 0, 0, 0, "constant: frame-model host path of the old core, same as the other tables (not a MesenCE rule)"),
  E(APU_ME_DSP_PER_ACCESS, "dsp_per_access", DEV_A_ACCESS, DEV_U_COUNT, DEV_F_PER_REF, 0, 0, 0, 32, 0, 1,
    "constant: Spc.cpp:174 (_dsp->Exec() once per IncCycleCount, however long the wait state makes the access: a sample is 32 accesses); timing, matters only with TEST wait states"),
  E(APU_ME_RESET_CYCLES, "reset_cycles", DEV_A_NONE, MS, DEV_F_PER_REF, 0, 0, 0, 0, 0, 2,
    "constant: Spc.cpp:42 and 88 ReadWord(ResetVector): two bus cycles pass in the reset before the first opcode fetch; the old core's SNESRECOMP_APU_REFERENCE=mesen switch uses 3 (measured, not from this source); timing"),
};

static DevTable s_t[DEV_REFS];
static int s_ready;
static void init(void) {
  if (s_ready) return;
  dev_table_init(&s_t[DEV_REF_BSNES], "apu-events/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_bsnes, APU_E_COUNT);
  dev_table_init(&s_t[DEV_REF_FPGA], "apu-events/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_fpga, APU_E_COUNT);
  dev_table_init(&s_t[DEV_REF_MESENCE], "apu-events/mesence", DEV_REF_MESENCE, QM_SHAPE_EVENT, s_mesence, APU_ME_COUNT);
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
uint64_t apu_port_write_seen(DevRef r, uint64_t c) {
  const DevTable *t = apu_event_table(r);
  const uint64_t M = dev_entry(t, APU_E_SMP_RATIO)->length, H = dev_entry(t, APU_E_SMP_RATIO)->period;
  return (2u * c + 2u) * M / H + 1u;   /* the first sample T with (2c + 2) half-cycles strictly before it: (2c + 2) * M < T * H */
}
uint64_t apu_spc_cycle_master(DevRef r, uint64_t c) {
  return r == DEV_REF_MESENCE ? dev_spc_mesen_to_master(c) : dev_spc_to_master(c);
}

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class. */
int apu_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("apu", (ShapeRef)r, apu_event_shapes((DevRef)r));
  }
  return bad;
}
