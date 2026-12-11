
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>


#include "timing_ref.h"
#include "apu.h"
#include "snes.h"
#include "spc.h"
#include "dsp.h"
#include "../audio_trace.h"
#include "shapes/spc_cost.h"

#ifndef SNESRECOMP_TRACE
#define SNESRECOMP_TRACE 0
#endif

#ifndef SNESRECOMP_SPC_DIAGNOSTICS
#define SNESRECOMP_SPC_DIAGNOSTICS SNESRECOMP_TRACE
#endif

#ifndef SNESRECOMP_APU_NATIVE
#define SNESRECOMP_APU_NATIVE 0
#endif
#if SNESRECOMP_APU_NATIVE != 0 && SNESRECOMP_APU_NATIVE != 1
#error SNESRECOMP_APU_NATIVE must be 0 or 1
#endif

static const uint8_t bootRom[0x40] = {
  0xcd, 0xef, 0xbd, 0xe8, 0x00, 0xc6, 0x1d, 0xd0, 0xfc, 0x8f, 0xaa, 0xf4, 0x8f, 0xbb, 0xf5, 0x78,
  0xcc, 0xf4, 0xd0, 0xfb, 0x2f, 0x19, 0xeb, 0xf4, 0xd0, 0xfc, 0x7e, 0xf4, 0xd0, 0x0b, 0xe4, 0xf5,
  0xcb, 0xf4, 0xd7, 0x00, 0xfc, 0xd0, 0xf3, 0xab, 0x01, 0x10, 0xef, 0x7e, 0xf4, 0x10, 0xeb, 0xba,
  0xf6, 0xda, 0x00, 0xba, 0xf4, 0xc4, 0xf4, 0xdd, 0x5d, 0xd0, 0xdb, 0x1f, 0x00, 0x00, 0xc0, 0xff
};

/* SNESRECOMP_SPC_ACCESS_CYCLES=0 restores instruction-start port timing.
 * SNESRECOMP_SPC_READ_BIAS / _WRITE_BIAS shift the cycle a port access is
 * taken to land on (SPC cycles, default 0). */
static int s_access_cycles = -1;
static int apu_accessCycles(void);
static void apu_pubNote(Apu* apu, unsigned port, uint8_t val);
/* The TEST register ($F0), kept xor its power-on value in pad[0] (see apu.h). */
#define APU_TEST_POWER 0x0a
static inline uint8_t apu_test(const Apu* apu) { return (uint8_t)(apu->pad[0] ^ APU_TEST_POWER); }
/* Timers run while TEST bit 3 is set and bit 0 (halt) is clear. */
static inline bool apu_timerGate(const Apu* apu) {
  const uint8_t t = apu_test(apu);
  return (t & 0x08) && !(t & 0x01);
}
/* True when a wait state is selected (TEST bits 4-7): the opcode cost and the timer rate leave the 1:1 default. */
static inline bool apu_waitSelected(const Apu* apu) { return apu_waitStates(apu); }

/* The falling edge of a timer's stage-1 line: the divider counts, the 4-bit output on its target. */
static void apu_timerPulse(Apu* apu, int i) {
  extern uint64_t g_apu_timer0_total_ticks;
  if(apu->timer[i].enabled) {
    apu->timer[i].divider++;
    if(apu->timer[i].divider == apu->timer[i].target) {
      apu->timer[i].divider = 0;
      apu->timer[i].counter++;
      apu->timer[i].counter &= 0xf;
      if (i == 0) g_apu_timer0_total_ticks++;
    }
  }
}
/* One timer tick (one SPC cycle at the default speed). Stage 1 is high for the last half of the period
 * (cycles < period/2) and the pulse is its falling edge, as in sfc/smp; the line is held low while the timers
 * are halted or not enabled in TEST. */
static void apu_timerStep(Apu* apu, int i) {
  if(apu->timer[i].cycles == 0) {
    apu->timer[i].cycles = i == 2 ? 16 : 128;
    if(apu_timerGate(apu)) apu_timerPulse(apu, i);
  }
  apu->timer[i].cycles--;
}
/* How many timer ticks the next `span` cycles of the running opcode give. With a wait state selected a cycle
 * costs {1,2,5,10} SPC cycles while the timers advance {1,2,4,8} per cycle, so an opcode's ticks are spread
 * over its longer run. */
static inline uint32_t apu_opTicksOwn(Apu* apu, uint32_t span) {
  if(!apu->pad[1]) return span;
  const uint32_t cost = apu->pad[1], total = apu->pad[2], idx = apu->pad[3];
  const uint32_t end = idx + span > cost ? cost : idx + span;
  apu->pad[3] = (uint8_t)end;
  return end * total / cost - idx * total / cost;
}
static inline uint32_t apu_opTicks(Apu* apu, uint32_t span) { return __builtin_expect(apu->time != NULL, 0) ? apu->time->opTicks(apu, span) : apu_opTicksOwn(apu, span); }
/* The timer ticks of the running opcode's cycles 0..k with a wait state selected ({1,2,4,8} each, spc.c cycTick); with the execution model's apu_wait_scaled the timers' phase is
 * calibrated as `k` ticks before cycle k (a one-tick cycle), a longer cycle's own ticks beyond that one come before its access too. The old core's own; the new core's is core_apu.c's. */
static uint32_t apu_ticksToOwn(const Apu* apu, uint8_t k) {
  uint32_t until = 0;
  for (unsigned c = 0; c <= k && c < sizeof apu->spc->cycTick; c++) until += apu->spc->cycTick[c];
  if (until && apu->waitScaled) until--;
  return until;
}
/* A timer access on cycle `k` of the running opcode sees the timers as they
 * are there: advance them to it now; apu_cycle skips what was done ahead. */
static void apu_timersTo(Apu* apu, uint8_t k) {
  if (!apu_accessCycles()) return;
  /* With a wait state selected the opcode's cycles give {1,2,4,8} ticks each (spc.c cycTick). */
  uint32_t until = k;
  if (apu_waitSelected(apu)) until = __builtin_expect(apu->time != NULL, 0) ? apu->time->ticksTo(apu, k) : apu_ticksToOwn(apu, k);
  for (int i = 0; i < 3; i++)
    while (apu->timerAhead[i] < until) { apu_timerStep(apu, i); apu->timerAhead[i]++; }
}
/* A $F3 access on cycle `k` of the running opcode sees the per-clock S-DSP
 * as it is there (MesenCE steps it before each bus cycle's access). */
static void apu_dspTo(Apu* apu, uint8_t k) {
  if (!dsp_perClock() || !apu_accessCycles()) return;
  while (apu->dspAhead < k + apu->dspLead) { dsp_clock(apu->dsp); apu->dspAhead++; }
}
/* The cycle of the running opcode an access lands on (SPC cycles from its first): its nominal hardware cycle, or with the execution model's apu_wait_scaled and
 * wait states selected where the accumulated wait cost puts it (spc.c spc_accountAccess). */
static inline unsigned apu_writeOff(const Apu* apu) { return apu->waitScaled && apu_waitStates(apu) ? apu->spc->writeOff : apu->spc->accessCycle; }
static inline unsigned apu_readOff(const Apu* apu) { return apu->waitScaled && apu_waitStates(apu) ? apu->spc->readOff : apu->spc->accessCycle; }
void apu_dspSync(Apu* apu) { if (!apu->spc->dry) apu_dspTo(apu, apu_writeOff(apu)); }
void apu_echoUpdate(Apu* apu) {
  if (!apu->dspRamSync || !dsp_perClock()) { apu->echoLo = apu->echoLen = 0; return; }
  dsp_echoSpan(apu->dsp, &apu->echoLo, &apu->echoLen);
}
/* SNESRECOMP_PORT_LOG=1: every SPC access to $F4 on stderr, "[pl] S<R|W> <val> <spc cycle>". */
int g_apu_port_log = -1;
/* SNESRECOMP_DSP_LOG=1: every SPC access to $F3, "[pl] SD|SE <val> <spc cycle> <dsp reg>". */
static int s_dsp_log = -1;
static int apu_dspLog(void) { if (s_dsp_log < 0) s_dsp_log = getenv("SNESRECOMP_DSP_LOG") != NULL; return s_dsp_log; }
static void apu_portLog(Apu* apu, char rw, uint8_t v, unsigned port) {
  if (g_apu_port_log < 0) g_apu_port_log = getenv("SNESRECOMP_PORT_LOG") != NULL;
  if (g_apu_port_log)
    fprintf(stderr, "[pl] S%c %02X %llu %04X %02X %u %u\n", rw, v,
            (unsigned long long)(apu->portClock + (rw == 'W' ? apu_writeOff(apu) : apu_readOff(apu))),
            apu->spc->opPc, apu->spc->op, apu->spc->accessCycle, port);
}
static int s_read_bias, s_write_bias;
static int apu_accessCycles(void) {
  if (s_access_cycles < 0) {
    const char *e = getenv("SNESRECOMP_SPC_ACCESS_CYCLES");
    s_access_cycles = !(e && e[0] == '0');
    e = getenv("SNESRECOMP_SPC_READ_BIAS");
    s_read_bias = e ? atoi(e) : 0;
    e = getenv("SNESRECOMP_SPC_WRITE_BIAS");
    s_write_bias = e ? atoi(e) : 0;
  }
  return s_access_cycles;
}

/* Before an opcode starts at portClock: true if it must wait, because one of
 * its port accesses lands after the clock the CPU has reached. */
bool apu_holdOpcode(Apu* apu) {
  if (!apu->holdActive) return false;
  if (apu->portClock + 16u <= apu->holdTarget && !(apu->waitScaled && apu_waitStates(apu))) return false;  /* fits whole (an opcode under wait states is longer) */
  uint8_t op = 0; bool taken = false;
  int cr = -1;
  int c = spc_probePortCycle(apu->spc, &op, &taken, &cr);
  if (apu->portWriteAhead) c = cr;   /* apu_port_write_ahead: only a port read waits for the S-CPU; a write after the target is stamped at its cycle */
  const int steps = (int)spc_cost_opcode_steps(op, taken);   /* the probe's last port cycle is capped by the opcode's steps (cost table), but for wait states that scale it */
  if (c >= steps && !(apu->waitScaled && apu_waitStates(apu))) c = steps - 1;
  if (c < 0) return false;
  int bias = s_read_bias > s_write_bias ? s_read_bias : s_write_bias;
  int64_t at = (int64_t)apu->portClock + c + bias;
  return at > (int64_t)apu->holdTarget;
}

/* ---- the opcode's time: the cost owner (the leaf, spc.c, charges none) ---- */
/* The step an access of the running opcode lands on: the cost table's (spc_cost_access_step; the core's accesses in its order, an access beyond the table on its own
 * ordinal), and with wait states selected the access's own wait accounting (a probe run only with the scaled rule). Out of line and by value: taking the address of
 * spc_read's argument there would cost every access a stack slot. */
__attribute__((noinline, cold)) static void apu_accountAccess(Spc* spc, uint16_t adr, uint8_t cycle) {
  uint8_t cost, ticks, idle, idleTicks;
  apu_cycleCost(spc->apu, &adr, &cost, &ticks);
  apu_cycleCost(spc->apu, NULL, &idle, &idleTicks);
  /* Where the access lands (execution-model row apu_wait_scaled; bsnes smp/memory.cpp:11-35, wait(address) before the access): the cycles before it are the
   * accesses so far at their costs and the idle cycles before its hardware cycle (cycle - its ordinal) at the internal wait state; a write ends its own wait
   * (its last cycle), a $F4-$F7 read samples at the middle of it (wait(address, 1) on both sides). */
  const unsigned start = spc->costAcc + (unsigned)(cycle - (spc->busIdx - 1)) * idle;
  spc->writeOff = (uint16_t)(start + cost - 1);
  spc->readOff = (uint16_t)(start + (cost - 1) / 2);
  spc->costAcc += cost;
  spc->tickAcc += ticks;
  if (cycle < sizeof spc->cycTick) spc->cycTick[cycle] = ticks;
}
uint8_t apu_busAccess(Spc* spc, uint8_t idx, uint16_t adr, int write) {
  (void)write;
  const uint8_t cycle = idx < sizeof(spc_cost_access_step[0]) ? spc_cost_access_step[spc->op][idx] : idx;
  const Apu* apu = spc->apu;
  if (idx == 0) spc->costAcc = spc->tickAcc = 0;   /* the wait-state accounting starts with the opcode's first access */
  if (spc->dry) { if (apu->waitScaled && apu_waitStates(apu)) apu_accountAccess(spc, adr, cycle); }
  else if (__builtin_expect(apu_waitStates(apu), 0)) apu_accountAccess(spc, adr, cycle);
  return cycle;
}
/* The opcode that just ran, with a wait state selected: its cost in SPC cycles, and its timer ticks for the APU. The cycles the core does not make as bus accesses
 * (internal operation, taken-branch cycles) are idle cycles at the internal wait state. */
__attribute__((noinline, cold)) static int apu_waitOpcodeCost(Spc* spc) {
  uint8_t cost, ticks;
  apu_cycleCost(spc->apu, NULL, &cost, &ticks);
  const int idle = spc->cyclesUsed > spc->busIdx ? spc->cyclesUsed - spc->busIdx : 0;
  const unsigned c = spc->costAcc + idle * cost, t = spc->tickAcc + idle * ticks;
  apu_setOpCost(spc->apu, c, t);
  return c > 255 ? 255 : (int)c;
}
/* The cycles the opcode that just ran takes: the cost table's steps for the opcode and its branch outcome, a stopped core's step, or with a wait state selected (or an
 * opcode that ended them) the cost of the accesses it made under them. */
unsigned apu_chargeOpcode(Apu* apu) {
  Spc* spc = apu->spc;
  if (spc->skipped) { spc->cyclesUsed = 0; apu_setOpCost(apu, 0, 0); return SPC_COST_STOPPED; }
  spc->cyclesUsed = (uint8_t)spc_cost_opcode_steps(spc->op, spc->taken);
  if (__builtin_expect(apu_waitStates(apu) || (spc->costAcc && apu->waitScaled), 0)) return (unsigned)apu_waitOpcodeCost(spc);
  return spc->cyclesUsed;
}
/* The leaf's behavior for one opcode, in the variant the caller chose. */
void apu_runLeaf(Apu* apu, bool general) {
  if (general) {
    if (apu_waitStates(apu)) {   /* cycles that make no access are idle cycles at the internal wait state */
      uint8_t cost, ticks;
      apu_cycleCost(apu, NULL, &cost, &ticks);
      memset(apu->spc->cycTick, ticks, sizeof apu->spc->cycTick);
    }
    spc_runOpcodeGeneral(apu->spc);
  } else spc_runOpcodeFast(apu->spc);
}
unsigned apu_stepOpcode(Apu* apu, bool general) {
  apu_runLeaf(apu, general);
  return apu_chargeOpcode(apu);
}
/* The work the cycle loop does at an opcode boundary before it runs the opcode (the per-cycle build; the native build does none): the cost fields of an opcode that ended the
 * wait states end with it, and the opt-in execution log (SNESRECOMP_SPC_EXEC_LOG=lo-hi, SPC cycles). */
void apu_beginOpcode(Apu* apu) {
#if !SNESRECOMP_APU_NATIVE
  if (__builtin_expect(apu->time != NULL, 0)) apu->time->beginOpcode(apu);
  else if (__builtin_expect(apu->pad[1], 0) && apu->waitScaled && !apu_waitStates(apu)) apu_setOpCost(apu, 0, 0);
  { static long long lo = -2, hi = 0;
    if (lo == -2) { const char *e = getenv("SNESRECOMP_SPC_EXEC_LOG"); lo = -1; if (e) sscanf(e, "%lld-%lld", &lo, &hi); }
    if (lo >= 0 && (long long)apu->portClock >= lo && (long long)apu->portClock <= hi)
      fprintf(stderr, "[sx] %04X %llu %02X %02X %02X a=%02X y=%02X\n", apu->spc->pc, (unsigned long long)apu->portClock,
              apu->ram[apu->spc->pc], apu->ram[(uint16_t)(apu->spc->pc + 1)], apu->ram[(uint16_t)(apu->spc->pc + 2)],
              apu->spc->a, apu->spc->y); }
#else
  (void)apu;
#endif
}
/* The byte at `adr` as the core's opcode fetch sees it, without side effects; -1 where a register answers ($F0-$FF) */
int apu_peek(const Apu* apu, uint16_t adr) {
  if (adr >= 0xf0 && adr <= 0xff) return -1;
  if (apu->readSpecial) {
    if (apu->romReadable && adr >= 0xffc0) return bootRom[adr - 0xffc0];
    if (apu->pad[0] & 0x04) return 0x5a;
  }
  return apu->ram[adr];
}
/* The opcode start of the run loops: the leaf and the cost owner (apu_stepOpcode), or the new core's wrapper (Apu.startHook) */
static inline unsigned apu_startOpcode(Apu* apu, bool general) {
  return __builtin_expect(apu->startHook != NULL, 0) ? apu->startHook(apu->startCtx, general) : apu_stepOpcode(apu, general);
}

Apu* apu_init(void) {
  Apu* apu = calloc(1, sizeof(Apu));  /* zero padding: saveload/co-sim hash determinism */
  apu->spc = spc_init(apu);
  memcpy(apu->waitLen, spc_cost_wait_length, sizeof apu->waitLen); memcpy(apu->waitTicks, spc_cost_wait_ticks, sizeof apu->waitTicks);
  apu->dsp = dsp_init(apu->ram);
  apu_clearPortQueue(apu);
  return apu;
}

void apu_free(Apu* apu) {
  spc_free(apu->spc);
  dsp_free(apu->dsp);
  free(apu);
}

/* Which emulator's APU conventions to follow where the two differ
 * (SNESRECOMP_APU_REFERENCE): bsnes (default) starts the SPC's first
 * instruction at power-on and has the two chips meet at port accesses as in
 * sfc/smp; mesen keeps the earlier MesenCE-measured 3-cycle reset and
 * half-cycle port edges. */
bool apu_reference_mesen(void) {
  static int mesen = -1;
  if (mesen < 0) {
    const char *e = getenv("SNESRECOMP_APU_REFERENCE");
    mesen = e && !strcmp(e, "mesen");
  }
  return mesen;
}

/* readSpecial = the reads that are not plain RAM: the IPL ROM window, or TEST bit 2. */
static inline void apu_refreshReadSpecial(Apu* apu) {
  apu->readSpecial = apu->romReadable || (apu->pad[0] & 0x04);
}

/* The reset with the power-on points given: c01 / c2 the timers' prescaler counts (the first pulse comes on step c + 1; 0: on the first step),
 * reset_cycles the cycles before the first opcode. */
static inline void apu_resetWith(Apu* apu, uint8_t c01, uint8_t c2, uint8_t reset_cycles, const ApuExecModel* pm) {
  uint8_t keepRam[sizeof apu->ram], keepDsp[sizeof apu->dsp->ram];
  const bool keep = pm && pm->keep_memories;
  DspClock keepClk;
  if (keep) { memcpy(keepRam, apu->ram, sizeof keepRam); memcpy(keepDsp, apu->dsp->ram, sizeof keepDsp); keepClk = apu->dsp->clk; }
  apu->romReadable = true; // before resetting spc, because it reads reset vector from it
  apu->readSpecial = true;
  spc_reset(apu->spc);
  dsp_reset(apu->dsp);
  memset(apu->ram, 0, sizeof(apu->ram));
  if (keep) {
    memcpy(apu->ram, keepRam, sizeof keepRam); memcpy(apu->dsp->ram, keepDsp, sizeof keepDsp);
    /* bsnes SPC_DSP::soft_reset (dsp/SPC_DSP.cpp:863-881): the registers and the voices' state stay, FLG = $E0 (the caller sets the mirror), and soft_reset_common
     * re-initialises the noise, the echo history position, the every-other-sample flag, the echo offset, the phase and the counter */
    apu->dsp->clk = keepClk;
    DspClock *k = &apu->dsp->clk;
    k->regs[0x6c] = 0xe0; k->noise = 0x4000; k->echoHistPos = 0; k->everyOther = 1; k->echoOff = 0; k->step = 0; k->counter = 0;
  }
  if (pm) {
    if (pm->power_sp) apu->spc->sp = pm->power_sp;
    apu->spc->z = (pm->power_psw & 2) != 0;
    if (pm->power_flg) apu->dsp->ram[0x6c] = pm->power_flg;
  }
  apu->dspAdr = 0;
  apu->cycles = 0;
  memset(apu->inPorts, 0, sizeof(apu->inPorts));
  memset(apu->outPorts, 0, sizeof(apu->outPorts));
  memset(&apu->pub, 0, sizeof(apu->pub));
  for(int i = 0; i < 3; i++) {
    apu->timer[i].cycles = i == 2 ? c2 : c01;
    apu->timer[i].divider = 0;
    apu->timer[i].target = 0;
    apu->timer[i].counter = 0;
    apu->timer[i].enabled = false;
  }
  apu->cpuCyclesLeft = reset_cycles;
  apu->portClock = 0;
  apu->holdActive = false;
  apu->held = false;
  apu->holdTarget = 0;
  memset(apu->timerAhead, 0, sizeof(apu->timerAhead));
  memset(apu->pad, 0, sizeof(apu->pad));
  apu_refreshReadSpecial(apu);
  apu->dspAhead = 0;
  apu_clearPortQueue(apu);
}

void apu_reset(Apu* apu) {
  /* The prescaler's first tick comes timer_phase cycles before the period ends: stage 1 is high for the last half of
   * each 128 (16) cycle period and the tick is its falling edge. bsnes' timeline puts the first pulse at the end of step 127 (2; bsnes v115
   * smp/timing.cpp:48-78, probe p4/tm: the table row apu_timing.c); the FPGA core's counter is one cycle before it (1). See
   * docs/TIMING_REFERENCE.md. The old core's switches; the new core gives the run's model (apu_reset_model). */
  const char *tp = getenv("SNESRECOMP_SPC_TIMER_PHASE");
  int timer_phase = tp ? atoi(tp) : (apu_accessCycles() ? (snes_timing_ref() == SNES_TIMING_REF_FPGA ? 1 : 2) : 0);
  /* Access-exact timing: bsnes runs the IPL's first instruction from cycle 0
   * (its $F4 poll then starts on cycle 2404); MesenCE has it land on cycle
   * 2407, which a 3-cycle reset gives this core. */
  const uint8_t reset_cycles = apu_accessCycles() ? (apu_reference_mesen() ? 3 : 0) : 7;
  apu_resetWith(apu, (uint8_t)(timer_phase ? 128 - timer_phase : 0), (uint8_t)(timer_phase ? 16 - timer_phase : 0), reset_cycles, NULL);
}

void apu_reset_model(Apu* apu, const ApuExecModel* m) {
  apu_resetWith(apu, (uint8_t)(m->timer01_first - 1), (uint8_t)(m->timer2_first - 1), m->reset_cycles, m);
  apu->f1Drain = m->f1_drain != 0;
  apu->timer2Quirk = m->timer2_quirk != 0;
  apu->dspLead = m->dsp_lead != 0;
  apu->waitScaled = m->wait_scaled != 0;
  apu->dspRamSync = m->dsp_ram_sync != 0;
  apu->portWriteAhead = m->port_write_ahead != 0;
  apu_echoUpdate(apu);
  apu->dsp->echoCast16 = m->echo_int16 != 0;
}

void apu_clearPortQueue(Apu* apu) {
  apu->portQHead = apu->portQTail = 0;
  apu->portGuestAnchor = 0;
  apu->portTargetAnchor = 0;
  apu->portLastGuest = 0;
  apu->portLastTarget = 0;
  apu->portTimeValid = false;
}

void apu_writePortNow(Apu* apu, uint8_t port, uint8_t val) {
  port &= 3;
  apu->inPorts[port] = val;
  audio_trace_on_cpu_port_apply(port, val);
}

static void apu_applyPortWrite(Apu* apu, const ApuPortWrite *w) {
  apu_writePortNow(apu, w->port, w->val);
}

uint32_t apu_portQueueDepth(const Apu* apu) {
  return apu->portQTail - apu->portQHead;
}

bool apu_schedulePortWrite(Apu* apu, uint8_t port, uint8_t val,
                           uint64_t guest_cycle) {
  if (apu_portQueueDepth(apu) >= APU_PORT_QUEUE_LEN)
    return false;

  /* Establish a correspondence between guest time and wherever the
   * callback-driven SPC is now. If the callback later runs ahead, rebase at
   * the new current point; future guest deltas are still preserved. */
  if (!apu->portTimeValid || guest_cycle < apu->portLastGuest) {
    apu->portGuestAnchor = guest_cycle;
    apu->portTargetAnchor = apu->portClock;
    apu->portTimeValid = true;
  }

  uint64_t target = apu->portTargetAnchor +
                    (guest_cycle - apu->portGuestAnchor);
  if (target < apu->portClock) {
    /* The SPC ran past the write's time inside an opcode that touched no port
     * (access-exact timing holds the others), so nothing saw the port in
     * between: apply it now and keep the mapping. Only a real lead (callback
     * audio) moves the mapping. */
    if (!apu_accessCycles() || apu->portClock - target > 64u) {
      apu->portGuestAnchor = guest_cycle;
      apu->portTargetAnchor = apu->portClock;
    }
    target = apu->portClock;
  }
  if (target < apu->portLastTarget)
    target = apu->portLastTarget;

  ApuPortWrite *w = &apu->portQueue[apu->portQTail & (APU_PORT_QUEUE_LEN - 1)];
  w->target_cycle = target;
  w->port = (uint8_t)(port & 3);
  w->val = val;
  apu->portQTail++;
  apu->portLastGuest = guest_cycle;
  apu->portLastTarget = target;
  return true;
}

/* Apply all CPU bus events due before this SPC cycle executes. */
void apu_drainPortQueue(Apu* apu) {
  while (apu->portQHead != apu->portQTail) {
    ApuPortWrite *w = &apu->portQueue[apu->portQHead & (APU_PORT_QUEUE_LEN - 1)];
    if (w->target_cycle > apu->portClock)
      break;
    apu_applyPortWrite(apu, w);
    apu->portQHead++;
  }
}

/* A port read on cycle `cycle` of the running opcode sees the CPU writes due
 * by then. Writes are queued in time order, so taking them early is safe:
 * every later access of this opcode is later still. */
static void apu_drainPortQueueTo(Apu* apu, uint64_t clock) {
  while (apu->portQHead != apu->portQTail) {
    ApuPortWrite *w = &apu->portQueue[apu->portQHead & (APU_PORT_QUEUE_LEN - 1)];
    if (w->target_cycle > clock)
      break;
    apu_applyPortWrite(apu, w);
    apu->portQHead++;
  }
}

bool apu_runUntilPortQueueEmpty(Apu* apu, uint32_t max_cycles) {
  while (apu->portQHead != apu->portQTail) {
    if (!max_cycles) return false;
    const ApuPortWrite *write =
        &apu->portQueue[apu->portQHead & (APU_PORT_QUEUE_LEN - 1u)];
    uint64_t distance = write->target_cycle > apu->portClock
        ? write->target_cycle - apu->portClock : 0;
    uint32_t span = distance >= max_cycles ? max_cycles : (uint32_t)distance + 1u;
    apu_runCycles(apu, span);
    max_cycles -= span;
  }
  return true;
}

bool apu_runToGuestCycle(Apu* apu, uint64_t guest_cycle,
                         uint32_t max_cycles) {
  if (!apu->portTimeValid || guest_cycle < apu->portGuestAnchor)
    return true;

  uint64_t target = apu->portTargetAnchor +
                    (guest_cycle - apu->portGuestAnchor);
  if (target < apu->portLastTarget)
    target = apu->portLastTarget;

  apu->held = false;
  apu->holdActive = apu_accessCycles() != 0;
  apu->holdTarget = target;
  for (;;) {
    if (apu->held) break;
    /* Bus writes at the boundary precede that cycle's SPC work. Drain them
     * directly without advancing the SPC beyond the requested clock. */
    apu_drainPortQueue(apu);
    if (apu->portClock >= target)
      break;
    if (!max_cycles) { apu->holdActive = false; return false; }
    uint64_t distance = target - apu->portClock;
    uint32_t span = distance > max_cycles ? max_cycles : (uint32_t)distance;
    apu_runCycles(apu, span);
    max_cycles -= span;
  }
  apu->holdActive = false;
  apu->held = false;
  return true;
}

bool apu_enqueuePortWriteAt(Apu* apu, uint8_t port, uint8_t val, uint64_t target) {
  if (apu_portQueueDepth(apu) >= APU_PORT_QUEUE_LEN)
    return false;
  /* Late only past opcodes that touch no port (the others are held). */
  if (target < apu->portClock) target = apu->portClock;
  /* Keep the queue in time order: a word write arrives high byte first but
   * lands low byte first. */
  uint32_t i = apu->portQTail;
  while (i != apu->portQHead &&
         apu->portQueue[(i - 1) & (APU_PORT_QUEUE_LEN - 1)].target_cycle > target) {
    apu->portQueue[i & (APU_PORT_QUEUE_LEN - 1)] = apu->portQueue[(i - 1) & (APU_PORT_QUEUE_LEN - 1)];
    i--;
  }
  ApuPortWrite *w = &apu->portQueue[i & (APU_PORT_QUEUE_LEN - 1)];
  w->target_cycle = target;
  w->port = (uint8_t)(port & 3);
  w->val = val;
  apu->portQTail++;
  if (target > apu->portLastTarget) apu->portLastTarget = target;
  return true;
}

bool apu_runThroughCycle(Apu* apu, uint64_t last, uint32_t max_cycles) {
  apu_accessCycles();
  apu->held = false;
  apu->holdActive = true;
  apu->holdTarget = last;
  bool done = true;
  while (apu->portClock <= last && !apu->held) {
    if (!max_cycles) { done = false; break; }
    uint64_t distance = last + 1 - apu->portClock;
    uint32_t span = distance > max_cycles ? max_cycles : (uint32_t)distance;
    apu_runCycles(apu, span);
    max_cycles -= span;
  }
  apu->holdActive = false;
  apu->held = false;
  return done;
}

int apu_access_cycles_on(void) { return apu_accessCycles(); }

/* A write by the SPC700 to $F4+port at its own cycle: announce it, and end a stop-on-change run on a changed value. */
static void apu_pubNote(Apu* apu, unsigned port, uint8_t val) {
  ApuPortPub *p = &apu->pub;
  const uint32_t i = p->count[port]++ % APU_PUB_DEPTH;
  p->cycle[port][i] = apu->portClock + apu_writeOff(apu);
  p->value[port][i] = val;
  const bool changed = val != apu->outPorts[port];
  p->last[port] = val;
  if (changed && ((p->stopMask >> port) & 1u)) {
    p->stopped = true;
#if SNESRECOMP_APU_NATIVE
    apu->runLeft = 0;
#else
    apu->held = true;
#endif
  }
}

bool apu_pub_valid(const Apu* apu, unsigned port) {
  return apu->pub.last[port & 3] == apu->outPorts[port & 3];
}

uint64_t apu_pub_known_through(const Apu* apu) {
  return apu->portClock ? apu->portClock - 1u : 0;
}

bool apu_pub_base(const Apu* apu, unsigned port, uint64_t lo, uint64_t hi, uint8_t *value) {
  port &= 3;
  const ApuPortPub *p = &apu->pub;
  if (!apu_pub_valid(apu, port) || hi < lo) return false;
  const uint32_t n = p->count[port] < APU_PUB_DEPTH ? p->count[port] : APU_PUB_DEPTH;
  /* Newest first: the value shown at `hi` is the newest entry at or before it. */
  bool have = false;
  uint8_t v = 0;
  for (uint32_t k = 0; k < n; k++) {
    const uint32_t i = (p->count[port] - 1u - k) % APU_PUB_DEPTH;
    const uint64_t c = p->cycle[port][i];
    if (c > hi) continue;
    if (c > lo) return false;          /* a write inside the window */
    v = p->value[port][i];
    have = true;
    break;
  }
  if (!have) {
    if (p->count[port] != 0) return false;   /* every retained write is later than hi, or older ones were dropped */
    v = apu->outPorts[port];
  }
  *value = v;
  return true;
}

bool apu_pub_next_change(const Apu* apu, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t *cycle) {
  const ApuPortPub *p = &apu->pub;
  bool found = false;
  for (unsigned port = 0; port < 4; port++) {
    if (!((mask >> port) & 1u)) continue;
    const uint32_t n = p->count[port] < APU_PUB_DEPTH ? p->count[port] : APU_PUB_DEPTH;
    for (uint32_t k = 0; k < n; k++) {   /* oldest first of the retained ones */
      const uint32_t i = (p->count[port] - n + k) % APU_PUB_DEPTH;
      const uint64_t c = p->cycle[port][i];
      if (c <= after || p->value[port][i] == base[port]) continue;
      if (!found || c < *cycle) *cycle = c;
      found = true;
      break;
    }
  }
  return found;
}

bool apu_runThroughCycleStop(Apu* apu, uint64_t last, uint32_t max_cycles, uint8_t stop_mask, bool *changed) {
  apu_accessCycles();
  apu->held = false;
  apu->holdActive = true;
  apu->holdTarget = last;
  apu->pub.stopMask = stop_mask;
  apu->pub.stopped = false;
  bool done = true;
  while (apu->portClock <= last && !apu->held && !apu->pub.stopped) {
    if (!max_cycles) { done = false; break; }
    uint64_t distance = last + 1 - apu->portClock;
    uint32_t span = distance > max_cycles ? max_cycles : (uint32_t)distance;
    apu_runCycles(apu, span);
    max_cycles -= span;
  }
  if (changed) *changed = apu->pub.stopped;
  apu->pub.stopMask = 0;
  apu->pub.stopped = false;
  apu->holdActive = false;
  apu->held = false;
  return done;
}

bool apu_waitForTransferReady(Apu* apu, uint8_t request_port,
                              uint8_t request_value, uint32_t max_cycles) {
  for (;;) {
    if (apu->outPorts[0] == 0xaa && apu->outPorts[1] == 0xbb)
      return true;
    if (apu->inPorts[request_port & 3] != request_value)
      apu_writePortNow(apu, request_port, request_value);
    if (max_cycles-- == 0)
      return false;
    apu_cycle(apu);
  }
}

bool apu_finishHleTransfer(Apu* apu, uint16_t final_pc,
                           uint32_t max_cycles) {
  apu_writePortNow(apu, 2, (uint8_t)final_pc);
  apu_writePortNow(apu, 3, (uint8_t)(final_pc >> 8));
  apu_writePortNow(apu, 1, 0);
  apu_writePortNow(apu, 0, 0xcc);
  for (;;) {
    if (apu->outPorts[0] == 0xcc) {
      memset(apu->inPorts, 0, 4);
      return true;
    }
    if (max_cycles-- == 0)
      return false;
    apu_cycle(apu);
  }
}

void apu_port_sched_save(const Apu *apu, ApuPortSched *out) {
  if (!apu || !out) return;
  memcpy(out->queue, apu->portQueue, sizeof(out->queue));
  out->qHead = apu->portQHead;
  out->qTail = apu->portQTail;
  out->clock = apu->portClock;
  out->guestAnchor = apu->portGuestAnchor;
  out->targetAnchor = apu->portTargetAnchor;
  out->lastGuest = apu->portLastGuest;
  out->lastTarget = apu->portLastTarget;
  out->timeValid = apu->portTimeValid;
}

void apu_port_sched_restore(Apu *apu, const ApuPortSched *in) {
  if (!apu || !in) return;
  memcpy(apu->portQueue, in->queue, sizeof(in->queue));
  apu->portQHead = in->qHead;
  apu->portQTail = in->qTail;
  apu->portClock = in->clock;
  apu->portGuestAnchor = in->guestAnchor;
  apu->portTargetAnchor = in->targetAnchor;
  apu->portLastGuest = in->lastGuest;
  apu->portLastTarget = in->lastTarget;
  apu->portTimeValid = in->timeValid;
}

void apu_saveload(Apu *apu, SaveLoadInfo *sli) {
  sli->func(sli, apu->ram, offsetof(Apu, pad) + 6 - offsetof(Apu, ram));
  sli->func(sli, apu->timerAhead, sizeof(apu->timerAhead));
  sli->func(sli, &apu->dspAhead, sizeof(apu->dspAhead));
  dsp_saveload(apu->dsp, sli);
  spc_saveload(apu->spc, sli);
  apu_echoUpdate(apu);
  apu->readSpecial = apu->romReadable || (apu->pad[0] & 0x04);  /* apu_refreshReadSpecial, after a load; harmless on a save */
}

#if SNESRECOMP_SPC_DIAGNOSTICS || SNESRECOMP_TRACE
extern uint64_t g_spc_pc_histogram[0x10000];
#else
extern uint64_t g_spc_pc_histogram[1];
#endif
extern int g_spc_pc_max_seen;

/* The variant of the SPC core to run (spc.h): the general one when TEST is not at its power-on value. The run loops choose
 * once per entry and again after an opcode reports that TEST left (fast loop) or returned to (general loop) its default. */
#ifdef SNESRECOMP_SPC_BUS_LOG
extern int g_spc_forceGeneral;  /* test seam (tests/spc): the general variant whatever TEST holds */
#define APU_GENERAL(apu) ((apu)->pad[0] != 0 || g_spc_forceGeneral)
#else
#define APU_GENERAL(apu) ((apu)->pad[0] != 0)
#endif

/* A write to TEST ($F0) from inside the fast loop: pull the loop's end condition to now so the loop ends after this opcode
 * (and, per-cycle, this cycle); the outer loop restores the real budget and chooses the variant again. Cold. */
static void apu_leaveFastLoop(Apu* apu) {
  apu->leaveFast = true;
#if SNESRECOMP_APU_NATIVE
  apu->runSaved = apu->runLeft;
  apu->runLeft = 0;
#else
  apu->held = true;
#endif
}

/* One APU cycle with the opcode variant fixed by the caller (a constant after inlining). The general variant returns true
 * when TEST is back at its default after the opcode that has just started, so the loop chooses again; the fast one never
 * does (a TEST write ends its loop through apu_leaveFastLoop). The cycle itself is complete either way. */
static inline __attribute__((always_inline)) bool apu_cycle_impl(Apu* apu, const bool general) {
  bool reselect = false;
  apu_drainPortQueue(apu);
  if(apu->cpuCyclesLeft == 0) {
    if (apu_holdOpcode(apu)) { apu->held = true; return false; }
    apu_beginOpcode(apu);
    /* Sample PC right BEFORE running the opcode â€” so PC reflects the
     * instruction we're about to execute, not the post-opcode PC. */
#if SNESRECOMP_SPC_DIAGNOSTICS
    g_spc_pc_histogram[apu->spc->pc]++;
    if (apu->spc->pc > g_spc_pc_max_seen) g_spc_pc_max_seen = apu->spc->pc;
#endif
    apu->cpuCyclesLeft = (uint8_t)apu_startOpcode(apu, general);
    if (general) reselect = !APU_GENERAL(apu);
  }
  apu->cpuCyclesLeft--;

  if (dsp_perClock()) {
    if (apu->dspAhead) apu->dspAhead--;
    else dsp_clock(apu->dsp);
  } else if((apu->cycles & 0x1f) == 0) {
    // every 32 cycles
    uint8_t endx = apu->dsp->ram[0x7c];
    dsp_cycle(apu->dsp);
    if (apu_dspLog() && (apu->dsp->ram[0x7c] & ~endx))
      fprintf(stderr, "[pl] SX %02X %llu 7C\n", apu->dsp->ram[0x7c] & ~endx, (unsigned long long)apu->portClock);
  }

  // handle timers
  const uint32_t ticks = (apu->pad[0] || (apu->waitScaled && apu->pad[1])) ? apu_opTicks(apu, 1) : 1;
  for(int i = 0; i < 3; i++) {
    if (!ticks) continue;
    if (apu->timerAhead[i]) { apu->timerAhead[i]--; continue; }
    apu_timerStep(apu, i);
  }

  apu->cycles++;
  apu->portClock++;
  return reselect;
}

void apu_cycle(Apu* apu) {
  if (APU_GENERAL(apu)) apu_cycle_impl(apu, true);
  else apu_cycle_impl(apu, false);
}

#if SNESRECOMP_APU_NATIVE
#include "apu_native.inc"
#endif

void apu_runCycles(Apu* apu, uint32_t clocks) {
#if SNESRECOMP_APU_NATIVE
  apu_runCycles_native(apu, clocks);
#else
  while (clocks && !apu->held) {
    if (APU_GENERAL(apu)) {
      while (clocks && !apu->held) { clocks--; if (apu_cycle_impl(apu, true)) break; }
    } else {
      /* The fast loop's only end conditions are the budget and held; a TEST write sets held (apu_leaveFastLoop). */
      apu->inFastLoop = true;
      while (clocks && !apu->held) { clocks--; apu_cycle_impl(apu, false); }
      apu->inFastLoop = false;
      if (apu->leaveFast) { apu->leaveFast = false; apu->held = false; }
    }
  }
#endif
}

const char *apu_time_implementation(void) {
  return SNESRECOMP_APU_NATIVE ? "NATIVE" : "LLE";
}

uint8_t apu_cpuRead(Apu* apu, uint16_t adr) {
  switch(adr) {
    case 0xf0:
    case 0xf1:
    case 0xfa:
    case 0xfb:
    case 0xfc: {
      return 0;
    }
    case 0xf2: {
      return apu->dspAdr;
    }
    case 0xf3: {
      if (!apu->spc->dry) apu_dspTo(apu, apu_writeOff(apu));
      uint8_t v = dsp_read(apu->dsp, apu->dspAdr & 0x7f);
      if (apu_dspLog() && !apu->spc->dry)
        fprintf(stderr, "[pl] SD %02X %llu %02X\n", v,
                (unsigned long long)(apu->portClock + apu->spc->accessCycle), apu->dspAdr);
      return v;
    }
    case 0xf4:
    case 0xf5:
    case 0xf6:
    case 0xf7: {
      if (apu_accessCycles() && apu_readOff(apu)) {
        int64_t at = (int64_t)apu->portClock + apu_readOff(apu) + s_read_bias;
        if (at > (int64_t)apu->portClock) apu_drainPortQueueTo(apu, (uint64_t)at);
      }
      uint8_t v = apu->inPorts[adr - 0xf4];
      apu_portLog(apu, 'R', v, adr - 0xf4u);
      audio_trace_on_spc_port_read((uint8_t)(adr - 0xf4), v);
#if defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE
      if (getenv("SNESRECOMP_SPC_PORT_TRACE")) {
        static unsigned long n;
        if (n++ < 2000000)
          fprintf(stderr, "[spcport] pc=%04X port=%d val=%02X clock=%llu q=%u\n",
                  apu->spc->pc, adr - 0xf4, v,
                  (unsigned long long)apu->portClock,
                  (unsigned)(apu->portQTail - apu->portQHead));
      }
#endif
      return v;
    }
    case 0xf8:
    case 0xf9: {
      return apu->inPorts[adr - 0xf4];
    }
    case 0xfd:
    case 0xfe:
    case 0xff: {
      apu_timersTo(apu, apu->spc->accessCycle);
      uint8_t ret = apu->timer[adr - 0xfd].counter;
      apu->timer[adr - 0xfd].counter = 0;
      return ret;
    }
  }
  if(__builtin_expect(apu->readSpecial, 0)) {
    if(apu->romReadable && adr >= 0xffc0) {
      return bootRom[adr - 0xffc0];
    }
    if(apu->pad[0] & 0x04) return 0x5a;  /* TEST bit 2 (the power-on value has it clear, as pad[0] holds TEST xor $0A): RAM reads return $5A */
  }
  if (APU_ECHO_HIT(apu, adr)) apu_dspSync(apu);
  return apu->ram[adr];
}

/* The cost, in SPC cycles, and the timer ticks of one bus cycle at `adr` (NULL: an idle cycle) with the wait
 * states of TEST: external RAM uses bits 4-5, the I/O registers $F0-$FF, the IPL ROM and idle cycles bits 6-7.
 * Waits {0,1,2,3} stretch a cycle to {1,2,5,10} SPC cycles and give the timers {1,2,4,8}. */
void apu_cycleCost(const Apu* apu, const uint16_t* adr, uint8_t* cost, uint8_t* ticks) {
  const uint8_t* costs = apu->waitLen, *tick = apu->waitTicks;   /* the cost table's wait-state steps (spc_cost.h, or the engine's apu.events rows) */
  const uint8_t t = apu_test(apu);
  unsigned w = (t >> 4) & 3;  /* external */
  if(!adr || (*adr & 0xfff0) == 0x00f0 || (*adr >= 0xffc0 && apu->romReadable)) w = (t >> 6) & 3;
  *cost = costs[w];
  *ticks = tick[w];
}

/* Diagnostic counters: track SPC writes to specific addresses so we
 * can see whether the engine is touching outPorts at all. */
#if SNESRECOMP_SPC_DIAGNOSTICS || SNESRECOMP_TRACE
uint64_t g_spc_write_counts[0x100] = {0};

/* SPC PC histogram. Sampled once per apu_cycle that starts a new
 * opcode. Lets us answer "which PCs does the SPC spend time in?" */
uint64_t g_spc_pc_histogram[0x10000] = {0};
int g_spc_pc_max_seen = 0;
/* Per-value count for outPorts $F4-$F7. Index = (port_idx * 256) + val. */
uint64_t g_spc_outport_value_counts[4 * 256] = {0};
/* Last 32 outPort writes as a ring buffer: [adr, val] pairs. */
typedef struct { uint8_t adr; uint8_t val; } SpcWriteRec;
SpcWriteRec g_spc_recent_outport_writes[32];
int g_spc_recent_outport_idx = 0;
#else
uint64_t g_spc_write_counts[1] = {0};
uint64_t g_spc_pc_histogram[1] = {0};
int g_spc_pc_max_seen = 0;
uint64_t g_spc_outport_value_counts[1] = {0};
typedef struct { uint8_t adr; uint8_t val; } SpcWriteRec;
SpcWriteRec g_spc_recent_outport_writes[1];
int g_spc_recent_outport_idx = 0;
#endif

void apu_cpuWrite(Apu* apu, uint16_t adr, uint8_t val) {
#if SNESRECOMP_SPC_DIAGNOSTICS
  if (adr < 0x100) g_spc_write_counts[adr]++;
  if (adr >= 0xF4 && adr <= 0xF7) {
    int port = adr - 0xF4;
    g_spc_outport_value_counts[port * 256 + val]++;
    int i = g_spc_recent_outport_idx++ & 31;
    g_spc_recent_outport_writes[i].adr = (uint8_t)adr;
    g_spc_recent_outport_writes[i].val = val;
  }
#endif
  switch(adr) {
    case 0xf0: {
      /* TEST: writes count only while the direct page is page 0 (P clear). Halting the timers or clearing the
       * timer enable pulls each stage-1 line low: a line that was high gives its falling-edge pulse. */
      if(apu->spc->p) break;
      apu_timersTo(apu, apu->spc->accessCycle);
      if (__builtin_expect(apu->inFastLoop, 0)) apu_leaveFastLoop(apu);
      const bool was = apu_timerGate(apu);
      const bool waited = apu_waitSelected(apu);
      apu->pad[0] = (uint8_t)(val ^ APU_TEST_POWER);
      /* An opcode that selects wait states in the middle of its run: its bus cycles so far, this write's own included, were taken at the
       * old state (one SPC cycle and one timer tick each: bsnes smp/memory.cpp:30-35 wait(address) precedes the access) and were not accounted. */
      apu_refreshReadSpecial(apu);
      if (__builtin_expect(apu->time != NULL, 0)) apu->time->testWritten(apu, waited);   /* the new core's accounting (core_apu.c) */
      else {
        if(apu->waitScaled && !waited && apu_waitSelected(apu)) {
          Spc* spc = apu->spc;
          uint8_t cost, ticks;
          apu_cycleCost(apu, NULL, &cost, &ticks);
          memset(spc->cycTick, ticks, sizeof spc->cycTick);
          for(unsigned c = 0; c < spc->busIdx && c < sizeof spc->cycTick; c++) spc->cycTick[c] = 1;
          spc->costAcc = spc->tickAcc = spc->busIdx;
        }
        if(!apu_waitSelected(apu)) apu_setOpCost(apu, 0, 0);  /* the 1:1 default: the running opcode's cost fields are cleared here */
      }
      if(was && !apu_timerGate(apu))
        for(int i = 0; i < 3; i++)
          if(apu->timer[i].cycles < (i == 2 ? 8 : 64)) apu_timerPulse(apu, i);
      break;
    }
    case 0xf1: {
      apu_timersTo(apu, apu->spc->accessCycle);
      for(int i = 0; i < 3; i++) {
        const bool edge = !apu->timer[i].enabled && (val & (1 << i));
        if(i == 2 && apu->timer2Quirk ? !edge : edge) {   /* bsnes v115 smp/io.cpp:96-111: timer 2 resets on every write that is not the edge (the execution model's rule) */
          apu->timer[i].divider = 0;
          apu->timer[i].counter = 0;
        }
        apu->timer[i].enabled = val & (1 << i);
      }
      if ((val & 0x30) && apu->f1Drain && apu_accessCycles() && apu_writeOff(apu) && !apu->spc->dry)
        apu_drainPortQueueTo(apu, apu->portClock + apu_writeOff(apu));   /* the CPU writes landed by this write (the execution model's rule) */
      if(val & 0x10) {
        apu->inPorts[0] = 0;
        apu->inPorts[1] = 0;
      }
      if(val & 0x20) {
        apu->inPorts[2] = 0;
        apu->inPorts[3] = 0;
      }
      apu->romReadable = val & 0x80;
      apu_refreshReadSpecial(apu);
      break;
    }
    case 0xf2: {
      apu->dspAdr = val;
      break;
    }
    case 0xf3: {
      if (apu_dspLog())
        fprintf(stderr, "[pl] SE %02X %llu %02X\n", val,
                (unsigned long long)(apu->portClock + apu->spc->accessCycle), apu->dspAdr);
      apu_dspTo(apu, apu_writeOff(apu));
      if(apu->dspAdr < 0x80) { dsp_write(apu->dsp, apu->dspAdr, val); if (apu->dspRamSync && ((apu->dspAdr & 0x7f) == 0x6d || (apu->dspAdr & 0x7f) == 0x7d)) apu_echoUpdate(apu); }
      break;
    }
    case 0xf4:
    case 0xf5:
    case 0xf6:
    case 0xf7: {
      apu_portLog(apu, 'W', val, adr - 0xf4u);
      audio_trace_on_spc_port_write((uint8_t)(adr - 0xf4), val);
      apu_pubNote(apu, adr - 0xf4u, val);
      apu->outPorts[adr - 0xf4] = val;
      break;
    }
    case 0xf8:
    case 0xf9: {
      apu->inPorts[adr - 0xf4] = val;
      break;
    }
    case 0xfa:
    case 0xfb:
    case 0xfc: {
      apu_timersTo(apu, apu->spc->accessCycle);
      apu->timer[adr - 0xfa].target = val;
      break;
    }
  }
#if defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE
  if ((adr >= 0x0200 && adr < 0x02c0) || (adr >= 0x3900 && adr < 0x3c00)) {
    if (getenv("SNESRECOMP_RAMWRITE_TRACE")) {
      static unsigned long n;
      if (n++ < 4000000)
        fprintf(stderr, "[ramw] pc=%04X adr=%04X val=%02X\n", apu->spc->pc, adr, val);
    }
  }
#endif
  if (APU_ECHO_HIT(apu, adr)) apu_dspSync(apu);
  /* TEST bit 1 write enable (set at power-on), bit 2 RAM disable: pad[0] holds TEST xor $0A, so both clear = enabled. */
  if(!(apu->pad[0] & 0x06)) apu->ram[adr] = val;
}
