#ifndef APU_H
#define APU_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct Apu Apu;

#include "snes.h"
#include "spc.h"
#include "dsp.h"

typedef struct Timer {
  uint8_t cycles;
  uint8_t divider;
  uint8_t target;
  uint8_t counter;
  bool enabled;
} Timer;

/* CPU->APU bus events are timestamped in guest APU cycles. The audio callback
 * may execute the SPC ahead of or behind the CPU thread, but it must not turn
 * two writes from different emulated frames into back-to-back host mutations.
 * A power-of-two queue preserves global CPU bus order. If it ever fills, the
 * caller advances the SPC until space exists; no event is overwritten or
 * force-applied before its guest timestamp. */
#define APU_PORT_QUEUE_LEN 1024u

typedef struct ApuPortWrite {
  uint64_t target_cycle; /* apply when portClock reaches this APU cycle */
  uint8_t port;          /* 0-3 */
  uint8_t val;
} ApuPortWrite;

/* The SPC700's writes to its CPU-facing ports ($F4-$F7, the S-CPU's $2140-$2143) announce themselves: each write is an entry
 * (port, value, SPC cycle of the write) in a short per-port ring, so the S-CPU side can ask "what did port p show at cycle c",
 * "is it quiet over a window" and "run the SPC forward to the next change" instead of polling (designs/LATER.md, two-way queue).
 * Host state, not serialized: a state load or HLE port reset leaves `last` stale and the readers see that (apu_pub_valid). */
#define APU_PUB_DEPTH 8u
typedef struct ApuPortPub {
  uint64_t cycle[4][APU_PUB_DEPTH];
  uint8_t value[4][APU_PUB_DEPTH];
  uint32_t count[4];   /* writes announced so far, per port */
  uint8_t last[4];     /* the value after the latest entry */
  uint8_t stopMask;    /* ports whose value-changing write ends a run (apu_runThroughCycleStop) */
  bool stopped;
} ApuPortPub;

struct Apu {
  Spc* spc;
  Dsp* dsp;
  uint8_t ram[0x10000];
  bool romReadable;
  uint8_t dspAdr;
  uint32_t cycles;
  uint8_t inPorts[6]; // includes 2 bytes of ram
  uint8_t outPorts[4];
  Timer timer[3];
  uint8_t cpuCyclesLeft;
  /* pad[0]: the TEST register ($F0) xor its power-on value $0A (so zero, which an older savestate or a calloc
   * carries, is the power-on state): timer halt/enable, RAM write/read disable, external (bits 4-5) and internal
   * (bits 6-7) wait states. pad[1..3]: when a wait state is selected, the running opcode's cost in SPC cycles,
   * the timer ticks it gives and how many of its cycles have run; all zero otherwise. */
  uint8_t pad[6];
  /* Derived (not saved; apu_refreshReadSpecial): the IPL ROM is readable or TEST bit 2 makes RAM read $5A. The read
   * path tests this one byte and takes the slow cases out of line. */
  bool readSpecial;
  /* Run-loop state (host scratch, not saved): the fast SPC loop is running (inFastLoop); a TEST write inside it set
   * leaveFast and pulled the loop's end condition to now (native: runLeft clamped to 0 with the real budget in runSaved,
   * per-cycle loop: held set); the outer loop clears them and selects the variant again. runLeft is the native loop's
   * remaining clocks. */
  bool inFastLoop;
  bool leaveFast;
  uint32_t runLeft;
  uint32_t runSaved;
  /* Port event state stays after the main [ram,pad+6) region. Canonical
   * timer/DSP advance debt is serialized separately. Callback lead is host state, so the
   * queue and its mapping are deliberately reset rather than serialized. */
  ApuPortWrite portQueue[APU_PORT_QUEUE_LEN];
  uint32_t portQHead;
  uint32_t portQTail;
  uint64_t portClock;        /* APU cycles executed since reset */
  uint64_t portGuestAnchor;  /* guest-cycle origin for current mapping */
  uint64_t portTargetAnchor; /* matching portClock origin */
  uint64_t portLastGuest;
  uint64_t portLastTarget;
  bool portTimeValid;
  /* Access-exact port timing (SNESRECOMP_SPC_ACCESS_CYCLES, default on).
   * The SPC core runs an opcode at its first clock; a CPU sync to holdTarget
   * leaves an opcode unstarted when one of its $F4-$F7 accesses falls after
   * that clock, and a port read first takes the CPU writes due by its own
   * cycle. Host state, not serialized. */
  bool holdActive;
  bool held;
  uint64_t holdTarget;
  /* The $F1 port clear first takes the CPU writes due by the $F1 write's own cycle (ApuExecModel.f1_drain; configuration, not
   * serialized; 0 in the old runner: the clear sees the writes drained at the opcode's start). */
  bool f1Drain;
  bool timer2Quirk;   /* ApuExecModel.timer2_quirk (configuration, not state; 0 in the old runner) */
  uint8_t waitScaled; /* ApuExecModel.wait_scaled (configuration, not state; 0 in the old runner) */
  uint8_t portWriteAhead; /* ApuExecModel.port_write_ahead: an opcode whose only port accesses after the catch-up target are writes starts (configuration, not state; 0 in the old runner) */
  uint8_t dspRamSync; /* ApuExecModel.dsp_ram_sync: the S-DSP runs to an SPC access's cycle before an access to its echo buffer span (configuration, not state; 0 in the old runner) */
  uint16_t echoLo, echoLen;   /* that span (derived from the DSP registers by apu_echoUpdate; echoLen 0: none) */
  uint8_t dspLead;    /* ApuExecModel.dsp_lead: DSP clocks of the access's own cycle run before a $F3 access (configuration, not state; 0 in the old runner) */
  /* Cycles each timer has already been advanced past portClock, by a timer
   * access on its own cycle inside the running opcode (apu.c). */
  uint8_t timerAhead[3];
  /* The same for the per-clock S-DSP (dsp_clock.c), stepped to a $F3 access's cycle. */
  uint8_t dspAhead;
  ApuPortPub pub;
  /* The cost table's wait-state steps (apu_cycleCost): SPC cycles and timer ticks of a bus step by wait state; set by apu_init from spc_cost.h, by the wrapper from the engine's apu.events rows. Configuration, not state. */
  uint8_t waitLen[4], waitTicks[4];
  /* The opcode start of the run loops: NULL, the leaf then the cost owner; else the wrapper's (core_apu.c), which gives the opcode's cycles. Host state. */
  unsigned (*startHook)(void *ctx, bool general);
  void *startCtx;
  /* The new core's time (core_apu.c, SNESRECOMP_NEW_CORE): NULL in the old core, whose timing path is the leaf's own (apu.c). Host state. */
  const struct ApuTimeOps *time;
};

/*
 * CPU->APU port-write scheduler state, for rollback snapshots.
 *
 * apu_saveload deliberately stops at `pad` and leaves this out: for an
 * ordinary savestate the queue is host lead that is better reset than
 * restored. Rollback cannot accept that. The queue schedules guest-visible
 * port writes against `portClock`, a monotonic APU-cycle count that a
 * snapshot load does not rewind — so after a rewind the mapping from guest
 * cycles to APU cycles no longer matches the SPC/DSP state the snapshot put
 * back. Two peers rewinding at different ticks then drift apart in APU
 * handshake timing, which is a desync with no visible cause. Rollback
 * snapshots carry this alongside the guest blob.
 */
typedef struct ApuPortSched {
  ApuPortWrite queue[APU_PORT_QUEUE_LEN];
  uint32_t qHead;
  uint32_t qTail;
  uint64_t clock;
  uint64_t guestAnchor;
  uint64_t targetAnchor;
  uint64_t lastGuest;
  uint64_t lastTarget;
  bool     timeValid;
} ApuPortSched;

void apu_port_sched_save(const Apu *apu, ApuPortSched *out);
void apu_port_sched_restore(Apu *apu, const ApuPortSched *in);

Apu* apu_init();
void apu_free(Apu* apu);
/* The old core's reset: the power-on points from its switches (SNESRECOMP_TIMING_REF, SNESRECOMP_APU_REFERENCE, SNESRECOMP_SPC_TIMER_PHASE). */
void apu_reset(Apu* apu);
/* The power-on points of the run's execution model (spec 6.2: points in time are execution model), given by the core's APU participant
 * (core_apu.c, from the model's apu-events rows); the leaf fixes none of them. */
typedef struct ApuExecModel {
  uint16_t timer01_first;   /* SPC steps from the reset to the first prescaler pulse of timers 0 and 1 (1..256) */
  uint16_t timer2_first;    /* ... of timer 2 (1..256) */
  uint8_t reset_cycles;     /* SPC cycles the reset spends before the first opcode */
  uint8_t f1_drain;         /* 1: a $F1 write with bit 4/5 set first applies the CPU port writes due by its cycle (bsnes v115 smp/io.cpp:113-122) */
  uint8_t power_sp, power_psw;  /* the SPC700's S and P after the reset (bsnes v115 spc700.cpp:36-37: $EF, $02); 0: the leaf's own (all clear) */
  uint8_t power_flg;        /* the S-DSP's FLG after the reset (bsnes SPC_DSP.cpp:879: $E0); 0: the leaf's own */
  uint8_t keep_memories;    /* 1: a reset keeps ARAM and the DSP registers (bsnes dsp/dsp.cpp:49-65 soft_reset, smp/smp.cpp:40-51) */
  uint8_t timer2_quirk;     /* 1: a $F1 write that is not timer 2's enable 0 -> 1 edge resets timer 2 (bsnes v115 smp/io.cpp:108) */
  uint8_t echo_int16;       /* 1: the S-DSP echo output stage casts each volume product to int16 (bsnes v115 dsp/SPC_DSP.cpp:683-690); 0: the leaf's own */
  uint8_t wait_scaled;      /* 1: with wait states an SPC bus access lands where its opcode's accumulated wait cost puts it (bsnes v115 smp/memory.cpp:11-35) */
  uint8_t dsp_ram_sync;     /* 1: the S-DSP has run the clocks of an SPC access's own cycle before the access reads or writes RAM the echo buffer covers (bsnes v115 smp/memory.cpp:11-35, timing.cpp:30-35) */
  uint8_t port_write_ahead; /* 1: the SMP runs on through its own port writes past the S-CPU's clock and stops only at a port read it cannot answer (bsnes v115 smp/io.cpp:138-153 / smp.cpp:11-13: the thread resumes the S-CPU only at a port access whose clock is not behind it); 0: an opcode with any port access past the target waits */
  uint8_t dsp_lead;         /* 1: a $F3 access sees the S-DSP after the clocks of its own cycle (bsnes v115 smp/memory.cpp:12-35, timing.cpp:9-40) */
} ApuExecModel;
void apu_reset_model(Apu* apu, const ApuExecModel* m);
/* The echo buffer span the SPC's RAM accesses synchronize the S-DSP for (the execution model's apu_dsp_ram_sync): refreshed after a DSP register write, a reset and a load. */
void apu_echoUpdate(Apu* apu);
void apu_dspSync(Apu* apu);   /* the S-DSP to the running access's cycle (apu_dspTo) */
#define APU_ECHO_HIT(apu, adr) (__builtin_expect((uint16_t)((adr) - (apu)->echoLo) < (apu)->echoLen, 0))
bool apu_reference_mesen(void);
void apu_cycle(Apu* apu);
/* Advance one bounded job. The build selects scalar clocks or native event
 * spans; both preserve port order, SPC/timer state and DSP sample edges. */
void apu_runCycles(Apu* apu, uint32_t clocks);
const char *apu_time_implementation(void);
uint8_t apu_cpuRead(Apu* apu, uint16_t adr);
void apu_cpuWrite(Apu* apu, uint16_t adr, uint8_t val);
/* What the new core's wrapper (core_apu.c) answers where the leaf asks for time under wait states; the old core's (Apu.time NULL) is the leaf's own code in apu.c. ticksTo: the timer
 * ticks of the running opcode's cycles 0..k; opTicks: the ticks of the next `span` cycles of the opcode's run; testWritten: a TEST write in the running opcode's run (`waited`: wait
 * states were selected before it); beginOpcode: the opcode boundary. */
typedef struct ApuTimeOps {
  uint32_t (*ticksTo)(const Apu* apu, uint8_t k);
  uint32_t (*opTicks)(Apu* apu, uint32_t span);
  void (*testWritten)(Apu* apu, bool waited);
  void (*beginOpcode)(Apu* apu);
} ApuTimeOps;
/* Wait states of the TEST register ($F0): see apu.c. */
void apu_cycleCost(const Apu* apu, const uint16_t* adr, uint8_t* cost, uint8_t* ticks);
/* True when a wait state is selected (TEST bits 4-7; pad[0] holds TEST xor its power-on value $0A, whose bits 4-7
 * are clear): the opcode cost and the timer rate leave the 1:1 default. At the power-on TEST the SMP runs its
 * original paths and this is a load and a test. */
static inline bool apu_waitStates(const Apu* apu) { return (apu->pad[0] & 0xf0) != 0; }
/* Set by spc_runOpcode after an opcode ran: its total cost and timer ticks (both 0: the default 1:1). */
static inline void apu_setOpCost(Apu* apu, unsigned cost, unsigned ticks) {
  apu->pad[1] = (uint8_t)(cost == ticks ? 0 : cost);
  apu->pad[2] = (uint8_t)ticks;
  apu->pad[3] = 0;
}
void apu_saveload(Apu *apu, SaveLoadInfo *sli);
/* The opcode's time, the old core's (the new core's is core_apu.c's, through Spc.access, Apu.startHook and Apu.time; the leaf's behavior charges none): the bus owner of the leaf's accesses (the cost table's step of each, the wait-state accounting), the opcode's cycles from
 * the cost table after the leaf ran (apu_chargeOpcode), and the two together for one opcode (apu_stepOpcode; `general` the variant). apu_holdOpcode: the opcode about to start
 * has a port access past holdTarget (access-exact port timing). apu_drainPortQueue: the CPU writes due by portClock. */
uint8_t apu_busAccess(Spc* spc, uint8_t idx, uint16_t adr, int write);
void apu_runLeaf(Apu* apu, bool general);
unsigned apu_chargeOpcode(Apu* apu);
unsigned apu_stepOpcode(Apu* apu, bool general);
bool apu_holdOpcode(Apu* apu);
void apu_drainPortQueue(Apu* apu);
void apu_beginOpcode(Apu* apu);   /* the cycle loop's work at an opcode boundary before the opcode runs (see apu.c) */
int apu_peek(const Apu* apu, uint16_t adr);   /* the opcode fetch's byte without side effects; -1 for $F0-$FF */

/* Immediate visibility is reserved for boot and synchronous protocol code
 * which advances the SPC itself. Caller holds RtlApuLock. */
void apu_writePortNow(Apu* apu, uint8_t port, uint8_t val);
/* Map a monotonic guest APU-cycle timestamp onto the live SPC timeline and
 * enqueue the write. False means the caller must advance the APU and retry. */
bool apu_schedulePortWrite(Apu* apu, uint8_t port, uint8_t val,
                           uint64_t guest_cycle);
uint32_t apu_portQueueDepth(const Apu* apu);
/* Advance real SPC execution until every queued bus event has landed. */
bool apu_runUntilPortQueueEmpty(Apu* apu, uint32_t max_cycles);
/* Advance the live SPC to a guest timestamp using the same mapping as queued
 * CPU writes. This is the fast-forward coupling point: game frames and SPC
 * state advance together even when the host audio device cannot play them. */
bool apu_runToGuestCycle(Apu* apu, uint64_t guest_cycle,
                         uint32_t max_cycles);
/* HLE for a declared live transfer protocol: wait for the driver-ready AA/BB
 * pair, then deliver the standard CC terminator and wait for its echo. */
bool apu_waitForTransferReady(Apu* apu, uint8_t request_port,
                              uint8_t request_value, uint32_t max_cycles);
bool apu_finishHleTransfer(Apu* apu, uint16_t final_pc,
                           uint32_t max_cycles);
/* Master-clock timeline (common_rtl.c, RtlApuUseMasterClock): queue a CPU
 * write that the SPC sees from SPC cycle `target` on, with no guest mapping.
 * False means the queue is full; advance the APU and retry. */
bool apu_enqueuePortWriteAt(Apu* apu, uint8_t port, uint8_t val, uint64_t target);
/* Run the SPC through cycle `last`: every opcode whose port accesses all land
 * by then runs, the first that would touch a port later waits. */
/* apu_runThroughCycle that also ends right after the SPC700 writes a port in `stop_mask` (bit p = port p) with a value different from
 * the one shown: the run stops after that write's opcode, never later. *changed is set when it did. */
bool apu_runThroughCycleStop(Apu* apu, uint64_t last, uint32_t max_cycles, uint8_t stop_mask, bool *changed);
/* Port announcements. apu_pub_valid: the ring describes outPorts[port] (no write bypassed it). apu_pub_base: the value port `port`
 * shows throughout SPC cycles (lo, hi] when no write to it falls in that window; false otherwise (a write inside, or unknown).
 * apu_pub_next_change: the first announced write after cycle `after` to a port in `mask` whose value differs from base[port]
 * (cycle and port out); false when none is announced yet. apu_pub_known_through: writes at cycles <= this are all announced. */
bool apu_pub_valid(const Apu* apu, unsigned port);
bool apu_pub_base(const Apu* apu, unsigned port, uint64_t lo, uint64_t hi, uint8_t *value);
bool apu_pub_next_change(const Apu* apu, unsigned mask, const uint8_t base[4], uint64_t after, uint64_t *cycle);
uint64_t apu_pub_known_through(const Apu* apu);
int apu_access_cycles_on(void);
bool apu_runThroughCycle(Apu* apu, uint64_t last, uint32_t max_cycles);
/* Drop pending events and reset the guest-to-SPC mapping. */
void apu_clearPortQueue(Apu* apu);

#endif
