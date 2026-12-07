/* Native APU time service. Included by apu.c after its private queue helper.
 *
 * The SPC core already executes an instruction atomically at its first clock.
 * Between instruction starts and queued CPU port writes, advance the DSP
 * and timers over the same interval. Preserve their order at each SPC access.
 * All state stays in Apu; no cached host pointer or unfinished job is saved.
 */
static uint32_t apu_native_remaining(uint8_t *ahead, uint32_t clocks) {
  /* The SPC bus access may already have advanced this device into the span. */
  const uint32_t advanced = *ahead < clocks ? *ahead : clocks;
  *ahead -= (uint8_t)advanced;
  return clocks - advanced;
}

static void apu_native_timer(Timer *timer, uint32_t clocks, unsigned period,
                             int first_timer, bool gate) {
  if (clocks <= timer->cycles) {
    timer->cycles -= (uint8_t)clocks;
    return;
  }
  clocks -= timer->cycles;
  do {
    if (gate && timer->enabled) {
      timer->divider++;
      if (timer->divider == timer->target) {
        timer->divider = 0;
        timer->counter = (timer->counter + 1u) & 15u;
        if (first_timer) {
          extern uint64_t g_apu_timer0_total_ticks;
          g_apu_timer0_total_ticks++;
        }
      }
    }
    if (clocks <= period) {
      timer->cycles = (uint8_t)(period - clocks);
      return;
    }
    clocks -= period;
  } while (1);
}

/* The span loop with the opcode variant fixed by the caller; the budget is apu->runLeft (a field, so that a TEST write in the
 * fast variant can pull it to 0, apu_leaveFastLoop). *done is set when the run ends (held). Otherwise the loop returned so
 * the caller chooses the variant again: the general loop right after the opcode that saw TEST return to its default,
 * the fast loop when runLeft reached 0 early. That last iteration is a span of 0 clocks (the opcode just run, its cost
 * left in cpuCyclesLeft): everything in it is a no-op for a span of 0, the DSP step at a sample boundary included. */
static inline __attribute__((always_inline)) void apu_native_loop(Apu *apu, const bool general, bool *done) {
  const bool per_clock = dsp_perClock();
  while (apu->runLeft) {
    apu_drainPortQueue(apu);
    if (!apu->cpuCyclesLeft) {
      if (apu_holdOpcode(apu)) { apu->held = true; *done = true; return; }
#if SNESRECOMP_SPC_DIAGNOSTICS
      g_spc_pc_histogram[apu->spc->pc]++;
      if (apu->spc->pc > g_spc_pc_max_seen)
        g_spc_pc_max_seen = apu->spc->pc;
#endif
      if (general) {
        apu->cpuCyclesLeft = (uint8_t)spc_runOpcodeGeneral(apu->spc);
        if (!APU_GENERAL(apu)) return;
      } else {
        apu->cpuCyclesLeft = (uint8_t)spc_runOpcodeFast(apu->spc);
      }
    }
    uint32_t span = apu->cpuCyclesLeft;
    if (!per_clock) {
      const unsigned sample_phase = apu->cycles & 31u;
      if (!sample_phase && apu->runLeft) dsp_cycle(apu->dsp);  /* not in the span of 0 that ends a fast loop */
      const unsigned to_sample = 32u - sample_phase;
      if (span > to_sample) span = to_sample;
    }
    if (span > apu->runLeft) span = apu->runLeft;
    if (apu->portQHead != apu->portQTail) {
      const ApuPortWrite *write =
          &apu->portQueue[apu->portQHead & (APU_PORT_QUEUE_LEN - 1u)];
      uint64_t distance = write->target_cycle - apu->portClock;
      if (span > distance) span = (uint32_t)distance;
    }
    if (per_clock) {
      const uint32_t remaining = apu_native_remaining(&apu->dspAhead, span);
      for (uint32_t clock = 0; clock < remaining; clock++) dsp_clock(apu->dsp);
    }
    /* Power-on TEST ($F0): every cycle is one timer tick and the gate is open. */
    const bool test_set = apu->pad[0] != 0;
    const uint32_t ticks = test_set ? apu_opTicks(apu, span) : span;
    const bool gate = test_set ? apu_timerGate(apu) : true;
    for (unsigned timer = 0; timer < 3; timer++) {
      const uint32_t remaining = apu_native_remaining(&apu->timerAhead[timer], ticks);
      apu_native_timer(&apu->timer[timer], remaining, timer == 2 ? 16u : 128u, timer == 0, gate);
    }
    apu->cpuCyclesLeft -= (uint8_t)span;
    apu->cycles += span;
    apu->portClock += span;
    apu->runLeft -= span;
  }
}

static void apu_runCycles_native(Apu *apu, uint32_t clocks) {
  bool done = false;
  apu->runLeft = clocks;
  while (apu->runLeft && !done) {
    if (APU_GENERAL(apu)) {
      apu_native_loop(apu, true, &done);
    } else {
      /* The fast loop ends on runLeft == 0 only; a TEST write clamps it (apu_leaveFastLoop), and the real budget returns here. */
      apu->inFastLoop = true;
      apu_native_loop(apu, false, &done);
      apu->inFastLoop = false;
      if (apu->leaveFast) { apu->leaveFast = false; apu->runLeft = apu->runSaved; }
    }
  }
}
