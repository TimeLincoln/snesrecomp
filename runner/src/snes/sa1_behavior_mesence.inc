/* sa1_behavior_mesence.inc: the SA-1's MesenCE behavior for the new core's device interface (spec 6.2i), overriding only what differs from the
 * bsnes variant (inherited by including it after this file). Source: MesenCE Core/SNES/Coprocessors/SA1/Sa1.cpp (behavior only). The numbers
 * are the mesence SA-1 event table's (sa1_timing.c: SA1_E_ARITH_MUL/DIV/MAC lengths in SA-1 clocks, SA1_E_CYCLE master clocks per SA-1 clock). */
#define SA1_OVERRIDE_write 1
#define SA1_OVERRIDE_read 1
#define SA1_OVERRIDE_timer_advance 1
#define SA1_OVERRIDE_timer_to_match 1
#define SA1_OVERRIDE_jump_extra 1

/* ProcessMathOp (Sa1.cpp:720-733): a started operation completes at the first math register access or result read once its latency has passed since
 * the $2254 write (5 SA-1 clocks for multiply and divide, 6 for the cumulative sum, 726-727); before that the result registers hold the old value.
 * The operation is the leaf's (arithmetic_execute), on the operands as they then are. */
static void SA1_V(math_process)(Sa1 *sa1) {
  if (!sa1->dev.math_pending) return;
  const DevTable *t = sa1_event_table(DEV_REF_MESENCE);
  const unsigned id = sa1->io.arithmetic_accumulate ? SA1_E_ARITH_MAC : sa1->io.arithmetic_divide ? SA1_E_ARITH_DIV : SA1_E_ARITH_MUL;
  const uint64_t latency = dev_entry(t, id)->length * dev_entry(t, SA1_E_CYCLE)->length;
  if (sa1->master_clock - sa1->dev.math_start < latency) return;
  sa1->dev.math_pending = 0;
  arithmetic_execute(sa1);
}
static int SA1_V(sa1_register)(uint32_t a24) { return (a24 & 0x40fe00u) == 0x002200u; }
static void SA1_V(write)(Sa1 *sa1, uint32_t a24, uint8_t v) {
  const uint16_t r = (uint16_t)a24;
  if (SA1_V(sa1_register)(a24) && r >= 0x2250 && r <= 0x2254) {
    SA1_V(math_process)(sa1);   /* every math register write first completes an operation whose latency has passed (Sa1.cpp:236-266) */
    if (r == 0x2254) {          /* the multiplier's high byte, and the operation starts (269): the result comes later */
      sa1->writes++;
      sa1->io.arithmetic_b = (uint16_t)((sa1->io.arithmetic_b & 0x00ff) | ((uint16_t)v << 8));
      sa1->dev.math_pending = 1;
      sa1->dev.math_start = sa1->master_clock;
      return;
    }
  }
  sa1->writes++;
  if (dev_dma_same_memory(sa1, a24, v)) return;   /* RunDma: no branch for the same memory (Sa1.cpp:601-650) */
  sa1_bus_write_raw(sa1, a24, v);
}
static uint8_t SA1_V(read)(Sa1 *sa1, uint32_t a24) {
  const uint16_t r = (uint16_t)a24;
  if (SA1_V(sa1_register)(a24)) {
    if (r >= 0x2306 && r <= 0x230b) SA1_V(math_process)(sa1);   /* Sa1.cpp:436-457 */
    else if (r >= 0x2302 && r <= 0x2305) return sa1->open_bus;  /* no H/V counter: the reads fall through to open bus (426-427, 446) */
  }
  return sa1_bus_read_raw(sa1, a24);
}
/* MesenCE has no SA-1 H/V timer (Sa1.cpp:125-163 store the registers, 427 "TODO: Timer irq flag"): no counter runs, no flag is set (the mesence
 * event table's timer rows are DEV_F_NOT_MODELED). */
static void SA1_V(timer_advance)(Sa1 *sa1, uint32_t clocks) { (void)sa1; (void)clocks; }
static uint64_t SA1_V(timer_to_match)(const Sa1 *sa1) { (void)sa1; return UINT64_MAX; }
/* The jump costs (Sa1Cpu.cpp:98-120): IdleEndJump (JMP/JML/JSR/JSL/RTS/RTL/RTI, the END_JUMP class) +1 when the new PC is in ROM, +1 more when the
 * S-CPU's sampled class is ROM (*conflict); IdleTakeBranch +1 for a taken branch (Bcc, BRA, BRL) to an odd ROM address, no conflict step. The
 * interrupt entry has none. */
static unsigned SA1_V(jump_extra)(const Sa1 *sa1, uint8_t op, bool entry, bool taken, uint32_t target, unsigned *conflict) {
  (void)sa1;
  if (entry || !dev_rom_address(target)) return 0;
  const unsigned jc = sa1_mesence_jump_class(op);
  if (jc == SA1_JC_END_JUMP) { *conflict = 1; return 1; }
  return jc == SA1_JC_BRANCH && taken && (target & 1u) ? 1u : 0u;
}
