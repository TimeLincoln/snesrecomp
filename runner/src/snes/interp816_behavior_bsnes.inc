/* interp816_behavior_bsnes.inc: the interpreter's bsnes behavior (spec 6.2i), the base of every model: today's code moved out of interp816.c. A function guarded
 * by I816_OVERRIDE_<name> is replaced by a variant that defines the macro before including this file (interp816_behavior_mesence.inc does); every other
 * function is inherited from here. I816_V(name) names the function for the variant being compiled. */

#ifndef I816_OVERRIDE_adrIdx
static uint32_t I816_V(adrIdx)(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  interp816_idle(cpu); // indexing
  uint32_t pl = interp816_dpAdr(cpu, adr + cpu->x), ph = interp816_dpAdr(cpu, adr + cpu->x + 1u);
  /* Emulation mode, DL != 0: each pointer byte is at the 16-bit sum D + dp + X (+1), as bsnes v115 does it (wdc65816/memory.cpp:52-55 readDirect:
   * read(D.w + address & 0xffff), called as readDirect(U.l + X.w + 0 / + 1), instructions-read.cpp:68-69): no carry into bank 1, no page wrap of the high byte. */
  if(cpu->e && (cpu->dp & 0xff)) { pl = (uint16_t)(cpu->dp + adr + cpu->x); ph = (uint16_t)(cpu->dp + adr + cpu->x + 1u); }
  uint16_t pointer = interp816_readWord(cpu, pl, ph);
  *low = (cpu->db << 16) + pointer;
  return ((cpu->db << 16) + pointer + 1) & 0xffffff;
}
#endif

#ifndef I816_OVERRIDE_interruptP
/* The P byte an IRQ or NMI entry pushes: in emulation mode bsnes clears the B bit (bit 4); native mode pushes P as it is. */
static uint8_t I816_V(interruptP)(Interp816* cpu) {
  return (uint8_t)(cpu->e ? (interp816_getFlags(cpu) & ~0x10) : interp816_getFlags(cpu));
}
#endif

#ifndef I816_OVERRIDE_rmwInternal
/* The internal cycle of an 8-bit read-modify-write instruction, after the read of `value` at `low`: an internal cycle, in every mode. */
static void I816_V(rmwInternal)(Interp816* cpu, uint32_t low, uint8_t value) {
  (void)low; (void)value;
  interp816_idle(cpu);
}
#endif

#ifndef I816_OVERRIDE_entryEndsWait
/* Whether an interrupt entry ends the wait state WAI set. bsnes: yes; the wait ends only by the wake (irq.cpp irqTest / nmiTest clear r.wai), and an entry is
 * never taken while it is set. Not called by the shared core: the new core reads it (interp816_entry_ends_wait) for an interrupt that WAI's own
 * end-of-instruction check takes (core_scpu.c), which only a model with that check has. */
static bool I816_V(entryEndsWait)(void) { return true; }
#endif
