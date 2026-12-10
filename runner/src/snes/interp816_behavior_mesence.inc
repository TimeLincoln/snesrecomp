/* interp816_behavior_mesence.inc: the interpreter's MesenCE behavior (spec 6.2i), overriding only what differs from the bsnes variant (inherited by including it
 * last). Source: MesenCE Core/SNES/SnesCpu.cpp, SnesCpu.Instructions.h, SnesCpu.Shared.h (behavior only; nothing copied). Selected by SNESRECOMP_EXEC_MODEL=mesence
 * (or SNESRECOMP_TIMING_REF=mesence). The cycle lists these three effects change are the model's shape tables (mesence_model.inc); the cycle counts here are the
 * bsnes ones, which the same tables give for both models. */
#define I816_OVERRIDE_adrIdx 1
#define I816_OVERRIDE_interruptP 1
#define I816_OVERRIDE_rmwInternal 1
#define I816_OVERRIDE_entryEndsWait 1

/* (dp,X), emulation mode with D.l != 0 (SnesCpu.Shared.h:508-533, SnesCpu.Instructions.h:1306-1311): the pointer's low byte is at the 16-bit sum D + offset, the
 * high byte at D + offset + 1 (16-bit, so no carry into bank 1), and when that address has a zero low byte (the pointer straddles a page) the high byte is read
 * from the start of the PREVIOUS page. Native mode and D.l == 0 are the bsnes accesses. */
static uint32_t I816_V(adrIdx)(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  interp816_idle(cpu); // indexing
  uint32_t pl = interp816_dpAdr(cpu, adr + cpu->x), ph = interp816_dpAdr(cpu, adr + cpu->x + 1u);
  if(cpu->e && (cpu->dp & 0xff)) {
    pl = (uint16_t)(cpu->dp + adr + cpu->x);
    ph = (uint16_t)(cpu->dp + adr + cpu->x + 1u);
    if((ph & 0xff) == 0) ph = (uint16_t)(ph - 0x100);
  }
  uint16_t pointer = interp816_readWord(cpu, pl, ph);
  *low = (cpu->db << 16) + pointer;
  return ((cpu->db << 16) + pointer + 1) & 0xffffff;
}

/* IRQ / NMI entry in emulation mode (SnesCpu.Instructions.h:531-534): PushByte(PS | 0x20), and PS has the X flag (bit 4) set in emulation mode, so P goes out
 * with bit 4 set. */
static uint8_t I816_V(interruptP)(Interp816* cpu) {
  return (uint8_t)(cpu->e ? (interp816_getFlags(cpu) | 0x30) : interp816_getFlags(cpu));
}

/* The internal cycle of an 8-bit read-modify-write instruction (SnesCpu.cpp:98-111 IdleOrDummyWrite; SnesCpu.Instructions.h:356,657,679,701,723,1037,1058): in
 * emulation mode it is a write of the old value back to the address; otherwise an internal cycle. */
static void I816_V(rmwInternal)(Interp816* cpu, uint32_t low, uint8_t value) {
  if(cpu->e) interp816_write(cpu, low, value);
  else interp816_idle(cpu);
}

/* An interrupt entry does not end the wait state (SnesCpu.Instructions.h:523-551 ProcessInterrupt leaves StopState; only ProcessHaltedState's wake does,
 * SnesCpu.cpp:74-85). An interrupt up at WAI's fetch start is entered by WAI's own end-of-instruction check (SnesCpu.cpp:38-39 CheckForInterrupts after RunOp)
 * with the CPU still waiting: an IRQ then waits one cycle (its source is up during the entry: _waiOver), an NMI waits for the next interrupt
 * (facts/mesence-wai-render.md D1, 73 MesenCE cases). */
static bool I816_V(entryEndsWait)(void) { return false; }

#include "interp816_behavior_bsnes.inc"
