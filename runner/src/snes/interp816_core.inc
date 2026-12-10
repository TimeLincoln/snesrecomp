/* interp816_core.inc: the interpreter's shared core (spec 6.2g, 6.2i), compiled once per engine. interp816.c includes it once for each variant it contains, with
 * I816_V(name) naming the function for that variant (interp816_<name>_bsnes, interp816_<name>_mesence) and I816_RULES the engine's InsnRules (insn_rules_data.h,
 * the S-CPU unit's rows: R1 idle rows, R3 switches) as a constant of the instance. Every engine-dependent fact here is a read of that object through the shared rule
 * functions (insn_rules.h); nothing is typed per engine. The ops table (Interp816Ops, interp816.c) picks the variant at interp816_init. */

/* The addressing modes: each is the mode's program (insn_rules.h R2, a row of the engine's InsnRules, a constant of this instance) run on the bus (interp816_runMode). (dp,X)'s pointer rule
 * in emulation mode with D.l != 0 is the engine's dpx_e_ptr row (SCPU-18). */
#define I816_MODE(name, mode) static uint32_t I816_V(name)(Interp816* cpu, uint32_t* low) { return interp816_runMode(cpu, low, &I816_RULES.prog[mode], I816_RULES.dpx_e_ptr); }
I816_MODE(adrDp, IR_M_DP) I816_MODE(adrDpx, IR_M_DPX) I816_MODE(adrDpy, IR_M_DPY) I816_MODE(adrIdp, IR_M_IDP) I816_MODE(adrIdx, IR_M_IDX) I816_MODE(adrIdy, IR_M_IDY)
I816_MODE(adrIdyW, IR_M_IDY_W) I816_MODE(adrIdl, IR_M_IDL) I816_MODE(adrIly, IR_M_ILY) I816_MODE(adrSr, IR_M_SR) I816_MODE(adrIsy, IR_M_ISY) I816_MODE(adrAbs, IR_M_ABS)
I816_MODE(adrAbx, IR_M_ABX) I816_MODE(adrAbxW, IR_M_ABX_W) I816_MODE(adrAby, IR_M_ABY) I816_MODE(adrAbyW, IR_M_ABY_W) I816_MODE(adrAbl, IR_M_ABL) I816_MODE(adrAlx, IR_M_ALX)
I816_MODE(adrIaxP, IR_M_IAX) I816_MODE(adrIndP, IR_M_IND) I816_MODE(adrIalP, IR_M_IAL)
#undef I816_MODE
/* JMP (a,X), JMP (a), JML [a]: the pointer the mode program reads is the new PC (and bank) */
static uint16_t I816_V(adrIax)(Interp816* cpu) { uint32_t p; (void)I816_V(adrIaxP)(cpu, &p); return (uint16_t)p; }
static uint16_t I816_V(adrInd)(Interp816* cpu) { uint32_t p; (void)I816_V(adrIndP)(cpu, &p); return (uint16_t)p; }
static uint32_t I816_V(adrIal)(Interp816* cpu) { uint32_t p; (void)I816_V(adrIalP)(cpu, &p); return p; }

/* The internal cycle of an 8-bit read-modify-write instruction, after the read of `value` at `low` (SCPU-17): the engine's rmw_e_internal row. 16-bit RMW is not
 * routed here (it always idles). */
static void I816_V(rmwInternal)(Interp816* cpu, uint32_t low, uint8_t value) {
  if(ir_rmw_dummy_write(&I816_RULES, cpu->e)) interp816_write(cpu, low, value);
  else interp816_idle(cpu);
}

/* IRQ / NMI entry. Emulation mode (bsnes): three bytes are stacked (the program bank only when native), P goes out as the variant's
 * the engine's int_p row gives it (bsnes: the B bit, bit 4, clear), and the vector is the emulation one ($FFFA NMI, $FFFE IRQ); native mode stacks PB, PC, P and
 * vectors through $FFEA / $FFEE. cyclesUsed is 7 for emulation mode, 8 for native mode (the caller starts it at 7).
 * Like bsnes, the entry begins with a read of the program counter (the byte is not used; PC does not move) and an
 * internal cycle. */
static void I816_V(doInterrupt)(Interp816* cpu, bool irq) {
  (void)interp816_read(cpu, ((uint32_t)cpu->k << 16) | cpu->pc);
  interp816_idle(cpu);
  if(!cpu->e) interp816_pushByte(cpu, cpu->k);
  interp816_pushWord(cpu, cpu->pc);
  interp816_pushByte(cpu, ir_int_p(&I816_RULES, irq ? IR_INT_IRQ : IR_INT_NMI, cpu->e, interp816_getFlags(cpu)));
  if(!cpu->e) cpu->cyclesUsed++; // native mode: 1 extra cycle
  cpu->i = true;
  cpu->d = false;
  cpu->k = 0;
  if(irq) {
    cpu->pc = cpu->e ? interp816_readWord(cpu, 0xfffe, 0xffff) : interp816_readWord(cpu, 0xffee, 0xffef);
  } else {
    // nmi
    cpu->pc = cpu->e ? interp816_readWord(cpu, 0xfffa, 0xfffb) : interp816_readWord(cpu, 0xffea, 0xffeb);
  }
}

static void I816_V(ror)(Interp816* cpu, uint32_t low, uint32_t high) {
  bool carry = false;
  int result = 0;
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    I816_V(rmwInternal)(cpu, low, value);
    carry = value & 1;
    result = (value >> 1) | (cpu->c << 7);
    interp816_write(cpu, low, result);
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    uint16_t value = interp816_readWord(cpu, low, high);
    interp816_idle(cpu);
    carry = value & 1;
    result = (value >> 1) | (cpu->c << 15);
    interp816_writeWord(cpu, low, high, result, true);
  }
  interp816_setZN(cpu, result, cpu->mf);
  cpu->c = carry;
}

static void I816_V(rol)(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->mf) {
    const uint8_t value = interp816_read(cpu, low);
    result = (value << 1) | cpu->c;
    I816_V(rmwInternal)(cpu, low, value);
    cpu->c = result & 0x100;
    interp816_write(cpu, low, result);
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    result = (interp816_readWord(cpu, low, high) << 1) | cpu->c;
    interp816_idle(cpu);
    cpu->c = result & 0x10000;
    interp816_writeWord(cpu, low, high, result, true);
  }
  interp816_setZN(cpu, result, cpu->mf);
}

static void I816_V(lsr)(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    I816_V(rmwInternal)(cpu, low, value);
    cpu->c = value & 1;
    result = value >> 1;
    interp816_write(cpu, low, result);
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    uint16_t value = interp816_readWord(cpu, low, high);
    interp816_idle(cpu);
    cpu->c = value & 1;
    result = value >> 1;
    interp816_writeWord(cpu, low, high, result, true);
  }
  interp816_setZN(cpu, result, cpu->mf);
}

static void I816_V(asl)(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->mf) {
    const uint8_t value = interp816_read(cpu, low);
    result = value << 1;
    I816_V(rmwInternal)(cpu, low, value);
    cpu->c = result & 0x100;
    interp816_write(cpu, low, result);
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    result = interp816_readWord(cpu, low, high) << 1;
    interp816_idle(cpu);
    cpu->c = result & 0x10000;
    interp816_writeWord(cpu, low, high, result, true);
  }
  interp816_setZN(cpu, result, cpu->mf);
}

static void I816_V(inc)(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->mf) {
    const uint8_t value = interp816_read(cpu, low);
    result = value + 1;
    I816_V(rmwInternal)(cpu, low, value);
    interp816_write(cpu, low, result);
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    result = interp816_readWord(cpu, low, high) + 1;
    interp816_idle(cpu);
    interp816_writeWord(cpu, low, high, result, true);
  }
  interp816_setZN(cpu, result, cpu->mf);
}

static void I816_V(dec)(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->mf) {
    const uint8_t value = interp816_read(cpu, low);
    result = value - 1;
    I816_V(rmwInternal)(cpu, low, value);
    interp816_write(cpu, low, result);
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    result = interp816_readWord(cpu, low, high) - 1;
    interp816_idle(cpu);
    interp816_writeWord(cpu, low, high, result, true);
  }
  interp816_setZN(cpu, result, cpu->mf);
}

static void I816_V(tsb)(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    I816_V(rmwInternal)(cpu, low, value);
    cpu->z = ((cpu->a & 0xff) & value) == 0;
    interp816_write(cpu, low, value | (cpu->a & 0xff));
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    uint16_t value = interp816_readWord(cpu, low, high);
    interp816_idle(cpu);
    cpu->z = (cpu->a & value) == 0;
    interp816_writeWord(cpu, low, high, value | cpu->a, true);
  }
}

static void I816_V(trb)(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    I816_V(rmwInternal)(cpu, low, value);
    cpu->z = ((cpu->a & 0xff) & value) == 0;
    interp816_write(cpu, low, value & ~(cpu->a & 0xff));
  } else {
    cpu->cyclesUsed += 2; // m = 0: 2 extra cycles
    uint16_t value = interp816_readWord(cpu, low, high);
    interp816_idle(cpu);
    cpu->z = (cpu->a & value) == 0;
    interp816_writeWord(cpu, low, high, value & ~cpu->a, true);
  }
}

static void I816_V(doOpcode)(Interp816* cpu, uint8_t opcode) {
  switch(opcode) {
    case 0x00: { // brk imp
      if(cpu->brkHookEnabled) {
        /* `brkHookEnabled` dates from a bridge that bounced through PLANTED
         * BRK markers, where executing one had to be inert. Nothing plants
         * them any more -- interp_bridge.c states it outright: "The bounce is
         * via explicit JSR/JSL interception below, not via planted BRKs" --
         * so the only BRK the main CPU can now execute is one the guest
         * really reached, which means it is off the rails.
         *
         * Swallowing it was actively harmful. Hardware vectors on the FIRST
         * $00; this continued one byte at a time, so an off-rails run slid
         * through blank memory, crossed back into real code and corrupted the
         * stack before anything trapped. Super Metroid's Morph Ball freeze
         * (docs/validation/bringup-history.md, 2026-09-19) executed 240 such bytes and only
         * stopped on an unrelated COP ~9,000 steps later, by which point the
         * instruction ring held nothing but the slide and the original bad
         * jump was unrecoverable.
         *
         * So: report it once per run and then vector architecturally, which
         * is both faithful and what stops an off-rails guest AT its fault.
         * The flag is kept for callers that set it explicitly (SA-1 clears
         * it) and no longer suppresses the vector. */
        static int s_brk_reports;
        if (s_brk_reports < 8) {
          s_brk_reports++;
          fprintf(stderr,
                  "[brk] architectural BRK at $%02X:%04X (m=%d x=%d e=%d "
                  "sp=$%04X) -- vectoring; a guest that reaches BRK is "
                  "off the rails\n",
                  cpu->k, (unsigned)(cpu->pc - 1), (int)cpu->mf, (int)cpu->xf,
                  (int)cpu->e, (unsigned)cpu->sp);
        }
      }
      {
        /* BRK is a two-byte instruction. The signature byte is fetched before
         * the return address is stacked. */
        interp816_readOpcode(cpu);
        if(!cpu->e) interp816_pushByte(cpu, cpu->k);
        interp816_pushWord(cpu, cpu->pc);
        interp816_pushByte(cpu, ir_int_p(&I816_RULES, IR_INT_BRK, cpu->e, interp816_getFlags(cpu)));
        if(!cpu->e) cpu->cyclesUsed++; // native mode: 1 extra cycle (as COP)
        cpu->i = true;
        cpu->d = false;
        cpu->k = 0;
        cpu->pc = cpu->e
            ? interp816_readWord(cpu, 0xfffe, 0xffff)
            : interp816_readWord(cpu, 0xffe6, 0xffe7);
      }
      break;
    }
    case 0x01: { // ora idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x02: { // cop imm(s)
      interp816_readOpcode(cpu);
      if(!cpu->e) interp816_pushByte(cpu, cpu->k);
      interp816_pushWord(cpu, cpu->pc);
      interp816_pushByte(cpu, ir_int_p(&I816_RULES, IR_INT_COP, cpu->e, interp816_getFlags(cpu)));
      if(!cpu->e) cpu->cyclesUsed++; // native mode: 1 extra cycle
      cpu->i = true;
      cpu->d = false;
      cpu->k = 0;
      cpu->pc = cpu->e
          ? interp816_readWord(cpu, 0xfff4, 0xfff5)
          : interp816_readWord(cpu, 0xffe4, 0xffe5);
      break;
    }
    case 0x03: { // ora sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x04: { // tsb dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(tsb)(cpu, low, high);
      break;
    }
    case 0x05: { // ora dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x06: { // asl dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(asl)(cpu, low, high);
      break;
    }
    case 0x07: { // ora idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x08: { // php imp
      interp816_pushByte(cpu, interp816_getFlags(cpu));
      break;
    }
    case 0x09: { // ora imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x0a: { // asla imp
      if(cpu->mf) {
        cpu->c = cpu->a & 0x80;
        cpu->a = (cpu->a & 0xff00) | ((cpu->a << 1) & 0xff);
      } else {
        cpu->c = cpu->a & 0x8000;
        cpu->a <<= 1;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x0b: { // phd imp
      interp816_pushWordN(cpu, cpu->dp);
      interp816_stackFixE(cpu);
      break;
    }
    case 0x0c: { // tsb abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(tsb)(cpu, low, high);
      break;
    }
    case 0x0d: { // ora abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x0e: { // asl abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(asl)(cpu, low, high);
      break;
    }
    case 0x0f: { // ora abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x10: { // bpl rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), !cpu->n);
      break;
    }
    case 0x11: { // ora idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x12: { // ora idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x13: { // ora isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x14: { // trb dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(trb)(cpu, low, high);
      break;
    }
    case 0x15: { // ora dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x16: { // asl dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      I816_V(asl)(cpu, low, high);
      break;
    }
    case 0x17: { // ora ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x18: { // clc imp
      cpu->c = false;
      break;
    }
    case 0x19: { // ora aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x1a: { // inca imp
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | ((cpu->a + 1) & 0xff);
      } else {
        cpu->a++;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x1b: { // tcs imp
      cpu->sp = cpu->a;
      interp816_stackFixE(cpu);
      break;
    }
    case 0x1c: { // trb abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(trb)(cpu, low, high);
      break;
    }
    case 0x1d: { // ora abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x1e: { // asl abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      I816_V(asl)(cpu, low, high);
      break;
    }
    case 0x1f: { // ora alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_ora(cpu, low, high);
      break;
    }
    case 0x20: { // jsr abs
      uint16_t value = interp816_readOpcodeWord(cpu);
      interp816_idle(cpu);
      interp816_pushWord(cpu, cpu->pc - 1);
      cpu->pc = value;
      break;
    }
    case 0x21: { // and idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x22: { // jsl abl
      /* Bus order: the program bank is stacked before the target bank is
       * fetched. */
      uint16_t value = interp816_readOpcodeWord(cpu);
      interp816_pushByteN(cpu, cpu->k);
      interp816_idle(cpu);
      uint8_t newK = interp816_readOpcode(cpu);
      interp816_pushWordN(cpu, cpu->pc - 1);
      interp816_stackFixE(cpu);
      cpu->pc = value;
      /* Do not mask PB to 7 bits. JSL $9E:xxxx must keep K=$9E so PHK/PLB
       * sets DB into the $80-$BF register window (Metal Warriors Konami). */
      cpu->k = newK;
      break;
    }
    case 0x23: { // and sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x24: { // bit dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_bit(cpu, low, high);
      break;
    }
    case 0x25: { // and dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x26: { // rol dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(rol)(cpu, low, high);
      break;
    }
    case 0x27: { // and idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x28: { // plp imp
      const uint8_t p = interp816_pullByte(cpu);
      interp816_sampleIrq(cpu);
      interp816_setFlags(cpu, p);
      break;
    }
    case 0x29: { // and imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x2a: { // rola imp
      int result = (cpu->a << 1) | cpu->c;
      if(cpu->mf) {
        cpu->c = result & 0x100;
        cpu->a = (cpu->a & 0xff00) | (result & 0xff);
      } else {
        cpu->c = result & 0x10000;
        cpu->a = result;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x2b: { // pld imp
      cpu->dp = interp816_pullWordN(cpu);
      interp816_stackFixE(cpu);
      interp816_setZN(cpu, cpu->dp, false);
      break;
    }
    case 0x2c: { // bit abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_bit(cpu, low, high);
      break;
    }
    case 0x2d: { // and abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x2e: { // rol abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(rol)(cpu, low, high);
      break;
    }
    case 0x2f: { // and abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x30: { // bmi rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), cpu->n);
      break;
    }
    case 0x31: { // and idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x32: { // and idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x33: { // and isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x34: { // bit dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_bit(cpu, low, high);
      break;
    }
    case 0x35: { // and dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x36: { // rol dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      I816_V(rol)(cpu, low, high);
      break;
    }
    case 0x37: { // and ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x38: { // sec imp
      cpu->c = true;
      break;
    }
    case 0x39: { // and aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x3a: { // deca imp
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | ((cpu->a - 1) & 0xff);
      } else {
        cpu->a--;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x3b: { // tsc imp
      cpu->a = cpu->sp;
      interp816_setZN(cpu, cpu->a, false);
      break;
    }
    case 0x3c: { // bit abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_bit(cpu, low, high);
      break;
    }
    case 0x3d: { // and abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x3e: { // rol abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      I816_V(rol)(cpu, low, high);
      break;
    }
    case 0x3f: { // and alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_and(cpu, low, high);
      break;
    }
    case 0x40: { // rti imp
      interp816_setFlags(cpu, interp816_pullByte(cpu));
      if(!cpu->e) cpu->cyclesUsed++; // native mode: 1 extra cycle
      cpu->pc = interp816_pullWord(cpu);
      if(!cpu->e) cpu->k = interp816_pullByte(cpu);
      break;
    }
    case 0x41: { // eor idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x42: { // wdm imm(s)
      interp816_readOpcode(cpu);
      break;
    }
    case 0x43: { // eor sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x44: { // mvp bm
      uint8_t dest = interp816_readOpcode(cpu);
      uint8_t src = interp816_readOpcode(cpu);
      cpu->db = dest;
      interp816_write(cpu, (dest << 16) | cpu->y, interp816_read(cpu, (src << 16) | cpu->x));
      cpu->a--;
      cpu->x--;
      cpu->y--;
      if(cpu->a != 0xffff) {
        cpu->pc -= 3;
      }
      if(cpu->xf) {
        cpu->x &= 0xff;
        cpu->y &= 0xff;
      }
      break;
    }
    case 0x45: { // eor dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x46: { // lsr dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(lsr)(cpu, low, high);
      break;
    }
    case 0x47: { // eor idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x48: { // pha imp
      if(cpu->mf) {
        interp816_pushByte(cpu, (uint8_t)cpu->a);
      } else {
        cpu->cyclesUsed++; // m = 0: 1 extra cycle
        interp816_pushWord(cpu, cpu->a);
      }
      break;
    }
    case 0x49: { // eor imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x4a: { // lsra imp
      cpu->c = cpu->a & 1;
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | ((cpu->a >> 1) & 0x7f);
      } else {
        cpu->a >>= 1;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x4b: { // phk imp
      interp816_pushByte(cpu, cpu->k);
      break;
    }
    case 0x4c: { // jmp abs
      cpu->pc = interp816_readOpcodeWord(cpu);
      break;
    }
    case 0x4d: { // eor abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x4e: { // lsr abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(lsr)(cpu, low, high);
      break;
    }
    case 0x4f: { // eor abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x50: { // bvc rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), !cpu->v);
      break;
    }
    case 0x51: { // eor idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x52: { // eor idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x53: { // eor isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x54: { // mvn bm
      uint8_t dest = interp816_readOpcode(cpu);
      uint8_t src = interp816_readOpcode(cpu);
      cpu->db = dest;
      interp816_write(cpu, (dest << 16) | cpu->y, interp816_read(cpu, (src << 16) | cpu->x));
      cpu->a--;
      cpu->x++;
      cpu->y++;
      if(cpu->a != 0xffff) {
        cpu->pc -= 3;
      }
      if(cpu->xf) {
        cpu->x &= 0xff;
        cpu->y &= 0xff;
      }
      break;
    }
    case 0x55: { // eor dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x56: { // lsr dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      I816_V(lsr)(cpu, low, high);
      break;
    }
    case 0x57: { // eor ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x58: { // cli imp
      interp816_sampleIrq(cpu);  // bsnes: decided with I from before
      cpu->i = false;
      break;
    }
    case 0x59: { // eor aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x5a: { // phy imp
      if(cpu->xf) {
        interp816_pushByte(cpu, (uint8_t)cpu->y);
      } else {
        cpu->cyclesUsed++; // m = 0: 1 extra cycle
        interp816_pushWord(cpu, cpu->y);
      }
      break;
    }
    case 0x5b: { // tcd imp
      cpu->dp = cpu->a;
      interp816_setZN(cpu, cpu->dp, false);
      break;
    }
    case 0x5c: { // jml abl
      uint16_t value = interp816_readOpcodeWord(cpu);
      uint8_t new_k = interp816_readOpcode(cpu);
      cpu->k = new_k;
      cpu->pc = value;
      break;
    }
    case 0x5d: { // eor abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x5e: { // lsr abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      I816_V(lsr)(cpu, low, high);
      break;
    }
    case 0x5f: { // eor alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_eor(cpu, low, high);
      break;
    }
    case 0x60: { // rts imp
      cpu->pc = interp816_pullWord(cpu) + 1;
      break;
    }
    case 0x61: { // adc idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x62: { // per rll
      uint16_t value = interp816_readOpcodeWord(cpu);
      interp816_idle(cpu);
      interp816_pushWordN(cpu, cpu->pc + (int16_t) value);
      interp816_stackFixE(cpu);
      break;
    }
    case 0x63: { // adc sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x64: { // stz dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_stz(cpu, low, high);
      break;
    }
    case 0x65: { // adc dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x66: { // ror dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(ror)(cpu, low, high);
      break;
    }
    case 0x67: { // adc idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x68: { // pla imp
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | interp816_pullByte(cpu);
      } else {
        cpu->cyclesUsed++; // 16-bit m: 1 extra cycle
        cpu->a = interp816_pullWord(cpu);
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x69: { // adc imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x6a: { // rora imp
      bool carry = cpu->a & 1;
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | ((cpu->a >> 1) & 0x7f) | (cpu->c << 7);
      } else {
        cpu->a = (cpu->a >> 1) | (cpu->c << 15);
      }
      cpu->c = carry;
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x6b: { // rtl imp
      cpu->pc = interp816_pullWordN(cpu) + 1;
      cpu->k = interp816_pullByteN(cpu);
      interp816_stackFixE(cpu);
      break;
    }
    case 0x6c: { // jmp ind
      cpu->pc = I816_V(adrInd)(cpu);
      break;
    }
    case 0x6d: { // adc abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x6e: { // ror abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(ror)(cpu, low, high);
      break;
    }
    case 0x6f: { // adc abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x70: { // bvs rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), cpu->v);
      break;
    }
    case 0x71: { // adc idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x72: { // adc idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x73: { // adc isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x74: { // stz dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_stz(cpu, low, high);
      break;
    }
    case 0x75: { // adc dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x76: { // ror dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      I816_V(ror)(cpu, low, high);
      break;
    }
    case 0x77: { // adc ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x78: { // sei imp
      interp816_sampleIrq(cpu);  // bsnes: decided with I from before
      cpu->i = true;
      break;
    }
    case 0x79: { // adc aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x7a: { // ply imp
      if(cpu->xf) {
        cpu->y = interp816_pullByte(cpu);
      } else {
        cpu->cyclesUsed++; // 16-bit x: 1 extra cycle
        cpu->y = interp816_pullWord(cpu);
      }
      interp816_setZN(cpu, cpu->y, cpu->xf);
      break;
    }
    case 0x7b: { // tdc imp
      cpu->a = cpu->dp;
      interp816_setZN(cpu, cpu->a, false);
      break;
    }
    case 0x7c: { // jmp iax
      cpu->pc = I816_V(adrIax)(cpu);
      break;
    }
    case 0x7d: { // adc abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x7e: { // ror abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      I816_V(ror)(cpu, low, high);
      break;
    }
    case 0x7f: { // adc alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_adc(cpu, low, high);
      break;
    }
    case 0x80: { // bra rel
      uint8_t offset = interp816_readOpcode(cpu);
      interp816_branchPageCross(cpu, offset);
      cpu->pc += (int8_t) offset;
      break;
    }
    case 0x81: { // sta idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x82: { // brl rll
      uint16_t offset = interp816_readOpcodeWord(cpu);
      cpu->pc += (int16_t) offset;
      break;
    }
    case 0x83: { // sta sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x84: { // sty dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_sty(cpu, low, high);
      break;
    }
    case 0x85: { // sta dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x86: { // stx dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_stx(cpu, low, high);
      break;
    }
    case 0x87: { // sta idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x88: { // dey imp
      if(cpu->xf) {
        cpu->y = (cpu->y - 1) & 0xff;
      } else {
        cpu->y--;
      }
      interp816_setZN(cpu, cpu->y, cpu->xf);
      break;
    }
    case 0x89: { // biti imm(m)
      interp816_noteImm(cpu, (cpu->k << 16) | cpu->pc,
                        cpu->mf ? 0 : (cpu->k << 16) | (uint16_t)(cpu->pc + 1));
      if(cpu->mf) {
        uint8_t result = (cpu->a & 0xff) & interp816_readOpcode(cpu);
        cpu->z = result == 0;
      } else {
        cpu->cyclesUsed++; // m = 0: 1 extra cycle
        uint16_t result = cpu->a & interp816_readOpcodeWord(cpu);
        cpu->z = result == 0;
      }
      break;
    }
    case 0x8a: { // txa imp
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | (cpu->x & 0xff);
      } else {
        cpu->a = cpu->x;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x8b: { // phb imp
      interp816_pushByte(cpu, cpu->db);
      break;
    }
    case 0x8c: { // sty abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_sty(cpu, low, high);
      break;
    }
    case 0x8d: { // sta abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x8e: { // stx abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_stx(cpu, low, high);
      break;
    }
    case 0x8f: { // sta abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x90: { // bcc rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), !cpu->c);
      break;
    }
    case 0x91: { // sta idy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdyW)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x92: { // sta idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x93: { // sta isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x94: { // sty dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_sty(cpu, low, high);
      break;
    }
    case 0x95: { // sta dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x96: { // stx dpy
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpy)(cpu, &low);
      interp816_stx(cpu, low, high);
      break;
    }
    case 0x97: { // sta ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x98: { // tya imp
      if(cpu->mf) {
        cpu->a = (cpu->a & 0xff00) | (cpu->y & 0xff);
      } else {
        cpu->a = cpu->y;
      }
      interp816_setZN(cpu, cpu->a, cpu->mf);
      break;
    }
    case 0x99: { // sta aby
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbyW)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x9a: { // txs imp
      cpu->sp = cpu->x;
      interp816_stackFixE(cpu);
      break;
    }
    case 0x9b: { // txy imp
      if(cpu->xf) {
        cpu->y = cpu->x & 0xff;
      } else {
        cpu->y = cpu->x;
      }
      interp816_setZN(cpu, cpu->y, cpu->xf);
      break;
    }
    case 0x9c: { // stz abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_stz(cpu, low, high);
      break;
    }
    case 0x9d: { // sta abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0x9e: { // stz abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      interp816_stz(cpu, low, high);
      break;
    }
    case 0x9f: { // sta alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_sta(cpu, low, high);
      break;
    }
    case 0xa0: { // ldy imm(x)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, true);
      interp816_ldy(cpu, low, high);
      break;
    }
    case 0xa1: { // lda idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xa2: { // ldx imm(x)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, true);
      interp816_ldx(cpu, low, high);
      break;
    }
    case 0xa3: { // lda sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xa4: { // ldy dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_ldy(cpu, low, high);
      break;
    }
    case 0xa5: { // lda dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xa6: { // ldx dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_ldx(cpu, low, high);
      break;
    }
    case 0xa7: { // lda idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xa8: { // tay imp
      if(cpu->xf) {
        cpu->y = cpu->a & 0xff;
      } else {
        cpu->y = cpu->a;
      }
      interp816_setZN(cpu, cpu->y, cpu->xf);
      break;
    }
    case 0xa9: { // lda imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xaa: { // tax imp
      if(cpu->xf) {
        cpu->x = cpu->a & 0xff;
      } else {
        cpu->x = cpu->a;
      }
      interp816_setZN(cpu, cpu->x, cpu->xf);
      break;
    }
    case 0xab: { // plb imp
      /* SCPU-36: in emulation mode the pull is the 6502 form (S.l wraps in page 1: bsnes) or the 65816 form followed by the page fix (the row's other value). Read from the CPU's engine rows
       * (not the variant's constant: the fpga model runs this code under its own rows). */
      const bool native = ir_st_native(I816_RULES.prog[IR_M_PLB].step[0].arg, cpu->ops->rules->plb_e_pull);
      cpu->db = native ? interp816_pullByteN(cpu) : interp816_pullByte(cpu);
      if(native) interp816_stackFixE(cpu);
      interp816_setZN(cpu, cpu->db, true);
      break;
    }
    case 0xac: { // ldy abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_ldy(cpu, low, high);
      break;
    }
    case 0xad: { // lda abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xae: { // ldx abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_ldx(cpu, low, high);
      break;
    }
    case 0xaf: { // lda abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xb0: { // bcs rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), cpu->c);
      break;
    }
    case 0xb1: { // lda idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xb2: { // lda idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xb3: { // lda isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xb4: { // ldy dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_ldy(cpu, low, high);
      break;
    }
    case 0xb5: { // lda dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xb6: { // ldx dpy
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpy)(cpu, &low);
      interp816_ldx(cpu, low, high);
      break;
    }
    case 0xb7: { // lda ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xb8: { // clv imp
      cpu->v = false;
      break;
    }
    case 0xb9: { // lda aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xba: { // tsx imp
      if(cpu->xf) {
        cpu->x = cpu->sp & 0xff;
      } else {
        cpu->x = cpu->sp;
      }
      interp816_setZN(cpu, cpu->x, cpu->xf);
      break;
    }
    case 0xbb: { // tyx imp
      if(cpu->xf) {
        cpu->x = cpu->y & 0xff;
      } else {
        cpu->x = cpu->y;
      }
      interp816_setZN(cpu, cpu->x, cpu->xf);
      break;
    }
    case 0xbc: { // ldy abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_ldy(cpu, low, high);
      break;
    }
    case 0xbd: { // lda abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xbe: { // ldx aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_ldx(cpu, low, high);
      break;
    }
    case 0xbf: { // lda alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_lda(cpu, low, high);
      break;
    }
    case 0xc0: { // cpy imm(x)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, true);
      interp816_cpy(cpu, low, high);
      break;
    }
    case 0xc1: { // cmp idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xc2: { // rep imm(s)
      const uint8_t mask = interp816_readOpcode(cpu);
      interp816_sampleIrq(cpu);
      interp816_setFlags(cpu, interp816_getFlags(cpu) & ~mask);
      break;
    }
    case 0xc3: { // cmp sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xc4: { // cpy dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_cpy(cpu, low, high);
      break;
    }
    case 0xc5: { // cmp dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xc6: { // dec dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(dec)(cpu, low, high);
      break;
    }
    case 0xc7: { // cmp idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xc8: { // iny imp
      if(cpu->xf) {
        cpu->y = (cpu->y + 1) & 0xff;
      } else {
        cpu->y++;
      }
      interp816_setZN(cpu, cpu->y, cpu->xf);
      break;
    }
    case 0xc9: { // cmp imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xca: { // dex imp
      if(cpu->xf) {
        cpu->x = (cpu->x - 1) & 0xff;
      } else {
        cpu->x--;
      }
      interp816_setZN(cpu, cpu->x, cpu->xf);
      break;
    }
    case 0xcb: { // wai imp
      cpu->waiting = true;
      break;
    }
    case 0xcc: { // cpy abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_cpy(cpu, low, high);
      break;
    }
    case 0xcd: { // cmp abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xce: { // dec abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(dec)(cpu, low, high);
      break;
    }
    case 0xcf: { // cmp abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xd0: { // bne rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), !cpu->z);
      break;
    }
    case 0xd1: { // cmp idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xd2: { // cmp idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xd3: { // cmp isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xd4: { // pei dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_pushWordN(cpu, interp816_readWord(cpu, low, high));
      interp816_stackFixE(cpu);
      break;
    }
    case 0xd5: { // cmp dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xd6: { // dec dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      I816_V(dec)(cpu, low, high);
      break;
    }
    case 0xd7: { // cmp ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xd8: { // cld imp
      cpu->d = false;
      break;
    }
    case 0xd9: { // cmp aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xda: { // phx imp
      if(cpu->xf) {
        interp816_pushByte(cpu, (uint8_t)cpu->x);
      } else {
        cpu->cyclesUsed++; // m = 0: 1 extra cycle
        interp816_pushWord(cpu, cpu->x);
      }
      break;
    }
    case 0xdb: { // stp imp
      cpu->stopped = true;
      break;
    }
    case 0xdc: { // jml ial
      const uint32_t p = I816_V(adrIal)(cpu);
      cpu->pc = (uint16_t)p;
      cpu->k = (uint8_t)(p >> 16);
      break;
    }
    case 0xdd: { // cmp abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xde: { // dec abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      I816_V(dec)(cpu, low, high);
      break;
    }
    case 0xdf: { // cmp alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_cmp(cpu, low, high);
      break;
    }
    case 0xe0: { // cpx imm(x)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, true);
      interp816_cpx(cpu, low, high);
      break;
    }
    case 0xe1: { // sbc idx
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdx)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xe2: { // sep imm(s)
      const uint8_t mask = interp816_readOpcode(cpu);
      interp816_sampleIrq(cpu);
      interp816_setFlags(cpu, interp816_getFlags(cpu) | mask);
      break;
    }
    case 0xe3: { // sbc sr
      uint32_t low = 0;
      uint32_t high = I816_V(adrSr)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xe4: { // cpx dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_cpx(cpu, low, high);
      break;
    }
    case 0xe5: { // sbc dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xe6: { // inc dp
      uint32_t low = 0;
      uint32_t high = I816_V(adrDp)(cpu, &low);
      I816_V(inc)(cpu, low, high);
      break;
    }
    case 0xe7: { // sbc idl
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdl)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xe8: { // inx imp
      if(cpu->xf) {
        cpu->x = (cpu->x + 1) & 0xff;
      } else {
        cpu->x++;
      }
      interp816_setZN(cpu, cpu->x, cpu->xf);
      break;
    }
    case 0xe9: { // sbc imm(m)
      uint32_t low = 0;
      uint32_t high = interp816_adrImm(cpu, &low, false);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xea: { // nop imp
      // no operation
      break;
    }
    case 0xeb: { // xba imp
      uint8_t low = cpu->a & 0xff;
      uint8_t high = cpu->a >> 8;
      cpu->a = (low << 8) | high;
      interp816_setZN(cpu, high, true);
      break;
    }
    case 0xec: { // cpx abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_cpx(cpu, low, high);
      break;
    }
    case 0xed: { // sbc abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xee: { // inc abs
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbs)(cpu, &low);
      I816_V(inc)(cpu, low, high);
      break;
    }
    case 0xef: { // sbc abl
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbl)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xf0: { // beq rel
      interp816_doBranch(cpu, interp816_readOpcode(cpu), cpu->z);
      break;
    }
    case 0xf1: { // sbc idy(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdy)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xf2: { // sbc idp
      uint32_t low = 0;
      uint32_t high = I816_V(adrIdp)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xf3: { // sbc isy
      uint32_t low = 0;
      uint32_t high = I816_V(adrIsy)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xf4: { // pea imm(l)
      uint16_t w = interp816_readOpcodeWord(cpu);
      interp816_pushWordN(cpu, w);
      interp816_stackFixE(cpu);
  
      break;
    }
    case 0xf5: { // sbc dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xf6: { // inc dpx
      uint32_t low = 0;
      uint32_t high = I816_V(adrDpx)(cpu, &low);
      I816_V(inc)(cpu, low, high);
      break;
    }
    case 0xf7: { // sbc ily
      uint32_t low = 0;
      uint32_t high = I816_V(adrIly)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xf8: { // sed imp
      cpu->d = true;
      break;
    }
    case 0xf9: { // sbc aby(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAby)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xfa: { // plx imp
      if(cpu->xf) {
        cpu->x = interp816_pullByte(cpu);
      } else {
        cpu->cyclesUsed++; // 16-bit x: 1 extra cycle
        cpu->x = interp816_pullWord(cpu);
      }
      interp816_setZN(cpu, cpu->x, cpu->xf);
      break;
    }
    case 0xfb: { // xce imp
      bool temp = cpu->c;
      cpu->c = cpu->e;
      cpu->e = temp;
      interp816_setFlags(cpu, interp816_getFlags(cpu)); // updates x and m flags, clears upper half of x and y if needed
      break;
    }
    case 0xfc: { // jsr iax
      /* Bus order: the return address (the operand's high byte) is stacked
       * between the two operand fetches. */
      uint8_t lo = interp816_readOpcode(cpu);
      interp816_pushWordN(cpu, cpu->pc);
      interp816_stackFixE(cpu);
      uint16_t adr = lo | (interp816_readOpcode(cpu) << 8);
      interp816_idle(cpu);
      const IrRegs g = { cpu->dp, cpu->sp, cpu->x, cpu->y, cpu->pc, cpu->db, cpu->k, cpu->e, cpu->mf, cpu->xf };
      const unsigned rule = I816_RULES.prog[IR_M_JSRIAX].step[2].rule;   /* the pointer's address rule of the mode program */
      cpu->pc = interp816_readWord(cpu, ir_addr(rule, 0, g, adr, 0), ir_addr(rule, 0, g, adr, 1));
      break;
    }
    case 0xfd: { // sbc abx(r)
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbx)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
    case 0xfe: { // inc abx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAbxW)(cpu, &low);
      I816_V(inc)(cpu, low, high);
      break;
    }
    case 0xff: { // sbc alx
      uint32_t low = 0;
      uint32_t high = I816_V(adrAlx)(cpu, &low);
      interp816_sbc(cpu, low, high);
      break;
    }
  }
}

static bool I816_V(runPending)(Interp816* cpu, int* ret) {
  if(cpu->stopped) { *ret = 1; return true; }

  bool interruptPending = cpu->nmiWanted || cpu->irqWanted;
  if(cpu->waiting) {
    if(!interruptPending) { *ret = 1; return true; }
    cpu->waiting = false;
  }

  if(cpu->nmiWanted) {
    cpu->nmiWanted = false;
    cpu->cyclesUsed = 7;
    I816_V(doInterrupt)(cpu, false);
    *ret = cpu->cyclesUsed;
    return true;
  }
  const bool irqOpen = interp816_irqOpen(cpu);
  cpu->irqSample = 0;
  if(irqOpen && cpu->irqWanted) {
    cpu->irqWanted = false;
    cpu->cyclesUsed = 7;
    I816_V(doInterrupt)(cpu, true);
    *ret = cpu->cyclesUsed;
    return true;
  }
  return false;
}

static int I816_V(runOpcode)(Interp816* cpu) {
  s_imm.cpu = NULL;
  cpu->cyclesUsed = 0;
#ifdef SNESRECOMP_INTERP_PROFILE
  s_interp816_opcodes_run++;
  /* getenv() walks the whole environment block on MSVC (~us) - cache it so
   * the hot path pays a branch, not a CRT call, per interpreted instruction.
   * Same value as getenv, so behaviour is bit-identical. */
  {
    static int s_phase_ms = -1;
    if (s_phase_ms < 0) s_phase_ms = getenv("SNESRECOMP_PHASE_MS") ? 1 : 0;
    if (s_phase_ms) {
      if (++s_pc_sample_skip >= 8) {
          s_pc_sample_skip = 0;
          uint32_t pc = ((uint32_t)cpu->k << 16) | cpu->pc;
          uint32_t h = (pc * 2654435761u) >> (32 - 12);
          s_pc_buckets[h]++;
          s_pc24[h] = pc;
          s_pc_bucket_total++;
      }
    }
  }
#endif
  if(__builtin_expect(interp816_pendingWord(cpu) != 0, 0)) {
    int r;
    if(I816_V(runPending)(cpu, &r)) return r;
  }

  uint8_t opcode = interp816_readOpcode(cpu);
  uint32_t _pcb = ((uint32_t)cpu->k << 16) | (uint16_t)(cpu->pc - 1);
  g_interp816_cur_pc = _pcb;
#ifdef SNES_COSIM
  uint16_t _ain = cpu->a; uint8_t _mf = cpu->mf ? 1 : 0, _xf = cpu->xf ? 1 : 0;
#endif
  cpu->cyclesUsed = cyclesPerOpcode[opcode];
  /* Dev opcode-cost histogram (SNESRECOMP_INTERP_OPCODE_HIST). Measures host
   * ns spent INSIDE doOpcode per opcode, sampled every 64 instructions so the
   * probe itself doesn't skew the number under test. Dumped via
   * interp816_opcode_hist_dump(). No behaviour change. */
#ifdef SNESRECOMP_INTERP_PROFILE
  OPCODE_HIST_BEGIN();
#endif
  for(int i = 0; cpu->idle && i < I816_RULES.idle_after[opcode]; i++) {
    /* Pending now (an NMI, or an IRQ with I clear as it is before this opcode's effect): a request the caller raised
     * during the instruction's cycles. One raised before the instruction is taken instead of it (I816_V(runPending)). */
    if(I816_RULES.idle_irq[opcode] && ir_irq_pending(cpu->nmiWanted, cpu->i, cpu->irqWanted))
      (void)interp816_read(cpu, ((uint32_t)cpu->k << 16) | cpu->pc);
    else
      interp816_idle(cpu);
  }
  I816_V(doOpcode)(cpu, opcode);
  for(int i = 0; cpu->idle && i < I816_RULES.idle_end[opcode]; i++) interp816_idle(cpu);
#ifdef SNESRECOMP_INTERP_PROFILE
  OPCODE_HIST_END(opcode);
#endif
  s_interp816_insns++;
  s_interp816_cycles += (uint64_t)cpu->cyclesUsed;
#if SNESRECOMP_INTERP_PAGE_TALLY
  {
    /* Charge the page the OPCODE stood on (_pcb), not the post-execute PC,
     * so a branch or a jump is attributed to the routine that issued it. */
    const unsigned _pg = (unsigned)((_pcb >> 8) & 0xFFFFu);
    s_interp_page_cycles[_pg] += (uint64_t)cpu->cyclesUsed;
    s_interp_page_insns[_pg]++;
  }
#endif
#ifdef SNES_COSIM
  { I816RingEnt* e = &g_i816_ring[g_i816_ring_head & (I816_RING_N - 1)];
    e->pc = _pcb; e->op = opcode; e->mf = _mf; e->xf = _xf;
    e->a_in = _ain; e->a_out = cpu->a; e->x = cpu->x; e->y = cpu->y;
    g_i816_ring_head++; }
#endif
  return cpu->cyclesUsed;
}

static int I816_V(replayOpcode)(Interp816* cpu) {
#ifdef SNESRECOMP_INTERP_PROFILE
  const uint64_t opcodes_run = s_interp816_opcodes_run;
#endif
  const uint64_t insns = s_interp816_insns, cycles = s_interp816_cycles;
  const uint32_t cur_pc = g_interp816_cur_pc;
#ifdef SNESRECOMP_INTERP_PROFILE
  const uint32_t sample_skip = s_pc_sample_skip;
#endif
#if SNESRECOMP_INTERP_PAGE_TALLY
  const unsigned page = (unsigned)((((uint32_t)cpu->k << 16) | cpu->pc) >> 8) & 0xFFFFu;
  const uint64_t page_cycles = s_interp_page_cycles[page], page_insns = s_interp_page_insns[page];
#endif
#ifdef SNES_COSIM
  const uint64_t ring_head = g_i816_ring_head;
#endif
  const Interp816Imm imm = s_imm;
  cpu->nmiWanted = cpu->irqWanted = false;
  cpu->waiting = cpu->stopped = false;
  const int used = I816_V(runOpcode)(cpu);
  s_imm = imm;
#ifdef SNESRECOMP_INTERP_PROFILE
  s_interp816_opcodes_run = opcodes_run;
#endif
  s_interp816_insns = insns;
  s_interp816_cycles = cycles;
  g_interp816_cur_pc = cur_pc;
#ifdef SNESRECOMP_INTERP_PROFILE
  s_pc_sample_skip = sample_skip;
#endif
#if SNESRECOMP_INTERP_PAGE_TALLY
  s_interp_page_cycles[page] = page_cycles;
  s_interp_page_insns[page] = page_insns;
#endif
#ifdef SNES_COSIM
  g_i816_ring_head = ring_head;
#endif
  return used;
}
