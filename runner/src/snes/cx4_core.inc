/* cx4_core.inc: the shared core of the Cx4, compiled once per behavior variant (CX4_V(name) = cx4_<name>_<variant>). Included by cx4.c after the
 * variant's include; the variant's functions (CX4_V(dma), CX4_V(ld_p)) are defined before it. Nothing here tests which model runs. */
static void CX4_V(execute_opcode)(Cx4 *c, uint16_t opcode);

static void CX4_V(execute)(Cx4 *c) {
  if (!cx4_cache(c)) { cx4_halt(c); return; }
  const uint16_t opcode = c->programRAM[c->io.cache.page][c->r.pc];
  if (c->ram_observer)
    c->observer_instruction = c->io.cache.address[c->io.cache.page] + c->r.pc * 2u;
  cx4_advance(c);
  cx4_step(c, CX4_K_FETCH, CX4_L(c, CX4_K_FETCH, 1));
  c->insns++;
  /* bsnes yields to the S-CPU inside step() when the processor's clock has reached its time: the instruction's body runs when the processor is next resumed */
  if (c->time && c->budget <= 0) { c->cont = CX4_CONT_BODY; c->tail_op = opcode; c->cut = 1; return; }
  CX4_V(execute_opcode)(c, opcode);
}

static void CX4_V(main)(Cx4 *c) {
  if (c->cont) {   /* the new core: the step the processor yielded in (bsnes: the thread continues where step() returned, whatever the S-CPU wrote meanwhile) */
    const unsigned cont = c->cont;
    if (cont == CX4_CONT_DMA) { CX4_V(dma)(c); return; }
    c->cont = 0;
    if (cont == CX4_CONT_BODY) { CX4_V(execute_opcode)(c, c->tail_op); return; }
    if (cont == CX4_CONT_CACHE) { c->io.cache.enable = 0; cx4_evlog(c, "cache_end"); return; }
    c->io.suspend.duration = 0; c->io.suspend.enable = 0; return;   /* CX4_CONT_SUSPEND */
  }
  if (c->io.lock) { cx4_step(c, CX4_K_IDLE, CX4_L(c, CX4_K_IDLE, 1)); return; }
  if (c->io.suspend.enable) { cx4_suspend(c); return; }
  if (c->io.cache.enable) {
    if (c->cache_forced) {
      /* fpga: $7F48 refills the selected page from $7F49-$7F4B + $7F4D/$7F4E * 512
       * every time, whatever the cache holds. */
      c->cache_forced = 0;
      cx4_fill_page(c, (c->io.cache.base + (uint32_t)c->io.cache.pb * 512u) & M24, 1);
    } else {
      (void)cx4_cache(c);
    }
    return;
  }
  if (c->io.dma.enable) { CX4_V(dma)(c); return; }
  if (c->io.halt) { cx4_step(c, CX4_K_IDLE, CX4_L(c, CX4_K_IDLE, 1)); return; }
  CX4_V(execute)(c);
}

static void CX4_V(execute_opcode)(Cx4 *c, uint16_t opcode) {
  /* shift amounts selected by the 2-bit `ss` field of shifted-ALU opcodes */
  static const uint8_t shifts[4] = {0, 1, 8, 16};

  const unsigned group = (unsigned)(opcode >> 10) & 0x3F;  /* top 6 bits */
  const unsigned sub   = (unsigned)(opcode >> 8) & 0xFF;   /* top 8 bits */
  const unsigned reg   = opcode & M7;
  const unsigned imm8  = opcode & M8;
  const unsigned imm5  = opcode & M5;
  const unsigned sh    = shifts[(opcode >> 8) & M2];
  const int far        = (opcode >> 9) & M1;

  switch (group) {
    case 0x00: case 0x01: return;                       /* NOP */

    case 0x02: insn_jmp(c, (uint8_t)imm8, far, 1); return;
    case 0x03: insn_jmp(c, (uint8_t)imm8, far, c->r.z); return;   /* EQ */
    case 0x04: insn_jmp(c, (uint8_t)imm8, far, c->r.c); return;   /* GE */
    case 0x05: insn_jmp(c, (uint8_t)imm8, far, c->r.n); return;   /* MI */
    case 0x06: insn_jmp(c, (uint8_t)imm8, far, c->r.v); return;   /* VS */

    case 0x07:                                          /* WAIT */
      if (!c->io.bus.enable) return;
      cx4_step(c, CX4_K_WAIT, c->io.bus.pending);
      return;

    case 0x08: return;                                  /* NOP */

    case 0x09:                                          /* SKIP <flag> */
      switch (sub) {
        case 0x24: insn_skip(c, opcode & M1, c->r.v); return;
        case 0x25: insn_skip(c, opcode & M1, c->r.c); return;
        case 0x26: insn_skip(c, opcode & M1, c->r.z); return;
        case 0x27: insn_skip(c, opcode & M1, c->r.n); return;
        default: return;
      }

    case 0x0A: insn_jsr(c, (uint8_t)imm8, far, 1); return;
    case 0x0B: insn_jsr(c, (uint8_t)imm8, far, c->r.z); return;
    case 0x0C: insn_jsr(c, (uint8_t)imm8, far, c->r.c); return;
    case 0x0D: insn_jsr(c, (uint8_t)imm8, far, c->r.n); return;
    case 0x0E: insn_jsr(c, (uint8_t)imm8, far, c->r.v); return;

    case 0x0F: cx4_pull(c); cx4_step(c, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2)); return;     /* RTS */

    case 0x10: c->r.mar = (c->r.mar + 1) & M24; return; /* INC MAR */
    case 0x11: return;                                  /* NOP */

    case 0x12: alg_sub(c, cx4_read_register(c, (uint8_t)reg),
                       acc_shifted(c, sh)); return;     /* CMPR A<<s,reg */
    case 0x13: alg_sub(c, (uint32_t)imm8, acc_shifted(c, sh)); return;
    case 0x14: alg_sub(c, acc_shifted(c, sh),
                       cx4_read_register(c, (uint8_t)reg)); return;  /* CMP */
    case 0x15: alg_sub(c, acc_shifted(c, sh), (uint32_t)imm8); return;

    case 0x16:
      if (sub == 0x59) { c->r.a = alg_sx(c, sx24(c->r.a, 8)); return; }  /* SXB */
      if (sub == 0x5A) { c->r.a = alg_sx(c, sx24(c->r.a, 16)); return; } /* SXW */
      return;                                           /* NOP */
    case 0x17: return;                                  /* NOP */

    case 0x18:                                          /* LD <dst>,reg */
      switch (sub) {
        case 0x60: c->r.a   = cx4_read_register(c, (uint8_t)reg); return;
        case 0x61: c->r.mdr = cx4_read_register(c, (uint8_t)reg); return;
        case 0x62: c->r.mar = cx4_read_register(c, (uint8_t)reg); return;
        case 0x63: CX4_V(ld_p)(c, opcode); return;     /* LD P,src: a behavior variant (cx4_behavior_*.inc) */
        default: return;
      }

    case 0x19:                                          /* LD <dst>,imm */
      switch (sub) {
        case 0x64: c->r.a   = (uint32_t)imm8; return;
        case 0x65: c->r.mdr = (uint32_t)imm8; return;
        case 0x66: c->r.mar = (uint32_t)imm8; return;
        case 0x67: c->r.p   = (uint16_t)imm8; return;
        default: return;
      }

    case 0x1A:                                          /* RDRAM n,A */
      if (sub <= 0x6A) { insn_rdram(c, sub - 0x68, c->r.a); return; }
      return;
    case 0x1B:                                          /* RDRAM n,imm */
      if (sub <= 0x6E) { insn_rdram(c, sub - 0x6C, c->r.dpr + imm8); return; }
      return;

    case 0x1C: insn_rdrom(c, c->r.a); return;           /* RDROM A */
    case 0x1D: insn_rdrom(c, opcode & M10); return;     /* RDROM imm */
    case 0x1E: return;                                  /* NOP */

    case 0x1F:
      if (sub == 0x7C) {                                /* LD PL,imm */
        c->r.p = (uint16_t)((c->r.p & ~0xFFu) | imm8) & M15;
        return;
      }
      if (sub == 0x7D) {                                /* LD PH,imm (7 bits) */
        c->r.p = (uint16_t)((c->r.p & 0xFFu) |
                            ((uint32_t)(opcode & M7) << 8)) & M15;
        return;
      }
      return;                                           /* NOP */

    case 0x20: c->r.a = alg_add(c, acc_shifted(c, sh),
                                cx4_read_register(c, (uint8_t)reg)); return;
    case 0x21: c->r.a = alg_add(c, acc_shifted(c, sh), (uint32_t)imm8); return;
    case 0x22: c->r.a = alg_sub(c, cx4_read_register(c, (uint8_t)reg),
                                acc_shifted(c, sh)); return;   /* SUBR */
    case 0x23: c->r.a = alg_sub(c, (uint32_t)imm8, acc_shifted(c, sh)); return;
    case 0x24: c->r.a = alg_sub(c, acc_shifted(c, sh),
                                cx4_read_register(c, (uint8_t)reg)); return;
    case 0x25: c->r.a = alg_sub(c, acc_shifted(c, sh), (uint32_t)imm8); return;

    case 0x26: c->r.mul = alg_mul(c->r.a,
                                  cx4_read_register(c, (uint8_t)reg)); return;
    case 0x27: c->r.mul = alg_mul(c->r.a, (uint32_t)imm8); return;

    case 0x28: c->r.a = alg_xnor(c, acc_shifted(c, sh),
                                 cx4_read_register(c, (uint8_t)reg)); return;
    case 0x29: c->r.a = alg_xnor(c, acc_shifted(c, sh), (uint32_t)imm8); return;
    case 0x2A: c->r.a = alg_xor(c, acc_shifted(c, sh),
                                cx4_read_register(c, (uint8_t)reg)); return;
    case 0x2B: c->r.a = alg_xor(c, acc_shifted(c, sh), (uint32_t)imm8); return;
    case 0x2C: c->r.a = alg_and(c, acc_shifted(c, sh),
                                cx4_read_register(c, (uint8_t)reg)); return;
    case 0x2D: c->r.a = alg_and(c, acc_shifted(c, sh), (uint32_t)imm8); return;
    case 0x2E: c->r.a = alg_or(c, acc_shifted(c, sh),
                               cx4_read_register(c, (uint8_t)reg)); return;
    case 0x2F: c->r.a = alg_or(c, acc_shifted(c, sh), (uint32_t)imm8); return;

    /* The register-sourced shift count goes through an n5 parameter in the
     * reference, so only the low 5 bits select the distance. Passing the full
     * 24-bit register value here would make every count > 24 collapse to 0
     * (via the `s > 24` clamp) and silently produce a no-op shift. */
    case 0x30: c->r.a = alg_shr(c, c->r.a,
                   cx4_read_register(c, (uint8_t)reg) & M5); return;
    case 0x31: c->r.a = alg_shr(c, c->r.a, imm5); return;
    case 0x32: c->r.a = alg_asr(c, c->r.a,
                   cx4_read_register(c, (uint8_t)reg) & M5); return;
    case 0x33: c->r.a = alg_asr(c, c->r.a, imm5); return;
    case 0x34: c->r.a = alg_ror(c, c->r.a,
                   cx4_read_register(c, (uint8_t)reg) & M5); return;
    case 0x35: c->r.a = alg_ror(c, c->r.a, imm5); return;
    case 0x36: c->r.a = alg_shl(c, c->r.a,
                   cx4_read_register(c, (uint8_t)reg) & M5); return;
    case 0x37: c->r.a = alg_shl(c, c->r.a, imm5); return;

    case 0x38:                                          /* ST reg,<src> */
      if (sub == 0xE0) { cx4_write_register(c, (uint8_t)reg, c->r.a); return; }
      if (sub == 0xE1) { cx4_write_register(c, (uint8_t)reg, c->r.mdr); return; }
      return;
    case 0x39: return;                                  /* NOP */

    case 0x3A:                                          /* WRRAM n,A */
      if (sub <= 0xEA) { insn_wrram(c, sub - 0xE8, c->r.a); return; }
      return;
    case 0x3B:                                          /* WRRAM n,imm */
      if (sub <= 0xEE) { insn_wrram(c, sub - 0xEC, c->r.dpr + imm8); return; }
      return;

    case 0x3C: {                                        /* SWAP A,Rn */
      const unsigned n = opcode & M4;
      const uint32_t t = c->r.a;
      c->r.a = c->r.gpr[n];
      c->r.gpr[n] = t;
      return;
    }
    case 0x3D: return;                                  /* NOP */
    case 0x3E:                                          /* CLEAR */
      c->r.a = 0; c->r.p = 0; c->r.ram = 0; c->r.dpr = 0;
      return;
    case 0x3F: cx4_halt(c); return;                     /* HALT */

    default: return;
  }
}
