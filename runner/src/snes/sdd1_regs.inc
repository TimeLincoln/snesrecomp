/* sdd1_regs.inc: the S-DD1 register core ($4800-$4807), compiled once per behavior variant (SDD1_V(name) = sdd1_<name>_<variant>). Included by sdd1.c after the
 * variant's include, which defines SDD1_V(bank_value) and SDD1_V(read_unmapped). Nothing here tests which model runs. */

static uint8_t SDD1_V(read)(Sdd1* sdd1, uint16_t addr, uint8_t open_bus) {
    switch (addr & 0xF) {
        case 0x0: return sdd1->r4800;
        case 0x1: return sdd1->r4801;
        case 0x4: return sdd1->r4804;
        case 0x5: return sdd1->r4805;
        case 0x6: return sdd1->r4806;
        case 0x7: return sdd1->r4807;
        default:  return SDD1_V(read_unmapped)(sdd1, addr, open_bus);
    }
}

static void SDD1_V(write)(Sdd1* sdd1, uint16_t addr, uint8_t val) {
    /* Only log $4800/$4801 (hard/soft enable) — skip noisy $4804-$4807 bank regs */
    if (sdd1_debug_enabled()) {
      static int wr_log_01 = 0;
      uint8_t reg = addr & 0xF;
      if ((reg == 0x0 || reg == 0x1) && wr_log_01 < 30) {
        fprintf(stderr, "[SDD1_WRITE] $480%d=$%02X (raw=$%04X)\n", reg, val, addr);
        wr_log_01++;
      }
    }
    switch (addr & 0xF) {
        case 0x0: sdd1->r4800 = val; break;
        case 0x1:
            sdd1->r4801 = val;
            for (int i = 0; i < 8; i++) {
                bool should_arm = (sdd1->r4800 & sdd1->r4801 & (1u << i)) != 0;
                if (should_arm && !sdd1->cpu_ch[i].armed) {
                    sdd1->cpu_ch[i].armed = true;
                } else if (!should_arm && sdd1->cpu_ch[i].armed) {
                    /* Channel disabled — free any pending decompression buffer */
                    free(sdd1->cpu_ch[i].buf);
                    sdd1->cpu_ch[i].buf = NULL;
                    sdd1->cpu_ch[i].buf_size = 0;
                    sdd1->cpu_ch[i].buf_pos = 0;
                    sdd1->cpu_ch[i].armed = false;
                }
            }
            break;
        case 0x4: sdd1->r4804 = SDD1_V(bank_value)(val); break;
        case 0x5: sdd1->r4805 = SDD1_V(bank_value)(val); break;
        case 0x6: sdd1->r4806 = SDD1_V(bank_value)(val); break;
        case 0x7: sdd1->r4807 = SDD1_V(bank_value)(val); break;
        default:  break;
    }
}
