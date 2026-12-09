/* sdd1_behavior_mesence.inc: the S-DD1's MesenCE behavior (spec 6.2i), overriding only what differs from the bsnes variant (inherited by including it last).
 * Source: MesenCE Core/SNES/Coprocessors/SDD1/Sdd1.cpp (behavior only). */
#define SDD1_OVERRIDE_bank_value 1
#define SDD1_OVERRIDE_read_unmapped 1

/* $4804-$4807 are stored and read as written (Sdd1.cpp:75-84 Write, 58-65 Read: SelectedBanks[addr & 3] = value); the mapping uses bits 0-3 and 7 as before (Sdd1Mmc.cpp:22,38). */
static uint8_t SDD1_V(bank_value)(uint8_t val) { return val; }

/* $4802/$4803 are not S-DD1 registers: the read goes on to the handler the chip replaced (Sdd1.cpp:67 _cpuRegisterHandler->Read), the S-CPU's register block, whose
 * unimplemented offsets return the open bus (InternalRegisters.cpp:288-290). */
static uint8_t SDD1_V(read_unmapped)(Sdd1* sdd1, uint16_t addr, uint8_t open_bus) { (void)sdd1; (void)addr; return open_bus; }

#include "sdd1_behavior_bsnes.inc"
