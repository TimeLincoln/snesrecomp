/* sdd1_behavior_bsnes.inc: the S-DD1's bsnes behavior (spec 6.2i), today's code moved out of sdd1.c unchanged. The base variant: a function guarded by
 * SDD1_OVERRIDE_<name> is replaced by a variant that defines the macro before including this file. */

#ifndef SDD1_OVERRIDE_bank_value
/* $4804-$4807 keep bits 0-3 (the 1 MB page) and bit 7 (the LoROM window select) only. */
static uint8_t SDD1_V(bank_value)(uint8_t val) { return val & 0x8f; }
#endif

#ifndef SDD1_OVERRIDE_read_unmapped
/* $4802/$4803 (and any other offset of the window): 0. */
static uint8_t SDD1_V(read_unmapped)(Sdd1* sdd1, uint16_t addr, uint8_t open_bus) { (void)sdd1; (void)addr; (void)open_bus; return 0; }
#endif
