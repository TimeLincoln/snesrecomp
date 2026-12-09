#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "cpu_state.h"
#include "cpu_plain_rom_read.h"
#include "snes/cart.h"
#include "snes/snes.h"
#include "snes/superfx.h"
#include "cart_coprocessor_stubs.h"

uint32_t g_interp_wlog_pc24 = 0;
uint32_t g_interp816_cur_pc = 0;
uint8 g_memsel;
int snes_frame_counter;
const char *g_last_recomp_func = "cart_cpu_bus_latch_test";
uint8 *g_sram;
uint8 g_ram[0x20000];
int g_sram_size;
uint64_t g_apu_pace_cycles_estimate;
Snes *g_snes;
const RamRoutineGuard g_ram_routine_guards[] = {{0}};
const unsigned g_ram_routine_guard_count = 0;
const DispatchEntry g_dispatch_table[] = {{0}};
const unsigned g_dispatch_table_count = 0;
const AotResumeEntry g_aot_resume_table[] = {{0}};
const unsigned g_aot_resume_count = 0;
/* No generated continuation is present in this isolated bus fixture. */
void cpu_arm_aot_resume(uint32_t pc, uint16_t s, uint8_t hrv) {
    (void)pc; (void)s; (void)hrv; abort();
}
uint32_t cpu_take_aot_resume(uint16_t *s, uint8_t *hrv) {
    (void)s; (void)hrv; abort();
}

uint8 ReadReg(uint16 reg) { (void)reg; return 0; }
uint16 ReadRegWord(uint16 reg) { (void)reg; return 0; }
uint8 ReadRegOpenBus(uint16 reg, uint8 open_bus) { (void)reg; return open_bus; }
void WriteReg(uint16 reg, uint8 value) { (void)reg; (void)value; }
void WriteRegWord(uint16 reg, uint16 value) { (void)reg; (void)value; }
uint8 *RomPtr(uint32 addr) {
    return cart_getRomPtr(g_snes->cart, (uint8)(addr >> 16), (uint16)addr);
}
uint32_t snes_saveload_get_version(void) { return 0; }
void superfx_saveload(SuperFx *fx, struct SaveLoadInfo *sli) { (void)fx; (void)sli; }
void superfx_saveload_flight(SuperFx *fx, struct SaveLoadInfo *sli, bool present) { (void)fx; (void)sli; (void)present; }
void cx4_saveload(Cx4 *c, struct SaveLoadInfo *sli) { (void)c; (void)sli; }
void dsp1_saveload(Dsp1 *d, struct SaveLoadInfo *sli) { (void)d; (void)sli; }
void sdd1_saveload(Sdd1 *s, struct SaveLoadInfo *sli) { (void)s; (void)sli; }
void sa1_saveload(Sa1 *s, struct SaveLoadInfo *sli) { (void)s; (void)sli; }
void sa1_reset(Sa1 *s) { (void)s; }
void cx4_reset(Cx4 *c) { (void)c; }
void dsp1_reset(Dsp1 *d) { (void)d; }
void sdd1_reset(Sdd1 *s) { (void)s; }
void superfx_reset(SuperFx *f) { (void)f; }
void cpu_trace_offrails(const char *what, uint32_t addr) { (void)what; (void)addr; }
void debug_on_wram_write_byte(uint32 addr, uint8 old_value, uint8 new_value) {
    (void)addr; (void)old_value; (void)new_value;
}
void debug_on_wram_write_word(uint32 addr, uint16 old_value, uint16 new_value) {
    (void)addr; (void)old_value; (void)new_value;
}
void cpu_trace_wram_write_check(CpuState *cpu, uint8 bank, uint16 addr,
                                int off, uint16 old_value, uint16 new_value,
                                int width) {
    (void)cpu; (void)bank; (void)addr; (void)off;
    (void)old_value; (void)new_value; (void)width;
}
RecompReturn interp_tier_dispatch_popped_return(
    CpuState *cpu, uint32 target_pc24, uint32 site_pc24,
    uint16 miss_restore_s) {
    (void)cpu; (void)target_pc24; (void)site_pc24; (void)miss_restore_s;
    return RECOMP_RETURN_NORMAL;
}
RecompReturn interp_tier_run_call(CpuState *cpu, uint32 target_pc24,
                                  uint32 source_pc24) {
    (void)cpu; (void)target_pc24; (void)source_pc24;
    return RECOMP_RETURN_NORMAL;
}
RecompReturn interp_tier_run_call_frame(CpuState *cpu, uint32 target_pc24,
                                        uint32 source_pc24, uint8 frame_size,
                                        uint32 *return_pc24) {
    (void)cpu; (void)target_pc24; (void)source_pc24;
    (void)frame_size; (void)return_pc24;
    return RECOMP_RETURN_NORMAL;
}

static int g_failures;

static void reset_cpu(CpuState *cpu, uint8 *ram) {
    memset(cpu, 0, sizeof(*cpu));
    memset(ram, 0, 0x20000);
    cpu->ram = ram;
}

static void check_int(const char *what, int got, int want) {
    if (got != want) {
        fprintf(stderr, "FAIL: %s got 0x%02x want 0x%02x\n", what, got, want);
        g_failures++;
    }
}

static void exercise(uint8 type, const char *name, uint32_t ram_size) {
    static uint8 rom[0x10000];
    static Snes snes;
    static Cart cart;
    static CpuState cpu;
    static uint8 ram[0x20000];
    char what[96];

    memset(&snes, 0, sizeof snes);
    memset(&cart, 0, sizeof cart);
    reset_cpu(&cpu, ram);
    memset(rom, 0x11, sizeof rom);
    g_snes = &snes;
    snes.cart = &cart;
    cart.snes = &snes;
    cart_load(&cart, type, rom, sizeof rom, (int)ram_size);
    g_sram = cart.ram;
    g_sram_size = (int)ram_size;

    /* ROM read puts a known value on the bus. */
    snprintf(what, sizeof what, "%s ROM byte", name);
    check_int(what, cpu_read8(&cpu, 0x00, 0x8000), 0x11);

    if (ram_size == 0) {
        /* Unmapped window: the read returns the last bus value, and the
         * bus value is unchanged afterwards. */
        cpu.open_bus = 0x5a;
        snprintf(what, sizeof what, "%s $00:6000 open bus", name);
        check_int(what, cpu_read8(&cpu, 0x00, 0x6000), 0x5a);
        snprintf(what, sizeof what, "%s $3F:7FFF open bus", name);
        check_int(what, cpu_read8(&cpu, 0x3f, 0x7fff), 0x5a);
        snprintf(what, sizeof what, "%s $80:6000 open bus", name);
        check_int(what, cpu_read8(&cpu, 0x80, 0x6000), 0x5a);
        snprintf(what, sizeof what, "%s $BF:7FFF open bus", name);
        check_int(what, cpu_read8(&cpu, 0xbf, 0x7fff), 0x5a);
        snprintf(what, sizeof what, "%s latch after unmapped read", name);
        check_int(what, cpu.open_bus, 0x5a);
        cpu.open_bus = 0xc3;
        snprintf(what, sizeof what, "%s word read open bus", name);
        check_int(what, cpu_read16(&cpu, 0x00, 0x6000), 0xc3c3);
        /* Reading ROM afterwards moves the bus to the ROM byte. */
        cpu_read8(&cpu, 0x00, 0x8000);
        snprintf(what, sizeof what, "%s bus follows ROM read", name);
        check_int(what, cpu_read8(&cpu, 0x00, 0x6001), 0x11);
        /* The cartridge itself does not assert on the unmapped address. */
        snprintf(what, sizeof what, "%s cart_read unmapped", name);
        check_int(what, cart_read(&cart, 0x00, 0x6000), 0x00);
    } else {
        /* With RAM mapped the same window reads RAM, not the bus. */
        cart.ram[0] = 0x42;
        cpu.open_bus = 0x5a;
        snprintf(what, sizeof what, "%s mapped RAM wins over open bus", name);
        check_int(what, cpu_read8(&cpu, 0x00, 0x6000), 0x42);
    }
}

/* The ROM page table against the per-access derivation, through the CPU bus: for synthetic plain carts, every bank at page
 * edges and a dense sample, cpu_read8 and cpu_read8_plain_rom give the same value, leave the same open-bus latch and the same
 * cart bus address with the table as with it dropped (the old path). Hardware registers are skipped: they do not depend
 * on the cart. The cycle class of an access is a function of bank and address alone, which the table does not touch. */
static uint8 g_diff_rom[0x600000];

static void diff_one(CpuState *cpu, Cart *cart, uint8 bank, uint16 addr, const char *name) {
    if ((bank <= 0x3f || (bank >= 0x80 && bank <= 0xbf)) && addr >= 0x2000 && addr < 0x6000) return;
    /* $FE-$FF below $8000 with cart RAM on a LoROM map: neither RAM (cpu_sram_offset stops at $FD) nor ROM; the old bus reaches
     * the RomPtr failure there, which this fixture's RomPtr cannot survive. */
    if (cart->ramSize > 0 && cart_is_lorom_map(cart) && bank >= 0xfe && addr < 0x8000) return;
    uint8 value[2], latch[2], plain_value[2] = {0, 0};
    uint32_t bus[2];
    bool plain[2];
    uint8 saved_plain = cart->romPagePlain;
    static uintptr_t saved_bias[2048];
    static uint8 saved_cls[2048];
    memcpy(saved_bias, cart->romPageBias, sizeof saved_bias);
    memcpy(saved_cls, cart->romPageClass, sizeof saved_cls);
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 1) {   /* the old path: no table */
            memset(cart->romPageBias, 0, sizeof cart->romPageBias);
            memset(cart->romPageClass, 0, sizeof cart->romPageClass);
            cart->romPagePlain = 0;
        }
        cpu->open_bus = 0x5a;
        cart->cpuBusAddress = 0xdeadbeef;
        value[pass] = cpu_read8(cpu, bank, addr);
        latch[pass] = cpu->open_bus;
        bus[pass] = cart->cpuBusAddress;
        cpu->open_bus = 0x5a;
        cart->cpuBusAddress = 0xdeadbeef;
        plain[pass] = cpu_read8_plain_rom(cpu, bank, addr, &plain_value[pass]);
        if (plain[pass]) {
            if (cpu->open_bus != plain_value[pass]) { fprintf(stderr, "FAIL: %s plain latch\n", name); g_failures++; }
            if (cart->cpuBusAddress != (((uint32_t)bank << 16) | addr)) { fprintf(stderr, "FAIL: %s plain bus address\n", name); g_failures++; }
        }
    }
    memcpy(cart->romPageBias, saved_bias, sizeof saved_bias);
    memcpy(cart->romPageClass, saved_cls, sizeof saved_cls);
    cart->romPagePlain = saved_plain;
    if (value[0] != value[1] || latch[0] != latch[1] || bus[0] != bus[1] ||
        plain[0] != plain[1] || (plain[0] && plain_value[0] != plain_value[1])) {
        if (g_failures < 40)
            fprintf(stderr, "FAIL: %s $%02x:%04x table value=%02x latch=%02x bus=%06x plain=%d/%02x, old value=%02x latch=%02x "
                    "bus=%06x plain=%d/%02x\n", name, bank, addr, value[0], latch[0], (unsigned)bus[0], plain[0], plain_value[0],
                    value[1], latch[1], (unsigned)bus[1], plain[1], plain_value[1]);
        g_failures++;
    }
}

static void differential(uint8 type, const char *name, uint32_t rom_size, uint32_t ram_size) {
    static Snes snes;
    static Cart cart;
    static CpuState cpu;
    static uint8 ram[0x20000];
    memset(&snes, 0, sizeof snes);
    memset(&cart, 0, sizeof cart);
    reset_cpu(&cpu, ram);
    for (uint32_t i = 0; i < rom_size; i++) g_diff_rom[i] = (uint8)(i * 31u + (i >> 8) * 7u + (i >> 16) + 1u);
    g_snes = &snes;
    snes.cart = &cart;
    cart.snes = &snes;
    cart_load(&cart, type, g_diff_rom, (int)rom_size, (int)ram_size);
    g_sram = cart.ram;
    g_sram_size = (int)ram_size;
    check_int(name, cart.romPagePlain, 1);
    for (unsigned bank = 0; bank < 256; bank++) {
        for (unsigned page = 0; page < 8; page++) {
            static const unsigned pts[] = {0, 1, 0x800, 0x1000, 0x1ffe, 0x1fff};
            for (unsigned i = 0; i < sizeof pts / sizeof pts[0]; i++)
                diff_one(&cpu, &cart, (uint8)bank, (uint16)((page << 13) + pts[i]), name);
        }
        for (unsigned addr = bank & 0x3f; addr < 0x10000; addr += 0x3d1)
            diff_one(&cpu, &cart, (uint8)bank, (uint16)addr, name);
    }
}

int main(void) {
    exercise(CART_HIROM, "HiROM", 0);
    exercise(CART_LOROM, "LoROM", 0);
    exercise(CART_HIROM, "HiROM+RAM", 0x2000);
    differential(CART_LOROM, "LoROM 512K", 0x80000, 0);
    differential(CART_LOROM, "LoROM 3M + RAM", 0x300000, 0x2000);
    differential(CART_HIROM, "HiROM 1M", 0x100000, 0);
    differential(CART_HIROM, "HiROM 4M + RAM", 0x400000, 0x2000);
    differential(CART_EXHIROM, "ExHiROM 6M + RAM", 0x600000, 0x2000);
    differential(CART_EXLOROM, "ExLoROM 5M + RAM", 0x500000, 0x2000);
    if (g_failures) return 1;
    puts("cart_unmapped_read_test: PASS");
    return 0;
}
