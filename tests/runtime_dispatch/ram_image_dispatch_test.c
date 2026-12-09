/* RAM image dispatch (designs/ram-code-aot.md section 4): a compiled RAM body runs only while the live bytes equal its image, a low-RAM
 * mirror pc finds the image under its canonical $7E address, a resume row is honored the same way, and a store onto the image makes the
 * next compiled edge leave. Links cpu_state.c with ram_images.c; see known_lle_entry_test.c for the stubbed dependencies. */
#include <stdio.h>
#include <string.h>

#include "cpu_state.h"
#include "ram_images.h"
#include "snes/cart.h"
#include "snes/snes.h"
#include "snes/superfx.h"
#include "snes/sa1.h"

/* cpu_state.c's optional write-state recorder reads the bridge log PC. The
 * production definition lives in interp_bridge.c, which this focused dispatch
 * harness intentionally does not link. */
uint32_t g_interp_wlog_pc24 = 0;
uint8 g_memsel;

static int g_aot_calls;
static uint8 g_aot_pb;
static uint8 g_aot_hrv;
static RecompReturn g_aot_return;
static int g_lle_calls;
static uint32 g_lle_target;
static uint32 g_lle_site;
static uint16 g_lle_restore_s;

int snes_frame_counter;
const char *g_last_recomp_func = "known_lle_entry_test";
uint8 *g_sram;
int g_sram_size;
uint64_t g_apu_pace_cycles_estimate;
Snes *g_snes;
uint8 g_ram[0x20000];
const RamRoutineGuard g_ram_routine_guards[] = {{0}};
const unsigned g_ram_routine_guard_count = 0;

static uint8 g_test_rom[0x400000];

uint8 ReadReg(uint16 reg) { (void)reg; return 0; }
uint16 ReadRegWord(uint16 reg) { (void)reg; return 0; }
uint8 ReadRegOpenBus(uint16 reg, uint8 open_bus) {
    (void)reg;
    return open_bus;
}
void WriteReg(uint16 reg, uint8 value) { (void)reg; (void)value; }
void WriteRegWord(uint16 reg, uint16 value) { (void)reg; (void)value; }
uint8 *RomPtr(uint32 addr) {
    return cart_getRomPtr(g_snes->cart, (uint8)(addr >> 16), (uint16)addr);
}
SuperFx *superfx_create(uint8_t *rom, uint32_t rom_size, uint8_t *ram,
                        uint32_t ram_size) {
    (void)rom; (void)rom_size; (void)ram; (void)ram_size; return NULL;
}
void superfx_destroy(SuperFx *fx) { (void)fx; }
void superfx_reset(SuperFx *fx) { (void)fx; }
/* Cart serialization now consults these, although this LoROM dispatch test
 * never saves a machine and deliberately does not link either subsystem. */
uint32_t snes_saveload_get_version(void) { return 5; }
void superfx_saveload(SuperFx *fx, struct SaveLoadInfo *sli) { (void)fx; (void)sli; }
void superfx_saveload_flight(SuperFx *fx, struct SaveLoadInfo *sli, bool present) { (void)fx; (void)sli; (void)present; }
void superfx_set_link(SuperFx *fx, struct AnnounceChannel *link) { (void)fx; (void)link; }
uint64_t superfx_quiet_until(const SuperFx *fx, uint64_t now) { (void)fx; return now; }
void superfx_sync(SuperFx *fx, uint64_t master_clock) {
    (void)fx; (void)master_clock;
}
bool superfx_lazy_ok(const SuperFx *fx) { (void)fx; return true; }
bool superfx_irq_possible(const SuperFx *fx) { (void)fx; return false; }
uint8_t superfx_cpu_read_io(SuperFx *fx, uint16_t address) {
    (void)fx; (void)address; return 0;
}
void superfx_cpu_write_io(SuperFx *fx, uint16_t address, uint8_t data) {
    (void)fx; (void)address; (void)data;
}
uint8_t superfx_cpu_read_rom(SuperFx *fx, uint32_t address, uint8_t open_bus) {
    (void)fx; (void)address; return open_bus;
}
uint8_t superfx_cpu_read_ram(SuperFx *fx, uint32_t address, uint8_t open_bus) {
    (void)fx; (void)address; return open_bus;
}
void superfx_cpu_write_ram(SuperFx *fx, uint32_t address, uint8_t data) {
    (void)fx; (void)address; (void)data;
}
void debug_on_wram_write_byte(uint32 addr, uint8 old_value, uint8 new_value) {
    (void)addr; (void)old_value; (void)new_value;
}
void debug_on_wram_write_word(uint32 addr, uint16 old_value, uint16 new_value) {
    (void)addr; (void)old_value; (void)new_value;
}

static RecompReturn fake_aot(CpuState *cpu) {
    g_aot_calls++;
    g_aot_pb = cpu->PB;
    g_aot_hrv = cpu->host_return_valid;
    cpu->A++;
    return g_aot_return;
}

const DispatchEntry g_dispatch_table[] = {
    {0x008100u, {fake_aot, NULL, NULL, NULL}, 0},
    {0x7E0100u, {NULL, NULL, NULL, fake_aot}, 0},
    {0x7E2000u, {NULL, NULL, NULL, fake_aot}, 0},
    {0x7E2002u, {NULL, NULL, NULL, fake_aot}, 0},
};
const unsigned g_dispatch_table_count =
    (unsigned)(sizeof g_dispatch_table / sizeof g_dispatch_table[0]);

const AotResumeEntry g_aot_resume_table[] = {{0x7E0100u, 3, fake_aot}, {0x7E2000u, 3, fake_aot}, {0x7E2002u, 3, fake_aot}};
const unsigned g_aot_resume_count = 3;
/* This dispatch fixture probes resume eligibility, not generated prologues.
 * The actual paired-resume/ledger path is exercised by the bridge/game gates. */
void cpu_arm_aot_resume(uint32_t pc, uint16_t s, uint8_t hrv) {
    (void)pc; (void)s; (void)hrv;
}
uint32_t cpu_take_aot_resume(uint16_t *s, uint8_t *hrv) {
    (void)s; (void)hrv; return 0;
}

RecompReturn interp_tier_dispatch_popped_return(
    CpuState *cpu, uint32 target_pc24, uint32 site_pc24,
    uint16 miss_restore_s) {
    g_lle_calls++;
    g_lle_target = target_pc24;
    g_lle_site = site_pc24;
    g_lle_restore_s = miss_restore_s;
    cpu->A += 0x100;
    cpu->S += 2;  /* model the interpreted target consuming its RTS frame */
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

static int check(int cond, const char *what) {
    if (!cond) fprintf(stderr, "FAIL: %s\n", what);
    return cond ? 0 : 1;
}

static const uint8 k_code_a[] = {0xA9, 0x01, 0x85, 0x10, 0x60};   /* LDA #1 ; STA $10 ; RTS */
static const uint8 k_code_b[] = {0xA9, 0x02, 0x85, 0x10, 0x60};
static const RamImageEntry k_entries[] = {
    {0x7E2000u, {NULL, NULL, NULL, fake_aot}},
    {0x7E2002u, {NULL, NULL, NULL, fake_aot}},
};

int main(void) {
    CpuState cpu;
    Snes snes;
    Cart cart;
    uint8 sram[0x8000];
    int fails = 0;

    memset(&snes, 0, sizeof snes);
    memset(&cart, 0, sizeof cart);
    memset(sram, 0, sizeof sram);
    snes.cart = &cart;
    cart.rom = g_test_rom;
    cart.romSize = (int)sizeof g_test_rom;
    cart.ram = sram;
    cart.ramSize = (int)sizeof sram;
    g_snes = &snes;
    g_sram = sram;
    g_sram_size = (int)sizeof sram;
    cpu_state_init(&cpu, g_ram);
    cpu.m_flag = 1;
    cpu.x_flag = 1;
    cpu.emulation = 0;

    ram_images_reset();
    ram_images_set_memory(RCT_WRAM, g_ram, sizeof g_ram);
    const RamImageDesc images[] = {
        {RCT_WRAM, 0x2000u, sizeof k_code_a, ram_image_fnv64(k_code_a, sizeof k_code_a), k_code_a, k_entries, 2},
        /* an overlay that was not compiled: same address, other bytes, no entries */
        {RCT_WRAM, 0x2000u, sizeof k_code_b, ram_image_fnv64(k_code_b, sizeof k_code_b), k_code_b, NULL, 0},
    };

    /* no table loaded: the old FNV guard stays in force (this fixture has none, so a RAM row is refused) */
    fails += check(ram_image_pc_state(0x7E2000u) == -1, "no program table: state -1");

    ram_images_use_program(images, 2);
    g_cpu_ram_image_state = ram_image_pc_state;
    cpu.A = 0;
    g_aot_return = RECOMP_RETURN_NORMAL;

    /* the RAM does not hold the image yet */
    cpu.S = 0x1FF; g_aot_calls = 0; g_lle_calls = 0;
    cpu_dispatch_pc_from(&cpu, 0x7E2000u, 0x1FF, 0xFFFFFFu);
    fails += check(g_aot_calls == 0 && g_lle_calls == 1, "entry with other bytes in RAM runs the interpreter");

    /* the copy loop writes the image (every write path calls the hook first) */
    for (unsigned i = 0; i < sizeof k_code_a; i++) { rct_write(RCT_WRAM, g_ram, 0x2000 + i, 1, k_code_a[i], RCT_P_STORE); g_ram[0x2000 + i] = k_code_a[i]; }
    g_aot_calls = 0; g_lle_calls = 0;
    cpu_dispatch_pc_from(&cpu, 0x7E2000u, 0x1FF, 0xFFFFFFu);
    fails += check(g_aot_calls == 1 && g_lle_calls == 0 && g_aot_pb == 0x7E, "entry with the image bytes in RAM runs the compiled body");
    fails += check(g_aot_calls == 1 && cpu_dispatch_pc_from(&cpu, 0x7E2002u, 0x1FF, 0xFFFFFFu) == g_aot_return && g_aot_calls == 2, "a mid-image row too");

    /* one changed byte: the entry compare fails and the interpreter runs the live bytes; the old image is not run */
    rct_write(RCT_WRAM, g_ram, 0x2001, 1, 2, RCT_P_STORE); g_ram[0x2001] = 2;
    g_aot_calls = 0; g_lle_calls = 0; cpu.S = 0x1FF;
    cpu_dispatch_pc_from(&cpu, 0x7E2000u, 0x1FF, 0xFFFFFFu);
    fails += check(g_aot_calls == 0 && g_lle_calls == 1, "a changed byte falls back to the interpreter");
    fails += check(ram_image_pc_state(0x7E2000u) == 0, "state 0 after the change (the overlay owns no compiled body)");

    /* same value written back: the generation moved, the one memcmp says valid again */
    rct_write(RCT_WRAM, g_ram, 0x2001, 1, 1, RCT_P_STORE); g_ram[0x2001] = 1;
    g_aot_calls = 0; cpu.S = 0x1FF;
    cpu_dispatch_pc_from(&cpu, 0x7E2000u, 0x1FF, 0xFFFFFFu);
    fails += check(g_aot_calls == 1, "rewriting the bytes re-verifies the image");

    /* low-RAM mirror: image at $7E:0100 reached as $00:0100 and $80:0100 */
    static const uint8 k_low[] = {0xEA, 0xEA, 0x60};
    static const RamImageEntry k_low_entries[] = {{0x7E0100u, {NULL, NULL, NULL, fake_aot}}};
    const RamImageDesc low[] = {{RCT_WRAM, 0x0100u, sizeof k_low, ram_image_fnv64(k_low, sizeof k_low), k_low, k_low_entries, 1}};
    ram_images_use_program(low, 1);
    memcpy(g_ram + 0x100, k_low, sizeof k_low);
    rct_bump_all();
    g_aot_calls = 0; g_lle_calls = 0; cpu.S = 0x1FF;
    cpu_dispatch_pc_from(&cpu, 0x000100u, 0x1FF, 0xFFFFFFu);
    fails += check(g_aot_calls == 1 && g_aot_pb == 0x00, "a $00:0100 entry finds the canonical image row and keeps its own PB");
    fails += check(cpu_aot_resume_fn(&cpu, 0x000100u) == fake_aot && cpu_aot_resume_fn(&cpu, 0x7E0100u) == fake_aot,
                   "a resume row of a valid RAM image is honored, mirror or not");
    fails += check(cpu_aot_resume_pc_may_hit(0x000100u) && cpu_aot_resume_pc_may_hit(0x800100u), "the resume bits cover the mirror banks");
    g_ram[0x101] = 0x55;                                  /* bytes changed behind the hooks (state load): bump */
    rct_bump_all();
    fails += check(cpu_aot_resume_fn(&cpu, 0x7E0100u) == NULL, "a stale image offers no resume row");
    g_ram[0x101] = 0xEA;
    rct_bump_all();
    fails += check(ram_image_pc_state(0x7E0100u) == 1, "low image valid under its canonical address");
    fails += check(ram_image_pc_state(0x000100u) == 1 && ram_image_pc_state(0x800100u) == 1, "the mirror pcs fold to it");
    fails += check(ram_image_pc_state(0x002100u) == -1 || ram_image_pc_state(0x002100u) == 0, "an address outside has no image");

    /* a store onto tracked code asks the compiled code to leave at its next edge */
    g_rct_exit_pending = 0;
    uint64_t due = 12345;
    g_rct_edge_due = &due;
    rct_write(RCT_WRAM, g_ram, 0x0101, 1, 0xEA, RCT_P_STORE);
    fails += check(g_rct_exit_pending == 1 && due == 0, "a store onto an image requests an exit at the next edge and forces the edge");
    g_rct_exit_pending = 0; due = 77;
    rct_write(RCT_WRAM, g_ram, 0x3000, 1, 1, RCT_P_STORE);
    fails += check(g_rct_exit_pending == 0 && due == 77, "a store elsewhere does not");
    g_rct_edge_due = NULL;

    /* a program table with SA-1 images registers them (tracked) without giving WRAM pcs a compiled body */
    static uint8 iram[RCT_IRAM_BYTES];
    ram_images_set_memory(RCT_IRAM, iram, sizeof iram);
    static const uint8 k_sa1[] = {0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0x60};
    const RamImageDesc sa1_images[] = {{RCT_IRAM, 0x0100u, sizeof k_sa1, ram_image_fnv64(k_sa1, sizeof k_sa1), k_sa1, NULL, 0}};
    ram_images_use_program(sa1_images, 1);
    memcpy(iram + 0x100, k_sa1, sizeof k_sa1);
    rct_bump_all();
    fails += check(ram_image_at(RCT_IRAM, 0x102) != NULL && ram_image_pc_state(0x7E0100u) == 0,
                   "an I-RAM image is registered and verified; no WRAM pc has a compiled image");

    if (!fails) puts("ram_image_dispatch_test: ok");
    return fails ? 1 : 0;
}
