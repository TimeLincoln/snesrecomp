/* signal_wait_bridge.inc: included by interp_bridge.c after sa1_poll_bridge.inc. The signal wait of a lazily synced coprocessor
 * (chip_wait.h): a recognized pure S-CPU wait loop whose volatile reads are all covered by one chip hookup waits for the chip's
 * announcement. Both tiers come here: the compiled back edge (interp_bridge_idle_loop_ff) and the interpreter (bridge_idle_ff_interp).
 * This file names no chip: the cart's hookup table answers which reads are covered, what is stable in them, and runs the chip.
 *
 * The chip is run ONCE, to min(limit, just before its next change of the watched condition) (cart_wait_hold), and reports V, the first S-CPU
 * clock at which a read sees the change. The laps are charged by the idle skip's own path (repeat entry on boards whose chip reads the log)
 * up to min(limit, V); its two-lap margin keeps every skipped read and instruction boundary before V, and the laps that can see the
 * change run for real. The chip is left ahead of the S-CPU by at most those laps (cart->waitAhead). */
#include "chip_wait.h"

typedef struct InterpSwStats { uint64_t calls, waits, laps, held, refused_board, refused_shape, refused_lap, refused_limit, refused_line, refused_zero, interp_seen; } InterpSwStats;
static InterpSwStats s_sw_stats;
void interp_bridge_signal_wait_stats(InterpSwStats *out) { if (out) *out = s_sw_stats; }

/* SNESRECOMP_SIGNAL_WAIT=0 turns the whole wait off (SNESRECOMP_ANNOUNCE_OFF=<chip> turns one hookup off). */
static int sw_enabled(void) {
    static int on = -1;
    if (on < 0) { const char *e = getenv("SNESRECOMP_SIGNAL_WAIT"); on = !(e && e[0] == '0'); }
    return on;
}

/* Whether the board allows the wait at all: a cart with a lazily synced chip, the queue's link on, the idle table loaded. */
static bool sw_board_ok(const CpuState *cpu) {
    Cart *const cart = g_snes ? g_snes->cart : NULL;
    return sw_enabled() && s_idle_loops && !cpu->emulation && cart && !cart->sa1 && cart->twoWay >= 2 && cart->logPublishes &&
        cpu_log_mark && snes_refresh_at_beam();
}

/* Memory only the S-CPU's own code touches: nothing a chip can see or own. */
static int sw_private_adr(uint32_t adr) {
    const uint8_t bank = (uint8_t)(adr >> 16);
    if (bank == 0x7Eu || bank == 0x7Fu) return 1;
    return (bank < 0x40u || (bank >= 0x80u && bank < 0xC0u)) && (uint16_t)adr < 0x2000u;
}

/* The loop's shape: every covered read is "LDA <byte> / AND #imm" (8-bit) with imm inside the hookup's stable mask, and the rest of the lap's
 * bus cycles are private memory (the loop's own code and data in WRAM). `bytes` are the loop's bytes (the ROM image's, or the WRAM copy the
 * idle table matched to it). */
static bool sw_shape_ok(const IdleLoopEntry *e, const IdleLoopCost *c, const uint8_t *bytes) {
    if (!bytes || !c->n_chip || !c->lap_ok) return false;
    for (unsigned i = 0; i < c->n_chip; i++) {
        const unsigned k = c->chip[i].step;
        if (k + 1u >= (unsigned)c->n) return false;
        const IdleLoopStep *rd = &s_idle_loops->steps[e->first_step + k];
        const IdleLoopStep *an = &s_idle_loops->steps[e->first_step + k + 1u];
        if ((rd->op != 0xADu && rd->op != 0xAFu) || rd->width != 1 || an->op != 0x29u || an->len != 2u) return false;
        if ((bytes[an->off + 1u] & (uint8_t)~c->chip[i].mask) != 0) return false;
    }
    for (unsigned k = 0; k < c->lap_n; k++) {
        bool is_chip = false;
        for (unsigned i = 0; i < c->n_chip; i++) if (c->lap_addr[k] == c->chip[i].adr) is_chip = true;
        if (!is_chip && !sw_private_adr(c->lap_addr[k])) return false;
    }
    return true;
}

/* RAM loops (a loop that runs from WRAM, matched by the idle table to its ROM source by comparing the bytes now): the contract of the RAM-code
 * AOT work (designs/ram-code-aot.md). ram_image_at(space, addr) returns the valid compiled or captured RAM image covering addr, or none;
 * ram_region_gen(image) its write generation. A RAM loop may be skipped or parked only while its image is valid and its generation is
 * unchanged since recognition: that is the proof the loop's code has not been modified. Both are stubs until that work lands: no image, so a
 * RAM loop is governed by the byte comparison alone, exactly as before. */
typedef struct RamImage RamImage;
static const RamImage *ram_image_at(int space, uint32_t addr) { (void)space; (void)addr; return NULL; }
static uint64_t ram_region_gen(const RamImage *image) { (void)image; return 0; }
/* The generation seen when the loop at `head` was first recognized with an image: a write since then (the generation moved) refuses the wait
 * and starts the recognition over. True when the loop's code is proven unmodified (or there is no image: the byte comparison stands). */
static bool sw_ram_code_ok(uint32_t head) {
    const RamImage *const image = ram_image_at(0, head);
    if (!image) return true;
    static struct { uint32_t head; uint64_t gen; } seen[8];
    static unsigned next;
    const uint64_t gen = ram_region_gen(image);
    for (unsigned i = 0; i < 8; i++)
        if (seen[i].head == head + 1u) { if (seen[i].gen == gen) return true; seen[i].gen = gen; return false; }
    seen[next & 7u].head = head + 1u; seen[next & 7u].gen = gen; next++;
    return false;
}

/* The wait on a costed lap `c` (c.n_chip covered reads recorded): up to `max_iterations` laps charged, 0 when none. */
static uint64_t sw_core(CpuState *cpu, const IdleLoopEntry *e, const IdleLoopCost *c, uint64_t max_iterations, uint64_t *retry_at) {
    Cart *const cart = g_snes->cart;
    s_sw_stats.calls++;
    const ChipWaitHook *const hook = (const ChipWaitHook *)c->chip[0].hook;
    for (unsigned i = 1; i < c->n_chip; i++) if (c->chip[i].hook != c->chip[0].hook) { s_sw_stats.refused_shape++; return 0; }
    if (!sw_shape_ok(e, c, c->src)) { s_sw_stats.refused_shape++; return 0; }
    if (c->src_ram && !sw_ram_code_ok(c->head)) { s_sw_stats.refused_shape++; return 0; }
    if (g_snes->beamMasterLast < cpu->master_cycles) snes_sync_master_clock(g_snes, cpu->master_cycles);
    const uint64_t limit = idle_loop_limit_ex(cpu, s_lle_master_deadline, 2);   /* the events; the chip is run here, no chip horizon */
    if (!limit) { s_sw_stats.refused_limit++; return 0; }
    if (cart_link_irq_due(cart) != UINT64_MAX) { s_sw_stats.refused_line++; return 0; }   /* an unconsumed line entry: the S-CPU reads it first */
    if (cpu->master_cycles >= limit) { s_sw_stats.refused_limit++; return 0; }
    const uint64_t v = cart_wait_hold(cart, hook, cpu->master_cycles, limit);
    s_sw_stats.held += v != CW_NEVER;
    const uint64_t until = v < limit ? v : limit;
    const uint64_t done = idle_loop_charge(cpu, c, until, max_iterations);
    if (!done) { s_sw_stats.refused_zero++; if (retry_at) *retry_at = until; return 0; }
    s_sw_stats.waits++;
    s_sw_stats.laps += done;
    return done;
}

/* The compiled tier's entry for a loop idle_loop_cost refused: try the chip hookups. Returns the laps charged (0: the caller goes on as before). */
static uint64_t sw_compiled(CpuState *cpu, const IdleLoopEntry *e, const IdleLoopRegs *r, IdleLoopCost *c, uint64_t max_iterations) {
    if (!sw_board_ok(cpu)) { s_sw_stats.refused_board++; return 0; }
    s_idle_cost_chip = 1;
    s_idle_unc_adr = 0;   /* what is left set after this cost is a read no hookup covers */
    const int ok = idle_loop_cost(e, r, c);
    s_idle_cost_chip = 0;
    if (!ok || !c->n_chip) return 0;
    return sw_core(cpu, e, c, max_iterations, NULL);
}
