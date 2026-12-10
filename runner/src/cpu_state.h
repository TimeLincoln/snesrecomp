#pragma once

/*
 * snesrecomp v2 runtime CpuState.
 *
 * The single mutable container for 65816 register + flag state at
 * runtime. Every v2-recompiled function takes `CpuState *cpu` as its
 * sole parameter and mutates `cpu->A`, `cpu->X`, etc., directly. No
 * return values, no per-function locals masquerading as registers.
 *
 * REPLACES v1's per-function locals + decode-time M/X metadata fiction
 * + struct-packed return types (RetAY, RetY, PairU16, HdmaPtrs, etc.).
 *
 * v2 hand-written runtime bodies (NMI/IRQ entry, PPU/DMA orchestration,
 * etc.) keep working because `cpu->ram` aliases `g_ram` and existing
 * `g_ram[addr]` reads/writes from those bodies see the same bytes the
 * recompiled code sees.
 *
 * `m_flag` / `x_flag` / `emulation` are mirrors of P bits 5, 4, and the
 * E flag respectively. They're carried as their own slots so codegen
 * doesn't have to re-decode P every memory access; `RepFlags` /
 * `SepFlags` keep them in sync with `P` on every update.
 */

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional game hook for title-specific WRAM window tracking. The interpreter
 * updates g_interp816_cur_pc before each opcode; AOT writes leave it at zero. */
typedef void (*CpuStageWindowStoreHook)(uint32_t ram_off, uint32_t pc24);
extern uint32_t g_interp816_cur_pc;
void cpu_set_stage_window_store_hook(CpuStageWindowStoreHook hook);

/* Canonical flat g_ram offset for full WRAM and its low-bank mirrors.
 * Returns -1 when the address is not WRAM. Keep every runtime observer on
 * this helper so tracing and memory access cannot disagree about aliases. */
static inline int32_t cpu_wram_offset(uint8 bank, uint16 addr) {
    if (bank == 0x7E) return (int32_t)addr;
    if (bank == 0x7F) return 0x10000 + (int32_t)addr;
    if (addr < 0x2000 &&
        (bank <= 0x3F || (bank >= 0x80 && bank <= 0xBF))) {
        return (int32_t)addr;
    }
    return -1;
}

/*
 * Is pc24 a plausible place to RESUME execution?
 *
 * A frame-model host keeps its own guest execution cursor between frames, and
 * that cursor is host state no guest snapshot carries. When it is lost — a
 * state load that skipped the game's extra chunk, a rollback restore before
 * the residue carried it — the host resumes on whatever was left behind, and
 * the guest wedges somewhere unrelated with no error. Measured in this port
 * as a netplay follower sitting at reset PPU state (inidisp=$80) while its
 * sim tick kept advancing. psxrecomp guards the same cursor with
 * rb_resume_pc_ok(); this is the SNES shape of that test.
 *
 * Deliberately permissive: it rejects what CANNOT be code, not everything
 * unusual. A false reject would refuse a legitimate resume, which is worse
 * than the miss it is trying to catch.
 */
static inline int cpu_pc24_resumable(uint32_t pc24) {
    uint8 bank = (uint8)((pc24 >> 16) & 0xFF);
    uint16 addr = (uint16)(pc24 & 0xFFFF);
    if (pc24 == 0)
        return 0;                       /* the "never booted" sentinel */
    if (cpu_wram_offset(bank, addr) >= 0)
        return 1;                       /* WRAM and its low-bank mirrors */
    /* MMIO / expansion window is readable but is not code. */
    if (addr >= 0x2000 && addr < 0x6000 &&
        (bank <= 0x3F || (bank >= 0x80 && bank <= 0xBF)))
        return 0;
    /* The vector table itself is data; resuming there means executing it. */
    if ((bank == 0x00 || bank == 0x80) && addr >= 0xFFE0)
        return 0;
    return 1;                           /* ROM window, SRAM window, HiROM */
}

/* ── Register / flag state ─────────────────────────────────────────────── */

typedef struct CpuState {
    /* Accumulator and index registers. Stored as 16-bit always; the
     * M / X flags govern semantic width when codegen reads/writes them.
     * In M=1 mode only the low byte is semantically live, but the high
     * byte is preserved verbatim across 8-bit ops — it's still part of
     * the 16-bit accumulator and surfaces under XBA / TDC / PHA-16.
     *
     * NOTE: there is no separate `B` field. The byte the 65816 calls B
     * is by definition `(A >> 8) & 0xFF`. A previous shadow `B` field
     * went stale on every 16-bit LDA and produced silent XBA bugs
     * (Layer-3 stripe corruption — see TROUBLESHOOTING.md). Reads of
     * "B" route through the cpu_read_b() helper below or `(A >> 8)`
     * inline; nothing ever writes B as separate state. */
    uint16 A;
    uint16 X;
    uint16 Y;

    /* Stack and direct-page pointers, bank registers. */
    uint16 S;
    uint16 D;
    uint8  DB;
    uint8  PB;

    /* Option-1 cpu->S return-frame ABI (see docs/MULTI_TIER.md). NON-ZERO
     * when the current function was entered via a direct generated JSR/JSL
     * C call (a paired host-C caller exists and pushed a matching return
     * frame on cpu->S) — and the value IS the pushed frame size in bytes:
     * 2 for a JSR-paired caller, 3 for a JSL-paired caller. 0 when entered
     * via cpu_dispatch_pc_from / PEI-RTL trampoline / interrupt / dynarec
     * (no proven paired host caller). Each function captures it into a
     * local `_hrv` at entry; the caller sets it right before every invoke
     * (direct JSR call -> 2, JSL -> 3; tail JMP/JML -> propagate the
     * caller's _hrv; dispatch -> 0). RTS/RTL may return RECOMP_RETURN_NORMAL
     * only when _hrv!=0 AND the stack was balanced at entry (cpu->S ==
     * _entry_s); otherwise it dispatches on the popped PC24. The frame-size
     * payload exists for cpu_unresolved_abandon_balanced(): at an
     * unresolved control transfer there is no RTS/RTL op to take a static
     * frame size from, so the abandon path pops the caller's frame by the
     * size the caller actually pushed. The legacy boolean value 1 is
     * INVALID — every setter must write 0/2/3. */
    uint8  host_return_valid;

    /* Status register P (full byte). Individual bit mirrors below for
     * codegen efficiency — they MUST be kept in sync via the helpers
     * declared below (or RepFlags / SepFlags / SetFlag IR ops). */
    uint8  P;

    /* Mirrors of P bits 5 and 4 plus the E flag. 1 = 8-bit width. */
    uint8  m_flag;
    uint8  x_flag;
    uint8  emulation;

    /* Per-flag bit mirrors. v2 codegen reads/writes `cpu->_flag_C`
     * etc. directly (rather than masking P each access). They MUST be
     * kept in sync with `P` via cpu_p_to_mirrors / cpu_mirrors_to_p
     * on every operation that updates P (REP/SEP/PLP/RTI). */
    uint8  _flag_N;
    uint8  _flag_V;
    uint8  _flag_Z;
    uint8  _flag_C;
    uint8  _flag_I;
    uint8  _flag_D;

    /* Last value driven on the CPU data bus. Unmapped reads return this
     * latch, and every byte read or written replaces it. */
    uint8  open_bus;

    /* RAM. Points at the runtime's `g_ram[]` 128KB region — same bytes
     * the existing hand-written runtime reads/writes. v2 codegen will
     * issue cpu_readN / cpu_writeN against this pointer so DB / D / S
     * / PB-relative addressing all resolve through the cpu_ helpers. */
    uint8 *ram;

    /* Axis-2 cycle accounting (docs/validation/accuracy-history.md). Cumulative 65816
     * CPU (bus) cycles, charged by the v2 emitter as a per-block integer
     * constant (recompiler/snes_cycles.py is the authority; the interp816
     * reference + bsnes hook validate it). One add per block — near-free, the
     * "cheap inline accounting" of the anchors-not-lockstep model. Nothing
     * reads it yet, so adding it is behavior-identical; once validated against
     * bsnes it can drive APU pacing (Axis 5 off-cue) and H/V derivation. */
    uint64_t cycles;

    /* Axis-5 off-cue: cumulative SNES MASTER clocks (21.47727 MHz), the
     * region-weighted companion to `cycles`. Each block charges its CPU-cycle
     * contribution multiplied by the code region's access speed (6 fast /
     * 8 slow / 12 xslow; memsel-aware for $80-FF), per recompiler/snes_cycles.py
     * region_speed(). Unlike `cycles` (bus cycles, validated vs bsnes), this is
     * elapsed *time* in master clocks — the correct unit to pace the SPC700,
     * which runs in its own clock domain. rtl_accumulate_apu_catchup() converts
     * the per-touch delta to SPC cycles (x 1.024MHz / 21.477MHz), REPLACING the
     * old +256-main-cycles-per-APU-touch synthetic estimate (the off-cue root).
     * Charged in the same one-add-per-block spot as `cycles` (near-free). */
    uint64_t master_cycles;
} CpuState;

/* NB: NLR pending-skip state is intentionally NOT a CpuState field.
 * It's declared as a function-local `RecompReturn _pending_skip` at
 * the top of every emitted v2 function — see emit_function.py. NLR
 * skip is C control-flow state, not 65816 hardware state, and a
 * prior `cpu->pending_skip` field on CpuState produced layout/
 * aliasing weirdness around the cpu pointer that masked the bug
 * the dynamic auditor was supposed to characterize. The local
 * variable is invisible to unrelated runtime helpers, can be kept
 * in a register by the optimizer, and matches the actual lifetime
 * of the signal (only meaningful within the currently executing
 * generated function).
 */

/* Read the B byte of the 16-bit accumulator. Always equals the high
 * byte of A; provided as a helper so call sites read intent rather
 * than reaching into A bits directly. There is no `cpu_write_b` — the
 * way to "write B" on real hardware is XBA (or TCD/TDC), and those
 * route through full-A arithmetic. */
static inline uint8 cpu_read_b(const CpuState *cpu) {
    return (uint8)((cpu->A >> 8) & 0xFF);
}

/* ── Non-local return signaling ────────────────────────────────────────
 *
 * Some 65816 functions implement "return-to-grandparent" via the
 * stack-discard idiom:
 *     PLA          ; pop own JSR return PC low
 *     PLA          ; pop own JSR return PC high
 *     ...          ; (or 3 PLAs for JSL/RTL)
 *     RTS          ; now pops grandparent's return PC
 *
 * In v2 codegen, JSR/JSL/RTS/RTL don't push or pop return-PC bytes on
 * the simulated SNES stack — those are tracked purely via C call
 * frames. So translating PLA literally as `cpu->S += 1; A = ram[S]`
 * would consume bytes that belong to AN ANCESTOR'S stack frame and
 * leave the SNES S register drifted (root cause of "DB=$C0 at
 * ProcessGameMode entry" 2026-05-02).
 *
 * Instead, the v2 ABI returns a small enum: NORMAL means "RTS to
 * immediate caller"; SKIP_N means "skip N additional levels of C
 * return" (i.e., the asm RTS would have unwound past N JSR frames).
 *
 * Callsite contract (emitted by codegen):
 *     RecompReturn _r = Callee(cpu);
 *     if (_r != RECOMP_RETURN_NORMAL) {
 *         return (RecompReturn)((int)_r - 1);
 *     }
 *
 * SKIP_N is set by NLR-pattern blocks via `cpu->pending_skip` (below);
 * the next Return op consumes it. */
typedef enum RecompReturn {
    RECOMP_RETURN_NORMAL = 0,
    RECOMP_RETURN_SKIP_1 = 1,
    RECOMP_RETURN_SKIP_2 = 2,
    RECOMP_RETURN_SKIP_3 = 3,
} RecompReturn;

/* ── Typed register access ────────────────────────────────────────────────
 *
 * The 65816 accumulator/index registers carry semantic width via M/X
 * flags. The hardware contracts:
 *   - A (m=1):  ops touch only A.low; A.high (= B) is preserved.
 *   - A (m=0):  ops touch full 16 bits.
 *   - X/Y (x=1): ops touch only the low byte; the high byte is FORCED
 *                to 0 on write (hw contract — distinct from A).
 *   - X/Y (x=0): full 16-bit.
 *
 * Use the typed helpers below at every codegen site that reads or
 * writes A/X/Y. The function name encodes the width explicitly:
 *
 *   cpu_read_a8 / a16 / x8 / x16 / y8 / y16     (bare-width readers)
 *   cpu_write_a8 / a16 / x8 / x16 / y8 / y16    (bare-width writers)
 *   cpu_read_a_m  / x_x  / y_x                   (M/X-flag dispatching reads)
 *   cpu_write_a_m / x_x  / y_x                   (M/X-flag dispatching writes)
 *
 * Why typed helpers instead of raw `cpu->A`:
 *   1. The READ TYPE forces the caller to think about width. A bare
 *      `cpu->A` returns 16 bits even in M=1 contexts; the caller can
 *      forget to mask, and the bug only surfaces when the high byte
 *      happens to be non-zero (the SMW XBA stale-shadow class).
 *   2. The WRITE semantics differ between A (preserve high) and X/Y
 *      (zero high). Encoding it in the helper name removes the foot-gun
 *      of a contributor copy-pasting the wrong shape.
 *   3. M/X-flag dispatch lives in ONE place (the helper) rather than
 *      inline at every emit site. If a future hardware nuance is
 *      discovered, it lands in the helper and every site picks it up.
 */

/* ── A-register typed access ── */

static inline uint8  cpu_read_a8(const CpuState *cpu) {
    return (uint8)(cpu->A & 0xFF);
}
static inline uint16 cpu_read_a16(const CpuState *cpu) {
    return cpu->A;
}
/* M-flag-driven read. Returns A.low zero-extended in m=1, full A in m=0.
 * Matches what `LDA` would observe when reading the accumulator at the
 * current width. */
static inline uint16 cpu_read_a_m(const CpuState *cpu) {
    return cpu->m_flag ? (uint16)cpu_read_a8(cpu) : cpu_read_a16(cpu);
}

/* 8-bit A write — preserve high byte (= B). 65816 hw contract: in M=1
 * mode, ops on A leave the high half untouched (XBA / TDC observe the
 * preserved value). Distinct from cpu_write_x8 which ZEROS the high. */
static inline void cpu_write_a8(CpuState *cpu, uint8 v) {
    cpu->A = (uint16)((cpu->A & 0xFF00) | (uint16)v);
}
static inline void cpu_write_a16(CpuState *cpu, uint16 v) {
    cpu->A = v;
}
/* M-flag-driven write. 8-bit semantics in m=1 (preserve high), full
 * 16-bit in m=0. Caller passes a 16-bit value; we mask in m=1. */
static inline void cpu_write_a_m(CpuState *cpu, uint16 v) {
    if (cpu->m_flag) cpu_write_a8(cpu, (uint8)(v & 0xFF));
    else             cpu_write_a16(cpu, v);
}

/* ── X-register typed access ── */

static inline uint8  cpu_read_x8(const CpuState *cpu) {
    return (uint8)(cpu->X & 0xFF);
}
static inline uint16 cpu_read_x16(const CpuState *cpu) {
    return cpu->X;
}
static inline uint16 cpu_read_x_x(const CpuState *cpu) {
    return cpu->x_flag ? (uint16)cpu_read_x8(cpu) : cpu_read_x16(cpu);
}

/* 8-bit X write — ZEROS high byte (65816 hw contract for x=1). This is
 * the critical difference vs cpu_write_a8 (which preserves high). The
 * historical "8-bit X/Y zero-extend" bug class (snesrecomp 6o, b39e99b)
 * happened because emitters treated X/Y like A and let stale high bytes
 * leak through indexed reads. */
static inline void cpu_write_x8(CpuState *cpu, uint8 v) {
    cpu->X = (uint16)v;
}
static inline void cpu_write_x16(CpuState *cpu, uint16 v) {
    cpu->X = v;
}
static inline void cpu_write_x_x(CpuState *cpu, uint16 v) {
    if (cpu->x_flag) cpu_write_x8(cpu, (uint8)(v & 0xFF));
    else             cpu_write_x16(cpu, v);
}

/* ── Y-register typed access (mirrors X) ── */

static inline uint8  cpu_read_y8(const CpuState *cpu) {
    return (uint8)(cpu->Y & 0xFF);
}
static inline uint16 cpu_read_y16(const CpuState *cpu) {
    return cpu->Y;
}
static inline uint16 cpu_read_y_x(const CpuState *cpu) {
    return cpu->x_flag ? (uint16)cpu_read_y8(cpu) : cpu_read_y16(cpu);
}
static inline void cpu_write_y8(CpuState *cpu, uint8 v) {
    cpu->Y = (uint16)v;  /* x=1 zeros high */
}
static inline void cpu_write_y16(CpuState *cpu, uint16 v) {
    cpu->Y = v;
}
static inline void cpu_write_y_x(CpuState *cpu, uint16 v) {
    if (cpu->x_flag) cpu_write_y8(cpu, (uint8)(v & 0xFF));
    else             cpu_write_y16(cpu, v);
}

/* P-bit positions (matches 65816 hardware). */
#define CPU_P_C  0x01u  /* Carry */
#define CPU_P_Z  0x02u  /* Zero */
#define CPU_P_I  0x04u  /* IRQ disable */
#define CPU_P_D  0x08u  /* Decimal */
#define CPU_P_X  0x10u  /* Index width (1=8-bit) */
#define CPU_P_M  0x20u  /* Memory/A width (1=8-bit) */
#define CPU_P_V  0x40u  /* Overflow */
#define CPU_P_N  0x80u  /* Negative */

/* Sync P <-> mirrors. Codegen calls these whenever P is touched in a
 * way that updates the bit mirrors (REP, SEP, PLP, RTI). */
static inline void cpu_p_to_mirrors(CpuState *cpu) {
    cpu->m_flag  = (cpu->P & CPU_P_M) ? 1 : 0;
    cpu->x_flag  = (cpu->P & CPU_P_X) ? 1 : 0;
    cpu->_flag_C = (cpu->P & CPU_P_C) ? 1 : 0;
    cpu->_flag_Z = (cpu->P & CPU_P_Z) ? 1 : 0;
    cpu->_flag_I = (cpu->P & CPU_P_I) ? 1 : 0;
    cpu->_flag_D = (cpu->P & CPU_P_D) ? 1 : 0;
    cpu->_flag_V = (cpu->P & CPU_P_V) ? 1 : 0;
    cpu->_flag_N = (cpu->P & CPU_P_N) ? 1 : 0;
    /* 65816: with X set the index registers are 8-bit and their high bytes
     * read as zero (SEP #$10, PLP, RTI). 8-bit X/Y writes zero-extend, but a
     * register kept across the switch would otherwise carry its old high byte
     * into the next 16-bit use (e.g. an IRQ handler's REP #$30; PHX). */
    if (cpu->x_flag) { cpu->X &= 0xFFu; cpu->Y &= 0xFFu; }
}

static inline void cpu_mirrors_to_p(CpuState *cpu) {
    cpu->P = (uint8)(
        (cpu->m_flag  ? CPU_P_M : 0) |
        (cpu->x_flag  ? CPU_P_X : 0) |
        (cpu->_flag_C ? CPU_P_C : 0) |
        (cpu->_flag_Z ? CPU_P_Z : 0) |
        (cpu->_flag_I ? CPU_P_I : 0) |
        (cpu->_flag_D ? CPU_P_D : 0) |
        (cpu->_flag_V ? CPU_P_V : 0) |
        (cpu->_flag_N ? CPU_P_N : 0)
    );
}

/* ── Memory access ──────────────────────────────────────────────────────── */

/*
 * Memory helpers map a 24-bit logical address (bank << 16 | abs) onto
 * the runtime's flat `g_ram[0x20000]` according to the existing
 * snesrecomp memory map (see common_rtl.h). They do NOT perform any
 * banking arithmetic of their own beyond what the existing runtime
 * already does — they're a thin shim so the v2 codegen can speak in
 * terms of (bank, abs) without re-implementing the map.
 *
 * Width: 1 byte or 2 bytes (LE).
 *
 * The DB / D / S / PB-relative resolution lives in higher-level
 * helpers added in Phase 5/6 alongside the codegen — for Phase 4 we
 * ship just the raw byte/word read/write primitives.
 */

/* cfg `mod_operand` (docs/MOD_OPERAND.md): the immediate of a declared site
 * as compiled code sees it. `stock` is the ROM's operand, folded in by the
 * emitter; mod_operand.c holds the values mods have given. */
extern unsigned g_snes_mod_operand_active;
uint16 snes_mod_operand_lookup(uint32 pc24, uint16 stock);
static inline uint16 snes_mod_operand(uint32 pc24, uint16 stock) {
    return g_snes_mod_operand_active ? snes_mod_operand_lookup(pc24, stock) : stock;
}

uint8  cpu_read8 (CpuState *cpu, uint8 bank, uint16 addr);
uint16 cpu_read16(CpuState *cpu, uint8 bank, uint16 addr);
void   cpu_write8 (CpuState *cpu, uint8 bank, uint16 addr, uint8  v);
void   cpu_write16(CpuState *cpu, uint8 bank, uint16 addr, uint16 v);

/* Region-paced AOT bus: opt-in region-paced emission accounts for fetch and
 * internal clocks separately, and uses these helpers for supported data/stack
 * accesses. Unsupported instructions retain interpreter ownership. Default
 * aggregate emission does not call them. Only AOT calls the _paced forms; the
 * interpreter's bridge shims use the plain accessors (they account
 * transfers themselves). */
uint32_t  cpu_region_speed(uint32_t adr);
/* Opt-in paced emission credits only its own instruction clocks. The bridge
 * installs this nullable hook to share its existing rollback-safe APU credit;
 * refresh, DMA and interpreted instructions must not call this helper. */
extern void (*g_cpu_aot_master_credit_hook)(CpuState *cpu, uint64 clocks);
void cpu_add_aot_master_cycles(CpuState *cpu, uint64 clocks);
/* The S-CPU's master clock is written ONLY here (designs/log-entry.md; tests/test_master_clock_writers.py greps for any other
 * writer). cpu_clock_charge: clocks spent by an instruction's cycles, a stretch or a stall (the clock goes on by them);
 * cpu_clock_set: the clock jumps (reset, a state load, parked time, a skipped wait). The entry that accounts for the clocks is
 * published through cpu_log_append (snes/cpu_log.h) by the producer that spends them: compiled code charges ahead of its
 * instruction's entries (the instruction is published at its boundary), every other producer appends the entry with the
 * charge. In check builds the clock may lead the published log by the instruction in flight only (cpu_log_check_clock). */
/* The lean entry of a board with no consumer that keeps history (designs/central-queue.md): the charge is the entry (start = the clock before,
 * length = clocks) and moves the frontier, g_frontier (read through cpu_log_frontier in snes/cpu_log.h; a board that publishes real entries
 * has its own frontier, Cart::logEnd). Weak, so any link (a test, generated code) has it. */
__attribute__((weak)) uint64_t g_frontier;
static inline void cpu_clock_charge(CpuState *cpu, uint64_t clocks) { cpu->master_cycles += clocks; g_frontier = cpu->master_cycles; }
static inline void cpu_clock_set(CpuState *cpu, uint64_t clock) { cpu->master_cycles = clock; }
/* cpu_clock_restart: the clock is a different timeline's (reset, a state load, a rewind or rollback load). It sets the clock and,
 * through the hook the runner installs, restarts the S-CPU bus-time log at it: the log, every consumer's cursor and the frontier
 * (cpu_log_restart in snes/cpu_log.h). Nothing is inferred from a backward jump of the entries. cpu_clock_set is for forward
 * moves of the same timeline (parked time, a skipped wait, the refresh stall) and keeps the log. */
extern void (*g_cpu_clock_restart_hook)(uint64_t clock);
static inline void cpu_clock_restart(CpuState *cpu, uint64_t clock) { cpu->master_cycles = clock; if (g_cpu_clock_restart_hook) g_cpu_clock_restart_hook(clock); }
/* A region-paced instruction that stays compiled, at its start: reported as
 * the interpreter reports each of its instructions (g_interp_bridge_pc_hook). */
void cpu_aot_insn_begin(const CpuState *cpu, uint32_t pc16);
/* A compiled instruction's bus cycles, published at its start (interp_bridge.c): `op`, `mx` (bit 1 = M, bit 0 = X), the extras that pick
 * its shape (AOT_X_*: D.l != 0, a page cross, a taken branch), `data` as lo/hi pairs (4 accesses) and `stack` as n_stack addresses in
 * program order, all computed by emitted code from the registers at the start (recompiler/v2/bus_pattern.py). cpu_aot_pub_decode: the
 * instruction's addresses need a read (a pointer): decoded at run time as the interpreter's are. */
void cpu_aot_pub(const CpuState *cpu, uint32_t pc24, unsigned op, unsigned mx, unsigned extras, const uint32_t *data, const uint32_t *stack, unsigned n_stack);
void cpu_aot_pub_decode(const CpuState *cpu, uint32_t pc24);
/* Address rules of the old emitted code above: the interpreter's are the S-CPU unit's mode programs (insn_rules.h ir_addr, ir_stack_push/pull); tests/v2 compare this copy against interp816_decodeStart. */
static inline uint32_t cpu_aot_dpadr(const CpuState *cpu, uint32_t n) {
    if (cpu->emulation && (cpu->D & 0xffu) == 0) return (cpu->D & 0xff00u) | (n & 0xffu);
    return (cpu->D + n) & 0xffffu;
}
/* The stack accesses of one instruction: `n` of them, bit i of `pull` set for a pull, bit i of `native` set for a 65816 addition
 * (which keeps S out of page 1 in emulation mode until the instruction ends). */
static inline void cpu_aot_stack(const CpuState *cpu, unsigned n, unsigned pull, unsigned native, uint32_t *out) {
    uint16_t s = cpu->S;
    for (unsigned i = 0; i < n; i++) {
        const int wrap = cpu->emulation && !((native >> i) & 1u);
        if ((pull >> i) & 1u) { s++; if (wrap) s = (uint16_t)((s & 0xffu) | 0x100u); out[i] = s; }
        else { out[i] = s; s--; if (wrap) s = (uint16_t)((s & 0xffu) | 0x100u); }
    }
}
/* Access capture for the compiled-instruction record (interp_bridge.c, aot_cycle_shapes.h). Nullable and null unless the
 * record is wanted (SNESRECOMP_AOT_LOG_CHECK): each paced access, and each cpu_add_aot_master_cycles call made by emitted
 * code (the precharge, then the dynamic extras), reports itself here (its clocks in `addr`); the helpers' own charges do not. */
enum { CPU_AOT_NOTE_CHARGE = 0, CPU_AOT_NOTE_R8, CPU_AOT_NOTE_R16, CPU_AOT_NOTE_W8, CPU_AOT_NOTE_W16 };
extern void (*g_cpu_aot_note_hook)(CpuState *cpu, unsigned kind, uint8_t bank, uint16_t addr);
/* Called only at architectural boundaries by opt-in paced emission. This
 * reports completion, not elapsed time, and must never credit clocks again. */
extern void (*g_cpu_aot_instruction_boundary_hook)(CpuState *cpu);
void cpu_aot_instruction_boundary(CpuState *cpu);
/* The same boundary for emitted code, which also names the instruction that
 * starts next: pc16 is its low 16 bits, the bank is cpu->PB (as in
 * cpu_aot_insn_begin). Calls the nullable g_cpu_aot_instruction_pc_hook, then the
 * nullable boundary hook (the pc hook sees the finished instruction's clock before
 * the boundary's beam walk). */
extern void (*g_cpu_aot_instruction_pc_hook)(CpuState *cpu, uint32_t pc24);
void cpu_aot_instruction_boundary_at(CpuState *cpu, uint16_t pc16);
/* Refresh settle + the instruction boundary (cpu_state.c): the first call of every region-paced block. */
void cpu_aot_edge_events(CpuState *cpu, uint16_t pc16);
/* The next master clock at which compiled code has anything to do at an instruction edge (rule 6: per-block work is one
 * compare against the next event time). It is the minimum of: the slice deadline, the next DRAM refresh point, the next
 * beam point where the walk stalls the CPU (HDMA/DMA), the IRQ latch, and the clock where the APU's pending credit reaches
 * its flush threshold; 0 (always due) while a per-edge consumer is on (record check, SA-1 log, IRQ line held). Recomputed
 * by cpu_aot_edge_events after it charges what was due, and reset to 0 where an input changes (register access, new
 * deadline, run or bounce entry). The generated block start is only `if (CPU_AOT_EDGE_DUE(cpu)) cpu_aot_edge_events(..)`. */
/* The slow path of the block head (cpu_state.c): cpu_aot_edge_events, then the deadline poll (nonzero = the caller unwinds
 * at this block), then the watchdog. */
int cpu_aot_edge_slow(CpuState *cpu, uint16_t pc16);
extern uint64_t g_cpu_aot_edge_due;
#define CPU_AOT_EDGE_DUE(cpu) __builtin_expect((cpu)->master_cycles >= g_cpu_aot_edge_due, 0)
/* Block mode (designs/central-queue.md, C; Rule 7): the next clock a MERGED block of no-access instructions has to stop at, the same
 * events as g_cpu_aot_edge_due but without the per-instruction consumers (the SA-1's log closes a block as it closed an instruction).
 * 0 = every block takes the per-instruction path (SNESRECOMP_PUBLISH=insn, the check builds, a debug consumer). Reset with it. */
__attribute__((weak)) uint64_t g_cpu_aot_blk_due, g_cpu_aot_blk_irq_due, g_cpu_aot_blk_beam_due;   /* with I set / with I clear (the IRQ line and a chip's quiet horizon bound it) */
/* The interrupt poll the last instruction made (interp_bridge.c irq_poll_i): state 0 none, 1 it saw I clear, 2 it saw I set, at that cycle count. */
__attribute__((weak)) uint64_t g_irq_poll_cycles;
__attribute__((weak)) uint32_t g_irq_poll_state;
#define CPU_AOT_EDGE_RESET() do { g_cpu_aot_edge_due = 0; g_cpu_aot_blk_due = 0; g_cpu_aot_blk_irq_due = 0; g_cpu_aot_blk_beam_due = 0; } while (0)
/* The head of a merged block: no poll of the last instruction is still owed at this boundary (after a CLI/SEI/REP/SEP/PLP the poll saw the
 * old I), and the whole block ends before the next event; the IRQ line only bounds a block that starts with I clear. */
#define CPU_AOT_BLK_FITS(cpu, clocks) __builtin_expect(!(g_irq_poll_state && g_irq_poll_cycles == (cpu)->cycles) && \
    (cpu)->master_cycles + (clocks) < ((cpu)->_flag_I ? g_cpu_aot_blk_due : g_cpu_aot_blk_irq_due), 1)
/* The halts are no part of the block due time on a board whose log can be cut (interp_bridge.c bridge_blk_halts_in_block): a block runs through
 * a DRAM refresh (published in its place), an HDMA point (the halt is placed at its own cycle in the block, s_blk_hdma) and an APU flush
 * (no member reads a port). g_cpu_aot_blk_beam_due is the next beam point where an HDMA can run: a block with any memory access does not run
 * past a transfer that reads or writes work RAM (CPU_AOT_BLK_RAM_HALT), and a plain board's head tells the bridge where the halt is
 * (CPU_AOT_BLK_BEAM, cpu_aot_blk_halt_prep). */
#define CPU_AOT_BLK_BEAM(cpu, clocks) __builtin_expect((cpu)->master_cycles + (clocks) >= g_cpu_aot_blk_beam_due, 0)
bool interp_bridge_hdma_touches_ram(void);
#define CPU_AOT_BLK_RAM_HALT(cpu, clocks) (CPU_AOT_BLK_BEAM(cpu, clocks) && interp_bridge_hdma_touches_ram())
/* One merged instruction of a block: where it is, its opcode and widths (bit 1 = M, bit 0 = X). A block of them has no data or stack
 * access whose address depends on a register, so its pattern is the shape table's cycles from the fetch addresses alone. Entered at the
 * head of a run (generated code), true when the whole block is published and begun; false = nothing was changed beyond closing the
 * previous instruction, take the per-instruction path. */
typedef struct CpuAotBlkInsn { uint32_t pc24; uint8_t op, mx, len; } CpuAotBlkInsn;
bool cpu_aot_blk_enter(CpuState *cpu, const CpuAotBlkInsn *insns, unsigned n);
/* Plain boards (no consumer of the S-CPU's cycles): a merged run's members are not published; what an instruction's begin leaves for the host
 * is left per member only when a host hook wants it (g_cpu_aot_blk_hooks, set where the due times are computed) and once for the last member
 * (the instruction the next boundary's beam walk places events against). */
__attribute__((weak)) uint8_t g_cpu_aot_blk_hooks;
void cpu_aot_blk_member(const CpuState *cpu, uint32_t pc24, unsigned mx);
/* A plain board's merged run with a beam point (an HDMA) possibly inside it, at its head (the registers are those the run starts with): the run's
 * cycles are replayed from them so the halt is placed where the same instructions one by one place it. */
struct CpuAotBlkInsn;
void cpu_aot_blk_halt_prep(const CpuState *cpu, const struct CpuAotBlkInsn *insns, unsigned n);
void cpu_aot_blk_mark(const CpuState *cpu, uint32_t pc16, unsigned n);   /* n: the run's instructions (statistics) */
/* The edge cpu_aot_edge_events last reached: the PB:PC of the instruction that starts there and the clock at it. */
extern uint32_t g_cpu_aot_edge_pc24;
extern uint64_t g_cpu_aot_edge_master;
/* SNESRECOMP_WLOG_ADDR hook for direct-WRAM stores that bypass cpu_write8/16
 * (DMA A-bus writes in snes_write, WMDATA $2180). wa = g_ram offset. */
void wlog_addr_note_direct(uint32_t wa, uint8_t v, const char *via);
/* Optional interp step-ring dump used by the WLOG_ADDR_HALT path; installed
 * by interp_bridge.c at load when that TU is linked, NULL otherwise. */
#include <stdio.h>
extern void (*g_interp_recent_dump_hook)(int n, FILE *out);
uint8  cpu_read8_paced (CpuState *cpu, uint8 bank, uint16 addr);
uint16 cpu_read16_paced(CpuState *cpu, uint8 bank, uint16 addr);
void   cpu_write8_paced (CpuState *cpu, uint8 bank, uint16 addr, uint8  v);
void   cpu_write16_paced(CpuState *cpu, uint8 bank, uint16 addr, uint16 v);

/* ── Interrupt-frame ABI (Option-1 cpu->S model) ────────────────────────── */

/* Model the 65816 hardware interrupt-entry push. Hardware pushes, in order
 * (S decreasing): native = PB, PCH, PCL, P (4 bytes); emulation = PCH, PCL,
 * P (3 bytes). The interpreter/event-loop form preserves the real return PC.
 * The generated host-C wrapper below uses only the bank and P because its RTI
 * restores the frame before returning through the C call structure. */
static inline void cpu_push_interrupt_frame_at(CpuState *cpu, uint32 pc24) {
    /* Interpreter/event-loop callers provide the architectural 24-bit PC so
     * RTI resumes the suspended instruction stream. Materialize P from the
     * generated flag mirrors before placing the real frame on the stack. */
    cpu_mirrors_to_p(cpu);
    if (!cpu->emulation) {
        cpu_write8(cpu, 0x00, cpu->S, (uint8)(pc24 >> 16)); cpu->S = (uint16)(cpu->S - 1);
    }
    cpu_write8(cpu, 0x00, cpu->S, (uint8)(pc24 >> 8)); cpu->S = (uint16)(cpu->S - 1);  /* PCH */
    cpu_write8(cpu, 0x00, cpu->S, (uint8)pc24); cpu->S = (uint16)(cpu->S - 1);  /* PCL */
    cpu_write8(cpu, 0x00, cpu->S, cpu->P); cpu->S = (uint16)(cpu->S - 1);
    /* Preserve the interrupted flags in the frame, then enter the handler
     * with IRQ masked and binary arithmetic. RTI restores the saved P. */
    cpu->_flag_I = 1;
    cpu->_flag_D = 0;
    cpu->P = (uint8)((cpu->P | 0x04u) & ~0x08u);
}

/* Hardware interrupt (NMI/IRQ) vector address: the emulation-mode vectors are
 * $FFFA/$FFFE, the native ones $FFEA/$FFEE. */
static inline uint32 cpu_interrupt_vector_address(const CpuState *cpu, int nmi) {
    if (cpu->emulation) return nmi ? 0x00FFFAu : 0x00FFFEu;
    return nmi ? 0x00FFEAu : 0x00FFEEu;
}

/* The hardware interrupt sequence's CPU cycles: 8 in native mode, 7 in
 * emulation mode (PB is not pushed). */
static inline unsigned cpu_interrupt_entry_cycles(const CpuState *cpu) {
    return cpu->emulation ? 7u : 8u;
}

/* The sequence's master clocks, each cycle priced by the region it accesses.
 * Call before the frame is pushed: `pc24` is the address the interrupted
 * stream resumes at, S is still the interrupted stream's. The cycles are a
 * read at PC (the opcode that is not executed), one internal cycle (6), the
 * pushes (PB in native mode only, PCH, PCL, P) at S downward in bank $00 and
 * the two vector bytes. In emulation mode S stays in page 1. */
static inline uint32 cpu_interrupt_entry_clocks(const CpuState *cpu,
                                                uint32 pc24, uint32 vector) {
    uint32 clocks = cpu_region_speed(pc24 & 0xFFFFFFu) + 6u;
    uint16 s = cpu->S;
    for (unsigned n = cpu->emulation ? 3u : 4u; n; n--) {
        clocks += cpu_region_speed(s);
        s = cpu->emulation ? (uint16)(0x0100u | (uint8)(s - 1u)) : (uint16)(s - 1u);
    }
    return clocks + cpu_region_speed(vector & 0xFFFFFFu) +
           cpu_region_speed((vector & 0xFF0000u) | (uint16)(vector + 1u));
}

/* Generated host-C control flow has no runtime PC offset. Its generated RTI
 * pops this frame and returns through C, so the bank value and live P are the
 * only meaningful fields in this wrapper. */
static inline void cpu_push_interrupt_frame(CpuState *cpu) {
    cpu_push_interrupt_frame_at(cpu, (uint32)cpu->PB << 16);
}

/* Model a 65816 hardware JSR's 2-byte return-frame push. Used by game glue
 * that bare-calls a recomp entry point whose body TAIL-dispatches to handlers
 * (host_return_valid=0) — those handlers' terminal RTS pops the *caller's*
 * JSR frame (the hardware main loop did `JSR ProcessGameMode`). When the glue
 * replaces that main loop with a plain host-C call it must push the same
 * 2-byte frame, else the dispatched handler's trampoline-RTS over-pops cpu->S
 * by 2 on every call (SMW's per-frame GameMode dispatch leaked exactly this).
 * PC bytes are placeholders — the trampoline-RTS dispatch-misses on them and
 * miss-restores S to entry_s + 2. Symmetric to cpu_push_interrupt_frame. */
static inline void cpu_push_jsr_return_frame(CpuState *cpu) {
    cpu_write8(cpu, 0x00, cpu->S, 0x00); cpu->S = (uint16)(cpu->S - 1);  /* PCH */
    cpu_write8(cpu, 0x00, cpu->S, 0x00); cpu->S = (uint16)(cpu->S - 1);  /* PCL */
    cpu->host_return_valid = 2;  /* JSR-paired: 2-byte frame */
}

/* Model a 65816 hardware JSL's 3-byte return-frame push for host glue
 * that calls a long subroutine alias directly. The sentinel address is
 * only observed on a trampoline miss; a balanced RTL host-returns before
 * dispatching on it. */
static inline void cpu_push_jsl_return_frame(CpuState *cpu) {
    cpu_write8(cpu, 0x00, cpu->S, 0xFF); cpu->S = (uint16)(cpu->S - 1);  /* PB */
    cpu_write8(cpu, 0x00, cpu->S, 0xFF); cpu->S = (uint16)(cpu->S - 1);  /* PCH */
    cpu_write8(cpu, 0x00, cpu->S, 0xFF); cpu->S = (uint16)(cpu->S - 1);  /* PCL */
    cpu->host_return_valid = 3;  /* JSL-paired: 3-byte frame */
}

/* ── Initialisation ─────────────────────────────────────────────────────── */

/* Initialise `cpu` to a 65816 reset state: emulation=1, P=0x34
 * (M=X=I=1, others clear), S=0x01FC (reset leaves S three below $01FF), D=0, DB=PB=0, A/B/X/Y zero.
 * Caller supplies the ram pointer (typically &g_ram[0]). */
void cpu_state_init(CpuState *cpu, uint8 *ram);

/* The singleton runtime CpuState. Defined alongside g_ram in
 * common_rtl.c. v2-recompiled code passes &g_cpu when it doesn't
 * thread `cpu` explicitly. */
extern CpuState g_cpu;

/* Scoped write-log ring (dev, env SNESRECOMP_WLOG). g_wlog_active is the
 * fast-path gate read at the top of cpu_write8/16; wlog_scope_enter/exit
 * arm/disarm around a function scope (AOT body via RecompStackPush/Pop,
 * interp via interp_tier_dispatch_balanced). See cpu_state.c. */
extern int g_wlog_active;
extern int g_wlog_configured;
int wlog_scope_available(void);
void wlog_scope_enter(const char *tag);
void wlog_scope_exit(void);

/* Live $420D FastROM (MEMSEL) bit, tracked in common_rtl.c WriteReg. Generated
 * blocks in the $80-$FF WS2 mirror banks reference it to weight their Axis-5
 * master-cycle charge (6 fast clocks/access when set, 8 slow when clear); it's
 * declared here so every generated translation unit (which always includes
 * cpu_state.h) can see it. SlowROM games never set it and emit no reference. */
extern uint8_t g_memsel;

/* Diagnostic — generated functions can call this to log entry. */
void cpu_dbg_funcname(const char *name);

/* ── PEI-trampoline dispatch (2026-05-24, narrow detector) ─────────────
 *
 * Codegen emits a trampoline-aware RTS/RTL ONLY for functions flagged
 * by the PEI/PEA/PER detector in emit_function.py. On those functions,
 * when cpu->S != _entry_s at the Return site, _emit_return pops the
 * topmost frame (2 bytes for RTS, 3 for RTL), computes (PB:PC+1), and
 * tail-calls cpu_dispatch_pc(cpu, pc24). The helper binary-searches
 * g_dispatch_table for an entry matching `pc24` and invokes the variant
 * fnptr for the runtime (m,x) flags. If pc24 isn't a known function
 * entry (typically a mid-function PC reached at the bottom of a
 * trampoline chain), the helper returns RECOMP_RETURN_NORMAL and the
 * host C call stack unwinds.
 *
 * The dispatch table is emitted by v2_regen.py at the end of each
 * regen run into `<prefix>_dispatch_v2.c`. Entries are sorted by
 * pc24 for binary search. Each known function boundary has a row holding up
 * to 4 fnptrs (one per exact (m,x) variant); absent bodies remain LLE. */
typedef struct DispatchEntry {
    uint32 pc24;
    /* Indexed by ((m_flag & 1) << 1) | (x_flag & 1):
     *   0 = M0X0, 1 = M0X1, 2 = M1X0, 3 = M1X1.
     * NULL = this exact architectural variant remains authoritative LLE.
     * The row itself still marks pc24 as a known function boundary. */
    RecompReturn (*variant[4])(CpuState *);
    /* Bytes embedded after a JSR/JSL and consumed by this callee.  The
     * interpreter bridge uses this to resume a bounced call at the same
     * continuation the decoder selected for compiled callers. */
    uint8 inline_arg_bytes;
} DispatchEntry;

extern const DispatchEntry g_dispatch_table[];
extern const unsigned       g_dispatch_table_count;

/* RAM-routine guard: a WRAM-resident ($7E/$7F) AOT body is literal recompilation
 * of a snapshot of runtime-generated code. Because WRAM is mutable, dispatch to
 * such a body is permitted ONLY while the live bytes still hash-match the exact
 * snapshot that was recompiled; on any mismatch the runtime falls back to the
 * faithful interpreter floor (which runs whatever the real bytes now are) with
 * a loud log. `hash` is FNV-1a over [pc24, pc24+len) matching the emitter and
 * `ram_routine_hash` in interp_bridge.c. Sorted by pc24 for binary search. */
typedef struct RamRoutineGuard {
    uint32 pc24;
    uint32 len;
    uint32 hash;
} RamRoutineGuard;

/* RAM code images (designs/ram-code-aot.md): the generated tables of RAM-resident code the build knew. One RamImageDesc per image
 * (an overlay that was not compiled has entry_count 0); the entries are the pc24 rows of its compiled bodies (the same functions as
 * the g_dispatch_table rows), canonical $7E/$7F addresses. space is RCT_WRAM/RCT_IRAM/RCT_BWRAM (ram_code_track.h), off the flat
 * offset in that space, hash the FNV-1a 64 of the bytes. Reached through the program module (SnesProgramModule.ram_images). */
typedef struct RamImageEntry {
    uint32_t pc24;
    RecompReturn (*variant[4])(CpuState *);
} RamImageEntry;
typedef struct RamImageDesc {
    uint8_t space;
    uint32_t off;
    uint32_t len;
    uint64_t hash;
    const uint8_t *bytes;
    const RamImageEntry *entries;
    unsigned entry_count;
} RamImageDesc;
/* Set by common_cpu_infra.c to ram_image_pc_state (ram_images.c); NULL in links without it. 1: a compiled image covers this canonical
 * $7E/$7F pc and its live bytes equal it; 0: not (the interpreter runs the live bytes); -1: the program has no image table. */
extern int (*g_cpu_ram_image_state)(uint32_t pc24);

/* $0000-$1FFF of any bank $00-$3F/$80-$BF is the same RAM as $7E:0000-$1FFF; compiled RAM images are keyed by the $7E form. */
static inline int ram_pc_is_mirror(uint32_t pc24) {
    const unsigned bank = (pc24 >> 16) & 0xFF;
    return (bank < 0x40 || (bank >= 0x80 && bank < 0xC0)) && (pc24 & 0xFFFF) < 0x2000;
}
static inline uint32_t ram_pc_canonical(uint32_t pc24) { return ram_pc_is_mirror(pc24) ? (0x7E0000u | (pc24 & 0xFFFFu)) : pc24; }


/* Defined by the generated dispatch_v2.c — ALWAYS, for every game.
 * program_emit.py emits this table unconditionally, using a single
 * { 0xFFFFFFFFu, 0u, 0u } sentinel row when the cfg declares no `ram_routine`,
 * so there is nothing here for the engine to fall back to.
 *
 * Deliberately plain, strong externs: do NOT reintroduce a weak definition or
 * a weak declaration. Both are broken on PE/COFF, in opposite directions:
 *   - a weak DEFINITION of an empty table in the engine WINS over the
 *     generated strong one under mingw's linker, silently disabling every
 *     RAM-routine guard on Windows while ELF kept working — a platform-only
 *     performance cliff with no link error and no wrong output;
 *   - a weak DECLARATION here degrades the generated definition into a COFF
 *     weak external aliased to an unrelated symbol, so nothing defines it and
 *     the link fails outright.
 * A generated tree too old to emit this table is a stale-gen bug and MUST fail
 * loudly at link time (the standing engine<->gen contract: regen all games or
 * the link breaks), never degrade quietly at runtime. */
extern const RamRoutineGuard g_ram_routine_guards[];
extern const unsigned        g_ram_routine_guard_count;

/* Select a statically linked program before entering guest execution. Tables
 * must remain alive for the entire session and be sorted by pc24. Direct calls
 * must belong to the same module; this API does not rewrite compiled calls.
 * Passing NULL restores the original generated program. Never call mid-frame. */
void cpu_select_program(const DispatchEntry *dispatch, unsigned count,
                        const RamRoutineGuard *guards, unsigned guard_count);
/* A code-changing resource without a compiled module must never fall back to
 * the stock table (NULL means stock). Select an intentionally empty program. */
void cpu_select_interpreted_program(void);

uint8 cpu_dispatch_inline_arg_bytes(uint32 pc24);

/* Dispatch on a popped trampoline target. A known row with no exact live M/X
 * body executes through LLE; only an address with no row is a continuation
 * miss.
 * `entry_s_for_miss_restore`: on an unknown-address miss, cpu->S is set to
 * this value before returning RECOMP_RETURN_NORMAL. This prevents the
 * trampoline pop's bytes-consumed effect from leaking cpu->S drift up
 * to the caller. On lookup HIT, the dispatched function runs and its
 * own cpu->S manipulations are preserved (no restore). The trampoline-
 * emit caller in codegen._emit_return passes its function's _entry_s
 * as the restore value, matching what real hw would leave cpu->S at
 * once the trampoline chain bottomed out at the caller's continuation.
 */
RecompReturn cpu_dispatch_pc(CpuState *cpu, uint32 pc24,
                              uint16 entry_s_for_miss_restore);
RecompReturn cpu_dispatch_pc_from(CpuState *cpu, uint32 pc24,
                                  uint16 entry_s_for_miss_restore,
                                  uint32 source_pc24);

/* Runtime-pointer JSR (abs,X) call: paired host-call dispatch of a WRAM
 * handler pointer the static pass cannot enumerate (SM enemy/PLM/eproj AI
 * instruction-list interpreters). Pushes the 2-byte JSR return frame,
 * dispatches the live (m,x) variant (AOT body host-returns through the
 * frame; miss -> interpreter tier via interp_tier_run_call), and leaves the
 * stack balanced so the caller falls through to the post-JSR block. Logged
 * in g_dispatch_log. Emitted by codegen _emit_runtime_dispatch. */
RecompReturn cpu_dispatch_call_pc(CpuState *cpu, uint32 pc24,
                                  uint32 source_pc24);
/* Paired runtime-pointer call whose 2/3-byte hardware return frame is already
 * on cpu->S (e.g. PHK; PEA <ret-1>; JML [ptr]). Runs an AOT target when
 * available, otherwise interprets only the callee until it consumes that
 * frame. The generated caller then resumes its compiled continuation. */
RecompReturn cpu_dispatch_call_pc_pushed(CpuState *cpu, uint32 pc24,
                                         uint32 source_pc24,
                                         uint8 frame_size,
                                         uint32 *return_pc24);

/* Paired-call dispatch for the interpreter bridge AOT-bounce (cpu_state.c): the
 * interp already pushed the frame_size-byte return frame; run the target's live
 * (m,x) variant with hrv=frame_size so it HOST-RETURNS to the bridge instead of
 * re-dispatching on the popped return address (which over-pops when that address
 * is a registered function entry). Returns the callee's value. */
RecompReturn cpu_dispatch_pc_paired(CpuState *cpu, uint32 pc24, uint8 frame_size);

/* Compiled resume (generate --aot-resume, region-paced code): every
 * instruction of a compiled variant is also an entry. The generated
 * g_aot_resume_table lists them, sorted by (pc24, mx), one entry per variant
 * that holds the instruction (the one with the most instructions first); each
 * names a variant whose prologue, when a resume is armed, adopts the suspended
 * frame's entry S and return contract and jumps to that instruction. Empty
 * without the switch. */
typedef struct AotResumeEntry {
    uint32 pc24;
    uint8 mx;  /* ((m & 1) << 1) | (x & 1) at the instruction */
    RecompReturn (*fn)(CpuState *);
    /* Static straight-line run: instructions compiled code executes from this
     * one before it must leave for the interpreter (an instruction the
     * region-paced emitter hands back, a static MMIO access, a call without a
     * body for the live M/X, a transfer out of the variant), capped at 255; 0
     * when the instruction itself leaves. A lower bound: a callee's own run is
     * not added. Not read yet (the resume gate will). */
    uint8 run;
} AotResumeEntry;
extern const AotResumeEntry g_aot_resume_table[];
extern const unsigned g_aot_resume_count;
/* Wait loops the runtime may fast-forward (docs/IDLE_POLL.md, "Table
 * loops"). The recompiler finds them in the ROM bytes (recompiler/v2/idle_loops.py) and
 * emits one IdleLoopTable per program, entries sorted by (rom_offset, mx). A
 * step is one instruction of the loop path, in order from the head. */
#define IDLE_STEP_DP      0x01u  /* +1 cycle when D.l != 0 */
#define IDLE_STEP_XCROSS  0x02u  /* +1 cycle when an 8-bit index crosses a page */
#define IDLE_STEP_INDEX_X 0x04u  /* data read indexed by X */
#define IDLE_STEP_INDEX_Y 0x08u  /* data read indexed by Y */
#define IDLE_STEP_CLOSING 0x10u  /* the branch back to the head, taken */
typedef struct IdleLoopStep {
    uint8 off;      /* bytes from the head */
    uint8 op;
    uint8 len;      /* instruction bytes */
    uint8 cyc;      /* CPU cycles on the loop path, before the D.l/page-cross adds */
    uint8 flags;    /* IDLE_STEP_* */
    uint8 width;    /* data bytes read: 0 (none), 1 or 2 */
    uint8 mode;     /* addressing mode of the read (SNES_MODE_*), 255 none */
    uint32 operand; /* direct-page offset, 16-bit absolute or 24-bit long */
} IdleLoopStep;
typedef struct IdleLoopEntry {
    uint32 rom_offset;  /* head, as an offset into the ROM image */
    uint32 hash;        /* FNV-1a of the loop's `len` bytes */
    uint32 first_step;  /* index into IdleLoopTable.steps */
    uint8 mx;           /* ((m & 1) << 1) | (x & 1) the bytes were decoded with */
    uint8 len;          /* bytes from the head through the closing branch */
    uint8 n_steps;
} IdleLoopEntry;
typedef struct IdleLoopTable {
    const IdleLoopEntry *entries;
    unsigned count;
    const IdleLoopStep *steps;
} IdleLoopTable;
/* Selected program's compiled instruction entries. NULL/zero is deliberate
 * for an older module; NULL program dispatch continues to use stock entries. */
void cpu_select_program_resumes(const AotResumeEntry *entries,unsigned count);
unsigned cpu_aot_resume_count(void);
/* The variant that resumes at pc24 for the live (m,x); NULL when none (or in
 * emulation mode, or WRAM code, whose bodies are guarded per entry). */
RecompReturn (*cpu_aot_resume_fn(CpuState *cpu, uint32 pc24))(CpuState *);
/* Cheap pre-test for cpu_aot_resume_fn: 0 means no variant can hold an instruction at pc24 (either bank
 * mirror); 1 means ask. Built per selected program. */
int cpu_aot_resume_pc_may_hit(uint32 pc24);
/* The bitmap behind it (bit pc24 & 7 of byte (pc24 & 0xFFFFFF) >> 3), for a caller that tests it once per
 * instruction without a call; NULL when the selected program has no resume entries. Valid until the program
 * or its table changes. */
const uint8_t *cpu_aot_resume_bits(void);
/* fn when that variant holds the instruction at pc24 for the live (m,x), else
 * NULL (same exclusions). A variant's code after an instruction depends on
 * the path from its own entry (a PLP restores the flags its entry pushed), so
 * a suspended frame resumes only in the variant it was suspended in. */
RecompReturn (*cpu_aot_resume_variant(CpuState *cpu, uint32 pc24,
                                      RecompReturn (*fn)(CpuState *)))(CpuState *);
/* The variant running in each live generated frame, by recomp-stack slot:
 * stored by a resume-capable prologue (generate --aot-resume), NULL for any
 * other frame. */
extern RecompReturn (*g_cpu_entry_fn[])(CpuState *);
RecompReturn (*cpu_entry_frame_fn(int slot))(CpuState *);
/* Run `fn` from the instruction at pc24 as the frame (entry_s, hrv): a paired
 * call like cpu_dispatch_pc_paired, whose RTS/RTL host-returns once the
 * frame's own return frame (at entry_s + 1) is popped. */
RecompReturn cpu_dispatch_resume_paired(CpuState *cpu, uint32 pc24,
                                        uint16 entry_s, uint8 hrv,
                                        RecompReturn (*fn)(CpuState *));
/* A generated resume switch found no case for the armed instruction: the table
 * and the switch disagree. Fatal. */
void cpu_aot_resume_miss(CpuState *cpu, uint32 key);

/* Read-only exact-AOT probe used by interpreter bounce and RTS rewriting.
 * A known LLE-only row intentionally returns false. */
int cpu_dispatch_has_entry(CpuState *cpu, uint32 pc24);
/* Exact PC identity, or the same alternate bank admitted by ROM dispatch.
 * Never equate WRAM, I/O or cartridge banks just by dropping bank bit 7. */
int cpu_dispatch_pc_matches(uint32 a, uint32 b);
/* Capture-only inspection. Does not perform bus reads or update guard counters. */
const char *cpu_dispatch_entry_reason(uint32_t pc24, uint8_t mx);
/* Side-effect-free fetch mapping guard for generated banked-ROM code. */
int cpu_aot_rom_mapping_matches(uint32 pc24, uint32 rom_offset, unsigned length);

/* Balanced abandon of the current function invocation at an UNRESOLVED
 * control-transfer site (unresolved indirect dispatch / OOB index,
 * cross-ROM-bank stub body, unresolvable cross-bank goto). Sets
 * cpu->S = entry_s + hrv — discarding anything the function pushed
 * below its entry baseline AND popping the paired host caller's return
 * frame by the size the caller actually pushed (hrv: 0 = no paired
 * caller, 2 = JSR, 3 = JSL; see host_return_valid above) — then
 * returns RECOMP_RETURN_NORMAL so the host C caller resumes as if the
 * unreached handler had returned immediately. CORRECTNESS infra
 * (always compiled, lives in common_cpu_infra.c), NOT trace infra:
 * without it every unresolved-site hit orphans the caller's frame and
 * cpu->S drifts until the stack corrupts (SM cinematic sub-dispatchers
 * leaked 4-7 B/frame -> WILD STACK crash ~f1516, 2026-06-09). The
 * skipped handler's SIDE EFFECTS are still missing — every hit remains
 * a real worklist item, accounted by an ALWAYS-ON per-site hit table
 * inside this helper (first hit per site -> one stderr line; full table
 * -> post-mortem JSON via CpuUnresolvedAbandonDumpJson) plus the richer
 * cpu_trace_dispatch_oob / cpu_trace_unresolved_stub_trap slot capture
 * when SNESRECOMP_TRACE is on. */
RecompReturn cpu_unresolved_abandon_balanced(CpuState *cpu, uint32 site_pc24,
                                             uint16 entry_s, uint8 hrv);

/* Interpreter-fallback tier (interp_bridge.c). Interpret the guest routine at
 * target_pc24 sharing this CpuState — bouncing sub-calls into compiled code —
 * and return when it RTS/RTLs past entry. See docs/MULTI_TIER.md.
 *
 * interp_tier_dispatch_balanced is the form used at unresolved tail-dispatch
 * sites that otherwise call cpu_unresolved_abandon_balanced: it UPGRADES the
 * stack-safe drop into actually running the routine. On a clean return the
 * routine's own RTS/RTL balances the stack; on a bail (step cap / wedge) it
 * falls back to cpu_unresolved_abandon_balanced(site,entry_s,hrv) so it is
 * never worse than the drop path and still records the site. */
RecompReturn interp_tier_dispatch(CpuState *cpu, uint32 target_pc24);
/* Debug bisection guard: true if this node's PC is in the
 * SNESRECOMP_LLE_INTERP_TARGET_FILE deny set. Generated variant bodies emitted
 * with the SNESRECOMP_EMIT_AOT_DENY_GATE codegen flag consult it at prologue. */
int rtl_aot_node_denied(uint32 pc24);
/* Host interrupt-vector fallback: run until the handler's RTI consumes the
 * cpu_push_interrupt_frame() frame, then return to the host scheduler. */
RecompReturn interp_tier_dispatch_interrupt(CpuState *cpu,
                                            uint32 target_pc24);
/* Explicit entry semantics for new generated code. from_indirect means the
 * entry is the JMP/JML instruction itself, whose first landing is the target.
 * Ordinary continuations must record their entry, even when target == site. */
RecompReturn interp_tier_dispatch_balanced(CpuState *cpu, uint32 target_pc24,
    uint32 site_pc24, uint16 entry_s, uint8 hrv, bool from_indirect);
/* Tail transfer that preserves the enclosing architectural boundary.  Normal
 * subroutines stop past entry_s; an interrupt handler stops at its RTI. */
RecompReturn interp_tier_dispatch_tail(CpuState *cpu, uint32 target_pc24,
                                       uint32 site_pc24, uint16 entry_s,
                                       uint8 hrv);
RecompReturn interp_tier_dispatch_tail_ex(CpuState *cpu, uint32 target_pc24,
    uint32 site_pc24, uint16 entry_s, uint8 hrv, bool from_indirect);
/* Region-paced code at a data instruction it cannot run (MMIO): run just that
 * one instruction (`len` bytes at pc24, no flow or M/X/E change) through the
 * interpreter's bus code, in this frame, and return 1; the caller continues at
 * the next instruction. 0 = not done (off, or the interpreter must own it):
 * hand the instruction back as usual. */
int interp_bridge_step_in_place(CpuState *cpu, uint32 pc24, unsigned len);
/* Compiled I/O (Rule 3), interp_bridge.c: the same instruction, run by compiled code at the access's own time. io_ok = this
 * access may be made here (else hand the instruction back); begin/precharge/extra/end bracket the instruction (the clock stays
 * at its start until end, which pays the whole charge); read/write go through the interpreter's bus functions. */
int interp_bridge_io_ok(CpuState *cpu, uint32 ea, uint8 bank, unsigned width, unsigned kind);
void interp_bridge_io_begin(CpuState *cpu);
void interp_bridge_io_precharge(CpuState *cpu, uint32 pc24, unsigned len, uint64 internal_clocks);
void interp_bridge_io_extra(CpuState *cpu, uint64 clocks);
uint8 interp_bridge_io_read8(CpuState *cpu, uint8 bank, uint16 addr);
uint16 interp_bridge_io_read16(CpuState *cpu, uint8 bank, uint16 addr);
void interp_bridge_io_write8(CpuState *cpu, uint8 bank, uint16 addr, uint8 v);
void interp_bridge_io_write16(CpuState *cpu, uint8 bank, uint16 addr, uint16 v, unsigned reversed);
void interp_bridge_io_end(CpuState *cpu);
/* RTS/RTL trampoline reached a known function row whose live M/X variant has
 * no AOT body.  The prior frame is already popped, so execution unwinds past
 * the current cpu->S; a bounded bail restores the ordinary dispatch-miss S. */
RecompReturn interp_tier_dispatch_popped_return(
    CpuState *cpu, uint32 target_pc24, uint32 site_pc24,
    uint16 miss_restore_s);
RecompReturn interp_tier_dispatch_rewritten_return(CpuState *cpu,
                                                    uint32 target_pc24,
                                                    uint32 site_pc24);
/* True while the current generated root was invoked directly by an active
 * interpreter bounce. A rewritten/non-local RTS from that root belongs to
 * the interpreter's guest call chain, not a compiled ancestor. */
int interp_bridge_has_direct_paired_bounce(void);
/* True when a non-local AOT return crossed its paired bounce root but its
 * popped continuation still belongs to the interpreter that owns the bounce.
 * The caller then unwinds to that owner and resumes at the popped PC. */
int interp_bridge_return_targets_owner(uint16 ret_s, uint16 post_s);

/* Interpreter-tier fallback for a runtime-pointer JSR (abs,X) whose loaded
 * target has no AOT body for the live (m,x). Called by cpu_dispatch_call_pc
 * AFTER it has pushed the 2-byte JSR return frame: the watermark is the
 * current S (post-push) so the target's RTS pops that frame and exits the
 * bridge; on a bail the post-call S is restored. Always balanced, always
 * NORMAL — the caller falls through to the post-JSR block. Recorded in the
 * tier-2 gap manifest (kind=dispatch). */
RecompReturn interp_tier_run_call(CpuState *cpu, uint32 target_pc24,
                                  uint32 source_pc24);
RecompReturn interp_tier_run_call_frame(CpuState *cpu, uint32 target_pc24,
                                        uint32 source_pc24,
                                        uint8 frame_size,
                                        uint32 *return_pc24);
/* Phase-4 (opt-in) bank-miss tier-down: the body emitted for a cross-ROM-bank
 * function the static pass couldn't translate (unresolved_stubs_v2.c). Runs
 * the real ROM bytes at addr_pc24 instead of the no-op trap; bail -> the same
 * cpu_unresolved_abandon_balanced drop (never worse). Records kind="bank_miss".
 * Only emitted when v2_regen is run with --tier-down-stubs. */
RecompReturn interp_tier_dispatch_bank_miss(CpuState *cpu, uint32 addr_pc24,
                                            uint16 entry_s, uint8 hrv);

/* ── Fiber-free LLE yield unwind (interp_bridge.c; docs/LLE_SCHEDULER.md) ──
 * Under the interpreted cooperative scheduler (interp_bridge_run_scheduler),
 * task bodies bounce to compiled code, but the guest yield primitives are
 * coroutine switches that never return to their caller — a compiled body
 * reaching one cannot host-return normally. The game's yield hle_func stubs
 * call interp_bridge_lle_yield_unwind(resume_pc24) instead: it arms a pending
 * unwind and returns a huge RecompReturn sentinel that every emitted callsite
 * propagates (`return _r - 1`), unwinding the host C stack from arbitrary
 * depth back to the scheduler frame's bounce site. That site consumes the
 * request and CONTINUES INTERPRETING at resume_pc24 — the primitive's REAL
 * ROM entry, with cpu exactly as the compiled callsite left it (JSR frame
 * already pushed for JSR-reached primitives). The interpreter then performs
 * the actual coroutine switch (state/countdown -> $30/$31,X, TSC -> saved-S
 * slot, re-enter the slot walk) byte-exact by construction — no hand-written
 * effect duplication, no fibers.
 *
 * interp_bridge_in_lle_scheduler() tells a stub whether a scheduler frame is
 * beneath it on the host stack (0 => use the fiber/HLE path). The sentinel
 * base is far above any genuine SKIP_N, so per-level decrements can never
 * decay it into a value mistaken for a local NLR before the (bounded ≪ 2^30)
 * host stack unwinds. */
#define RECOMP_RETURN_LLE_UNWIND_BASE 0x40000000
int interp_bridge_in_lle_scheduler(void);
int interp_bridge_lle_master_deadline_reached(const CpuState *cpu);
/* Record the I flag an instruction's interrupt poll saw, at its end (cycles
 * already charged): CLI, SEI, REP, SEP and PLP poll before they write I. The
 * poll at the next boundary uses it instead of the live I (interp_bridge.h). */
void interp_bridge_irq_poll_sampled(CpuState *cpu, uint8 i);
/* A compiled pure poll loop on an APU port, at its back edge after an iteration that ran: charges the iterations that cannot see the SPC700's
 * next announced port write (snes/port_wait_bridge.inc). Returns the iterations charged. */
uint64_t interp_bridge_port_wait(CpuState *cpu, uint32_t head_pc24);
/* Measurement build (generator SNESRECOMP_EMIT_BEAM_LAPS=1): counts a lap of a recognized beam-status poll loop at its back edge;
 * the totals are printed at exit (snes/beam_wait_bridge.inc). */
void interp_bridge_beam_lap(CpuState *cpu, uint32_t head_pc24);
/* A compiled pure poll loop on $4210-$4212 (v2/poll_loops.py, kind 'beam'), at its back edge after a lap that ran: charges the laps that
 * cannot see the beam's next change of the tested bits (snes/beam_wait_bridge.inc). Returns the laps charged. */
uint64_t interp_bridge_beam_wait(CpuState *cpu, uint32_t head_pc24);
/* A compiled idle-skip loop that reads SA-1 memory (v2/poll_loops.py, kind 'sa1'), at its back edge: charges the laps that cannot see the SA-1's next
 * write to what the loop reads (snes/sa1_poll_bridge.inc), else what interp_bridge_idle_loop_ff does. Returns the iterations charged. */
uint64_t interp_bridge_sa1_poll_wait(CpuState *cpu, uint32_t head_pc24);
/* A compiled table wait loop (v2/idle_skip.py proves an iteration idempotent), at its back edge: charges the iterations that cannot see the
 * next event (snes/interp_bridge.h). Returns the iterations charged. */
uint64_t interp_bridge_idle_loop_ff(CpuState *cpu, uint32_t head_pc24, uint64_t max_iterations);
/* Interrupts taken at edges of compiled code so far (the idle skip's lap check). */
uint64_t interp_bridge_edge_irq_count(void);
int interp_bridge_lle_unwind_pending(void);
RecompReturn interp_bridge_lle_yield_unwind(CpuState *cpu, uint32 resume_pc24);
/* A compiled RTI. Under a host-delivered interrupt (interp_bridge_run_interrupt) the RTI is the host boundary:
 * RECOMP_RETURN_NORMAL. Under the scheduler (an NMI run as an ordinary slice) it goes on at the popped PB:PC, as
 * the interpreter's RTI does. */
RecompReturn interp_bridge_aot_rti(CpuState *cpu, uint32 popped_pc24);
uint32 interp_bridge_lle_resume_pc(void);
void interp_bridge_set_lle_bounce_exclusions(const uint32 *targets,
                                              size_t count);

/* Always-on aggregate counters, independent of the diagnostic event ring. */
void cpu_dispatch_found_totals(uint64_t *found1, uint64_t *found0);

/* Focused OAM-overflow observability recorders (debug_server.c).
 * dbg_rts_trace is emitted by the RTS/RTL lowering; dbg_oam_block_trace
 * is called from cpu_trace_block. Both are PC-range-filtered and frozen
 * by the [oamdrop] g_boundary_frozen tripwire. */
void dbg_rts_trace(CpuState *cpu, uint32 src_pc, uint16 entry_s,
                   uint16 ret_s, uint32 popped_pc, uint8 hrv);
void dbg_oam_block_trace(CpuState *cpu, uint32 pc24);

#ifdef __cplusplus
}
#endif
