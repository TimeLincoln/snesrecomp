/* core_capture.h: the runtime capture of the new core (designs/core-capture.md §1): what a run executed that the module does not compile, as
 * build inputs for the next build (tools/newcore_capture.py).
 *
 * Switch: SNESRECOMP_CAPTURE=FILE or the CLI's --capture FILE (CoreRunOpts.capture). Off by default and free when off: the run loop has a capturing
 * instance selected by the switch (core_run.c; nothing is added to core_scpu_step or to compiled members), and the board's WRAM watch (core_board.h)
 * is the tracking bitmap it already tests. On, every WRAM write is watched (an all-ones bitmap) and recorded, then passed on to the tracking.
 * The recorder only peeks (no read with side effects, open bus untouched) and keeps its state outside the machine: emulation results are the
 * same with it on (tests/core/capture_test.c).
 *
 * Recorded, per run:
 *   - per interpreted step, its class (classes below);
 *   - RAM code: every interpreted instruction at a WRAM pc (both banks and the $0000-$1FFF mirrors): its executing pc24, WRAM offset, length
 *     (from the opcode and E/M/X), bytes at its first and last execution, byte changes between executions (versions, up to 4 hashes kept),
 *     executions, entries {E, M, X, count} (an entry follows a hand-back, an interrupt entry, a transfer, or a step that was not interpreted RAM
 *     code), the first field, and the writer of its first byte when first run {kind, pc24, src} (the board's CORE_WK_* kinds; a CPU store by
 *     MVN/MVP is named "mvn"/"mvp" with its source bank:X). Bounded (CORE_CAPTURE_RAM_CAP records; overflow counted).
 *   - roots: an interpreted step at a ROM pc that is an entry (after a hand-back "no entry"/"mode"/"generation"/"code write", after an interrupt
 *     entry unit, after an interpreted RTS/RTL/RTI/JMP (abs)/(abs,X)/JML [abs]/JSR (abs,X), after interpreted RAM code, or the run's first step)
 *     for which the module has no entry in its (pc24, E, M, X): {pc24, E, M, X, how, count}. WAI, STP, BRK, COP are never roots.
 *   - steps: interpreted ROM steps without an entry, per (pc24, E, M, X): counted, so the tool can split them by the build's manifest
 *     (not decoded, lle_only, front-end reasons). Bounded (CORE_CAPTURE_STEP_CAP; overflow counted).
 * Classes: interrupt (entry units), wait (WAI/STP cycles), ram, no_entry (no entry at the pc in any mode, either mirror bank), entry_miss (an entry
 * at the pc or its mirror bank in another E/M/X), interp_reason (the module has the entry but hands back: an interpreter reason), other (not ROM,
 * not WRAM: SRAM, I/O, open bus).
 * Output (core_capture_write): JSON, format 2, keys sorted: {classes, compiled_steps, format, frames, interp_steps, model, module, module_bound, overflow
 * {ram, steps}, pair {behavior, insn_hash, tables_hash, timing}, ram_code [...], rom {fnv1a64, size}, roots [...], steps [...]}. pair: the run's
 * (behavior, timing) models and table hashes (16 hex digits; core_save.h CoreStatePair: spec 6.14, what the capture is valid for); model: the timing
 * model's name (format 1's key); module_bound: the module was bound (false: none given, or refused for another pair, core_run.h). It holds addresses, counts and RAM bytes: game-derived, so it is
 * written only where the caller points. */
#ifndef CORE_CAPTURE_H
#define CORE_CAPTURE_H
#include <stdint.h>
#include <stdio.h>
#include "core_board.h"
#include "core_compiled.h"

#define CORE_CAPTURE_RAM_CAP 16384u
#define CORE_CAPTURE_STEP_CAP 65536u
enum { CAP_C_INTERRUPT, CAP_C_WAIT, CAP_C_RAM, CAP_C_NO_ENTRY, CAP_C_ENTRY_MISS, CAP_C_INTERP_REASON, CAP_C_OTHER, CAP_C_COUNT };

typedef struct CoreCapture CoreCapture;
/* x: the compiled tier (NULL: an interpreted run: every ROM step has no entry) */
CoreCapture *core_capture_new(CoreBoard *b, CoreScpu *c, CeCtx *x);
void core_capture_free(CoreCapture *cap);
/* the board's watch with the capture on (core_board_watch_wram with core_capture_all_bits()): records, then passes code writes on to x */
void core_capture_on_wram(void *ctx, uint32_t off, unsigned kind, uint32_t src);
const uint8_t *core_capture_all_bits(void);
/* around each interpreted step: before (exit: the compiled tier's exit code that handed back right before, 0 none), after; and after a compiled run */
void core_capture_before(CoreCapture *cap, int exit_code, unsigned field);
void core_capture_after(CoreCapture *cap);
void core_capture_compiled(CoreCapture *cap);
/* the file (0 on a write error) */
#include "core_save.h"
int core_capture_write(const CoreCapture *cap, FILE *f, const uint8_t *rom, size_t rom_len, const char *module, const CoreStatePair *pair, int module_bound,
                       unsigned frames, uint64_t compiled_steps, uint64_t interp_steps);
/* per class (tests) */
uint64_t core_capture_class(const CoreCapture *cap, unsigned cls);
#endif
