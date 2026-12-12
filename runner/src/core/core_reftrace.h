/* core_reftrace.h: the reference trace of the new core (snesrecomp-ci designs/references.md): the S-CPU's records and per-field digests in the
 * format the reference harnesses write (bsnes: refs/bsnes/ref.patch; MesenCE: refs/mesence/refdrv.cpp), so a run is compared with its model's
 * reference field by field and, where a field differs, record by record. Compiled only with SNESRECOMP_NEW_CORE. Debug/measurement only: no
 * timing and no behavior here; the run is the same with it on (tests/core/reftrace_test.c).
 *
 * Switch: SNESRECOMP_REF_TRACE=DIGEST_FILE, read once when a session opens (core_run_open); unset: no trace object, and the S-CPU's step tests one
 * pointer (CoreScpu.trace) at its end. Further variables, read at the same time:
 *   SNESRECOMP_REF_STREAM=FILE, SNESRECOMP_REF_FROM=F, SNESRECOMP_REF_COUNT=N: the records of fields F..F+N-1 (1-based) as text lines ("# field K"
 *     before each field after the first of the window);
 *   SNESRECOMP_REF_INPUT=SCRIPT: the gate's input script (header "ports A B", lines "FRAME [P:]BUTTONS|-"), on the game-frame clock: a field in
 *     which the game read $4016/$4017 or $4218-$421F advances the game frame g; field n runs with the script's state at game frame g+1;
 *   SNESRECOMP_REF_WRAM / _SRAM / _IRAM=FILE: power-on images (WRAM 128 KiB; the cartridge RAM, BW-RAM on an SA-1 board; the SA-1's I-RAM),
 *     loaded before the first instruction.
 * Records (one line each; a field's digest is FNV-1a 64 over its lines of one type, '\n' included, and their count):
 *   X pc24 A X Y S D DB P E   after each instruction or interrupt entry (not after wait cycles; WAI/STP: after their own unit)
 *   C R|W|I addr len gap      one bus cycle from the S-CPU's log: the pieces of a cycle cut by an event are one record (len from the first piece's start
 *                             to the last one's end); gap = its start - the previous record's end (halts: DMA, HDMA, refresh between cycles); idle addr 0
 *   V R|W addr value          one data access of the S-CPU on its bus (core_scpu's CoreBus, wrapped)
 *   F n x=H:N c=H:N v=H:N wram= vram= cgram= oam= sram= iram= pic= beam=v,h input=   at each field end of the runner (the first step end whose beam
 *                             line is below the previous one), into DIGEST_FILE; pic: FNV over 256x224 16-bit r<<10|g<<5|b (5-bit, brightness
 *                             applied) of the field the host video last drew.
 * The anchor: the end of the S-CPU's reset entry (core_reftrace_anchor; the references': the same point). Interpreted runs only (a module is refused). */
#ifndef CORE_REFTRACE_H
#define CORE_REFTRACE_H
#include <stdint.h>
#include <stddef.h>
#include "core_bus.h"
#include "qm_base.h"

typedef struct CoreRefTrace CoreRefTrace;
struct Interp816;

/* From the environment (above); NULL when SNESRECOMP_REF_TRACE is unset. *err gets a message when it is set but cannot be used (a file). */
CoreRefTrace *core_reftrace_from_env(char *err, size_t errn);
void core_reftrace_free(CoreRefTrace *t);
/* The S-CPU's bus: *bus is replaced by the trace's wrapper around it (V records; the game-frame clock's controller reads). */
void core_reftrace_wrap_bus(CoreRefTrace *t, CoreBus *bus);
/* Power-on images into the memories given (NULL / 0: none on this board); the "H image" lines. */
void core_reftrace_poweron(CoreRefTrace *t, uint8_t *wram, size_t wram_size, uint8_t *sram, size_t sram_size, uint8_t *iram, size_t iram_size, int sa1);
/* The anchor (the end of the S-CPU's reset entry): records before it are dropped (the references' records start there); the "H anchor" line. */
void core_reftrace_anchor(CoreRefTrace *t, struct Interp816 *cpu, unsigned v, unsigned h);
/* The halt kinds (QM_EVENT_BIT mask) that are part of the cycle they land in or at whose end they land (the run's execution model: ShapeModel.halts_in_cycle; the references'
 * convention: bsnes and MesenCE count a refresh into the access in progress): a C record runs to the end of such a halt; other halts are gaps. */
void core_reftrace_in_cycle(CoreRefTrace *t, uint64_t kinds);
/* A soft reset: the reference's reset entry (its hold and entry cycles) is recorded in the field the reset button is pressed in (the reference's call ends at the V-blank, so that field is not
 * comparable), never in the first full field after it. core_reftrace_unanchor before the entry drops its records; core_reftrace_anchor after it starts them again. */
void core_reftrace_unanchor(CoreRefTrace *t);
/* A state load: the reference's cycle clock is a running counter that a load does not touch, so the first cycle after a load has gap 0 (the loaded state's clock is not continuous with the run's). */
void core_reftrace_loaded(CoreRefTrace *t);
/* An H line into the digest file. */
void core_reftrace_note(CoreRefTrace *t, const char *line);
/* X: the CPU's registers at an instruction or interrupt edge (the cycles published up to it first: C records). */
void core_reftrace_edge(CoreRefTrace *t, struct Interp816 *cpu);
/* C: the trace's own cursor on the S-CPU's log, drained (in order; non-cycle entries skipped) at each edge before its X record and at each field end. */
struct CoreLog;
void core_reftrace_attach(CoreRefTrace *t, struct CoreLog *log);
void core_reftrace_detach(CoreRefTrace *t);
/* The host video's field (0x00RRGGBB, 256 x 224). */
void core_reftrace_picture(CoreRefTrace *t, const uint32_t *pixels, unsigned width, unsigned height);
/* The memories a field digest hashes (NULL: hashed as 0). */
typedef struct CoreRefMem {
  const uint8_t *wram; size_t wram_size;
  const uint8_t *vram; size_t vram_size;
  const uint8_t *cgram; size_t cgram_size;
  const uint8_t *oam; size_t oam_size; const uint8_t *oam_hi; size_t oam_hi_size;
  const uint8_t *sram; size_t sram_size;
  const uint8_t *iram; size_t iram_size;
} CoreRefMem;
/* A field ended at beam (v, h): the F line, the hashes restarted, the game-frame clock advanced. */
void core_reftrace_field(CoreRefTrace *t, const CoreRefMem *m, unsigned v, unsigned h);
/* With an input script: 1 and *word = the runner's input word for the next field (pad 1 bits 0-11, pad 2 bits 12-23; a port "none" gives 0). */
int core_reftrace_input(const CoreRefTrace *t, uint32_t *word);
/* The script's "ports A B" header (each pad or none): 1 and none[p] = 1 for a port set to none; 0 when the script has no such line. */
int core_reftrace_ports(const CoreRefTrace *t, unsigned none[2]);
#endif
