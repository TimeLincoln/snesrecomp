#ifndef SNES_DSP1_H
#define SNES_DSP1_H

#include <stdint.h>

/* Standalone builds retain the instruction-level floor by default. CMake
 * resolves SNESRECOMP_DSP1_IMPL once and supplies this numeric definition. */
#ifndef SNESRECOMP_DSP1_HLE
#define SNESRECOMP_DSP1_HLE 0
#endif
#if SNESRECOMP_DSP1_HLE != 0 && SNESRECOMP_DSP1_HLE != 1
#error "SNESRECOMP_DSP1_HLE must be 0 (LLE) or 1 (HLE)"
#endif

struct SaveLoadInfo;

typedef struct Dsp1 Dsp1;

Dsp1 *dsp1_create(void);
void dsp1_destroy(Dsp1 *d);
void dsp1_reset(Dsp1 *d);
void dsp1_sync(Dsp1 *d, uint64_t master_clock);
/* The master clock of the DSP's next S-CPU-visible change (its status/data
 * registers), UINT64_MAX when it waits on the host, `now` when unknown. */
uint64_t dsp1_quiet_until(const Dsp1 *d, uint64_t now);
/* Lazy catch-up (cart.c): the master clock the chip has been run to. */
uint64_t dsp1_clock(const Dsp1 *d);

uint8_t dsp1_read(Dsp1 *d, uint16_t addr);
void dsp1_write(Dsp1 *d, uint16_t addr, uint8_t value);

uint8_t dsp1_read_data_ram(Dsp1 *d, uint16_t addr);
void dsp1_write_data_ram(Dsp1 *d, uint16_t addr, uint8_t value);

int dsp1_load_firmware(Dsp1 *d, const char *rom_path);
/* Variant-aware loader. variant is a NecDspVariant (cart.h): 1..4 for
 * DSP-1..DSP-4. DSP-1 searches SNESRECOMP_DSP1_ROM, dsp1b.rom, dsp1.rom,
 * dsp1.bin, firmware/...; DSP-2/3/4 search SNESRECOMP_DSPn_ROM, dspn.rom,
 * dspn.bin, firmware/dspn.rom (then the ROM's directory). Only DSP-1 may be
 * an HLE build; DSP-2/3/4 always run firmware on the low-level core. Missing
 * firmware prints one message naming the file and variable and leaves the
 * chip idle. dsp1_load_firmware is the DSP-1 case. */
int dsp1_load_variant_firmware(Dsp1 *d, int variant, const char *rom_path);
int dsp1_variant(const Dsp1 *d);
/* Identifies the fixed build choice, independent of firmware availability.
 * dsp1_load_firmware returns firmware-loaded, not backend-ready; an HLE build
 * ignores firmware inputs and therefore returns zero, as before. */
const char *dsp1_build_implementation(void);
int dsp1_firmware_loaded(const Dsp1 *d);
int dsp1_hle_active(const Dsp1 *d);
int dsp1_hle_failed(const Dsp1 *d);
uint8_t dsp1_hle_failed_command(const Dsp1 *d);
uint64_t dsp1_instructions_executed(const Dsp1 *d);
uint64_t dsp1_host_reads(const Dsp1 *d);
uint64_t dsp1_host_writes(const Dsp1 *d);
uint64_t dsp1_command_count(const Dsp1 *d, uint8_t command);

void dsp1_saveload(Dsp1 *d, struct SaveLoadInfo *sli);
/* Execution snapshots also restore the master-clock synchronization origin. */
void dsp1_saveload_clock(Dsp1 *d, struct SaveLoadInfo *sli);


/* ── the new core's time (core_dsp1.c, SNESRECOMP_NEW_CORE) ──────────────────────────────────────────────────────────────────────────
 * NULL in the old core, whose timing path is the leaf's own (budget and fraction in dsp1_sync). With it set the leaf charges nothing: at each point where the processor spends time it
 * names the KIND of step (shapes/dsp1_cost.h DSP1_K_*), the length comes from `len` (the engine's cost table, by kind) and the step is handed to `step`, which advances the owner's clock;
 * the owner puts the clocks left until the S-CPU's time in the budget before each run (dsp1_nc_set_credit). The bsnes timing reference runs an instruction whole when the processor's
 * clock is below the S-CPU's (necdsp.cpp:20-24 main(): exec(); step(1); synchronizeCPU()): the leaf runs instructions while the credit lasts (dsp1_nc_sync). Host state. */
typedef struct Dsp1StepPred { uint8_t kind; uint16_t clocks; uint16_t count; } Dsp1StepPred;   /* `count` steps of `clocks` */
enum { DSP1_PRED_MAX = 2 };
typedef struct Dsp1Time {
  const uint8_t *len;                                           /* the engine's cost table: len[kind] */
  void *ctx;
  void (*step)(void *ctx, unsigned kind, unsigned clocks);      /* a step of the processor (time passing); the owner charges it */
  void (*insn)(void *ctx, int phase);                           /* 0: a unit starts (an instruction, or a run of idle ones), 1: it ends */
  void (*decode)(void *ctx, const Dsp1StepPred *steps, int n);  /* before a unit runs: its step list, predicted from the state */
} Dsp1Time;
void dsp1_set_time(Dsp1 *d, const Dsp1Time *t);
void dsp1_nc_set_credit(Dsp1 *d, int64_t clocks);   /* the processor's clocks until the S-CPU's time (ceil), before dsp1_nc_sync */
int64_t dsp1_nc_credit(const Dsp1 *d);
void dsp1_nc_sync(Dsp1 *d);                          /* run while the credit lasts: whole instructions (a run of self-jumps whose condition holds is one idle step) */
int dsp1_nc_ready(const Dsp1 *d);                    /* the instruction-level chip with its firmware (the new core runs no HLE and no chip without a program) */

#endif /* SNES_DSP1_H */
