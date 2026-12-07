/*
 * Compiled SA-1 code: the runtime ABI shared by sa1.c (sa1_compiled.inc) and the generated units
 * (recompiler/v2/sa1_target.py). Design: ~/Projects/snesrecomp-ci/designs/sa1-compile.md (sections 1 and 4).
 *
 * A compiled instruction is a function `uint32_t f(Sa1C *S)`: it works on S->w (a CpuState copy of the SA-1's registers), reads
 * memory by side-effect-free peeks, records its bus accesses and BUFFERS its writes, sets S->extras (the dynamic extras of the
 * shape table), and returns the next pc24. It never touches the SA-1's clock or log: the runtime times the recorded accesses
 * with the SA-1's own event machinery and only then commits the writes and registers.
 */
#ifndef SNESRECOMP_SA1_COMPILED_H
#define SNESRECOMP_SA1_COMPILED_H

#include <stdbool.h>
#include <stdint.h>

#include "cpu_state.h"
#include "sa1.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SA1C_ABI 1u
#define SA1C_MAX_ACC 8
#define SA1C_MAX_WR 8

/* The shape table's dynamic extras (aot_cycle_shapes.h AOT_X_*; sa1_compiled_test.c checks the values are equal). */
enum { SA1C_X_DL = 1, SA1C_X_CROSS = 2, SA1C_X_TAKEN = 4 };

typedef struct Sa1C Sa1C;
typedef uint32_t (*Sa1cFn)(Sa1C *S);

typedef struct Sa1cEntry {
  uint32_t pc24;
  uint32_t rom_off;      /* file offset of the instruction's first byte under the mapping it was compiled for */
  uint8_t m, x, opcode, len;
  Sa1cFn fn;
} Sa1cEntry;

typedef struct Sa1cTable {
  uint32_t abi, count;
  const Sa1cEntry *entries;   /* sorted by (pc24, m, x) */
} Sa1cTable;

/* Weak: a build without compiled SA-1 code (an --interpreted build) defines none. */
const Sa1cTable *sa1c_generated_table(void);

typedef struct Sa1cAcc { uint32_t addr; uint8_t width, write; uint16_t val; } Sa1cAcc;
typedef struct Sa1cWr { uint32_t addr; uint8_t val; } Sa1cWr;

struct Sa1C {
  CpuState w;                    /* MUST be first: generated code reaches S from `cpu` by cast */
  Sa1 *sa1;
  uint32_t extras;               /* SA1C_X_* */
  uint8_t bad;                   /* the body met something only the interpreter does: the instruction is not made */
  uint8_t nacc, nwr;
  uint8_t ob;                    /* open bus as the body's reads see it (running) */
  Sa1cAcc acc[SA1C_MAX_ACC];     /* bus accesses in program order (a read-modify-write is one record) */
  Sa1cWr wr[SA1C_MAX_WR];        /* buffered writes in order */
  /* dispatch (hash of the table entries valid under the live Super MMC state) */
  const Sa1cTable *table;
  const Sa1cEntry **hash;
  uint32_t hash_mask;
  uint8_t map_select[4], map_mode[4];   /* the mapping the hash was built for */
  bool map_valid, on;
  /* counters ([sa1c] line) */
  uint64_t made, not_made_target, not_made_bad, no_entry, irq, dma, partial, emu, remaps;
  /* a test hook: when set, called with the instruction's pc24 after it was made (lockstep unit tests) */
  void (*after_made)(void *ctx, uint32_t pc24);
  void *after_made_ctx;
};

/* Accessors the generated code reaches through the sa1c_target.h macros (the S-CPU emitter's cpu_read8/16, cpu_write8/16). */
uint8_t sa1c_rd8(CpuState *cpu, uint8_t bank, uint16_t addr);
uint16_t sa1c_rd16(CpuState *cpu, uint8_t bank, uint16_t addr);
void sa1c_wr8(CpuState *cpu, uint8_t bank, uint16_t addr, uint8_t value);
void sa1c_wr16(CpuState *cpu, uint8_t bank, uint16_t addr, uint16_t value);
/* A value the instruction needs to know before it is made (an extras computation): no record, no effect. */
uint16_t sa1c_peek16(Sa1C *S, uint8_t bank, uint16_t addr);

/* The runner's side. */
void sa1c_attach(Sa1 *sa1);                         /* from sa1_create: reads SNESRECOMP_SA1_COMPILED, finds the table */
Sa1C *sa1c_of(Sa1 *sa1);
void sa1c_set_table(Sa1 *sa1, const Sa1cTable *table);   /* tests and hosts: another table (NULL: none) */
void sa1c_set_enabled(Sa1 *sa1, bool on);
void sa1c_stats(const Sa1 *sa1, uint64_t out[9]);  /* made, not_made_target, not_made_bad, no_entry, irq, dma, partial, emu, remaps */
/* Run compiled instructions from the SA-1's current pc while they end before `target` (a clock the SA-1 is brought to). Returns
 * the number made. sa1.c calls it from the timed sync loop; tests call it directly. */
uint32_t sa1c_run_to(Sa1 *sa1, uint64_t target);

#ifdef __cplusplus
}
#endif
#endif
