/* sa1_dev.h: the SA-1's devices as the new core drives them (designs/central-queue.md, DECIDED 2026-12-09: "the SA-1 joins the execution
 * model like the S-CPU"). The leaf (sa1.c) keeps the SA-1's state: its CPU (interp816, created by the leaf), I-RAM, BW-RAM, the registers,
 * the DMA and character conversion, the arithmetic unit, the timers and the interrupt flags. Through this interface the new core steps the
 * CPU itself (core_sa1: interp816 on a recording bus) and times every access from the SA-1 shape tables; nothing here takes time or waits:
 *   - the SA-1 side of the bus without timing: I-RAM, BW-RAM (the $6000 window, banks $40-$5F, the bitmap view $60-$6F), ROM through the
 *     MMC, the registers $2200-$23FF, the variable-length bit port, the switched NMI/IRQ vectors (the vector kind of the entry being made);
 *   - the clock the leaf's register writes are stamped with (a DMA starts there, the arithmetic unit's result is seen from there);
 *   - the interrupt sources (the CPU's lines from the flags) and the poll the CPU's last cycle makes; the reset/ready hold;
 *   - the normal DMA one byte at a time (its memories by kind; the core times the byte from sa1_dma_shapes);
 *   - the timers: advance by clocks, clocks to the next match.
 * The S-CPU's side is sa1.h's sa1_cpu_read / sa1_cpu_write / sa1_cpu_memory_ptr (no catch-up: the new core never defers the leaf), the
 * S-CPU's IRQ line sa1_irq_line_now, the state sa1_saveload.
 * Stage B1 (spec 9.2): the functions are thin wrappers over the leaf's own static functions, compiled only with SNESRECOMP_NEW_CORE, so the
 * default build's sa1.o is unchanged. The leaf's own stepping and timing (sa1_sync*, the hold windows, the S-CPU cycle ring, the loop
 * engine, lazy deferral, the value queue, the compiled SA-1) are the old core's and are not used by the new core. */
#ifndef SNESRECOMP_SA1_DEV_H
#define SNESRECOMP_SA1_DEV_H
#include <stdbool.h>
#include <stdint.h>
#include "sa1.h"
#include "timing_ref.h"

struct Interp816;
enum { SA1_DEV_DMA_NONE, SA1_DEV_DMA_ROM_IRAM, SA1_DEV_DMA_ROM_BWRAM, SA1_DEV_DMA_IRAM_BWRAM, SA1_DEV_DMA_BWRAM_IRAM };   /* = sa1.c SA1_DMA_* */
enum { SA1_DEV_IRQ_NONE = 0, SA1_DEV_IRQ_NMI = 1, SA1_DEV_IRQ_IRQ = 2 };   /* the interrupt kinds (= the vector kinds) */

struct Interp816 *sa1_dev_cpu(Sa1 *sa1);
/* The I-RAM write protection rule of the execution model (ShapeScpuPoints.sa1_iram_protect): 1 = SIWP / CIWP gate the writes (the leaf's own, the default), 0 = every write lands (bsnes). */
void sa1_dev_set_iram_protect(Sa1 *sa1, int protect);
/* The BW-RAM write protection rule (ShapeScpuPoints.sa1_bwram_protect): 1 = BWPA / SWEN / CWEN gate the writes (the leaf's own), 0 = every write lands (bsnes). */
void sa1_dev_set_bwram_protect(Sa1 *sa1, int protect);
/* The reset release rule (ShapeScpuPoints.sa1_reset_regs): 1 = a release resets the CPU's registers (the leaf's own, the default), 0 = it sets only PC = CRV (bank 0), the registers keep their values and the power-on state has S = $01FF (bsnes). */
void sa1_dev_set_reset_regs(Sa1 *sa1, int reset);
/* The SA-1's BW-RAM linear window (ShapeScpuPoints.sa1_bwram_banks): 1 = banks $40-$5F (the leaf's own, the default), 0 = banks $40-$4F (bsnes). */
void sa1_dev_set_bwram_banks(Sa1 *sa1, int wide);
/* ShapeScpuPoints.sa1_hcr_at_read: 1 = $2302 latches HCR / VCR at the read's cycle inside the instruction (bsnes), 0 = at its start (the default). */
void sa1_dev_set_hcr_at_read(Sa1 *sa1, int on);
/* The wrapper runs an instruction (set = 1): the timer counters are those of `clock`, the instruction's (or its resume's) start; the row above adds the clocks to the read's cycle end (sa1_dev_set_clock). 0: none runs. */
void sa1_dev_set_timer_base(Sa1 *sa1, uint64_t clock, int set);
/* ShapeScpuPoints.sa1_vector_override_bank0_only: 1 = the S-CPU NMI / IRQ vector registers replace the vector bytes in bank $00 only (bsnes), 0 = in banks $00 and $80. */
void sa1_dev_set_vector_override_bank0_only(Sa1 *sa1, int on);
/* The behavior variant (spec 6.2i: sa1_behavior_<variant>.inc) the device interface runs, chosen by the new core per device; returns its name. Unset: bsnes
 * (today's leaf behavior). mesence: the arithmetic result after its latency (5/6 SA-1 clocks from the $2254 write, seen at the next math access), no H/V timer. */
const char *sa1_dev_select_behavior(Sa1 *sa1, SnesBehaviorRef want);
/* What a variant keeps beyond the leaf's own state (sa1_saveload): the pending arithmetic of mesence. */
void sa1_dev_saveload(Sa1 *sa1, SaveLoadInfo *sli);
/* The SA-1 clocks a jump costs past its cycle list (execution-model behavior: bsnes idleJump, MesenCE IdleEndJump / IdleTakeBranch; fpga none), for the
 * instruction `op` (or the interrupt entry) that ended with PC = `target` (`taken`: a branch taken). Returns the unconditional clocks; *conflict: the
 * clocks added when the S-CPU is on ROM, as the timing model's conflict model sees it after them. */
unsigned sa1_dev_jump_extra(const Sa1 *sa1, uint8_t op, bool entry, bool taken, uint32_t target, unsigned *conflict);
/* the SA-1 side of the bus, untimed (the access's effects only: open bus, CC1 reads, bit port, register side effects) */
uint8_t sa1_dev_read(Sa1 *sa1, uint32_t a24);
void sa1_dev_write(Sa1 *sa1, uint32_t a24, uint8_t v);
/* the S-CPU's write to the SA-1's space through the behavior variant (sa1_cpu_write, but a same-memory DMA moves nothing under bsnes and mesence) */
void sa1_dev_cpu_write(Sa1 *sa1, uint8_t bank, uint16_t address, uint8_t v);
/* the SA-1's clock (master clocks): where its register writes are stamped; the core sets it before each access that can write one */
uint64_t sa1_dev_clock(const Sa1 *sa1);
void sa1_dev_set_clock(Sa1 *sa1, uint64_t clock);
uint64_t sa1_dev_instructions(const Sa1 *sa1);
void sa1_dev_count_instruction(Sa1 *sa1, uint32_t pc24);   /* one instruction (or interrupt entry) made: the count, the edge trace (sa1_edge_trace.h) */
/* the CPU is held (reset or ready, $2200 bits 5/6): it makes no cycle */
bool sa1_dev_held(const Sa1 *sa1);
/* the interrupt sources as levels on the CPU (nmiWanted / irqWanted) and the vector kind of the entry, from the flags now */
void sa1_dev_raise_lines(Sa1 *sa1);
/* the interrupt the CPU takes next with I = `i`: SA1_DEV_IRQ_* */
uint8_t sa1_dev_poll(const Sa1 *sa1, bool i);
uint8_t sa1_dev_poll_state(const Sa1 *sa1);   /* the interrupt conditions (bit 0 NMI, bit 1 IRQ), whatever the I flag */
uint8_t sa1_dev_poll_from(uint8_t state, bool i);   /* what sa1_dev_poll answers for those conditions */
/* the vector kind the next vector reads answer with (SA1_DEV_IRQ_*; 0: the ROM's vectors) */
void sa1_dev_set_vector_kind(Sa1 *sa1, uint8_t kind);
/* the normal DMA (the accurate model's bus-master transfer): running, its kind, bytes left; one byte moved (its slot ends at `end`) */
bool sa1_dev_dma_active(const Sa1 *sa1);
unsigned sa1_dev_dma_kind(const Sa1 *sa1);
uint32_t sa1_dev_dma_left(const Sa1 *sa1);
void sa1_dev_dma_byte(Sa1 *sa1, uint64_t end);
uint64_t sa1_dev_dma_clock(const Sa1 *sa1, bool *first);   /* where the next byte's slot starts (the end of the last one); *first: no byte moved yet */
/* a byte of the SA-1's side of the bus without a bus access (no side effect, the ROM's vectors): false for the registers */
bool sa1_dev_peek(Sa1 *sa1, uint32_t a24, uint8_t *out);
/* the timers ($2210-$2215): `clocks` master clocks on; master clocks to the next match (UINT64_MAX none, 0 outside the period) */
void sa1_dev_timer_advance(Sa1 *sa1, uint32_t clocks);
uint64_t sa1_dev_timer_to_match(const Sa1 *sa1);
#endif
