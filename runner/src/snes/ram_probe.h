/* Measurement probe for RAM-resident code. Build with -DSNESRECOMP_RAM_PROBE=1, then run with SNESRECOMP_RAM_PROBE=FILE.
 * Without the build flag g_rp_on is the constant 0, every hook is dead code and nothing is linked. */
#ifndef RAM_PROBE_H
#define RAM_PROBE_H
#include <stdint.h>
#include <stdbool.h>
#ifdef SNESRECOMP_RAM_PROBE
extern bool g_rp_on;
#else
#define g_rp_on 0
#endif
enum { RP_WRAM, RP_IRAM, RP_BWRAM, RP_OTHER, RP_NSP };
enum { RK_NONE, RK_DMA, RK_MOVE, RK_STORE_I, RK_STORE_C, RK_SA1_STORE, RK_SA1_DMA, RK_SCPU_STORE, RK_N };
void rp_write(int space, uint32_t off, uint8_t val, int kind);
void rp_cpu_write(uint32_t wram_off, uint8_t val);       /* S-CPU store (interp or compiled) */
void rp_scpu_begin(uint32_t pc24, int mf, int xf);
void rp_scpu_end(int cyc);
void rp_replayed(uint64_t n);
void rp_sa1_mem(uint8_t *iram, uint32_t isz, uint8_t *bwram, uint32_t bsz);
void rp_sa1_begin(void);
void rp_sa1_end(int space, uint32_t off, const uint8_t *b4, int mf, int xf, uint32_t clocks, uint32_t pc24);
void rp_sa1_other(uint32_t clocks, uint32_t pc24);       /* a non-RAM SA-1 instruction */
void rp_sa1_skip(int space, uint32_t off, uint64_t clocks);
unsigned rp_op_len(uint8_t op, int mf, int xf);
#endif
