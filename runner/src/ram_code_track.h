/* RAM-code write tracking (designs/ram-code-aot.md, section 5).
 *
 * One bit per byte of every tracked RAM space says "some region (an AOT image, later a cached block) covers this byte". Every write
 * path asks the bit first; the fast path is one unaligned load, one shift/mask and a predictable branch, nothing written. A hit
 * calls rct_slow(), which bumps the generation counter of each region the byte belongs to (a region's owner re-verifies its bytes
 * when its counter moved) and, in check/debug builds, feeds the bounded write log (SNESRECOMP_RAM_WRITE_LOG=FILE[,N]).
 *
 * Spaces use normalized offsets: WRAM is the flat g_ram offset (0..0x1FFFF, the $0000-$1FFF mirrors folded in), I-RAM 0..0x7FF,
 * BW-RAM the offset into the cartridge array (after its size mirror). Hooks run BEFORE the store, so the slow path reads the old
 * byte from `mem` itself.
 *
 * The state is defined once, in ram_code_track.c: any link that includes a file using the hooks (cpu_state.c, snes.c, sa1.c, interp_bridge.c,
 * common_rtl.c) lists ram_code_track.c. */
#ifndef RAM_CODE_TRACK_H
#define RAM_CODE_TRACK_H
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { RCT_WRAM = 0, RCT_IRAM = 1, RCT_BWRAM = 2, RCT_NSPACE = 3 };
enum { RCT_WRAM_BYTES = 0x20000, RCT_IRAM_BYTES = 0x800, RCT_BWRAM_BYTES = 0x200000 };

/* Which path wrote (log only; the hook behavior is the same for all). */
enum {
    RCT_P_STORE = 0,    /* S-CPU store instruction through cpu_write8/16 (compiled or interpreted) */
    RCT_P_DIRECT,       /* direct g_ram store of hand-written/helper code (IndirWrite*, debug pokes) */
    RCT_P_DMA,          /* A-bus write or B-bus $2180 (DMA/HDMA, WMDATA) */
    RCT_P_SA1_STORE,    /* SA-1 store instruction (either tier) */
    RCT_P_SCPU_SA1MEM,  /* S-CPU write that lands in I-RAM/BW-RAM */
    RCT_P_SA1_DMA,      /* SA-1 DMA / character conversion */
    RCT_P_LOAD,         /* state load, reset fill, power-on RAM, cheat/poke */
    RCT_P_N
};

/* +8: the unaligned 32-bit window of the last byte may read past the bitmap */
extern uint8_t g_rct_bits_wram[RCT_WRAM_BYTES / 8 + 8];
extern uint8_t g_rct_bits_iram[RCT_IRAM_BYTES / 8 + 8];
extern uint8_t g_rct_bits_bwram[RCT_BWRAM_BYTES / 8 + 8];
/* Bumped whenever any region's counter moved; a running image compares it with a value it saved at entry (self-modifying code leaves
 * at the next instruction edge, design section 5). */
extern volatile uint32_t g_rct_hit_count;
/* Set by every hit on a tracked byte; the compiled-code edge (cpu_aot_edge_slow) takes it and leaves RAM code for the interpreter,
 * which re-decodes the live bytes (design section 5, "executing code that modifies itself"). g_rct_edge_due, when set by the CPU
 * module, is the compiled edge timer: a hit zeroes it so the very next instruction edge runs the slow path. */
extern volatile uint8_t g_rct_exit_pending;
extern uint64_t *g_rct_edge_due;
/* State load / reset: added to every region counter (no region table walk, nothing to link). */
extern volatile uint32_t g_rct_epoch;
/* Tier context for the write log (set only in check/debug builds by the interpreter's bus write). */
extern uint8_t g_rct_ctx_interp;
extern uint32_t g_rct_sa1_pc;

void rct_slow(int space, const uint8_t *mem, uint32_t off, unsigned len, uint32_t newval, int path);
void rct_slow_range(int space, const uint8_t *mem, uint32_t off, uint32_t len, int path);

static inline const uint8_t *rct_bits(int space) {
    return space == RCT_WRAM ? g_rct_bits_wram : space == RCT_IRAM ? g_rct_bits_iram : g_rct_bits_bwram;
}
/* nonzero when any of the `len` (1..16) bytes at `off` is covered */
static inline unsigned rct_test(int space, uint32_t off, unsigned len) {
    uint32_t w;
    memcpy(&w, rct_bits(space) + (off >> 3), 4);   /* little-endian hosts (x86-64, ARM64) */
    return (w >> (off & 7u)) & ((1u << len) - 1u);
}
/* Hook for one store of `len` (1 or 2) bytes whose value is `newval` (low byte first), BEFORE it is performed. */
static inline void rct_write(int space, const uint8_t *mem, uint32_t off, unsigned len, uint32_t newval, int path) {
    if (__builtin_expect(rct_test(space, off, len), 0)) rct_slow(space, mem, off, len, newval, path);
}
/* Hook for a bulk change of [off, off+len): memcpy/memset/state load, done after or before the change. A scan of the bitmap
 * bytes, taken only on those rare paths. */
static inline void rct_note_range(int space, const uint8_t *mem, uint32_t off, uint32_t len, int path) {
    const uint8_t *b = rct_bits(space);
    const uint32_t end = off + len;
    for (uint32_t i = off >> 3; i <= ((end - 1u) >> 3) && len; i++) {
        if (b[i]) { rct_slow_range(space, mem, off, len, path); return; }
    }
}

/* The live memory of each space (WRAM: g_ram; I-RAM, BW-RAM: the SA-1's arrays), for whoever verifies image bytes against it. */
void rct_set_memory(int space, const uint8_t *mem, uint32_t size);
const uint8_t *rct_memory(int space, uint32_t *size);

/* State load / reset: every region must re-verify (its counter moves by one). */
static inline void rct_bump_all(void) { g_rct_epoch++; g_rct_hit_count++; }

/* Regions (ram_code_track.c). A region is a byte range of one space; the id indexes the generation counter. */
int      rct_region_add(int space, uint32_t off, uint32_t len);   /* marks the bytes; -1 if the table is full */
uint32_t rct_region_gen(int region);
int      rct_region_count(void);
void     rct_reset(void);                                         /* drop every region and clear the bitmaps (tests, program select) */
void     rct_set_clock(const uint64_t *master);                   /* write-log time stamps (the S-CPU master clock) */
/* Write log: SNESRECOMP_RAM_WRITE_LOG=FILE[,N]; SNESRECOMP_RAM_WRITE_RANGES=wram:START-END,iram:START-END,... (hex, flat offsets,
 * END exclusive) adds the captured ranges to track. rct_log_open() is for tests; the environment path runs at startup. */
int      rct_log_open(const char *path, unsigned per_site, unsigned long cap_bytes);
void     rct_log_close(void);
unsigned long rct_log_entries(void);
unsigned rct_log_sites(void);

#ifdef __cplusplus
}
#endif
#endif
