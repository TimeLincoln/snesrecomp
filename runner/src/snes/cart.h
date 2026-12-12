#ifndef CART_H
#define CART_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct Cart Cart;
typedef struct SuperFx SuperFx;
typedef struct Cx4 Cx4;
typedef struct Dsp1 Dsp1;
typedef struct Sa1 Sa1;
typedef struct Sdd1 Sdd1;

#include "snes.h"
#include "announce.h"
struct Sa1Pattern;

struct Cart {
  Snes* snes;
  uint8_t type;

  uint8_t* rom;
  uint32_t romSize;
  /* Headerless source bytes, before power-of-two bus mirroring. Host metadata. */
  uint32_t romImageSize;
  uint8_t* ram;
  uint32_t ramSize;
  /* The S-CPU's open-bus latch (cpu_state.c), wired by the host; NULL = 0. */
  const uint8_t* cpuOpenBus;
  uint32_t cpuBusAddress;
  /* Lazy coprocessor catch-up (cart.c): the S-CPU clock the SuperFX, Cx4 or
   * DSP-1 would have been synced to had every boundary run it; 0 = none
   * pending. The chip itself lags until something observes it. */
  uint64_t lazyTarget;
  /* The clock the chip has been (eagerly) synced to, or would have been: the
   * last clock passed to cart_sync_coprocessors, or the chip's own after a
   * load/reset. >= the chip's clock; lazyTarget is it while the chip lags. */
  uint64_t lazyClock;
  /* The clock a signal wait (chip_wait.h) ran the chip ahead to, 0 = not ahead. While the S-CPU is before it an earlier boundary sync changes
   * nothing (it is not the chips' reset path); the first sync at or past it ends the state. */
  /* The idle table loops of this board are bound by the chips' IRQ horizon alone: no SA-1, and SNESRECOMP_ANNOUNCE_OFF does not name "horizon". */
  uint8_t horizonIrqOnly;
  uint64_t waitAhead;
  /* The chip's IRQ-line byte (SuperFx.irq_pending / Cx4 irq_line), or NULL (then the slow path decides). */
  const volatile uint8_t *coprocIrq;
  /* The central bus queue's append point (cpu_log.h, designs/central-queue.md), set on every board by cart_load: cart_note_cpu_cycle
   * and cart_note_cpu_pattern. The console calls it through here, with no link dependency on the cart. */
  void (*noteCpuCycle)(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind);
  /* The S-CPU's cycles of one compiled instruction as one pattern-lock entry (sa1.h Sa1Pattern).
   * Does not run cycleLogHook (the bridge calls it from its own flush of closed instructions). */
  void (*noteCpuPattern)(Cart *cart, uint64_t start, const struct Sa1Pattern *pattern);
  /* Compiled S-CPU instructions in the SA-1's cycle log (interp_bridge.c, compiled-bus-log J6); set by the bridge, NULL unless a
   * compiled instruction's cycles are logged (boards with logPublishes):
   *  - sa1PresyncHook runs before an SA-1 board's sync (cart_sync_coprocessors) and logs the cycles of the running compiled
   *    instruction up to its latest bus access, which the interpreter has logged by then;
   *  - cycleLogHook runs before every cycle entry noteCpuCycle takes, so any other producer (DMA, HALT, wait) finds the
   *    compiled instruction's cycles already logged. */
  void (*sa1PresyncHook)(void);
  void (*cycleLogHook)(void);
  /* The S-CPU's log, as the one append point sees it (cart_note_cpu_cycle, cpu_log.h): the start of the latest entry, the end of
   * the published log (the frontier: consumers never read past it), the anticipated next fetch (NEXT) still open, and, in
   * check builds, the latest entries for the report an out-of-order append prints. Zero = nothing published. */
  /* logAccessStart: the start of the latest bus cycle entry (kind BUS, a confirmed predicted fetch included): the time of the
   * S-CPU access in flight, which every chip is synced to (cpu_log_access_time). logPublishes: the board has a consumer of the
   * S-CPU's cycles or of an access's time (SA-1, Super FX, Cx4, S-DD1, DSP-1): the S-CPU's instructions publish their cycles
   * (interpreted and compiled). Without one the queue keeps no history and the S-CPU's instruction cycles are not published. */
  uint64_t logAccessStart;
  bool logPublishes;
  bool logLean;   /* no consumer keeps history (no SA-1 ring, no hash): cpu_log_append only moves the frontier */
  uint64_t logLastStart, logEnd, logIncoming;   /* logIncoming: the start of the entry being appended (for the cycle-log hook) */
  uint64_t logRefreshStart, logRefreshEnd;   /* the latest refresh entry */
  bool logPred;
  uint64_t logPredStart;
  uint32_t logPredLength, logPredAddress;
  struct { uint64_t start; uint32_t length, address; uint8_t kind; } logRecent[64];
  uint32_t logCount, logOrderViolations;
  SuperFx* superfx;
  Cx4* cx4;
  Dsp1* dsp1;
  Sa1* sa1;
  Sdd1* sdd1;
  /* The two-way queue's chip -> S-CPU input queue of this cartridge's coprocessor link (designs/architecture.md): the chip appends its IRQ
   * line changes at its own clock and an ack at the end of each catch-up; the S-CPU consumes them at its sync points (cart_link_*).
   * Derived timeline state, never saved: a load or reset restarts it from the chips' state (cart_link_restart). twoWay: 0 off
   * (SNESRECOMP_TWO_WAY=0, today's polling), 1 publish and consume, polling decides, 2 the consumed line decides (default). */
  AnnounceChannel link;
  uint8_t twoWay;
  /* ROM page table (cart.c, cart_rom_pages_*): derived from the mapping, never saved (rule 5), rebuilt at the points that
   * change the mapping (load, reset, state load, SA-1 $2220-$2223, S-DD1 $4804-$4807). One entry per 8 KiB page of the
   * 24-bit space, index (bank << 3) | (address >> 13). romPageBias is host pointer minus page-relative-to-bank address
   * (so pointer = bias + address) for a page that is plain ROM throughout, else 0; romPageClass says what a 0 entry means. */
  uintptr_t romPageBias[2048];
  uint8_t romPageClass[2048];
  uint8_t romPagePlain;       /* LoROM/ExLoROM/HiROM/ExHiROM: the cart whose ROM pages cpu_read8 may claim without cart_read */
  uint8_t romPageBuilt;
  uint8_t loromLowHalfOpen;   /* LoROM above 2 MiB: $40-$7D/$C0-$FF:0000-7FFF unmapped (the execution model's row lorom_low_half = 0); configuration, set by the board, not saved */
  uintptr_t romMapSig[8];     /* what the chip mapping registers select, to see whether a state load changed the mapping */
};

#define CART_LOROM        1
#define CART_HIROM        2
#define CART_SUPERFX      3
#define CART_CX4          4
#define CART_DSP1         5
#define CART_DSP1_HIROM   6
#define CART_SA1          7
#define CART_SDD1 8
#define CART_EXHIROM      9
#define CART_EXLOROM      10

/* ExHiROM (map mode $25/$35): the ROM is addressed with 23 bits, where CPU
 * address bit 23 is inverted into bit 22 of the ROM offset. Banks $80-$BF
 * ($8000-$FFFF) and $C0-$FF reach the first 4 MB; banks $00-$3F ($8000-$FFFF)
 * and $40-$7D reach the second 4 MB. Within a half the bank's low six bits
 * select the 64 KB page, as on HiROM. WRAM banks $7E-$7F are never ROM.
 * The caller must have excluded addresses below $8000 in banks $00-$3F/$80-$BF
 * (SRAM and I/O) and banks $7E-$7F. */
static inline uint32_t cart_exhirom_rom_offset(uint8_t bank, uint16_t adr) {
  return ((bank & 0x80) ? 0u : 0x400000u) | ((uint32_t)(bank & 0x3f) << 16) |
         adr;
}

/* ExHiROM battery SRAM: banks $20-$3F / $A0-$BF, addresses $6000-$7FFF
 * (8 KB window; the bank's low six bits extend the index for larger SRAM,
 * as on HiROM). Banks $00-$1F carry no SRAM on this board. */
static inline bool cart_is_exhirom_sram_window(uint8_t bank, uint16_t adr) {
  return adr >= 0x6000 && adr < 0x8000 &&
         ((bank >= 0x20 && bank < 0x40) || (bank >= 0xa0 && bank < 0xc0));
}

static inline uint32_t cart_exhirom_sram_index(uint8_t bank, uint16_t adr) {
  return ((uint32_t)(bank & 0x3f) << 13) | (adr & 0x1fff);
}

/* ExLoROM (LoROM-type map, image over 4 MB): the LoROM layout with the same
 * inversion of CPU address bit 23 as ExHiROM. Banks $80-$FF reach the first
 * 4 MB and banks $00-$7D the second; the bank's low seven bits give the
 * 32 KB page and the low 15 address bits the byte, so $40-$7D/$C0-$FF
 * below $8000 repeat the bank's upper half exactly as on LoROM.
 * Callers exclude banks $7E-$7F, addresses below $8000 in banks
 * $00-$3F/$80-$BF, and the LoROM SRAM window. */
static inline uint32_t cart_exlorom_rom_offset(uint8_t bank, uint16_t adr) {
  return ((bank & 0x80) ? 0u : 0x400000u) | ((uint32_t)(bank & 0x7f) << 15) |
         (adr & 0x7fffu);
}

/* LoROM-type maps keep battery SRAM in banks $70-$7D / $F0-$FF,
 * $0000-$7FFF; it takes precedence over the ROM mirror there. */
static inline bool cart_is_lorom_sram_window(uint8_t bank, uint16_t adr) {
  return adr < 0x8000 && ((bank >= 0x70 && bank < 0x7e) || bank >= 0xf0);
}

static inline bool cart_is_lorom_map(const Cart *cart) {
  return cart && (cart->type == CART_LOROM || cart->type == CART_EXLOROM);
}

/* NEC uPD7725 DSP family. The boards are wired alike; the firmware differs.
 * The variant comes from the header alone: map mode ($FFD5), cartridge type
 * ($FFD6) and developer id ($FFDA).
 *   LoROM $20/$03 -> DSP-1        LoROM $20/$05 -> DSP-2
 *   LoROM $30/$05 -> DSP-1, or DSP-3 when the developer id is $B2
 *   LoROM $30/$03 -> DSP-4
 *   HiROM $21/$31 with type $03 or $05 -> DSP-1 */
typedef enum NecDspVariant {
  NEC_DSP_NONE = 0,
  NEC_DSP_1,
  NEC_DSP_2,
  NEC_DSP_3,
  NEC_DSP_4,
} NecDspVariant;

static inline NecDspVariant cart_nec_dsp_variant(uint8_t map_mode,
                                                 uint8_t cartridge_type,
                                                 uint8_t developer_id) {
  bool dsp_type = cartridge_type == 0x03 || cartridge_type == 0x05;
  switch (map_mode) {
    case 0x20:
      if (cartridge_type == 0x03) return NEC_DSP_1;
      if (cartridge_type == 0x05) return NEC_DSP_2;
      return NEC_DSP_NONE;
    case 0x30:
      if (cartridge_type == 0x03) return NEC_DSP_4;
      if (cartridge_type == 0x05)
        return developer_id == 0xb2 ? NEC_DSP_3 : NEC_DSP_1;
      return NEC_DSP_NONE;
    case 0x21:
    case 0x31:
      return dsp_type ? NEC_DSP_1 : NEC_DSP_NONE;
    default:
      return NEC_DSP_NONE;
  }
}

/* True for the HiROM-mapped NEC DSP board (map mode low nibble 1). */
static inline bool cart_nec_dsp_map_is_hirom(uint8_t map_mode) {
  return (map_mode & 0x0f) == 1;
}

static inline bool cart_has_sa1(const Cart *cart) {
  return cart && cart->type == CART_SA1 && cart->sa1;
}

void cart_sdd1_banks_written(Cart *cart);   /* the S-DD1 bank registers were written: rebuild the ROM pages that changed (the new core's wrapper) */
static inline bool cart_has_sdd1(const Cart *cart) {
  return cart && cart->type == CART_SDD1 && cart->sdd1;
}

static inline bool cart_has_dsp1(const Cart* cart) {
  return cart &&
         (cart->type == CART_DSP1 || cart->type == CART_DSP1_HIROM);
}

/* True when (bank, adr) lands in the Capcom Cx4's CPU-visible window:
 * banks $00-$3F / $80-$BF, address $6000-$7FFF. Callers on the fast bus
 * paths (cpu_state.c) use this to route to cart_read/cart_write instead of
 * falling through to a ROM pointer. */
static inline bool cart_is_cx4_window(const Cart* cart, uint8_t bank,
                                      uint16_t adr) {
  return cart && cart->type == CART_CX4 && adr >= 0x6000 && adr < 0x8000 &&
         (bank < 0x40 || (bank >= 0x80 && bank < 0xc0));
}

/* Game Pak RAM's second CPU-visible view on a SuperFX board: banks
 * $00-$3F / $80-$BF, $6000-$7FFF, an 8 KB mirror of the first 8 KB of GSU RAM
 * (the $70-$71 banks are the full view). Titles that keep CPU-side state in
 * Game Pak RAM address it here, through the data bank, rather than long. */
static inline bool cart_is_superfx_ram_window(const Cart* cart, uint8_t bank,
                                              uint16_t adr) {
  return cart && cart->type == CART_SUPERFX && cart->superfx &&
         adr >= 0x6000 && adr < 0x8000 &&
         (bank < 0x40 || (bank >= 0x80 && bank < 0xc0));
}

/* NEC DSP host port. Two board layouts:
 * - HiROM: banks $00-$1F / $80-$9F, $6000-$7FFF. A12 selects the register:
 *   $6000-$6FFF is DR and $7000-$7FFF is SR. Battery RAM is at
 *   $20-$3F / $A0-$BF:$6000-$7FFF.
 * - LoROM: with up to 1 MB of ROM, banks $20-$3F / $A0-$BF, $8000-$FFFF;
 *   with more ROM, banks $60-$6F / $E0-$EF, $0000-$7FFF. A14 selects the
 *   register (DR in the lower 16 KB, SR in the upper). Battery RAM is in the
 *   usual LoROM $70-$7D window. */
static inline bool cart_is_dsp1_window(const Cart* cart, uint8_t bank,
                                       uint16_t adr) {
  if (!cart_has_dsp1(cart)) return false;
  const uint8_t b = bank & 0x7f;
  if (cart->type == CART_DSP1_HIROM)
    return adr >= 0x6000 && adr < 0x8000 && b < 0x20;
  if (cart->romSize > 0x100000)
    return adr < 0x8000 && b >= 0x60 && b < 0x70;
  return adr >= 0x8000 && b >= 0x20 && b < 0x40;
}

static inline uint16_t cart_dsp1_register(const Cart* cart, uint16_t adr) {
  return (uint16_t)((adr >> (cart->type == CART_DSP1_HIROM ? 12 : 14)) & 1u);
}

/* HiROM DSP boards keep battery RAM apart from the DSP port, at
 * $20-$3F / $A0-$BF:$6000-$7FFF. LoROM DSP boards use the usual $70-$7D window. */
static inline bool cart_is_dsp1_sram_window(const Cart* cart, uint8_t bank,
                                            uint16_t adr) {
  return cart && cart->type == CART_DSP1_HIROM && adr >= 0x6000 && adr < 0x8000 &&
         ((bank >= 0x20 && bank < 0x40) ||
          (bank >= 0xa0 && bank < 0xc0));
}

/* S-DD1 decompression chip registers:
 * banks $00-$3F / $80-$BF, addresses $4800-$4807. */
static inline bool cart_is_sdd1_window(const Cart* cart, uint8_t bank,
                                       uint16_t adr) {
  return cart && cart->type == CART_SDD1 && adr >= 0x4800 && adr < 0x4808 &&
         (bank < 0x40 || (bank >= 0x80 && bank < 0xc0));
}

/* Advance the coprocessors to `master_clock`. The SA-1 runs now. The SuperFX,
 * Cx4 and DSP-1 (and S-DD1, whose sync is a no-op) only record the clock: each
 * is run, in one long catch-up that equals the stepwise one, the moment
 * anything could see the difference -- a CPU access to the chip or to ROM/RAM it
 * may own (cart_read/cart_write), its IRQ line (cart_coproc_irq_pending), the
 * quiet bound, save/load, SRAM image I/O and the debug getters
 * (cart_catch_up_coprocessors), and frame end. A clock earlier than the
 * recorded one (the chips treat that as a reset) catches up first and applies
 * at once. SNESRECOMP_COPROC_EAGER=1 restores run-at-every-call. */
void cart_sync_coprocessors(Cart *cart, uint64_t master_clock);
/* Run the lazily-synced coprocessor up to the clock the last
 * cart_sync_coprocessors recorded. Idempotent; no-op when nothing lags. */
void cart_catch_up_coprocessors(Cart *cart);
#define CART_CHIP_CU_REASONS 12
/* Catch-ups of the lazy chips (Super FX, Cx4, DSP-1) by reason, [reason][0] that ran the chip and [reason][1] that found it at the clock. */
void cart_chip_catchup_stats(uint64_t out[CART_CHIP_CU_REASONS][2]);
/* The SuperFX/Cx4 IRQ lines (not the SA-1's), as the chips hold them at the
 * recorded clock. Catches up only when the chip could have raised the line.
 * Inline fast path: an asserted line stays asserted until an S-CPU access;
 * nothing lagging and nothing asserted is false. */
int cart_coproc_irq_slow(Cart *cart);
static inline int cart_coproc_irq_pending(Cart *cart) {
  if (cart->coprocIrq) {
    if (*cart->coprocIrq) return 1;
    if (!cart->lazyTarget) return 0;
  }
  return cart_coproc_irq_slow(cart);
}
/* RTLS execution-state clocks of the Cx4 and DSP-1: catches up first, and
 * drops the pending target (a load replaces the clock it was relative to). */
void cart_saveload_clocks(Cart *cart, SaveLoadInfo *sli);
/* The master clock until which the cart's coprocessors guarantee no change the
 * S-CPU can see: no register or status it can read, no memory it can read, no
 * IRQ line, no ROM/RAM bus ownership affecting its reads. UINT64_MAX when
 * nothing can change; `now` (or less) when something may change at once. A
 * shortcut that skips S-CPU time (idle replay, wait-loop fast-forward) stays
 * before it. Pure: it does not advance any chip. */
uint64_t cart_coproc_quiet_until(const Cart *cart, uint64_t now);
uint64_t cart_coproc_irq_quiet_until(const Cart *cart, uint64_t now);   /* the same for the S-CPU's IRQ line only (a block's due time) */
void cart_note_cpu_bus(Cart *cart, uint8_t bank, uint16_t address);
/* The two-way queue, S-CPU side (announce.h): the chip -> S-CPU link of this cartridge. cart_link_irq consumes every IRQ-line entry
 * due at `now` and returns the line level the S-CPU sees; cart_link_irq_due is the time of the next unconsumed entry (UINT64_MAX
 * none): the S-CPU's next due time for the line. cart_link_ack takes the ack of the catch-up the S-CPU just called (false: none).
 * cart_link_restart starts the timeline over from the chips' state (reset, state load). All are no-ops with twoWay == 0. */
uint32_t cart_link_irq(Cart *cart, uint64_t now);
uint64_t cart_link_irq_due(const Cart *cart);
bool cart_sa1_probe_ok(Cart *cart);
bool cart_sa1_probe_prepare(Cart *cart);
bool cart_sa1_run_to_raise(Cart *cart, uint64_t target, uint64_t *at);
struct Sa1Watch;
bool cart_sa1_prepare_watched(Cart *cart, const struct Sa1Watch *w, unsigned n);
bool cart_sa1_run_to_write(Cart *cart, uint64_t target, const struct Sa1Watch *w, unsigned n, uint64_t *at, bool *is_write);
bool cart_link_ack(Cart *cart, AnnounceEntry *out);
/* The S-CPU's IRQ-line answer at a sync point: consumes the entries due at `now`, takes the ack of the catch-up just made, and
 * returns the line. `polled` is what the existing polling saw: twoWay 1 returns it and counts a disagreement with the consumed line,
 * twoWay 2 returns the consumed line. */
int cart_link_decide(Cart *cart, uint64_t now, int polled);
void cart_link_restart(Cart *cart);
void cart_link_stats(uint64_t out[4]);   /* line entries consumed, acks taken, polled/consumed disagreements, ... */
/* An S-CPU bus cycle for the SA-1's memory conflicts (sa1_note_cpu_cycle; kind: Sa1CpuCycleKind). */
void cart_note_cpu_cycle(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind);
void cart_note_cpu_pattern(Cart *cart, uint64_t start, const struct Sa1Pattern *pattern);
void cart_note_cpu_pattern_rep(Cart *cart, uint64_t start, const struct Sa1Pattern *pattern, uint32_t reps);   /* `reps` identical wait-loop laps as one entry */

// TODO: how to handle reset & load? (especially where to init ram)

Cart* cart_init(Snes* snes);
void cart_free(Cart* cart);
void cart_reset(Cart* cart); // will reset special chips etc, general reading is set up in load
void cart_load(Cart* cart, int type, uint8_t* rom, int romSize, int ramSize); // TODO: figure out how to handle (battery, cart-chips etc)
uint8_t cart_read(Cart* cart, uint8_t bank, uint16_t adr);
void cart_write(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val);
void cart_saveload(Cart *cart, SaveLoadInfo *sli);
// Resolve a CPU-visible address to stable cartridge storage. Standard carts
// return ROM only; SA-1 may also return its I-RAM or BW-RAM backing. Returns
// NULL for I/O and switched-vector bytes.
uint8_t *cart_getRomPtr(Cart *cart, uint8_t bank, uint16_t adr);

/* ROM page table. SNESRECOMP_ROM_PAGE_TABLE=0 (compile time) keeps only the per-access derivation (cart_getRomPtr_ref), for
 * differential testing; the default 1 answers from the table and falls back to the reference for any page not proven
 * uniform. */
#ifndef SNESRECOMP_ROM_PAGE_TABLE
#define SNESRECOMP_ROM_PAGE_TABLE 1
#endif
enum { CART_PAGE_SLOW = 0,   /* no claim: derive per access (reference path) */
       CART_PAGE_ROM = 1,    /* every address in the page is ROM at a fixed host offset (romPageBias) */
       CART_PAGE_NONE = 2 }; /* no address in the page is ROM (cart_getRomPtr returns NULL) */
/* The reference derivation: what the table must reproduce for every address. */
uint8_t *cart_getRomPtr_ref(Cart *cart, uint8_t bank, uint16_t adr);
/* Rebuild every page / the pages [page_first, 7] of banks [bank_first, bank_last]; returns the number of pages evaluated. */
unsigned cart_rom_pages_rebuild(Cart *cart);
/* The size of the cartridge RAM of a plain board (LoROM / HiROM / ExLoROM / ExHiROM) as the header's RAM-size nibbles give it (bsnes heuristics/super-famicom.cpp ramSize() /
 * expansionRamSize()): data[header+0x28] & 15, else data[header+0x0d] & 15 when data[header+0x2a] == 0x33; a nibble above 8 counts as 8; the size is 1024 << nibble, 0 = none. */
uint32_t cart_header_ram_size(const Cart *cart);
/* Replace the RAM by a zero-filled one of this size (0: none) and rebuild the page map. Only a plain board (no chip holds the old pointer). */
void cart_ram_resize(Cart *cart, uint32_t size);
unsigned cart_rom_pages_rebuild_range(Cart *cart, unsigned bank_first, unsigned bank_last, unsigned page_first);
/* After a state load or reset: rebuild only if the chip mapping registers select something different. */
void cart_rom_pages_refresh(Cart *cart);
/* Host pointer for a page the table claims as ROM, else NULL (NULL does not mean "not ROM"). */
static inline uint8_t *cart_rom_page_ptr(const Cart *cart, uint8_t bank, uint16_t adr) {
#if SNESRECOMP_ROM_PAGE_TABLE
  const uintptr_t b = cart->romPageBias[((unsigned)bank << 3) | (adr >> 13)];
  return b ? (uint8_t *)(b + adr) : NULL;
#else
  (void)cart; (void)bank; (void)adr;
  return NULL;
#endif
}
/* Bus class table (audit "bus-class"): what the bus path asks of an address in the system banks ($00-$3F/$80-$BF) -- is it
 * a hardware register, an APU port, a continuously changing read, low WRAM, any non-ROM window below $8000. The answer is
 * a function of the 16-bit address alone (the same in every system bank and every cart type), so the table is constant
 * and needs no rebuild; the only cart-dependent part (S-DD1's $40-$7F/$C0-$FF MMC window reads) is the cart type test in
 * cart_bus_continuous. SNESRECOMP_BUS_CLASS_TABLE=0 keeps the per-access compares (the *_ref functions) for differential
 * testing. The rules are in cart_bus_class_sys_ref. */
#ifndef SNESRECOMP_BUS_CLASS_TABLE
#define SNESRECOMP_BUS_CLASS_TABLE 1
#endif
enum { BUS_HW = 1,        /* $2000-$5FFF: PPU/APU/CPU/DMA registers, expansion, coprocessor registers */
       BUS_APU = 2,       /* $2140-$217F */
       BUS_CONT = 4,      /* reads that change by themselves or by the read protocol (quiescent detector must not skip them) */
       BUS_LOWWRAM = 8,   /* $0000-$1FFF: the WRAM mirror */
       BUS_SYSIO = 16 };  /* $2000-$7FFF: everything below ROM in a system bank */
/* One definition (bus_class.inc, in cpu_state.c), filled by cart_bus_class_init (idempotent: called at startup by a constructor
 * where the compiler has one, and from SnesInit; tests call it in setup). */
extern uint8_t cart_bus_class_sys[65536];
void cart_bus_class_init(void);
static inline int cart_bus_is_system(uint8_t bank) { return bank < 0x40 || (bank >= 0x80 && bank < 0xc0); }
/* The per-access derivation the table reproduces (the former is_hw_reg / bridge_is_apu_port / bridge_continuous_read /
 * bridge_read_is_stable compares), for a system bank. */
static inline unsigned cart_bus_class_sys_ref(uint16_t a) {
  unsigned c = 0;
  if (a >= 0x2000 && a < 0x6000) c |= BUS_HW;
  if (a >= 0x2140 && a <= 0x217f) c |= BUS_APU;
  if (a < 0x2000 || (a >= 0x2134 && a < 0x2180) || (a >= 0x3000 && a < 0x3300) || a == 0x4016 || a == 0x4017 || a == 0x4212)
    c |= BUS_CONT;
  if (a < 0x2000) c |= BUS_LOWWRAM;
  if (a >= 0x2000 && a < 0x8000) c |= BUS_SYSIO;
  return c;
}
/* Class bits of (bank, addr); 0 outside the system banks. */
static inline unsigned cart_bus_class(uint8_t bank, uint16_t a) {
  if (!cart_bus_is_system(bank)) return 0;
#if SNESRECOMP_BUS_CLASS_TABLE
  return cart_bus_class_sys[a];
#else
  return cart_bus_class_sys_ref(a);
#endif
}
/* bridge_continuous_read: outside the system banks only an S-DD1 cart's MMC window is dynamic. */
static inline int cart_bus_continuous(const Cart *cart, uint8_t bank, uint16_t a) {
  if (!cart_bus_is_system(bank)) return cart && cart->type == CART_SDD1;
  return (cart_bus_class(bank, a) & BUS_CONT) != 0;
}
#endif
