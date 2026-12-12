#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "../types.h"
#include "cart.h"
#include "cpu_log.h"
#include "desync.h"
#include "../cpu_state.h"
#include "snes.h"
#include "superfx.h"
#include "cx4.h"
#include "dsp1.h"
#include "sa1.h"
#include "sdd1.h"
#include "chip_wait.h"

static int cart_wait_off(const char *name);
extern uint32_t g_interp816_cur_pc;
#include "sdd1.h"

static int cart_log_hash_enabled(void);
static void cart_link_report(void);
/* The lazy chips' catch-ups by who asked (the SA-1's [sa1cu] has its own): 0 outside the cart (frame driver, state dump, debug), 1 reset,
 * 2 save/load, 3 sync that sets the chip back, 4 sync of a chip that cannot be lazy, 5 access earlier than the chip's clock, 6 S-CPU
 * access, 7 IRQ poll, 8 save/load clocks, 9 quiet horizon, 10 IRQ quiet horizon. [reason][0] ran the chip, [reason][1] found it there. */
static uint64_t s_chip_cu[CART_CHIP_CU_REASONS][2];
void cart_chip_catchup_stats(uint64_t out[CART_CHIP_CU_REASONS][2]) { memcpy(out, s_chip_cu, sizeof s_chip_cu); }
static void cart_catch_up_why(Cart *cart, unsigned why);
#if DESYNC_POLL
static uint32_t s_acc_adr; static int s_acc_write;
#endif   /* the S-CPU access that asked for the catch-up (cart_sync_access) */
static Cart *s_report_cart;
static uint64_t cart_chip_clock(const Cart *cart);
static int s_log_hash_on;
static void cart_log_hash_entry(uint64_t start, uint32_t length, uint32_t address, int kind);
static uint8_t cart_readLorom(Cart* cart, uint8_t bank, uint16_t adr);
static void cart_writeLorom(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val);
static uint8_t cart_readHirom(Cart* cart, uint8_t bank, uint16_t adr);
static void cart_writeHirom(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val);
static uint8_t cart_readExhirom(Cart* cart, uint8_t bank, uint16_t adr);
static void cart_writeExhirom(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val);

Cart* cart_init(Snes* snes) {
  Cart* cart = calloc(1, sizeof(Cart));  /* zero padding: saveload/co-sim hash determinism */
  cart->snes = snes;
  cart->type = 0;
  cart->rom = NULL;
  cart->romSize = 0;
  cart->ram = NULL;
  cart->ramSize = 0;
  return cart;
}

void cart_free(Cart* cart) {
  superfx_destroy(cart->superfx);
  cx4_destroy(cart->cx4);
  dsp1_destroy(cart->dsp1);
  sa1_destroy(cart->sa1);
  sdd1_destroy(cart->sdd1);
  free(cart->rom);
  free(cart->ram);
  free(cart);
}

void cart_reset(Cart* cart) {
  cart_catch_up_why(cart, 1);   /* what a chip wrote before the reset stays in cart RAM */
  //if(cart->ramSize > 0 && cart->ram != NULL) memset(cart->ram, 0, cart->ramSize); // for now
  if (cart->superfx) superfx_reset(cart->superfx);
  if (cart->cx4) cx4_reset(cart->cx4);
  if (cart->dsp1) dsp1_reset(cart->dsp1);
  if (cart->sa1) sa1_reset(cart->sa1);
  cpu_log_reset(cart);   /* the clock goes on (a soft reset) or restarts (cpu_clock_restart); the entries before are gone either way */
  if (cart->sdd1) sdd1_reset(cart->sdd1);
  cart_rom_pages_refresh(cart);   /* the chips' mapping registers are back at their reset values */
  cart->lazyTarget = 0;
  cart->waitAhead = 0;
  cart->lazyClock = cart_chip_clock(cart);
}

void cart_saveload(Cart *cart, SaveLoadInfo *sli) {
  /* A save must hold the state eager syncing would have reached; a load keeps
   * the clock it reached (the Cx4/DSP-1 clock is not in this block) and then
   * drops the pending target, which was relative to the replaced state. */
  cart_catch_up_why(cart, 2);
  sli->func(sli, cart->ram, cart->ramSize);
  if (cart->superfx && snes_saveload_get_version() >= 9) {
    superfx_saveload(cart->superfx, sli);
    superfx_saveload_flight(cart->superfx, sli, snes_saveload_get_version() >= 17);
  }
  /* Cx4 games have no battery RAM, so the block above streams nothing; the
   * coprocessor's own 8 KB of working RAM is the guest-visible state that a
   * mid-game state must carry. */
  if (cart->cx4) cx4_saveload(cart->cx4, sli);
  if (cart->dsp1) dsp1_saveload(cart->dsp1, sli);
  if (cart->sdd1) sdd1_saveload(cart->sdd1, sli);
  if (cart->sa1) {
    sa1_catch_up(cart->sa1);   /* the S-CPU's closed instructions are in the log (and the bus address) first */
    sli->func(sli, &cart->cpuBusAddress, sizeof(cart->cpuBusAddress));
    sa1_saveload(cart->sa1, sli);
  }
  if (sli->loading) cart_link_restart(cart);   /* the chips' state is the loaded one: the line level is derived from it */
  cart_rom_pages_refresh(cart);   /* a load may have restored other mapping registers (a save leaves them as they are) */
  cart->lazyTarget = 0;
  cart->waitAhead = 0;
  cart->lazyClock = cart_chip_clock(cart);
}

uint32_t cart_header_ram_size(const Cart *cart) {
  uint32_t h;
  switch (cart->type) {
    case CART_LOROM: h = 0x7fb0; break;
    case CART_HIROM: h = 0xffb0; break;
    case CART_EXLOROM: h = 0x407fb0; break;
    case CART_EXHIROM: h = 0x40ffb0; break;
    default: return cart->ramSize;
  }
  if (!cart->rom || cart->romSize < 0 || (uint32_t)cart->romSize < h + 0x2b) return cart->ramSize;
  unsigned n = cart->rom[h + 0x28] & 15u;
  if (!n && cart->rom[h + 0x2a] == 0x33) n = cart->rom[h + 0x0d] & 15u;
  if (n > 8) n = 8;
  return n ? 1024u << n : 0;
}

void cart_ram_resize(Cart *cart, uint32_t size) {
  free(cart->ram);
  cart->ram = size ? calloc(size, 1) : NULL;
  cart->ramSize = cart->ram ? size : 0;
  (void)cart_rom_pages_rebuild(cart);
}

void cart_load(Cart* cart, int type, uint8_t* rom, int romSize, int ramSize) {
  superfx_destroy(cart->superfx);
  cart->superfx = NULL;
  cx4_destroy(cart->cx4);
  cart->cx4 = NULL;
  dsp1_destroy(cart->dsp1);
  cart->dsp1 = NULL;
  sa1_destroy(cart->sa1);
  cart->sa1 = NULL;
  sdd1_destroy(cart->sdd1);
  cart->sdd1 = NULL;
  cart->type = type;
  memset(cart->romPageBias, 0, sizeof cart->romPageBias);   /* derived from the old image: dropped before it is freed */
  memset(cart->romPageClass, 0, sizeof cart->romPageClass);
  cart->romPageBuilt = 0;
  if(cart->rom != NULL) free(cart->rom);
  if(cart->ram != NULL) free(cart->ram);
  cart->rom = malloc(romSize);
  cart->romSize = romSize;
  cart->romImageSize = romSize;
  if(ramSize > 0) {
    cart->ram = malloc(ramSize);
    memset(cart->ram, 0, ramSize);
  } else {
    cart->ram = NULL;
  }
  cart->ramSize = ramSize;
  memcpy(cart->rom, rom, romSize);
  if (type == CART_SUPERFX)
    cart->superfx = superfx_create(cart->rom, cart->romSize,
                                   cart->ram, cart->ramSize);
  if (type == CART_CX4) {
    cart->cx4 = cx4_create(cart->rom, cart->romSize, cart->ram, cart->ramSize);
    /* The HG51B S169's internal reciprocal table is not in the game ROM. This
     * reports loudly on failure rather than computing on zeros. */
    (void)cx4_load_firmware(cart->cx4, NULL);
  }
  if (type == CART_DSP1 || type == CART_DSP1_HIROM) {
    cart->dsp1 = dsp1_create();
    /* The firmware variant comes from the image's own header. HiROM boards
     * carry DSP-1 only. */
    NecDspVariant variant = NEC_DSP_1;
    if (type == CART_DSP1 && cart->romSize >= 0x8000) {
      NecDspVariant v = cart_nec_dsp_variant(cart->rom[0x7fd5], cart->rom[0x7fd6],
                                             cart->rom[0x7fda]);
      if (v != NEC_DSP_NONE) variant = v;
    }
    (void)dsp1_load_variant_firmware(cart->dsp1, (int)variant, NULL);
  }
  if (type == CART_SDD1)
    cart->sdd1 = sdd1_create(cart->rom, cart->romSize, cart->ram, cart->ramSize);
  if (type == CART_SA1) {
    cart->sa1 = sa1_create(cart->rom, cart->romSize,
                           cart->ram, cart->ramSize);
  }
  /* The central bus queue is on every board (cpu_log.h); the S-CPU's instructions publish where a chip consumes them. */
  cart->noteCpuCycle = cart_note_cpu_cycle;
  cart->noteCpuPattern = cart_note_cpu_pattern;
  cart->logPublishes = type == CART_SUPERFX || type == CART_CX4 || type == CART_DSP1 || type == CART_DSP1_HIROM || type == CART_SDD1 ||
                       type == CART_SA1;
  s_log_hash_on = cart_log_hash_enabled();
  cart->logLean = !cart->sa1 && !s_log_hash_on;
  cart->lazyTarget = 0;
  cart->waitAhead = 0;
  cart->lazyClock = 0;   /* fresh chips are at clock 0 */
  {   /* the chip -> S-CPU link (SNESRECOMP_TWO_WAY: 0 off, 1 publish and consume with polling deciding, 2 the consumed line decides (default)) */
    const char *e = getenv("SNESRECOMP_TWO_WAY");
    cart->twoWay = e && *e ? (uint8_t)(e[0] == '0' ? 0 : e[0] == '1' ? 1 : 2) : 2;
    memset(&cart->link, 0, sizeof cart->link);   /* a passive queue: no run or horizon callbacks (the chips are caught up by the S-CPU's calls) */
    AnnounceChannel *l = cart->twoWay ? &cart->link : NULL;
    superfx_set_link(cart->superfx, l);
    cx4_set_link(cart->cx4, l);
    sa1_set_link(cart->sa1, l);
    if (cart->twoWay >= 2 && !getenv("SNESRECOMP_SA1_QUEUE_OFF")) sa1_queue_enable(cart->sa1);   /* the SA-1's input queue: appends are stores, the SA-1 replays them */
    static int reported;
    if (cart->twoWay && !reported && getenv("SNESRECOMP_LINK_STATS")) { reported = 1; s_report_cart = cart; atexit(cart_link_report); }
  }
  cart->coprocIrq = cart->superfx ? (const volatile uint8_t *)&cart->superfx->irq_pending
                  : cart->cx4 ? cx4_irq_line_ptr(cart->cx4) : NULL;
  cart->horizonIrqOnly = !cart->sa1 && !cart_wait_off("horizon");
  (void)cart_rom_pages_rebuild(cart);
}

/* ── Lazy synchronisation of the SuperFX, Cx4 and DSP-1 ─────────────────────
 *
 * Between S-CPU accesses these chips are autonomous: what they do over a span
 * is a function of their state and the elapsed master clocks alone (host input
 * only arrives through the accesses below, each of which catches the chip up
 * first). Their sync functions compose -- running to t1 then t2 equals running
 * to t2 (credit/budget/remainders carry exactly) -- so the per-instruction
 * sync can be deferred and replayed as one long catch-up.
 * `lazyTarget` is the clock the chip would have been run to; the chip's own
 * clock (chip_clock) is where it is. A sync clock earlier than the pending one
 * is the chips' reset path (superfx/cx4/dsp1 set their clock back and drop
 * credit): it must see the chip at the pending clock first, so it flushes and
 * applies at once. Hosts that run code inside the chip (GSU PC hooks and
 * enhancements, a Cx4 RAM-write observer) stay eager. S-DD1's sync is empty.
 * The catch-up is chunked so no single call nears a chip's runaway guard. */
#define CART_LAZY_CHUNK (1ull << 22)
#define SFX_SFR_G 0x20u   /* SuperFx SFR.G (running) */

static int cart_lazy_enabled(void) {
  static int on = -1;
  if (on < 0) { const char *e = getenv("SNESRECOMP_COPROC_EAGER"); on = !(e && *e && *e != '0'); }
  return on;
}

static uint64_t cart_chip_clock(const Cart *cart) {
  if (cart->superfx) return cart->superfx->master_clock;
  if (cart->cx4) return cx4_clock(cart->cx4);
  if (cart->dsp1) return dsp1_clock(cart->dsp1);
  return 0;
}

static void cart_chip_sync(Cart *cart, uint64_t t) {
  if (cart->superfx) superfx_sync(cart->superfx, t);
  else if (cart->cx4) cx4_sync(cart->cx4, t);
  else if (cart->dsp1) dsp1_sync(cart->dsp1, t);
}

static void cart_link_ack_chip(Cart *cart);
static inline void cart_link_publish_ack(Cart *cart, uint64_t frontier, uint64_t horizon);
void cart_catch_up_coprocessors(Cart *cart) { cart_catch_up_why(cart, 0); }
static void cart_catch_up_why(Cart *cart, unsigned why) {
  if (!cart || !cart->lazyTarget) return;
  const uint64_t target = cart->lazyTarget;
  cart->lazyTarget = 0;
  uint64_t clk = cart_chip_clock(cart);
#if DESYNC_POLL
  if (why == 5 || why == 6) desync_poll_catchup(cart->superfx ? 0 : cart->cx4 ? 1 : cart->dsp1 ? 2 : 3, s_acc_adr, s_acc_write);
#endif
  if (target > clk && target - clk <= CART_LAZY_CHUNK) {   /* the usual span: one call */
#if DESYNC_POLL
    s_chip_cu[why][0]++;
#endif
    cart_chip_sync(cart, target);
    cart_link_ack_chip(cart);
    return;
  }
  s_chip_cu[why][target <= clk]++;   /* the rare spans */
  while (clk < target) {
    const uint64_t step = target - clk > CART_LAZY_CHUNK ? clk + CART_LAZY_CHUNK : target;
    cart_chip_sync(cart, step);
    const uint64_t now = cart_chip_clock(cart);
    if (now == clk) break;   /* the chip declined (re-entered from its own bus access) */
    clk = now;
  }
  cart_link_ack_chip(cart);
}



/* The ack of a lazy chip's catch-up (Super FX, Cx4, DSP-1): its clock and quiet horizon. */
static void cart_link_ack_chip(Cart *cart) {
  if (!cart->twoWay) return;
  const uint64_t clk = cart_chip_clock(cart);
  uint64_t h = 0;
  if (cart->superfx) h = superfx_quiet_until(cart->superfx, clk);
  else if (cart->cx4) h = cx4_quiet_until(cart->cx4, clk);
  else if (cart->dsp1) h = dsp1_quiet_until(cart->dsp1, clk);
  cart_link_publish_ack(cart, clk, h);
}

static inline int cart_lazy_chip_ok(const Cart *cart) {
  if (cart->superfx) {
    const SuperFx *f = cart->superfx;   /* superfx_lazy_ok, inline */
    return f->pc_hook_count == 0 && f->enhancement_mode == kSuperFxEnhancement_None && !f->presentation;
  }
  if (cart->cx4) return cx4_lazy_ok(cart->cx4);
  return 1;
}

static void cart_sync_to(Cart *cart, uint64_t master_clock) {
  if (cart->superfx || cart->cx4 || cart->dsp1) {
    if (cart_lazy_enabled() && cart_lazy_chip_ok(cart)) {
      if (master_clock > cart->lazyClock) {
        cart->lazyClock = cart->lazyTarget = master_clock;   /* the common case: just note it */
        cart->waitAhead = 0;
      } else if (master_clock < cart->lazyClock && cart->waitAhead) {
        /* a signal wait ran the chip ahead of the S-CPU: this boundary is before the chip's clock, which is no reset */
      } else if (master_clock < cart->lazyClock) {
        /* The chips' reset path (clock set back, credit dropped): it must see
         * the chip at the recorded clock first, then applies at once. */
        cart_catch_up_why(cart, 3);
        cart_chip_sync(cart, master_clock);
        cart->lazyClock = master_clock;
        cart_link_restart(cart);   /* a different timeline from here: the announced future is dropped, the line level is the chip's now */
      }
    } else {
      cart_catch_up_why(cart, 4);
      cart_chip_sync(cart, master_clock);
      cart->lazyClock = master_clock;
    }
  }
  /* S-DD1: sdd1_sync is empty; nothing to run or defer. */
  if (cart->sa1) {
    if (__builtin_expect(sa1_queue_high(cart->sa1), 0)) sa1_catch_up(cart->sa1);   /* the S-CPU's own check of the queue's fill */
    sa1_sync_at(cart->sa1, master_clock, cart->cpuBusAddress);
    /* the SA-1's ack: where it got to (a deferred call has run nowhere yet and acks nothing) and its quiet horizon */
    if (cart->twoWay && !sa1_deferred(cart->sa1)) cart_link_publish_ack(cart, sa1_frontier(cart->sa1), sa1_ack_horizon(cart->sa1));
  }
}

void cart_sync_coprocessors(Cart *cart, uint64_t master_clock) {
  if (!cart) return;
  if (__builtin_expect(cart->sa1PresyncHook != NULL, 0)) cart->sa1PresyncHook();
  cart_sync_to(cart, master_clock);
}

/* An S-CPU access to the cartridge: every chip is synced to the access's own time, the start of its bus cycle entry in the queue
 * (cpu_log_access_time), read after the board's presync hook has published the cycles up to this access. A lazy chip is never
 * set back: an access earlier than the clock the chip was already synced to (a boundary sync at the end of an instruction or
 * block ran first) finds the chip ahead and observes it there. */
static inline void cart_sync_access(Cart *cart, uint8_t bank, uint16_t adr, int write) {
#if DESYNC_POLL
  s_acc_adr = ((uint32_t)bank << 16) | adr; s_acc_write = write;
#else
  (void)bank; (void)adr; (void)write;
#endif
  if (__builtin_expect(cart->sa1PresyncHook != NULL, 0)) cart->sa1PresyncHook();
  const uint64_t t = cpu_log_access_time(cart);
  if (!cart->sa1 && t < cart->lazyClock) {
    cart_catch_up_why(cart, 5);
    return;
  }
  cart_sync_to(cart, t);
  cart_catch_up_why(cart, 6);
}

/* ---- The signal wait's hookups (chip_wait.h): one table entry per chip ---- */
typedef struct CartWaitEntry { const ChipWaitHook *hook; size_t chip_off; } CartWaitEntry;
static const CartWaitEntry s_wait_table[] = {
  { &superfx_wait_hook, offsetof(Cart, superfx) },
  { &cx4_wait_hook, offsetof(Cart, cx4) },
};
#define CART_WAIT_N (sizeof s_wait_table / sizeof s_wait_table[0])
/* SNESRECOMP_ANNOUNCE_OFF=name,name,... (or "all") turns hookups off at run time; nothing else changes (the behavior is then the stepwise one). */
static int cart_wait_off(const char *name) {
  static const char *list; static int init;
  if (!init) { init = 1; list = getenv("SNESRECOMP_ANNOUNCE_OFF"); }
  if (!list || !*list) return 0;
  if (!strcmp(list, "all")) return 1;
  const size_t n = strlen(name);
  for (const char *p = list; *p;) {
    const char *e = strchr(p, ',');
    const size_t len = e ? (size_t)(e - p) : strlen(p);
    if (len == n && !strncmp(p, name, n)) return 1;
    if (!e) break;
    p = e + 1;
  }
  return 0;
}
static void *cart_wait_chip(const Cart *cart, const CartWaitEntry *w) { return *(void *const *)((const char *)cart + w->chip_off); }
const ChipWaitHook *cart_wait_find(const Cart *cart, uint32_t adr, uint8_t *mask) {
  const uint8_t bank = (uint8_t)(adr >> 16);
  if (!(bank < 0x40u || (bank >= 0x80u && bank < 0xC0u))) return NULL;
  const uint16_t a = (uint16_t)adr;
  for (size_t i = 0; i < CART_WAIT_N; i++) {
    const ChipWaitHook *h = s_wait_table[i].hook;
    void *chip = cart_wait_chip(cart, &s_wait_table[i]);
    if (!chip || cart_wait_off(h->name) || !h->present(chip)) continue;
    for (unsigned r = 0; r < h->nranges; r++)
      if (a >= h->ranges[r].lo && a < h->ranges[r].hi) { if (mask) *mask = h->ranges[r].mask; return h; }
  }
  return NULL;
}
uint64_t cart_wait_hold(Cart *cart, const ChipWaitHook *h, uint64_t from, uint64_t limit) {
  void *chip = NULL;
  for (size_t i = 0; i < CART_WAIT_N; i++) if (s_wait_table[i].hook == h) chip = cart_wait_chip(cart, &s_wait_table[i]);
  cart_sync_coprocessors(cart, from);   /* the chip is where stepwise syncing would have left it ... */
  cart_catch_up_why(cart, 11);          /* ... then run once to the hold */
  const uint64_t v = h->hold(chip, from, limit);
  const uint64_t clk = cart_chip_clock(cart);
  cart->lazyTarget = 0;
  if (clk > from) { cart->waitAhead = clk; cart->lazyClock = clk; }
  else if (clk < from) cart->lazyTarget = from;   /* the hold left the chip behind the S-CPU: the next catch-up runs it on, as stepwise syncing would */
  return v;
}

int cart_coproc_irq_slow(Cart *cart) {
  if (!cart) return 0;
  if (cart->superfx) {
    SuperFx *f = cart->superfx;
    if (f->irq_pending) return 1;   /* only an S-CPU read of $3031 clears it */
    /* superfx_irq_possible, inline: STOP raises the line only while the GSU
     * runs and CFGR.IRQ is clear. */
    if (cart->lazyTarget && !(f->cfgr & 0x80) && ((f->sfr & SFX_SFR_G) || f->romcl || f->ramcl)) {
      cart_catch_up_why(cart, 7);
      return f->irq_pending;
    }
    return 0;
  }
  if (cart->cx4) {
    if (cx4_irq_pending(cart->cx4)) return 1;
    if (cart->lazyTarget && cx4_irq_possible(cart->cx4)) {
      cart_catch_up_why(cart, 7);
      return cx4_irq_pending(cart->cx4);
    }
  }
  return 0;
}

void cart_saveload_clocks(Cart *cart, SaveLoadInfo *sli) {
  if (!cart) return;
  cart_catch_up_why(cart, 8);
  cx4_saveload_clock(cart->cx4, sli);
  dsp1_saveload_clock(cart->dsp1, sli);
  cart->lazyTarget = 0;
  cart->waitAhead = 0;
  cart->lazyClock = cart_chip_clock(cart);
}

/* Which S-CPU accesses to a SuperFX board can see the GSU's progress, judged
 * from the (possibly stale) chip state: that state is a valid earlier state of
 * an autonomous machine, and SFR.G, SCMR and the in-flight counters change
 * only by S-CPU writes (IO accesses always catch up) or by the GSU running.
 *  - registers: always;
 *  - ROM: the value depends on the GSU only while it runs and owns ROM
 *    (G and SCMR.RON): then G itself may have dropped (STOP);
 *  - RAM: the GSU writes it while it runs or has an access in flight. */
static inline int cart_sfx_rom_depends(const SuperFx *f) {
  return (f->sfr & SFX_SFR_G) && (f->scmr & 0x10u);
}
static inline int cart_sfx_ram_depends(const SuperFx *f) {
  return (f->sfr & SFX_SFR_G) || f->romcl || f->ramcl;
}

uint64_t cart_coproc_quiet_until(const Cart *cart_in, uint64_t now) {
  uint64_t q = UINT64_MAX, t;
  if (!cart_in) return q;
  /* Logically const: the chips are caught up to the clock they are deemed to
   * be at (what eager syncing would have left), then asked. */
  Cart *cart = (Cart *)cart_in;
  cart_catch_up_why(cart, 9);
  if (cart->superfx && (t = superfx_quiet_until(cart->superfx, now)) < q) q = t;
  if (cart->cx4 && (t = cx4_quiet_until(cart->cx4, now)) < q) q = t;
  if (cart->dsp1 && (t = dsp1_quiet_until(cart->dsp1, now)) < q) q = t;
  if (cart->sdd1 && (t = sdd1_quiet_until(cart->sdd1, now)) < q) q = t;
  if (cart->sa1 && !sa1_quiescent(cart->sa1) && now < q) q = now;
  return q;
}

/* cart_coproc_quiet_until for the S-CPU's IRQ poll only: the clock before which no coprocessor can raise the IRQ line the S-CPU sees.
 * The other chips are as they are there; the SA-1's line is low while neither of its enables is set, whatever it runs. */
uint64_t cart_coproc_irq_quiet_until(const Cart *cart_in, uint64_t now) {
  if (!cart_in) return UINT64_MAX;
  if (!cart_in->sa1 && !cart_in->horizonIrqOnly) return cart_coproc_quiet_until(cart_in, now);   /* switched off: the full horizon */
  if (!cart_in->sa1) {
    /* Only the Super FX and the Cx4 have an IRQ line toward the S-CPU (cart_load sets coprocIrq for those two only: the DSP-1 and the S-DD1
     * have no interrupt output at all, so their IRQ horizon is "never"). A chip that cannot raise its line from the state it was last caught
     * up to cannot raise it later either: what makes it possible (the GSU's G, the Cx4's run / lock / suspend, an IRQ enable) is set only by
     * an S-CPU write, which catches the chip up first. The stale state therefore answers "never" without a catch-up (reason 9); a chip that
     * may raise it gets the exact horizon after one. */
    const int gsu = cart_in->superfx && superfx_irq_possible(cart_in->superfx);
    const int cx4 = cart_in->cx4 && cx4_irq_possible(cart_in->cx4);
    if (!gsu && !cx4 && !(cart_in->superfx && cart_in->superfx->irq_pending) && !(cart_in->cx4 && cx4_irq_pending(cart_in->cx4))) return UINT64_MAX;
    return cart_coproc_quiet_until(cart_in, now);
  }
  Cart *cart = (Cart *)cart_in;
  uint64_t q = UINT64_MAX, t;
  if (cart->superfx && (t = superfx_quiet_until(cart->superfx, now)) < q) q = t;
  if (cart->cx4 && (t = cx4_quiet_until(cart->cx4, now)) < q) q = t;
  if (cart->dsp1 && (t = dsp1_quiet_until(cart->dsp1, now)) < q) q = t;
  if (cart->sdd1 && (t = sdd1_quiet_until(cart->sdd1, now)) < q) q = t;
  if (sa1_cpu_irq_enabled(cart->sa1)) {
    t = sa1_cpu_irq_quiet_until(cart->sa1, now);   /* exact horizon (a verified loop, no SA-1 running) */
    if (!t) { cart_catch_up_why(cart, 10); if (!sa1_quiescent(cart->sa1)) t = now; else t = UINT64_MAX; }
    if (t < q) q = t;
  }
  return q;
}

void cart_note_cpu_bus(Cart *cart, uint8_t bank, uint16_t address) {
  if (cart)
    cart->cpuBusAddress = ((uint32_t)bank << 16) | address;
}

/* ---- the two-way queue: chip -> S-CPU link (announce.h) ---- */
static uint64_t s_link_stat[4];
void cart_link_stats(uint64_t out[4]) { for (int i = 0; i < 4; i++) out[i] = s_link_stat[i]; }
static void cart_link_report(void) {
  if (s_report_cart && s_report_cart->sa1) {
    uint64_t q[6], cu[16];
    sa1_queue_stats(s_report_cart->sa1, q); sa1_catch_up_stats(cu);
    fprintf(stderr, "[sa1q] entries 131072 (high mark 98304) high-water %llu, patterns 8192 (high mark 6144) high-water %llu, replayed %llu, full-assertions %llu; catch-ups by read: register %llu memory %llu; by write: register %llu memory %llu (of %llu); value entries %llu, high-water %llu\n",
            (unsigned long long)q[0], (unsigned long long)q[3], (unsigned long long)q[1], (unsigned long long)q[2], (unsigned long long)cu[4], (unsigned long long)cu[5], (unsigned long long)cu[12], (unsigned long long)cu[13],
            (unsigned long long)(cu[1] + cu[2] + cu[3] + cu[4] + cu[5] + cu[6] + cu[7] + cu[8] + cu[9] + cu[10] + cu[11] + cu[12] + cu[13] + cu[14]), (unsigned long long)q[4], (unsigned long long)q[5]);
    fprintf(stderr, "[sa1cu] by reason: 1=%llu 2=%llu 3=%llu 4(reg read)=%llu 5(mem read)=%llu 6=%llu 7=%llu 8=%llu 9=%llu 10=%llu 11=%llu 12(reg write)=%llu 13(mem write)=%llu 14(DMA mem read)=%llu\n", (unsigned long long)cu[1], (unsigned long long)cu[2], (unsigned long long)cu[3], (unsigned long long)cu[4], (unsigned long long)cu[5], (unsigned long long)cu[6], (unsigned long long)cu[7], (unsigned long long)cu[8], (unsigned long long)cu[9], (unsigned long long)cu[10], (unsigned long long)cu[11], (unsigned long long)cu[12], (unsigned long long)cu[13], (unsigned long long)cu[14]);
  }
  fprintf(stderr, "[link] irq entries consumed=%llu acks taken=%llu polled/consumed disagreements=%llu\n",
          (unsigned long long)s_link_stat[0], (unsigned long long)s_link_stat[1], (unsigned long long)s_link_stat[2]);
}

static uint32_t cart_link_line_now(const Cart *cart) {
  if (cart->sa1) return sa1_irq_line_now(cart->sa1);
  if (cart->coprocIrq) return *cart->coprocIrq ? 1u : 0u;
  return 0;
}
void cart_link_restart(Cart *cart) {
  if (!cart || !cart->twoWay) return;
  announce_restart(&cart->link, cart_link_line_now(cart), 0);   /* the chips' own clocks: a chip behind the S-CPU raises at a time before the S-CPU's frontier */
}
uint32_t cart_link_irq(Cart *cart, uint64_t now) {
  if (!cart->twoWay) return 0;
  const uint32_t before = cart->link.count;
  const uint32_t w = announce_consume_level(&cart->link, now);
  s_link_stat[0] += before - cart->link.count;
  return w;
}
int cart_link_decide(Cart *cart, uint64_t now, int polled) {
  if (!cart->twoWay) return polled;
  const uint32_t w = cart_link_irq(cart, now);
  cart_link_ack(cart, NULL);
  if ((w != 0) != (polled != 0)) {
    s_link_stat[2]++;
    static int dbg = -1, shown;
    if (dbg < 0) dbg = getenv("SNESRECOMP_LINK_DEBUG") != NULL;
    if (dbg && shown++ < 12)
      fprintf(stderr, "[link] disagree now=%llu polled=%d wire=%u entries=%u due=%llu chip=%llu lazyClock=%llu lazyTarget=%llu frontier=%llu\n", (unsigned long long)now, polled,
              cart->link.wire, cart->link.count, (unsigned long long)announce_irq_due(&cart->link), (unsigned long long)cart_chip_clock(cart),
              (unsigned long long)cart->lazyClock, (unsigned long long)cart->lazyTarget, (unsigned long long)cart->link.frontier);
  }
  return cart->twoWay >= 2 ? w != 0 : polled;
}
uint64_t cart_link_irq_due(const Cart *cart) { return cart->twoWay ? announce_irq_due(&cart->link) : UINT64_MAX; }
bool cart_link_ack(Cart *cart, AnnounceEntry *out) {
  if (!cart->twoWay || !announce_take_ack(&cart->link, out)) return false;
  s_link_stat[1]++;
  return true;
}
/* The chip's side of a catch-up call: where it got to and its new quiet horizon. */
static inline void cart_link_publish_ack(Cart *cart, uint64_t frontier, uint64_t horizon) {
  announce_publish_ack(&cart->link, 0, frontier, false, horizon);
}

/* Part 2 of the S-CPU block merge on an SA-1 board (designs/central-queue.md): a block entered with I clear while the SA-1 can raise its
 * IRQ line and nothing says when (no exact horizon). The SA-1 is caught up to where the S-CPU is (what the boundary before the block does
 * in per-instruction mode), then, once the block's cycles are published, run to the block end stopping at its raise. */
bool cart_sa1_probe_ok(Cart *cart) {
  if (!cart || !cart->sa1 || cart->twoWay < 2 || cart->superfx || cart->cx4 || cart->dsp1 || cart->sdd1) return false;
  if (!sa1_cpu_irq_enabled(cart->sa1) || cart_link_irq_due(cart) != UINT64_MAX) return false;
  return true;
}
/* cart_sa1_probe_prepare with `w` watched: false too when the catch-up wrote into the range (a write before the laps' first read: the laps would
 * read the new value, and no run after this sees it) */
bool cart_sa1_prepare_watched(Cart *cart, const Sa1Watch *w, unsigned n) {
  sa1_watch_set(cart->sa1, w, n);
  bool ok = cart_sa1_probe_prepare(cart);
  const uint32_t hits = sa1_watch_hits(cart->sa1);
  sa1_watch_set(cart->sa1, NULL, 0);
  for (unsigned i = 0; ok && i < n; i++) if (!sa1_watch_unchanged(cart->sa1, &w[i])) ok = false;
  return ok && !hits;
}
bool cart_sa1_probe_prepare(Cart *cart) {
  sa1_catch_up(cart->sa1);   /* S-CPU value entries applied, the deferred calls run: what the SA-1 is before the block */
  return !sa1_queue_pending_writes(cart->sa1);
}
/* Run the SA-1 to `target`, stopping at its raise. True: it raised, `*at` is the raise's time (the first unconsumed IRQ entry). */
bool cart_sa1_run_to_raise(Cart *cart, uint64_t target, uint64_t *at) {
  const uint8_t r = sa1_run_until(cart->sa1, target, SA1_UNTIL_RAISE);
  if (cart->twoWay && !sa1_deferred(cart->sa1)) cart_link_publish_ack(cart, sa1_frontier(cart->sa1), sa1_ack_horizon(cart->sa1));
  *at = cart_link_irq_due(cart);
  return r != 0 && *at != UINT64_MAX;
}

/* The S-CPU poll skip (designs/central-queue.md, SA-1 write announcements): run the SA-1 to `target`, stopping at its first write into
 * the watched ranges or at its raise. True: it stopped, `*at` is the write's clock (taken off the link) or the raise's. */
bool cart_sa1_run_to_write(Cart *cart, uint64_t target, const Sa1Watch *w, unsigned n, uint64_t *at, bool *is_write) {
  sa1_watch_set(cart->sa1, w, n);
  const uint8_t r = sa1_run_until(cart->sa1, target, SA1_UNTIL_WRITE | SA1_UNTIL_RAISE);
  sa1_watch_set(cart->sa1, NULL, 0);
  if (cart->twoWay && !sa1_deferred(cart->sa1)) cart_link_publish_ack(cart, sa1_frontier(cart->sa1), sa1_ack_horizon(cart->sa1));
  *at = UINT64_MAX;
  *is_write = false;
  for (uint32_t i = 0; i < cart->link.count; i++) {
    const AnnounceEntry *e = ann_at(&cart->link, i);
    if (e->what == ANN_SA1W) { *at = e->time; *is_write = true; ann_remove(&cart->link, i); break; }
  }
  const uint64_t irq = cart_link_irq_due(cart);
  if (irq < *at) { *at = irq; *is_write = false; }
  return r != 0 && *at != UINT64_MAX;
}

void cpu_log_reset(Cart *cart) {
  cart->logLastStart = cart->logEnd = cart->logAccessStart = 0;
  g_frontier = 0;
  cart->logRefreshStart = cart->logRefreshEnd = 0;
  cart->logPred = false;
  cart->logCount = 0;
  cart_link_restart(cart);
}

void cpu_log_restart(Cart *cart, uint64_t clock) {
  if (!cart) return;
  cpu_log_reset(cart);
  cart->logAccessStart = clock;
  g_frontier = cart->logEnd = clock;   /* the frontier: nothing is published yet, the loaded clock is where the log will start */
  cart_link_restart(cart);
  if (cart->sa1) sa1_cpu_log_reset(cart->sa1);
}

void cpu_log_dump(const Cart *cart, FILE *out) {
  const uint32_t n = cart->logCount < 64 ? cart->logCount : 64;
  for (uint32_t i = 0; i < n; i++) {
    const uint32_t k = (cart->logCount - n + i) & 63;
    fprintf(out, "  entry %u: start=%llu length=%u address=%06x kind=%d\n", cart->logCount - n + i,
            (unsigned long long)cart->logRecent[k].start, cart->logRecent[k].length, cart->logRecent[k].address,
            cart->logRecent[k].kind);
  }
}

bool cpu_log_check_clock(Cart *cart, uint64_t clock, uint64_t in_flight) {
#if CPU_LOG_CHECK
  if (!cart->logCount || clock <= cpu_log_frontier(cart) + in_flight) return true;
  static int count_only = -1;
  if (count_only < 0) count_only = getenv("SNESRECOMP_LOG_CHECK_COUNT") != NULL;
  cart->logOrderViolations++;
  if (desync_audit() ? desync_audit_report(DESYNC_LOG_AHEAD) : (!count_only || cart->logOrderViolations <= 12)) {
    FILE *out = desync_audit() ? desync_audit_file() : stderr;
    fprintf(out, "CPULOG: the clock runs ahead of the log: clock=%llu, the log ends at %llu (allowed lead %llu)\n",
            (unsigned long long)clock, (unsigned long long)cpu_log_frontier(cart), (unsigned long long)in_flight);
    cpu_log_dump(cart, out);
    if (rtl_timing_audit_context && desync_audit()) rtl_timing_audit_context(out, "log_ahead");
  }
  if (!count_only && !desync_audit()) abort();
  return false;
#else
  (void)cart; (void)clock; (void)in_flight;
  return true;
#endif
}

/* The one append point's rules (cpu_log.h). Kinds: Sa1CpuCycleKind. HALT is a note (the S-CPU's clock goes on past a stretch
 * that follows as entries), IDLE/IDLE_END open and close a wait: only the start order applies to them. The call that repeats
 * the anticipated fetch is that entry, confirmed. */
static void cart_log_hash_entry(uint64_t start, uint32_t length, uint32_t address, int kind);
static void cpu_log_admit(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind) {
  if (kind == SA1_CPU_CYCLE_HALT) return;
  if (!length && kind != SA1_CPU_CYCLE_IDLE_END) return;
  if (kind == SA1_CPU_CYCLE_BUS && cart->logPred && start == cart->logPredStart && length == cart->logPredLength &&
      address == cart->logPredAddress) {
    cart->logPred = false;   /* the fetch the instruction before predicted: that entry, confirmed */
    cart->logAccessStart = start;
    return;
  }
  /* A DRAM refresh inside a general DMA that an HDMA halt of the same stretch has been logged past (both fall at one point):
   * it takes the bus where the log ends, nothing published is moved. */
  if (kind == SA1_CPU_CYCLE_REFRESH && cart->logCount && start < cart->logLastStart) start = cart->logEnd;
#if CPU_LOG_CHECK
  if (cart->logCount && start < cart->logLastStart) {
    desync_note(DESYNC_LOG_ORDER);
    static int count_only = -1;
    if (count_only < 0) count_only = getenv("SNESRECOMP_LOG_CHECK_COUNT") != NULL;
    cart->logOrderViolations++;
    if (desync_audit() ? desync_audit_report(DESYNC_LOG_ORDER) : (!count_only || cart->logOrderViolations <= 12)) {
      FILE *out = desync_audit() ? desync_audit_file() : stderr;
      fprintf(out, "CPULOG: out-of-order append: start=%llu length=%u address=%06x kind=%d, the latest entry starts at %llu\n",
              (unsigned long long)start, length, address, kind, (unsigned long long)cart->logLastStart);
      fprintf(out, "  anticipated fetch: open=%d start=%llu length=%u address=%06x\n", cart->logPred,
              (unsigned long long)cart->logPredStart, cart->logPredLength, cart->logPredAddress);
      cpu_log_dump(cart, out);
      if (rtl_timing_audit_context && desync_audit()) rtl_timing_audit_context(out, "log_order");
    }
    if (!count_only && !desync_audit()) abort();
  }
  {
    const uint32_t k = cart->logCount & 63;
    cart->logRecent[k].start = start; cart->logRecent[k].length = length;
    cart->logRecent[k].address = address; cart->logRecent[k].kind = (uint8_t)kind;
  }
#endif
#if !CPU_LOG_CHECK   /* release: only the anticipated fetch (one per instruction) is compared (the per-cycle compare cost 0.4%) */
  if (__builtin_expect(start < cart->logLastStart, 0) && kind == SA1_CPU_CYCLE_NEXT && cart->logCount)
    desync_note(DESYNC_LOG_ORDER);
#endif
  cart->logCount++;
  if (s_log_hash_on) cart_log_hash_entry(start, length, address, kind);
  if (kind == SA1_CPU_CYCLE_NEXT) {
    cart->logPred = true;
    cart->logPredStart = start; cart->logPredLength = length; cart->logPredAddress = address;
  } else if (kind == SA1_CPU_CYCLE_BUS || kind == SA1_CPU_CYCLE_IDLE) {
    if (kind == SA1_CPU_CYCLE_BUS) cart->logAccessStart = start;
    cart->logPred = false;   /* a cycle that is not the predicted fetch: the prediction is cut by it */
  }
  if (kind == SA1_CPU_CYCLE_REFRESH) { cart->logRefreshStart = start; cart->logRefreshEnd = start + length; }
  if (kind != SA1_CPU_CYCLE_IDLE_END) {
    cart->logLastStart = start;
    cart->logEnd = g_frontier = start + length;
  }
}

void cart_note_cpu_cycle(Cart *cart, uint64_t start, uint32_t length, uint32_t address, int kind) {
  if (cart) cart->logIncoming = start;
  if (cart && __builtin_expect(cart->cycleLogHook != NULL, 0)) cart->cycleLogHook();
  if (cart) cpu_log_admit(cart, start, length, address, kind);
  if (cart && cart->sa1)
    sa1_note_cpu_cycle(cart->sa1, start, length, address, (Sa1CpuCycleKind)kind);
}

/* One compiled instruction's bus cycles as one entry (Sa1Pattern), through the same append point: every cycle of the pattern is
 * admitted as the plain call for it would be (the same order check, hash, confirmation of the anticipated fetch, frontier), then the
 * SA-1's ring stores the entry once. The pattern's cycles run back to back from `start`. */
void cart_note_cpu_pattern(Cart *cart, uint64_t start, const Sa1Pattern *p) {
  if (!cart) return;
  cart->logIncoming = start;
  if (__builtin_expect(cart->cycleLogHook != NULL, 0)) cart->cycleLogHook();
  uint64_t t = start;
  for (unsigned i = 0; i < p->n; i++) {
    const uint32_t adr = p->addr ? p->addr[i] : i ? p->last_addr : p->first_addr;
    /* an instruction of a merged block after the first: the log one instruction at a time has its fetch anticipated at the previous
     * one's end, then confirmed by the cycle; the same two admissions here, so the log is the same */
    if ((p->starts >> i) & 1u) cpu_log_admit(cart, t, p->len[i], adr, SA1_CPU_CYCLE_NEXT);
    cpu_log_admit(cart, t, p->len[i], adr, SA1_CPU_CYCLE_BUS);
    t += p->len[i];
  }
  if (cart->sa1) sa1_note_cpu_pattern(cart->sa1, start, p);
}

/* One lap of a wait loop as the log one instruction at a time has it: the cycles of the pattern back to back from `t` (the
 * pattern's `starts` bits mark the instructions after the first), then, with `trail`, the fetch of the loop head the next lap opens
 * with, anticipated at this lap's end and confirmed by the next lap's first cycle. Returns the clock after the lap. */
static uint64_t cpu_log_admit_lap(Cart *cart, uint64_t t, const Sa1Pattern *p, bool trail) {
  for (unsigned i = 0; i < p->n; i++) {
    const uint32_t adr = p->addr ? p->addr[i] : i ? p->last_addr : p->first_addr;
    if ((p->starts >> i) & 1u) cpu_log_admit(cart, t, p->len[i], adr, SA1_CPU_CYCLE_NEXT);
    cpu_log_admit(cart, t, p->len[i], adr, SA1_CPU_CYCLE_BUS);
    t += p->len[i];
  }
  if (trail) cpu_log_admit(cart, t, p->len[0], p->addr ? p->addr[0] : p->first_addr, SA1_CPU_CYCLE_NEXT);
  return t;
}

/* `reps` identical laps of a wait loop as ONE entry (the S-CPU skipped them; nothing in them but its own bus cycles: no refresh,
 * no DMA). The log it leaves is the log of the stepped laps: every cycle admitted as the one-by-one log would (so the entry count
 * and, when SNESRECOMP_SA1_LOG_HASH is on, the hash are those of the stepped laps), the SA-1's ring stores the iterations once with
 * a repeat count. Without the hash the laps after the second are one multiplication: the second lap leaves the steady state, a lap
 * later is the same shifted by the lap's length. The pattern is one lap (its cycles, `starts` at the instructions after the
 * first).
 * Where the log stands when it is called decides the ends. With the loop head's fetch anticipated at `start` (the interpreter's idle
 * skip, at an instruction boundary) the first lap's first cycle confirms it and the log ends with the head's fetch anticipated for the
 * lap that runs next. Without (a compiled back edge: the closing branch's cycles are published, its end, which anticipates the next
 * fetch, comes after) the anticipation the stepped log has before the first lap is made here and the one after the last lap is left
 * to the instruction's end, which comes next at the new clock. */
void cart_note_cpu_pattern_rep(Cart *cart, uint64_t start, const Sa1Pattern *p, uint32_t reps) {
  if (!cart || !reps) return;
  cart->logIncoming = start;
  if (__builtin_expect(cart->cycleLogHook != NULL, 0)) cart->cycleLogHook();
  const uint32_t adr0 = p->addr ? p->addr[0] : p->first_addr;
  const bool open = cart->logPred && cart->logPredStart == start && cart->logPredLength == p->len[0] && cart->logPredAddress == (adr0 & 0xffffffu);
  uint64_t t = start;
  if (!open) {
    cpu_log_admit(cart, start, p->len[0], adr0, SA1_CPU_CYCLE_NEXT);
    if (cart->sa1) sa1_note_cpu_cycle(cart->sa1, start, p->len[0], adr0, SA1_CPU_CYCLE_NEXT);
  }
  const uint32_t trailing = open ? reps : reps - 1u;   /* laps that end with the anticipated head fetch */
  uint32_t done = 0;
  const uint32_t direct = s_log_hash_on ? trailing : (trailing < 2u ? trailing : 2u);
  uint32_t count1 = 0;
  for (; done < direct; done++) {
    t = cpu_log_admit_lap(cart, t, p, true);
    if (done == 0) count1 = cart->logCount;
  }
  if (done < trailing) {
    const uint32_t delta = cart->logCount - count1;   /* entries one steady lap adds */
    const uint64_t more = trailing - done, shift = more * p->own;
    cart->logCount += (uint32_t)more * delta;
    cart->logLastStart += shift; cart->logEnd += shift; g_frontier += shift; cart->logAccessStart += shift;
    if (cart->logPred) cart->logPredStart += shift;
    t += shift;
  }
  if (!open) t = cpu_log_admit_lap(cart, t, p, false);
  if (cart->sa1) {
    sa1_note_cpu_pattern_rep(cart->sa1, start, p, reps);
    if (open) sa1_note_cpu_cycle(cart->sa1, t, p->len[0], adr0, SA1_CPU_CYCLE_NEXT);
  }
}

/* SNESRECOMP_SA1_LOG_HASH (default off): FNV-1a over every S-CPU cycle-log entry the SA-1
 * model receives (start, end, length, address, kind, in call order), with the entry count,
 * printed to stderr at exit as "SA1LOGHASH hash=... count=...". Compare two runs of the
 * same ROM (compiled vs --interpreted) to see whether the cycle streams are identical.
 * Chosen at cart_load: when the variable is unset the hook is cart_note_cpu_cycle itself,
 * so the feature costs nothing. */
static uint64_t s_log_hash = 1469598103934665603ULL;
static uint64_t s_log_count;
static int s_log_hash_atexit;

static int cart_log_hash_enabled(void) {
  const char *e = getenv("SNESRECOMP_SA1_LOG_HASH");
  return e && *e;
}

static void cart_log_hash_mix(uint64_t v) {
  for (int i = 0; i < 8; i++) {
    s_log_hash ^= (v >> (8 * i)) & 0xffu;
    s_log_hash *= 1099511628211ULL;
  }
}

static void cart_log_hash_report(void) {
  fprintf(stderr, "SA1LOGHASH hash=%016llx count=%llu\n",
          (unsigned long long)s_log_hash, (unsigned long long)s_log_count);
}

/* The hash covers the entries of the log (appended: not a confirmation, not a note), in the order they were appended. */
static void cart_log_hash_entry(uint64_t start, uint32_t length, uint32_t address, int kind) {
  if (!s_log_hash_atexit) {
    s_log_hash_atexit = 1;
    atexit(cart_log_hash_report);
  }
  cart_log_hash_mix(start);
  cart_log_hash_mix(start + length);
  cart_log_hash_mix(length);
  cart_log_hash_mix(address);
  cart_log_hash_mix((uint64_t)(uint32_t)kind);
  s_log_count++;
  /* SNESRECOMP_SA1_LOG_HASH_EVERY=n prints the running hash every n entries; SNESRECOMP_SA1_LOG_WINDOW=a-b prints entries a..b
   * (to find where two runs' logs first differ). */
  static unsigned long every = (unsigned long)-1, wa, wb;
  if (every == (unsigned long)-1) {
    const char *e = getenv("SNESRECOMP_SA1_LOG_HASH_EVERY"), *w = getenv("SNESRECOMP_SA1_LOG_WINDOW");
    every = e ? strtoul(e, NULL, 10) : 0;
    if (w) sscanf(w, "%lu-%lu", &wa, &wb);
  }
  if (every && s_log_count % every == 0) fprintf(stderr, "SA1LOGCK %llu %016llx\n", (unsigned long long)s_log_count, (unsigned long long)s_log_hash);
  if (wb && s_log_count >= wa && s_log_count <= wb)
    fprintf(stderr, "SA1LOGENT %llu %llu %u %06x %d\n", (unsigned long long)s_log_count, (unsigned long long)start, length, address, kind);
}

/* The SA1LOGHASH state (the hash and the entry count), and the switch the environment sets at cart_load (for tests). */
void cart_log_hash_state(uint64_t *hash, uint64_t *count) { *hash = s_log_hash; *count = s_log_count; }
void cart_log_hash_set(int on) { s_log_hash_on = on; }
void cpu_log_mark(const Cart *cart, CpuLogMark *m) {
  m->logAccessStart = cart->logAccessStart; m->logLastStart = cart->logLastStart; m->logEnd = cart->logEnd;
  m->logIncoming = cart->logIncoming; m->logRefreshStart = cart->logRefreshStart; m->logRefreshEnd = cart->logRefreshEnd;
  m->logPredStart = cart->logPredStart; m->frontier = g_frontier;
  m->logPredLength = cart->logPredLength; m->logPredAddress = cart->logPredAddress; m->logCount = cart->logCount;
  m->logPred = cart->logPred; m->hash = s_log_hash; m->hashCount = s_log_count;
}
void cpu_log_cut_to(Cart *cart, const CpuLogMark *m) {
  cart->logAccessStart = m->logAccessStart; cart->logLastStart = m->logLastStart; cart->logEnd = m->logEnd;
  cart->logIncoming = m->logIncoming; cart->logRefreshStart = m->logRefreshStart; cart->logRefreshEnd = m->logRefreshEnd;
  cart->logPredStart = m->logPredStart; g_frontier = m->frontier;
  cart->logPredLength = m->logPredLength; cart->logPredAddress = m->logPredAddress; cart->logCount = m->logCount;
  cart->logPred = m->logPred; s_log_hash = m->hash; s_log_count = m->hashCount;
}

/* Mirror a linear offset into the image. Every interpreted ROM byte passes
 * here, and the division dominated the lookup; power-of-two images (nearly
 * all) wrap by mask, the rest keep the remainder. */
static inline uint8_t *cart_rom_at(const Cart *cart, uint32_t off) {
  const uint32_t size = cart->romSize;
  return &cart->rom[(size & (size - 1)) == 0 ? off & (size - 1) : off % size];
}

uint8_t *cart_getRomPtr_ref(Cart *cart, uint8_t bank, uint16_t adr) {
  if (!cart || !cart->rom || cart->romSize == 0) return NULL;
  if (bank == 0x7e || bank == 0x7f) return NULL;
  /* Resolve the linear offset for the caller (SDD1 MMC path computes its own) */
  uint32_t off;
  switch (cart->type) {
    case CART_LOROM: {
      if ((((bank >= 0x70 && bank < 0x7e) || bank >= 0xf0)) &&
          adr < 0x8000 && cart->ramSize > 0) return NULL;
      uint8_t canonical = bank & 0x7f;
      /* Up to 2 MiB the ROM is decoded only in the upper half of each bank, as in bsnes: $40-$7D/$C0-$FF
       * :0000-7FFF read open bus (the memory-map test ROM reports none there). */
      if (adr < 0x8000 && (canonical < 0x40 || cart->romSize <= 0x200000 || cart->loromLowHalfOpen)) return NULL;
      off = ((uint32_t)canonical << 15) | (adr & 0x7fff);
      break;
    }
    case CART_DSP1: {
      if (cart_is_dsp1_window(cart, bank, adr)) return NULL;
      if ((((bank >= 0x70 && bank < 0x7e) || bank >= 0xf0)) &&
          adr < 0x8000 && cart->ramSize > 0) return NULL;
      uint8_t canonical = bank & 0x7f;
      if (adr < 0x8000 && canonical < 0x40) return NULL;
      off = ((uint32_t)canonical << 15) | (adr & 0x7fff);
      break;
    }
    case CART_DSP1_HIROM: {
      if (cart_is_dsp1_window(cart, bank, adr) ||
          (cart->ramSize > 0 && cart_is_dsp1_sram_window(cart, bank, adr)))
        return NULL;
      uint8_t canonical = bank & 0x7f;
      if (adr < 0x8000 && canonical < 0x40) return NULL;
      off = ((uint32_t)(canonical & 0x3f) << 16) | adr;
      break;
    }
    case CART_HIROM: {
      uint8_t canonical = bank & 0x7f;
      if (adr < 0x8000 && canonical < 0x40) return NULL;
      off = ((uint32_t)(canonical & 0x3f) << 16) | adr;
      break;
    }
    case CART_EXLOROM: {
      if (adr < 0x8000 && (bank & 0x7f) < 0x40) return NULL;
      if (cart->ramSize > 0 && cart_is_lorom_sram_window(bank, adr)) return NULL;
      off = cart_exlorom_rom_offset(bank, adr);
      break;
    }
    case CART_EXHIROM: {
      if (adr < 0x8000 && (bank & 0x7f) < 0x40) return NULL;
      off = cart_exhirom_rom_offset(bank, adr);
      break;
    }
case CART_CX4: {
      /* Cx4 carts are LoROM. The $6000-$7FFF window in banks $00-$3F/$80-$BF
       * belongs to the coprocessor, not the ROM — return NULL so callers route
       * it through cart_read/cart_write. */
      uint8_t canonical = bank & 0x7f;
      if (adr < 0x8000 && canonical < 0x40) return NULL;
      off = ((uint32_t)canonical << 15) | (adr & 0x7fff);
      break;
    }
    case CART_SDD1: {
      /* The $4800-$4807 chip window is never ROM. main reached this via the
       * generic LoROM rule below; this branch checked it outright, and the
       * explicit check is kept because sdd1_lorom_window_offset() runs first. */
      if (cart_is_sdd1_window(cart, bank, adr))
        return NULL;
      /* S-DD1 carts are LoROM. The $4800-$4807 window in banks $00-$3F/$80-$BF
       * belongs to the decompression chip, not the ROM — return NULL so callers
       * route it through cart_read/cart_write. */
      if (bank >= 0xC0 && bank <= 0xFF) {
        /* MMC banking for banks C0-FF via $4804-$4807. Resolve to the linear
         * ROM byte backing this address and return a pointer to it (RomPtr and
         * cart_readLorom dereference the result); NULL when disabled. */
        if (cart->sdd1) {
          uint32_t off = sdd1_mmc_offset(cart->sdd1, ((uint32_t)bank << 16) | adr);
          if (off != UINT32_MAX) {
#if defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE
            static int gpr_trace_on = -1;
            if (gpr_trace_on < 0) gpr_trace_on = getenv("SNESRECOMP_ROM_PTR_TRACE") ? 1 : 0;
            if (gpr_trace_on && off >= 0x5E0000 && off < 0x600000) {
              static unsigned long n;
              if (n++ < 2000000)
                fprintf(stderr, "[romptr] pc=%06X bank=%02X adr=%04X off=%06X val=%02X\n",
                        (unsigned)g_interp816_cur_pc, bank, adr, off, cart->rom[off % cart->romSize]);
            }
#endif
            return cart_rom_at(cart, off);
          }
        }
        return NULL;
      }
      /* Banks $00-$3F/$80-$BF: standard LoROM mapping with the S-DD1 bit-7
       * MMC override from bsnes's mcuRead (banks 20-3F alias the first 1MB
       * when r4805 & 0x80, banks A0-BF when r4807 & 0x80). */
      if (cart->sdd1) {
        uint32_t off2 = sdd1_lorom_window_offset(cart->sdd1, bank, adr);
        if (off2 != UINT32_MAX)
          return cart_rom_at(cart, off2);
      }
      /* Legacy LoROM mapping for the remaining banks (40-7F, or no chip) */
      uint8_t canonical = bank & 0x7f;
      if (adr < 0x8000 && canonical < 0x40) return NULL;
      off = ((uint32_t)canonical << 15) | (adr & 0x7fff);
      break;
    }
    case CART_SA1:
      return sa1_cpu_memory_ptr(cart->sa1, bank, adr);
    default:
      return NULL;
  }
  return cart_rom_at(cart, off);
}

/* ── ROM page table ──────────────────────────────────────────────────────────
 * cart_getRomPtr_ref derives the mapping on every access (type switch, bank tests, mask, chip windows). The mapping only
 * changes at a few points (load, reset, state load, the SA-1 Super MMC registers $2220-$2223, the S-DD1 bank registers
 * $4804-$4807), so each 8 KiB page of the 24-bit space is evaluated there instead: a page the reference maps to one
 * contiguous run of ROM bytes (checked at its first, middle and last byte) becomes a bias, so the pointer is bias + address;
 * a page where it returns NULL throughout is CART_PAGE_NONE; anything else stays CART_PAGE_SLOW and keeps the reference.
 * Every window the reference tests (chip registers, SRAM, Cx4/DSP-1 ports, the $4800 S-DD1 window, the $6000-$7FFF map
 * holes) is aligned to a page or lies in a page the reference never maps to ROM. Derived state only: not saved (rule 5). */

static int cart_sdd1_map_debug(void) {
  static int on = -1;
  if (on < 0) { const char *e = getenv("SNESRECOMP_MMC_MAP"); on = e && e[0] && e[0] != '0'; }
  return on;
}

/* One page (bank, page 0-7). Probes never have side effects: the SA-1 pages claimed are ROM only, where
 * sa1_cpu_memory_ptr neither catches the SA-1 up nor changes its loop state. */
static void cart_rom_page_eval(Cart *cart, unsigned bank, unsigned page) {
  const unsigned idx = (bank << 3) | page;
  const uint16_t base = (uint16_t)(page << 13);
  uint8_t *p0, *pm, *p1;
  cart->romPageBias[idx] = 0;
  cart->romPageClass[idx] = CART_PAGE_SLOW;
  if (!cart->rom || cart->romSize == 0) return;
  if (cart->type == CART_SA1) {
    const unsigned c = bank & 0x7f;
    const bool rom_region = bank >= 0xc0 || (c < 0x40 && base >= 0x8000);
    if (!cart->sa1 || !rom_region || (c == 0 && page == 7)) return;   /* bank 0/$80 $E000-$FFFF: the vector switches */
    p0 = sa1_cpu_memory_ptr(cart->sa1, (uint8_t)bank, base);
    pm = sa1_cpu_memory_ptr(cart->sa1, (uint8_t)bank, (uint16_t)(base + 0x1000));
    p1 = sa1_cpu_memory_ptr(cart->sa1, (uint8_t)bank, (uint16_t)(base + 0x1fff));
    if (!p0 || pm != p0 + 0x1000 || p1 != p0 + 0x1fff) return;
  } else {
#if defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE
    if (cart->type == CART_SDD1 && bank >= 0xc0) return;   /* the reference traces these */
#endif
    if (cart->type == CART_SDD1 && bank >= 0xc0 && cart_sdd1_map_debug()) return;   /* the reference prints these */
    p0 = cart_getRomPtr_ref(cart, (uint8_t)bank, base);
    pm = cart_getRomPtr_ref(cart, (uint8_t)bank, (uint16_t)(base + 0x1000));
    p1 = cart_getRomPtr_ref(cart, (uint8_t)bank, (uint16_t)(base + 0x1fff));
    if (!p0 && !pm && !p1) { cart->romPageClass[idx] = CART_PAGE_NONE; return; }
    if (!p0 || pm != p0 + 0x1000 || p1 != p0 + 0x1fff) return;
  }
  cart->romPageBias[idx] = (uintptr_t)p0 - base;
  cart->romPageClass[idx] = CART_PAGE_ROM;
}

unsigned cart_rom_pages_rebuild_range(Cart *cart, unsigned bank_first, unsigned bank_last, unsigned page_first) {
  unsigned n = 0;
  if (!cart) return 0;
  for (unsigned b = bank_first; b <= bank_last && b < 256; b++)
    for (unsigned pg = page_first; pg < 8; pg++) { cart_rom_page_eval(cart, b, pg); n++; }
  return n;
}

/* What the chip's mapping registers select, as a few probes (one per independently mapped region). */
static void cart_rom_map_sig(Cart *cart, uintptr_t out[8]) {
  memset(out, 0, 8 * sizeof out[0]);
  if (!cart->rom || cart->romSize == 0) return;
  if (cart->type == CART_SA1 && cart->sa1) {
    for (unsigned s = 0; s < 4; s++) {
      out[s] = (uintptr_t)sa1_cpu_memory_ptr(cart->sa1, (uint8_t)(((s & 2) ? 0x80 : 0) | ((s & 1) ? 0x20 : 0)), 0x8000);
      out[4 + s] = (uintptr_t)sa1_cpu_memory_ptr(cart->sa1, (uint8_t)(0xc0 + 16 * s), 0x0000);
    }
  } else if (cart->type == CART_SDD1 && cart->sdd1) {
    for (unsigned s = 0; s < 4; s++) out[s] = (uintptr_t)cart_getRomPtr_ref(cart, (uint8_t)(0xc0 + 16 * s), 0x0000);
    out[4] = (uintptr_t)cart_getRomPtr_ref(cart, 0x20, 0x8000);
    out[5] = (uintptr_t)cart_getRomPtr_ref(cart, 0xa0, 0x8000);
  }
}

/* The pages one signature slot decides. */
static unsigned cart_rom_map_slot_rebuild(Cart *cart, unsigned slot) {
  if (cart->type == CART_SA1) {
    if (slot < 4) {   /* low window: 32 banks of $8000-$FFFF per 1 MiB segment */
      const unsigned b0 = ((slot & 2) ? 0x80 : 0) | ((slot & 1) ? 0x20 : 0);
      return cart_rom_pages_rebuild_range(cart, b0, b0 + 0x1f, 4);
    }
    return cart_rom_pages_rebuild_range(cart, 0xc0 + 16 * (slot - 4), 0xc0 + 16 * (slot - 4) + 15, 0);
  }
  if (cart->type == CART_SDD1) {
    if (slot < 4) return cart_rom_pages_rebuild_range(cart, 0xc0 + 16 * slot, 0xc0 + 16 * slot + 15, 0);
    if (slot == 4) return cart_rom_pages_rebuild_range(cart, 0x20, 0x3f, 4);
    if (slot == 5) return cart_rom_pages_rebuild_range(cart, 0xa0, 0xbf, 4);
  }
  return 0;
}

/* Rebuild exactly the pages whose region now maps differently; returns the pages evaluated. */
static unsigned cart_rom_pages_sync_map(Cart *cart) {
  uintptr_t sig[8];
  unsigned n = 0;
  if (!cart->romPageBuilt) return 0;
  cart_rom_map_sig(cart, sig);
  for (unsigned i = 0; i < 8; i++)
    if (sig[i] != cart->romMapSig[i]) n += cart_rom_map_slot_rebuild(cart, i);
  memcpy(cart->romMapSig, sig, sizeof sig);
  return n;
}
/* The new core's S-DD1 wrapper made a register write: the ROM pages of the windows the bank registers decide are rebuilt where they changed (the old core's cart_write does the same after sdd1_write). */
void cart_sdd1_banks_written(Cart *cart) { if (cart && cart->type == CART_SDD1) (void)cart_rom_pages_sync_map(cart); }

unsigned cart_rom_pages_rebuild(Cart *cart) {
  if (!cart) return 0;
  cart->romPagePlain = cart->type == CART_LOROM || cart->type == CART_EXLOROM ||
                       cart->type == CART_HIROM || cart->type == CART_EXHIROM;
  unsigned n = cart_rom_pages_rebuild_range(cart, 0, 255, 0);
  cart->romPageBuilt = 1;
  cart_rom_map_sig(cart, cart->romMapSig);
  return n;
}

void cart_rom_pages_refresh(Cart *cart) {
  if (cart) (void)cart_rom_pages_sync_map(cart);
}

uint8_t *cart_getRomPtr(Cart *cart, uint8_t bank, uint16_t adr) {
#if SNESRECOMP_ROM_PAGE_TABLE
  if (cart) {
    const unsigned idx = ((unsigned)bank << 3) | (adr >> 13);
    const uintptr_t b = cart->romPageBias[idx];
    if (b) return (uint8_t *)(b + adr);
    if (cart->romPageClass[idx] == CART_PAGE_NONE) return NULL;
  }
#endif
  return cart_getRomPtr_ref(cart, bank, adr);
}

/* The S-CPU's data-bus latch, for reads the cartridge does not drive (Game Pak RAM while the GSU owns
 * it); 0 where the host wired no source. */
static inline uint8_t cart_cpu_open_bus(const Cart* cart) {
  return cart->cpuOpenBus ? *cart->cpuOpenBus : 0;
}

uint8_t cart_read(Cart* cart, uint8_t bank, uint16_t adr) {
  switch(cart->type) {
    case 0:
      assert(0);
      return 0;
    case CART_LOROM: return cart_readLorom(cart, bank, adr);
    case CART_HIROM: return cart_readHirom(cart, bank, adr);
    case CART_EXHIROM: return cart_readExhirom(cart, bank, adr);
    case CART_EXLOROM: return cart_readLorom(cart, bank, adr);
    case CART_DSP1:
    case CART_DSP1_HIROM:
      cart_sync_access(cart, bank, adr, 0);
      if (cart_is_dsp1_window(cart, bank, adr))
        return dsp1_read(cart->dsp1, cart_dsp1_register(cart, adr));
      if (cart->ramSize > 0 && cart_is_dsp1_sram_window(cart, bank, adr))
        return cart->ram[(adr & 0x1fff) & (cart->ramSize - 1)];
      return cart->type == CART_DSP1_HIROM
          ? cart_readHirom(cart, bank, adr)
          : cart_readLorom(cart, bank, adr);
case CART_CX4:
      /* Catch the DSP up before observing it: unlike a command-level model,
       * an instruction-level Cx4 produces results as its clock advances. */
      cart_sync_access(cart, bank, adr, 0);
      if (cart_is_cx4_window(cart, bank, adr)) {
        const uint8_t v = cx4_read(cart->cx4, adr);
        cx4_buslog_access(cart->cx4, cpu_log_access_time(cart), bank, adr, v, 0);
        return v;
      }
      /* While the DSP owns the bus, a CPU read of the vector area returns Cx4
       * IO instead of ROM — that is how the coprocessor overrides the vectors. */
      if (cx4_owns_bus(cart->cx4) && (bank & 0x7f) == 0x00 &&
          cx4_vector_override_applies(cart->cx4, adr))
        return cx4_read_vector_override(cart->cx4, adr);
      return cart_readLorom(cart, bank, adr);
    case CART_SDD1:
      cart_sync_access(cart, bank, adr, 0);
      if (cart_is_sdd1_window(cart, bank, adr))
        return sdd1_read_open(cart->sdd1, adr, cart_cpu_open_bus(cart));
      /* S-DD1 CPU-read decompression: when the CPU reads from $C0-$FF:$8000-$FFFF,
       * check if an active S-DD1 channel matches this address and return
       * decompressed data (bsnes SDD1::read emulation). */
      if (bank >= 0xc0 && adr >= 0x8000 && cart->sdd1) {
        uint8_t cpu_data;
        uint32_t addr24 = ((uint32_t)bank << 16) | adr;
        if (sdd1_cpu_read(cart->sdd1, addr24, &cpu_data))
          return cpu_data;
      }
      /* S-DD1 MMC window: every read from banks $C0-$FF goes through the
       * MMC pages ($4804-$4807) exactly like bsnes SDD1::read, regardless of
       * whether decompression is active. The plain LoROM mapping is WRONG here
       * for addresses below $8000 (e.g. bridge palette DMA source FD:5419
       * resolves to MMC offset $3D5419, not LoROM $1ED419) — using it corrupts
       * CGRAM palettes loaded from these banks. */
      if (bank >= 0xc0 && cart->sdd1)
        return sdd1_mmc_read(cart->sdd1, ((uint32_t)bank << 16) | adr);
      return cart_readLorom(cart, bank, adr);
    case CART_SUPERFX:
      if ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) &&
          adr >= 0x3000 && adr <= 0x32ff) {
        cart_sync_access(cart, bank, adr, 0);
        return superfx_cpu_read_io(cart->superfx, adr);
      }
      if ((bank == 0x70 || bank == 0x71 || bank == 0xf0 || bank == 0xf1)) {
        if (cart_sfx_ram_depends(cart->superfx)) cart_sync_access(cart, bank, adr, 0);
        return superfx_cpu_read_ram(cart->superfx,
                                    ((uint32_t)(bank & 1) << 16) | adr, cart_cpu_open_bus(cart));
      }
      /* The second CPU-visible view of Game Pak RAM: banks $00-$3F/$80-$BF,
       * $6000-$7FFF is an 8 KB mirror of the first 8 KB at $70:0000. Star Fox
       * reaches its RAM only through the $70-$71 banks, so this window went
       * unmapped and every read here answered 0 — which is not "open bus", it
       * is a wrong value the guest cannot distinguish from real data. Yoshi's
       * Island keeps its player state, joypad snapshot and OAM allocator here
       * (its own disassembly spells the mapping `$6000 -> $7FFF = $700000 ->
       * $701FFF`), so without this the game reads zeros for everything it
       * owns. */
      if (cart_is_superfx_ram_window(cart, bank, adr)) {
        if (cart_sfx_ram_depends(cart->superfx)) cart_sync_access(cart, bank, adr, 0);
        return superfx_cpu_read_ram(cart->superfx, adr & 0x1fff, cart_cpu_open_bus(cart));
      }
      /* CPU-visible ROM uses the GSU LoROM/linear mappings and observes the
       * vector override while the coprocessor owns ROM. */
      if (adr >= 0x8000 || (bank & 0x7f) >= 0x40) {
        uint8_t b = bank & 0x7f;
        uint32_t off = b < 0x40 ? ((uint32_t)b << 15) | (adr & 0x7fff)
                                : ((uint32_t)(b - 0x40) << 16) | adr;
        if (cart_sfx_rom_depends(cart->superfx)) cart_sync_access(cart, bank, adr, 0);
        return superfx_cpu_read_rom(cart->superfx, off, 0);
      }
      return 0;
    case CART_SA1:
      cart_sync_access(cart, bank, adr, 0);
      return sa1_cpu_read(cart->sa1, bank, adr, 0xff);
  }
  assert(0);
  return 0;
}

void cart_write(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val) {
  switch(cart->type) {
    case 0: break;
    case CART_LOROM: cart_writeLorom(cart, bank, adr, val); break;
    case CART_HIROM: cart_writeHirom(cart, bank, adr, val); break;
    case CART_EXHIROM: cart_writeExhirom(cart, bank, adr, val); break;
    case CART_EXLOROM:
      if (cart->ramSize > 0 && cart_is_lorom_sram_window(bank, adr))
        cart->ram[(((bank & 0xf) << 15) | adr) & (cart->ramSize - 1)] = val;
      break;
    case CART_DSP1:
    case CART_DSP1_HIROM:
      cart_sync_access(cart, bank, adr, 1);
      if (cart_is_dsp1_window(cart, bank, adr))
        dsp1_write(cart->dsp1, cart_dsp1_register(cart, adr), val);
      else if (cart->ramSize > 0 && cart_is_dsp1_sram_window(cart, bank, adr))
        cart->ram[(adr & 0x1fff) & (cart->ramSize - 1)] = val;
      else if (cart->type == CART_DSP1_HIROM)
        cart_writeHirom(cart, bank, adr, val);
      else
        cart_writeLorom(cart, bank, adr, val);
      break;
case CART_CX4:
      cart_sync_access(cart, bank, adr, 1);
      if (cart_is_cx4_window(cart, bank, adr)) {
        cx4_buslog_access(cart->cx4, cpu_log_access_time(cart), bank, adr, val, 1);
        cx4_write(cart->cx4, adr, val);
      } else
        cart_writeLorom(cart, bank, adr, val);
      break;
    case CART_SDD1:
      cart_sync_access(cart, bank, adr, 1);
      if (cart_is_sdd1_window(cart, bank, adr)) {
        sdd1_write(cart->sdd1, adr, val);
        if ((adr & 0xf) >= 4) (void)cart_rom_pages_sync_map(cart);   /* $4804-$4807: the bank registers */
      } else
        cart_writeLorom(cart, bank, adr, val);
      break;
    case CART_SUPERFX:
      if ((bank < 0x40 || (bank >= 0x80 && bank < 0xc0)) &&
          adr >= 0x3000 && adr <= 0x32ff) {
        cart_sync_access(cart, bank, adr, 1);
        superfx_cpu_write_io(cart->superfx, adr, val);
      } else if (bank == 0x70 || bank == 0x71 || bank == 0xf0 || bank == 0xf1) {
        if (cart_sfx_ram_depends(cart->superfx)) cart_sync_access(cart, bank, adr, 1);
        superfx_cpu_write_ram(cart->superfx,
                              ((uint32_t)(bank & 1) << 16) | adr, val);
      } else if (cart_is_superfx_ram_window(cart, bank, adr)) {
        if (cart_sfx_ram_depends(cart->superfx)) cart_sync_access(cart, bank, adr, 1);
        superfx_cpu_write_ram(cart->superfx, adr & 0x1fff, val);
      }
      break;
    case CART_SA1:
      cart_sync_access(cart, bank, adr, 1);
      sa1_cpu_write(cart->sa1, bank, adr, val);
      if (adr >= 0x2220 && adr <= 0x2223 && (bank & 0x7f) < 0x40) (void)cart_rom_pages_sync_map(cart);   /* Super MMC bank registers */
      break;
  }
}

#include "../cpu_trace.h"

static uint8_t cart_readLorom(Cart* cart, uint8_t bank, uint16_t adr) {
  if(((bank >= 0x70 && bank < 0x7e) || bank >= 0xf0) && adr < 0x8000 && cart->ramSize > 0) {
    // banks 70-7e and f0-ff, adr 0000-7fff
    return cart->ram[(((bank & 0xf) << 15) | adr) & (cart->ramSize - 1)];
  }
  uint8_t *rom = cart_getRomPtr(cart, bank, adr);
  if (rom) {
    return *rom;
  }
  /* Out-of-range cart read. No printf — the ring buffer is the
   * channel. cpu_trace_offrails dumps trace at hit#1 + every 64th
   * so we see the chain WITHOUT million-line stderr floods. */
  cpu_trace_offrails("cart_readLorom", (uint32_t)bank << 16 | adr);
  return 0;
}

static void cart_writeLorom(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val) {
  if(((bank >= 0x70 && bank < 0x7e) || bank >= 0xf0) && adr < 0x8000 && cart->ramSize > 0) {
    // banks 70-7e and f0-ff, adr 0000-7fff
    cart->ram[(((bank & 0xf) << 15) | adr) & (cart->ramSize - 1)] = val;
  }
}

static uint8_t cart_readHirom(Cart* cart, uint8_t bank, uint16_t adr) {
  uint8_t canonical = bank & 0x7f;
  if(canonical < 0x40 && adr >= 0x6000 && adr < 0x8000 && cart->ramSize > 0) {
    // banks 00-3f and 80-bf, adr 6000-7fff
    return cart->ram[(((canonical & 0x3f) << 13) | (adr & 0x1fff)) & (cart->ramSize - 1)];
  }
  uint8_t *rom = cart_getRomPtr(cart, bank, adr);
  if (rom) return *rom;
  /* Unmapped cartridge address ($6000-$7FFF without RAM, WRAM banks, empty
   * image). A guest can read these, so never assert. The CPU bus substitutes
   * its open-bus latch for the unmapped window before reaching this point;
   * other callers get 0, as in cart_readLorom. */
  cpu_trace_offrails("cart_readHirom", (uint32_t)bank << 16 | adr);
  return 0;
}

static void cart_writeHirom(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val) {
  bank &= 0x7f;
  if(bank < 0x40 && adr >= 0x6000 && adr < 0x8000 && cart->ramSize > 0) {
    // banks 00-3f and 80-bf, adr 6000-7fff
    cart->ram[(((bank & 0x3f) << 13) | (adr & 0x1fff)) & (cart->ramSize - 1)] = val;
  }
}

static uint8_t cart_readExhirom(Cart* cart, uint8_t bank, uint16_t adr) {
  if (cart->ramSize > 0 && cart_is_exhirom_sram_window(bank, adr))
    return cart->ram[cart_exhirom_sram_index(bank, adr) & (cart->ramSize - 1)];
  uint8_t *rom = cart_getRomPtr(cart, bank, adr);
  if (rom) return *rom;
  cpu_trace_offrails("cart_readExhirom", (uint32_t)bank << 16 | adr);
  return 0;
}

static void cart_writeExhirom(Cart* cart, uint8_t bank, uint16_t adr, uint8_t val) {
  if (cart->ramSize > 0 && cart_is_exhirom_sram_window(bank, adr))
    cart->ram[cart_exhirom_sram_index(bank, adr) & (cart->ramSize - 1)] = val;
}

