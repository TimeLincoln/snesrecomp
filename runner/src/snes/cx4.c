/* Capcom Cx4 — instruction-level Hitachi HG51B S169 emulation.
 *
 * Ported from ares (ISC licence): ares/component/processor/hg51b/ plus
 * ares/sfc/coprocessor/hitachidsp/. See THIRD_PARTY_ATTRIBUTION.md.
 *
 * PORTING NOTE — READ BEFORE EDITING.
 * ares is written against nall's bit-precise integer types (n1/n5/n8/n15/n24/
 * n48), where every assignment silently truncates to the declared width. That
 * masking is load-bearing arithmetic, not decoration: the accumulator is 24
 * bits, the program counter is 8 bits and WRAPS to advance the cache page, the
 * multiplier is 48 bits, the page register is 15 bits. C has no such types, so
 * every width is enforced here by an explicit mask, and the masks are named
 * (M24, M15, ...) so a missing one is visible. A dropped mask does not fail to
 * compile and does not crash — it silently computes the wrong number, which is
 * the single most likely way for this file to be wrong.
 *
 * Structure mirrors the reference so the two can be diffed:
 *   registers        readRegister / writeRegister      (registers.cpp)
 *   algorithms       flag-setting ALU primitives       (instructions.cpp)
 *   instructions     one function per mnemonic         (instructions.cpp)
 *   decode           16-bit opcode -> instruction      (instruction.cpp)
 *   core             main/execute/advance/cache/dma    (hg51b.cpp)
 *   bus              SNES-side address decode + IO     (hitachidsp/memory.cpp)
 *
 * ares builds a 65536-entry std::function dispatch table at construction time.
 * That is replaced here by a two-level switch on the opcode's top 6 bits (and
 * top 8 where the encoding needs it), which is the same mapping expressed
 * directly — see cx4_execute_opcode.
 */
#include "cx4.h"
#include "chip_wait.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "saveload.h"
#include "announce.h"
#include "timing_ref.h"
#include "behavior_variant.h"
#include "shapes/cx4_cost.h"

/* Explicit width masks — see the porting note above. */
#define M1  0x1u
#define M2  0x3u
#define M4  0xFu
#define M5  0x1Fu
#define M7  0x7Fu
#define M8  0xFFu
#define M10 0x3FFu
#define M12 0xFFFu
#define M15 0x7FFFu
#define M16 0xFFFFu
#define M23 0x7FFFFFu
#define M24 0xFFFFFFu
#define M48 0xFFFFFFFFFFFFull

/* SNES master clock vs Cx4 oscillator. */
enum { kSnesMasterHz = 21477272, kCx4Hz = 20000000 };

struct Cx4;
/* A behavior variant's entry points (spec 6.2i): chosen once at create, from the behavior axis. saveload: what the variant keeps beyond the common stream (NULL: nothing). */
typedef struct Cx4Ops {
  const char *name;
  void (*main)(struct Cx4 *);
  void (*saveload)(struct Cx4 *, struct SaveLoadInfo *);
} Cx4Ops;

struct Cx4 {
  /* ── HG51B core state ─────────────────────────────────────────────── */
  uint16_t programRAM[2][256];   /* instruction cache, two 256-word pages */
  uint32_t dataROM[1024];        /* 24-bit internal constant ROM (firmware) */
  uint8_t dataRAM[3072];

  struct {
    uint16_t pb;    /* 15: program bank */
    uint8_t pc;     /*  8: program counter — WRAPS to flip the cache page */
    uint8_t n, z, c, v, i;   /* flags, 0/1 */
    uint32_t a;     /* 24: accumulator */
    uint16_t p;     /* 15: page register */
    uint64_t mul;   /* 48: multiplier result */
    uint32_t mdr;   /* 24: bus memory data register */
    uint32_t rom;   /* 24: data ROM buffer */
    uint32_t ram;   /* 24: data RAM buffer */
    uint32_t mar;   /* 24: bus memory address register */
    uint32_t dpr;   /* 24: data RAM pointer */
    uint32_t gpr[16];  /* 24 each */
  } r;

  struct {
    uint8_t lock, halt, irq, rom;
    uint8_t vector[32];
    struct { uint8_t rom, ram; } wait;          /* 3 bits each */
    struct { uint8_t enable; uint8_t duration; } suspend;
    struct {
      uint8_t enable, page, lock[2];
      uint32_t address[2];   /* 24, in bytes */
      uint32_t base;         /* 24, in bytes */
      uint16_t pb;           /* 15 */
      uint8_t pc;
    } cache;
    struct { uint8_t enable; uint32_t source, target; uint16_t length; } dma;
    struct {
      uint8_t enable, reading, writing;
      uint8_t pending;       /* 4 bits */
      uint32_t address;      /* 24 */
    } bus;
  } io;

  uint32_t stack[8];   /* 23 bits each: pb<<8 | pc */

  /* ── host wiring ──────────────────────────────────────────────────── */
  const uint8_t *rom;
  uint32_t rom_size;
  uint8_t *ram;
  uint32_t ram_size;
  uint8_t mapping;        /* 0 for MMX2/X3 */
  uint8_t irq_line;       /* asserted CPU IRQ */
  struct AnnounceChannel *link;   /* the cartridge's chip -> S-CPU queue (cart_load), NULL when off */
  int firmware_ok;

  uint64_t last_master;   /* master clock at the previous sync */
  int64_t budget;         /* Cx4 cycles available to run */
  uint32_t frac;          /* master->Cx4 rate-conversion remainder */
  int in_dsp;             /* re-entrancy guard: we are inside cx4_run */
  /* SNESRECOMP_TIMING_REF=fpga (docs/TIMING_REFERENCE.md). Not saved state. */
  int fpga;
  uint8_t cache_forced;   /* fpga: the pending page load is a $7F48 refill */
  uint64_t fill_end;      /* fpga: `consumed` when the last page load / DMA ended */

  /* ── optional bus/event log (SNESRECOMP_CX4_BUSLOG=<file>, default off) ──
   * Pure observation: `consumed` and the sync anchors below never feed back
   * into emulation. An event's master clock is where the rate converter says
   * the Cx4 cycle count reached it: prev + ceil(((n - budget_in) * master_hz
   * - frac_in) / cx4_hz), n = cycles consumed since the sync began. */
  FILE *buslog;
  uint64_t consumed;      /* total Cx4 cycles consumed */
  uint64_t ev_prev;       /* last_master at the current sync's entry */
  uint64_t ev_cons0;      /* `consumed` at the current sync's entry */
  int64_t ev_budget_in;   /* budget at the current sync's entry */
  uint32_t ev_frac_in;    /* frac at the current sync's entry */

  Cx4RamWriteObserver ram_observer;
  void *ram_observer_context;
  uint32_t observer_instruction;

  /* ── observability ────────────────────────────────────────────────── */
  Cx4RunEvent run_ring[kCx4RunRingEntries];
  uint32_t run_seq;
  uint64_t insns;
  uint32_t rdrom_hits;
  uint32_t rdrom_warned;
  /* Which data-ROM entries the guest's Cx4 program has actually read. A block
   * the games never touch cannot affect them, which bounds how much of the
   * table a synthesized replacement would have to reproduce exactly. */
  uint8_t rdrom_touched[1024 / 8];
  uint32_t rdrom_block_hits[4];
  uint32_t rdrom_lo, rdrom_hi;
  uint32_t rdrom_any;

  /* ── behavior variant (spec 6.2i), after every older member so their offsets are unchanged ── */
  const Cx4Ops *ops;     /* the active behavior variant */
  uint16_t dma_pos;      /* mesence: the byte of the cut DMA the next call moves (Dma.Pos); 0 and unused under bsnes */
  /* ── the new core (cx4_nc_*, below): the leaf charges no time there, it names the step and stops where the budget is spent. Host-only pointer; `cont` and the rest are saved by cx4_nc_saveload ── */
  const Cx4Time *time;   /* NULL: the old core's own budget and literals */
  uint8_t cont;          /* CX4_CONT_*: what the processor does when it is next resumed (bsnes: the step it yielded in) */
  uint8_t cut;           /* an instruction yielded after its fetch step: its end is not reported yet */
  uint8_t dma_phase, dma_data;   /* bsnes DMA, one step per call: 0 the start, 1 the source step done (the read is next), 2 the target step done (the write is next) */
  uint16_t tail_op;      /* CX4_CONT_BODY: the opcode whose body runs next */
  uint16_t dma_len;      /* the length the running DMA was started with (range(io.dma.length) is evaluated once) */
  uint32_t dma_src, dma_dst;
};
enum { CX4_CONT_NONE = 0, CX4_CONT_BODY, CX4_CONT_CACHE, CX4_CONT_SUSPEND, CX4_CONT_DMA };
/* The length of a step of `kind`: the engine's cost table in the new core (c->time), else the old core's literal. */
#define CX4_L(c, kind, lit) ((c)->time ? (unsigned)(c)->time->len[(kind)] : (unsigned)(lit))

/* Forward declarations for the SNES-side bus the core reads/writes through. */
static uint8_t cx4_bus_read(Cx4 *c, uint32_t addr24);
static void cx4_bus_write(Cx4 *c, uint32_t addr24, uint8_t data);
static int cx4_is_rom(const Cx4 *c, uint32_t addr24);
static int cx4_is_ram(const Cx4 *c, uint32_t addr24);
static int addr_dram(const Cx4 *c, uint32_t address, uint32_t *out);
static int addr_rom(const Cx4 *c, uint32_t address, uint32_t *out);
static int addr_ram(const Cx4 *c, uint32_t address, uint32_t *out);
static int addr_io(const Cx4 *c, uint32_t address, uint32_t *out);
static void cx4_step(Cx4 *c, unsigned kind, uint32_t clocks);
static void cx4_halt(Cx4 *c);
static uint64_t cx4_ev_now(const Cx4 *c);

/* ── small helpers ────────────────────────────────────────────────────── */

/* Sign-extend the low `bits` of v, then mask back to 24 bits. */
static uint32_t sx24(uint32_t v, int bits) {
  const uint32_t sign = 1u << (bits - 1);
  v &= (bits >= 32) ? 0xFFFFFFFFu : ((1u << bits) - 1u);
  if (v & sign) v |= ~((1u << bits) - 1u);
  return v & M24;
}

/* Arithmetic shift right of a 24-bit value, done explicitly rather than
 * relying on implementation-defined signed >>. */
static uint32_t asr24(uint32_t a, unsigned s) {
  const int neg = (a & 0x800000u) != 0;
  a &= M24;
  if (s >= 24) return neg ? M24 : 0;
  a >>= s;
  if (neg && s) a |= (M24 << (24 - s)) & M24;
  return a & M24;
}

static void cx4_set_byte(uint32_t *reg, unsigned byte, uint8_t v) {
  const unsigned sh = byte * 8u;
  *reg = (*reg & ~(0xFFu << sh)) | ((uint32_t)v << sh);
  *reg &= M24;
}

/* Cycles a $2E/$2F bus access takes before its data is there. bsnes/ares:
 * 1 + wait. fpga: the wait itself (the MiSTer core loads BUS_ACCESS_CNT with
 * WS-1 on the access instruction and the WAIT instruction then holds for
 * WS cycles in total; WS=0 wraps the 3-bit counter to 8). */
static uint8_t cx4_bus_cost(const Cx4 *c, unsigned wait) {
  if (!c->fpga) return (uint8_t)(CX4_L(c, CX4_K_BUS, 1) + wait);
  return (uint8_t)(((wait - 1u) & 7u) + 1u);
}

/* ── registers (registers.cpp) ────────────────────────────────────────── */

static uint32_t cx4_read_register(Cx4 *c, uint8_t address) {
  switch (address & M7) {
    case 0x01: return (uint32_t)((c->r.mul >> 24) & M24);
    case 0x02: return (uint32_t)(c->r.mul & M24);
    case 0x03: return c->r.mdr;
    case 0x08: return c->r.rom;
    case 0x0c: return c->r.ram;
    case 0x13: return c->r.mar;
    case 0x1c: return c->r.dpr;
    case 0x20: return c->r.pc;
    case 0x28: return c->r.p;
    /* Reading $2E/$2F starts a bus read into MDR; the value arrives later. */
    case 0x2e:
      c->io.bus.enable = 1;
      c->io.bus.reading = 1;
      c->io.bus.pending = cx4_bus_cost(c, c->io.wait.rom);
      c->io.bus.address = c->r.mar;
      return 0x000000;
    case 0x2f:
      c->io.bus.enable = 1;
      c->io.bus.reading = 1;
      c->io.bus.pending = cx4_bus_cost(c, c->io.wait.ram);
      c->io.bus.address = c->r.mar;
      return 0x000000;

    /* constant registers */
    case 0x50: return 0x000000;
    case 0x51: return 0xffffff;
    case 0x52: return 0x00ff00;
    case 0x53: return 0xff0000;
    case 0x54: return 0x00ffff;
    case 0x55: return 0xffff00;
    case 0x56: return 0x800000;
    case 0x57: return 0x7fffff;
    case 0x58: return 0x008000;
    case 0x59: return 0x007fff;
    case 0x5a: return 0xff7fff;
    case 0x5b: return 0xffff7f;
    case 0x5c: return 0x010000;
    case 0x5d: return 0xfeffff;
    case 0x5e: return 0x000100;
    case 0x5f: return 0x00feff;

    default:
      /* general purpose registers, mirrored at $60-$6F and $70-$7F */
      if ((address & 0x70) == 0x60 || (address & 0x70) == 0x70)
        return c->r.gpr[address & M4];
      return 0x000000;  /* verified open value on hardware */
  }
}

static void cx4_write_register(Cx4 *c, uint8_t address, uint32_t data) {
  data &= M24;
  switch (address & M7) {
    case 0x01: c->r.mul = ((c->r.mul & M24) | ((uint64_t)data << 24)) & M48; return;
    case 0x02: c->r.mul = ((c->r.mul & ~(uint64_t)M24) | data) & M48; return;
    case 0x03: c->r.mdr = data; return;
    case 0x08: c->r.rom = data; return;
    case 0x0c: c->r.ram = data; return;
    case 0x13: c->r.mar = data; return;
    case 0x1c: c->r.dpr = data; return;
    case 0x20: c->r.pc = (uint8_t)(data & M8); return;
    case 0x28: c->r.p = (uint16_t)(data & M15); return;
    case 0x2e:
      c->io.bus.enable = 1;
      c->io.bus.writing = 1;
      c->io.bus.pending = cx4_bus_cost(c, c->io.wait.rom);
      c->io.bus.address = c->r.mar;
      return;
    case 0x2f:
      c->io.bus.enable = 1;
      c->io.bus.writing = 1;
      c->io.bus.pending = cx4_bus_cost(c, c->io.wait.ram);
      c->io.bus.address = c->r.mar;
      return;
    default:
      if ((address & 0x70) == 0x60 || (address & 0x70) == 0x70)
        c->r.gpr[address & M4] = data;
      return;
  }
}

/* ── ALU primitives (instructions.cpp) ────────────────────────────────── */

static uint32_t alg_add(Cx4 *c, uint32_t x, uint32_t y) {
  x &= M24; y &= M24;
  const int32_t z = (int32_t)x + (int32_t)y;
  c->r.n = (z & 0x800000) != 0;
  c->r.z = ((uint32_t)z & M24) == 0;
  c->r.c = z > (int32_t)M24;
  c->r.v = (~(x ^ y) & (x ^ (uint32_t)z) & 0x800000u) != 0;
  return (uint32_t)z & M24;
}

static uint32_t alg_sub(Cx4 *c, uint32_t x, uint32_t y) {
  x &= M24; y &= M24;
  const int32_t z = (int32_t)x - (int32_t)y;
  c->r.n = (z & 0x800000) != 0;
  c->r.z = ((uint32_t)z & M24) == 0;
  c->r.c = z >= 0;
  /* The reference uses the ADD overflow form here too; kept verbatim so the
   * two implementations stay diffable rather than "corrected" on a hunch. */
  c->r.v = (~(x ^ y) & (x ^ (uint32_t)z) & 0x800000u) != 0;
  return (uint32_t)z & M24;
}

static uint32_t alg_nz(Cx4 *c, uint32_t x) {
  x &= M24;
  c->r.n = (x & 0x800000u) != 0;
  c->r.z = x == 0;
  return x;
}

static uint32_t alg_and(Cx4 *c, uint32_t x, uint32_t y) { return alg_nz(c, x & y); }
static uint32_t alg_or (Cx4 *c, uint32_t x, uint32_t y) { return alg_nz(c, x | y); }
static uint32_t alg_xor(Cx4 *c, uint32_t x, uint32_t y) { return alg_nz(c, x ^ y); }
static uint32_t alg_xnor(Cx4 *c, uint32_t x, uint32_t y) { return alg_nz(c, ~x ^ y); }
static uint32_t alg_sx(Cx4 *c, uint32_t x) { return alg_nz(c, x); }

static uint32_t alg_asr(Cx4 *c, uint32_t a, uint32_t s) {
  if (s > 24) s = 0;
  return alg_nz(c, asr24(a, s));
}

static uint32_t alg_shl(Cx4 *c, uint32_t a, uint32_t s) {
  if (s > 24) s = 0;
  return alg_nz(c, (a << s) & M24);
}

static uint32_t alg_shr(Cx4 *c, uint32_t a, uint32_t s) {
  if (s > 24) s = 0;
  return alg_nz(c, (a & M24) >> s);
}

static uint32_t alg_ror(Cx4 *c, uint32_t a, uint32_t s) {
  if (s > 24) s = 0;
  a &= M24;
  /* s == 0 and s == 24 both mean "no rotation"; writing it out avoids a
   * 24-bit shift whose overflow the reference only survives by truncation. */
  const uint32_t v = (s == 0 || s == 24)
      ? a
      : ((a >> s) | (a << (24 - s))) & M24;
  return alg_nz(c, v);
}

static uint64_t alg_mul(uint32_t x, uint32_t y) {
  /* Both operands are signed 24-bit; the product is 48 bits. */
  int64_t a = (int64_t)(x & M24);
  int64_t b = (int64_t)(y & M24);
  if (a & 0x800000) a -= 0x1000000;
  if (b & 0x800000) b -= 0x1000000;
  return (uint64_t)(a * b) & M48;
}

/* ── stack ────────────────────────────────────────────────────────────── */

static void cx4_push(Cx4 *c) {
  for (int i = 7; i > 0; i--) c->stack[i] = c->stack[i - 1];
  c->stack[0] = (((uint32_t)c->r.pb << 8) | c->r.pc) & M23;
}

static void cx4_pull(Cx4 *c) {
  const uint32_t pc = c->stack[0];
  for (int i = 0; i < 7; i++) c->stack[i] = c->stack[i + 1];
  c->stack[7] = 0;
  c->r.pb = (uint16_t)((pc >> 8) & M15);
  c->r.pc = (uint8_t)(pc & M8);
}

/* ── core control (hg51b.cpp) ─────────────────────────────────────────── */

static uint32_t cx4_wait(const Cx4 *c, unsigned kind, uint32_t addr24) {
  if (cx4_is_rom(c, addr24)) return CX4_L(c, kind, 1) + c->io.wait.rom;
  if (cx4_is_ram(c, addr24)) return CX4_L(c, kind, 1) + c->io.wait.ram;
  return CX4_L(c, kind, 1);
}
/* the master clock an event of the processor is at: the new core's (the S-CPU's access being served, else where the processor is), else the span's reconstruction */
static uint64_t cx4_event_clock(const Cx4 *c, int at_sync);

static void cx4_lock(Cx4 *c) { c->io.lock = 1; }

static void cx4_evlog(Cx4 *c, const char *fmt, ...);

static void cx4_halt(Cx4 *c) {
  c->io.halt = 1;
  /* io.irq == 0 means IRQs are ENABLED (the bit is an inhibit). */
  if (c->io.irq == 0) {
    c->r.i = 1;
    c->irq_line = 1;
    if (c->link) announce_publish_level(c->link, ANN_DEV_CX4, ANN_IRQ, 1u, cx4_event_clock(c, 0));
  }
  if (c->buslog) {
    uint32_t h = 0x811C9DC5u;   /* FNV-1a over the 3 KB data RAM */
    for (unsigned i = 0; i < sizeof c->dataRAM; i++) h = (h ^ c->dataRAM[i]) * 16777619u;
    cx4_evlog(c, "halt irq=%d insns=%llu hash=%08X", c->irq_line,
              (unsigned long long)c->insns, h);
  }
}

static void cx4_step(Cx4 *c, unsigned kind, uint32_t clocks) {
  if (c->time) c->time->step(c->time->ctx, kind, clocks);
  c->budget -= (int64_t)clocks;
  c->consumed += clocks;
  if (!c->io.bus.enable) return;
  if (c->io.bus.pending > clocks) {
    c->io.bus.pending = (uint8_t)(c->io.bus.pending - clocks);
    return;
  }
  c->io.bus.enable = 0;
  c->io.bus.pending = 0;
  cx4_evlog(c, "busclr");
  if (c->io.bus.reading) {
    c->io.bus.reading = 0;
    c->r.mdr = cx4_bus_read(c, c->io.bus.address);
  }
  if (c->io.bus.writing) {
    c->io.bus.writing = 0;
    cx4_bus_write(c, c->io.bus.address, (uint8_t)(c->r.mdr & M8));
  }
}

/* Load one 256-word program page into the selected cache page. bsnes/ares:
 * 256 word reads, one wait each. fpga: the ROM data bus is 8 bits wide, so a
 * page is 512 byte reads, one wait each (see CX4_NOTES.md). In fpga mode a
 * refill of a page whose tag already names this ROM address is not copied
 * again: only the cycles are charged, and cx4_fpga_busy covers them. */
static void cx4_fill_page(Cx4 *c, uint32_t address, int refill) {
  const unsigned page = c->io.cache.page;
  const int same = c->io.cache.address[page] == address;
  c->io.cache.address[page] = address;
  uint32_t a = address;
  cx4_evlog(c, "cache_begin addr=%06X page=%u wait=%u", address, page,
            (unsigned)c->io.wait.rom);
  if (c->fpga) {
    const uint32_t last = (address + 511u) & M24;
    const int uniform = cx4_is_rom(c, address) && cx4_is_rom(c, last);
    if (uniform) {
      if (!(refill && same)) {
        for (unsigned offset = 0; offset < 256; offset++) {
          const uint8_t lo = cx4_bus_read(c, a); a = (a + 1) & M24;
          const uint8_t hi = cx4_bus_read(c, a); a = (a + 1) & M24;
          c->programRAM[page][offset] = (uint16_t)(lo | ((uint16_t)hi << 8));
        }
      }
      cx4_step(c, CX4_K_CACHE, 512u * cx4_wait(c, CX4_K_CACHE, address));
    } else {
      for (unsigned offset = 0; offset < 256; offset++) {
        cx4_step(c, CX4_K_CACHE, cx4_wait(c, CX4_K_CACHE, a));
        const uint8_t lo = cx4_bus_read(c, a); a = (a + 1) & M24;
        cx4_step(c, CX4_K_CACHE, cx4_wait(c, CX4_K_CACHE, a));
        const uint8_t hi = cx4_bus_read(c, a); a = (a + 1) & M24;
        c->programRAM[page][offset] = (uint16_t)(lo | ((uint16_t)hi << 8));
      }
    }
    c->fill_end = c->consumed;
  } else {
    for (unsigned offset = 0; offset < 256; offset++) {
      cx4_step(c, CX4_K_CACHE, cx4_wait(c, CX4_K_CACHE, a));
      const uint8_t lo = cx4_bus_read(c, a); a = (a + 1) & M24;
      const uint8_t hi = cx4_bus_read(c, a); a = (a + 1) & M24;
      c->programRAM[page][offset] = (uint16_t)(lo | ((uint16_t)hi << 8));
    }
  }
  if (c->time && c->io.cache.enable && c->budget <= 0) { c->cont = CX4_CONT_CACHE; return; }   /* bsnes yields in the last step: the page load ends (busy clears) when the processor is next resumed */
  c->io.cache.enable = 0;
  cx4_evlog(c, "cache_end addr=%06X", address);
}

static int cx4_cache(Cx4 *c) {
  const uint32_t address = (c->io.cache.base + (uint32_t)c->r.pb * 512u) & M24;

  /* try the current page, then the other, then load into whichever is free */
  if (c->io.cache.address[c->io.cache.page] == address) {
    c->io.cache.enable = 0;
    return 1;
  }
  c->io.cache.page ^= 1;
  if (c->io.cache.address[c->io.cache.page] == address) {
    c->io.cache.enable = 0;
    return 1;
  }
  if (c->io.cache.lock[c->io.cache.page]) c->io.cache.page ^= 1;
  if (c->io.cache.lock[c->io.cache.page]) {
    c->io.cache.enable = 0;
    return 0;
  }

  cx4_fill_page(c, address, 0);
  return 1;
}

static void cx4_advance(Cx4 *c) {
  c->r.pc = (uint8_t)((c->r.pc + 1) & M8);
  if (c->r.pc != 0) return;
  /* The 8-bit PC wrapping is how the core walks onto the second cache page. */
  if (c->io.cache.page == 1) { cx4_halt(c); return; }
  c->io.cache.page = 1;
  if (c->io.cache.lock[c->io.cache.page]) { cx4_halt(c); return; }
  c->r.pb = c->r.p;
  if (!cx4_cache(c)) cx4_halt(c);
}

static void cx4_suspend(Cx4 *c) {
  if (!c->io.suspend.duration) { cx4_step(c, CX4_K_IDLE, CX4_L(c, CX4_K_IDLE, 1)); return; }  /* indefinite */
  cx4_step(c, CX4_K_SUSPEND, c->io.suspend.duration);
  if (c->time && c->budget <= 0) { c->cont = CX4_CONT_SUSPEND; return; }   /* yields in the step: the suspend ends when the processor is next resumed */
  c->io.suspend.duration = 0;
  c->io.suspend.enable = 0;
}

static int cx4_running(const Cx4 *c) {
  return c->io.cache.enable || c->io.dma.enable || c->io.bus.pending ||
         !c->io.halt;
}

/* Halted with nothing pending: every cx4_main() would be a pure step(1). */
static int cx4_idle(const Cx4 *c) {
  return !cx4_running(c) && !c->io.lock && !c->io.suspend.enable;
}

/* fpga mode: busy as the MiSTer core's status bit 6 (CPU_RUN | CACHE_RUN |
 * DMA_RUN). A page load or DMA is executed in one go and leaves its cycles as
 * a negative budget; while that debt is outstanding the chip is still busy. */
static int cx4_fpga_busy(const Cx4 *c) {
  return cx4_running(c) || c->io.lock ||
         (c->budget < 0 && c->consumed == c->fill_end);
}

static int cx4_busy(const Cx4 *c) {
  return c->io.cache.enable || c->io.dma.enable || c->io.bus.pending;
}

/* ── instruction semantics (instructions.cpp) ─────────────────────────── */

/* `A << shift` is computed at 24 bits because the reference passes it through
 * an n24 parameter, which truncates. */
static uint32_t acc_shifted(const Cx4 *c, unsigned shift) {
  return (c->r.a << shift) & M24;
}

static void insn_jmp(Cx4 *c, uint8_t data, int far, int take) {
  if (!take) return;
  if (far) c->r.pb = c->r.p;
  c->r.pc = data;
  cx4_step(c, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2));
}

static void insn_jsr(Cx4 *c, uint8_t data, int far, int take) {
  if (!take) return;
  cx4_push(c);
  if (far) c->r.pb = c->r.p;
  c->r.pc = data;
  cx4_step(c, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2));
}

static void insn_skip(Cx4 *c, int take, int flag) {
  if (flag != take) return;
  cx4_advance(c);
  cx4_step(c, CX4_K_SKIP, CX4_L(c, CX4_K_SKIP, 1));
}

static void insn_rdram(Cx4 *c, unsigned byte, uint32_t addr) {
  uint32_t address = addr & M12;
  if (address >= 0xc00) address -= 0x400;   /* $6C00-$6FFF mirrors down */
  cx4_set_byte(&c->r.ram, byte, c->dataRAM[address]);
}

static void insn_wrram(Cx4 *c, unsigned byte, uint32_t addr) {
  uint32_t address = addr & M12;
  if (address >= 0xc00) address -= 0x400;
  c->dataRAM[address] = (uint8_t)((c->r.ram >> (byte * 8u)) & M8);
  if (c->ram_observer)
    c->ram_observer(c->ram_observer_context, c->observer_instruction,
                    (uint16_t)address, byte, c->r.ram);
}

static void insn_rdrom(Cx4 *c, uint32_t index) {
  const uint32_t idx = index & M10;
  c->rdrom_hits++;
  c->rdrom_touched[idx >> 3] |= (uint8_t)(1u << (idx & 7));
  c->rdrom_block_hits[idx >> 8]++;
  if (!c->rdrom_any) { c->rdrom_lo = c->rdrom_hi = idx; c->rdrom_any = 1; }
  else { if (idx < c->rdrom_lo) c->rdrom_lo = idx;
         if (idx > c->rdrom_hi) c->rdrom_hi = idx; }
  if (!c->firmware_ok && c->rdrom_warned < 1) {
    c->rdrom_warned++;
    fprintf(stderr,
        "[cx4] RDROM executed before the HG51B S169 data ROM was initialized —\n"
        "[cx4] every result derived from it will be wrong (reading zeros).\n"
        "[cx4] Call cx4_load_firmware() during cartridge initialization.\n");
  }
  c->r.rom = c->dataROM[index & M10] & M24;
}

/* ── behavior variants (spec 6.2i, behavior_variant.h) ───────────────────────────────────────────────────────────────────────────
 * cx4_behavior_<variant>.inc holds the functions whose behavior differs between execution models (a non-bsnes variant overrides only what it
 * differs in, the rest is the bsnes definition, included after it); cx4_core.inc is the shared core that calls them, compiled once per variant
 * into cx4_main_<variant>, cx4_execute_<variant>, cx4_execute_opcode_<variant>. The ops table picks the variant when the device is created. */
#if BV_HAVE_BSNES
#define CX4_V(n) cx4_##n##_bsnes
#include "cx4_behavior_bsnes.inc"
#include "cx4_core.inc"
#undef CX4_V
static const Cx4Ops s_cx4_ops_bsnes = { "bsnes", cx4_main_bsnes, NULL };
#endif
#if BV_HAVE_MESENCE
#define CX4_V(n) cx4_##n##_mesence
#include "cx4_behavior_mesence.inc"
#include "cx4_core.inc"
#undef CX4_V
static const Cx4Ops s_cx4_ops_mesence = { "mesence", cx4_main_mesence, cx4_saveload_extra_mesence };
#endif

/* The variant the behavior axis names, chosen once at create (a pinned build has one: bv_note_pinned says so when the other is asked for). */
static const Cx4Ops *cx4_select_ops(void) {
  const SnesBehaviorRef want = snes_behavior_ref();
#if BV_HAVE_BSNES && BV_HAVE_MESENCE
  return want == SNES_BEHAVIOR_MESENCE ? &s_cx4_ops_mesence : &s_cx4_ops_bsnes;
#elif BV_HAVE_MESENCE
  bv_note_pinned("cx4", want);
  return &s_cx4_ops_mesence;
#else
  bv_note_pinned("cx4", want);
  return &s_cx4_ops_bsnes;
#endif
}

/* ── SNES-side address decode (hitachidsp/memory.cpp) ─────────────────── */

/* Returns 1 and sets *out to a linear cartridge offset, or 0. */
static int addr_rom(const Cx4 *c, uint32_t address, uint32_t *out) {
  if ((address & 0x408000u) == 0x008000u ||
      (address & 0xc00000u) == 0xc00000u) {
    if (c->mapping == 0) {
      const uint32_t a = ((address & 0x3f0000u) >> 1) | (address & 0x7fffu);
      *out = a & 0x1fffffu;
    } else {
      *out = address & 0x3fffffu;
    }
    return 1;
  }
  return 0;
}

static int addr_ram(const Cx4 *c, uint32_t address, uint32_t *out) {
  if (c->mapping == 0) {
    if ((address & 0xf88000u) == 0x700000u) {   /* $70-$77:$0000-$7FFF */
      const uint32_t a = ((address & 0x070000u) >> 1) | (address & 0x7fffu);
      *out = a & 0x03ffffu;
      return 1;
    }
  } else {
    if ((address & 0x70e000u) == 0x306000u) {
      const uint32_t a = ((address & 0x0f0000u) >> 3) | (address & 0x1fffu);
      *out = a & 0x01ffffu;
      return 1;
    }
  }
  return 0;
}

/* 3 KB DSP data RAM: $6000-$6BFF and $7000-$7BFF (the $xC00-$xFFF hole is IO). */
static int addr_dram(const Cx4 *c, uint32_t address, uint32_t *out) {
  if ((address & 0x40e000u) == 0x006000u && (address & 0x0c00u) != 0x0c00u) {
    if (c->mapping != 0 && (address & 0x300000u) == 0x300000u) return 0;
    *out = address & 0x0fffu;
    return 1;
  }
  return 0;
}

/* IO window: $6C00-$6FFF and $7C00-$7FFF. */
static int addr_io(const Cx4 *c, uint32_t address, uint32_t *out) {
  if ((address & 0x40ec00u) == 0x006c00u) {
    if (c->mapping != 0 && (address & 0x300000u) == 0x300000u) return 0;
    *out = address & 0x03ffu;
    return 1;
  }
  return 0;
}

static int cx4_is_rom(const Cx4 *c, uint32_t addr24) {
  uint32_t t;
  return addr_rom(c, addr24, &t);
}

static int cx4_is_ram(const Cx4 *c, uint32_t addr24) {
  uint32_t t;
  return addr_ram(c, addr24, &t);
}

static uint8_t cx4_io_read(Cx4 *c, uint32_t address);
static void cx4_io_write(Cx4 *c, uint32_t address, uint8_t data);

static uint8_t cx4_dram_read(const Cx4 *c, uint32_t address) {
  address &= 0xfff;
  if (address >= 0xc00) return 0;
  return c->dataRAM[address];
}

static void cx4_dram_write(Cx4 *c, uint32_t address, uint8_t data) {
  address &= 0xfff;
  if (address >= 0xc00) return;
  c->dataRAM[address] = data;
  if (c->ram_observer)
    c->ram_observer(c->ram_observer_context, UINT32_MAX,
                    (uint16_t)address, 0, data);
}

/* The bus the DSP itself reads/writes through. */
static uint32_t cx4_mirror(uint32_t address, uint32_t size);
static uint8_t cx4_bus_read(Cx4 *c, uint32_t addr24) {
  uint32_t lin;
  if (addr_rom(c, addr24, &lin))
    return (c->rom && c->rom_size) ? c->rom[c->time ? cx4_mirror(lin, c->rom_size) : lin % c->rom_size] : 0;
  if (addr_ram(c, addr24, &lin))
    return (c->ram && c->ram_size) ? c->ram[lin % c->ram_size] : 0;
  if (addr_dram(c, addr24, &lin)) return cx4_dram_read(c, lin);
  if (addr_io(c, addr24, &lin)) return cx4_io_read(c, lin);
  return 0;
}

static void cx4_bus_write(Cx4 *c, uint32_t addr24, uint8_t data) {
  uint32_t lin;
  if (addr_rom(c, addr24, &lin)) return;              /* ROM: writes ignored */
  if (addr_ram(c, addr24, &lin)) {
    if (c->ram && c->ram_size) c->ram[lin % c->ram_size] = data;
    return;
  }
  if (addr_dram(c, addr24, &lin)) { cx4_dram_write(c, lin, data); return; }
  if (addr_io(c, addr24, &lin)) { cx4_io_write(c, lin, data); return; }
}

/* ── IO registers ─────────────────────────────────────────────────────── */

static uint8_t cx4_io_read(Cx4 *c, uint32_t address) {
  address = 0x7c00u | (address & 0x03ffu);

  switch (address) {
    case 0x7f40: return (uint8_t)(c->io.dma.source & M8);
    case 0x7f41: return (uint8_t)((c->io.dma.source >> 8) & M8);
    case 0x7f42: return (uint8_t)((c->io.dma.source >> 16) & M8);
    case 0x7f43: return (uint8_t)(c->io.dma.length & M8);
    case 0x7f44: return (uint8_t)((c->io.dma.length >> 8) & M8);
    case 0x7f45: return (uint8_t)(c->io.dma.target & M8);
    case 0x7f46: return (uint8_t)((c->io.dma.target >> 8) & M8);
    case 0x7f47: return (uint8_t)((c->io.dma.target >> 16) & M8);
    case 0x7f48: return c->io.cache.page;
    case 0x7f49: return (uint8_t)(c->io.cache.base & M8);
    case 0x7f4a: return (uint8_t)((c->io.cache.base >> 8) & M8);
    case 0x7f4b: return (uint8_t)((c->io.cache.base >> 16) & M8);
    case 0x7f4c: return (uint8_t)(c->io.cache.lock[0] | (c->io.cache.lock[1] << 1));
    case 0x7f4d: return (uint8_t)(c->io.cache.pb & M8);
    case 0x7f4e: return (uint8_t)((c->io.cache.pb >> 8) & M8);
    case 0x7f4f: return c->io.cache.pc;
    case 0x7f50: return (uint8_t)(c->io.wait.ram | (c->io.wait.rom << 4));
    case 0x7f51: return c->io.irq;
    case 0x7f52: return c->io.rom;

    /* Status. THIS is what MMX2/X3 spin on: bit 6 = running, bit 7 = busy. */
    case 0x7f53: case 0x7f54: case 0x7f55: case 0x7f56: case 0x7f57:
    case 0x7f59: case 0x7f5b: case 0x7f5c: case 0x7f5d: case 0x7f5e:
    case 0x7f5f:
      /* fpga: only $7F5E carries status: bit 7 bus access in progress, bit 6
       * busy (running, page load or DMA, including the span a lumped load
       * still owes), bit 1 IRQ flag, bit 0 suspended. */
      if (c->fpga) {
        if (address != 0x7f5e) return 0;
        return (uint8_t)(c->io.suspend.enable | ((uint8_t)(c->r.i & 1) << 1) |
                         ((uint8_t)cx4_fpga_busy(c) << 6) |
                         ((uint8_t)(c->io.bus.enable ? 1 : 0) << 7));
      }
      return (uint8_t)(c->io.suspend.enable |
                       ((uint8_t)(c->r.i & 1) << 1) |
                       ((uint8_t)(cx4_running(c) ? 1 : 0) << 6) |
                       ((uint8_t)(cx4_busy(c) ? 1 : 0) << 7));
    default: break;
  }

  if (address >= 0x7f60 && address <= 0x7f7f)
    return c->io.vector[address & 0x1f];

  /* R0-R15, three bytes each, in two mirrored windows. */
  if ((address >= 0x7f80 && address <= 0x7faf) ||
      (address >= 0x7fc0 && address <= 0x7fef)) {
    const uint32_t a = address & 0x3f;
    return (uint8_t)((c->r.gpr[a / 3] >> ((a % 3) * 8u)) & M8);
  }
  return 0x00;
}

static void cx4_io_write(Cx4 *c, uint32_t address, uint8_t data) {
  address = 0x7c00u | (address & 0x03ffu);

  switch (address) {
    case 0x7f40: cx4_set_byte(&c->io.dma.source, 0, data); return;
    case 0x7f41: cx4_set_byte(&c->io.dma.source, 1, data); return;
    case 0x7f42: cx4_set_byte(&c->io.dma.source, 2, data); return;
    case 0x7f43: c->io.dma.length = (uint16_t)((c->io.dma.length & 0xFF00u) | data); return;
    case 0x7f44: c->io.dma.length = (uint16_t)((c->io.dma.length & 0x00FFu) | ((uint16_t)data << 8)); return;
    case 0x7f45: cx4_set_byte(&c->io.dma.target, 0, data); return;
    case 0x7f46: cx4_set_byte(&c->io.dma.target, 1, data); return;
    case 0x7f47:
      cx4_set_byte(&c->io.dma.target, 2, data);
      if (c->io.halt) c->io.dma.enable = 1;   /* writing byte 2 starts the DMA */
      return;

    case 0x7f48:
      c->io.cache.page = data & M1;
      if (c->io.halt) { c->io.cache.enable = 1; c->cache_forced = (uint8_t)c->fpga; }
      return;

    case 0x7f49: cx4_set_byte(&c->io.cache.base, 0, data); return;
    case 0x7f4a: cx4_set_byte(&c->io.cache.base, 1, data); return;
    case 0x7f4b: cx4_set_byte(&c->io.cache.base, 2, data); return;

    case 0x7f4c:
      c->io.cache.lock[0] = data & M1;
      c->io.cache.lock[1] = (data >> 1) & M1;
      return;

    case 0x7f4d: c->io.cache.pb = (uint16_t)((c->io.cache.pb & 0xFF00u) | data) & M15; return;
    case 0x7f4e: c->io.cache.pb = (uint16_t)((c->io.cache.pb & 0x00FFu) | ((uint16_t)data << 8)) & M15; return;

    case 0x7f4f:
      /* Not a "command register": this is the entry program counter, and
       * writing it STARTS the DSP if it is halted. snes9x's command-level
       * model treated these values as opcodes; they are really addresses. */
      c->io.cache.pc = data;
      if (c->io.halt) {
        c->io.halt = 0;
        c->r.pb = c->io.cache.pb;
        c->r.pc = c->io.cache.pc;
        Cx4RunEvent *e = &c->run_ring[c->run_seq % kCx4RunRingEntries];
        e->seq = c->run_seq;
        e->pb = c->r.pb;
        e->pc = c->r.pc;
        e->base = c->io.cache.base;
        c->run_seq++;
      }
      return;

    case 0x7f50:
      c->io.wait.ram = data & 0x7u;
      c->io.wait.rom = (data >> 4) & 0x7u;
      return;

    case 0x7f51:
      c->io.irq = data & M1;
      if (c->io.irq == 1) { c->r.i = 0; c->irq_line = 0; if (c->link) announce_publish_level(c->link, ANN_DEV_CX4, ANN_IRQ, 0u, cx4_event_clock(c, 1)); }
      return;

    case 0x7f52: c->io.rom = data & M1; return;

    case 0x7f53: c->io.lock = 0; c->io.halt = 1; return;

    case 0x7f55: c->io.suspend.enable = 1; c->io.suspend.duration =   0; return;
    case 0x7f56: c->io.suspend.enable = 1; c->io.suspend.duration =  32; return;
    case 0x7f57: c->io.suspend.enable = 1; c->io.suspend.duration =  64; return;
    case 0x7f58: c->io.suspend.enable = 1; c->io.suspend.duration =  96; return;
    case 0x7f59: c->io.suspend.enable = 1; c->io.suspend.duration = 128; return;
    case 0x7f5a: c->io.suspend.enable = 1; c->io.suspend.duration = 160; return;
    case 0x7f5b: c->io.suspend.enable = 1; c->io.suspend.duration = 192; return;
    case 0x7f5c: c->io.suspend.enable = 1; c->io.suspend.duration = 224; return;
    case 0x7f5d: c->io.suspend.enable = 0; return;   /* resume */

    case 0x7f5e: c->r.i = 0; return;   /* does NOT deassert the CPU IRQ line */
    default: break;
  }

  if (address >= 0x7f60 && address <= 0x7f7f) {
    c->io.vector[address & 0x1f] = data;
    return;
  }

  if ((address >= 0x7f80 && address <= 0x7faf) ||
      (address >= 0x7fc0 && address <= 0x7fef)) {
    const uint32_t a = address & 0x3f;
    cx4_set_byte(&c->r.gpr[a / 3], a % 3, data);
    return;
  }
}

/* ── public interface ─────────────────────────────────────────────────── */

Cx4 *cx4_create(const uint8_t *rom, uint32_t rom_size,
                uint8_t *ram, uint32_t ram_size) {
  Cx4 *c = (Cx4 *)calloc(1, sizeof(Cx4));
  if (!c) return NULL;
  c->rom = rom;
  c->rom_size = rom_size;
  c->ram = ram;
  c->ram_size = ram_size;
  c->mapping = 0;      /* MMX2 / MMX3 */
  c->fpga = snes_timing_ref() == SNES_TIMING_REF_FPGA;
  c->ops = cx4_select_ops();
  const char *log_path = getenv("SNESRECOMP_CX4_BUSLOG");
  if (log_path && *log_path) {
    c->buslog = fopen(log_path, "w");
    if (c->buslog) fprintf(c->buslog, "# cx4 buslog v1 master_hz=%d cx4_hz=%d\n",
                           (int)kSnesMasterHz, (int)kCx4Hz);
  }
  cx4_reset(c);
  return c;
}

void cx4_destroy(Cx4 *c) {
  if (c && c->buslog) fclose(c->buslog);
  free(c);
}

/* ── optional bus/event log ───────────────────────────────────────────── */

/* The master clock the core is at inside a sync span (the span's start plus the cycles it has run). */
static uint64_t cx4_ev_now(const Cx4 *c) {
  const int64_t n = (int64_t)(c->consumed - c->ev_cons0) - c->ev_budget_in;
  uint64_t t = c->ev_prev;
  if (n > 0) {
    const uint64_t num = (uint64_t)n * kSnesMasterHz;
    const uint64_t sub = num > c->ev_frac_in ? num - c->ev_frac_in : 0;
    t += (sub + kCx4Hz - 1) / kCx4Hz;
  }
  return t;
}
static void cx4_evlog(Cx4 *c, const char *fmt, ...) {
  if (!c->buslog) return;
  const uint64_t t = cx4_ev_now(c);
  fprintf(c->buslog, "E %llu cyc=%llu ", (unsigned long long)t,
          (unsigned long long)c->consumed);
  va_list ap;
  va_start(ap, fmt);
  vfprintf(c->buslog, fmt, ap);
  va_end(ap);
  fputc('\n', c->buslog);
}

void cx4_buslog_access(Cx4 *c, uint64_t master, uint8_t bank, uint16_t addr,
                       uint8_t val, int is_write) {
  if (!c || !c->buslog) return;
  fprintf(c->buslog, "%c %llu %02X:%04X %02X\n", is_write ? 'W' : 'R',
          (unsigned long long)master, bank, addr, val);
}

void cx4_set_ram_write_observer(Cx4 *c, Cx4RamWriteObserver observer,
                                void *context) {
  if (!c) return;
  c->ram_observer = observer;
  c->ram_observer_context = context;
}

void cx4_reset(Cx4 *c) {
  if (!c) return;
  memset(&c->r, 0, sizeof(c->r));
  memset(&c->io, 0, sizeof(c->io));
  c->dma_pos = 0;
  c->cont = 0; c->cut = 0; c->dma_phase = 0; c->dma_data = 0; c->tail_op = 0; c->dma_len = 0; c->dma_src = c->dma_dst = 0;
  memset(c->stack, 0, sizeof(c->stack));
  memset(c->programRAM, 0, sizeof(c->programRAM));
  memset(c->dataRAM, 0, sizeof(c->dataRAM));
  /* Power-on defaults from the reference's field initialisers. */
  c->io.halt = 1;
  c->io.rom = 1;
  c->io.wait.rom = 3;
  c->io.wait.ram = 3;
  /* fpga: IRQs power up disabled (io.irq is an inhibit bit). */
  if (c->fpga) c->io.irq = 1;
  c->irq_line = 0;
  c->budget = 0;
  c->frac = 0;
  c->last_master = 0;
  /* dataROM and the observability rings deliberately survive reset: the data
   * ROM is not guest state, and a probe after a soft reset still wants the
   * boot-time run history. */
}

void cx4_sync(Cx4 *c, uint64_t master_clock) {
  if (!c || c->in_dsp) return;      /* never re-enter from our own bus access */
  if (master_clock <= c->last_master) { c->last_master = master_clock; return; }

  /* Convert elapsed SNES master cycles into Cx4 cycles, carrying the
   * remainder so the 20 MHz / 21.477 MHz ratio does not drift. */
  const uint64_t delta = master_clock - c->last_master;
  c->ev_prev = c->last_master;
  c->ev_cons0 = c->consumed;
  c->ev_budget_in = c->budget;
  c->ev_frac_in = c->frac;
  c->last_master = master_clock;
  const uint64_t num = delta * (uint64_t)kCx4Hz + c->frac;
  c->budget += (int64_t)(num / (uint64_t)kSnesMasterHz);
  c->frac = (uint32_t)(num % (uint64_t)kSnesMasterHz);

  if (c->budget <= 0) return;

  /* Idle fast path: halted with nothing pending means every cx4_main() would
   * be a pure no-op step(1). Exactly equivalent, minus millions of calls. */
  if (cx4_idle(c)) {
    c->budget = 0;
    return;
  }

  c->in_dsp = 1;
  /* Every cx4_main() path either consumes at least one cycle or clears the
   * flag that selected it, so the budget loop terminates on its own. The guard
   * is a backstop against a future edit breaking that invariant, sized just
   * above the budget rather than arbitrarily large so a real hang is caught in
   * milliseconds instead of seconds. */
  int64_t guard = c->budget + 4096;
  while (c->budget > 0 && guard-- > 0) {
    c->ops->main(c);
    /* Halted part-way: the rest of the span is skipped in closed form, exactly
     * like the fast path above (uncounted), so one long span and many short
     * ones leave identical state. */
    if (c->budget > 0 && cx4_idle(c)) { c->budget = 0; break; }
  }
  if (guard <= 0) {
    static int reported;
    if (!reported++)
      fprintf(stderr, "[cx4] sync guard tripped — DSP is not converging\n");
    c->budget = 0;
  }
  c->in_dsp = 0;
}

uint8_t cx4_read(Cx4 *c, uint16_t addr) {
  if (!c) return 0;
  const uint32_t a = 0x000000u | addr;   /* bank $00 is representative */
  uint32_t lin;
  if (addr_dram(c, a, &lin)) return cx4_dram_read(c, lin);
  if (addr_io(c, a, &lin)) return cx4_io_read(c, lin);
  return 0;
}

void cx4_write(Cx4 *c, uint16_t addr, uint8_t val) {
  if (!c) return;
  const uint32_t a = 0x000000u | addr;
  uint32_t lin;
  if (addr_dram(c, a, &lin)) { cx4_dram_write(c, lin, val); return; }
  if (addr_io(c, a, &lin)) { cx4_io_write(c, lin, val); return; }
}

uint8_t *cx4_ram_ptr(Cx4 *c, uint16_t addr) {
  if (!c) return NULL;
  uint32_t lin;
  if (!addr_dram(c, 0x000000u | addr, &lin)) return NULL;  /* IO -> NULL */
  lin &= 0xfff;
  if (lin >= 0xc00) return NULL;
  return &c->dataRAM[lin];
}

int cx4_owns_bus(const Cx4 *c) {
  if (!c) return 0;
  return c->fpga ? cx4_fpga_busy(c) : cx4_busy(c);
}

int cx4_vector_override_applies(const Cx4 *c, uint16_t addr) {
  /* bsnes: $FFC0-$FFFF. fpga: the 32 vector bytes $FFE0-$FFFF (the other
   * addresses are the chip's ROM address mux, not modelled). */
  return c && addr >= (c->fpga ? 0xffe0u : 0xffc0u);
}

uint8_t cx4_read_vector_override(Cx4 *c, uint16_t addr) {
  /* While the DSP holds the bus, CPU reads of the vector area return Cx4 IO
   * instead of ROM — that is how the coprocessor overrides the vectors. */
  if (c->fpga) return c->io.vector[addr & 0x1fu];
  return cx4_io_read(c, 0x7f40u | (addr & 0x3fu));
}

/* ---- The signal wait (chip_wait.h): status byte $7F5E bit 6 (running), stable until the core halts ----
 * bsnes mode only (the fpga status byte has other sources). The hold runs the core as cx4_sync does, but a step that could end the run (any step but a
 * plain instruction: cache load, DMA, halted states; the PC wrap; an unloaded page; HALT) is taken on a snapshot, with the link muted: when the
 * step drops "running" the snapshot is restored (the halt, its IRQ entry and every effect are undone) and V, the first clock at which a sync
 * would execute that step, is returned. The core is left as a sync to V - 1 leaves it: the same steps, no budget, the remainder carried. */
static const ChipWaitRange s_cx4_wait_ranges[] = { { 0x7f5e, 0x7f5f, 0x40u } };
static int cx4_wait_present(const void *chip) {
  const Cx4 *c = (const Cx4 *)chip;
  return c && !c->fpga && !c->buslog && !c->ram_observer && !c->in_dsp && cx4_running(c);
}
static int cx4_step_may_drop(const Cx4 *c) {
  if (c->io.lock || c->io.suspend.enable || c->io.cache.enable || c->io.dma.enable || c->io.halt) return 1;
  if (c->r.pc == 0xFF) return 1;
  const uint32_t address = (c->io.cache.base + (uint32_t)c->r.pb * 512u) & M24;
  if (c->io.cache.address[c->io.cache.page] != address && c->io.cache.address[c->io.cache.page ^ 1] != address) return 1;
  return (c->programRAM[c->io.cache.page][c->r.pc] >> 10) == 0x3F;   /* HALT */
}
static uint64_t cx4_wait_hold(void *chip, uint64_t from, uint64_t limit) {
  Cx4 *c = (Cx4 *)chip;
  if (!cx4_running(c)) return from;                 /* halted already: the change is behind the S-CPU */
  if (limit <= c->last_master) return CW_NEVER;
  static Cx4 snap;
  const uint64_t delta = limit - c->last_master;
  c->ev_prev = c->last_master; c->ev_cons0 = c->consumed; c->ev_budget_in = c->budget; c->ev_frac_in = c->frac;
  c->last_master = limit;
  const uint64_t num = delta * (uint64_t)kCx4Hz + c->frac;
  c->budget += (int64_t)(num / (uint64_t)kSnesMasterHz);
  c->frac = (uint32_t)(num % (uint64_t)kSnesMasterHz);
  if (c->budget <= 0) return CW_NEVER;
  c->in_dsp = 1;
  int64_t guard = c->budget + 4096;
  uint64_t v = CW_NEVER;
  while (c->budget > 0 && guard-- > 0) {
    if (cx4_step_may_drop(c)) {
      snap = *c;
      struct AnnounceChannel *const link = c->link;
      c->link = NULL;
      c->ops->main(c);
      if (!cx4_running(c)) {                        /* this step ends the run: undo it, report when a sync would take it */
        const uint64_t ev_prev = snap.ev_prev, frac_in = snap.ev_frac_in;
        const int64_t m = (int64_t)(snap.consumed - snap.ev_cons0) + 1 - snap.ev_budget_in;   /* cycles a sync must have earned for the step to start */
        *c = snap;
        c->in_dsp = 0;
        if (m < 1) return from;
        v = ev_prev + ((uint64_t)m * (uint64_t)kSnesMasterHz - frac_in + kCx4Hz - 1) / (uint64_t)kCx4Hz;
        const uint64_t x = (v - 1 - ev_prev) * (uint64_t)kCx4Hz + frac_in;
        c->last_master = v - 1; c->budget = 0; c->frac = (uint32_t)(x % (uint64_t)kSnesMasterHz);
        return v;
      }
      c->link = link;
    } else {
      c->ops->main(c);
    }
    if (c->budget > 0 && cx4_idle(c)) { c->budget = 0; break; }
  }
  if (guard <= 0) c->budget = 0;
  c->in_dsp = 0;
  return v;
}
const ChipWaitHook cx4_wait_hook = { "cx4", s_cx4_wait_ranges, 1, cx4_wait_present, cx4_wait_hold };

int cx4_irq_pending(const Cx4 *c) { return c ? c->irq_line : 0; }
const volatile uint8_t *cx4_irq_line_ptr(const Cx4 *c) { return c ? &c->irq_line : NULL; }

/* Idle as cx4_sync's fast path defines it (every cx4_main would be a no-op):
 * halted, no cache load, DMA or bus access pending, not locked or suspended;
 * and no IRQ asserted. A running DSP owns the bus and writes RAM/registers. */
uint64_t cx4_quiet_until(const Cx4 *c, uint64_t now) {
  if (!c) return UINT64_MAX;
  if (cx4_running(c) || c->io.lock || c->io.suspend.enable || c->irq_line)
    return now;
  return UINT64_MAX;
}
void cx4_irq_acknowledge(Cx4 *c) { if (c) { c->irq_line = 0; if (c->link) announce_publish_level(c->link, ANN_DEV_CX4, ANN_IRQ, 0u, c->last_master); } }
void cx4_set_link(Cx4 *c, struct AnnounceChannel *link) { if (c) c->link = link; }
uint64_t cx4_clock(const Cx4 *c) { return c ? c->last_master : 0; }
int cx4_lazy_ok(const Cx4 *c) { return c && !c->ram_observer; }
/* cx4_halt raises the line only when io.irq == 0 (IRQs enabled); it runs only
 * while the core is not idle (cx4_quiet_until's definition of idle). */
int cx4_irq_possible(const Cx4 *c) {
  if (!c) return 0;
  if (c->io.irq) return 0;
  return cx4_running(c) || c->io.lock || c->io.suspend.enable;
}

int cx4_firmware_loaded(const Cx4 *c) { return c ? c->firmware_ok : 0; }

/* ── data ROM synthesis ───────────────────────────────────────────────────
 *
 * The HG51B S169's 1024-entry x 24-bit internal data ROM is not a blob of
 * authored data — it is six closed-form mathematical tables, which means it can
 * be computed instead of supplied. Verified BIT-EXACT for all 1024 entries
 * against a real dump (see tests/test_cx4_datarom.py):
 *
 *   [  0.. 255]  floor(2^23 / n)                 reciprocal; n=0 saturates
 *   [256.. 511]  floor(sqrt(n) * 2^20)           square root
 *   [512.. 639]  floor(2^24 * sin(n*pi/256))     sine,     n=0..127
 *   [640.. 767]  floor((2^24/pi) * asin(n/128))  arcsine,  n=0..127
 *   [768.. 895]  floor(2^16 * tan(n*pi/256))     tangent,  n=0..127
 *   [896..1023]  floor(2^24 * cos(n*pi/256))     cosine,   n=0..127
 *
 * Precision is not luck. Only five entries land within 1e-9 of a floor
 * boundary, and all five are exact mathematical values: sin(0)=0, asin(0)=0,
 * tan(0)=0, cos(0)=1 (which needs 2^24 and therefore saturates to 0xFFFFFF in a
 * 24-bit field), and tan(45deg)=1. The nearest genuinely-irrational entry sits
 * 7.2e-4 from an integer — about 1e11 double-epsilons — so no libm variation can
 * tip a floor. The two unit values are handled explicitly below; everything else
 * is plain doubles.
 *
 * Consequence: cx4.rom is OPTIONAL. Nobody needs the firmware file. When one IS
 * present it is used as a verification oracle instead of a dependency.
 */
static uint64_t cx4_isqrt64(uint64_t v) {
  /* Exact integer square root; floor(sqrt(n) * 2^20) == isqrt(n << 40), which
   * avoids trusting a double for the sqrt block entirely. */
  if (v == 0) return 0;
  uint64_t x = v, y = (x + 1) / 2;
  while (y < x) { x = y; y = (x + v / x) / 2; }
  while ((x + 1) * (x + 1) <= v) x++;
  while (x * x > v) x--;
  return x;
}

void cx4_synthesize_data_rom(Cx4 *c) {
  /* Full double precision: this literal rounds to the same double as the
   * reference implementation's pi, which is what makes the match reproducible. */
  static const double kPi = 3.14159265358979323846;
  if (!c) return;

  for (unsigned n = 0; n < 256; n++)
    c->dataROM[n] = n ? (0x800000u / n) : 0xFFFFFFu;

  for (unsigned n = 0; n < 256; n++)
    c->dataROM[256 + n] = (uint32_t)cx4_isqrt64((uint64_t)n << 40) & M24;

  for (unsigned n = 0; n < 128; n++) {
    const double a = kPi * (double)n / 256.0;
    c->dataROM[512 + n] = (uint32_t)floor(16777216.0 * sin(a)) & M24;
    c->dataROM[640 + n] =
        (uint32_t)floor((16777216.0 / kPi) * asin((double)n / 128.0)) & M24;
    /* tan(45deg) is exactly 1, but libm's tan(pi/4) lands just below it and
     * floor() would then yield 0xFFFF instead of 0x10000. */
    c->dataROM[768 + n] = (n == 64)
        ? 0x010000u
        : (uint32_t)floor(65536.0 * tan(a)) & M24;
    /* cos(0) = 1 needs 2^24, which does not fit 24 bits: hardware saturates. */
    const double cv = floor(16777216.0 * cos(a));
    c->dataROM[896 + n] = (cv > 16777215.0) ? 0xFFFFFFu : (uint32_t)cv & M24;
  }
  c->firmware_ok = 1;
}

/* Load a firmware dump into a scratch buffer and diff it against whatever is
 * currently in dataROM. Used to turn a user-supplied cx4.rom into a SELF-CHECK
 * on the synthesizer rather than a dependency. */
static int cx4_verify_against_file(Cx4 *c, const char *path) {
  FILE *f = fopen(path, "rb");
  if (!f) return 0;
  uint8_t buf[3072];
  const size_t n = fread(buf, 1, sizeof(buf), f);
  fclose(f);
  if (n != sizeof(buf)) {
    fprintf(stderr, "[cx4] %s is %u bytes, expected 3072 — ignoring\n",
            path, (unsigned)n);
    return 0;
  }
  unsigned bad = 0, first = 0;
  for (unsigned i = 0; i < 1024; i++) {
    const uint32_t v = (uint32_t)buf[i * 3] |
                       ((uint32_t)buf[i * 3 + 1] << 8) |
                       ((uint32_t)buf[i * 3 + 2] << 16);
    if (v != c->dataROM[i]) { if (!bad) first = i; bad++; }
  }
  if (bad == 0) {
    fprintf(stderr,
            "[cx4] data ROM synthesis VERIFIED bit-exact against %s "
            "(1024/1024)\n", path);
    return 1;
  }
  fprintf(stderr,
      "\n[cx4] ***  SYNTHESIS MISMATCH  ***\n"
      "[cx4] %u of 1024 synthesized entries differ from %s (first at %u:\n"
      "[cx4] synth=%#08x file=%#08x). Trusting the FILE and continuing.\n"
      "[cx4] This means the closed-form model is wrong on this platform's\n"
      "[cx4] libm — please report it; see tests/test_cx4_datarom.py.\n\n",
      bad, path, first, c->dataROM[first],
      (uint32_t)buf[first * 3] | ((uint32_t)buf[first * 3 + 1] << 8) |
          ((uint32_t)buf[first * 3 + 2] << 16));
  /* The dump is ground truth; prefer it over our model when they disagree. */
  for (unsigned i = 0; i < 1024; i++)
    c->dataROM[i] = (uint32_t)buf[i * 3] |
                    ((uint32_t)buf[i * 3 + 1] << 8) |
                    ((uint32_t)buf[i * 3 + 2] << 16);
  return 1;
}

int cx4_load_firmware(Cx4 *c, const char *rom_path) {
  if (!c) return 0;

  /* Always synthesize first: the data ROM is six closed-form tables, verified
   * bit-exact for all 1024 entries, so no firmware file is required by anyone.
   * A dump, if the developer happens to have one, becomes a self-check. */
  cx4_synthesize_data_rom(c);

  char buf[1024];
  const char *env = getenv("SNESRECOMP_CX4_ROM");
  if (env && env[0] && cx4_verify_against_file(c, env)) return 1;
  if (cx4_verify_against_file(c, "cx4.rom")) return 1;
  if (cx4_verify_against_file(c, "cx4.data.rom")) return 1;
  if (cx4_verify_against_file(c, "firmware/cx4.rom")) return 1;
  if (rom_path && rom_path[0]) {
    size_t n = strlen(rom_path);
    if (n < sizeof(buf) - 16) {
      memcpy(buf, rom_path, n + 1);
      while (n && buf[n - 1] != '/' && buf[n - 1] != '\\') n--;
      buf[n] = '\0';
      strcat(buf, "cx4.rom");
      if (cx4_verify_against_file(c, buf)) return 1;
    }
  }
  /* No dump to cross-check against. Not a problem — just say so once, quietly,
   * so a developer who DOES have one knows it went unused. */
  fprintf(stderr,
          "[cx4] data ROM synthesized from closed forms (no cx4.rom present to "
          "cross-check against; none is required)\n");
  return 1;
}

void cx4_saveload_clock(Cx4 *c, struct SaveLoadInfo *sli) {
  if (c && sli) sli->func(sli, &c->last_master, sizeof(c->last_master));
}

void cx4_saveload(Cx4 *c, struct SaveLoadInfo *sli) {
  if (!c || !sli) return;
  /* Guest-visible device state only. The data ROM is static; the rings are host
   * observability and are deliberately not snapshotted. */
  sli->func(sli, c->programRAM, sizeof(c->programRAM));
  sli->func(sli, c->dataRAM, sizeof(c->dataRAM));
  sli->func(sli, &c->r, sizeof(c->r));
  sli->func(sli, &c->io, sizeof(c->io));
  sli->func(sli, c->stack, sizeof(c->stack));
  sli->func(sli, &c->irq_line, sizeof(c->irq_line));
  sli->func(sli, &c->budget, sizeof(c->budget));
  sli->func(sli, &c->frac, sizeof(c->frac));
  if (c->ops->saveload) c->ops->saveload(c, sli);
}

uint32_t cx4_run_ring_count(const Cx4 *c) { return c ? c->run_seq : 0; }
uint64_t cx4_instructions_executed(const Cx4 *c) { return c ? c->insns : 0; }
uint32_t cx4_rdrom_hits(const Cx4 *c) { return c ? c->rdrom_hits : 0; }

uint32_t cx4_rdrom_block_hits(const Cx4 *c, unsigned block) {
  return (c && block < 4) ? c->rdrom_block_hits[block] : 0;
}

uint32_t cx4_rdrom_distinct(const Cx4 *c) {
  if (!c) return 0;
  uint32_t n = 0;
  for (unsigned i = 0; i < sizeof(c->rdrom_touched); i++) {
    uint8_t b = c->rdrom_touched[i];
    while (b) { n += (b & 1u); b = (uint8_t)(b >> 1); }
  }
  return n;
}

void cx4_rdrom_index_range(const Cx4 *c, uint32_t *lo, uint32_t *hi) {
  if (lo) *lo = (c && c->rdrom_any) ? c->rdrom_lo : 0;
  if (hi) *hi = (c && c->rdrom_any) ? c->rdrom_hi : 0;
}
int cx4_locked(const Cx4 *c) { return c ? c->io.lock : 0; }

uint32_t cx4_run_ring_copy(const Cx4 *c, Cx4RunEvent *out, uint32_t max) {
  if (!c || !out || max == 0) return 0;
  const uint32_t have =
      c->run_seq < kCx4RunRingEntries ? c->run_seq : kCx4RunRingEntries;
  const uint32_t n = have < max ? have : max;
  const uint32_t first = c->run_seq - n;
  for (uint32_t i = 0; i < n; i++)
    out[i] = c->run_ring[(first + i) % kCx4RunRingEntries];
  return n;
}

/* ══ the new core (core_cx4.c, SNESRECOMP_NEW_CORE) ═════════════════════════════════════════════════════════════════════════════════════════════════
 * The processor's time belongs to the wrapper: the leaf names each step (cx4_step: kind and clocks), the wrapper charges it from the engine's cost table (shapes/cx4_cost.h) and
 * puts the clocks left until the S-CPU's time in the budget. bsnes yields to the S-CPU inside every step() (hitachidsp.cpp:16-19: synchronizeCPU() when clock >= 0); what the S-CPU
 * sees at its time t is the effects of the steps that ended before t. The leaf yields where the budget is spent: after the fetch step of an instruction (its body runs at the next run:
 * CX4_CONT_BODY), in the last step of a page load (the busy flag clears at the next run) and of a suspend, and in every step of a DMA (one step per call, cx4_dma_nc); a page load or
 * a suspend is otherwise one call, and its steps overdraw the budget (nothing the S-CPU can see changes inside them). */
void cx4_set_time(Cx4 *c, const Cx4Time *t) { if (c) c->time = t; }
void cx4_nc_set_credit(Cx4 *c, int64_t n) { c->budget = n; }
int64_t cx4_nc_credit(const Cx4 *c) { return c->budget; }
void cx4_nc_bind(Cx4 *c) {
  c->fpga = 0;
#if BV_HAVE_BSNES
  c->ops = &s_cx4_ops_bsnes;
#endif
}
static uint64_t cx4_event_clock(const Cx4 *c, int at_sync) { return c->time ? c->time->now(c->time->ctx) : at_sync ? c->last_master : cx4_ev_now(c); }

/* bsnes nall Bus::mirror: an address past a size that is not a power of two folds onto the top part, not onto the start */
static uint32_t cx4_mirror(uint32_t address, uint32_t size) {
  if (!size) return 0;
  uint32_t base = 0, mask = 1u << 23;
  while (address >= size) {
    while (!(address & mask)) mask >>= 1;
    address -= mask;
    if (size > mask) { size -= mask; base += mask; }
    mask >>= 1;
  }
  return base + address;
}

/* main() would only step(1): locked, suspended without a duration, or halted with nothing enabled */
static int cx4_pure_idle(const Cx4 *c) {
  if (c->io.lock) return 1;
  if (c->io.suspend.enable) return c->io.suspend.duration == 0;
  return !c->io.cache.enable && !c->io.dma.enable && c->io.halt;
}
int cx4_nc_idle(const Cx4 *c) { return !c->cont && cx4_pure_idle(c) && !c->io.bus.enable; }
int cx4_nc_irq_possible(const Cx4 *c) { return !c->io.irq && (cx4_running(c) || c->io.lock || c->io.suspend.enable || c->cont); }

/* ---- the decode-ahead: the step list of the call about to run, named before it runs (the same control flow as main / execute / advance / cache on a copy of what they read) ---- */
typedef struct { Cx4StepPred *out; int n, max, bad; int en; unsigned pend; } Cx4Pred;
static void pr_add(Cx4Pred *p, unsigned kind, unsigned clocks, unsigned count) {
  if (!count || !clocks) return;
  if (p->en) { const uint64_t tot = (uint64_t)clocks * count; if (p->pend > tot) p->pend = (unsigned)(p->pend - tot); else { p->en = 0; p->pend = 0; } }
  if (p->n && p->out[p->n - 1].kind == kind && p->out[p->n - 1].clocks == clocks) { p->out[p->n - 1].count = (uint16_t)(p->out[p->n - 1].count + count); return; }
  if (p->n >= p->max) { p->bad = 1; return; }
  p->out[p->n].kind = (uint8_t)kind; p->out[p->n].clocks = (uint16_t)clocks; p->out[p->n].count = (uint16_t)count; p->n++;
}
typedef struct { uint16_t pb, p; uint8_t pc, page, lock[2], filled, fill_page, halt; uint32_t addr[2], base, fill_addr; } Cx4Sim;
static int sim_cache(const Cx4 *c, Cx4Sim *s, Cx4Pred *pr) {
  const uint32_t address = (s->base + (uint32_t)s->pb * 512u) & M24;
  if (s->addr[s->page] == address) return 1;
  s->page ^= 1;
  if (s->addr[s->page] == address) return 1;
  if (s->lock[s->page]) s->page ^= 1;
  if (s->lock[s->page]) return 0;
  s->addr[s->page] = address; s->filled = 1; s->fill_page = s->page; s->fill_addr = address;
  uint32_t a = address;
  for (unsigned off = 0; off < 256; off++) { pr_add(pr, CX4_K_CACHE, cx4_wait(c, CX4_K_CACHE, a), 1); a = (a + 2) & M24; }
  return 1;
}
static void sim_advance(const Cx4 *c, Cx4Sim *s, Cx4Pred *pr) {
  s->pc = (uint8_t)(s->pc + 1);
  if (s->pc != 0) return;
  if (s->page == 1) { s->halt = 1; return; }
  s->page = 1;
  if (s->lock[1]) { s->halt = 1; return; }
  s->pb = s->p;
  if (!sim_cache(c, s, pr)) s->halt = 1;
}
static void sim_body(const Cx4 *c, Cx4Sim *s, Cx4Pred *pr, uint16_t op) {
  const unsigned group = (op >> 10) & 0x3F, sub = (op >> 8) & 0xFF;
  switch (group) {
    case 0x02: pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x03: if (c->r.z) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x04: if (c->r.c) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x05: if (c->r.n) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x06: if (c->r.v) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x07: if (pr->en) pr_add(pr, CX4_K_WAIT, pr->pend, 1); return;
    case 0x09: {
      int flag;
      switch (sub) { case 0x24: flag = c->r.v; break; case 0x25: flag = c->r.c; break; case 0x26: flag = c->r.z; break; case 0x27: flag = c->r.n; break; default: return; }
      if (flag != (int)(op & 1)) return;
      sim_advance(c, s, pr);
      pr_add(pr, CX4_K_SKIP, CX4_L(c, CX4_K_SKIP, 1), 1);
      return;
    }
    case 0x0A: pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x0B: if (c->r.z) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x0C: if (c->r.c) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x0D: if (c->r.n) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x0E: if (c->r.v) pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    case 0x0F: pr_add(pr, CX4_K_BRANCH, CX4_L(c, CX4_K_BRANCH, 2), 1); return;
    default: return;
  }
}
static void sim_init(const Cx4 *c, Cx4Sim *s) {
  memset(s, 0, sizeof *s);
  s->pb = c->r.pb; s->p = c->r.p; s->pc = c->r.pc; s->page = c->io.cache.page; s->lock[0] = c->io.cache.lock[0]; s->lock[1] = c->io.cache.lock[1];
  s->addr[0] = c->io.cache.address[0]; s->addr[1] = c->io.cache.address[1]; s->base = c->io.cache.base;
}
/* the step list of the next call: the number of runs, 0 for a call that takes no step, -1 when it cannot be named */
static int cx4_predict(const Cx4 *c, Cx4Pred *pr, int64_t credit) {
  Cx4Sim s;
  sim_init(c, &s);
  if (c->cont) {
    if (c->cont == CX4_CONT_BODY) { sim_body(c, &s, pr, c->tail_op); return pr->bad ? -1 : pr->n; }
    if (c->cont == CX4_CONT_DMA) {
      if (c->dma_phase == 1) pr_add(pr, CX4_K_DMA_DST, cx4_wait(c, CX4_K_DMA_DST, c->dma_dst), 1);
      else if (c->dma_phase == 2 && (unsigned)c->dma_pos + 1u < c->dma_len) {
        const uint32_t so = (c->io.dma.source + c->dma_pos + 1u) & M24, ta = (c->io.dma.target + c->dma_pos + 1u) & M24;
        if (!((cx4_is_rom(c, so) && cx4_is_rom(c, ta)) || (cx4_is_ram(c, so) && cx4_is_ram(c, ta)))) pr_add(pr, CX4_K_DMA_SRC, cx4_wait(c, CX4_K_DMA_SRC, so), 1);
      }
      return pr->bad ? -1 : pr->n;
    }
    return 0;   /* the end of a page load or a suspend */
  }
  if (cx4_pure_idle(c)) {
    int64_t n = credit;
    if (c->io.bus.enable && c->io.bus.pending && (int64_t)c->io.bus.pending < n) n = c->io.bus.pending;
    pr_add(pr, CX4_K_IDLE, (unsigned)(n > 65535 ? 65535 : n), 1);
    return pr->n;
  }
  if (c->io.suspend.enable) { pr_add(pr, CX4_K_SUSPEND, c->io.suspend.duration, 1); return pr->n; }
  if (c->io.cache.enable) { (void)sim_cache(c, &s, pr); return pr->bad ? -1 : pr->n; }
  if (c->io.dma.enable) {
    if (c->io.dma.length) {
      const uint32_t so = c->io.dma.source & M24, ta = c->io.dma.target & M24;
      if (!((cx4_is_rom(c, so) && cx4_is_rom(c, ta)) || (cx4_is_ram(c, so) && cx4_is_ram(c, ta)))) pr_add(pr, CX4_K_DMA_SRC, cx4_wait(c, CX4_K_DMA_SRC, so), 1);
    }
    return pr->bad ? -1 : pr->n;
  }
  /* execute(): cache, fetch the opcode, advance, the fetch step, the body */
  if (!sim_cache(c, &s, pr)) return pr->bad ? -1 : pr->n;
  uint16_t op;
  if (s.filled && s.fill_page == s.page) op = (uint16_t)(cx4_bus_read((Cx4 *)c, (s.fill_addr + 2u * s.pc) & M24) | ((uint16_t)cx4_bus_read((Cx4 *)c, (s.fill_addr + 2u * s.pc + 1u) & M24) << 8));
  else op = c->programRAM[s.page][s.pc];
  sim_advance(c, &s, pr);
  pr_add(pr, CX4_K_FETCH, CX4_L(c, CX4_K_FETCH, 1), 1);
  /* the body runs in this call unless the fetch step spends the budget (cx4_core.inc execute): the list is the whole instruction either way, the body's steps follow the cut */
  sim_body(c, &s, pr, op);
  return pr->bad ? -1 : pr->n;
}

void cx4_nc_sync(Cx4 *c) {
  const Cx4Time *t = c->time;
  while (c->budget > 0) {
    Cx4StepPred pred[CX4_PRED_MAX];
    Cx4Pred pr = { pred, 0, CX4_PRED_MAX, 0, c->io.bus.enable, c->io.bus.pending };
    const int n = cx4_predict(c, &pr, c->budget);
    if (t->decode) t->decode(t->ctx, pred, n);
    if (!c->cont && cx4_pure_idle(c)) {   /* nothing runs: the clocks until the S-CPU's time (or the end of a pending bus access) are one idle stretch */
      int64_t k = c->budget;
      if (c->io.bus.enable && c->io.bus.pending && (int64_t)c->io.bus.pending < k) k = c->io.bus.pending;
      t->insn(t->ctx, 0);
      cx4_step(c, CX4_K_IDLE, (uint32_t)(k > 65535 ? 65535 : k));
      t->insn(t->ctx, 1);
      continue;
    }
    const int resumed = c->cut;
    c->cut = 0;
    if (!resumed) t->insn(t->ctx, 0);
    c->ops->main(c);
    t->insn(t->ctx, c->cut ? 2 : 1);   /* 2: the instruction yielded after its fetch step, its end is reported when its body has run */
  }
}

/* ---- the S-CPU's side ---- */
int cx4_nc_space(const Cx4 *c, uint32_t a) {
  (void)c;
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (!(bank < 0x40 || (bank >= 0x80 && bank < 0xc0))) return 0;
  return adr >= 0x6000;   /* data RAM and IO below $8000, the program ROM above */
}
static int nc_is_dram(uint16_t adr) { return (adr >= 0x6000 && adr < 0x6c00) || (adr >= 0x7000 && adr < 0x7c00); }
static int nc_is_io(uint16_t adr) { return (adr >= 0x6c00 && adr < 0x7000) || adr >= 0x7c00; }
int cx4_nc_timed(const Cx4 *c, uint32_t a) {
  const uint16_t adr = (uint16_t)a;
  if (adr < 0x8000) return 1;
  return !(cx4_nc_idle(c));   /* ROM: its answer (open bus while the processor holds the bus) depends on the processor's state: static while it is idle */
}
static uint8_t nc_rom(const Cx4 *c, uint8_t bank, uint16_t adr) {
  if (!c->rom || !c->rom_size) return 0;
  return c->rom[cx4_mirror(((uint32_t)bank << 15) | (adr & 0x7fffu), c->rom_size)];
}
uint8_t cx4_nc_cpu_read(Cx4 *c, uint32_t a, uint8_t open_bus) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (!(bank < 0x40 || (bank >= 0x80 && bank < 0xc0))) return open_bus;
  if (adr >= 0x8000) {   /* hitachidsp/memory.cpp readROM: the bus is the processor's while it is busy; the vectors then read its IO registers */
    if (!cx4_busy(c)) return nc_rom(c, bank, adr);
    if ((bank & 0x7f) == 0 && adr >= 0xffc0) return cx4_io_read(c, 0x7f40u | (adr & 0x3fu));
    return open_bus;
  }
  if (nc_is_dram(adr)) return cx4_dram_read(c, adr & 0xfffu);
  if (nc_is_io(adr)) return cx4_io_read(c, adr);
  return open_bus;
}
void cx4_nc_cpu_write(Cx4 *c, uint32_t a, uint8_t v) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (!(bank < 0x40 || (bank >= 0x80 && bank < 0xc0))) return;
  if (nc_is_dram(adr)) cx4_dram_write(c, adr & 0xfffu, v);
  else if (nc_is_io(adr)) cx4_io_write(c, adr, v);
}
int cx4_nc_cpu_peek(const Cx4 *c, uint32_t a, uint8_t *out) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (!(bank < 0x40 || (bank >= 0x80 && bank < 0xc0))) return 0;
  if (adr >= 0x8000) { if (cx4_busy(c)) return 0; *out = nc_rom(c, bank, adr); return 1; }
  if (nc_is_dram(adr)) { *out = cx4_dram_read(c, adr & 0xfffu); return 1; }
  return 0;
}
void cx4_nc_saveload(Cx4 *c, struct SaveLoadInfo *sli) {
  sli->func(sli, &c->cont, sizeof c->cont); sli->func(sli, &c->cut, sizeof c->cut);
  sli->func(sli, &c->dma_phase, sizeof c->dma_phase); sli->func(sli, &c->dma_data, sizeof c->dma_data);
  sli->func(sli, &c->tail_op, sizeof c->tail_op); sli->func(sli, &c->dma_len, sizeof c->dma_len);
  sli->func(sli, &c->dma_src, sizeof c->dma_src); sli->func(sli, &c->dma_dst, sizeof c->dma_dst);
  sli->func(sli, &c->dma_pos, sizeof c->dma_pos);
}
