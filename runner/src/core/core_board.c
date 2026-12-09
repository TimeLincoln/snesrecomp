/* core_board.c: see core_board.h. Compiled only with SNESRECOMP_NEW_CORE. */
#include "core_build.h"
#ifdef SNESRECOMP_NEW_CORE
#include <stdlib.h>
#include <string.h>
#include "core_board.h"

static int is_system_bank(uint8_t bank) { return bank < 0x40 || (bank >= 0x80 && bank < 0xc0); }
/* WRAM offset of a 24-bit address, -1 when it is not WRAM */
static int wram_offset(uint32_t a) {
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (bank == 0x7e || bank == 0x7f) return (int)(a & 0x1ffffu);
  if (is_system_bank(bank) && adr < 0x2000) return adr;
  return -1;
}
static int is_io(uint32_t a) { const uint16_t adr = (uint16_t)a; return is_system_bank((uint8_t)(a >> 16)) && adr >= 0x2000 && adr < 0x6000; }

/* Does the cartridge drive the data bus here: a ROM byte, or an SRAM window of its map (the leaf's own windows). */
static int cart_drives(const Cart *cart, uint8_t bank, uint16_t adr) {
  if (cart_getRomPtr_ref((Cart *)cart, bank, adr)) return 1;
  if (!cart->ramSize) return 0;
  switch (cart->type) {
    case CART_LOROM: case CART_EXLOROM: return cart_is_lorom_sram_window(bank, adr);
    case CART_EXHIROM: return cart_is_exhirom_sram_window(bank, adr);
    case CART_HIROM: return (bank & 0x7f) < 0x40 && adr >= 0x6000 && adr < 0x8000;   /* cart.c cart_readHirom's window */
    default: return 0;
  }
}

enum { SCPU_VERSION = 2 };   /* $4210 bits 0-3: the S-CPU's version number (bsnes sfc/cpu/io.cpp readCPU 0x4210: version 2); a value, not a timing */
static uint32_t ev_due(const CoreBoard *b, unsigned id) { return (uint32_t)dev_entry(b->ev, id)->due; }
/* the clock of the access being made: a read at the table's sample point, a write at its cycle's end (the bus row's length) */
static uint64_t read_clock(const CoreBoard *b) { return b->scpu ? core_scpu_access_clock(b->scpu, ev_due(b, SCPU_E_ACCESS_SAMPLE)) : 0; }
static uint64_t write_clock(const CoreBoard *b, uint32_t a24) {
  return b->scpu ? core_scpu_access_clock(b->scpu, shape_bus_clocks(b->scpu->model, a24, b->scpu->fast)) : 0;
}
static uint8_t read_rdnmi(CoreBoard *b, uint64_t t) {
  CorePpu *p = b->ppu;
  core_ppu_catch_up(p, t);
  uint64_t set = UINT64_MAX;
  if (p->vbl_start != UINT64_MAX) set = p->vbl_start + ev_due(b, SCPU_E_RDNMI_SET);
  else if (p->prev_vbl_start != UINT64_MAX && t < p->field_start + ev_due(b, SCPU_E_RDNMI_CLEAR_FIELD)) set = p->prev_vbl_start + ev_due(b, SCPU_E_RDNMI_SET);
  const int flag = set != UINT64_MAX && t >= set && b->rdnmi_cleared < set;
  if (flag) b->rdnmi_cleared = t + ev_due(b, SCPU_E_RDNMI_CLEAR_READ);
  return (uint8_t)(flag << 7 | (b->mdr & 0x70) | SCPU_VERSION);
}
static uint8_t read_hvbjoy(CoreBoard *b, uint64_t t) {
  CorePpu *p = b->ppu;
  core_ppu_catch_up(p, t);
  CoreBeam bm; core_ppu_beam_at(p, t, &bm);
  const uint32_t h = (uint32_t)(t - bm.line_start), vdisp = core_ppu_vdisp(p);
  const int vb = bm.v > vdisp || (bm.v == vdisp && h >= ev_due(b, SCPU_E_VBLANK_ON)) || (bm.v == 0 && h < ev_due(b, SCPU_E_VBLANK_OFF));
  const int hb = h >= ev_due(b, SCPU_E_HBLANK_ON) || h < ev_due(b, SCPU_E_HBLANK_OFF);
  return (uint8_t)(vb << 7 | hb << 6 | (b->mdr & 0x3e));
}

static uint8_t io_read(CoreBoard *b, uint16_t adr) {
  if (adr >= 0x2100 && adr < 0x2140) {
    if (!b->ppu) return b->mdr;
    const uint8_t v = core_ppu_read(b->ppu, (uint8_t)adr, read_clock(b));
    return ppu_reg_drives_bus((uint8_t)adr) ? v : b->mdr;
  }
  switch (adr) {
    case 0x4210: return b->ppu ? read_rdnmi(b, read_clock(b)) : b->mdr;
    case 0x4212: return b->ppu ? read_hvbjoy(b, read_clock(b)) : b->mdr;
    case 0x2180: { const uint8_t v = b->wram[b->wram_adr]; b->wram_adr = (b->wram_adr + 1) & 0x1ffffu; return v; }
    default: return b->mdr;   /* no device attached here (yet): open bus */
  }
}
static void io_write(CoreBoard *b, uint16_t adr, uint8_t v) {
  if (adr >= 0x2100 && adr < 0x2140) { if (b->ppu) core_ppu_write(b->ppu, (uint8_t)adr, v, write_clock(b, adr)); return; }
  switch (adr) {
    case 0x4201: b->wrio = v; if (b->ppu) b->ppu->ctx->ppuLatch = (v & 0x80) != 0; break;   /* bit 7 drives the PPU's latch line */
    case 0x2180: b->wram[b->wram_adr] = v; b->wram_adr = (b->wram_adr + 1) & 0x1ffffu; break;
    case 0x2181: b->wram_adr = (b->wram_adr & 0x1ff00u) | v; break;
    case 0x2182: b->wram_adr = (b->wram_adr & 0x100ffu) | ((uint32_t)v << 8); break;
    case 0x2183: b->wram_adr = (b->wram_adr & 0x0ffffu) | ((uint32_t)(v & 1) << 16); break;
    case 0x420d: b->memsel = v & 1; if (b->scpu) b->scpu->fast = b->memsel; break;
    default: break;
  }
}

static uint8_t board_read(void *ctx, uint32_t a) {
  CoreBoard *b = ctx;
  a &= 0xffffffu;
  const int w = wram_offset(a);
  if (w >= 0) return b->mdr = b->wram[w];
  if (is_io(a)) return b->mdr = io_read(b, (uint16_t)a);
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  if (!cart_drives(b->cart, bank, adr)) return b->mdr;
  return b->mdr = cart_read(b->cart, bank, adr);
}
static void board_write(void *ctx, uint32_t a, uint8_t v) {
  CoreBoard *b = ctx;
  a &= 0xffffffu;
  b->mdr = v;
  const int w = wram_offset(a);
  if (w >= 0) { b->wram[w] = v; return; }
  if (is_io(a)) { io_write(b, (uint16_t)a, v); return; }
  cart_write(b->cart, (uint8_t)(a >> 16), (uint16_t)a, v);
}
/* No side effects: memory only; I/O is never peeked. */
static bool board_peek(void *ctx, uint32_t a, uint8_t *out) {
  CoreBoard *b = ctx;
  a &= 0xffffffu;
  const int w = wram_offset(a);
  if (w >= 0) { *out = b->wram[w]; return true; }
  if (is_io(a)) return false;
  const uint8_t bank = (uint8_t)(a >> 16); const uint16_t adr = (uint16_t)a;
  *out = cart_drives(b->cart, bank, adr) ? cart_read(b->cart, bank, adr) : b->mdr;
  return true;
}

int core_board_init(CoreBoard *b, int cart_type, const uint8_t *rom, uint32_t rom_size, uint32_t ram_size) {
  memset(b, 0, sizeof *b);
  if (cart_type != CART_LOROM && cart_type != CART_HIROM && cart_type != CART_EXHIROM && cart_type != CART_EXLOROM) { core_fail("board: not a plain cartridge map"); return 0; }
  b->cart = cart_init(NULL);
  if (!b->cart) return 0;
  cart_load(b->cart, cart_type, (uint8_t *)rom, (int)rom_size, (int)ram_size);
  b->cart->cpuOpenBus = &b->mdr;
  b->wrio = 0xff;   /* WRIO after reset (bsnes cpu.cpp power: io.wrio = 0xff) */
  b->bus = (CoreBus){ b, board_read, board_write, board_peek };
  return 1;
}
void core_board_attach_scpu(CoreBoard *b, CoreScpu *c) {
  b->scpu = c;
  if (c) { c->fast = b->memsel; b->ev = scpu_event_table_model(shape_ref_parse(c->model->name, SHAPE_REF_BSNES)); }
}
void core_board_attach_ppu(CoreBoard *b, CorePpu *p) { b->ppu = p; if (p) p->ctx->ppuLatch = (b->wrio & 0x80) != 0; }
void core_board_free(CoreBoard *b) { if (b->cart) cart_free(b->cart); b->cart = NULL; }
#else
typedef int core_board_disabled;
#endif
